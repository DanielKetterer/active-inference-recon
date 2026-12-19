"""Finite play missions. Compare complete routes including the flight home.

The ordinary N5 planner estimates the marginal cost of fuel and the value
of a possible later search. Here we can explicitly include that search or
exclude it when the aircraft would run out of moves or fuel. Charging the
same opportunity again as a fuel price would double count it.
"""
from collections import deque
import time

from estimation.nav_ekf import IB, IK, wind_world
from mission.guidance import DIRS, N_PRIM, RETURN, SWEEP, PlanState
from mission.planner import MODES, Node, Planner


def toward(start, goal):
    if start == goal:
        return SWEEP
    return DIRS.index(tuple((b > a) - (b < a) for a, b in zip(start, goal)))


def route(leaf):
    seq = []
    while leaf.parent is not None:
        seq.append(leaf)
        leaf = leaf.parent
    return seq[::-1]


class RouteGuide:
    """Suggest grid detours, then let the flight model score the actual turns."""

    def __init__(self, ctx):
        self.ctx = ctx
        self.home = ctx.cell_of(*ctx.base)
        self.cache = {}

    def clear(self, start, end):
        x, y = self.ctx.center(*start)
        u, v = self.ctx.center(*end)
        dx, dy = u-x, v-y
        for (cx, cy), radius in self.ctx.threats:
            t = ((cx-x)*dx + (cy-y)*dy) / max(1, dx*dx + dy*dy)
            t = min(1, max(0, t))
            if (x+t*dx-cx)**2 + (y+t*dy-cy)**2 <= radius**2:
                return False
        return True

    def safe_steps(self, start, goal):
        # One reverse breadth-first search per destination. This screen
        # sees only known zones. Curvature and uncertainty enter rollout.
        if goal not in self.cache:
            paths = {goal: ()}
            queue = deque([goal])
            while queue:
                x, y = queue.popleft()
                for k, (dx, dy) in enumerate(DIRS):
                    a, b = x-dx, y-dy
                    if not (0 <= a < self.ctx.n and 0 <= b < self.ctx.n):
                        continue
                    if (a, b) not in paths and self.clear((a, b), (x, y)):
                        paths[a, b] = (k,) + paths[x, y]
                        queue.append((a, b))
            self.cache[goal] = paths
        return self.cache[goal].get(start, ())

    def approaches(self, start, goal):
        cell, steps, clear = start, (), True
        while cell != goal:
            k = toward(cell, goal)
            dx, dy = DIRS[k]
            nxt = (cell[0]+dx, cell[1]+dy)
            clear = clear and self.clear(cell, nxt)
            cell, steps = nxt, steps + (k,)
        yield steps + (SWEEP,)
        if not clear:
            detour = self.safe_steps(start, goal)
            if detour:
                yield detour + (SWEEP,)

    def homeward(self, start):
        # Offer a waypoint before Return if flying straight home would
        # cross a threat. A direct return is always evaluated as well.
        if not self.clear(start, self.home):
            return self.safe_steps(start, self.home)[:1]
        return ()


class PlayPlanner(Planner):
    """Replan after each move. Every mode gets the same route generator."""

    def __init__(self, ctx, terms, cfg=None, *, information="all", search_until=None):
        super().__init__(ctx, terms, cfg, information=information)
        self.guide = RouteGuide(ctx)
        self.search_until = search_until

    def _targets(self, node, priority, remaining, visited, limit):
        # Shortlist from the current belief only. A diagonal uses one move,
        # and taking pictures needs a separate Sweep at the destination.
        x, y = self.ctx.cell_of(node.state.x, node.state.y)
        candidates = []
        for c, r, value in priority:
            distance = max(abs(c-x), abs(r-y))
            if (c, r) not in visited and distance + 1 <= remaining:
                candidates.append((-value, distance, (c, r)))
        return [cell for _, _, cell in sorted(candidates)[:limit]]

    def evaluate(self, m, P, x, y, psi_hat, phi, fuel_burned, t=0.0, *, moves_left=None):
        # Teaching flights operate on a search clock instead of Play turns.
        # A positive-duration move takes at least one rollout second.
        if moves_left is None and self.search_until is not None:
            moves_left = max(1, int(self.search_until - t))
        if not isinstance(moves_left, int) or moves_left < 1:
            raise ValueError("At least one player move must remain")
        start = time.perf_counter()
        cfg = self.cfg
        root = Node()
        root.parent, root.depth = None, 0
        root.state = PlanState(x, y, psi_hat, phi, fuel_burned, t)
        root.m, root.P, root.terminal = m.copy(), P.copy(), False
        wind = tuple(wind_world(m, P)[0])
        speed = cfg.airframe.v_cruise / (1 + m[IK])
        mass = cfg.airframe.mass_mtow
        budget = self.ctx.budget * (1 - cfg.mission.fuel_reserve)
        prior = self.terms.smap.cell_probs()
        priority = [(c, r, prior[r, c]) for r in range(self.ctx.n) for c in range(self.ctx.n)]
        # Split the beam across all first moves. Keep the local sweep as
        # an option too. Later sweeps extend to the next unvisited cell.
        width = max(1, round(cfg.mission.beam_width / N_PRIM))
        options = {root: range(N_PRIM)}
        visited = {root: frozenset()}
        goals = {}
        leaves = []
        count = 0
        while options:
            kids = self._expand(list(options), wind, speed, m[IB], mass, actions=options)
            count += len(kids)
            options = {}
            for child in kids:
                parent = child.parent
                if child.terminal:
                    # Always retain immediate Return as the emergency exit.
                    if parent is root or child.state.fuel <= budget:
                        leaves.append(child)
                    continue
                if self.search_until is not None and child.state.t > self.search_until:
                    continue
                if child.state.fuel > budget:
                    continue
                seen = visited[parent]
                if child.prim == SWEEP:
                    seen = seen | {child.sweep[0]}
                visited[child] = seen
                # At the deadline the game calls Return for free. It still
                # costs time and fuel and crosses any threats on its path.
                options[child] = [RETURN]
                left = moves_left - child.depth
                if not left:
                    continue
                here = self.ctx.cell_of(child.state.x, child.state.y)
                if parent is root or child.prim == SWEEP:
                    limit = width if parent is root else 1
                    targets = self._targets(child, priority, left, seen, limit)
                    if parent is root and here not in seen and here not in targets:
                        targets.append(here)
                    routes = [path for goal in targets
                              for path in self.guide.approaches(here, goal)]
                else:
                    routes = list(goals[parent][child.prim])
                # Merge shared prefixes. A route is scored only once, even
                # if different destinations share the same initial steps.
                routes.append(self.guide.homeward(here))
                goals[child] = {}
                for path in routes:
                    if path and len(path) <= left:
                        goals[child].setdefault(path[0], set()).add(path[1:])
                options[child].extend(sorted(goals[child]))
        plans = [route(leaf) for leaf in leaves]
        if self.search_until is not None:
            # A partial transit with no subsequent search cannot extend the
            # search window. Always compare with going straight home.
            plans = [seq for seq in plans if len(seq) == 1 or
                     any(n.sweep is not None for n in seq)]
        if not plans:
            raise RuntimeError("No return path from the current state")
        tree_done = time.perf_counter()
        # All plans include actual sweeps and Return. No hypothetical
        # continuation, constant shadow price or charge for abandoning it.
        rates = {k: dict(shadow=0., timely=0., stake=0.) for k in MODES}
        terms = self._score(plans, None, wind, speed, mass, rates)
        self._last_paths = plans
        return dict(plans=[tuple(node.prim for node in seq) for seq in plans],
                    paths=plans, terms=terms, rates=rates, nodes=count,
                    time_tree=tree_done-start, time_terms=time.perf_counter()-tree_done)
