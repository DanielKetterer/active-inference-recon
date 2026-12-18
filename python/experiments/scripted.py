"""N4 tool: an agent that flies a fixed script of primitives while still
running the full planner at every decision, so the planner's prediction for
the scripted primitives can be compared with what the filter then gains
(tier-2 test, sec. 11 u). After the script, it decides as usual."""

import numpy as np

from mission.agent import MissionAgent
from mission.guidance import Primitive
from mission import rollout as RO


class ScriptedAgent(MissionAgent):
    def __init__(self, known, script, cfg=None, **kw):
        super().__init__(known, cfg, decide="mode", **kw)
        self.script = list(script)
        self.k = 0
        self.marks = []                  # (decision index, t, P at start)

    def plan(self):
        rec = super().plan()
        if self.k < len(self.script):
            a = self.script[self.k]
            rest = tuple(self.script[self.k:])
            paths = self.planner._last_paths
            pred = {}
            for seq in paths:
                prims = tuple(n.prim for n in seq)
                for L in range(1, len(seq) + 1):
                    if prims[:L] == rest[:L] and L not in pred:
                        pred[L] = sum(n.ig_nav for n in seq[:L])
            rec["scripted"] = a
            rec["pred_prefix_ig"] = pred
            self.marks.append((len(self.decisions) - 1, self.t, self.ekf.P.copy()))
            x, y, psi = rec["x"], rec["y"], rec["psi"]
            self.prim = Primitive(a, self.ctx, x, y, psi)
            rec["action"] = a
            self.k += 1
        return rec
