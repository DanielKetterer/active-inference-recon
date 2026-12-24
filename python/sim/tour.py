"""N9: a tour, for the downward link (model sec. 9; spec: cut it and see).

The aircraft meets traffic one after another in two regions. In the contested one
most of it is a hazard, in the open one hardly any. After every meeting the reflex
reports up; before the next one it is given that region's threshold. The cut arm
flies the same meetings with the fixed threshold everywhere.

Regions, their true shares and the order are truth: the agent starts with the same
even belief about both.
"""

import numpy as np

from config import Config
from reflex.regions import HazardShares, activation_report
from sim.reflex_flight import fly_conflict
from world.hazards import conflict_event

CONTESTED, OPEN = 0, 1


def meetings(seed, cfg=None):
    """[(region, event)] of one tour. Half the meetings in each region, shuffled."""
    r = (cfg or Config()).reflex
    rng = np.random.default_rng([seed, 9601])
    region = rng.permutation(np.arange(r.tour_meetings) % 2)
    out = []
    for k, g in enumerate(region):
        hazard = bool(rng.random() < r.tour_shares[g])
        onset = float(rng.choice(r.tour_onsets))
        out.append((int(g), conflict_event(seed * 100 + k, onset, hazard, cfg)))
    return out


def same_flight(flight, level, cfg):
    """Would this flight, flown without the reflex ever engaging, be the same at
    another engaging level? Only if P never reached that level: detections do not
    depend on the threshold before a first engagement."""
    return not flight["events"] and flight["peak_p"] <= level


def fly_tour(seed, link=True, cfg=None, flown=None, grid=None, **kw):
    """flown: flights already made of the same tour, [{level: result}] by meeting,
    shared between the arms. Returns one row per meeting."""
    cfg = cfg or Config()
    shares, rows = HazardShares(2, cfg, link), []
    plan = meetings(seed, cfg)
    flown = [{} for _ in plan] if flown is None else flown
    for (g, e), cache in zip(plan, flown):
        level = shares.level(g)
        f = cache.get(level) or next((x for x in cache.values() if same_flight(x, level, cfg)), None)
        if f is None:
            f = fly_conflict(e, "full", cfg, theta=shares.theta(g), grid=grid, **kw)
        cache[level] = f
        rep = activation_report(cfg, f)
        rows.append(dict(region=g, hazard=e.hazard, onset=e.onset, level=level, share=shares.share(g),
                         through=bool(f["breach"]), activated=rep["activated"], report=rep["hazard"], cost=rep["cost"]))
        shares.report(g, rep)
    return rows
