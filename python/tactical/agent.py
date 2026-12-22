"""N8: the four tactical agents behind one interface (rulings bk, br).

    full        G as in model sec. 7
    no_info     full without the intent information gain
    mli         plans against the tracker's most probable intent only
    rule        turns away inside a fixed range, no model

All four hold the same tracker on the same returns. They get the sensor's
output and the aircraft's own state, never the traffic's true state.
"""

from config import Config
from estimation.traffic_imm import Tracks
from tactical.planner import CONTINUE, TacticalPlanner, command, rule_based

MODES = ("full", "no_info", "mli", "rule")


class TacticalAgent:
    def __init__(self, mode, ref, cfg=None, seed=0):
        if mode not in MODES:
            raise ValueError(f"unknown tactical agent {mode!r}")
        self.mode, self.ref, self.cfg = mode, ref, cfg or Config()
        self.tracks = Tracks(self.cfg)
        self.planner = None if mode == "rule" else TacticalPlanner(self.cfg, seed)
        self.prim, self.turning, self.next_t = CONTINUE, 0, 0.0
        self.last = None                          # the last evaluation, for logs

    def observe(self, t, returns, s, psi_std=0.0):
        """One sensor sweep, with the aircraft's own state as it knows it."""
        self.tracks.observe(t, returns, (s.x, s.y, s.h), s.psi, psi_std)

    def act(self, t, s):
        """(bank, airspeed, height) now; decides every decision_period."""
        if t + 1e-9 >= self.next_t:
            self.next_t = t + self.cfg.tactical.decision_period
            live = list(self.tracks.live.values())
            self.last = None
            if not live:
                self.prim, self.turning = CONTINUE, 0
            elif self.mode == "rule":
                self.prim, self.turning = rule_based(s, self.ref, live, self.cfg, self.turning)
            else:
                self.prim, self.last = self.planner.decide(s, self.ref, live, self.mode,
                                                             flying=self.prim)
        return command(self.prim, s, self.ref, self.cfg)
