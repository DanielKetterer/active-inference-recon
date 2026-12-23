"""N1 sensors, one module per row of the spec's Sensors table.

Every sensor reads only the truth snapshot and the world, and returns a
measurement (or None when unavailable). The agent receives these outputs and
never the snapshot itself.
"""

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Truth:
    """What sensors may read: the true state at one instant."""
    t: float
    x: float
    y: float
    V: float                 # true airspeed
    psi: float               # true heading
    phi: float               # true bank
    ground_velocity: np.ndarray
    phi_dot: float = 0.0
    psi_dot: float = 0.0
    V_dot: float = 0.0
    intruders: list = field(default_factory=list)   # [(id, pos3, vel3)] from N8
    h: float = 0.0           # true height, on the intruders' datum (read by traffic only)

    @property
    def position(self):
        return np.array([self.x, self.y])
