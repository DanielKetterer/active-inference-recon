"""Air data: airspeed with a hidden scale error k. V_meas = (1 + k) V + noise."""


class AirData:
    def __init__(self, cfg, k, rng):
        self.s, self.k, self.rng = cfg.sensors, k, rng

    def read(self, truth):
        return (1.0 + self.k) * truth.V + self.rng.normal(0, self.s.airspeed_noise)
