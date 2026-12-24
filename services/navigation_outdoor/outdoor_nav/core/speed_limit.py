"""Independent session limits; the deployment ceiling is immutable."""


class SpeedLimit:
    def __init__(self, policy):
        self.ceiling = float(policy["max_speed_mps"])
        self.defaults = {k: float(policy[k + "_speed_mps"]) for k in ("flat", "stairs")}
        self.values = self.defaults.copy()
        self.minimum = min(.1, *self.defaults.values())
        self.step = .1

    def snapshot(self):
        return dict(ok=True, detail="", flat_speed_mps=self.values["flat"],
                    stairs_speed_mps=self.values["stairs"], max_linear_speed_mps=self.ceiling,
                    min_linear_speed_mps=self.minimum, step_mps=self.step)

    def update(self, payload, adjust=False, apply_stairs=None):
        terrain = payload.get("terrain")
        if terrain not in ("flat", "stairs"):
            raise ValueError("Specify flat or stairs explicitly")
        if set(payload) != {"terrain", "direction" if adjust else "speed_mps"}:
            raise ValueError("Unexpected or missing speed fields")
        if adjust:
            direction = payload["direction"]
            if direction == "normal":
                value = self.defaults[terrain]
            elif direction in ("faster", "slower"):
                delta = self.step if direction == "faster" else -self.step
                value = min(self.ceiling, max(self.minimum, round(self.values[terrain] + delta, 10)))
            else:
                raise ValueError("Expected faster, slower or normal")
        else:
            value = payload["speed_mps"]
        if type(value) not in (int, float) or not self.minimum <= value <= self.ceiling:
            raise ValueError(f"Expected {self.minimum:g}..{self.ceiling:g} m/s")
        if terrain == "stairs" and apply_stairs:
            apply_stairs(float(value))
        self.values[terrain] = float(value)
        return self.snapshot()
