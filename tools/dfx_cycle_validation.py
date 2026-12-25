"""Deterministic no-contact acceptance sequence for generated DFX drive targets."""


class DfxCycleValidation:
    ramp_steps = 100
    settle_steps = 100
    amplitude_rad = 0.08

    def __init__(self, mapping, nominal, cycles, record):
        self.mapping = mapping
        self.nominal = nominal
        self.record = record
        self.commands = []
        high = nominal.clone()
        for side, indices in mapping.channels.items():
            for channel, joint in enumerate(indices):
                single = nominal.clone()
                single[..., joint] = self.amplitude_rad
                self.commands.extend([(f"{side}_channel_{channel}", single), ("ready", nominal)])
            high[..., list(indices)] = self.amplitude_rad
        for cycle in range(1, cycles + 1):
            self.commands.extend([(f"close_{cycle}", high), (f"open_{cycle}", nominal)])
        self.commands = [(name, mapping.apply_followers(target.clone())) for name, target in self.commands]
        self.checks = []
        self.previous = nominal
        self.closed = None
        self.initial_measured = None

    @property
    def steps(self):
        return len(self.commands) * (self.ramp_steps + self.settle_steps)

    def target(self, step):
        width = self.ramp_steps + self.settle_steps
        segment, elapsed = divmod(step, width)
        label, end = self.commands[segment]
        start = self.nominal if segment == 0 else self.commands[segment - 1][1]
        fraction = min((elapsed + 1) / self.ramp_steps, 1)
        return label, start.lerp(end, fraction), elapsed == width - 1

    def evaluate(self, label, actual, wanted):
        masters = [index for indices in self.mapping.channels.values() for index in indices]
        followers = self.mapping.followers
        errors = {i: abs(float(actual[..., i] - wanted[..., i])) for i in masters}
        relation_errors = {i: abs(float(actual[..., i] - actual[..., leader] * ratio - offset))
                           for i, (leader, ratio, offset) in followers.items()}
        signs = {}
        movement = {}
        if label.startswith("close_"):
            self.closed = actual.clone()
        if label.startswith("open_"):
            movement = {i: float(self.closed[..., i] - actual[..., i]) for i in masters + list(followers)}
            signs = {i: movement[i] * ratio > 0 for i, (_, ratio, _) in followers.items()}
        if "_channel_" in label:
            side, number = label.rsplit("_channel_", 1)
            master = self.mapping.channels[side][int(number)]
            movement = {master: float(actual[..., master] - self.previous[..., master])}
            signs = {i: float(actual[..., i] - self.previous[..., i]) * ratio * movement[master] > 0
                     for i, (leader, ratio, _) in followers.items() if leader == master}
        minimum_movement = min((movement[i] for i in movement if i in masters), default=1.0)
        passed = max(errors.values()) <= 0.05 and max(relation_errors.values()) <= 0.05
        passed = passed and minimum_movement >= 0.05 and all(signs.values())
        self.previous = actual.clone()
        self.checks.append(passed)
        self.record(type="cycle_gate", label=label, passed=passed,
                    target_errors_rad=errors, follower_errors_rad=relation_errors,
                    movement_rad=movement, direction_pass=signs)
        if not passed:
            raise RuntimeError(f"DFX motion gate failed at {label}")
