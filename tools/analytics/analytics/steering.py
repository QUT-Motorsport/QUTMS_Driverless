"""steering actuator model: delay, rate limit, slack, gain and centre"""

from dataclasses import asdict, dataclass

import numpy as np
from scipy.optimize import minimize

DT = 0.01


@dataclass
class SteeringModel:
    delay: float = 0.3  # s before the actuator reacts
    rate: float = 60.0  # command units per second the actuator can move
    slack: float = 4.0  # command units of play when reversing
    gain: float = -0.0014  # curvature per command unit
    centre: float = -15.0  # command that drives straight


class Actuator:
    """steering state, stepped forward in time"""

    def __init__(self, model: SteeringModel, start: float):
        self.m = model
        self.position = start  # where the actuator is
        self.output = start  # where the wheels are, after slack
        self.queue = []  # delayed commands

    def step(self, t, command, dt=DT):
        self.queue.append((t + self.m.delay, command))
        while len(self.queue) > 1 and self.queue[1][0] <= t:
            self.queue.pop(0)
        target = self.queue[0][1] if self.queue[0][0] <= t else self.position
        move = np.clip(target - self.position, -self.m.rate * dt, self.m.rate * dt)
        self.position += move
        half = self.m.slack / 2
        if self.position - self.output > half:
            self.output = self.position - half
        elif self.output - self.position > half:
            self.output = self.position + half
        return self.m.gain * (self.output - self.m.centre)


def simulate(model: SteeringModel, cmd_t, cmd, t_out):
    """curvature the car would drive for a command history"""
    grid = np.arange(cmd_t[0], t_out[-1] + DT, DT)
    u = np.interp(grid, cmd_t, cmd)
    # delay as a shift, rate limit and slack stepped
    shifted = np.interp(grid - model.delay, grid, u, left=u[0])
    pos = out = shifted[0]
    kappa = np.empty(len(grid))
    step = model.rate * DT
    half = model.slack / 2
    for i, target in enumerate(shifted):
        pos += min(max(target - pos, -step), step)
        if pos - out > half:
            out = pos - half
        elif out - pos > half:
            out = pos + half
        kappa[i] = model.gain * (out - model.centre)
    return np.interp(t_out, grid, kappa)


FIT_NAMES = ["delay", "rate", "slack", "gain", "centre"]
BOUNDS = {"delay": (0.0, 1.5), "rate": (5.0, 400.0), "slack": (0.0, 30.0)}


def fit(cmd_t, cmd, achieved, start: SteeringModel = SteeringModel(), window=None):
    """fit the model to curvature driven, from ins yaw rate and speed"""
    t, kappa = achieved["t"], achieved["kappa"]
    if window is not None:
        sel = (t >= window[0]) & (t <= window[1])
        t, kappa = t[sel], kappa[sel]

    def cost(v):
        m = SteeringModel(**dict(zip(FIT_NAMES, v)))
        penalty = sum(
            max(0.0, lo - getattr(m, k)) ** 2 + max(0.0, getattr(m, k) - hi) ** 2 for k, (lo, hi) in BOUNDS.items()
        )
        return float(np.mean((simulate(m, cmd_t, cmd, t) - kappa) ** 2)) + 1e3 * penalty

    best = None
    for delay in (0.2, 0.5):
        for rate in (30.0, 100.0):
            x0 = [delay, rate, start.slack, start.gain, start.centre]
            r = minimize(cost, x0, method="Nelder-Mead", options={"maxiter": 3000, "xatol": 1e-4, "fatol": 1e-9})
            if best is None or r.fun < best.fun:
                best = r
    m = SteeringModel(**dict(zip(FIT_NAMES, best.x)))
    resid = simulate(m, cmd_t, cmd, t) - kappa
    return m, {"r2": float(1 - np.var(resid) / np.var(kappa)), "rms": float(np.sqrt(np.mean(resid**2)))}


def as_dict(m: SteeringModel):
    return asdict(m)
