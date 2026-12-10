"""Gymnasium + a STATIC dTwin model: learn reactive power compensation on a 3-bus feeder.

Model: VoltageControl3Bus.dmodl (complex-domain power flow, Newton-Raphson).
Environment: a DTwinEnv subclass. Every env.step():
    1. apply_action:  Qc += dQc (the agent's action, clamped to the compensator limits)
    2. before_step:   the load (Pl, Ql) drifts randomly (the "world")
    3. solve():       dTwin solves the complex power flow
    4. observe:       [|v2|, |v3|, Pl, Ql, Qc]
    5. reward:        -100*((|v2|-1)^2 + (|v3|-1)^2) - 0.01*dQc^2
A voltage collapse (no power flow solution) ends the episode with a penalty.

Learning: linear policy dQc = w . features + b trained with the cross-entropy method (CEM), a
gradient-free optimizer (sample policies, keep the elite, refit the sampling distribution).
numpy only; any Gymnasium library (Stable-Baselines3, RLlib, CleanRL, ...) can use the same env.

    pip install "dTwin[gym]"
    python static_voltage_control.py
"""
from pathlib import Path

import numpy as np

from dTwin.envs import Action, DTwinEnv, Observation

MODEL = Path(__file__).resolve().parent / "VoltageControl3Bus.dmodl"


class FeederVoltageEnv(DTwinEnv):
    def __init__(self, load_drift=0.05, **kwargs):
        self.load_drift = load_drift
        super().__init__(
            model=str(MODEL),
            actions=[Action("Qc", -0.2, 0.2, mode="delta", limits=(-1.0, 1.5))],  # dQc per step
            observations=[Observation("v2", "abs"), Observation("v3", "abs"),
                          Observation("Pl", "real"), Observation("Ql", "real"), Observation("Qc", "real")],
            reset_noise={"Pl": (0.5, 1.5), "Ql": (0.1, 0.8)},   # random initial load
            max_episode_steps=50,
            **kwargs,
        )

    def before_step(self, rng):
        pl = float(self.get("Pl").real) + rng.normal(0.0, self.load_drift)
        ql = float(self.get("Ql").real) + rng.normal(0.0, self.load_drift)
        self.set_parameters({"Pl": min(max(pl, 0.2), 2.0), "Ql": min(max(ql, 0.0), 1.0)})

    def compute_reward(self, obs, action, info):
        dq = float(np.asarray(action).reshape(-1)[0])
        return -100.0 * ((obs[0] - 1.0) ** 2 + (obs[1] - 1.0) ** 2) - 0.01 * dq ** 2


def features(obs):
    v2, v3, pl, ql, qc = obs
    return np.array([v2 - 1.0, v3 - 1.0, pl, ql, qc, 1.0])


def episode_return(env, w, seed):
    obs, _ = env.reset(seed=seed)
    total, done = 0.0, False
    while not done:
        action = np.clip([features(obs) @ w], env.action_space.low, env.action_space.high).astype(np.float32)
        obs, reward, terminated, truncated, _ = env.step(action)
        total, done = total + reward, terminated or truncated
    return total


def cross_entropy_method(env, iterations=15, population=30, elite=6, episodes=2, seed=0):
    rng = np.random.default_rng(seed)
    mean, std = np.zeros(6), np.ones(6)
    for it in range(iterations):
        cand = mean + std * rng.standard_normal((population, 6))
        score = np.array([np.mean([episode_return(env, c, 1000 * it + e) for e in range(episodes)]) for c in cand])
        best = cand[np.argsort(score)[-elite:]]
        mean, std = best.mean(axis=0), best.std(axis=0) + 0.02
        print(f"  iteration {it + 1:2d}: best {score.max():8.2f}   population mean {score.mean():9.2f}")
    return mean


def main():
    env = FeederVoltageEnv()
    evaluate = lambda w: np.mean([episode_return(env, w, 50_000 + k) for k in range(10)])
    print(f"no compensation (Qc stays 0): mean return {evaluate(np.zeros(6)):8.2f}")
    w = cross_entropy_method(env)
    print(f"learned linear policy:        mean return {evaluate(w):8.2f}")
    print("dQc = w . [v2-1, v3-1, Pl, Ql, Qc, 1],  w =", np.round(w, 3))
    env.close()


if __name__ == "__main__":
    main()
