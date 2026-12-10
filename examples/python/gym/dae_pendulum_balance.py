"""Gymnasium + a DYNAMIC dTwin model (DAE): learn to balance an inverted pendulum.

Model: PendulumTorqueDAE.dmodl (theta, omega differential; bob position x, y algebraic).
The environment is created with the generic "dTwin/Model-v0" id: you only name the action
parameters, the observations and the reward. Every env.step() sets the torque u and
integrates 10 DAE steps of 5 ms (50 ms control period). Episodes start near upright.

Learning: PD-like linear policy u = k1*x + k2*omega trained with the cross-entropy method.

Note: in dynamic mode the Gymnasium wrapper supports DAE models (ODEs + NLEs, real domain).

    pip install "dTwin[gym]"
    python dae_pendulum_balance.py
"""
import math
from pathlib import Path

import gymnasium as gym
import numpy as np

import dTwin  # noqa: F401  (importing dTwin registers the "dTwin/..." environments)

MODEL = Path(__file__).resolve().parent / "PendulumTorqueDAE.dmodl"
MAX_TORQUE = 5.0


def upright_error(env):
    theta = float(env.unwrapped.get("theta"))
    return (theta - math.pi + math.pi) % (2 * math.pi) - math.pi   # angle from upright in [-pi, pi)


def reward(env, obs, action, info):
    u = float(np.asarray(action).reshape(-1)[0])
    return -(upright_error(env) ** 2 + 0.1 * float(env.get("omega")) ** 2 + 0.001 * u * u)


def keep_dae_consistent(env, rng):
    # after randomizing theta, set the algebraic states (x, y) consistently for the first observation
    th = float(env.get("theta"))
    env.set_variables({"x": math.sin(th), "y": -math.cos(th)})


def make_env():
    return gym.make(
        "dTwin/Model-v0",
        model=str(MODEL),
        actions=[("u", -MAX_TORQUE, MAX_TORQUE)],
        observations=["x", "y", "omega"],
        reward=reward,
        reset_noise={"theta": (math.pi - 0.3, math.pi + 0.3), "omega": (-0.3, 0.3)},
        reset_fn=keep_dae_consistent,
        steps_per_action=10,
        max_episode_steps=200,         # 200 x 50 ms = 10 s
    )


def episode_return(env, k, seed):
    obs, _ = env.reset(seed=seed)
    total, done = 0.0, False
    while not done:
        x, y, omega = obs
        u = np.clip([k[0] * x + k[1] * omega], -MAX_TORQUE, MAX_TORQUE).astype(np.float32)
        obs, r, terminated, truncated, info = env.step(u)
        total, done = total + r, terminated or truncated
    return total


def cross_entropy_method(env, iterations=12, population=24, elite=5, seed=0):
    rng = np.random.default_rng(seed)
    mean, std = np.zeros(2), np.full(2, 15.0)
    for it in range(iterations):
        cand = mean + std * rng.standard_normal((population, 2))
        score = np.array([np.mean([episode_return(env, c, 1000 * it + e) for e in range(2)]) for c in cand])
        best = cand[np.argsort(score)[-elite:]]
        mean, std = best.mean(axis=0), best.std(axis=0) + 0.05
        print(f"  iteration {it + 1:2d}: best {score.max():8.2f}   population mean {score.mean():9.2f}")
    return mean


def main():
    env = make_env()
    evaluate = lambda k: np.mean([episode_return(env, k, 50_000 + j) for j in range(10)])
    print(f"no torque:             mean return {evaluate(np.zeros(2)):8.2f}")
    k = cross_entropy_method(env)
    print(f"learned linear policy: mean return {evaluate(k):8.2f}")
    print("u = %.2f*x %+.2f*omega" % tuple(k))
    episode_return(env, k, seed=7)
    print(f"after 10 s the pendulum is {abs(upright_error(env)):.4f} rad from upright")
    env.close()


if __name__ == "__main__":
    main()
