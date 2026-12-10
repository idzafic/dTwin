"""Reinforcement learning on the dTwin mountain car (DAE model in MountainCarDAE.dmodl).

Two classic value-based methods, numpy only:
  1. tabular Q-learning on a discretized (x, v) grid
  2. linear function approximation with tile coding (semi-gradient SARSA, Sutton & Barto ch. 10)

pip install "dTwin[gym]"
python rl_mountain_car.py            # both methods
python rl_mountain_car.py tiles      # only tile coding (learns in ~300 episodes, a few seconds)
python rl_mountain_car.py qlearning  # only tabular Q-learning (needs ~4000 episodes, about half a minute)
"""
import sys
import time

import gymnasium as gym
import numpy as np

import mountain_car_env  # noqa: F401  registers dTwin/MountainCarDAE-v0
from mountain_car_env import V_MAX, X_MAX, X_MIN

LOW = np.array([X_MIN, -V_MAX])
HIGH = np.array([X_MAX, V_MAX])


# ---------------------------------------------------------------- 1) tabular Q-learning
def discretize(obs, bins):
    ratio = (np.asarray(obs, dtype=np.float64) - LOW) / (HIGH - LOW)
    idx = np.clip((ratio * bins).astype(int), 0, bins - 1)
    return idx[0], idx[1]


def greedy(values, rng):
    """argmax with random tie-breaking (all-zero rows of a fresh table would otherwise always pick action 0)"""
    return int(rng.choice(np.flatnonzero(values == values.max())))


def q_learning(env, episodes=4000, bins=20, alpha=0.3, gamma=0.995, eps_start=0.3, eps_end=0.0, seed=0):
    rng = np.random.default_rng(seed)
    q = np.zeros((bins, bins, env.action_space.n))
    returns = []
    for ep in range(episodes):
        eps = eps_start + (eps_end - eps_start) * ep / max(episodes - 1, 1)
        obs, _ = env.reset(seed=seed + ep)
        s = discretize(obs, bins)
        total, done = 0.0, False
        while not done:
            a = int(rng.integers(env.action_space.n)) if rng.random() < eps else greedy(q[s], rng)
            obs, r, terminated, truncated, _ = env.step(a)
            s2 = discretize(obs, bins)
            target = r + (0.0 if terminated else gamma * np.max(q[s2]))
            q[s + (a,)] += alpha * (target - q[s + (a,)])
            s, total, done = s2, total + r, terminated or truncated
        returns.append(total)
        if (ep + 1) % 500 == 0:
            print(f"  Q-learning  episode {ep + 1:5d}  mean return (last 100) {np.mean(returns[-100:]):7.1f}")
    return lambda o: int(np.argmax(q[discretize(o, bins)]))


# ---------------------------------------------------------------- 2) tile coding + SARSA
class TileCoder:
    """n_tilings offset grids of tiles x tiles cells over (x, v): a sparse binary feature vector."""

    def __init__(self, n_tilings=8, tiles=8):
        self.n_tilings, self.tiles = n_tilings, tiles
        self.offsets = np.array([(i / n_tilings, (3 * i / n_tilings) % 1.0) for i in range(n_tilings)])  # asymmetric offsets
        self.n_features = n_tilings * (tiles + 1) ** 2

    def active(self, obs):
        scaled = (np.asarray(obs, dtype=np.float64) - LOW) / (HIGH - LOW) * self.tiles
        cells = np.floor(scaled + self.offsets).astype(int)          # one cell per tiling
        side = self.tiles + 1
        return np.arange(self.n_tilings) * side * side + cells[:, 0] * side + cells[:, 1]


def sarsa_tiles(env, episodes=300, alpha=0.5, gamma=1.0, eps=0.0, seed=0):
    """Optimistic initial weights (0 > true values of -1 per step) make eps=0 explore enough."""
    rng = np.random.default_rng(seed)
    coder = TileCoder()
    w = np.zeros((env.action_space.n, coder.n_features))
    step = alpha / coder.n_tilings

    def q_values(f):
        return w[:, f].sum(axis=1)

    def policy(f):
        return int(rng.integers(env.action_space.n)) if rng.random() < eps else int(np.argmax(q_values(f)))

    returns = []
    for ep in range(episodes):
        obs, _ = env.reset(seed=seed + ep)
        f = coder.active(obs)
        a = policy(f)
        total, done = 0.0, False
        while not done:
            obs, r, terminated, truncated, _ = env.step(a)
            total += r
            if terminated:
                w[a, f] += step * (r - q_values(f)[a])
                break
            f2 = coder.active(obs)
            a2 = policy(f2)
            w[a, f] += step * (r + gamma * q_values(f2)[a2] - q_values(f)[a])
            f, a, done = f2, a2, truncated
        returns.append(total)
        if (ep + 1) % 25 == 0:
            print(f"  tile SARSA  episode {ep + 1:5d}  mean return (last 25) {np.mean(returns[-25:]):7.1f}")
    return lambda o: int(np.argmax(q_values(coder.active(o))))


# ---------------------------------------------------------------- evaluation
def evaluate(env, policy, episodes=20, seed=10_000):
    results = []
    for k in range(episodes):
        obs, _ = env.reset(seed=seed + k)
        total, done = 0.0, False
        while not done:
            obs, r, terminated, truncated, _ = env.step(policy(obs))
            total, done = total + r, terminated or truncated
        results.append(total)
    reached = sum(1 for r in results if r > -200)
    return float(np.mean(results)), reached


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "both"
    env = gym.make("dTwin/MountainCarDAE-v0")
    print("random policy:        mean return %.1f (goal reached %d/20)" % evaluate(env, lambda o: env.action_space.sample()))
    if which in ("both", "tiles"):
        t0 = time.time()
        policy = sarsa_tiles(env)
        print("tile coding SARSA:    mean return %.1f (goal reached %d/20), trained in %.0f s"
              % (*evaluate(env, policy), time.time() - t0))
    if which in ("both", "qlearning"):
        t0 = time.time()
        policy = q_learning(env)
        print("tabular Q-learning:   mean return %.1f (goal reached %d/20), trained in %.0f s"
              % (*evaluate(env, policy), time.time() - t0))
    env.close()


if __name__ == "__main__":
    main()
