"""Mountain car as a Gymnasium environment whose physics is a dTwin DAE model (MountainCarDAE.dmodl).

The car dynamics (position, velocity, road height and slope acceleration) are integrated by dTwin.
Python only adds the RL rules of the classic benchmark: three discrete actions, the left wall,
the velocity limit, the goal and the reward of -1 per step.
"""
import math
import os

import gymnasium as gym
import numpy as np

from dTwin.envs import Action, DTwinEnv, Observation

MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "MountainCarDAE.dmodl")

X_MIN, X_MAX, GOAL_X = -1.2, 0.6, 0.5
V_MAX = 0.07


class MountainCarDAEEnv(DTwinEnv):
    """Observation: [x, v]. Actions: 0 = push left, 1 = coast, 2 = push right. Reward: -1 per step."""

    def __init__(self, **kwargs):
        super().__init__(
            model=kwargs.pop("model", MODEL_PATH),
            actions=[Action("u", values=[-1.0, 0.0, 1.0])],
            observations=[Observation("x", low=X_MIN, high=X_MAX), Observation("v", low=-V_MAX, high=V_MAX)],
            steps_per_action=10,          # 10 x dTime(0.1) = one time unit per action, as in the classic task
            reset_noise={"x": (-0.6, -0.4)},
            **kwargs,
        )

    def _make_consistent(self):
        # keep the algebraic DAE states (h, a) consistent with the differential states (x, v)
        x, u = float(self.get("x")), float(self.get("u"))
        p = self.get_values(["force", "gravity"])
        self.set_variables({"h": 0.45 * math.sin(3 * x) + 0.55,
                            "a": p["force"] * u - p["gravity"] * math.cos(3 * x)})

    def on_reset(self, rng, options):
        super().on_reset(rng, options)
        self.set_variables({"v": 0.0})
        self._make_consistent()

    def before_step(self, rng):
        # benchmark rules applied to the state the car starts this step from: speed limit and left wall
        x, v = float(self.get("x")), float(self.get("v"))
        v = min(max(v, -V_MAX), V_MAX)
        if x <= X_MIN:
            x, v = X_MIN, max(v, 0.0)
        self.set_variables({"x": x, "v": v})
        self._make_consistent()
        super().before_step(rng)

    def observe(self):
        obs = super().observe()
        return np.clip(obs, self.observation_space.low, self.observation_space.high)

    def compute_reward(self, obs, action, info):
        return -1.0

    def is_terminated(self, obs, info):
        return float(obs[0]) >= GOAL_X


if "dTwin/MountainCarDAE-v0" not in gym.registry:
    gym.register(id="dTwin/MountainCarDAE-v0", entry_point=MountainCarDAEEnv, max_episode_steps=200)
