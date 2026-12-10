"""Skeleton of a digital twin (or hardware-in-the-loop) loop with dTwin's step() method.

dTwin integrates the model; the application owns time synchronization and communication.
This script shows the usual pattern at a 100 Hz exchange rate:

    every 10 ms:  read measurements  ->  set twin parameters  ->  twin.step(10)
                  ->  compare twin outputs with measurements  ->  (optionally) wait for the wall clock

The "real world" is simulated here by a second instance of the same model with a different
inertia (H = 14 instead of the twin's H = 20) and noisy frequency measurements. Replace
`Plant` with your communication layer (OPC UA, Modbus, MQTT, a HIL rig, ...).

    pip install dTwin
    python digital_twin_loop.py              # as fast as possible
    python digital_twin_loop.py --realtime   # paced to the wall clock (HIL style)
"""
import random
import sys
import time
from pathlib import Path

import dTwin

MODEL = Path(__file__).resolve().parents[2] / "PowerSystem" / "real" / "dyn" / "FreqRegPy.dmodl"
EXCHANGE_DT = 0.010      # 100 Hz exchange with the outside world
T_END = 15.0


class TwinModel:
    """Thin helper around a dTwin dynamic model: named get/set and stepping."""

    def __init__(self, path, **params):
        self.m = dTwin.createRealDynamicModel(dTwin.DynamicProblem.DAE, None)
        if not self.m.initFromFile(str(path)):
            raise SystemExit(f"Cannot load {path}")
        self.s = self.m.getSolverInterface()
        self.s.setStepSize(1e-3)
        self.out_idx = self.m.getOutputSymbolIndices()
        self.out_names = [str(n) for n in self.m.getOutputSymbolNames(self.out_idx)]
        self.set(**params)
        self.s.reset(0.0)

    def set(self, **params):
        if not params:
            return
        idx, val = dTwin.UintVector(len(params)), dTwin.DoubleVector(len(params))
        for i, (k, v) in enumerate(params.items()):
            idx[i], val[i] = self.m.getParameterIndex(k), v
        self.m.setParameterValues(idx, val)

    def outputs(self):
        return dict(zip(self.out_names, self.m.getOutputSymbolValues(self.out_idx)))

    def advance(self, seconds):
        n = int(round(seconds / self.s.getStepSize()))
        if self.s.step(n) != dTwin.Solution.OK:
            raise RuntimeError("integration failed")


class Plant:
    """Stand-in for the physical system: unknown inertia, noisy sensors."""

    def __init__(self):
        self.sim = TwinModel(MODEL, H=14.0)
        self.rng = random.Random(0)
        self.load = -1.0

    def measure(self, t):
        self.load = -6.0 if 2.0 <= t < 8.0 else -1.0      # the operator switches a big load
        self.sim.set(P_l=self.load)
        self.sim.advance(EXCHANGE_DT)
        f = self.sim.outputs()["f"] + self.rng.gauss(0.0, 0.005)
        return {"P_l": self.load, "f": f}


def main(realtime):
    plant, twin = Plant(), TwinModel(MODEL)               # twin uses the nominal H = 20
    t, worst, sq, n = 0.0, 0.0, 0.0, 0
    start = time.perf_counter()
    while t < T_END - 1e-9:
        meas = plant.measure(t)                            # 1) communication: read the world
        twin.set(P_l=meas["P_l"])                          # 2) feed measured inputs to the twin
        twin.advance(EXCHANGE_DT)                          # 3) integrate 10 steps of 1 ms
        t += EXCHANGE_DT
        err = twin.outputs()["f"] - meas["f"]              # 4) compare twin with the world
        worst, sq, n = max(worst, abs(err)), sq + err * err, n + 1
        if n % 100 == 0:
            print(f"t={t:5.2f} s  f_meas={meas['f']:7.3f}  f_twin={meas['f'] + err:7.3f}  residual={err:+.3f} Hz")
        if realtime:                                       # 5) time synchronization is yours
            delay = start + t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
    wall = time.perf_counter() - start
    print(f"\nRMS residual {(sq / n) ** 0.5:.3f} Hz, max {worst:.3f} Hz. The residual peaks right after the "
          f"load steps, where the wrong inertia H of the twin matters most: this is the signal a twin uses "
          f"for alarms or for re-estimating its parameters.")
    print(f"{T_END} s of plant + twin in {wall:.2f} s wall time ({T_END / wall:.1f}x real time)")


if __name__ == "__main__":
    main("--realtime" in sys.argv)
