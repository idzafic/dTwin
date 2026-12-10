"""Static WLS with Distribs, Stats and Repeats: a Monte Carlo study inside one solve() call.

Model: examples/PowerSystem/real/SE_NE_3_MonteCarlo.dmodl
  Distribs:  g1, g2 Gaussian noise generators (truncated with width=...)
  PreProc:   measurements = true value + rnd(g)        (runs before every repetition)
  PostProc:  stat << |estimation errors|; min/max/avg/var/dev of all collected samples
  Repeats:   a double "for loop" over iReps (1..10) and jReps (1..20) -> 200 estimations

One call to solve() runs the complete repeat loop; the outputs are the values after the last
repetition, and the Stats collector holds all 400 error samples (2 per repetition).

    pip install dTwin
    python monte_carlo_repeats.py
"""
import time
from pathlib import Path

import dTwin

MODEL = Path(__file__).resolve().parents[2] / "PowerSystem" / "real" / "SE_NE_3_MonteCarlo.dmodl"


def main():
    model = dTwin.createRealStaticModel(dTwin.StaticProblem.WLS, None)
    if not model.initFromFile(str(MODEL)):
        raise SystemExit(f"Cannot load {MODEL}")
    start = time.perf_counter()
    sol = model.getSolverInterface().solve()
    wall = time.perf_counter() - start
    idx = model.getOutputSymbolIndices()
    r = dict(zip([str(n) for n in model.getOutputSymbolNames(idx)], model.getOutputSymbolValues(idx)))
    print(f"[{sol.name}] 200 noisy state estimations in {wall * 1e3:.1f} ms")
    print(f"|estimation error| of P3/Q3: min={r['minVal']:.2e}  max={r['maxVal']:.4f}  "
          f"avg={r['avgVal']:.4f}  var={r['varVal']:.2e}  dev={r['devVal']:.4f}")
    print(f"loop counters after the last repetition: iReps={r['iReps']:.0f}, jReps={r['jReps']:.0f}")
    model.release()


if __name__ == "__main__":
    main()
