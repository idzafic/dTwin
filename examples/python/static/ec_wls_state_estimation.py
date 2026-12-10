"""Static, EC-WLS (equality-constrained Gauss-Newton), in the real AND in the complex domain.

Zero-injection buses carry no measurement noise: their Kirchhoff equations must hold exactly.
Instead of giving them a huge weight (which spoils the conditioning of the gain matrix), dTwin
puts them in the ECs group, and the problem is solved as equality-constrained WLS.

Models:
  examples/PowerSystem/real/SE_EC_3.dmodl   real domain (polar coordinates, v and δ unknowns)
  examples/PowerSystem/cmplx/SE_EC3.dmodl   complex domain (complex voltages v1..v3)

    pip install dTwin
    python ec_wls_state_estimation.py
"""
import cmath
import math
from pathlib import Path

import dTwin

ROOT = Path(__file__).resolve().parents[2] / "PowerSystem"


def outputs(model):
    idx = model.getOutputSymbolIndices()
    return dict(zip([str(n) for n in model.getOutputSymbolNames(idx)], model.getOutputSymbolValues(idx)))


def real_domain():
    model = dTwin.createRealStaticModel(dTwin.StaticProblem.WLS, None)
    if not model.initFromFile(str(ROOT / "real" / "SE_EC_3.dmodl")):
        raise SystemExit("Cannot load SE_EC_3.dmodl")
    sol = model.getSolverInterface().solve()
    r = outputs(model)
    print(f"real EC-WLS    [{sol.name}]  " + "  ".join(f"{k}={v:+.5f}" for k, v in r.items()))
    model.release()


def complex_domain():
    model = dTwin.createComplexStaticModel(dTwin.StaticProblem.WLS, None)
    if not model.initFromFile(str(ROOT / "cmplx" / "SE_EC3.dmodl")):
        raise SystemExit("Cannot load SE_EC3.dmodl")
    sol = model.getSolverInterface().solve()
    r = outputs(model)
    print(f"complex EC-WLS [{sol.name}]  " + "  ".join(
        f"{k}={abs(v):.5f}/_{math.degrees(cmath.phase(v)):+.3f}°" for k, v in r.items()))
    model.release()


if __name__ == "__main__":
    real_domain()
    complex_domain()
