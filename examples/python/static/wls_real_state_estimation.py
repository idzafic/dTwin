"""Static, real domain, WLS (Gauss-Newton): power system state estimation (overdetermined).

Model: examples/PowerSystem/real/SE_NE_3.dmodl  (3 buses, 5 unknowns, 8 weighted measurements)
  WLSEs:  [w=weight]  h(x) = z      each line is one measurement equation with its weight
  PostProc computes the estimated injections P_i, Q_i from the estimated state.

The script estimates the state, then streams new measurement snapshots into the model (as a
digital twin would do with SCADA/PMU data) and re-estimates after each snapshot.

    pip install dTwin
    python wls_real_state_estimation.py
"""
import random
from pathlib import Path

import dTwin

MODEL = Path(__file__).resolve().parents[2] / "PowerSystem" / "real" / "SE_NE_3.dmodl"
MEASUREMENTS = ["P_12", "P_13", "P_2_meas", "Q_12", "Q_13", "Q_2_meas", "V_1", "V_2"]


def uint_vector(values):
    v = dTwin.UintVector(len(values))
    for i, x in enumerate(values):
        v[i] = x
    return v


def double_vector(values):
    v = dTwin.DoubleVector(len(values))
    for i, x in enumerate(values):
        v[i] = x
    return v


def main():
    model = dTwin.createRealStaticModel(dTwin.StaticProblem.WLS, None)
    if not model.initFromFile(str(MODEL)):
        raise SystemExit(f"Cannot load {MODEL}")
    solver = model.getSolverInterface()

    out_idx = model.getOutputSymbolIndices()
    out_names = [str(n) for n in model.getOutputSymbolNames(out_idx)]
    meas_idx = uint_vector([model.getParameterIndex(n) for n in MEASUREMENTS])
    base = list(model.getParameterValues(meas_idx))  # measured values written in the model

    rng = random.Random(1)
    for snapshot in range(4):
        if snapshot > 0:  # new noisy snapshot (0.5 % noise) around the original measurements
            model.setParameterValues(meas_idx, double_vector([z * (1 + rng.gauss(0, 0.005)) for z in base]))
        sol = solver.solve()
        r = dict(zip(out_names, model.getOutputSymbolValues(out_idx)))
        print(f"snapshot {snapshot}: [{sol.name}]  "
              f"v=({r['v_1']:.4f}, {r['v_2']:.4f}, {r['v_3']:.4f})  "
              f"δ2={r['δ_2']:+.4f} δ3={r['δ_3']:+.4f}  P3_est={r['P_3']:+.4f} Q3_est={r['Q_3']:+.4f}")

    model.release()


if __name__ == "__main__":
    main()
