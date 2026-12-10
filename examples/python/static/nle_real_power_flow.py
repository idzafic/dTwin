"""Static, real domain, NLE (Newton-Raphson): 3-bus power flow with a PV generator and Q limits.

Model: examples/PowerSystem/real/PF_PV_3.dmodl
  - node 1 slack, node 2 PV generator (voltage regulation with Q limits in the Limits group),
    node 3 PQ load.
The script increases the load at node 3 step by step. After each change it calls solve() again,
so every solve starts from the previous solution (warm start). While the generator can hold its
voltage set point it stays PV (cGen2Reg = 1). When it reaches its reactive power limit, the
Limits group switches it to PQ (cGen2Reg = 0) and Q2_inj is fixed at the limit.

    pip install dTwin
    python nle_real_power_flow.py
"""
from pathlib import Path

import dTwin

MODEL = Path(__file__).resolve().parents[2] / "PowerSystem" / "real" / "PF_PV_3.dmodl"


def uint_vector(values):
    """dTwin vectors are created with a size and then filled (they wrap C++ memory)."""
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
    model = dTwin.createRealStaticModel(dTwin.StaticProblem.NLE, None)  # None: no console log
    if not model.initFromFile(str(MODEL)):
        raise SystemExit(f"Cannot load {MODEL}")
    solver = model.getSolverInterface()

    out_idx = model.getOutputSymbolIndices()
    out_names = [str(n) for n in model.getOutputSymbolNames(out_idx)]
    print("output symbols ('out=true'):", out_names)

    # indices of the parameters we will change and read
    par_idx = uint_vector([model.getParameterIndex(n) for n in ("P3_inj", "Q3_inj", "cGen2Reg")])

    print(f"\n{'P3':>6} {'Q3':>6} {'v_2':>8} {'v_3':>8} {'Q2_inj':>8} {'PV?':>4}  solution")
    for p3 in (-0.2, -0.4, -0.6, -0.8, -1.0, -1.2, -1.4):
        q3 = 0.3 * p3
        # new load; the generator starts every solve in voltage regulation (PV) mode,
        # the Limits group decides whether it has to switch to PQ
        model.setParameterValues(par_idx, double_vector([p3, q3, 1.0]))
        sol = solver.solve()
        res = dict(zip(out_names, model.getOutputSymbolValues(out_idx)))
        print(f"{p3:6.2f} {q3:6.2f} {res['v_2']:8.4f} {res['v_3']:8.4f} {res['Q2_inj']:8.4f} "
              f"{int(res['cGen2Reg']):4d}  {sol.name}")

    model.release()


if __name__ == "__main__":
    main()
