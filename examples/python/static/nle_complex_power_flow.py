"""Static, complex domain, NLE (Newton-Raphson on complex variables): 3-bus power flow.

Model: examples/PowerSystem/cmplx/PF_PV3.dmodl
  - voltages v2, v3 are complex unknowns (Vars [conj=true]: v and conj(v) are both unknowns,
    which keeps the equations holomorphic, so the complex Newton-Raphson method applies),
  - the generator at node 2 is PV with reactive power limits (Limits group),
  - S3_inj is a complex load parameter.

The script solves the base case, then reads and changes the complex load from Python and
solves again (warm start from the previous solution). With the heavy base load the generator
hits Q2 max and runs as PQ; once the load is light enough it holds |v2| = 1.01 again (PV).

    pip install dTwin
    python nle_complex_power_flow.py
"""
import cmath
import math
from pathlib import Path

import dTwin

MODEL = Path(__file__).resolve().parents[2] / "PowerSystem" / "cmplx" / "PF_PV3.dmodl"


def uint_vector(values):
    v = dTwin.UintVector(len(values))
    for i, x in enumerate(values):
        v[i] = x
    return v


def complex_vector(values):
    v = dTwin.ComplexVector(len(values))
    for i, x in enumerate(values):
        v[i] = complex(x)
    return v


def polar(z):
    return f"{abs(z):.4f} /_ {math.degrees(cmath.phase(z)):7.3f} deg"


def main():
    model = dTwin.createComplexStaticModel(dTwin.StaticProblem.NLE, None)
    if not model.initFromFile(str(MODEL)):
        raise SystemExit(f"Cannot load {MODEL}")
    solver = model.getSolverInterface()

    var_names = [str(n) for n in model.getVariableNames()]
    print("unknowns (with internal conjugates):", var_names)

    s3_idx = uint_vector([model.getParameterIndex("S3_inj")])
    q2_idx = uint_vector([model.getParameterIndex("Q2_inj")])  # parameters can be read even if not 'out' 
    out_idx = model.getOutputSymbolIndices()
    out_names = [str(n) for n in model.getOutputSymbolNames(out_idx)]

    reg_idx = uint_vector([model.getParameterIndex("cGen2Reg")])
    for k in range(5):
        model.setParameterValues(reg_idx, complex_vector([1]))  # start each solve with node 2 as PV
        sol = solver.solve()
        res = dict(zip(out_names, model.getOutputSymbolValues(out_idx)))
        s3 = model.getParameterValues(s3_idx)[0]
        print(f"S3={s3.real:+.2f}{s3.imag:+.2f}j  v2={polar(res['v2'])}  v3={polar(res['v3'])}  "
              f"PV on node 2={int(res['cGen2Reg'].real)}  Q2={model.getParameterValues(q2_idx)[0].real:+.4f}  [{sol.name}]")
        if sol != dTwin.Solution.OK:
            break
        model.setParameterValues(s3_idx, complex_vector([s3 * 0.75]))  # reduce the load by 25 %

    model.release()


if __name__ == "__main__":
    main()
