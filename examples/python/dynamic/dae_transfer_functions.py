"""Dynamic DAE with Laplace transfer functions (TFs) and a set-point change from Python.

Model: examples/Automation/TF_Dorf_E7_7_PID.dmodl (Dorf & Bishop, Example 7.7)
    TFs:  yc/err = (Kd*s^2 + Kp*s + Ki)/s        PID controller
          y/yc   = 1/(s^3 + a1*s^2 + a2*s)        process
    NLEs: err = u - y                             feedback
dTwin converts every transfer function into internal states and solves everything as one DAE.

The script runs the closed loop with several implicit integration methods (the method= attribute
is replaced in the model text before loading) and changes the set point u at t = 1 s.

    pip install dTwin
    python dae_transfer_functions.py
"""
import re
import time
from pathlib import Path

import dTwin

MODEL = Path(__file__).resolve().parents[2] / "Automation" / "TF_Dorf_E7_7_PID.dmodl"


def simulate(text, method, dt, t_end=2.0):
    text = re.sub(r"method=\w+", f"method={method}", text, count=1)
    model = dTwin.createRealDynamicModel(dTwin.DynamicProblem.DAE, None)
    if not model.initFromString(text):
        raise SystemExit("cannot load the model")
    solver = model.getSolverInterface()
    solver.setStepSize(dt)
    solver.reset(0.0)
    u_idx, u_val = dTwin.UintVector(1), dTwin.DoubleVector(1)
    u_idx[0] = model.getParameterIndex("u")
    y_idx = dTwin.UintVector(1)
    y_idx[0] = model.getVariableIndex("y")
    n = int(round(t_end / dt))
    peak, start = 0.0, time.perf_counter()
    for k in range(1, n + 1):
        if abs(k * dt - 1.0) < dt / 2:          # set point change at t = 1 s
            u_val[0] = 0.5
            model.setParameterValues(u_idx, u_val)
        if solver.step() != dTwin.Solution.OK:
            return None
        y = model.getVariableValues()[y_idx[0]]
        if k * dt < 1.0:
            peak = max(peak, y)
    y_end = model.getVariableValues()[y_idx[0]]
    model.release()
    return peak, y_end, time.perf_counter() - start


def main():
    text = MODEL.read_text(encoding="utf-8")
    print(f"{'method':>10} {'dt':>7} {'overshoot':>10} {'y(2 s)':>9} {'wall [ms]':>10}")
    for method in ("Trapezoidal", "RK4", "RK6", "RAD3", "RAD5"):
        for dt in (1e-2, 1e-3):
            r = simulate(text, method, dt)
            if r is None:
                print(f"{method:>10} {dt:7.0e}  failed")
                continue
            peak, y_end, wall = r
            print(f"{method:>10} {dt:7.0e} {100 * (peak - 1):9.3f}% {y_end:9.5f} {1e3 * wall:10.2f}")


if __name__ == "__main__":
    main()
