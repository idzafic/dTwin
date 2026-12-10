"""Dynamic DAE driven step by step from Python: events are applied between integration steps.

Model: examples/PowerSystem/real/dyn/FreqRegPy.dmodl
  - synchronous generator (swing equation, ODEs) with a PI frequency controller (int(...)),
  - nonlinear network equations (NLEs), mechanical power limited with lim(...),
  - SubModel (NL power flow) that computes consistent initial values before t = 0.
The .dmodl file contains NO events. In Python the time loop belongs to you: you can read and
set any parameter (or variable) before calling step(). Here the load P_l is switched:
  t = 1 s : load step from 1 p.u. to 8 p.u.
  t = 10 s: load back to 1 p.u.

Do not use PostProc for events when the model is driven from Python: PostProc runs inside
the solver after every step, while the Python loop is the place where the outside world
(measurements, operators, controllers, an RL agent) talks to the model.

    pip install dTwin            (optional: pip install matplotlib for the plot)
    python dae_events_from_python.py
"""
import time
from pathlib import Path

import dTwin

MODEL = Path(__file__).resolve().parents[2] / "PowerSystem" / "real" / "dyn" / "FreqRegPy.dmodl"
T_END = 20.0
EVENTS = {1.0: -8.0, 10.0: -1.0}   # time -> new value of parameter P_l


def main():
    model = dTwin.createRealDynamicModel(dTwin.DynamicProblem.DAE, None)
    if not model.initFromFile(str(MODEL)):
        raise SystemExit(f"Cannot load {MODEL}")
    solver = model.getSolverInterface()
    if solver.getStepSize() <= 0:
        solver.setStepSize(1e-3)          # dTime was not given in the model header
    dt = solver.getStepSize()
    solver.reset(0.0)                     # runs the SubModel (initial power flow) and prepares the solver

    out_idx = model.getOutputSymbolIndices()
    names = [str(n) for n in model.getOutputSymbolNames(out_idx)]
    pl_idx = dTwin.UintVector(1)
    pl_idx[0] = model.getParameterIndex("P_l")
    pl_val = dTwin.DoubleVector(1)

    t_hist, f_hist, pgm_hist = [], [], []
    n_steps = int(round(T_END / dt))
    pending = sorted(EVENTS.items())
    wall = time.perf_counter()
    for k in range(1, n_steps + 1):
        t = k * dt
        while pending and t >= pending[0][0] - 1e-12:     # event: change a parameter, then step
            pl_val[0] = pending.pop(0)[1]
            model.setParameterValues(pl_idx, pl_val)
            print(f"t={t:6.3f} s  event: P_l = {pl_val[0]}")
        sol = solver.step()                                # one integration step of dt
        if sol != dTwin.Solution.OK:
            raise SystemExit(f"step failed at t={t}: {sol.name}")
        if k % 10 == 0:                                    # report at 100 Hz (every 10 ms)
            r = dict(zip(names, model.getOutputSymbolValues(out_idx)))
            t_hist.append(t); f_hist.append(r["f"]); pgm_hist.append(r["P_gm"])
    wall = time.perf_counter() - wall

    print(f"simulated {T_END} s with dt={dt} s ({n_steps} DAE steps) in {wall:.3f} s "
          f"-> {T_END / wall:.0f}x faster than real time")
    print(f"min frequency {min(f_hist):.3f} Hz, final frequency {f_hist[-1]:.4f} Hz")
    model.release()

    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(8, 5))
    ax[0].plot(t_hist, f_hist); ax[0].set_ylabel("f [Hz]"); ax[0].grid(True)
    ax[1].plot(t_hist, pgm_hist); ax[1].set_ylabel("P_gm [p.u.]"); ax[1].set_xlabel("t [s]"); ax[1].grid(True)
    fig.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
