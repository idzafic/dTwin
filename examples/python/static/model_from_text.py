"""A model written as plain text (by a person, a script or an LLM) and solved from Python.

dTwin models are math, not code: the same text can be typed in the dTwin editor, saved as a
.dmodl file or generated on the fly and passed to initFromString(). This makes dTwin a good
target for AI tools: an LLM only has to write equations, if/else and switch/case.

Circuit: voltage source Vs -> resistor R -> diode (Shockley equation) to ground.
A switch/case selects the diode model: ideal exponential, or exponential + series limit.

    pip install dTwin
    python model_from_text.py
"""
import dTwin

MODEL_TEXT = """Header:
	maxIter = 50
	report = Solved
end
Model [type=NL domain=real eps=1e-10 name="Diode with series resistor"]:
Vars [out=true]:
	v_d = 0.6		// diode voltage (initial guess)
	i = 0.001		// loop current
Params:
	Vs = 1			// source voltage (set from Python)
	R = 100			// series resistor [Ohm]
	I_s = 1e-12		// diode saturation current [A]
	n = 1.8			// ideality factor
	V_T = 0.025852	// thermal voltage at 300 K
	model = 0 [type=int]	// 0: Shockley, 1: Shockley with reverse breakdown at V_br
	V_br = 5
	p_d = 0 [out=true]	// diode power (PostProc)
NLEs:
	Vs = R*i + v_d		// Kirchhoff voltage law
	switch:
		case model == 0 -> i = I_s*(exp(v_d/(n*V_T)) - 1)
		default -> i = I_s*(exp(v_d/(n*V_T)) - 1) - I_s*exp(-(v_d + V_br)/V_T)
	end
PostProc:
	p_d = v_d*i
end
"""


def main():
    model = dTwin.createRealStaticModel(dTwin.StaticProblem.NLE, None)
    if not model.initFromString(MODEL_TEXT):
        raise SystemExit("model text has errors (create the model with dTwin.getConsoleLogger() to see them)")
    solver = model.getSolverInterface()

    vs_idx = dTwin.UintVector(1)
    vs_idx[0] = model.getParameterIndex("Vs")
    vs = dTwin.DoubleVector(1)
    out_idx = model.getOutputSymbolIndices()
    names = [str(n) for n in model.getOutputSymbolNames(out_idx)]

    print(f"{'Vs [V]':>7} {'v_d [V]':>8} {'i [mA]':>9} {'p_d [mW]':>9}")
    for v in (0.5, 1, 2, 5, 10):
        vs[0] = v
        model.setParameterValues(vs_idx, vs)
        sol = solver.solve()
        r = dict(zip(names, model.getOutputSymbolValues(out_idx)))
        print(f"{v:7.2f} {r['v_d']:8.4f} {1e3 * r['i']:9.4f} {1e3 * r['p_d']:9.4f}  [{sol.name}]")
    model.release()


if __name__ == "__main__":
    main()
