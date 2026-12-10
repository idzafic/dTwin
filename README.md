# dTwin: symbolic, model-driven digital twins

**dTwin** is a cross-platform framework for building **digital twins from mathematical models**.
You write the equations of your system (nonlinear algebraic equations, measurement equations,
ODEs, DAEs, Laplace transfer functions) together with `if/else` and `switch/case` logic in a plain
text model file (`.dmodl`). dTwin parses the model, builds the expression trees, derives all
Jacobians symbolically, and solves the problem with Newton-Raphson, Gauss-Newton or implicit
Runge-Kutta methods in native C++. The same model runs in the **desktop application**, from
**Python** (`pip install dTwin`), from the terminal (**modelSolver**) and from **C++** (the **modSolver**
library of [natID](https://github.com/idzafic/natID) with the `sc/IModel.h` interface). Together with the
natID libraries **netOp** (TCP, HTTP and WebSockets) and **natCode** (code-editor controls), dTwin is a
complete toolkit for building digital twin and hardware-in-the-loop applications in C++ and in Python.

<img src="images/IEEE9-01.jpg" alt="dTwin main editor with a dynamic IEEE 9-bus model and its plot configuration" width="1000"/>

---

## Table of contents

1. [What makes dTwin different](#1-what-makes-dtwin-different)
2. [A first example](#2-a-first-example)
3. [Components](#3-components)
4. [Installation](#4-installation)
5. [Problem types and solvers](#5-problem-types-and-solvers)
6. [Integration methods: which one to use](#6-integration-methods-which-one-to-use)
7. [The `.dmodl` model language](#7-the-dmodl-model-language)
8. [Static examples](#8-static-examples)
9. [Dynamic examples](#9-dynamic-examples)
10. [Partial differential equations (1D, 2D, 3D)](#10-partial-differential-equations-1d-2d-3d)
11. [Visualization with `.vmodl`](#11-visualization-with-vmodl)
12. [Results, output streaming and predefined variables](#12-results-output-streaming-and-predefined-variables)
13. [Python package](#13-python-package)
14. [Gymnasium wrapper (reinforcement learning and ML)](#14-gymnasium-wrapper-reinforcement-learning-and-ml)
15. [Digital twins, real time and hardware-in-the-loop](#15-digital-twins-real-time-and-hardware-in-the-loop)
16. [C++ interface: modSolver, IModel.h, natCode and netOp](#16-c-interface-modsolver-imodelh-natcode-and-netop)
17. [modelSolver: terminal solver](#17-modelsolver-terminal-solver)
18. [MATPOWER converters (Python)](#18-matpower-converters-python)
19. [C++ plugins](#19-c-plugins)
20. [Interoperability with AI tools and LLMs](#20-interoperability-with-ai-tools-and-llms)
21. [Repository layout](#21-repository-layout)
22. [How to cite dTwin](#22-how-to-cite-dtwin)
23. [License and contact](#23-license-and-contact)

---

## 1. What makes dTwin different

- **Any model, not a library of predefined blocks.** If a system can be written as equations, it can
  be simulated, estimated and controlled with dTwin. There is no need to wait until a component is
  available in some package: you type the model equations as math and logical expressions
  (`if/else`, `switch/case`, limits, discretization, transfer functions) and dTwin does the rest.
- **Very stable static and dynamic simulations.** Static problems are solved with Newton-Raphson or
  (equality-constrained) Gauss-Newton with symbolic Jacobians. Dynamic problems (DAEs) are solved with
  iterative implicit Runge-Kutta collocation methods of order up to 6 (3-stage Gauss-Legendre),
  A-stable and, for the Radau IIA and Lobatto IIIC families, L-stable.
- **Real and complex domain.** Every static problem (NLE, WLS, EC-WLS) can be solved in real or in
  complex double precision. Complex models keep power system equations short and close to the textbook.
- **Built for digital twins.** The C++ and Python interfaces expose a `step()` method. The application
  owns time synchronization and communication; it reads and sets any parameter or variable between
  steps and compares the model with the outside world. dTwin keeps that loop small and fast, so the
  same model can serve different "palettes" of dTwin apps: monitoring, what-if, estimation, control,
  training of ML agents.
- **Ultra-fast.** A full nonlinear model of a power system with about 1300 nodes (nonlinear power flow
  network, AVR + PSS + governor on every synchronous generator) runs faster than real time with the
  implicit RK2 (trapezoidal) method and a 100 Hz reporting rate. Example: `case1354pegase_dyn.dmodl`
  from this repository (5,828 unknowns, 10 ms step) runs at about 1.2x real time on one core of an
  Apple M1 Max from Python (dTwin.Py 1.2.1). That is fast enough for **hardware-in-the-loop** tests.
- **From 0D to 3D.** Lumped models, but also 1D, 2D and 3D partial differential equations after spatial
  discretization (method of lines), integrated in time with implicit A- and L-stable collocation methods.
  This was tested on the telegrapher's equations (transmission lines).
- **Monte Carlo and studies in the model itself.** Random distributions, statistics collectors and
  repeat loops (`Distribs`, `Stats`, `Repeats`) turn one model into a full study.
- **C++ and Python dTwin apps.** The **modSolver** library of [natID](https://github.com/idzafic/natID)
  gives C++ applications the capability of solving the nonlinear static (NLE, WLS, EC-WLS) and dynamic
  (ODE, DAE) problems defined with dTwin. It is used through the header `sc/IModel.h`
  ([section 16](#16-c-interface-modsolver-imodelh-natcode-and-netop)); Python uses the same core through
  `pip install dTwin`. Once communication with the real world is implemented (in C++ with **netOp**), the
  same model becomes a working digital twin app in C++ or in Python.
- **Hardware-in-the-loop in C++ and Python.** The application calls `step()` at the pace of its own clock
  and exchanges signals with real devices between steps; large models step faster than real time.
- **WebSockets and client-server out of the box (C++).** natID **netOp** contains an asynchronous HTTP
  server, a WebSocket server and a WebSocket client. A twin can run a small web server for **reporting and
  tracking**, **push notifications** to all connected clients (states, alarms, events) and accept
  **method invocations** from clients (set points, switching, what-if runs).
- **Embedded model editors.** The natID **natCode** library provides GUI controls for code editors
  (`gui::CodeEdit`, `gui::CodeEditor`), so your own app can let users write and change `.dmodl` models.
- **AI-friendly.** Models are short, readable text. An LLM writes them as easily as it writes equations,
  and the Python package loads them from a string.
- **Cross-platform native code.** macOS (Apple Silicon and Intel), Windows and Linux.

---

## 2. A first example

A damped pendulum as a **DAE**: the angle is not used, the bob moves in Cartesian coordinates and an
algebraic equation keeps it on the circle. This is the model
[`examples/General/PendulumDAE.dmodl`](examples/General/PendulumDAE.dmodl):

```text
Header:
	startTime = 0.0
	dTime = 1e-3
	endTime = 3.0
	maxIter = 20
	report = Solved
end
Model [type=DAE domain=real method=RK2 name="PendulumModelUsingDAE"]:
Vars [out=true]:
	x = 0.6
	v_x = 0
	y = sqrt(l^2-x^2)		// initial values may be expressions
	v_y = 0
	F = m*g*y/l				// rod force (algebraic variable)
Params:
	l = 1
	m = 1
	g = 9.81
	k = 0					// air resistance
	v = 0 [out=true]		// speed, computed in PostProc
ODEs:
	x' = v_x
	v_x' = -F*x/(m*l) - k*v_x/m
	y' = v_y
	v_y' = g - F*y/(m*l) - k*v_y/m
NLEs:
	x^2 + y^2 = l^2			// the constraint that makes it a DAE
PostProc:
	v = sqrt(v_x^2 + v_y^2)
end
```

Open it in the desktop application and press *Simulate*, or run it from Python:

```python
import dTwin

model = dTwin.createRealDynamicModel(dTwin.DynamicProblem.DAE, None)
model.initFromFile("examples/General/PendulumDAE.dmodl")
solver = model.getSolverInterface()
solver.reset(0.0)

out = model.getOutputSymbolIndices()
names = list(model.getOutputSymbolNames(out))
for k in range(3000):                      # 3 s with dTime = 1 ms
    solver.step()                          # one implicit integration step
    if k % 500 == 0:
        print(dict(zip(names, model.getOutputSymbolValues(out))))
```

The plot comes from the companion visual model
[`PendulumDAE.vmodl`](examples/General/PendulumDAE.vmodl):

```text
Header:
end
Model:
Plots:
	linePlot [xLabel="Time [s]" yLabel="x,y,v,F" name="PendulumDAE"]:
		@x << t
		@y << x [colorL=black colorD=red width=2 name="x"]
		@y << y [colorL=darkGreen colorD=green width=2 name="y"]
		@y << v [width=2 pattern="dash" name="v"]
		@y << F [width=2 pattern="dot" name="F"]
		@cond -> repeat# == 0
	end
end
```

---

## 3. Components

| Component | What it is | Where |
|---|---|---|
| **dTwin desktop application** | Native C++ editor and simulator: syntax-highlighted model editor, templates, examples, plot viewer (zoom, export to image), result table (copy, export to txt/xml), plugin host | [Releases](https://github.com/idzafic/dTwin/releases) |
| **Python package `dTwin`** | `pip install dTwin`: load `.dmodl` models (file or string), solve, step, read and set parameters and variables. Includes a Gymnasium wrapper | [PyPI](https://pypi.org/project/dTwin/), [examples/python](examples/python) |
| **modelSolver** | Terminal solver for `.dmodl` files, for scripting without Python | [github.com/idzafic/modelSolver](https://github.com/idzafic/modelSolver) |
| **modSolver (C++)** | natID library that solves the static (NLE, WLS, EC-WLS; real/complex) and dynamic (ODE, DAE) problems defined with dTwin; used through `sc/IModel.h` | [natID](https://github.com/idzafic/natID), [examplesInCpp](examplesInCpp), [section 16](#16-c-interface-modsolver-imodelh-natcode-and-netop) |
| **natCode (C++)** | natID GUI controls for building code editors (`gui::CodeEdit`, `gui::CodeEditor`, status bar, logger) | [natID](https://github.com/idzafic/natID) |
| **C++ plugins** | Converters with their own GUI that create a main model and a visual model directly in the editor | [Plugin](Plugin), [Plugin/README.md](Plugin/README.md) |
| **MATPOWER converters** | Python scripts: MATPOWER case to power flow, state estimation and dynamic `.dmodl` models | [Converters/PSA](Converters/PSA) |
| **VS Code extension** | Syntax coloring for `.dmodl` / `.vmodl` | [VSCode_Extension](VSCode_Extension) |
| **netOp (C++)** | natID networking: asynchronous TCP, a small HTTP server, WebSocket server and client; client-server twins with web reporting, push notifications and remote method invocation | [natID](https://github.com/idzafic/natID), [section 16.4](#164-client-server-digital-twins-with-netop-http--websockets) |

<img src="images/menuOptions.jpg" alt="Model menu of the dTwin application" width="1000"/>

<img src="images/popOverMenu.jpg" alt="New model from template" width="800"/>

<img src="images/IEEE9-02.jpg" alt="Built-in plot viewer with zoom and export" width="1000"/>

<img src="images/IEEE9-03.jpg" alt="Built-in results table (Res tab) with export to clipboard, txt and xml" width="1000"/>

---

## 4. Installation

### 4.1 Desktop application

Download the archive for your system from [Releases](https://github.com/idzafic/dTwin/releases),
extract it and run the setup. The application ships with templates (*Model → New*) and all
examples of this repository (*Model → Examples*).

On some Windows systems the Microsoft Visual C++ runtime (x64) must be installed first:
[vc_redist.x64.exe](https://aka.ms/vs/17/release/vc_redist.x64.exe).

### 4.2 Python package

dTwin is published on the official Python package index:

```bash
pip install dTwin
```

pip does not update a package that is already installed. To get the newest release (new solvers,
new wheels, the Gymnasium wrapper), upgrade explicitly:

```bash
pip install --upgrade dTwin
```

Check the version:

```bash
python -c "import importlib.metadata as m; print(m.version('dTwin'))"
```

Wheels are built for CPython **3.9 to 3.15**, including the **free-threaded** builds
**3.14t** and **3.15t** (no GIL), on macOS (Apple Silicon and Intel), Windows and Linux.
All native libraries are bundled in the wheel; NumPy is optional.

Gymnasium wrapper (adds `gymnasium` and `numpy`, requires dTwin 1.2.1 or newer):

```bash
pip install --upgrade "dTwin[gym]"
```

Optional packages used by some examples: `pip install matplotlib`.

### 4.3 VS Code extension

Install [`VSCode_Extension/dmodl.vsix`](VSCode_Extension) with *Extensions → … → Install from VSIX*.
It colors keywords, functions and attributes of `.dmodl` and `.vmodl` files.

---

## 5. Problem types and solvers

| `type=` | Problem | Method | Domain | Equation groups |
|---|---|---|---|---|
| `NL` | Set of nonlinear equations (NLE), *n* equations, *n* unknowns | Newton-Raphson with symbolic Jacobian | `real`, `cmplx` | `NLEs` |
| `WLS` | Overdetermined weighted nonlinear equations: (Weighted) Least Squares | Gauss-Newton | `real`, `cmplx` | `WLSEs` |
| `WLS` + `ECs` | Overdetermined weighted equations with equality constraints: Equality-Constrained (Weighted) Least Squares | EC Gauss-Newton (Lagrange multipliers) | `real`, `cmplx` | `WLSEs` + `ECs` |
| `ODE` | Plain ODE, explicit right-hand side | explicit solvers | `real` | `ODEs` |
| `DAE` | Nonlinear DAE: ODEs + algebraic equations + Laplace transfer functions | iterative (implicit) Runge-Kutta, Newton on every step | `real` | `ODEs`, `NLEs`, `TFs` |

**Static problems in the complex domain.** With `domain=cmplx` the unknowns are complex numbers. A
variable group declared with `conj=true` (the default for complex `Vars`) treats *v* and *conj(v)* as
two unknowns, so equations that contain `conj(...)` stay holomorphic and the complex Newton-Raphson /
Gauss-Newton iterations apply directly (Wirtinger calculus). Internal conjugate variables appear with a
`#` prefix (for example `#v2`) in variable lists.

**Weighted least squares.** Every measurement equation in `WLSEs` carries a weight, for example
`[w=w_v] v_1 = V_1`. Typical weights are `1/σ²` of the sensor. Equations that must hold exactly
(zero-injection buses, Kirchhoff laws, known topology) go into `ECs`, which avoids the very large weights
that make the gain matrix ill-conditioned.

**Dynamic problems are real-valued.** ODE and DAE problems are solved in the real domain only.

**Outer loops.** Every static and dynamic problem can have:
`SubModel` (initial values), `PreProc`, `IterPostP`, `BasePostP`, `Limits`, `PostProc`, `ReInit`
and `Repeats` (see [section 7](#7-the-dmodl-model-language)).

---

## 6. Integration methods: which one to use

The method is selected with the `method` attribute of the `Model`, for example
`Model [type=DAE domain=real method=RAD5]`. The value in the **method** column is what you type.

```text
 method        s  p   Family           R(z)   A-stable  L-stable  Remarks
 -----------------------------------------------------------------------------------------------------
 Euler         -  -   -                -      -         -         no tableau: explicit Euler, handled outside
 Trapez(oidal) -  -   -                -      -         -         no tableau: implicit trapezoid, handled outside
   or TR
 RK2           -  -   -                -      -         -         no tableau: alias of Trapezoidal

 RK2Midpoint   2  2   explicit RK      poly   no        no        Butcher Sec. 32, explicit midpoint
 RK2Heun       2  2   explicit RK      poly   no        no        Butcher Sec. 32, explicit trapezoid

 RK4           2  4   Gauss-Legendre   (2,2)  yes       no        Butcher Sec. 342, p = 2s (implicit, iterative)
 RK6           3  6   Gauss-Legendre   (3,3)  yes       no        Butcher Sec. 342, p = 2s (implicit, iterative)

 LOBA2         2  2   Lobatto IIIA     (1,1)  yes       no        Butcher Sec. 344, p = 2s-2 (trapezoidal rule)
 LOBA4         3  4   Lobatto IIIA     (2,2)  yes       no        Butcher Sec. 344, p = 2s-2
 LOBA6         4  6   Lobatto IIIA     (3,3)  yes       no        Butcher Sec. 344, p = 2s-2

 LOBB2         2  2   Lobatto IIIB     (1,1)  yes       no        Butcher Sec. 344, p = 2s-2
 LOBB4         3  4   Lobatto IIIB     (2,2)  yes       no        Butcher Sec. 344, p = 2s-2
 LOBB6         4  6   Lobatto IIIB     (3,3)  yes       no        Butcher Sec. 344, p = 2s-2

 LOBC2         2  2   Lobatto IIIC     (0,2)  yes       yes       Butcher Sec. 344, p = 2s-2, L-stable
 LOBC4         3  4   Lobatto IIIC     (1,3)  yes       yes       Butcher Sec. 344, p = 2s-2, L-stable
 LOBC6         4  6   Lobatto IIIC     (2,4)  yes       yes       Butcher Sec. 344, p = 2s-2, L-stable

 RAD1          1  1   Radau IIA        (0,1)  yes       yes       Butcher Sec. 344, p = 2s-1 (implicit Euler)
 RAD3          2  3   Radau IIA        (1,2)  yes       yes       Butcher Sec. 344, p = 2s-1
 RAD5          3  5   Radau IIA        (2,3)  yes       yes       Butcher Sec. 344, p = 2s-1
```

*s* = number of stages, *p* = order, *R(z)* = degree of the (numerator, denominator) of the stability
function. Section numbers refer to J. C. Butcher, *Numerical Methods for Ordinary Differential Equations*.

### 6.1 What the columns mean

- **Order *p*.** The global error behaves like *O(h^p)* for smooth solutions. Halving the step of a
  4th-order method reduces the error about 16 times.
- **A-stable.** The method is stable for every stable linear mode, whatever the step size. Stiff
  problems (fast and slow dynamics together) can be integrated with a step chosen for accuracy, not for
  stability. Explicit methods need *h < C/|λ_max|*.
- **L-stable.** A-stable and, in addition, *R(z) → 0* for *z → -∞*: very fast modes that the step cannot
  resolve are damped out in one step instead of ringing. Important for stiff DAEs, switching events,
  discontinuous inputs and inconsistent initial values. The (0,1), (1,2), (2,3), (0,2), (1,3), (2,4)
  rational functions above have a numerator of lower degree than the denominator, which is exactly
  this property.
- **Symmetric methods** (Gauss-Legendre, Lobatto IIIA/IIIB, trapezoidal) have *|R(iω)| = 1*: they do not
  add numerical damping to oscillations. This is ideal for conservative systems and electromechanical
  oscillations, and a weakness for very stiff transients that should decay.
- **Stage order.** In very stiff problems and DAEs the observed order can drop to about the stage order
  (order reduction). Radau IIA keeps a high stage order and is the most robust choice for stiff DAEs.

### 6.2 Recommendations

| Situation | Recommended | Why |
|---|---|---|
| Large power system or network DAE, digital twin or HIL in real time | `RK2` / `Trapezoidal` | one implicit stage, 2nd order, A-stable, no damping of electromechanical modes, the cheapest step. The standard in power system simulation |
| General smooth DAE where accuracy matters (control loops, mechanics, transfer functions) | `RK4` (Gauss, 2 stages) | 4th order with only 2 stages, A-stable, no numerical damping |
| High accuracy with larger steps, long simulations of oscillatory or conservative systems (orbits, Hamiltonian mechanics) | `RK6` (Gauss, 3 stages) | 6th order, symplectic, energy and phase are preserved over long horizons |
| Stiff ODEs and DAEs (chemical kinetics, circuits with parasitic elements, fast controllers, PDE discretizations) | `RAD5` (or `RAD3` for cheaper steps) | L-stable with high stage order: fast transients are damped without spurious oscillations, minimal order reduction |
| Very stiff problems where robustness beats accuracy, inconsistent initial values, many discontinuities | `RAD1` (implicit Euler) | 1st order but maximal damping and simplest Newton problem |
| Stiff problems that need nodes at both ends of the step (outputs and events exactly at *t_n* and *t_n + h*) | `LOBC4`, `LOBC6` | L-stable with endpoint collocation nodes (lower stage order than Radau) |
| Boundary value type problems and collocation on both step ends, smooth non-stiff dynamics | `LOBA4`, `LOBA6` | endpoint nodes, high stage order, no damping. `LOBA2` is the trapezoidal rule |
| Partitioned mechanical systems (positions with IIIA, momenta with IIIB) | `LOBB*` together with `LOBA*` | IIIA/IIIB form symplectic partitioned pairs. Lobatto IIIB alone is not recommended for DAEs |
| Teaching, comparison, non-stiff ODEs with cheap right-hand sides | `RK2Midpoint`, `RK2Heun`, `Euler` | explicit, no Newton iterations, but the step is limited by stability |
| Plain `type=ODE` models | explicit solver | for non-stiff ODEs only. For stiff ODEs declare `type=DAE` (an ODE is a DAE without algebraic equations) and use an implicit method |

Rules of thumb:

1. Start with `RK2` for large networks and real time, `RK4` for everything else.
2. If the solution shows fast oscillations that should not be there, or the step has to be very small
   for convergence, the problem is stiff: switch to `RAD5`, `RAD3` or `LOBC4`.
3. If long-term energy or phase matters (undamped oscillations), use a Gauss method (`RK4`, `RK6`).
4. Higher order is worth it when you can enlarge the step. Each step of `RK6`/`RAD5` costs about three
   times a `RK2` step (3 coupled stages).

Example: [`examples/General/StiffODE`](examples/General/StiffODE) contains the Prothero-Robinson problem
`y' = -λ(y - cos t) - sin t` with λ = 10⁴. The explicit `type=ODE` version blows up for *h = 0.1*,
while the `type=DAE` version with an implicit method follows `cos t` with any step size.
[`examples/python/dynamic/dae_transfer_functions.py`](examples/python/dynamic/dae_transfer_functions.py)
runs the same closed loop with several methods and step sizes and prints the cost of each.

---

## 7. The `.dmodl` model language

A model file has a `Header` and one `Model`. The model is a sequence of **groups** (sections). Every
group starts with its name and a colon, and the model ends with `end`. Comments start with `//`.
Indentation is free (tabs are used by convention). Several declarations can share one line when
they are separated with `;`.

### 7.1 Overall structure

```text
Header:
	maxIter = 50
	report = Solved
	startTime = 0; dTime = 1e-3; endTime = 10		// dynamic problems only
end

Model [type=DAE domain=real method=RK4 eps=1e-6 name="My model"]:
Vars [out=true]:		// unknowns: name = initial value (optional, may be an expression)
Params:				// parameters: name = value or expression
Consts:				// constants
DataSets:			// external data (txt, sqlite, ODBC)
Samplers:			// time series sampling from DataSets
Distribs:			// random distributions for rnd(...)
Stats:				// statistics collectors
SubModel [...]:		// nested model for initial values
	...
end
ReInit:				// reset parameters before each repetition (reInit=true)
PreProc:			// before solving (each repetition / each time step)
NLEs:				// nonlinear equations
WLSEs:				// weighted measurement equations
ECs:				// equality constraints
ODEs:				// differential equations
TFs:				// Laplace transfer functions
IterPostP:			// after every Newton / Gauss-Newton iteration
BasePostP:			// after the base (inner) problem converges
Limits:				// outer loop: limit checks, regime switching
PostProc:			// after the solution (each repetition / each time step)
Repeats:			// repeat loop: change parameters and call 'repeat'
end
```

Only the groups that a model needs are written. Unknown symbols are reported by the editor with their
line numbers.

### 7.2 Execution order

Static problems (`NL`, `WLS`):

```text
SubModel(s) solved once
repeat loop  (Repeats)
│  ReInit                       only when Model [reInit=true]
│  PreProc
│  outer loop  (Limits)
│  │  inner loop  (Newton-Raphson / Gauss-Newton)
│  │  │  NLEs / WLSEs + ECs
│  │  │  IterPostP              after every iteration
│  │  BasePostP                 after the inner loop converged
│  │  Limits                    if any limit changed something -> next outer iteration
│  PostProc
│  Repeats                      'repeat' starts the next repetition
```

Dynamic problems (`ODE`, `DAE`):

```text
SubModel(s) solved once (consistent initial values, for example an initial power flow)
for every time step t -> t + dTime
│  PreProc                      inputs, sample(...) of measured data
│  implicit RK step: Newton iterations on all stages (ODEs + NLEs + TFs)
│  PostProc                     events (switching, faults, load steps), derived outputs
```

### 7.3 Header

| Key | Meaning | Default / values |
|---|---|---|
| `maxIter` | maximum Newton / Gauss-Newton iterations (per step for dynamic problems) | integer |
| `report` | what is reported in the result table | `Solved` (final solution only), `All` (also non-solved cases and iterations), `AllDetails` (everything + debug information) |
| `maxReps` | maximum number of repetitions of the `Repeats` loop | `-1` = no limit |
| `startTime`, `dTime`, `endTime` | simulation start, integration step, end (ODE, DAE) | seconds |
| `outToTxt` | stream all output (`out`) symbols to a text file while solving | `true` / `false` |
| `txtFile` | name of that text file | used only with `outToTxt = true` |

### 7.4 Model attributes

| Attribute | Values |
|---|---|
| `type` | `NL`, `WLS`, `ODE`, `DAE` |
| `domain` | `real` (default), `cmplx` |
| `method` | integration method (dynamic problems), see [section 6](#6-integration-methods-which-one-to-use) |
| `eps` | convergence tolerance (max mismatch) |
| `name` | display name |
| `reInit` | `true`: run `ReInit` and restart from the initial values for every repetition |
| `simplify` | `true`: simplify expression trees before solving (large generated models) |
| `pivot` | sparse factorization pivoting, for example `Markowitz`, `Diagonal` |

### 7.5 Variables and parameters

```text
Vars [out=true]:			// group attribute: all variables are output symbols
	δ_2 = δ_1; v_2 = v_1		// initial values can reference parameters
	regI				// no initial value: 0 (or computed by a SubModel)
	t = 1 [out=false]		// per-symbol attributes override group attributes
Params:
	g = 9.81
	C = sqrt((pi^2*D^5)/(8*f*rho*L))	// expressions of other parameters
	cGen2Reg = true [type=bool out=true]	// logical flag
	LTC_pos = 0 [type=int out=true]		// integer
	phiSlack = pi/4 [type=real]		// real parameter inside a complex model
	P_1 [out=true]				// computed later (PostProc)
```

- `out=true` on the group (`Vars [out=true]`, `Params [out=true]`) or on single symbols decides what is
  shown in the result table, plotted, streamed to files and returned by `getOutputSymbol...` in Python.
- Names can use Unicode and Greek letters (`δ_2`, `ω_g`, `θ_offDiag`). In the editor, typing a LaTeX-like
  markup (`\delta`, `\omega`, `\theta`, `\int`, …) inserts the symbol.
- `[type=bool|int|real]` sets the type of a parameter. In complex models, `[type=real]` keeps a
  parameter real.
- In complex models `Vars [conj=true]` (default) adds the conjugates as unknowns.
- Complex literals use `i`: `z12 = 0.005+0.03i`, `v1 = 1.01*e^(1i*2*pi/3)`. Parts are accessible with
  `real(...)`, `imag(...)`, or by assignment to `S.imag` / `S.real`.

### 7.6 Equations

```text
NLEs:
	x^x + ln(y) = k*x + n + y*-0.2		// any side can hold expressions
	Q12 = sign(p1-p2)*C*sqrt(abs(p1-p2))	// explicit assignment is also an equation
WLSEs:
	[w=w_br]  v_1^2*g_12 - v_1*v_2*(g_12*cos(δ_1-δ_2) + b_12*sin(δ_1-δ_2)) = P_12
	[w=w_v]   v_1 = V_1
ECs:
	aY21*v_1*cos(θ_21+δ_1) + v_2*aY22*cos(θ_22+δ_2) + aY23*v_3*cos(θ_23+δ_3) = 0
ODEs:
	δ_g' = ω_g						// x' = f(...)
	ω_g' = (P_gm - P_ge)/(H*ω_g)
	regI = Ki*int(ω_ref - ω_g)		// integrator: regI = Ki ∫(ω_ref - ω_g) dt  (∫ also works)
TFs:
	yc/err = (Kd*s^2 + Kp*s + Ki)/s		// output/input = transfer function in s
	y/yc = 1/(s^3 + a1*s^2 + a2*s)
```

- `TFs` accept proper and improper rational transfer functions in the Laplace variable `s`. dTwin
  turns them into internal states and integrates them together with the rest of the DAE.
- Equations may be placed inside `if/else` and `switch/case`: the active equation set changes with the
  logical state, while the number of equations stays the same (regime switching, PV/PQ buses, tap
  changers, IBR droop curves).

### 7.7 Logic

```text
	if cGen2Reg:
		v_2 = V2_sp					// voltage regulation (PV bus)
	else:
		-v_2^2*aY22*sin(θ_22) + ... = Q2_inj	// fixed reactive power (PQ bus)
	end

	switch:
		case v_2 < V_reg_min -> Q2_inj = cLim*S_ibr_rating
		case v_2 < V_dead_min -> Q2_inj = cLim*S_ibr_rating + k1*(v_2 - V_reg_min)
		case v_2 > V_reg_max -> Q2_inj = -cLim*S_ibr_rating
		case v_2 > V_dead_max -> Q2_inj = k2*(v_2 - V_dead_max)
		default -> Q2_inj = 0
	end

	if (t >= 0.5) and (t < 0.7):			// logical operators: and, or; comparisons < <= > >= == !=
```

`case` branches are checked in order; the first true one is used.

### 7.8 Processing groups

| Group | Runs | Typical use |
|---|---|---|
| `PreProc` | before solving (each repetition, each time step) | add sensor noise, sample measured data, set inputs |
| `IterPostP` | after every iteration (`[alwaysOn=true]` keeps it active) | quantities needed by `Limits`, debugging the iteration path |
| `BasePostP` | after the inner (base) problem converged | quantities computed once per outer iteration |
| `Limits` | outer loop | limit checks: change flags/parameters; dTwin re-solves until no limit acts |
| `PostProc` | after the solution | derived outputs, statistics; in dynamic models: **events** |
| `ReInit` | before each repetition when `reInit=true` | reset parameters for the next repetition |
| `Repeats` | after `PostProc` | change parameters and call `repeat` (sweeps, continuation, Monte Carlo) |

Assignments in these groups support `=`, `+=`, `-=`, `*=`, `/=`.

**Limits** are organized in named groups. A `signal` attribute marks why the limit acted
(`TooLow`, `TooHigh`, `Rounding`) and is shown in the detailed report:

```text
Limits:
	group [name="Gen2" enabled=true]:
		if cGen2Reg:
			Q2_inj = -v_2^2*aY22*sin(θ_22) + v_2*(aY21*v_1*sin(δ_2-θ_21-δ_1) + aY23*v_3*sin(δ_2-θ_23-δ_3))
			if Q2_inj <= Q2_inj_min [signal=TooLow]:
				cGen2Reg = false		// PV -> PQ at the lower limit
				Q2_inj = Q2_inj_min
			else:
				if Q2_inj >= Q2_inj_max [signal=TooHigh]:
					cGen2Reg = false	// PV -> PQ at the upper limit
					Q2_inj = Q2_inj_max
				end
			end
		end
	end
```

### 7.9 SubModels

A `SubModel` is a complete model (any `type`) nested inside the main model. It is solved first, and
its `PostProc` writes results into the main model with `@main.name`. This is how dynamic models get
consistent initial values (a power flow before a transient simulation):

```text
SubModel [type=NL domain=real eps=1e-6 copyPars=12 name="PF Subproblem for DAE"]:
	Vars:
		δ_l = 0
		v_l = V_gref
	Params:
		δ_g = 0
		P_ge = 0
	NLEs:
		v_l^2*G22 + v_l*v_g*(G12*cos(δ_l-δ_g) + B12*sin(δ_l-δ_g)) = P_l
		-v_l^2*B22 + v_l*v_g*(G12*sin(δ_l-δ_g) - B12*cos(δ_l-δ_g)) = Q_l
	PostProc:
		P_ge = v_g^2*G11 + v_l*v_g*(G12*cos(δ_g-δ_l) + B12*sin(δ_g-δ_l))
		@main.P_ge = P_ge			// transfer initial values to the main model
		@main.P_gm = P_ge
		@main.δ_l = δ_l
		@main.v_l = v_l
end
```

`copyPars=n` copies the first *n* parameters of the main model into the submodel (`-1`: all of them).

### 7.10 Random distributions and statistics

```text
Distribs:
	g1 [type=Gauss mean=0 dev=0.03 width=0.1]	// width: total width of the truncation interval
	u1 [type=Uniform min=2 max=3]
Stats:
	stat									// statistics collector
PreProc:
	P3_inj = P3_real + rnd(g1)				// a new random sample in every repetition
PostProc:
	stat << abs(P3_est-P3_real) << abs(Q3_est-Q3_real)	// push samples
	minVal = smin(stat); maxVal = smax(stat)
	avgVal = avg(stat); varVal = var(stat); devVal = dev(stat)
```

| `type=` | Attributes |
|---|---|
| `Uniform` | `min`, `max` |
| `Gauss` | `mean`, `dev`, optional `width` (truncation interval centered at `mean`) |
| `LogGauss` | `mean`, `dev` of the underlying normal distribution |
| `Bernoulli` | `p` |
| `Poisson` | `lambda` |
| `Expo` | `lambda` |
| `Gamma` | `alpha` (shape), `beta` (scale) |
| `ChiSqr` | `k` |
| `Student` | `n` |

### 7.11 External data: DataSets and Samplers

Measured time series (for example accelerometer records) can drive a model:

```text
DataSets:
	// conn: full path, or $ModLoc (model folder), $AppRes (application resources), $Home (home folder);
	//       for ODBC the full connection string
	dsAccell [type=txt conn="$ModLoc/EQ_Petrovac_01.dacc" data="SELECT time, xAcc as ag"]
Samplers:
	accell [ds=dsAccell param="time" outVals="ag"] -> a_g
PreProc:
	sample(accell, t)		// interpolates the data at time t into parameter a_g
```

The earthquake plugin ([Plugin/README.md](Plugin/README.md)) generates exactly this.

### 7.12 Functions and constants

| Function | Meaning |
|---|---|
| `sin cos tg asin acos atg` | trigonometric (`tg` = tangent, `atg` = arc tangent) |
| `sinh cosh tgh asnh acsh atgh` | hyperbolic and inverse hyperbolic |
| `exp ln log sqrt sqr abs sign` | `ln` natural, `log` base 10, `sqr(x)` = x² |
| `atg2(x, y)` | angle of the point (x, y), i.e. atan2(y, x); `atg2(z)` = angle of complex z |
| `min(a, b)`, `max(a, b)` | minimum, maximum |
| `lim(x, lo, hi)` | saturation (limiter) |
| `int(x)` or `∫(x)` | time integral (dynamic models) |
| `round(x, n)` | round to *n* decimals |
| `disc(x, x0, step)` | discretize: x0 + round((x - x0)/step)·step (tap changers, quantization) |
| `rnd(g)` | random sample from distribution `g` |
| `smin smax avg var dev` | minimum, maximum, average, variance, standard deviation of a `Stats` collector |
| `sample(sampler, t)` | sample a time series |
| `conj real imag cabs rtop ptor` | complex domain: conjugate, parts, magnitude, rectangular↔polar |
| `pi` or `π`, `e` | constants |

---

## 8. Static examples

All examples are in [`examples`](examples) and in the application menu *Model → Examples*. Python
scripts that drive the same models are in [`examples/python/static`](examples/python/static).

### 8.1 Real NLE with limits: power flow with a PV generator

[`examples/PowerSystem/real/PF_PV_3.dmodl`](examples/PowerSystem/real/PF_PV_3.dmodl): three buses in
polar coordinates. Bus 2 holds its voltage (PV) until its reactive power reaches a limit, then the
`Limits` group switches it to PQ (the model is listed in [section 7.7](#77-logic) and
[7.8](#78-processing-groups)). The `.vmodl` plots the voltage and the regulation flag per iteration
(`totIter#`), so you can see the outer loop at work.

Python ([`nle_real_power_flow.py`](examples/python/static/nle_real_power_flow.py)) sweeps the load:

```text
    P3     Q3      v_2      v_3   Q2_inj  PV?  solution
 -0.20  -0.06   1.0100   1.0072   0.4150    1  OK
 -0.40  -0.12   1.0096   1.0039   0.5000    0  OK
 -0.60  -0.18   1.0066   0.9980   0.5000    0  OK
```

Related: [`IBR_DefVar_Switch.dmodl`](examples/PowerSystem/real/IBR_DefVar_Switch.dmodl) (inverter
volt-var curve with `switch/case` inside the NLEs), [`LTC3nSw.dmodl`](examples/PowerSystem/real/LTC3nSw.dmodl)
(tap changer: continuous solution, then `disc(...)` rounding to the tap step in `Limits`),
[`Pipes.dmodl`](examples/MechanicalEngineering/Pipes.dmodl) (water network),
[`NL01.dmodl`](examples/General/NL01.dmodl) (two nonlinear equations with `x^x`).

### 8.2 Complex NLE: power flow with complex voltages

[`examples/PowerSystem/cmplx/PF_PV3.dmodl`](examples/PowerSystem/cmplx/PF_PV3.dmodl):

```text
Model [type=NL domain=cmplx name="PF With Regulating Generator And Its Limits"]:
Vars [conj=true out=true]:
	v2 = v1
	v3 = v1
Params:
	cGen2Reg = true [type=bool out=true]
	v1 = 1.01*e^(1i*2*pi/3)
	z12 = 0.005+0.03i; z23 = 0.005+0.03i
	y21 = 1/z12; y23 = 1/z23; y22 = y21+y23; y33 = y23
	P2_inj = 0.2; Q2_inj = 0; S3_inj = -2-1i
	Q2_inj_min = -1; Q2_inj_max = 1.4; V2_sp = 1.01
NLEs:
	v2*conj(y22*v2-y21*v1-y23*v3) + conj(v2)*(y22*v2-y21*v1-y23*v3) = 2*P2_inj
	if cGen2Reg:
		v2*conj(v2) = V2_sp^2
	else:
		v2*conj(y22*v2-y21*v1-y23*v3) - conj(v2)*(y22*v2-y21*v1-y23*v3) = 2i*Q2_inj
	end
	v3*conj(y33*v3-y23*v2) = S3_inj
	conj(v3)*(y33*v3-y23*v2) = conj(S3_inj)
Limits:
	group [name="Gen2"]:
		if cGen2Reg:
			Q2_inj = imag(v2*conj(y22*v2-y21*v1-y23*v3))
			if Q2_inj <= Q2_inj_min [signal=TooLow]:
				cGen2Reg = false; Q2_inj = Q2_inj_min
			else:
				if Q2_inj >= Q2_inj_max [signal=TooHigh]:
					cGen2Reg = false; Q2_inj = Q2_inj_max
				end
			end
		end
	end
PostProc:
	Q2_inj = imag(v2*conj(y22*v2-y21*v1-y23*v3))
end
```

The visual model plots `abs(v2)`, `abs(v3)` and `atg2(v3)*180/pi`: expressions are allowed in plots.
Python: [`nle_complex_power_flow.py`](examples/python/static/nle_complex_power_flow.py).
More: [`NL01Cmplx.dmodl`](examples/General/NL01Cmplx.dmodl), [`PF_TC.dmodl`](examples/PowerSystem/cmplx/PF_TC.dmodl),
IEEE 9/30/118/300 in [`examples/PowerSystem/cmplx`](examples/PowerSystem/cmplx).

### 8.3 With `Repeats`: continuation power flow (P-V curve)

[`PF_PV3_CPF.dmodl`](examples/PowerSystem/cmplx/PF_PV3_CPF.dmodl) increases the load after every
solution until the power flow has no solution (voltage collapse), and resets the generator state for each
repetition with `ReInit`:

```text
Model [type=NL reInit=true domain=cmplx name="PF With PV Regulating Generator And Its Limits"]:
...
ReInit:					// run before every repetition (reInit=true)
	cGen2Reg = true
	S2_inj = 0.2+0i
IterPostP [alwaysOn=true]:
	if cGen2Reg:
		S2_inj.imag = imag(v2*conj(y22*v2-y21*v1-y23*v3))
	end
...
Repeats:				// repeat until the problem cannot be solved
	S3_inj -= 0.02+0.01i
	repeat
end
```

Its `.vmodl` draws the nose curve with `@x << abs(S3_inj)` and `@cond -> solState# == @solOk#`
(only converged repetitions are plotted).

### 8.4 WLS: state estimation

[`SE_NE_3.dmodl`](examples/PowerSystem/real/SE_NE_3.dmodl): 5 unknowns, 8 weighted measurements.

```text
Model [type=WLS domain=real name="AburExposito_"]:
Vars [out=true]:
	δ_2 = δ_1; δ_3 = δ_1; v_1 = 1; v_2 = 1; v_3 = 1
Params:
	w_inj = 1/0.01^2; w_br = 1/0.008^2; w_v = 1/0.004^2	// 1/σ²
	...
WLSEs:
	[w=w_br]	v_1^2*g_12-v_1*v_2*(g_12*cos(δ_1-δ_2)+b_12*sin(δ_1-δ_2)) = P_12
	[w=w_inj]	v_2^2*G_22-v_2*v_1*(...)-v_2*v_3*(...) = P_2_meas
	[w=w_v]		v_1 = V_1
	...
PostProc:
	P_3 = v_3^2*G_33 - ...	// estimated injections from the estimated state
end
```

Python: [`wls_real_state_estimation.py`](examples/python/static/wls_real_state_estimation.py) streams new
noisy measurement snapshots into the model and re-estimates after each one.

### 8.5 EC-WLS in the real and in the complex domain

Zero-injection buses go into `ECs`:

```text
Model [type=WLS domain=real name="Three nodes"]:			Model [type=WLS domain=cmplx name="SE_EC"]:
...															...
WLSEs:														WLSEs:
	[w=w_inj] v_3^2*aY33*cos(θ_33) + ... = P3_inj			[w=w_v]   v1 = v1_cm
	[w=w_inj] -v_3^2*aY33*sin(θ_33) + ... = Q3_inj			[w=w_v]   conj(v1) = conj(v1_cm)
	[w=w_v]   v_1 = v1_meas								[w=w_inj] v3*conj(y33*v3-y23*v2) = S3_inj
	[w=w_v]   v_2 = v2_meas								[w=w_inj] conj(v3)*(y33*v3-y23*v2) = conj(S3_inj)
	[w=w_v]   v_3 = v3_meas								[w=w_v]   v2*conj(v2) = v2_meas^2
ECs:														[w=w_v]   v3*conj(v3) = v3_meas^2
	aY21*v_1*cos(θ_21+δ_1) + ... = 0						ECs:
	aY21*v_1*sin(θ_21+δ_1) + ... = 0							y22*v2-y21*v1-y23*v3 = 0
end															conj(y22*v2-y21*v1-y23*v3) = 0
															end
```

Both give the same state ([`ec_wls_state_estimation.py`](examples/python/static/ec_wls_state_estimation.py)):

```text
real EC-WLS    [OK]  v_1=+1.00000  δ_2=-0.02896  v_2=+0.98427  δ_3=-0.05883  v_3=+0.96939
complex EC-WLS [OK]  v1=1.00000/_+45.000°  v2=0.98427/_+43.341°  v3=0.96939/_+41.629°
```

(The complex model places the slack angle at 45°; −0.02896 rad = −1.659°.)

### 8.6 Distributions, statistics and Monte Carlo

[`SE_NE_3_WithNoiseAndStats.dmodl`](examples/PowerSystem/real/SE_NE_3_WithNoiseAndStats.dmodl) adds
Gaussian sensor noise in `PreProc` and collects estimation errors in `Stats`.
[`SE_NE_3_MonteCarlo.dmodl`](examples/PowerSystem/real/SE_NE_3_MonteCarlo.dmodl) wraps it in a double
loop written with `Repeats`:

```text
Repeats:		//simulate for loop with iReps and jReps
	if jReps <= 20:
		iReps += 1
		if iReps > 10:
			iReps = 1
			jReps += 1
		end
		repeat
	end
```

200 estimations with fresh noise take about 2 ms
([`monte_carlo_repeats.py`](examples/python/static/monte_carlo_repeats.py)). The complex version is
[`cmplx/SE_NE_3_MonteCarlo.dmodl`](examples/PowerSystem/cmplx/SE_NE_3_MonteCarlo.dmodl).

---

## 9. Dynamic examples

### 9.1 ODE

[`PendulumODE.dmodl`](examples/General/PendulumODE.dmodl):

```text
Model [type=ODE name="Pendulum using direct ODE solver"]:
Vars [out=true]:
	theta = pi/6
	omega = 0
Params:
	l = 1; m = 1; g = 9.81; k = 0
ODEs:
	theta' = omega
	omega' = -g*sin(theta)/l - k*omega/(m*l)
end
```

Also: [`RLCWithStepODE.dmodl`](examples/ElectricalEngineering/RLCWithStepODE.dmodl),
[`RLCWithSineGenODE.dmodl`](examples/ElectricalEngineering/RLCWithSineGenODE.dmodl).

### 9.2 DAE with transfer functions and limiters

[`TF_Dorf_E760_PD_Disk_WithLimit.dmodl`](examples/Automation/TF_Dorf_E760_PD_Disk_WithLimit.dmodl), a
disk drive position control loop (Dorf & Bishop, Example 7.60) with a saturated actuator:

```text
Model [type=DAE domain=real method=RK6 name="Dorf Example 7.60"]:
Vars:
	err [out=true]; yc; yclim [out=true]; ym; ul; y [out=true]
Params:
	u = 1 [out=true]; Kp = 91.3; Kd = 91.3; Td = 0
TFs:
	yc/err = Kp + Kd*s				// PD controller
	ym/yclim = 5000/(s+1000)		// motor coil
	y/ul = 1/(s^2+20*s)				// load
NLEs:
	err = u - y						// negative feedback
	yclim = lim(yc, -300000, 300000)	// limiter
	ul = ym - Td
end
```

Other limits in dynamic models: `P_gm = lim(Kp*(ω_ref-ω_g) + regI, Pgm_min, Pgm_max)` in
[`FreqReg.dmodl`](examples/PowerSystem/real/dyn/FreqReg.dmodl). TFs, ODEs and NLEs can be mixed
([`TF_Dorf_E7_7_PID_DAE_Mix.dmodl`](examples/Automation/TF_Dorf_E7_7_PID_DAE_Mix.dmodl)).

### 9.3 Events with `PostProc` (desktop application and modelSolver)

In a model that is simulated from start to end (desktop app, modelSolver), events are written in
`PostProc`, which runs after every time step:

```text
PostProc:
	if t < 1:				// earthquake: external force active during the first second
		F_ext = F_0*cos(Ω*t)
	else:
		F_ext = 0
	end
```

([`Quake2DAE.dmodl`](examples/MechanicalEngineering/Quake2DAE.dmodl)), or a load that is disconnected
at 0.5 s and reconnected at 6 s in the IEEE 9-bus system with AVR and governors
([`IEEE9_WithReg.dmodl`](examples/PowerSystem/real/dyn/IEEE9_WithReg.dmodl)):

```text
PostProc:
	if t >= 0.5:
		if t < 6:
			P_load5 = 0			// disconnect load 5
		else:
			P_load5 = 1.25		// reconnect load 5
		end
	end
```

PostProc can also keep angles in range (`if δ_g > π: δ_g -= 2*π end`) or compute derived outputs
(`f = 50*ω_g`).

### 9.4 Initialization with a SubModel

[`FreqReg.dmodl`](examples/PowerSystem/real/dyn/FreqReg.dmodl) (generator, PI frequency controller,
network, load step) computes its initial state with an NL `SubModel` (listed in
[section 7.9](#79-submodels)). The `.vmodl` shows the frequency with bands for the allowed range:

```text
linePlot [minY=47 maxY=52.5 xLabel="Time [s]" yLabel="Frequency [Hz]" name="System frequency"]:
	hBand@ -> 50*ω_ref [width=4 colorL=lightGray colorD=obsidianGray minX=0 maxX=5 name="Safe range"]
	hLine@ -> 48.5*ω_ref [width=3 colorL=darkBlue colorD=blue pattern=dot name="f_min" minX=0 maxX=20]
	hLine@ -> 51.5*ω_ref [width=3 colorL=darkRed colorD=red pattern=dot name="f_max" minX=0 maxX=20]
	@x << t
	@y << 50*ω_g [colorL=darkGreen colorD=yellow width=2 name="f [Hz]"]
	@cond -> repeat# == 0
end
```

### 9.5 Larger systems

- [`examples/PowerSystem/Dynamics`](examples/PowerSystem/Dynamics): IEEE 9 with AVR and governor
  (initial and optimized tuning), and 4, 9, 30, 57, 60 (Nordic), 89, 118 bus dynamic models.
- [`examples/PowerSystem/DynModels_MATPOWER`](examples/PowerSystem/DynModels_MATPOWER): models generated
  by the MATPOWER converter up to `case1354pegase` in four variants: power flow formulation (`PF*`) or
  admittance formulation (`Y*`), with or without generator limits.
- [`examples/MechanicalEngineering`](examples/MechanicalEngineering): cart, earthquake excitation of
  structures (ODE and DAE).

---

## 10. Partial differential equations (1D, 2D, 3D)

dTwin solves PDEs by the method of lines: space is discretized (finite differences, finite volumes,
staggered grids), which gives a large DAE in time. The time integration then uses the implicit
collocation methods of [section 6](#6-integration-methods-which-one-to-use): A-stable Gauss and Lobatto
methods for wave-type problems without numerical damping, L-stable Radau IIA / Lobatto IIIC methods
for diffusion and stiff problems. Implicit methods are not bound by the explicit stability (CFL)
limit, so the step is chosen for accuracy. Boundary conditions and sources are ordinary `NLEs`, which
is why the semi-discrete problem is a DAE. 2D and 3D problems are written the same way with two or
three indices per unknown; the sparse solver handles the resulting matrices.

Example: the **telegrapher's equations** of a lossy transmission line,

```text
∂v/∂t = -(1/C) ∂i/∂x - (G/C) v
∂i/∂t = -(1/L) ∂v/∂x - (R/L) i
```

discretized into 40 segments ([`examples/PDE/Telegrapher1D_N40.dmodl`](examples/PDE/Telegrapher1D_N40.dmodl)
with [`.vmodl`](examples/PDE/Telegrapher1D_N40.vmodl)):

```text
Model [type=DAE domain=real method=RK4 name="Telegrapher 1D, N=40"]:
Vars [out=true]:
	v_0 = 1			// source-end voltage (algebraic)
	v_1 = 0; v_2 = 0; ... ; v_40 = 0
	i_1 = 0; i_2 = 0; ... ; i_40 = 0
Params:
	len = 1; Lu = 1; Cu = 1; Ru = 0.05; Gu = 0
	dx = len/40
	Ls = Lu*dx; Cs = Cu*dx; Rs_seg = Ru*dx; Gs = Gu*dx
	Vs = 1; Rs = 1; Rl = 3
ODEs:
	i_1' = (v_0 - v_1 - Rs_seg*i_1)/Ls
	...
	v_1' = (i_1 - i_2 - Gs*v_1)/Cs
	...
	v_40' = (i_40 - v_40/Rl - Gs*v_40)/Cs		// load at the far end
NLEs:
	v_0 = Vs - Rs*i_1							// source with internal resistance
end
```

The model text is generated by a 30-line Python function in
[`pde_telegrapher_1d.py`](examples/python/dynamic/pde_telegrapher_1d.py), which also compares
methods. The incident 0.5 p.u. wave reaches the load after 1 s and is reflected with Γ = (3−1)/(3+1):

```text
Trapezoidal: v_load(0.9 s)=+0.0076  v_load(1.2 s)=+0.6315  v_load(4 s)=+0.7429
        RK4: v_load(0.9 s)=+0.0074  v_load(1.2 s)=+0.6346  v_load(4 s)=+0.7454
       RAD5: v_load(0.9 s)=+0.0074  v_load(1.2 s)=+0.6346  v_load(4 s)=+0.7454
```

---

## 11. Visualization with `.vmodl`

A visual model is a separate file with the same base name as the main model (`Model.dmodl` +
`Model.vmodl`). The desktop application passes every reported solution to the visual model, which
evaluates its expressions and feeds the plots. A visual model can define **several plots**; each plot
is a tab or a panel in the plot viewer (zoom, pan, legend, export to image).

```text
Header:
	newTab = false		// true: open a new tab when the figure changes, false: update the existing tab
	drawPlots = true	// false: do not draw plots (for example while batch running)
end
Model [name="Visualization of results"]:
Plots [backColor=auto]:	// auto: follow the desktop light/dark mode, light: white, dark: black
	linePlot [minY=47 maxY=52.5 xLabel="Time [s]" yLabel="Frequency [Hz]" name="System frequency"
			  anchor=BR legend=true nCols=5 anchorX=640 anchorY=120]:
		hBand@ -> 50*ω_ref [width=4 colorL=lightGray colorD=obsidianGray minX=0 maxX=5 name="Safe range"]
		hLine@ -> 50*ω_ref [width=3 pattern=dot name="f_ref" colorL=green colorD=lightGreen]
		vLine@ -> 3 [width=3 pattern=dot name="t_3s"]
		@x << t
		@y << 50*ω_g [colorL=darkGreen colorD=yellow width=2 pattern=solid name="f [Hz]"]
		@cond -> repeat# == 0
	end
	linePlot [xLabel="Iterations" yLabel="Log(eps)" name="Precision"]:
		@y << log(obtEps# + 1e-20) [colorL=darkGreen colorD=yellow width=2 name="eps"]
		@cond -> repeat# == 0
	end
end
```

| Element | Meaning |
|---|---|
| `linePlot [...] : ... end` | one plot. Attributes: `name`, `xLabel`, `yLabel`, `minX`, `maxX`, `minY`, `maxY`, `legend`, `anchor` (`TR`, `BR`, …), `anchorX`, `anchorY`, `nCols` (legend columns) |
| `@x << expr` | x axis: `t`, an iteration counter (`totIter#`, `baseIter#`), a repetition counter (`repeat#`) or any expression |
| `@y << expr [...]` | one curve; any expression of variables and parameters (`abs(v2)`, `atg2(v3)*180/pi`, `x_3-x_2`) |
| `@cond -> expr` | a point is added only when the condition is true: `repeat# == 0` (first run only), `solState# == @solOk#` (converged solutions only) |
| `hLine@ -> value`, `vLine@ -> value` | horizontal / vertical reference line |
| `hBand@ -> value [width=…]`, `vBand@` | horizontal / vertical band (tolerance range) |
| `colorL`, `colorD` | curve color in **light** and in **dark** desktop mode (`black`, `red`, `darkGreen`, `green`, `darkBlue`, `blue`, `cyan`, `darkRed`, `magenta`, `brown`, `yellow`, `olive`, `lightGray`, `obsidianGray`, …) |
| `width`, `pattern` | line width; `solid`, `dash`, `dot` |

Because every plot has a light and a dark color for each curve and `backColor=auto`, plots follow the
desktop appearance automatically.

---

## 12. Results, output streaming and predefined variables

- **What is output.** The boolean attribute `out` selects output symbols. It can be set on a whole group
  (`Vars [out=true]`, `Params [out=true]`) or on single variables and parameters
  (`f = 50 [out=true]`, `t = 1 [out=false]`).
- **Res tab.** All output symbols are always shown in the *Res* tab of the application as a data table
  (per iteration, per repetition or per time step, depending on `report`). Single cells can be copied,
  and the complete content can be exported to **txt** or **xml**.
- **Streaming to a file during execution.** With `outToTxt = true` and `txtFile = "path"` in the
  `Header`, every output symbol is written to the text file while the problem is being solved, which is
  useful for long simulations and for post-processing in other tools
  ([`examples/plotTable.py`](examples/plotTable.py) plots such tables).
- **Visualization.** Output symbols and any expression of them can be plotted with `.vmodl`.

Predefined (embedded) variables can be used in visual models, in conditions and in processing groups:

| Variable | Meaning |
|---|---|
| `t` | time (dynamic problems) |
| `repeat#` | index of the current repetition (`Repeats` loop), 0 for the first run |
| `succRep#` | number of successfully solved repetitions |
| `outIter#` | outer-loop iteration (`Limits` passes) |
| `baseIter#` | iteration of the inner (base) Newton / Gauss-Newton loop |
| `totIter#` | total number of iterations so far (all outer loops together) |
| `solState#` | solution status of the current case; compare with `@solOk#` |
| `reqEps#` | required precision (`eps` of the model) |
| `obtEps#` | precision obtained in the current iteration (largest mismatch) |
| `startT#`, `endT#` | start and end time of the simulation |

---

## 13. Python package

### 13.1 API overview

| Call | Purpose |
|---|---|
| `dTwin.createRealStaticModel(dTwin.StaticProblem.NLE \| WLS, log)` | real static model (`log` = `dTwin.getConsoleLogger()` or `None`) |
| `dTwin.createComplexStaticModel(dTwin.StaticProblem.NLE \| WLS, log)` | complex static model |
| `dTwin.createRealDynamicModel(dTwin.DynamicProblem.ODE \| DAE, log)` | dynamic model |
| `model.initFromFile(path)` / `model.initFromString(text)` | load and compile a `.dmodl` model |
| `model.getSolverInterface()` | static: `.solve()`; dynamic: `.reset(t0)`, `.step(n=1)`, `.getStepSize()`, `.setStepSize(dt)` |
| `model.getVariableNames()`, `getVariableValues()`, `setVariableValues(vec)`, `getVariableIndex(name)` | unknowns / states |
| `model.getParameterNames()`, `getParameterIndex(name)`, `getParameterValues(idx)`, `setParameterValues(idx, vals)`, `getAllParameterValues()` | parameters |
| `model.getOutputSymbolIndices()`, `getOutputSymbolNames(idx)`, `getOutputSymbolValues(idx)` | symbols marked `out=true` |
| `dTwin.Solution.OK` (and `MaximumIteration`, `Oscillation`, `SolutionError`, …) | return value of `solve()` / `step()` |
| `dTwin.DoubleVector(n)`, `ComplexVector(n)`, `UintVector(n)`, `StringVector(n)` | vectors that wrap C++ memory (create with a size, then fill) |
| `model.release()` | free the C++ model now (otherwise when it is garbage-collected) |

`EC-WLS` uses `StaticProblem.WLS`; the `ECs` group in the model makes it equality constrained.
Iteration limits and output selection come from the model file. `solve()` runs the complete model
including `Limits`, `Repeats`, `Distribs` and `Stats`.

```python
import dTwin

model = dTwin.createRealStaticModel(dTwin.StaticProblem.NLE, dTwin.getConsoleLogger())
model.initFromFile("examples/PowerSystem/real/PF_PV_3.dmodl")
solver = model.getSolverInterface()
assert solver.solve() == dTwin.Solution.OK

idx = dTwin.UintVector(1)
idx[0] = model.getParameterIndex("P3_inj")
val = model.getParameterValues(idx)     # DoubleVector
val[0] -= 0.1                           # 0.1 p.u. more load
model.setParameterValues(idx, val)
solver.solve()                          # warm start from the previous solution
```

### 13.2 Dynamic simulation is driven by `step()`

From Python you own the time loop. **Do not use `PostProc` for event simulation** in models that are
driven from Python. Instead, between two calls of `step()` read or set any parameter (or variable):
this is the gym-like step interface that digital twins, controllers and RL agents need.

```python
solver.setStepSize(1e-3)
solver.reset(0.0)                       # solves SubModels, prepares the implicit RK solver
t = 0.0
while t < 20.0:
    if abs(t - 1.0) < 1e-9:             # event at t = 1 s, decided in Python
        model.setParameterValues(pl_idx, new_load)
    solver.step()                       # one step; step(n) performs n steps
    t += 1e-3
    outputs = model.getOutputSymbolValues(out_idx)
```

### 13.3 Example projects

All scripts are in [`examples/python`](examples/python) and were run with dTwin.Py 1.2.1. Each one is
self-contained and finds its model relative to the repository.

| Script | Problem | What it shows |
|---|---|---|
| [`static/nle_real_power_flow.py`](examples/python/static/nle_real_power_flow.py) | NLE, real | load sweep, reset of a `bool` parameter, PV→PQ switching by `Limits` |
| [`static/nle_complex_power_flow.py`](examples/python/static/nle_complex_power_flow.py) | NLE, complex | `ComplexVector`, complex parameters, internal conjugate variables |
| [`static/wls_real_state_estimation.py`](examples/python/static/wls_real_state_estimation.py) | WLS, real | streaming measurement snapshots into a state estimator |
| [`static/ec_wls_state_estimation.py`](examples/python/static/ec_wls_state_estimation.py) | EC-WLS, real and complex | the same estimation in both domains |
| [`static/monte_carlo_repeats.py`](examples/python/static/monte_carlo_repeats.py) | WLS + Distribs + Stats + Repeats | 200 Monte Carlo estimations in one `solve()` |
| [`static/model_from_text.py`](examples/python/static/model_from_text.py) | NLE from a string | `initFromString`, `switch/case`, generated models |
| [`dynamic/dae_events_from_python.py`](examples/python/dynamic/dae_events_from_python.py) | DAE + SubModel | load steps from Python between steps, real-time factor, plot |
| [`dynamic/dae_transfer_functions.py`](examples/python/dynamic/dae_transfer_functions.py) | DAE with TFs | PID loop, set-point change, several integration methods |
| [`dynamic/digital_twin_loop.py`](examples/python/dynamic/digital_twin_loop.py) | DAE | twin vs. "plant" at 100 Hz, residuals, optional wall-clock pacing |
| [`dynamic/pde_telegrapher_1d.py`](examples/python/dynamic/pde_telegrapher_1d.py) | 1D PDE as DAE | generated method-of-lines model, method comparison |
| [`modelSolverTest.py`](examples/modelSolverTest.py) | NLE + DAE | the C++ test application ported to Python, results to txt and png |
| [`ieee9.py`](examples/ieee9.py) | DAE | IEEE 9-bus with AVR and governors, load events from Python |

<img src="images/IEEE9_3Gens_Ps.png" alt="IEEE-9 generator powers" width="700"/>
<img src="images/IEEE9_3Gens_Vs.png" alt="IEEE-9 generator voltages" width="700"/>

More details on the Python package: [README_modelSolver.md](README_modelSolver.md).

---

## 14. Gymnasium wrapper (reinforcement learning and ML)

`dTwin.envs` turns any dTwin model into a standard [Gymnasium](https://gymnasium.farama.org)
environment, so it works with every RL and ML library that speaks the Gymnasium API
(Stable-Baselines3, RLlib, CleanRL, TorchRL, skrl, Tianshou, …).

```bash
pip install --upgrade "dTwin[gym]"
```

```python
import gymnasium as gym
import dTwin                        # registers the "dTwin/..." environments

env = gym.make(
    "dTwin/Model-v0",
    model="PendulumTorqueDAE.dmodl",          # path or model text
    actions=[("u", -5.0, 5.0)],               # parameters set by the agent (Box space)
    observations=["x", "y", "omega"],         # variables, parameters or output symbols
    targets={"x": 0.0},                       # default reward: -sum w*(value-target)^2
    steps_per_action=10,                      # integration steps per env.step()
    max_episode_steps=200,
)
obs, info = env.reset(seed=0)
obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
```

- **Static models** (NL, WLS, real or complex): every `env.step()` sets the action parameters and solves
  the model (power flow, estimation, design problem).
- **Dynamic models**: every `env.step()` sets the action parameters and integrates `steps_per_action`
  steps.

> **Note:** in dynamic mode the Gymnasium wrapper supports **DAE** models (`type=DAE`: ODEs + NLEs, real
> domain). A pure ODE model is declared as `type=DAE` without NLEs.

Options: `Action(name, low, high, mode="absolute"|"delta", limits=(min, max), values=[...])` for
continuous, incremental or discrete actions, `component="real"|"imag"` for complex parameters;
`Observation(name, component="abs"|"angle"|"real"|"imag"|"real_imag"|"abs_angle", low, high)`;
`reward=callable`, `terminated=callable`, `reset_noise={name: (low, high)}`, `reset_fn`, `before_step`
(disturbances), `failure_penalty` (solver did not converge), `warm_start`, `dt`. For full control
subclass `DTwinEnv` and override `compute_reward`, `is_terminated`, `observe`, `apply_action`,
`before_step` or `on_reset`. Ready-made environments: `dTwin/PendulumSwingUp-v0`, `dTwin/VoltageControl-v0`.

### 14.1 Static model + ML: reactive power compensation

[`examples/python/gym/static_voltage_control.py`](examples/python/gym/static_voltage_control.py) with the
complex power flow [`VoltageControl3Bus.dmodl`](examples/python/gym/VoltageControl3Bus.dmodl). The load
drifts randomly (`before_step`), the agent changes the compensator output `Qc` and is rewarded for keeping
both voltages at 1 p.u. A linear policy is trained with the **cross-entropy method**:

```python
class FeederVoltageEnv(DTwinEnv):
    def __init__(self, load_drift=0.05, **kwargs):
        self.load_drift = load_drift
        super().__init__(
            model=str(MODEL),
            actions=[Action("Qc", -0.2, 0.2, mode="delta", limits=(-1.0, 1.5))],
            observations=[Observation("v2", "abs"), Observation("v3", "abs"),
                          Observation("Pl", "real"), Observation("Ql", "real"), Observation("Qc", "real")],
            reset_noise={"Pl": (0.5, 1.5), "Ql": (0.1, 0.8)},
            max_episode_steps=50, **kwargs)

    def before_step(self, rng):                       # the world: load drift
        pl = float(self.get("Pl").real) + rng.normal(0.0, self.load_drift)
        ql = float(self.get("Ql").real) + rng.normal(0.0, self.load_drift)
        self.set_parameters({"Pl": min(max(pl, 0.2), 2.0), "Ql": min(max(ql, 0.0), 1.0)})

    def compute_reward(self, obs, action, info):
        dq = float(np.asarray(action).reshape(-1)[0])
        return -100.0 * ((obs[0] - 1.0) ** 2 + (obs[1] - 1.0) ** 2) - 0.01 * dq ** 2
```

```text
no compensation (Qc stays 0): mean return   -89.19
  iteration  1: best   -12.56   population mean   -333.27
  ...
learned linear policy:        mean return    -1.57      (about 1.4 s in total)
```

### 14.2 Dynamic (DAE) model + ML: balancing an inverted pendulum

[`examples/python/gym/dae_pendulum_balance.py`](examples/python/gym/dae_pendulum_balance.py) with
[`PendulumTorqueDAE.dmodl`](examples/python/gym/PendulumTorqueDAE.dmodl) (angle and speed are
differential states, the bob position is algebraic). The environment is created with
`gym.make("dTwin/Model-v0", ...)`, a custom reward and randomized starts near upright. The
cross-entropy method learns a PD controller `u = k1*x + k2*omega`:

```text
no torque:             mean return  -818.23
learned linear policy: mean return    -0.39
u = 19.13*x -4.91*omega
after 10 s the pendulum is 0.0000 rad from upright      (about 3 s in total)
```

### 14.3 Value-based RL: mountain car as a DAE

[`rl_mountain_car.py`](examples/python/gym/rl_mountain_car.py) with
[`MountainCarDAE.dmodl`](examples/python/gym/MountainCarDAE.dmodl) and the environment class in
[`mountain_car_env.py`](examples/python/gym/mountain_car_env.py) (a `DTwinEnv` subclass that only adds the
benchmark rules). Tabular Q-learning and tile-coding SARSA reach the goal in 19 to 20 of 20 test episodes.

The same environments can be trained with Stable-Baselines3:

```python
from stable_baselines3 import PPO
PPO("MlpPolicy", env).learn(30_000)
```

---

## 15. Digital twins, real time and hardware-in-the-loop

dTwin is the numerical core of a twin; the application around it decides how the twin meets the world.
dTwin deliberately does **not** provide time synchronization or communication, but it makes them easy:

1. **Time synchronization** is yours: call `step()` (or `step(n)`) when your clock, your PLC cycle or your
   HIL rig says so. The integration step `dTime` and the exchange period can differ (for example 1 ms
   steps, 10 ms exchange).
2. **Communication** is yours: OPC UA, Modbus, MQTT, IEC 61850, a database, TCP or WebSockets. In C++,
   natID **netOp** provides asynchronous TCP, an HTTP server and WebSocket server/client
   ([section 16.4](#164-client-server-digital-twins-with-netop-http--websockets)).
3. **Before each step**: set parameters from measurements (loads, set points, breaker states), or
   overwrite states.
4. **After each step**: read outputs, compare them with the world (residuals), raise alarms, re-estimate
   parameters with a WLS model, or let a controller or RL agent act.

[`examples/python/dynamic/digital_twin_loop.py`](examples/python/dynamic/digital_twin_loop.py) shows the
pattern at 100 Hz with a simulated plant, and paces itself to the wall clock with `--realtime`.
Because a step of a large network is fast (see [section 1](#1-what-makes-dtwin-different)), the same loop
can close a **hardware-in-the-loop** test, in Python or in C++. In C++ the model is driven through the
**modSolver** library and `sc/IModel.h` with exactly the same `reset()` / `step()` / get / set pattern
([section 16.3](#163-dynamic-model-the-digital-twin-step-loop-in-c)), and netOp adds the web server,
push notifications and remote method invocations of a client-server twin. With C++ and Python you can
build a whole palette of dTwin apps around one model: operator dashboards, what-if tools, estimators,
trainers, HIL rigs.

---

## 16. C++ interface: modSolver, IModel.h, natCode and netOp

Everything the Python package does is also available to native C++ applications through the
**[natID](https://github.com/idzafic/natID)** framework. Four natID libraries matter for dTwin apps:

| natID library | What it gives a dTwin app | Headers / examples |
|---|---|---|
| **modSolver** | Solves the nonlinear **static** (NLE, WLS, EC-WLS; real or complex) and **dynamic** (ODE, DAE) problems defined in `.dmodl` files or strings. It is the same solver core used by the dTwin application, the Python package and modelSolver. | [`sc/IModel.h`](https://github.com/idzafic/natID/blob/main/natID.SDK/Common/Include/sc/IModel.h); [`examplesInCpp/modSolverTest`](examplesInCpp/modSolverTest), natID `natID.Examples/dTwin/modSolverTest` |
| **natCode** | GUI controls for code editors: `gui::CodeEdit` (syntax-highlighted editing control), `gui::CodeEditor` (line numbers + editor + status bar), `gui::CodeEditorStatusBar`, `gui::CodeEditLogger`. Use them to let users write or tweak `.dmodl` models inside your own app. | `gui/natCode.h`, `gui/CodeEdit.h`, `gui/CodeEditor.h` |
| **netOp** (natNet) | Asynchronous TCP sockets, a small **HTTP server**, **WebSocket** server and client, all integrated with the natID GUI event loop. This is how a twin talks to the real world and to its users. | `no/netOp.h`, `no/WebServer.h`, `no/WSServerManager.h`, `no/WSClientManager.h`, `no/WebClient.h`, `no/TCPServer.h`, `no/TCPClient.h`; natID examples `ChatServer`, `ChatClient`, `Networking/HTTPTest` |
| **natGUI** | Native, cross-platform GUI (windows, views, plots, tables, dark/light mode) | natID examples `A_Selected/DigitTwinTest` (a complete GUI twin with a time-driven DAE), and many more |

`sc/IModel.h` is the public header of **modSolver**: include it and link the `modSolver` library (plus
`symbComp` and `matrix`, see [`examplesInCpp/modSolverTest/modSolverTest.cmake`](examplesInCpp/modSolverTest/modSolverTest.cmake)).

### 16.1 The `IModel` interface

```cpp
namespace sc {
class IStatic {                       // solver interface of static models
public:
    enum class Problem : unsigned char { NLE = 0, WLS };   // WLS covers EC-WLS (ECs group)
    virtual sc::Solution solve() = 0;                      // runs the full Repeats loop
};

class IDynamic {                      // solver interface of dynamic models
public:
    enum class Problem : unsigned char { ODE = 0, DAE };
    virtual bool         reset(double t0 = 0) = 0;         // initialize (Init / SubModel) at t0
    virtual sc::Solution step(int nSteps = 1) = 0;         // advance nSteps * dTime
    virtual double       getStepSize() const = 0;
    virtual void         setStepSize(double dT) = 0;
};

template <typename TDATA, class TSOLVERINTERFACE>
class IModel {
public:
    using NameVector  = cnt::SafeFullVector<td::String>;
    using ValueVector = cnt::SafeFullVector<TDATA>;
    using IndexVector = cnt::SafeFullVector<uint32_t>;

    virtual void   setSolutionOptions(const sc::SolutionOptions& options) = 0;
    virtual void   setLogger(sc::ILog* pLog) = 0;
    virtual bool   initFromFile(const td::String& fileModelName) = 0;      // .dmodl file
    virtual bool   initFromString(const td::String& strModelContent) = 0;  // model text
    virtual size_t getNumberOfVariables() const = 0;
    virtual size_t getNumberOfParameters() const = 0;
    virtual ssize_t getVariableIndex(const td::String& varName) const = 0;      // -1 if not found
    virtual ssize_t getParameterIndex(const td::String& paramName) const = 0;   // -1 if not found
    virtual NameVector  getVariableNames() const = 0;
    virtual NameVector  getParameterNames() const = 0;
    virtual IndexVector getOutputSymbolIndices() const = 0;                    // symbols marked [out]
    virtual NameVector  getOutputSymbolNames(const IndexVector& symbIndices) const = 0;
    virtual void getParameterValues(ValueVector& values) const = 0;
    virtual bool getParameterValues(const IndexVector& indices, ValueVector& values) const = 0;
    virtual void getVariableValues(ValueVector& values) const = 0;
    virtual bool getOutputSymbolValues(const IndexVector& symbIndices, ValueVector& values) const = 0;
    virtual bool setVariableValues(const ValueVector& values) = 0;
    virtual bool setParameterValues(const IndexVector& indices, const ValueVector& values) = 0;
    virtual TSOLVERINTERFACE* getSolverInterface() = 0;                         // IStatic* or IDynamic*
    virtual void release() = 0;
};

using IRealStaticModel   = IModel<double,     IStatic>;
using ICmplxStaticModel  = IModel<td::cmplx,  IStatic>;
using IRealDynamicModel  = IModel<double,     IDynamic>;

MODELSOLVER_API sc::ILog*          getConsoleLogger();
MODELSOLVER_API IRealStaticModel*  createRealStaticModel (IStatic::Problem,  ILog* pLog = nullptr, unsigned int maxIter = 1000);
MODELSOLVER_API ICmplxStaticModel* createCmplxStaticModel(IStatic::Problem,  ILog* pLog = nullptr, unsigned int maxIter = 1000);
MODELSOLVER_API IRealDynamicModel* createRealDynamicModel(IDynamic::Problem, ILog* pLog = nullptr, unsigned int maxIter = 1000);
}
```

`sc::Solution` (from `sc/SolutionOptions.h`) is `OK, BaseOK, Iterating, LimitFix, NewPass, EmptyMatrix,
FactorizationError, SolutionError, Oscillation, NoImprovement, MaximumIteration, SubmodelFailed`.

The mapping to Python is one to one: `createRealStaticModel` ↔ `dTwin.createRealStaticModel`,
`getSolverInterface()->step(n)` ↔ `model.getSolverInterface().step(n)`, and so on.

### 16.2 Static model from C++

```cpp
#include <sc/IModel.h>
#include <mem/PointerReleaser.h>

int solvePowerFlow(const td::String& fileName)
{
    sc::IRealStaticModel* pModel = sc::createRealStaticModel(sc::IStatic::Problem::NLE, sc::getConsoleLogger());
    mem::PointerReleaser releaser(pModel);            // calls pModel->release() at scope exit

    if (!pModel->initFromFile(fileName))
        return -1;

    // change a parameter (e.g. a load) before solving
    sc::IRealStaticModel::IndexVector idx(1);
    sc::IRealStaticModel::ValueVector val(1);
    idx[0] = (uint32_t) pModel->getParameterIndex("P3_inj");
    val[0] = -0.4;
    pModel->setParameterValues(idx, val);

    if (pModel->getSolverInterface()->solve() != sc::Solution::OK)
        return -2;

    auto outIdx   = pModel->getOutputSymbolIndices();     // everything marked [out]
    auto outNames = pModel->getOutputSymbolNames(outIdx);
    sc::IRealStaticModel::ValueVector outVals;
    pModel->getOutputSymbolValues(outIdx, outVals);
    for (size_t i = 0; i < outNames.size(); ++i)
        std::cout << outNames[i] << " = " << outVals[i] << std::endl;
    return 0;
}
```

A complex model is the same code with `sc::ICmplxStaticModel`, `sc::createCmplxStaticModel` and
`td::cmplx` values; a WLS or EC-WLS estimator uses `sc::IStatic::Problem::WLS` and sets the
measurements as parameters before each `solve()`.

### 16.3 Dynamic model: the digital-twin step loop in C++

```cpp
sc::IRealDynamicModel* pModel = sc::createRealDynamicModel(sc::IDynamic::Problem::DAE, sc::getConsoleLogger());
mem::PointerReleaser releaser(pModel);
if (!pModel->initFromFile(fileName))
    return;

sc::IDynamic* pSolver = pModel->getSolverInterface();
if (pSolver->getStepSize() <= 0)
    pSolver->setStepSize(0.01);                         // 10 ms
pSolver->reset(0);                                       // t = 0, Init + SubModel

auto outIdx = pModel->getOutputSymbolIndices();
sc::IRealDynamicModel::IndexVector parIdx(1);
sc::IRealDynamicModel::ValueVector parVal(1), outVals;
parIdx[0] = (uint32_t) pModel->getParameterIndex("P_load");

while (running)                                          // YOUR clock: timer, PLC cycle, HIL rig
{
    parVal[0] = readLoadFromField();                     // world -> twin (netOp, OPC UA, Modbus, ...)
    pModel->setParameterValues(parIdx, parVal);

    if (pSolver->step() != sc::Solution::OK)             // advance one dTime
        break;

    pModel->getOutputSymbolValues(outIdx, outVals);      // twin -> world, web clients, plots
    publish(outVals);
}
```

The complete, compilable version (static NLE and dynamic DAE tests that change a load parameter, step the
model and write the output symbols to text files) is [`examplesInCpp/modSolverTest/src/main.cpp`](examplesInCpp/modSolverTest/src/main.cpp).
It builds with CMake on Windows, macOS and Linux against the natID SDK
([`examplesInCpp/modSolverTest/README.md`](examplesInCpp/modSolverTest/README.md)).

### 16.4 Client-server digital twins with netOp (HTTP + WebSockets)

netOp implements the **client-server paradigm** for twins. A typical deployment:

```text
 field devices / HIL rig            dTwin server app (C++)                         clients
 ─────────────────────────          ──────────────────────────────────────         ─────────────────────────
  sensors, PLC, relays    ──TCP──▶   modSolver: IRealDynamicModel::step()           browser dashboard
  (netOp TCPClient/Server) ◀──────   netOp WebServer: static pages + REST-like      (HTTP: reports, tracking)
                                       dynamic requests (addDynamicRequest)   ◀──▶
                                     netOp WSServerManager: push notifications ──▶  WebSocket clients
                                       (broadcast states, alarms, events)     ◀──   (method invocations:
                                                                                     setpoints, breaker ops,
                                                                                     what-if runs)
```

- **`no::WebServer`** serves static resources (HTML, JS, CSS of a small reporting/tracking dashboard) and
  **dynamic requests**: `addDynamicRequest("name", paramTypes, nParams, &MyServer::handler, this)` maps a
  URL to a C++ member function, for example "return the last 10 s of frequency" or "run a what-if
  scenario and return the result".
- **`no::WSServerManager`** keeps the WebSocket connections (with optional authentication via
  `onUpgradeRequest` / `findUser`). The twin **pushes** notifications to every client (new states, limit
  violations, events) and receives **method invocations** from clients in `onMsgRead` (change a set
  point, open a breaker, start an estimation).
- **`no::WebClient` / `no::WSClientManager`** implement the client side, for C++ clients, operator
  consoles or twin-to-twin links.
- Everything runs asynchronously in the natID event loop, so one process can step the model, serve the
  web page and talk to the field.

The natID examples `ChatServer` / `ChatClient` (WebSocket server and client with a GUI) and
`Networking/HTTPTest` (HTTP server with static and dynamic requests) are good starting points; combine them
with the step loop above. On the Python side the same architecture is built with any Python web
framework (for example a WebSocket server in `asyncio`) around `step()`.

### 16.5 Building dTwin apps in C++ and Python

| Building block | C++ | Python |
|---|---|---|
| Solve static/dynamic `.dmodl` models | modSolver + `sc/IModel.h` | `pip install dTwin` |
| Model editor inside the app | natCode (`gui::CodeEditor`) | any editor; models are text |
| GUI, plots, tables, dark/light mode | natGUI (+ `.vmodl` visual models) | matplotlib, Qt, web UI |
| Communication with the real world | netOp: TCP, HTTP, WebSockets | sockets, OPC UA, Modbus, MQTT libraries |
| Reporting, tracking, push notifications, remote method invocation | netOp `WebServer` + `WSServerManager` | web framework + WebSockets |
| Time synchronization / HIL pacing | your clock calls `step()` | your clock calls `step()` |
| Machine learning | link your C++ ML library | Gymnasium wrapper (`dTwin[gym]`) |

With these pieces, the same `.dmodl` model becomes a **monitoring twin**, an **operator training
simulator**, a **what-if tool**, a **state estimator**, a **controller test bench** or a
**hardware-in-the-loop** simulator, in C++ or in Python.

---

## 17. modelSolver: terminal solver

The dTwin application saves models as `.dmodl` text files. The same files are used by:

- the Python package (`initFromFile`), including the Gymnasium wrapper,
- **modelSolver**, a terminal solver for scripting without Python:
  [github.com/idzafic/modelSolver](https://github.com/idzafic/modelSolver).

```bash
modelSolver path/to/model.dmodl
```

All settings come from the model `Header` (iterations, report type, time range). The results are written
next to the model as a `.txt` file. modelSolver runs the model from start to end, so events are written
in `PostProc` ([section 9.3](#93-events-with-postproc-desktop-application-and-modelsolver)).
[`examples/PowerSystem/PaperExamples`](examples/PowerSystem/PaperExamples) contains the examples of the
modelSolver paper with their reference outputs (`Ex_1.txt` … `Ex_8.txt`).

---

## 18. MATPOWER converters (Python)

[`Converters/PSA`](Converters/PSA) converts [MATPOWER](https://matpower.org) cases (`.m`) into dTwin models:

| Script | Output | Configuration |
|---|---|---|
| `matp2PFmodl.py` | power flow (`type=NL`) | `config.xml` |
| `matp2SEmodl.py` | state estimation (`type=WLS`, NE or EC) with synthetic measurements and noise | `config.xml` |
| `matp2DYNmodl.py` | dynamic DAE (generators, AVR, PSS, governors, network) + `.vmodl` | `configDyn.xml` |

Folders: `cases/` (input `.m` files), `res/` (generated models), `Y/` (optional: system admittance
matrix exported from MATPOWER, used when `usePrecalculatedY` is true, otherwise computed by the
converter), `_aux/` (optional load-transfer `*_lt.xml` and generator-limit `*_pv.xml` files),
`dyr/` (dynamic data in PSS/E `.dyr` style), `greek_symbols.json` (allowed symbol names).

```bash
cd Converters/PSA
python matp2PFmodl.py case9.m              # reads cases/case9.m
python matp2SEmodl.py case118.m -r res     # -r/--resPath output folder, -o/--output output file
python matp2DYNmodl.py case30.m
```

The scripts need `numpy`. Important `config.xml` options:

| Option | Effect |
|---|---|
| `converter_type` | `polar` (v, δ), `rectangular` (e, f) or `complex` (complex voltages) |
| `pfprecision`, `reportType` | `eps` and `report` of the generated model |
| `include_limits`, `limits/category` | generator Q limits, grouped in `Limits` groups by generator size |
| `zip_coeff`, `zip_limits`, `zip_Kpone`, `convertLoadsToImpedance`, `zero_loads` | load models |
| `useSumOfCurrentsForZI` | zero-injection buses as sums of currents |
| `loadScaling`, `genScaling`, `loadTransfer`, `genLimits` | add scaling factors / transfer studies |
| `variables/*` | names and symbols of the generated variables (`V`, `delta` → `δ`, `theta` → `θ`, …) |
| `stateEstimation/*` | NE or EC method, measurement coverage, weights, deviations, noise |
| `dynamics/*` (configDyn.xml) | frequency regulation, PQ on/off event, generator power limits, PI governor, current balance |

Writing a converter for another format (PSS/E, CIM, your own data) is straightforward: the scripts only
write text. For tighter integration, write a plugin.

---

## 19. C++ plugins

A plugin is a shared library with its own GUI that appears in the application menu *Model → Import*. It
reads any input (a file format, a database, a form) and writes the **main model** and the **visual model**
directly into memory archives handed over by the application, so the model opens in the editor without
intermediate files. The interface is [`sc::IPlugin`](https://github.com/idzafic/natID/blob/main/natID.SDK/Common/Include/sc/IPlugin.h) from the natID SDK
(`natID.SDK/Common/Include/sc/IPlugin.h`):

```cpp
class IPlugin {
public:
    using CallBack = std::function<void(sc::IPlugin*)>;
    using Cleaner  = std::function<void()>;
    enum class ModelType : td::BYTE {NL=0, LSE, MLE, OPTIM, ODE, DAE};
    enum class ArchType  : td::BYTE {DigitalModel=0, VisualModel, NA};
    using MemoryArchiveContainer = cnt::Array<arch::MemoryOut*, size_t(ArchType::NA)>;

    virtual void show(gui::Window* parentWnd, MemoryArchiveContainer& archives, td::UINT4 wndID,
                      const Cleaner& cleaner, const CallBack& onComplete) = 0;
    virtual td::String getMenuName() const = 0;
    virtual MemoryArchiveContainer& getArchives() = 0;
    virtual arch::MemoryOut* getArchive(ArchType) = 0;
    virtual td::String getOutFileName() const = 0;
    virtual size_t getMaxSupportedArchiveParts() const = 0;
    virtual ModelType getModelType() const = 0;
};
// exported entry point:  extern "C" sc::IPlugin* getPluginInterface();
```

The complete walkthrough with the earthquake example (mass, stiffness and damping matrices plus an
accelerometer record → DAE model and plots) is in **[Plugin/README.md](Plugin/README.md)**.

---

## 20. Interoperability with AI tools and LLMs

- **Text in, results out.** A dTwin model is a short text with math expressions, `if/else` and
  `switch/case`. Large language models write such text reliably, much more reliably than solver code with
  loops, indices and pointers. The Python call `initFromString(text)` loads a model produced by an LLM
  without touching the file system, and solver messages (`getConsoleLogger()`) tell the tool which line to
  fix ([`model_from_text.py`](examples/python/static/model_from_text.py)).
- **Agents and RL.** The Gymnasium wrapper exposes any model as an environment, and the step interface
  lets agents act between integration steps.
- **Generators.** Python converters (MATPOWER) and scripts such as the PDE generator show how to produce
  large models programmatically; users can write similar converters easily.
- **GUI integration.** Plugins create both the main model and the visualization model inside the
  application, with no intermediate files.
- **Free-threaded Python.** Wheels for 3.14t and 3.15t allow several models to be solved in parallel
  threads of one process.

---

## 21. Repository layout

```text
README.md                  this document
README_modelSolver.md      Python package notes
examples/                  .dmodl / .vmodl examples (also in the application menu)
  Automation/              transfer functions, PID/PD loops, limiters
  ElectricalEngineering/   RLC circuits
  General/                 NL, complex NL, pendulum ODE/DAE/TF, stiff ODE/DAE
  MechanicalEngineering/   pipes, cart, earthquake models
  PDE/                     telegrapher's equations (method of lines)
  PowerSystem/             power flow, state estimation, dynamics (real, complex, MATPOWER based)
  python/                  Python examples: static/, dynamic/, gym/
  modelSolverTest.py, ieee9.py, plotTable.py
examplesInCpp/             C++ example using modSolver through sc/IModel.h
models/                    models used by the Python examples
Converters/PSA/            MATPOWER -> .dmodl converters
Plugin/                    C++ plugin example (EQPlugin) and a test host (TestEQPlugin)
VSCode_Extension/          syntax coloring for VS Code
images/                    screenshots
```

---

## 22. How to cite dTwin

Whoever uses dTwin (application, Python package, modelSolver or libraries) in academic work should refer
to the papers listed here. At the moment this is the following paper; future papers will be added to
this list.

- I. Džafić and R. A. Jabr, "modelSolver: A Symbolic Model-Driven Solver for Steady-State Power Flow and
  State Estimation," *Journal of Modern Power Systems and Clean Energy*.
  [IEEE Xplore](https://ieeexplore.ieee.org/stamp/stamp.jsp?arnumber=11614261)

```bibtex
@article{dzafic2026modelSolver,
  title={modelSolver: A Symbolic Model-Driven Solver for Steady-State Power Flow and State Estimation},
  author={Dzafic, Izudin and Jabr, Rabih},
  journal={Journal of Modern Power Systems and Clean Energy},
  pages={pp--11},
  year={2027}
}
```

---

## 23. License and contact

See [LICENSE](LICENSE). The Python package prints its license note (academic license) on import.

Contributions, bug reports and feature requests are welcome: please open an issue or a pull request.

Contact: idzafic@etf.unsa.ba

Happy twinning 🚀
