# dTwin C++ plugins

A **plugin** turns any input (a proprietary file format, a database, a spreadsheet, a form filled in by the
user) into a ready-to-run dTwin model. It is a shared library with its **own GUI**, loaded by the dTwin
application at start-up and shown in the menu **Model → Import**. The plugin writes two things directly
into memory archives provided by the application:

1. the **main (digital) model**, the `.dmodl` text, and
2. the optional **visual model**, the `.vmodl` text with the plots.

The application then opens both in the editor. The user does not have to deal with intermediate files,
command-line converters or copy-paste: one click in the plugin window produces a model that can be solved
immediately.

This folder contains a complete, working example:

| Folder | What it is |
|---|---|
| [`EQPlugin`](EQPlugin) | The **earthquake plugin** (`eq1d` shared library). It reads mass, stiffness and damping matrices (M, K, C) of a multi-storey building and, optionally, an accelerometer record of a real earthquake, and creates a DAE model of the building response together with three plots. |
| [`TestEQPlugin`](TestEQPlugin) | A small GUI **test host**. It discovers the plugins in its output folder, lets you pick one, opens it and shows the generated `.dmodl` and `.vmodl` texts. Use it to develop and debug a plugin without the dTwin application. |

Contents:

1. [The interface: `sc::IPlugin`](#1-the-interface-scipluginh)
2. [Life cycle: how the host uses a plugin](#2-life-cycle-how-the-host-uses-a-plugin)
3. [Writing a plugin step by step](#3-writing-a-plugin-step-by-step)
4. [The earthquake example in detail](#4-the-earthquake-example-in-detail)
5. [Building](#5-building)
6. [Installing a plugin in dTwin](#6-installing-a-plugin-in-dtwin)
7. [Testing with TestEQPlugin](#7-testing-with-testeqplugin)
8. [Ideas for your own plugins](#8-ideas-for-your-own-plugins)
9. [Checklist and common mistakes](#9-checklist-and-common-mistakes)

---

## 1. The interface: `sc/IPlugin.h`

The interface is part of the natID SDK:
[`natID.SDK/Common/Include/sc/IPlugin.h`](https://github.com/idzafic/natID/blob/main/natID.SDK/Common/Include/sc/IPlugin.h).

```cpp
namespace sc
{
class IPlugin
{
public:
    using CallBack = std::function<void(sc::IPlugin*)>;   // "model is ready"
    using Cleaner  = std::function<void()>;               // "release the archives"

    enum class ModelType : td::BYTE { NL = 0, LSE, MLE, OPTIM, ODE, DAE };
    enum class ArchType  : td::BYTE { DigitalModel = 0, VisualModel, NA };

    using MemoryArchiveContainer = cnt::Array<arch::MemoryOut*, size_t(ArchType::NA)>;

    // Open (or focus) the plugin window. The host passes the output archives,
    // a window ID, a cleaner and the completion callback.
    virtual void show(gui::Window* parentWnd, MemoryArchiveContainer& archives, td::UINT4 wndID,
                      const Cleaner& cleaner, const CallBack& onComplete) = 0;

    virtual td::String getMenuName() const = 0;               // text in Model -> Import
    virtual MemoryArchiveContainer& getArchives() = 0;        // both archives
    virtual arch::MemoryOut* getArchive(ArchType) = 0;        // one archive (or nullptr)
    virtual td::String getOutFileName() const = 0;            // .dmodl written by the plugin (optional)
    virtual size_t getMaxSupportedArchiveParts() const = 0;   // 1 = main model only, 2 = main + visual
    virtual ModelType getModelType() const = 0;               // kind of model the plugin creates
};
}

// Every plugin exports exactly one C function:
extern "C" sc::IPlugin* getPluginInterface();
```

| Member | Purpose |
|---|---|
| `show` | Called when the user selects the plugin in the menu. Store the archive pointers, then create the plugin window (or bring the existing one to front). Keep `onComplete` and `cleaner`. |
| `getMenuName` | The name shown in the application menu, for example `"EQ 1D Converter"`. |
| `getArchives`, `getArchive` | Give the host (and your own code) access to the two output archives. `getArchive` returns `nullptr` for an index that the plugin does not support. |
| `getOutFileName` | If the plugin also saved the model to disk, return the full path of the `.dmodl` file. The host then opens that file (and the `.vmodl` with the same base name, if present). Return an empty string if the model exists only in memory. |
| `getMaxSupportedArchiveParts` | `size_t(ArchType::NA)` (= 2) if the plugin produces a main and a visual model, `1` if it produces only the main model. |
| `getModelType` | The type of the generated model: `NL` (nonlinear equations), `LSE`, `MLE` (WLS estimation), `OPTIM`, `ODE`, `DAE`. |
| `getPluginInterface` | The only exported symbol. It returns a pointer to a **static** plugin object, so the plugin lives as long as the library is loaded. |

---

## 2. Life cycle: how the host uses a plugin

```text
 dTwin start-up
   └─ scan plugin folders for shared libraries (.dylib / .dll / .so)
        └─ load each, call getPluginInterface(), add getMenuName() to Model → Import

 user clicks Model → Import → "EQ 1D Converter"
   ├─ host allocates two arch::MemoryOut archives (main model: normal pages, visual model: small pages)
   ├─ host calls plugin->show(parentWnd, archives, wndID, cleaner, onComplete)
   │     └─ plugin opens its own window (tabs, file dialogs, options ...)
   │
   ├─ user presses "Convert" in the plugin window
   │     ├─ plugin writes the .dmodl text into archives[DigitalModel]
   │     ├─ plugin writes the .vmodl text into archives[VisualModel]   (optional)
   │     ├─ plugin may also save both to disk (getOutFileName)
   │     └─ plugin calls onComplete(this)
   │
   ├─ host (in onComplete): opens the model
   │     ├─ getOutFileName() exists on disk → load that .dmodl (and its .vmodl)
   │     └─ otherwise                       → read the text from the archives
   │
   └─ user closes the plugin window → plugin calls cleaner() → host releases the archives
```

Important consequences:

- The plugin **never owns** the archives. It stores the pointers it receives in `show` and writes into
  them. Release is the host's job, triggered by `cleaner()`.
- `show` may be called again while the window is open (the user selects the menu item twice). The plugin
  must then just focus the existing window.
- A plugin can be used many times in one session: each conversion writes a new model and calls
  `onComplete` again.

---

## 3. Writing a plugin step by step

### 3.1 Export macro and the entry point

```cpp
// EQPlugin.h
#include <compiler/Definitions.h>
#include <sc/IPlugin.h>

#ifdef MU_WINDOWS
    #ifdef PLUGIN_EXPORTS
        #define PLUGIN_API __declspec(dllexport)
    #else
        #define PLUGIN_API __declspec(dllimport)
    #endif
#else
    #ifdef PLUGIN_EXPORTS
        #define PLUGIN_API __attribute__((visibility("default")))
    #else
        #define PLUGIN_API
    #endif
#endif
```

`PLUGIN_EXPORTS` is defined by CMake for the plugin target
(`target_compile_definitions(eq1d PUBLIC PLUGIN_EXPORTS)`).

### 3.2 The plugin class (mostly boilerplate)

The following class is taken from [`EQPlugin/src/EQPlugin.cpp`](EQPlugin/src/EQPlugin.cpp). The parts
marked *don't change* are the same in every plugin; you adapt `getMenuName`, `getModelType` and the window
class.

```cpp
class Plugin : public sc::IPlugin
{
    MemoryArchiveContainer _outArchives;
    WindowPlugin* _pWnd = nullptr;
public:
    Plugin()
    {
        for (size_t i = 0; i < size_t(ArchType::NA); ++i)        // don't change
            _outArchives[i] = nullptr;
    }

    void show(gui::Window* parentWnd, MemoryArchiveContainer& archives, td::UINT4 wndID,
              const sc::IPlugin::Cleaner& cleaner, const sc::IPlugin::CallBack& onComplete) override final
    {
        for (size_t i = 0; i < size_t(ArchType::NA); ++i)        // don't change
            _outArchives[i] = archives[i];

        if (_pWnd)
            _pWnd->setFocus();                                    // already open
        else
        {
            _pWnd = new WindowPlugin(parentWnd, this, onComplete, cleaner, wndID);
            _pWnd->open();
        }
    }

    td::String getMenuName() const override final { return "EQ 1D Converter"; }   // adapt

    arch::MemoryOut* getArchive(sc::IPlugin::ArchType type) override final          // don't change
    {
        auto iType = size_t(type);
        if (iType >= getMaxSupportedArchiveParts())
            return nullptr;
        return _outArchives[iType];
    }

    MemoryArchiveContainer& getArchives() override final { return _outArchives; }  // don't change
    td::String getOutFileName() const override final { return _pWnd->getOutFileName(); }
    size_t getMaxSupportedArchiveParts() const override final { return size_t(ArchType::NA); }
    ModelType getModelType() const override final { return ModelType::DAE; }       // adapt

    void onClosedPluginWindow() { _pWnd = nullptr; }
};

static Plugin s_plugin;                    // one static instance per library

void onClosedPluginWindow() { s_plugin.onClosedPluginWindow(); }

extern "C"
{
PLUGIN_API sc::IPlugin* getPluginInterface()
{
    return &s_plugin;
}
}
```

### 3.3 The plugin window

The window is an ordinary natGUI window. When the user closes it, it calls the host's cleaner and tells
the plugin that the window is gone ([`EQPlugin/src/WindowPlugin.h`](EQPlugin/src/WindowPlugin.h)):

```cpp
class WindowPlugin : public gui::Window
{
protected:
    TabView _tabView;                          // "Converter" and "Options" tabs
    sc::IPlugin::Cleaner _cleanPlugin;

    void onClose() override final              // user clicked the close button
    {
        _cleanPlugin();                        // host releases the archives
        onClosedPluginWindow();                // plugin forgets the window
    }
public:
    WindowPlugin(gui::Window* parentWnd, sc::IPlugin* pIPlugin, const sc::IPlugin::CallBack& onComplete,
                 const sc::IPlugin::Cleaner& cleaner, td::UINT4 wndID = 0)
    : gui::Window(gui::Size(800, 600), parentWnd, wndID)
    , _tabView(pIPlugin, onComplete)
    , _cleanPlugin(cleaner)
    {
        setTitle(tr("Earthquake Plugin"));
        setCentralView(&_tabView);
    }

    td::String getOutFileName() const { return _tabView.getOutFileName(); }
};
```

### 3.4 Writing the model into the archives

`arch::MemoryOut::put` appends text. Write the model exactly as you would type it in the editor:

```cpp
auto& dmodl = *pIPlugin->getArchive(sc::IPlugin::ArchType::DigitalModel);
dmodl.put("Header:\n\tmaxIter = 20\n\tdTime = 0.001\n\tendTime = 10\nend\n");
dmodl.put("Model [type=DAE domain=real method=RK2 name=\"Generated model\"]:\n");
dmodl.put("Vars [out=true]:\n\tx; v\n");
dmodl.put("Params:\n\tk = 4; c = 0.2\n");
dmodl.put("ODEs:\n\tx' = v\n\tv' = -k*x - c*v\n");
dmodl.put("end\n");

if (auto pVis = pIPlugin->getArchive(sc::IPlugin::ArchType::VisualModel))
{
    pVis->put("Header:\n\tnewTab = false\n\tdrawPlots = true\nend\n");
    pVis->put("Model [name=\"Results\"]:\nPlots [backColor=auto]:\n");
    pVis->put("\tlinePlot [xLabel=\"Time [s]\" yLabel=\"x\" name=\"Position\" legend=true]:\n");
    pVis->put("\t\t@x << t\n");
    pVis->put("\t\t@y << x [colorL=black colorD=red width=2 name=\"x\"]\n");
    pVis->put("\tend\nend\n");
}

onComplete(pIPlugin);          // tell the host the model is ready
```

Use `td::MutableString::appendFormat` (as the example does) to build lines with numbers, and set the
numeric locale to "C" for the scope of the conversion (`mu::ScopedCLocale`) so that decimal points are
always written as `.`.

If the plugin also wants the files on disk (for example next to the input data, or because it writes a
data file that the model reads with a `DataSets` entry), it writes the archives with
`memOut.writeToFile(std::ofstream&)` and returns the `.dmodl` path from `getOutFileName()`.

---

## 4. The earthquake example in detail

### 4.1 What it models

A building with *N* storeys (lumped masses) is excited at its base by the ground acceleration
a<sub>g</sub>(t). With mass, damping and stiffness matrices **M**, **C**, **K** and storey displacements
**x** relative to the ground:

$$\mathbf{M}\,\ddot{\mathbf{x}} + \mathbf{C}\,\dot{\mathbf{x}} + \mathbf{K}\,\mathbf{x} = -\mathbf{M}\,\mathbf{1}\,a_g(t)$$

The plugin writes it as 2*N* first-order ODEs (for diagonal **M**), with the sign convention of the
generated model (a<sub>g</sub> added to each storey acceleration):

$$x_i' = v_i, \qquad v_i' = a_g - \frac{1}{m_{ii}}\sum_j \left(c_{ij}\, v_j + k_{ij}\, x_j\right)$$

### 4.2 Input file

[`TestEQPlugin/res/testData/Input_EQ_Model.txt`](TestEQPlugin/res/testData/Input_EQ_Model.txt) describes a
5-storey building. The first non-comment line declares the format (`format=MATLAB` or `format=Plain`);
comments start with `#` or `/`; each matrix is square, rows are separated by `;`, values by `,` or spaces:

```text
format=MATLAB

# Mass Matrix M (kNs²/m)
M = [41.874, 0, 0, 0, 0;
     0, 44.874, 0, 0, 0;
     ...
     0, 0, 0, 0, 41.874];

# Stiffness Matrix K (kN/m)
K = [284444.444, -142222.222, 0, 0, 0;
     ...];

# Damping Matrix C (kNs/m)
C = [287.016, -113.94, 0, 0, 0;
     ...];
```

The converter checks that all three matrices exist, are square and have the same size, and reports
errors in the *Info* field of the window.

### 4.3 The plugin window

- **Converter** tab: input file (open dialog, `*.txt`), output file (save dialog, `*.dmodl`), *Info*
  status line and the **Convert** button.
- **Options** tab: model name, maximum number of iterations, integration step `dTime`, end time, and the
  check box **Use accelerometer data**. The text field below it holds the ground acceleration record
  (columns `time xAcc yAcc`); by default it contains the record of the 1979 Petrovac (Montenegro)
  earthquake from [`EQAccelData.cpp`](EQPlugin/src/EQAccelData.cpp) (credit: N. Ademović). You can paste
  any other record there.

### 4.4 What it generates

For the 5-storey input the plugin produces (shortened):

```text
Header:
    maxIter = 10
    report = Solver     // see the note in section 9
    ...
    dTime = 0.001
    endTime = 60.000
end
//Model created by a plugin-in converter
Model [type=DAE domain=real method=RK2 name="EQ model"]:
Vars [out=true]:
    x_1; x_2; x_3; x_4; x_5;
    v_1; v_2; v_3; v_4; v_5;
Params:
    m_11 = 41.874
    m_22 = 44.874
    ...
    k_11 = 284444.444; k_12 = -142222.222
    ...
    c_11 = 287.016; c_12 = -113.940
    ...
    a_g = 0    [out=true]
    a_1 = 0    [out=true]
    a_3 = 0    [out=true]
    a_5 = 0    [out=true]

DataSets:                                       // only with "Use accelerometer data"
    dsAccell [type=txt conn="$ModLoc/EQ_model.dacc" data="SELECT time, xAcc as ag"]

Samplers:
    accell [ds=dsAccell param="time" outVals="ag"] -> a_g

PreProc:
    sample(accell, t)                           // a_g(t) from the record, before every step

ODEs:
    x_1' = v_1
    ...
    v_1' =  a_g - (c_11*v_1 + c_12*v_2 + k_11*x_1 + k_12*x_2) / m_11
    ...
PostProc:
    a_1 =  a_g - (c_11*v_1 + c_12*v_2 + k_11*x_1 + k_12*x_2) / m_11
    ...
end
```

Without accelerometer data the plugin writes a short synthetic pulse into `PostProc` instead
(a<sub>g</sub> = 1 between 0.5 s and 0.65 s, −2 until 0.7 s, then 0), which is handy for quick tests.

The data record is saved next to the model as a `.dacc` text file and connected through `DataSets` and
`Samplers`. `$ModLoc` makes the path relative to the model, so the model, the data and the plots can be
moved together. Other prefixes: `$AppRes` (application resources), `$Home` (user's home folder), or a
full path.

For *N* ≥ 3 the plugin also writes a visual model with three line plots (storey shifts, relative shifts
between storeys, accelerations), so the user sees the building response immediately after pressing
*Simulate*.

```text
Model [name="Visualization of results"]:
Plots [backColor=auto]:
    linePlot [xLabel="Time [s]" yLabel="shifts" name="Shifts" anchor=TR legend=true nCols=1 anchorX=130 anchorY=35]:
        @x << t
        @y << x_1 [colorL=black colorD=red width=2 name="x_1"]
        @y << x_2 [colorL=darkGreen colorD=green width=2 name="x_2"]
        ...
    end
    linePlot [... name="Rel. shifts."]: ... end
    linePlot [... name="Accels"]: ... end
end
```

`colorL` / `colorD` are the line colors in light and dark desktop mode, `backColor=auto` follows the
system appearance.

### 4.5 Source files

| File | Content |
|---|---|
| [`EQPlugin.h`](EQPlugin/src/EQPlugin.h) | Export macro, `Options` structure, `createModel` declaration |
| [`EQPlugin.cpp`](EQPlugin/src/EQPlugin.cpp) | `Plugin` class, `getPluginInterface`, matrix parser (`loadMatrices`), model writer (`createModel`), data writer |
| [`WindowPlugin.h`](EQPlugin/src/WindowPlugin.h) | Plugin window (calls the cleaner on close) |
| [`TabView.h`](EQPlugin/src/TabView.h) | Tab view with the two pages |
| [`ViewConv.h`](EQPlugin/src/ViewConv.h) | *Converter* page: file dialogs, Convert button, calls `createModel` and `onComplete` |
| [`ViewOptions.h`](EQPlugin/src/ViewOptions.h) | *Options* page |
| [`EQAccelData.cpp`](EQPlugin/src/EQAccelData.cpp) | Default accelerometer record |
| `res/` | Resources and translations (`tr/EN`, `tr/BA`) |

---

## 5. Building

Prerequisites: CMake 3.18+, a C++20 compiler (Xcode/clang on macOS, Visual Studio on Windows, gcc/clang on
Linux) and the **natID SDK** installed in your home folder (`~/natID.SDK`), see
[github.com/idzafic/natID](https://github.com/idzafic/natID). The plugin links `natGUI`, `mu` and the
`matrix` library (`dense::DblMatrix` is used to read M, K, C).

Plugin only:

```bash
cd Plugin/EQPlugin
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

Plugin and the test host together (recommended during development, the host depends on the plugin and
both land in the same output folder):

```bash
cd Plugin/TestEQPlugin
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

On macOS you can also generate an Xcode project with `-G Xcode`, on Windows a Visual Studio solution
with `-G "Visual Studio 17 2022"`. The result is `eq1d.dylib` / `eq1d.dll` / `libeq1d.so`.

To start your own plugin, copy `EQPlugin`, rename the target in `EQPlugin.cmake`
(`set(EQPLUGIN_NAME eq1d)`), change `getMenuName`, `getModelType`, the window and the converter function.

---

## 6. Installing a plugin in dTwin

The dTwin application looks for plugins (shared libraries) in two places at start-up:

- the `plugins` folder inside the application resources (plugins shipped with dTwin), and
- the user's plugin folder, created by dTwin in the user's natID home folder
  (on macOS: `~/ba.natID/dTwin/plugins`).

Copy the built library into the user's plugin folder and restart dTwin. The plugin appears under
**Model → Import** with the name returned by `getMenuName()`.

On macOS a library built on your machine is not quarantined. A library downloaded from the internet may
have to be released first (`xattr -d com.apple.quarantine eq1d.dylib`) and must be built for the same
architecture as the application (arm64 or x86_64).

---

## 7. Testing with TestEQPlugin

`TestEQPlugin` is a minimal host that mimics what dTwin does:

1. At start it scans its own output folder (`PLUGIN_DIR`, set by CMake to the build output directory) for
   shared libraries, loads each with `syst::LibraryLoader`, calls `getPluginInterface()` and lists the
   `getMenuName()` results in a combo box.
2. The menu action allocates the two archives (`arch::MemoryOut::allocate(PageSize::Normal)` and
   `PageSize::Small`), calls `show(...)` and passes a cleaner that releases them.
3. In `onComplete` it loads `getOutFileName()` and the matching `.vmodl` and shows both texts side by side.

Run it, choose *EQ 1D Converter*, open the plugin, select
`TestEQPlugin/res/testData/Input_EQ_Model.txt` as input, choose an output `.dmodl` name and press
**Convert**. Then open the generated file in dTwin (or in Python with
`dTwin.createRealDynamicModel(dTwin.DynamicProblem.DAE, ...)` and `initFromFile`) and simulate.

---

## 8. Ideas for your own plugins

- **Power systems**: PSS/E RAW, CIM/CGMES, PowerFactory exports → power flow, state estimation or dynamic
  models (the Python MATPOWER converters in [`../Converters/PSA`](../Converters/PSA) show which equations to
  generate).
- **Mechanics**: FEM mass and stiffness matrices → modal or time-domain models (the earthquake example is
  the template).
- **Process and control**: a block diagram or a list of transfer functions → `TFs` with limits.
- **Data-driven**: read measurements from a database (ODBC, SQLite) and generate a WLS estimator with
  `DataSets` and `Samplers`.
- **Parametric studies**: a form with ranges and distributions → a model with `Distribs`, `Stats` and
  `Repeats`.

Because the plugin writes plain text, any logic you can program in C++ (and any library you can link)
can be used to build the model.

---

## 9. Checklist and common mistakes

- Export **only** `getPluginInterface`, with `extern "C"` and `PLUGIN_API`.
- Return a pointer to a **static** object; do not allocate a new plugin in every call.
- Copy the archive pointers in `show`; never release them yourself, call the **cleaner** when the window
  closes.
- Handle a second `show` call while the window is open (focus it).
- Return the correct `getMaxSupportedArchiveParts()`: `2` if you write a visual model, else `1`.
- Write numbers with a "C" locale (`mu::ScopedCLocale`), otherwise a comma decimal separator breaks the
  model on some systems.
- Generate valid header values: `report` accepts `Solved`, `All` or `AllDetails` (any other value is
  treated as `AllDetails`; the example currently writes `Solver`).
- Use `$ModLoc/...` for data files written next to the model.
- Validate the input and report errors in the plugin window rather than producing a model that does not
  parse.
- Call `onComplete(this)` only after the model is completely written.
