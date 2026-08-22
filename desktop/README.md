# Navigation Desktop

`navdesk.exe` is the native Windows desktop shell for the navigation simulator.
It does not use the web frontend or the Python backend. The application starts
`navsim.exe` in a worker thread, streams its output into the log pane, and
writes the normal CSV, JSON, and GeoJSON result files.

## Build

Run the repository `build.bat`. The build directory will contain:

- `navdesk.exe`: desktop application
- `navsim.exe`: command-line computation engine

Keep the build directory directly below the repository root. The desktop
application resolves `config/`, `data/`, and `results/` from that layout, so it
can be started by double-clicking the executable or from a terminal.

## Run

Start `build\\navdesk.exe`, select an IMU and mode, then click **Run
experiment**. Results are written to the selected output directory under the
repository root. The existing command-line interface remains available for
automation and regression testing.
