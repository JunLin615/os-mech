# Portable OS Mech for Windows x64

**OS Mech uses Open CASCADE Technology (OCCT), copyright OPEN CASCADE SAS,
under LGPL 2.1 with the [Open CASCADE exception](https://raw.githubusercontent.com/Open-Cascade-SAS/OCCT/V8_0_1/OCCT_LGPL_EXCEPTION.txt).**

## Use the local ZIP

Check the ZIP against a trusted SHA-256 value before extracting it to a new directory.
Keep the tree together. The launchers use their own embedded Python and preserve the
caller's working directory. No system Python, uv, installer or network is needed to run.
From the extracted directory in PowerShell, try the following commands.

```powershell
.\os-mech.cmd capabilities
.\os-mech.cmd guide tasks
.\os-mech.cmd task .\examples\agent-workflow.json
.\os-mech.cmd run .\examples\plate.json --requirements .\examples\shaft.json --step plate.step
.\os-mech.cmd import plate.step --out replay.json
.\runtime\python.exe -I -B -X utf8 .\verify.py
```

Choose fresh output names. The workflow should measure a 1.5 mm wall and the plate
a 0.5 mm gap. Commands emit JSON. Exit 1 means a failed requirement, 2 a request or
I/O error, and 3 an unresolved result. To send data without shell quoting, pipe a
UTF-8 request to `os-mech.cmd task -`. A program calling the CLI can launch
`runtime\python.exe -I -B -X utf8 -m os_mech` directly with a list of arguments.
Workers run under the caller's permissions. Use trusted input.

## Build from a checkout

Run the builder from a trusted Git worktree with CPython 3.11–3.14, Git and uv.
The paths below are examples. Use a new destination outside the checkout and a
uv cache containing the Hatchling build dependencies.

```powershell
$py = (Resolve-Path .\.venv\Scripts\python.exe).Path
$uv = 'C:\Tools\uv.exe'
$git = 'C:\Program Files\Git\cmd\git.exe'
& $py -I -B tools\portable\build.py --list-inputs
& $py -I -B tools\portable\build.py --uv $uv --git $git --inputs D:\staging\inputs --out-dir D:\staging\test1 --smoke
```

Stage the three files printed by `--list-inputs` in the input directory using their
original filenames. The builder checks the [CPython 3.14.11 64-bit embeddable ZIP](https://www.python.org/downloads/release/python-31411/)
against its pinned digest and both OCP wheels against `uv.lock`. It builds the engine
wheel with `uv build --offline --wheel`. To add the optional `os-mech-kit.cmd`, pass
`--kit-wheel` with a trusted compatible pure `os_mech_kit` wheel containing a module
entry point and bundled examples. Its dependencies must already be provided by this bundle.
The builder includes tracked JSON examples and the guides packaged in the engine wheel.

With Kit installed, run `os-mech-kit.cmd guide skill` and fetch runnable requests with
`os-mech-kit.cmd example fastener_group --out group.json`. Evaluate this two-bolt
fixture with `os-mech-kit.cmd run group.json`. The verifier independently checks the
installed skill, a 1.2 mm bolt protrusion and a blocked holder on a plunge, passing
the packaged requests to the Kit launcher via standard input.

The output contains the project wheel, a ZIP and its SHA-256 sidecar. The ZIP's
`manifest.json` records the checkout revision and dirty flag, tool versions, input
hashes and a SHA-256 for each payload file. Rebuild with the same clean checkout,
wheel inputs, cache and toolchain to compare ZIP bytes. A digest cannot authenticate
the publisher. The [embedded interpreter](https://docs.python.org/3.14/using/windows.html#the-embeddable-package)
uses a [relative module search path](https://docs.python.org/3.14/library/sys_path_init.html#pth-files).
No host packages or system DLLs are copied.

`--smoke` extracts the finished ZIP to a new path containing spaces and Chinese text.
The included verifier checks the payload, then runs discovery, installed help, a STEP
round trip, a failing bore, an isolated workflow and a batch with three passes, two
failures and one unknown. It restricts PATH to System32 and provides misleading
Python environment variables. A workstation can still have system runtime DLLs.
Test the archive on a fresh Windows x64 machine before claiming clean-machine support.

## Native notices and redistribution

This is a local build. Keep the OS Mech `LICENSE`, Python's `runtime/LICENSE.txt`,
the wheel metadata and all bundled notices and licenses. OCP and its proxy declare
Apache 2.0. Under `runtime/vendor/cadquery_ocp_novtk/`, see `LICENSE`, `NOTICE`,
`THIRD-PARTY-NOTICES.txt`, `CORRESPONDING-SOURCE.txt`, `BUILD-MANIFEST.txt` and
`licenses/`. The distribution's second license tree is under its `.dist-info`.
Keep the native libraries in `cadquery_ocp_novtk.libs` replaceable.
Review the corresponding sources and patches, third-party terms and
[Microsoft redistribution terms](https://learn.microsoft.com/en-us/cpp/windows/redistributing-visual-cpp-files)
before sharing binaries.
