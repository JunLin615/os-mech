# OS Mech

Build and inspect mechanical parts and assemblies from Python or JSON. OS Mech
uses Open CASCADE locally. You can exchange STEP files, check clearances,
test motion and query CAD faces without a display or a rendering engine.

## Install and run

One install includes the CAD engine, fasteners, manufacturing checks and an
offline agent skill. Run `os-mech capabilities` for machine-readable discovery.

Use CPython 3.11–3.14 and a platform supported by the
[native dependency](https://pypi.org/project/cadquery-ocp-novtk/8.0.1.2.0/#files).
In a fresh directory, try six bore sizes against a fixed shaft.

```sh
python -m pip install os-mech
os-mech example repair --out trial.json
os-mech task trial.json
```

The smallest passing change increases the bore radius from 10.7 to 11 mm.
The gap increases from 0.2 to 0.5 mm. To try the Python API with a bundled part,
run the following in the same environment.

```python
from os_mech import build, example
from os_mech.observation import observe

plate = build(example("plate.json"))
packet = observe(plate)
print(packet["schema"], packet["observation_id"])
```

## Check a two-bolt fixture

~~~sh
os-mech kit guide skill
os-mech kit example fastener_group --out fixture.json
os-mech kit run fixture.json
~~~

~~~python
from os_mech import kit

result = kit.run(kit.example("thermal_gap"))
print(result["schema"])
~~~

The `os-mech-kit` command and `os_mech_kit` import are included for compatibility.
Run `os-mech guide tasks` for the offline guide.
[OS Render](https://github.com/JunLin615/os-render) can render the observation
packet separately. See the [catalog sources and limits](https://github.com/JunLin615/os-mech/blob/main/kit/docs/sources.md)
before selecting actual hardware or cutting tools.

Use trusted local input. A passing result applies only to the stated checks.
Review coverage, sampling and unresolved cases before relying on the result.

[Documentation](https://github.com/JunLin615/os-mech#readme) ·
[JSON protocol](https://github.com/JunLin615/os-mech/blob/main/docs/protocol.md) ·
[Releases](https://github.com/JunLin615/os-mech/releases)

OS Mech is MIT licensed. Native dependencies retain their own licenses.
