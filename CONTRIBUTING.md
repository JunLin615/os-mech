# Contributing to OS Mech

Start with the [plate and shaft example](README.md) and the [protocol](docs/protocol.md).
Issues and pull requests can be in English or Chinese. A useful bug report gives a commit,
the smallest shareable input, a command, and the expected and observed values with units.
Keep private drawings, credentials and customer data out of public reports.

## Work in parallel

Pick a small outcome a caller can verify. When several people or agents work together,
agree on the shared input, output and failure cases first. Name one writer per file and
one person or agent to integrate the results. For example, split a new operation this way.

| Owner | Work and evidence |
| --- | --- |
| Model | Validate fields and resolve parameters in `src/os_mech/model.py`. Exercise a malformed input. |
| Kernel | Implement the solid and measurements behind `_kernel`. Compare a simple case against an analytic result. |
| Integration | Connect the public API and CLI, update the protocol and examples, then try a passing and a failing design. |

Use a separate branch, worktree and virtual environment per writer. A branch name such as
`agent/lee/profile-validation` makes ownership visible. Give each writer their own tests.
Coordinate changes to shared files such as `pyproject.toml` and `uv.lock` through one owner.
Hand off the commit, behavior, checks run and open questions. Resolve interface changes
with the affected owner before editing their files.

Keep Open CASCADE objects behind the kernel boundary. Make operations usable independently.
The caller supplies the design criteria. Preserve the same requirements when comparing
candidates, and distinguish failed criteria, invalid input and inconclusive measurements.

## Choose the checks

Use [uv](https://docs.astral.sh/uv/) and a supported CPython from [pyproject.toml](pyproject.toml).
From the worktree root, create a local environment and try one round trip.

```sh
uv sync --frozen --python 3.14
uv run --no-sync os-mech run examples/plate.json --requirements examples/shaft.json
```

Expect exit 0 and a 0.5 mm gap. For a failing example, append `--set bore=10.8`.
Expect exit 1 and a 0.3 mm gap. Choose the smallest useful check for your change.
For prose, reading the diff may be enough. For a bug, try the reproducer. For code,
select the affected tests or run the same checks as the Linux job.

```sh
uv run --no-sync pytest -q
uv run --no-sync pytest -q kit/tests
uv run --no-sync ruff check src tests examples benchmarks kit tools .github/scripts
uv run --no-sync ruff format --check src tests examples benchmarks kit tools .github/scripts
```

The [CI workflow](.github/workflows/ci.yml) runs only on request. Choose **Actions → CI →
Run workflow**, select the branch, then choose `focus` for Linux or [`flight`](docs/flight.md)
for an occasional cross-platform inspection. Neither suite publishes a package.

## Finish a change

Describe the change, link any issue and report what you ran, including known failures
or no checks. Use `Closes #123` for a complete fix and `Refs #123` for partial progress.
Fix defects that prevent the requested outcome. Record unrelated findings separately.

Developers can make implementation and technical schema decisions within their assignment.
An owner-authorized developer with merge rights can merge their focused PR once Git can
combine the branches. Respect any narrower delegation to a coordinator. Resolve real
conflicts. A moving base alone requires no update or
rerun. CI and independent review are optional unless requested. External contributions
receive maintainer review. Release versions, tags and publication need separate authorization.

Contributions are licensed under the [MIT License](LICENSE).
