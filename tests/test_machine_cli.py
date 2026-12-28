"""The installed task shape and direct commands use the same verification API."""

import json

import pytest

from os_mech import capabilities, cli, example, run_task


@pytest.mark.parametrize(
    "op,command,document,query",
    [
        ("check_contacts", "contacts", "assembly", "contacts"),
        ("analyze_intervals", "intervals", "assembly", "request"),
        ("check_service", "service", "subject", "plan"),
        ("run_stations", "stations", "document", "plan"),
        ("operating_envelope", "operating-envelope", "document", "study"),
    ],
)
def test_shortcuts(op, command, document, query, tmp_path, capsys):
    task = example(op)
    args = task["args"]
    expected = run_task(task)
    info = capabilities()
    assert command in info["queries"] and op in info["tasks"]["operations"]
    assert expected["schema"] == info["machine_checks"][op]["report"]

    def write(name, value):
        path = tmp_path / (name + ".json")
        path.write_text(json.dumps(value), encoding="utf8")
        return str(path)

    out = tmp_path / "out.json"
    request = args[query] if query != "contacts" else {"contacts": args[query]}
    call = [command, write("model", args[document]), write("request", request)]
    if "requirements" in args:
        call.extend(["--requirements", write("criteria", args["requirements"])])
    assert cli.main([*call, "--out", str(out)]) == 0
    assert json.loads(out.read_bytes()) == json.loads(json.dumps(expected))
    capsys.readouterr()
    before = out.read_bytes()
    assert cli.main([*call, "--out", str(out)]) == 2 and out.read_bytes() == before
    capsys.readouterr()
    if command == "contacts":
        assert cli.main([*call, "--position", "lid=2.25"]) == 1
        assert json.loads(capsys.readouterr().out)["pairs"][0]["reason"] == "missing_contact"
        assert cli.main([*call, "--position", "lid=2.0000002"]) == 3
        assert json.loads(capsys.readouterr().out)["status"] == "unknown"
        assert cli.main([*call[:-1], write("extra", dict(request, extra=1))]) == 2
    elif command == "stations":
        assert cli.main([*call, "--position", "lid=2.25"]) == 2
    elif command == "operating-envelope":
        assert cli.main([command, "-", call[2], "--requirements", "-"]) == 2
