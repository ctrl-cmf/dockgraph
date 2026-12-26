import json
import subprocess
import sys

import pytest

from dockgraph.cli import main

from helpers import EXAMPLES, chain_of_cubes, close, write

CHAIN = str(EXAMPLES / "chain.json")


def test_stdout(capsys):
    assert main([CHAIN]) == 0
    out = capsys.readouterr().out
    layout = json.loads(out)
    assert layout["name"] == "chain"
    assert len(layout["thrusters"]) == 6
    assert '"position": [0.295616, 0.0, 0.0]' in out


def test_output_file(tmp_path, capsys):
    out = tmp_path / "layout.json"
    assert main([CHAIN, "-o", str(out), "--origin", "root", "--root", "body", "--name", "merged"]) == 0
    layout = json.loads(out.read_text())
    assert layout["name"] == "merged"
    assert close(layout["thrusters"][1]["position"], (-0.1, 0.12, 0))
    assert capsys.readouterr().out == ""


def test_poses(capsys):
    assert main([str(EXAMPLES / "ring.json"), "--poses"]) == 0
    poses = json.loads(capsys.readouterr().out)
    assert list(poses) == ["c1", "c2", "c3", "c4"]
    assert close(poses["c3"]["position"], (0.1, 0.1, 0))


def test_errors(tmp_path, capsys):
    assert main([str(tmp_path / "missing.json")]) == 1
    assert "dockgraph:" in capsys.readouterr().err

    bad = tmp_path / "bad.json"
    bad.write_text("{")
    assert main([str(bad)]) == 1
    assert "invalid JSON" in capsys.readouterr().err

    data = chain_of_cubes(3)
    data["connections"].pop()
    assert main([write(tmp_path, data)]) == 1
    assert "not connected" in capsys.readouterr().err


def test_bad_digits(capsys):
    assert main([CHAIN, "--digits=-1"]) == 2
    assert "--digits must be zero" in capsys.readouterr().err


def test_digits(capsys):
    assert main([CHAIN, "--digits", "3"]) == 0
    assert "0.296" in capsys.readouterr().out


def test_module_run():
    res = subprocess.run([sys.executable, "-m", "dockgraph", CHAIN], capture_output=True, text=True)
    assert res.returncode == 0
    assert json.loads(res.stdout)["name"] == "chain"


def test_output_works_with_thrustmix_cli(tmp_path):
    pytest.importorskip("thrustmix")
    out = tmp_path / "layout.json"
    assert main([CHAIN, "-o", str(out)]) == 0
    res = subprocess.run(
        [sys.executable, "-m", "thrustmix", "solve", str(out), "-w", "surge=1"],
        capture_output=True, text=True,
    )
    assert res.returncode == 0, res.stderr
