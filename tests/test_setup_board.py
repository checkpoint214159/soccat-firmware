import os
import shutil
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parent.parent / "board" / "setup-board.sh"

ARMBIAN_DEFAULT = """verbosity=1
bootlogo=false
console=both
overlay_prefix=rk35xx
fdtfile=rockchip/rk3566-radxa-zero-3w-aic8800ds2.dtb
rootdev=UUID=1234
rootfstype=ext4
"""

pytestmark = pytest.mark.skipif(shutil.which("bash") is None, reason="needs bash")


def setup(tmp_path, env_text=ARMBIAN_DEFAULT, masked=False):
    env_txt = tmp_path / "armbianEnv.txt"
    env_txt.write_text(env_text)
    overlays = tmp_path / "overlay"
    overlays.mkdir()
    (overlays / "rk3568-uart2-m0.dtbo").write_text("")
    log = tmp_path / "systemctl.log"
    stub = tmp_path / "systemctl"
    state = "masked" if masked else "enabled"
    stub.write_text(f'#!/bin/sh\necho "$@" >> {log}\n[ "$1" = is-enabled ] && echo {state}\nexit 0\n')
    stub.chmod(0o755)
    env = dict(os.environ, ENV_TXT=str(env_txt), OVERLAY_DIR=str(overlays), SYSTEMCTL=str(stub))
    env.pop("SUDO_USER", None)
    return env_txt, log, env


def run(env, *args):
    return subprocess.run(["bash", str(SCRIPT), *args], env=env, capture_output=True, text=True)


def keys(path):
    return dict(line.split("=", 1) for line in path.read_text().splitlines() if "=" in line)


def test_fresh_armbian_env(tmp_path):
    env_txt, log, env = setup(tmp_path)
    r = run(env)
    assert r.returncode == 0, r.stderr
    k = keys(env_txt)
    assert k["overlay_prefix"] == "rk3568"
    assert k["overlays"] == "uart2-m0"
    assert k["console"] == "display"
    assert k["fdtfile"] == "rockchip/rk3566-radxa-zero-3w-aic8800ds2.dtb"
    assert (tmp_path / "armbianEnv.txt.soccat.bak").read_text() == ARMBIAN_DEFAULT
    assert "mask serial-getty@ttyS2.service" in log.read_text()
    assert "Reboot" in r.stdout


def test_keeps_existing_overlays_and_is_idempotent(tmp_path):
    env_txt, log, env = setup(tmp_path, ARMBIAN_DEFAULT + "overlays=i2c3-m0\n")
    assert run(env).returncode == 0
    first = env_txt.read_text()
    assert keys(env_txt)["overlays"] == "i2c3-m0 uart2-m0"
    second = tmp_path / "second"
    second.mkdir()
    env_txt2, log2, env2 = setup(second, first, masked=True)
    r = run(env2)
    assert r.returncode == 0
    assert env_txt2.read_text() == first
    assert "nothing to change" in r.stdout


def test_dry_run_changes_nothing(tmp_path):
    env_txt, log, env = setup(tmp_path)
    r = run(env, "--dry-run")
    assert r.returncode == 0
    assert env_txt.read_text() == ARMBIAN_DEFAULT
    assert "console=display" in r.stdout
    assert "mask" not in (log.read_text() if log.exists() else "").replace("is-enabled", "")


def test_warns_when_overlay_file_missing(tmp_path):
    env_txt, log, env = setup(tmp_path)
    (Path(env["OVERLAY_DIR"]) / "rk3568-uart2-m0.dtbo").unlink()
    r = run(env)
    assert r.returncode == 0 and "missing" in r.stderr


def test_rejects_unknown_option(tmp_path):
    env_txt, log, env = setup(tmp_path)
    assert run(env, "--bogus").returncode != 0
