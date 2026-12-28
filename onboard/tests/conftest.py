import os
import shlex
import shutil
import subprocess
from pathlib import Path

import pytest

ONBOARD = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="session")
def program(tmp_path_factory):
    """program(name) -> the command that runs one of the C++ programs.

    SOCCAT_BUILD=/path/to/build uses programs built earlier, and SOCCAT_RUNNER=qemu-aarch64-static runs them through
    an emulator.
    """
    build = os.environ.get("SOCCAT_BUILD")
    if not build:
        if not shutil.which("cmake"):
            pytest.skip("cmake is not installed")
        build = tmp_path_factory.mktemp("build")
        subprocess.run(["cmake", "-S", ONBOARD, "-B", build], check=True, capture_output=True)
        subprocess.run(["cmake", "--build", build, "-j"], check=True, capture_output=True)
    runner = shlex.split(os.environ.get("SOCCAT_RUNNER", ""))
    return lambda name: [*runner, str(Path(build) / name)]
