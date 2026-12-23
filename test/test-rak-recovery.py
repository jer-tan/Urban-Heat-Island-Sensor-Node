"""Compile the production RAK modem controller against a timed host UART."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="capstone-rak-") as directory:
    executable = Path(directory) / "test-rak-recovery"
    subprocess.run([
        os.environ.get("CXX", "clang++"), "-std=c++17", "-Wall", "-Wextra",
        "-Wpedantic", "-Werror", "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all", "-I" + str(root / "include"),
        str(root / "src/rak-modem.cpp"), str(root / "test/test-rak-recovery.cpp"),
        "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)
