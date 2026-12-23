"""Compile real firmware scheduling, time sync and payload code on the host."""
from pathlib import Path
import os
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "src/main.cpp").read_text()

sections = {
    "sensor-types": ("struct Sht45Reading\n", "struct Bme280Calibration\n"),
    "wind-implementation": ("WindSpeedReading readWindSpeed()\n", "SensorReadings readAllSensors()"),
    "wifi-implementation": ("// Wi-Fi connection and clock\n", "bool validBcd"),
    "sampling-implementation": ("void printSensorReadings", "// LoRaWAN payload"),
    "payload-implementation": ("// LoRaWAN payload\n", "void setup()"),
    "loop-implementation": ("void loop()\n", None),
}
with tempfile.TemporaryDirectory(prefix="capstone-firmware-") as directory:
    work = Path(directory)
    for name, (start, end) in sections.items():
        offset = source.index(start)
        limit = source.index(end, offset) if end else len(source)
        (work / f"{name}.inc").write_text(source[offset:limit])

    executable = work / "test-firmware"
    subprocess.run([
        os.environ.get("CXX", "clang++"), "-std=c++17", "-Wall", "-Wextra",
        "-Wpedantic", "-Werror", "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all", "-I" + str(root / "include"), "-I" + str(work),
        str(root / "test/test-firmware.cpp"), "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)
