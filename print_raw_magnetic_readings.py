#!/usr/bin/python3
"""Print raw magnetometer readings from the Pico in imu calibration mode."""

import sys
import time
from pathlib import Path

import numpy as np
import serial

sys.path.insert(0, str(Path(__file__).resolve().parent / "ros_packages" / "imu_calibration"))
from imu_calibration.calibration_utils import BAUD_RATE, find_pico_port, parse_imucal_line


def main() -> None:
    port = find_pico_port()
    print(f"Listening on {port} at {BAUD_RATE} baud...")
    with serial.Serial(port, baudrate=BAUD_RATE, timeout=0.1) as ser:
        ser.reset_input_buffer()
        last_print = 0.0
        while True:
            raw = ser.readline().decode("ascii", errors="ignore")
            parsed = parse_imucal_line(raw)
            if parsed is None:
                continue
            _, _, mag_ut = parsed
            now = time.monotonic()
            if now - last_print >= 0.1:
                last_print = now
                print(
                    f"mag_ut=[{mag_ut[0]:8.2f}, {mag_ut[1]:8.2f}, {mag_ut[2]:8.2f}] uT | "
                    f"|B|={np.linalg.norm(mag_ut):7.2f} uT"
                )


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
