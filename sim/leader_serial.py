"""Read raw leader encoders through LeRobot without sending position goals."""
import argparse
import contextlib
import json
from pathlib import Path
import sys
import tempfile
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    args = parser.parse_args()
    stream = sys.stdout
    with contextlib.redirect_stdout(sys.stderr), tempfile.TemporaryDirectory(prefix="r4-leader-") as folder:
        try:
            import serial
        except ModuleNotFoundError:
            parser.exit(2, "USB leader input needs pyserial in LEROBOT_PYTHON.\n")
        from lerobot.teleoperators.so_leader import SOLeader, SOLeaderTeleopConfig

        leader = SOLeader(SOLeaderTeleopConfig(port=args.port, calibration_dir=Path(folder)))
        leader.bus.connect()
        try:
            while True:
                start = time.monotonic()
                sample = leader.bus.sync_read("Present_Position", normalize=False)
                print(json.dumps(sample, allow_nan=False), file=stream, flush=True)
                time.sleep(max(0.0, 0.04 - (time.monotonic() - start)))
        finally:
            leader.bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    main()
