"""Send simulated wrist images and joint states to the local ACT worker."""

import json
import os
from pathlib import Path
from queue import Empty, Queue
import subprocess
from threading import Thread

import numpy as np

from act_worker import SHAPE


ACT_FPS = 25
ACT_PYTHON = Path(r"C:\Users\USER\Desktop\rob\.venv\Scripts\python.exe")


class ActClient:
    def __init__(self, folder, python, device, limits, log):
        self.folder = folder
        self.python = python
        self.device = device
        self.log = log
        self.process = None
        self.requests = Queue()
        self.replies = Queue()
        self.limits = np.asarray(limits)
        # SO-101 follower observations are degrees for the arm, and 0–100 for the jaw.
        self.scale = np.r_[np.full(5, np.pi / 180), np.ptp(self.limits[-1]) / 100]
        self.offset = np.r_[np.zeros(5), self.limits[-1, 0]]
        override = folder / "sim_act.json"
        if override.is_file():
            mapping = json.loads(override.read_text(encoding="utf-8-sig"))
            self.scale = np.asarray(mapping["radians_per_model_unit"], dtype=float)
            self.offset = np.asarray(mapping["zero_rad"], dtype=float)
        if (self.scale.shape != (6,) or self.offset.shape != (6,) or not np.isfinite(self.scale).all()
                or not np.isfinite(self.offset).all() or np.any(self.scale == 0)):
            raise ValueError("sim_act.json requires six finite scales (nonzero) and offsets")

    def start(self):
        env = os.environ.copy()
        for key in ("PYTHONPATH", "PYTHONHOME"):
            env.pop(key, None)
        with self.log.open("w", encoding="utf-8") as stderr:
            self.process = subprocess.Popen(
                [str(self.python), "-u", str(Path(__file__).with_name("act_worker.py")),
                 str(self.folder), "--device", self.device],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=stderr, env=env,
                creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0,
            )
        Thread(target=self.exchange, daemon=True).start()
        if not self.receive(timeout=60).get("ready"):
            raise RuntimeError("ACT worker sent an invalid startup response")

    def exchange(self):
        def read_reply():
            line = self.process.stdout.readline()
            if not line:
                raise RuntimeError("ACT worker stopped")
            self.replies.put(json.loads(line))

        try:
            read_reply()
            while (request := self.requests.get()) is not None:
                header, pixels = request
                self.process.stdin.write(header)
                self.process.stdin.write(pixels)
                self.process.stdin.flush()
                read_reply()
        except (OSError, RuntimeError, ValueError) as exc:
            self.replies.put({"error": str(exc)})

    def receive(self, timeout):
        try:
            reply = self.replies.get(timeout=timeout)
        except Empty as exc:
            raise RuntimeError(f"ACT worker timed out; see {self.log}") from exc
        if "error" in reply:
            raise RuntimeError(f'{reply["error"]}; see {self.log}')
        return reply

    def predict(self, rgb, joint_rad):
        if rgb.shape != (SHAPE[1], SHAPE[2], 3) or rgb.dtype != np.uint8:
            raise ValueError(f"Expected H×W×3 uint8 wrist frame, got {rgb.shape} {rgb.dtype}")
        joint_rad = np.asarray(joint_rad)
        if joint_rad.shape != (6,) or not np.isfinite(joint_rad).all():
            raise ValueError("Expected six finite simulated joint positions")
        if self.process is None:
            self.start()
        model_state = (joint_rad - self.offset) / self.scale
        model_state[-1] = np.clip(model_state[-1], 0.0, 100.0)
        header = json.dumps({"state": model_state.tolist()}).encode("ascii") + b"\n"
        self.requests.put((header, rgb.tobytes()))
        action = np.asarray(self.receive(timeout=10).get("action"), dtype=float)
        if action.shape != (6,) or not np.isfinite(action).all():
            raise ValueError("Expected six finite ACT joint positions")
        action[-1] = np.clip(action[-1], 0.0, 100.0)
        target = action * self.scale + self.offset
        # Bound the lead of each target over the measured position, even after replanning.
        max_lead = np.deg2rad([5.0, 5.0, 5.0, 5.0, 5.0, 8.0])
        target = np.clip(target, joint_rad - max_lead, joint_rad + max_lead)
        return np.clip(target, self.limits[:, 0], self.limits[:, 1])

    def close(self):
        if self.process is None:
            return
        self.requests.put(None)
        if self.process.poll() is None:
            self.process.terminate()
        self.process.wait()
        self.process.stdin.close()
        self.process.stdout.close()
