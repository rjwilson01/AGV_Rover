import json
import socket
import time


class TabletRemoteBridge:
    """Non-blocking UDP receiver for the Android tablet touch controller."""

    def __init__(self, host: str = "127.0.0.1", port: int = 9999, timeout: float = 0.25):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.timeout = timeout
        self.last_rx = 0.0
        self.connected = False
        self.left = (0.0, 0.0)
        self.right = (0.0, 0.0)
        self.heights: list[float] | None = None
        self.toggles: dict[str, bool] = {}
        self.pending_actions: list[str] = []
        self.pads: dict | None = None            # panel layout page: touch areas {panel: {c, n, x, y}}
        self.sliders: dict | None = None         # and its sliders {slot: {c, n, v}} (see tabletmap.py)
        self.direct: dict | None = None          # latest 'direct' (Actuators page) message, consumed once by the control window

    def poll(self) -> bool:
        """Drain queued UDP packets. Returns True if at least one packet arrived."""
        got = False
        while True:
            try:
                raw, _ = self.sock.recvfrom(4096)
                msg = json.loads(raw.decode("utf-8"))
                self.last_rx = time.monotonic()
                self.connected = True
                got = True
                if "left" in msg:
                    self.left = (float(msg["left"]["x"]), float(msg["left"]["y"]))
                if "right" in msg:
                    self.right = (float(msg["right"]["x"]), float(msg["right"]["y"]))
                if "heights" in msg and isinstance(msg["heights"], list):
                    self.heights = [float(v) for v in msg["heights"]]
                if "toggles" in msg:
                    self.toggles.update({k: bool(v) for k, v in msg["toggles"].items()})
                if isinstance(msg.get("pads"), dict):
                    self.pads = msg["pads"]
                if isinstance(msg.get("sliders"), dict):
                    self.sliders = msg["sliders"]
                if isinstance(msg.get("direct"), dict):
                    self.direct = msg["direct"]
                if msg.get("action"):
                    self.pending_actions.append(str(msg["action"]))
            except BlockingIOError:
                break
            except Exception:
                continue

        if self.connected and (time.monotonic() - self.last_rx > self.timeout):
            self.left = (0.0, 0.0)
            self.right = (0.0, 0.0)
            if self.pads:                                   # the link dropped: every touch area reads centred
                self.pads = {k: dict(v, x=0.0, y=0.0) for k, v in self.pads.items() if isinstance(v, dict)}
        return got

    def close(self):
        self.sock.close()
