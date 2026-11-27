"""Local browser dashboard for the dual-RX nRF24 receiver."""

from __future__ import annotations

import json
import math
import os
import tempfile
import threading
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import TYPE_CHECKING
from urllib.parse import parse_qs, urlsplit

if TYPE_CHECKING:
    from nrf24_receiver import ReceiverMeasurement


class ReceiverDashboard:
    MAX_CALIBRATION_POINTS = 1000
    MAX_REQUEST_BYTES = 64 * 1024
    MAX_PACKET_HISTORY = 100
    MAX_SPECTRUM_HISTORY = 90

    def __init__(
        self,
        port: int = 8765,
        open_browser: bool = True,
        calibration_path: Path | None = None,
    ):
        if not 1 <= port <= 65535:
            raise ValueError("dashboard port must be between 1 and 65535")
        self.port = port
        self.open_browser = open_browser
        self.calibration_path = calibration_path or Path(__file__).with_name(
            "nrf24_range_calibration.json"
        )
        self._lock = threading.Lock()
        self._latest: ReceiverMeasurement | None = None
        self._packets: deque[dict[str, object]] = deque(
            maxlen=self.MAX_PACKET_HISTORY
        )
        self._spectra: deque[dict[str, object]] = deque(
            maxlen=self.MAX_SPECTRUM_HISTORY
        )
        self._spectrum_sequence = 0
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    @classmethod
    def _validate_calibration_points(
        cls, value: object
    ) -> list[dict[str, float]]:
        if not isinstance(value, list) or len(value) > cls.MAX_CALIBRATION_POINTS:
            raise ValueError(
                f"calibration must contain at most {cls.MAX_CALIBRATION_POINTS} points"
            )

        points = []
        for index, point in enumerate(value):
            if not isinstance(point, dict) or set(point) != {"distance", "power"}:
                raise ValueError(f"calibration point {index + 1} is invalid")
            raw_distance = point["distance"]
            raw_power = point["power"]
            if (
                isinstance(raw_distance, bool)
                or not isinstance(raw_distance, (int, float))
                or isinstance(raw_power, bool)
                or not isinstance(raw_power, (int, float))
            ):
                raise ValueError(f"calibration point {index + 1} is invalid")
            try:
                distance = float(raw_distance)
                power = float(raw_power)
            except OverflowError as exc:
                raise ValueError(f"calibration point {index + 1} is invalid") from exc
            if not math.isfinite(distance) or not math.isfinite(power) or distance <= 0:
                raise ValueError(f"calibration point {index + 1} is invalid")
            points.append({"distance": float(distance), "power": float(power)})
        return points

    def load_calibration(self) -> tuple[list[dict[str, float]], bool]:
        with self._lock:
            try:
                content = self.calibration_path.read_text(encoding="utf-8")
            except FileNotFoundError:
                return [], False
            except OSError as exc:
                raise RuntimeError(
                    f"could not read {self.calibration_path}: {exc}"
                ) from exc

            try:
                value = json.loads(content)
                points = self._validate_calibration_points(value)
            except (json.JSONDecodeError, ValueError) as exc:
                raise RuntimeError(
                    f"invalid calibration file {self.calibration_path}: {exc}"
                ) from exc
            return points, True

    def save_calibration(self, value: object) -> list[dict[str, float]]:
        points = self._validate_calibration_points(value)
        temporary_path = None
        with self._lock:
            try:
                with tempfile.NamedTemporaryFile(
                    mode="w",
                    encoding="utf-8",
                    dir=self.calibration_path.parent,
                    prefix=f".{self.calibration_path.name}.",
                    suffix=".tmp",
                    delete=False,
                ) as temporary_file:
                    temporary_path = Path(temporary_file.name)
                    json.dump(points, temporary_file, allow_nan=False, indent=2)
                    temporary_file.write("\n")
                    temporary_file.flush()
                    os.fsync(temporary_file.fileno())
                os.replace(temporary_path, self.calibration_path)
            except OSError as exc:
                if temporary_path is not None:
                    temporary_path.unlink(missing_ok=True)
                raise RuntimeError(
                    f"could not save {self.calibration_path}: {exc}"
                ) from exc
        return points

    def publish(self, measurement: ReceiverMeasurement) -> None:
        packet = self._measurement_data(measurement)
        with self._lock:
            self._latest = measurement
            self._packets.append(packet)

    @staticmethod
    def _measurement_data(measurement: ReceiverMeasurement) -> dict[str, object]:
        return {
            "sequence": measurement.sequence,
            "timestamp": measurement.timestamp,
            "channel": measurement.channel,
            "bearing_degrees": measurement.bearing_degrees,
            "bearing_status": measurement.bearing_status,
            "power_db": measurement.power_db,
            "rx1_power_db": measurement.rx1_power_db,
            "rx2_power_db": measurement.rx2_power_db,
            "rx1_decoded_packets": measurement.rx1_decoded_packets,
            "rx2_decoded_packets": measurement.rx2_decoded_packets,
            "payload_hex": measurement.payload_hex,
            "payload_text": measurement.payload_text,
        }

    def publish_spectrum(
        self,
        timestamp: float,
        sample_rate: float,
        center_frequency: float,
        rx1_db: list[float],
        rx2_db: list[float],
    ) -> None:
        if (
            not math.isfinite(timestamp)
            or not math.isfinite(sample_rate)
            or sample_rate <= 0
            or not math.isfinite(center_frequency)
            or center_frequency <= 0
        ):
            raise ValueError("spectrum metadata must be finite and positive")
        if (
            not rx1_db
            or len(rx1_db) != len(rx2_db)
            or len(rx1_db) > 2048
            or not all(math.isfinite(value) for value in (*rx1_db, *rx2_db))
        ):
            raise ValueError("spectrum data must be finite and have matching bins")

        with self._lock:
            self._spectrum_sequence += 1
            self._spectra.append(
                {
                    "sequence": self._spectrum_sequence,
                    "timestamp": timestamp,
                    "sample_rate": sample_rate,
                    "center_frequency": center_frequency,
                    "rx1_db": rx1_db.copy(),
                    "rx2_db": rx2_db.copy(),
                }
            )

    def history_snapshot(
        self, packets_after: int = 0, spectra_after: int = 0
    ) -> dict[str, list[dict[str, object]]]:
        if packets_after < 0 or spectra_after < 0:
            raise ValueError("history cursors must be non-negative")
        with self._lock:
            packets = [
                packet.copy()
                for packet in self._packets
                if packet["sequence"] > packets_after
            ]
            spectra = [
                spectrum.copy()
                for spectrum in self._spectra
                if spectrum["sequence"] > spectra_after
            ]
        return {"packets": packets, "spectra": spectra}

    def snapshot(self) -> dict[str, object]:
        with self._lock:
            if self._latest is None:
                return {
                    "sequence": 0,
                    "timestamp": None,
                    "channel": "--",
                    "bearing_degrees": None,
                    "bearing_status": "waiting",
                    "power_db": None,
                    "rx1_power_db": None,
                    "rx2_power_db": None,
                    "rx1_decoded_packets": 0,
                    "rx2_decoded_packets": 0,
                    "payload_hex": "",
                    "payload_text": "",
                }
            return self._measurement_data(self._latest)

    def start(self) -> None:
        if self._server is not None:
            raise RuntimeError("dashboard is already running")

        state = self
        page_path = Path(__file__).with_name("nrf24_dashboard.html")
        manifest_path = Path(__file__).with_name("nrf24_dashboard.webmanifest")

        class DashboardHandler(BaseHTTPRequestHandler):
            def _send_json(self, status: int, value: object) -> None:
                body = json.dumps(value, allow_nan=False).encode()
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self) -> None:
                if self.path == "/api/state":
                    self._send_json(200, state.snapshot())
                elif urlsplit(self.path).path == "/api/history":
                    query = parse_qs(urlsplit(self.path).query)
                    try:
                        packets_after = int(query.get("packets_after", ["0"])[0])
                        spectra_after = int(query.get("spectra_after", ["0"])[0])
                        history = state.history_snapshot(
                            packets_after, spectra_after
                        )
                    except (IndexError, ValueError) as exc:
                        self._send_json(400, {"error": str(exc)})
                        return
                    self._send_json(200, history)
                elif self.path == "/api/calibration":
                    try:
                        points, persisted = state.load_calibration()
                    except RuntimeError as exc:
                        self._send_json(500, {"error": str(exc)})
                        return
                    self._send_json(
                        200,
                        {
                            "points": points,
                            "persisted": persisted,
                            "file": state.calibration_path.name,
                        },
                    )
                elif self.path in ("/", "/index.html"):
                    body = page_path.read_bytes()
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)
                elif self.path == "/manifest.webmanifest":
                    body = manifest_path.read_bytes()
                    self.send_response(200)
                    self.send_header(
                        "Content-Type", "application/manifest+json; charset=utf-8"
                    )
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)
                else:
                    self.send_error(404)

            def do_POST(self) -> None:
                if self.path != "/api/calibration":
                    self.send_error(404)
                    return
                try:
                    content_length = int(self.headers.get("Content-Length", ""))
                except ValueError:
                    self._send_json(400, {"error": "Content-Length is required"})
                    return
                if content_length <= 0:
                    self._send_json(400, {"error": "request body is empty"})
                    return
                if content_length > state.MAX_REQUEST_BYTES:
                    self._send_json(413, {"error": "calibration request is too large"})
                    return
                try:
                    value = json.loads(self.rfile.read(content_length).decode("utf-8"))
                    points = state.save_calibration(value)
                except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as exc:
                    self._send_json(400, {"error": str(exc)})
                    return
                except RuntimeError as exc:
                    self._send_json(500, {"error": str(exc)})
                    return
                self._send_json(
                    200,
                    {
                        "points": points,
                        "persisted": True,
                        "file": state.calibration_path.name,
                    },
                )

            def log_message(self, _format: str, *args: object) -> None:
                return

        self._server = ThreadingHTTPServer(("127.0.0.1", self.port), DashboardHandler)
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            name="nrf24-dashboard",
            daemon=True,
        )
        self._thread.start()
        url = f"http://127.0.0.1:{self.port}/"
        print(f"Direction dashboard: {url}", flush=True)
        if self.open_browser:
            webbrowser.open(url)

    def close(self) -> None:
        if self._server is None:
            return
        self._server.shutdown()
        self._server.server_close()
        if self._thread is not None:
            self._thread.join()
        self._server = None
        self._thread = None
