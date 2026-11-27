from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import socket
import tempfile
import unittest
from unittest.mock import patch
from urllib.request import Request, urlopen

import numpy as np

from nrf24_decoder import SPEED_OF_LIGHT
from nrf24_protocol import Packet
from nrf24_receiver import (
    AutoGainCalibrator,
    DEFAULT_RX_BUFFER_SIZE,
    DEFAULT_URI,
    PacketPrintSink,
    ReceiverMeasurement,
    _parse_args,
    build_receiver,
    read_rx_pair,
)
from nrf24_dashboard import ReceiverDashboard


class FakeDevice:
    def __init__(self, **kwargs):
        self.kwargs = kwargs
        self.rx_enabled_channels = []
        self.rx_data = []
        self.rx_destroyed = False

    def rx(self):
        return self.rx_data

    def rx_destroy_buffer(self):
        self.rx_destroyed = True


class ReceiverPyadiTests(unittest.TestCase):
    def test_packet_output_labels_channels_and_uses_short_decode_window(self):
        samples = np.zeros(65_536, dtype=np.complex64)
        packet = Packet(10, bytes(22))

        for rx1_packets, rx2_packets, expected_channel in (
            ([packet], [packet], "[RX1+RX2]"),
            ([packet], [], "[RX1]"),
            ([], [packet], "[RX2]"),
        ):
            with self.subTest(channel=expected_channel):
                sink = PacketPrintSink()
                output = StringIO()
                with (
                    patch.object(sink.decoder_rx1, "feed", return_value=rx1_packets),
                    patch.object(sink.decoder_rx2, "feed", return_value=rx2_packets),
                    redirect_stdout(output),
                ):
                    sink.process(samples, samples)

                self.assertTrue(output.getvalue().startswith(expected_channel))
                self.assertEqual(sink.decoder_rx1.window_samples, 12_000)
                self.assertEqual(sink.decoder_rx2.window_samples, 12_000)

    def test_defaults_use_usb_and_small_synchronized_buffers(self):
        device, sink = build_receiver(device_factory=FakeDevice)

        self.assertEqual(_parse_args([]).uri, DEFAULT_URI)
        self.assertEqual(device.kwargs, {"uri": DEFAULT_URI})
        self.assertEqual(device.rx_enabled_channels, [0, 1])
        self.assertEqual(device.rx_buffer_size, DEFAULT_RX_BUFFER_SIZE)
        self.assertEqual(sink.decoder_rx1.window_samples, 12_000)
        self.assertEqual(sink.decoder_rx2.window_samples, 12_000)

    def test_gui_cli_option_and_dashboard_state(self):
        args = _parse_args(["--gui", "--gui-port", "8766"])
        dashboard = ReceiverDashboard(port=args.gui_port, open_browser=False)

        self.assertTrue(args.gui)
        self.assertEqual(args.gui_port, 8766)
        self.assertEqual(dashboard.snapshot()["bearing_status"], "waiting")

        measurement = ReceiverMeasurement(
            sequence=1,
            timestamp=123.0,
            channel="RX1",
            bearing_degrees=12.5,
            bearing_status="+12.5deg",
            power_db=-34.0,
            rx1_power_db=-31.0,
            rx2_power_db=-39.0,
            rx1_decoded_packets=4,
            rx2_decoded_packets=2,
        )
        dashboard.publish(measurement)

        self.assertEqual(dashboard.snapshot()["bearing_degrees"], 12.5)
        self.assertEqual(dashboard.snapshot()["power_db"], -34.0)
        self.assertEqual(dashboard.snapshot()["rx1_power_db"], -31.0)
        self.assertEqual(dashboard.snapshot()["rx2_power_db"], -39.0)
        self.assertEqual(dashboard.snapshot()["rx1_decoded_packets"], 4)
        self.assertEqual(dashboard.snapshot()["rx2_decoded_packets"], 2)

    def test_dashboard_history_endpoint_returns_packets_and_spectrum(self):
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        dashboard = ReceiverDashboard(port=port, open_browser=False)
        dashboard.publish(
            ReceiverMeasurement(
                sequence=1,
                timestamp=123.0,
                channel="RX1+RX2",
                bearing_degrees=0.0,
                bearing_status="+0.0deg",
                power_db=-34.0,
                payload_hex="0102",
                payload_text="sample payload",
            )
        )
        dashboard.publish_spectrum(
            123.1, 1_200_000, 2_446_000_000, [-10.0, -20.0], [-11.0, -21.0]
        )
        dashboard.start()
        try:
            with urlopen(
                f"http://127.0.0.1:{port}/api/history?packets_after=0&spectra_after=0",
                timeout=2,
            ) as response:
                history = json.loads(response.read())
            with urlopen(
                f"http://127.0.0.1:{port}/api/history?packets_after=1&spectra_after=1",
                timeout=2,
            ) as response:
                empty_history = json.loads(response.read())
        finally:
            dashboard.close()

        self.assertEqual(history["packets"][0]["payload_hex"], "0102")
        self.assertEqual(history["packets"][0]["payload_text"], "sample payload")
        self.assertEqual(history["spectra"][0]["rx1_db"], [-10.0, -20.0])
        self.assertEqual(empty_history, {"packets": [], "spectra": []})

    def test_dashboard_serves_standalone_web_app_manifest(self):
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        dashboard = ReceiverDashboard(port=port, open_browser=False)
        dashboard.start()
        try:
            with urlopen(
                f"http://127.0.0.1:{port}/manifest.webmanifest", timeout=2
            ) as response:
                manifest = json.loads(response.read())
                manifest_type = response.headers.get_content_type()
        finally:
            dashboard.close()

        self.assertEqual(manifest_type, "application/manifest+json")
        self.assertEqual(manifest["display"], "standalone")

    def test_dashboard_saves_calibration_for_other_browser_sessions(self):
        project_dir = Path(__file__).resolve().parents[1]
        self.assertEqual(
            ReceiverDashboard(open_browser=False).calibration_path,
            project_dir / "nrf24_range_calibration.json",
        )
        with tempfile.TemporaryDirectory() as directory:
            calibration_path = Path(directory) / "range.json"
            with socket.socket() as probe:
                probe.bind(("127.0.0.1", 0))
                port = probe.getsockname()[1]
            dashboard = ReceiverDashboard(
                port=port,
                open_browser=False,
                calibration_path=calibration_path,
            )
            points = [
                {"distance": 1.0, "power": -30.0},
                {"distance": 2.0, "power": -36.0},
                {"distance": 4.0, "power": -42.0},
            ]
            with self.assertRaisesRegex(ValueError, "point 1 is invalid"):
                dashboard.save_calibration(
                    [{"distance": 1.0, "power": float("nan")}]
                )
            self.assertFalse(calibration_path.exists())

            dashboard.start()
            try:
                request = Request(
                    f"http://127.0.0.1:{port}/api/calibration",
                    data=json.dumps(points).encode(),
                    headers={"Content-Type": "application/json"},
                    method="POST",
                )
                with urlopen(request, timeout=2) as response:
                    saved = json.loads(response.read())
                with urlopen(
                    f"http://127.0.0.1:{port}/api/calibration", timeout=2
                ) as response:
                    loaded = json.loads(response.read())
            finally:
                dashboard.close()

            restored = ReceiverDashboard(calibration_path=calibration_path)
            self.assertEqual(saved["points"], points)
            self.assertTrue(saved["persisted"])
            self.assertEqual(loaded["points"], points)
            self.assertTrue(loaded["persisted"])
            self.assertEqual(restored.load_calibration(), (points, True))
            self.assertEqual(json.loads(calibration_path.read_text()), points)

    def test_bearing_uses_both_iq_channels_when_packet_decodes_on_only_one(self):
        frequency = 2_446_000_000
        spacing = 0.023
        calibration_rad = 0.2
        target_bearing = 30
        phase_limit = 2 * np.pi * spacing * frequency / SPEED_OF_LIGHT
        measured_phase = calibration_rad - phase_limit * np.sin(
            np.radians(target_bearing)
        )
        packet = Packet(10, bytes(22))
        measurements = []
        rx1 = np.zeros(65_536, dtype=np.complex64)
        rx2 = np.zeros_like(rx1)
        frame_end = packet.sample_index + 1_152
        rx1[packet.sample_index:frame_end] = 1
        rx2[packet.sample_index:frame_end] = 0.25 * np.exp(1j * measured_phase)
        sink = PacketPrintSink(
            frequency=frequency,
            antenna_spacing_mm=spacing * 1000,
            phase_calibration_deg=np.degrees(calibration_rad),
            measurement_callback=measurements.append,
            print_packets=False,
        )
        output = StringIO()

        with (
            patch.object(sink.decoder_rx1, "feed", return_value=[packet]),
            patch.object(sink.decoder_rx2, "feed", return_value=[]),
            redirect_stdout(output),
        ):
            sink.process(rx1, rx2)

        self.assertEqual(len(measurements), 1)
        self.assertEqual(measurements[0].channel, "RX1")
        self.assertAlmostEqual(measurements[0].bearing_degrees, 30, places=4)
        self.assertEqual(measurements[0].payload_hex, bytes(22).hex())
        self.assertIn("ax=0mg", measurements[0].payload_text)
        self.assertEqual(measurements[0].rx1_decoded_packets, 1)
        self.assertEqual(measurements[0].rx2_decoded_packets, 0)
        self.assertAlmostEqual(
            measurements[0].power_db,
            10 * np.log10((1 + 0.25**2) / 2),
            places=5,
        )
        self.assertAlmostEqual(measurements[0].rx1_power_db, 0, places=5)
        self.assertAlmostEqual(
            measurements[0].rx2_power_db, 20 * np.log10(0.25), places=5
        )

    def test_spectrum_callback_publishes_frequency_bins_for_both_channels(self):
        sample_rate = 1_200_000
        sample_indices = np.arange(8_192)
        tone = np.exp(2j * np.pi * 150_000 * sample_indices / sample_rate).astype(
            np.complex64
        )
        spectra = []
        sink = PacketPrintSink(
            sample_rate=sample_rate,
            print_packets=False,
        )
        sink.spectrum_callback = lambda *frame: spectra.append(frame)

        with (
            patch.object(sink.decoder_rx1, "feed", return_value=[]),
            patch.object(sink.decoder_rx2, "feed", return_value=[]),
        ):
            sink.process(tone, tone)

        self.assertEqual(len(spectra), 1)
        self.assertEqual(spectra[0][1:3], (sample_rate, 2_446_000_000))
        self.assertEqual(len(spectra[0][3]), 512)
        self.assertEqual(len(spectra[0][4]), 512)
        self.assertEqual(int(np.argmax(spectra[0][3])), 320)

    def test_bearing_filter_rejects_a_single_phase_outlier(self):
        frequency = 2_446_000_000
        spacing = 0.023
        phase_limit = 2 * np.pi * spacing * frequency / SPEED_OF_LIGHT
        expected_bearing = 20
        good_phase = -phase_limit * np.sin(np.radians(expected_bearing))
        outlier_phase = -phase_limit * np.sin(np.radians(-70))
        sink = PacketPrintSink(
            frequency=frequency,
            antenna_spacing_mm=spacing * 1000,
            phase_calibration_deg=0,
            print_packets=False,
        )

        results = [
            sink._direction_result(phase)[0]
            for phase in (
                good_phase,
                good_phase,
                outlier_phase,
                good_phase,
                good_phase,
            )
        ]

        self.assertAlmostEqual(results[2], expected_bearing, places=5)
        self.assertAlmostEqual(results[-1], expected_bearing, places=5)

    def test_old_packet_without_retained_iq_does_not_stop_receiver(self):
        sink = PacketPrintSink()
        sink.total_samples = 100_000
        sink.history_rx1 = np.empty(0, dtype=np.complex64)
        sink.history_rx2 = np.empty(0, dtype=np.complex64)
        stale_packet = Packet(10, bytes(22))
        samples = np.zeros(65_536, dtype=np.complex64)
        output = StringIO()

        with (
            patch.object(sink.decoder_rx1, "feed", return_value=[stale_packet]),
            patch.object(sink.decoder_rx2, "feed", return_value=[]),
            redirect_stdout(output),
        ):
            sink.process(samples, samples)

        self.assertIn("bearing=unavailable", output.getvalue())

    def test_default_sample_rate_is_configured_on_the_device(self):
        devices = []

        def device_factory(**kwargs):
            device = FakeDevice(**kwargs)
            devices.append(device)
            return device

        configured_device, _ = build_receiver(device_factory=device_factory)

        self.assertIs(configured_device, devices[0])
        self.assertEqual(configured_device.sample_rate, 1_200_000)
        self.assertEqual(configured_device.rx_rf_bandwidth, 1_200_000)

    def test_build_receiver_configures_both_channels_and_manual_gains(self):
        devices = []

        def device_factory(**kwargs):
            device = FakeDevice(**kwargs)
            devices.append(device)
            return device

        configured_device, packet_sink = build_receiver(
            uri="ip:192.168.3.3",
            sample_rate=2_688_000,
            frequency=2_446_000_000,
            gain=47,
            device_factory=device_factory,
            rx_buffer_size=16_384,
            decode_window_ms=20,
        )

        device = devices[0]
        self.assertIs(configured_device, device)
        self.assertEqual(device.kwargs, {"uri": "ip:192.168.3.3"})
        self.assertEqual(device.rx_enabled_channels, [0, 1])
        self.assertEqual(device.sample_rate, 2_688_000)
        self.assertEqual(device.rx_rf_bandwidth, 2_688_000)
        self.assertEqual(device.rx_lo, 2_446_000_000)
        self.assertEqual(device.gain_control_mode_chan0, "manual")
        self.assertEqual(device.gain_control_mode_chan1, "manual")
        self.assertEqual(device.rx_hardwaregain_chan0, 47)
        self.assertEqual(device.rx_hardwaregain_chan1, 47)
        self.assertEqual(device.rx_buffer_size, 16_384)
        self.assertEqual(packet_sink.decoder_rx1.window_samples, 53_760)
        self.assertIsNotNone(packet_sink)

    def test_receiver_can_balance_fixed_gain_per_channel(self):
        device, _ = build_receiver(
            gain=50,
            gain_rx1=44,
            gain_rx2=57,
            device_factory=FakeDevice,
        )

        self.assertEqual(device.gain_control_mode_chan0, "manual")
        self.assertEqual(device.gain_control_mode_chan1, "manual")
        self.assertEqual(device.rx_hardwaregain_chan0, 44)
        self.assertEqual(device.rx_hardwaregain_chan1, 57)

    def test_broadside_calibration_automatically_balances_channel_gains(self):
        device, sink = build_receiver(
            gain=50,
            calibrate_packets=20,
            auto_gain_calibration=True,
            device_factory=FakeDevice,
        )
        calibrator = sink.gain_calibrator
        self.assertIsInstance(calibrator, AutoGainCalibrator)

        with redirect_stdout(StringIO()):
            for _ in range(calibrator.sample_count - 1):
                status = calibrator.observe(30.0, 14.0)
            self.assertEqual(status, "gain-calibrating(19/20)")
            self.assertEqual(calibrator.observe(30.0, 14.0), "gain-adjusted")
            self.assertEqual(device.rx_hardwaregain_chan1, 56)

            for measured_rx2_db, expected_gain in ((20.0, 62), (26.0, 66)):
                for _ in range(calibrator.settling_packets):
                    self.assertEqual(
                        calibrator.observe(30.0, measured_rx2_db),
                        "gain-settling",
                    )
                for _ in range(calibrator.sample_count - 1):
                    status = calibrator.observe(30.0, measured_rx2_db)
                self.assertEqual(
                    calibrator.observe(30.0, measured_rx2_db),
                    "gain-adjusted",
                )
                self.assertEqual(device.rx_hardwaregain_chan1, expected_gain)

            for _ in range(calibrator.settling_packets):
                calibrator.observe(30.0, 30.0)
            for _ in range(calibrator.sample_count - 1):
                status = calibrator.observe(30.0, 30.0)
            self.assertEqual(calibrator.observe(30.0, 30.0), None)

        self.assertTrue(calibrator.complete)
        self.assertEqual(device.rx_hardwaregain_chan0, 50)
        self.assertEqual(device.rx_hardwaregain_chan1, 66)

    def test_auto_gain_calibration_requires_broadside_calibration(self):
        with self.assertRaisesRegex(ValueError, "requires broadside calibration"):
            build_receiver(
                auto_gain_calibration=True,
                device_factory=FakeDevice,
            )

    def test_read_rx_pair_returns_aligned_complex_buffers(self):
        device = FakeDevice()
        rx1 = np.ones(32, dtype=np.complex64)
        rx2 = np.full(32, 1j, dtype=np.complex64)
        device.rx_data = [rx1, rx2]

        actual_rx1, actual_rx2 = read_rx_pair(device)

        np.testing.assert_array_equal(actual_rx1, rx1)
        np.testing.assert_array_equal(actual_rx2, rx2)

    def test_read_rx_pair_rejects_a_single_channel(self):
        device = FakeDevice()
        device.rx_data = np.ones(32, dtype=np.complex64)

        with self.assertRaisesRegex(RuntimeError, "did not return two RX streams"):
            read_rx_pair(device)

    def test_read_rx_pair_rejects_misaligned_channel_buffers(self):
        device = FakeDevice()
        device.rx_data = [
            np.ones(32, dtype=np.complex64),
            np.ones(31, dtype=np.complex64),
        ]

        with self.assertRaisesRegex(RuntimeError, "different lengths"):
            read_rx_pair(device)


if __name__ == "__main__":
    unittest.main()
