"""Mode 2 GUI protocol checks using a serial sink; never opens a hardware port."""
import json
import math
import struct
import threading
import unittest
import urllib.request
from http.server import ThreadingHTTPServer
from unittest.mock import patch

import gui_tuner


class SerialSink:
    is_open = True

    def __init__(self):
        self.packets = []

    def write(self, packet):
        self.packets.append(packet)
        return len(packet)

    def flush(self):
        pass


def decode_target(packet):
    assert len(packet) == 12 and packet[:3] == b"\xaa\x55\x04"
    assert packet[-1] == sum(packet[2:-1]) & 255
    return struct.unpack(">iHBB", packet[3:-1])


class Mode2ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.hub = gui_tuner.SerialWorkbenchHub()
        self.sink = SerialSink()
        self.hub.ser = self.sink
        self.hub.running = True

    def test_arbitrary_angles_stay_in_mode2_including_plus45(self):
        for target in (0, 5, 45, -45, 90, 360, -360, 12.3):
            with self.subTest(target=target):
                self.assertTrue(self.hub.send_traj_0x04(target, 1024, 3, False)[0])
                q16, duration, mode, flags = decode_target(self.sink.packets[-1])
                # Match the current top-level routing: only mode=1 AND +45
                # selects Mode 1; mode=3 always selects arbitrary point Mode 2.
                rtl_slot = 0 if mode == 0 else 3 if mode == 2 else 1 if mode == 1 and q16 == 51472 else 2
                self.assertEqual(rtl_slot, 2)
                self.assertEqual(self.hub.traj_state["slot"], rtl_slot)
                self.assertAlmostEqual(q16 / 65536, math.radians(target), delta=1 / 65536)
                self.assertEqual((duration, flags), (1024, 0))

    def test_other_modes_and_legacy_point_routing(self):
        for mode, target, expected in ((0, 0, 0), (1, 45, 1), (2, 25, 3), (1, 90, 2), (1, -45, 2)):
            self.hub.send_traj_0x04(target, 1024, mode, False)
            self.assertEqual(self.hub.traj_state["slot"], expected)

    def test_sw2_steps_and_uses_exact_rtl_wrap(self):
        self.hub.send_traj_0x04(0, 1024, 3, False)
        for i in range(1, 75):
            previous = self.hub.traj_state["target_q16"]
            self.assertTrue(self.hub.send_char_cmd("Z")[0])
            self.assertEqual(self.sink.packets[-1], b"Z")
            self.assertEqual(self.hub.traj_state["target_q16"], 0 if previous >= 411776 else previous + 5719)

    def test_zero_command_preserves_other_mode_target(self):
        self.hub.send_traj_0x04(45, 1024, 1, False)
        self.hub.send_char_cmd("Z")
        self.assertEqual(self.hub.traj_state["slot"], 1)
        self.assertEqual(self.hub.traj_state["target_q16"], 51472)

    def test_mode_cycle_enters_mode2_at_zero_and_r_keeps_mode(self):
        self.hub.send_traj_0x04(45, 1024, 1, False)
        self.hub.send_char_cmd("M")
        self.assertEqual(self.hub.traj_state["slot"], 2)
        self.assertEqual(self.hub.traj_state["target_q16"], 0)
        self.hub.send_char_cmd("R")
        self.assertEqual(self.hub.traj_state["slot"], 2)
        self.assertEqual(self.sink.packets[-1], b"R")

    def test_failed_send_never_changes_display_state(self):
        self.hub.send_traj_0x04(10, 1024, 3, False)
        previous = dict(self.hub.traj_state)
        self.hub.ser = None
        self.assertFalse(self.hub.send_traj_0x04(90, 1024, 3, False)[0])
        self.assertFalse(self.hub.send_char_cmd("Z")[0])
        self.assertEqual(self.hub.traj_state, previous)

    def test_invalid_values_emit_no_bytes(self):
        for target in (float("nan"), float("inf"), -361, 361):
            self.assertFalse(self.hub.send_traj_0x04(target, 1024, 3, False)[0])
        self.assertFalse(self.hub.send_traj_0x04(0, 1024, 4, False)[0])
        self.assertEqual(self.sink.packets, [])
        self.assertIsNone(self.hub.traj_state)

    def test_refresh_retains_host_target_and_bad_http_input_is_reported(self):
        with patch.object(gui_tuner, "HUB", self.hub):
            server = ThreadingHTTPServer(("127.0.0.1", 0), gui_tuner.WorkbenchRequestHandler)
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            url = f"http://127.0.0.1:{server.server_port}"
            try:
                def post(body):
                    request = urllib.request.Request(url + "/api/traj", json.dumps(body).encode(), {"Content-Type": "application/json"})
                    with urllib.request.urlopen(request) as response:
                        return json.load(response)
                self.assertTrue(post(dict(target_deg=45, mode_sel=3))["ok"])
                with urllib.request.urlopen(url + "/api/status") as response:
                    self.assertEqual(json.load(response)["trajectory"]["slot"], 2)
                self.assertFalse(post(dict(target_deg="bad", mode_sel=3))["ok"])
                self.assertEqual(self.hub.traj_state["slot"], 2)
                self.assertEqual(len(self.sink.packets), 1)
            finally:
                server.shutdown()
                server.server_close()
                thread.join(timeout=2)


if __name__ == "__main__":
    unittest.main()
