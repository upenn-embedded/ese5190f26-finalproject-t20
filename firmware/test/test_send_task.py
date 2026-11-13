"""Host checks for the packet sender; no serial device or network required."""

import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch


spec = importlib.util.spec_from_file_location(
    "send_task", Path(__file__).resolve().parents[1] / "tools" / "send_task.py"
)
sender = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sender)


class SenderTests(unittest.TestCase):
    def test_known_frame(self):
        self.assertEqual(
            sender.make_packet(1, 200, 300, 400, 500),
            b"@TASK,1,1,200,300,400,500*6CF8\n",
        )

    def test_corrupted_frame(self):
        self.assertEqual(
            sender.make_packet(1, 200, 300, 400, 500, corrupt=True),
            b"@TASK,1,1,200,300,400,500*6CF9\n",
        )

    def test_bounds(self):
        for values in (
            (-1, 0, 0, 0, 0),
            (65536, 0, 0, 0, 0),
            (1, 1017, 0, 0, 0),
            (1, 0, 763, 0, 0),
            (1, 0, 0, 1017, 0),
            (1, 0, 0, 0, 763),
        ):
            with self.subTest(values=values), self.assertRaises(ValueError):
                sender.make_packet(*values)

    def test_fragmented_ack_among_telemetry(self):
        chunks = iter((b"# boot\n100,0,0\nAC", b"K,7\r", b"\n"))
        with patch("builtins.print"):
            sender.await_reply(lambda _: next(chunks), 7, False, 1)

    def test_expected_nak(self):
        with patch("builtins.print"):
            sender.await_reply(lambda _: b"NAK\n", 7, True, 1)

    def test_wrong_sequence_fails(self):
        with patch("builtins.print"), self.assertRaises(RuntimeError):
            sender.await_reply(lambda _: b"ACK,8\n", 7, False, 1)

    def test_unexpected_nak_fails(self):
        with patch("builtins.print"), self.assertRaises(RuntimeError):
            sender.await_reply(lambda _: b"NAK\n", 7, False, 1)

    def test_timeout(self):
        with patch.object(sender.time, "monotonic", side_effect=(0.0, 2.0)):
            with self.assertRaises(TimeoutError):
                sender.await_reply(lambda _: b"", 7, False, 1)


if __name__ == "__main__":
    unittest.main()
