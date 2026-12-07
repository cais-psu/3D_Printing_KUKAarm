"""Console KEEP renewal: resend after transport errors, never after an ERR reply."""
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from types import SimpleNamespace
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'kmriiwa_thermal_demo/src'))
from kmriiwa_thermal_demo import cli
from kmriiwa_thermal_demo.protocol import BoardError, Rejected, UnconfirmedWrite


class FakeBoard:
    def __init__(self, outcomes):
        self.device = SimpleNamespace(name='nozzle')
        self.outcomes = list(outcomes)
        self.keeps = []

    def keep_feed(self, token):
        self.keeps.append((token, time.monotonic()))
        outcome = self.outcomes.pop(0) if self.outcomes else None
        if isinstance(outcome, BaseException):
            raise outcome


RESET = UnconfirmedWrite('nozzle KEEP: Command outcome unknown. TCP reply could not be read. '
                         'Peer reset the connection.')


class FeedRenewalTests(unittest.TestCase):
    def setUp(self):
        self.saved = cli.FEED_RENEW_INTERVAL, cli.FEED_LEASE_SECONDS, cli.KEEP_RESEND_DELAY
        cli.FEED_RENEW_INTERVAL, cli.FEED_LEASE_SECONDS, cli.KEEP_RESEND_DELAY = 0.01, 0.15, 0.01

    def tearDown(self):
        cli.FEED_RENEW_INTERVAL, cli.FEED_LEASE_SECONDS, cli.KEEP_RESEND_DELAY = self.saved

    def run_renewal(self, board, seconds):
        renewal = cli.FeedRenewal(board, '0123ABCD')
        out = StringIO()
        with redirect_stdout(out):
            renewal.thread.start()
            renewal.thread.join(seconds)
            still_running = renewal.thread.is_alive()
            renewal.cancel.set()
            renewal.thread.join(1)
        return renewal, out.getvalue(), still_running

    def test_single_reset_is_resent_and_feed_continues(self):
        board = FakeBoard([None, RESET, None, None])
        renewal, text, running = self.run_renewal(board, 0.2)
        self.assertTrue(running)
        self.assertEqual(renewal.resends, 1)
        self.assertGreater(len(board.keeps), 4)
        self.assertTrue(all(token == '0123ABCD' for token, _ in board.keeps))
        self.assertIn('KEEP resent after a network error (1 so far)', text)
        self.assertNotIn('Feed renewal stopped', text)

    def test_err_reply_stops_without_resend(self):
        board = FakeBoard([None, Rejected('nozzle KEEP: Board rejected the command (ERR feed stopped: rtd).')])
        renewal, text, running = self.run_renewal(board, 0.5)
        self.assertFalse(running)
        self.assertEqual(renewal.resends, 0)
        self.assertEqual(len(board.keeps), 2)
        self.assertIn('Feed renewal stopped', text)
        self.assertIn('ERR feed stopped: rtd', text)

    def test_persistent_errors_stop_once_the_lease_could_have_expired(self):
        board = FakeBoard([None] + [RESET] * 1000)
        started = time.monotonic()
        renewal, text, running = self.run_renewal(board, 1.0)
        self.assertFalse(running)
        self.assertGreater(renewal.resends, 0)
        self.assertLess(renewal.resends, 30)  # paced, not a tight loop
        last_try = board.keeps[-1][1]
        self.assertLess(last_try - started, cli.FEED_LEASE_SECONDS + 0.1)
        self.assertIn('Feed renewal stopped', text)

    def test_connection_failure_before_send_is_also_resent(self):
        board = FakeBoard([BoardError('nozzle KEEP: Could not establish a TCP connection. Connection refused.'),
                           None, None])
        renewal, text, running = self.run_renewal(board, 0.1)
        self.assertTrue(running)
        self.assertEqual(renewal.resends, 1)

    def test_cancel_stops_resending_silently(self):
        board = FakeBoard([RESET] * 1000)
        renewal = cli.FeedRenewal(board, '0123ABCD')
        out = StringIO()
        with redirect_stdout(out):
            renewal.cancel.set()
            renewal.thread.start()
            renewal.thread.join(1)
        self.assertFalse(renewal.thread.is_alive())
        self.assertEqual(board.keeps, [])
        self.assertNotIn('Feed renewal stopped', out.getvalue())


if __name__ == '__main__':
    unittest.main()
