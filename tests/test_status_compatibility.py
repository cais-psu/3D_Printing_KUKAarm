"""Exercise real parser/rendering for both wire generations and appended diagnostics."""
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'kmriiwa_thermal_demo/src'))
from kmriiwa_thermal_demo.protocol import BoardError, parse_status
from kmriiwa_thermal_demo.cli import show

NOZZLE = 'T=23.2 SET=0.0 PWM=0 GATE=0 FEED=0.00 FAN=0 RTDERR=0 JOG=1 LEASE=1 ACTIVE=0.000 STOP_REASON=none PAUSE=none STATE=ok'
BED = 'T=14.4 SET=0.0 DUTY=0 STATE=ok'

class StatusCompatibility(unittest.TestCase):
    def test_legacy_examples(self):
        nozzle, bed = parse_status(NOZZLE, 'nozzle'), parse_status(BED, 'bed')
        self.assertEqual(nozzle.state, 'ok')
        self.assertTrue(nozzle.feed_lease)
        self.assertIsNone(nozzle.rtd_filtered)
        self.assertEqual(bed.temp_c, 14.4)
        self.assertIsNone(bed.heater_lease)

    def test_legacy_multiword_state(self):
        self.assertEqual(parse_status(BED.replace('STATE=ok', 'STATE=sensor fault'), 'bed').state, 'sensor fault')

    def test_appended_nozzle_noise(self):
        status = parse_status(NOZZLE + ' RTDFILT=19/0x10', 'nozzle')
        self.assertEqual(status.state, 'ok')
        self.assertEqual(status.rtd_error, '0')
        self.assertEqual(status.rtd_filtered, '19/0x10')
        self.assertTrue(status.feed_lease)

    def test_confirmed_rtd_fault(self):
        text = NOZZLE.replace('RTDERR=0', 'RTDERR=2/0x8').replace('STOP_REASON=none', 'STOP_REASON=rtd').replace('STATE=ok', 'STATE=rtd_fault')
        status = parse_status(text + ' RTDFILT=4/0x10', 'nozzle')
        self.assertEqual((status.state, status.stop_reason), ('rtd_fault', 'rtd'))

    def test_bed_expired_lease(self):
        status = parse_status(BED + ' LEASE=0 STOP_REASON=lease', 'bed')
        self.assertEqual(status.state, 'ok')
        self.assertFalse(status.heater_lease)
        self.assertEqual(status.stop_reason, 'lease')
        self.assertFalse(status.feed_lease)

    def test_bed_active_lease_and_multiword_abort(self):
        self.assertTrue(parse_status('T=20.1 SET=40.0 DUTY=60 STATE=ok LEASE=1 STOP_REASON=none', 'bed').heater_lease)
        status = parse_status(BED.replace('STATE=ok', 'STATE=sensor fault') + ' LEASE=0 STOP_REASON=sensor', 'bed')
        self.assertEqual(status.state, 'sensor fault')

    def test_bad_or_duplicate_tail_fields(self):
        cases = [(NOZZLE + ' RTDFILT=65536/0x8', 'nozzle'),
                 (NOZZLE + ' RTDFILT=2/0xGG', 'nozzle'),
                 (NOZZLE + ' RTDFILT=1 RTDFILT=2', 'nozzle'),
                 (NOZZLE + ' LEASE=1', 'nozzle'),
                 (BED + ' LEASE=2', 'bed'), (BED + ' LEASE=nan', 'bed'),
                 (BED + ' LEASE=0 STOP_REASON=lease extra', 'bed'),
                 (BED + ' RTDFILT=1', 'bed'),
                 (NOZZLE + ' UNEXPECTED=1', 'nozzle')]
        for line, kind in cases:
            with self.subTest(line=line), self.assertRaises(BoardError):
                parse_status(line, kind)

    def test_readable_diagnostics(self):
        for kind, text in [('bed', BED + ' LEASE=0 STOP_REASON=lease'),
                           ('nozzle', NOZZLE + ' RTDFILT=1/0x8')]:
            output = StringIO()
            with redirect_stdout(output):
                show(SimpleNamespace(device=SimpleNamespace(name=kind, kind=kind)), parse_status(text, kind))
            self.assertIn('State ok', output.getvalue())
            if kind == 'bed':
                self.assertIn('Last heater stop', output.getvalue())
                self.assertNotIn('manual feed', output.getvalue())
            else:
                self.assertIn('Filtered RTD samples 1', output.getvalue())

if __name__ == '__main__':
    unittest.main()
