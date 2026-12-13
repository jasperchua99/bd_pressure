import unittest
from klipper.bdp_stream import SerialSamples, signed_delta

# Hardware-independent parser tests; these do not validate Klipper runtime or
# sensor communication.
class TestPressure(unittest.TestCase):
    # Check signed 16-bit extremes, zero and both polarities.
    def test_signed(self):
        for n in (-32768, -1, 0, 1, 32767):
            self.assertEqual(signed_delta(n.to_bytes(2, 'little', signed=True)), n)
    # Verify malformed register replies are rejected.
    def test_short(self):
        with self.assertRaises(ValueError):
            signed_delta(b'\x00')
    # Simulate a fragmented USB reading mixed with non-sample messages.
    def test_serial(self):
        p = SerialSamples()
        self.assertEqual(p.feed(b'Endstop mode\n600'), [])
        self.assertEqual(p.feed(b'1;\n-2;\nR:1,2\n'), [6001, -2])

# Allow direct execution as well as unittest discovery.
if __name__ == '__main__':
    unittest.main()
