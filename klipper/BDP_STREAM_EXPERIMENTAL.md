# Experimental pressure acquisition — draft PR

Bench-only prototype; do not use during unattended printing. No firmware changes.
Copy bdp_stream.py and the modified bdpressure.py into ~/klipper/klippy/extras/ after backing up originals. Do not enable alongside bdp_guard or bdpressure_check; do not disable safety protections to test on a moving printer. Use a separate bench configuration. Restart Klipper.

```ini
[bdp_stream]
sensor: bd_pa
sample_rate: 20
```

With the sensor already in endstop mode, stationary and clear of the bed, run BDP_STREAM_START, BDP_STREAM_QUERY, BDP_STREAM_STOP, BDP_STREAM_EXPORT. Export writes a CSV block to klippy.log. Moonraker object bdp_stream exposes status. Existing sensor commands and homing stop acquisition. No motion or heater commands are issued by this extension.

I2C requires extension marker BD version 1 or 2 and inactive load check. USB uses existing serial port and d;/D; commands. USB readings are processed ADC counts; I2C readings are signed baseline-relative counts. They are not interchangeable. USB sample_rate is polling rate, not sensor sample rate; samples in one batch share a host receipt timestamp. I2C baseline can drift. No physical force calibration, sensor timestamps, stale sample detection or automatic flow estimation yet. Ring buffer retains last 10000 readings. USB streaming may affect sensor timing. Verify mode and stream termination on bench before use. No hardware or Klipper integration tests performed.

Tests: python -m unittest discover -s tests -v (from repository root). Next PR: verify acquisition on both interfaces, establish stable baseline and timing, then implement offline flow sweep analysis with independent extruded mass validation.
