"""Experimental, manually armed BDPressure logger (USB and I2C)."""
import logging
import re
import statistics
from collections import deque


# Incremental parser for newline-delimited USB readings. Serial reads may
# split a single sample across multiple polls.
class SerialSamples:
    def __init__(self):
        # Retain the unfinished line between calls.
        self.pending = b''

    # Accept bytes from the serial port and return complete integer readings;
    # ignore non-sample firmware messages.
    def feed(self, data):
        # Combine the previous partial line with newly received bytes.
        lines = (self.pending + data).split(b'\n')
        # Bound the retained partial line to 128 bytes to limit memory growth.
        self.pending = lines.pop()[-128:]
        # Accept only signed decimal integers followed by a semicolon. This is
        # format filtering, not proof of sample freshness.
        return [int(line.strip()[:-1]) for line in lines
                if re.fullmatch(rb'-?\d{1,9};', line.strip())]


# Decode the two-byte I2C pressure deviation as a little-endian signed 16-bit
# integer (relative counts, not Newtons or Pascals).
def signed_delta(data):
    # Reject truncated or oversized responses rather than silently
    # interpreting them.
    if len(data) != 2:
        raise ValueError('Invalid delta length')
    return int.from_bytes(bytes(data), 'little', signed=True)


# Opt-in Klipper extra that borrows the existing sensor connection. It does
# not command motion, heating or extrusion.
class BDPStream:
    # Read configuration, allocate bounded storage, and register lifecycle
    # callbacks and G-code commands.
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        # Resolve the existing named [bdpressure ...] object; do not open
        # another physical connection.
        self.name = 'bdpressure ' + config.get('sensor', 'bd_pa')
        # Convert requested host polling frequency (Hz) to seconds. This is
        # not the ADC sampling frequency.
        self.interval = 1. / config.getfloat('sample_rate', 20., minval=1., maxval=50.)
        # Store at most 10,000 (host monotonic time, integer reading) pairs;
        # oldest entries are discarded automatically.
        self.samples = deque(maxlen=10000)
        self.sensor = None
        self.active = False
        self.error = None
        self.parser = SerialSamples()
        # Register a reactor timer; acquisition is armed explicitly by START.
        self.timer = self.reactor.register_timer(self.poll)
        self.printer.register_event_handler('klippy:connect', self.connect)
        self.printer.register_event_handler('klippy:shutdown', self.shutdown)
        # Stop collection when homing begins to avoid competing with probe
        # operations.
        self.printer.register_event_handler('homing:homing_move_begin', self.interrupt)
        self.gcode = self.printer.lookup_object('gcode')
        # Expose the four manual commands through Klipper G-code dispatch.
        for name, fn in [('START', self.start), ('STOP', self.stop), ('QUERY', self.query), ('EXPORT', self.export)]:
            self.gcode.register_command('BDP_STREAM_' + name, fn)

    # Resolve the driver after Klipper connects and expose a reference for
    # existing driver interruption hooks.
    def connect(self):
        self.sensor = self.printer.lookup_object(self.name)
        self.sensor.pressure_stream = self

    # Homing event callback; accept event arguments without using them.
    def interrupt(self, *args):
        self.finish()

    # Stop acquisition on Klipper shutdown.
    def shutdown(self):
        self.finish()

    # Disarm the timer and request USB streaming stop if this session was
    # active. Safe to call repeatedly; USB stop is best effort.
    def finish(self):
        # Remember prior state so repeated stop calls do not send unnecessary
        # serial commands.
        was_active = self.active
        self.active = False
        self.reactor.update_timer(self.timer, self.reactor.NEVER)
        if was_active and self.sensor.port == 'usb':
            try:
                # Firmware command D; disables serial sample output. No
                # acknowledgement is verified here.
                self.sensor.usb.write(b'D;')
            except Exception:
                logging.exception('bdp_stream: failed to stop USB stream')

    # Validate sensor availability and transport before starting a fresh
    # collection session.
    def start(self, gcmd):
        # Reject an already active stream or existing driver PA state.
        if self.active or self.sensor.last_state:
            raise gcmd.error('Sensor already in use')
        # Deliberately disallow coexistence with optional modules in this prototype.
        for name in ('bdp_guard', 'bdpressure_check'):
            if self.printer.lookup_object(name, None) is not None:
                raise gcmd.error('Prototype cannot coexist with ' + name)
        # Wait for queued moves to finish before arming; this does not prevent
        # future motion.
        self.printer.lookup_object('toolhead').wait_moves()
        if self.sensor.port == 'i2c':
            read = self.sensor.i2c.i2c_read
            # Registers 54-55 identify the pressure extension: 0xBD followed
            # by supported version 1 or 2.
            marker = bytes(read([54], 2)['response'])
            if len(marker) != 2 or marker[0] != 0xbd or marker[1] not in (1, 2):
                raise gcmd.error('Pressure extension firmware required')
            # Register 48 reports mode; 0x02 is the required endstop mode. Do
            # not switch modes automatically.
            if bytes(read([48], 1)['response']) != b'\x02':
                raise gcmd.error('Sensor must already be in endstop mode')
            # Register 57 reports load-check status; require zero before
            # polling.
            if bytes(read([57], 1)['response']) != b'\x00':
                raise gcmd.error('Load check active or unknown status')
        elif self.sensor.port == 'usb':
            # Discard parser state from the previous session.
            self.parser = SerialSamples()
            # Discard queued serial input before requesting streaming; this
            # does not guarantee subsequent samples are fresh.
            self.sensor.usb.reset_input_buffer()
            # Firmware command d; enables processed ADC sample output.
            self.sensor.usb.write(b'd;')
        else:
            raise gcmd.error('Unsupported transport')
        # Begin a new session and discard the previous session data.
        self.samples.clear()
        self.error = None
        self.active = True
        self.reactor.update_timer(self.timer, self.reactor.NOW)

    # Reactor callback: collect available readings, attach host timestamps and
    # schedule the next poll.
    def poll(self, eventtime):
        if not self.active:
            return self.reactor.NEVER
        try:
            # Stop if the existing driver enters PA state or Klipper shuts
            # down.
            if self.sensor.last_state or self.printer.is_shutdown():
                self.finish()
                return self.reactor.NEVER
            if self.sensor.port == 'i2c':
                # Registers 64-65 contain the signed baseline-relative
                # deviation. No sequence number is checked.
                values = [signed_delta(self.sensor.i2c.i2c_read([64], 2)['response'])]
            else:
                port = self.sensor.usb
                # Read at most 4096 available bytes per poll to bound work.
                # USB readings are processed ADC counts, not I2C deviations.
                values = self.parser.feed(port.read(min(port.in_waiting, 4096)))
            # Timestamp at host receipt; all USB samples in this batch share a
            # timestamp, not their original acquisition times.
            stamp = self.reactor.monotonic()
            self.samples.extend((stamp, v) for v in values)
        # Fail closed for logging: record the error and stop acquisition; this
        # does not itself pause a print.
        except Exception as exc:
            self.error = str(exc)
            logging.exception('bdp_stream: acquisition stopped')
            self.finish()
            return self.reactor.NEVER
        # Schedule relative to completion; communication latency and reactor
        # scheduling reduce effective polling frequency.
        return self.reactor.monotonic() + self.interval

    # Stop acquisition and report the final status.
    def stop(self, gcmd):
        self.finish()
        self.query(gcmd)

    # Return current status in the G-code console.
    def query(self, gcmd):
        gcmd.respond_info(str(self.get_status(self.reactor.monotonic())))

    # Export the retained session as a delimited CSV block in klippy.log, only
    # after stopping.
    def export(self, gcmd):
        if self.active:
            raise gcmd.error('Stop acquisition before export')
        # Klipper log export avoids arbitrary host file writes.
        logging.info('BDP_CSV_BEGIN\nhost_time,reading\n%s\nBDP_CSV_END',
                     '\n'.join('%.6f,%d' % row for row in self.samples))
        gcmd.respond_info('Pressure CSV block written to klippy.log')

    # Expose status for Klipper/Moonraker queries. Median uses up to 20 recent
    # readings; age is seconds since host receipt, not sensor freshness.
    def get_status(self, eventtime):
        # Use a short trailing window; count below refers to retained samples,
        # not lifetime samples.
        recent = list(self.samples)[-20:]
        return dict(active=self.active, count=len(self.samples),
                    transport=self.sensor.port if self.sensor else None,
                    reading=recent[-1][1] if recent else None,
                    median=statistics.median(v for _, v in recent) if recent else None,
                    age=eventtime-recent[-1][0] if recent else None,
                    error=self.error)


# Klipper entry point for the [bdp_stream] configuration section.
def load_config(config):
    return BDPStream(config)
