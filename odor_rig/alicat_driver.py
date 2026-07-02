"""Minimal synchronous driver for Alicat mass flow controllers on a
multi-drop serial bus (e.g. an Alicat BB9 box).

This mirrors the serial protocol used by the original MATLAB tooling:

  * each controller has a single-character unit ID ('A', 'B', ...);
  * you POLL a controller by sending its ID and reading one data frame;
  * you SET a controller's setpoint by sending its ID followed by the
    numeric value (the controller echoes a fresh data frame);
  * frames are space-delimited ASCII, terminated by a carriage return,
    at 19200 baud 8-N-1.

All communication is blocking (synchronous), exactly like the MATLAB
fprintf/fscanf calls it replaces.
"""

import threading
import time

import serial


class AlicatError(Exception):
    """Raised on a timeout or an unparseable frame."""


class FlowReading:
    """Plain container for one parsed data frame."""

    __slots__ = (
        "address", "pressure", "temperature",
        "volumetric_flow", "mass_flow", "setpoint", "gas",
    )

    def __init__(self, address, pressure, temperature,
                 volumetric_flow, mass_flow, setpoint, gas):
        self.address = address
        self.pressure = pressure
        self.temperature = temperature
        self.volumetric_flow = volumetric_flow
        self.mass_flow = mass_flow
        self.setpoint = setpoint
        self.gas = gas


class MultiAlicat:
    """Talks to several controllers over one shared serial port."""

    def __init__(self, port, baudrate=19200, timeout=2.0):
        self._lock = threading.Lock()
        self._ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
        )

    def _command(self, text, retries=2):
        """Send one command, return the single response line (no CR)."""
        for attempt in range(retries + 1):
            with self._lock:
                self._ser.reset_input_buffer()
                self._ser.write((text + "\r").encode("ascii"))
                raw = self._ser.read_until(b"\r")
            line = raw.decode("ascii", errors="ignore").strip()
            if line:
                return line
            if attempt < retries:
                time.sleep(0.3)
        raise AlicatError("no response (timeout) for command %r" % text)

    @staticmethod
    def _parse(line):
        # Frame: "A +014.61 +023.30 +00.000 +00.000 00.156   Air"
        #         ID  press   temp    volflow  massflow setpt  gas
        parts = line.split()
        if len(parts) < 7:
            raise AlicatError("unexpected frame: %r" % line)
        try:
            return FlowReading(
                address=parts[0],
                pressure=float(parts[1]),
                temperature=float(parts[2]),
                volumetric_flow=float(parts[3]),
                mass_flow=float(parts[4]),
                setpoint=float(parts[5]),
                gas=parts[-1],          # last token is the gas label
            )
        except ValueError as exc:
            raise AlicatError("could not parse frame %r: %s" % (line, exc))

    def poll(self, address):
        """Read a single controller's current data frame."""
        return self._parse(self._command(address))

    def set_setpoint(self, address, value):
        """Set a controller's setpoint; returns the resulting frame."""
        # "<ID><value>" sets the setpoint and echoes a data frame.
        return self._parse(self._command("%s%g" % (address, value)))

    def close(self):
        with self._lock:
            if self._ser.is_open:
                self._ser.close()
