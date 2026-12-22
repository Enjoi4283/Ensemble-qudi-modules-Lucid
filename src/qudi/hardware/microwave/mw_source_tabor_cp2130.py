# -*- coding: utf-8 -*-
"""Tabor Lucid microwave source — Silicon Labs CP2130 transport (Desktop modules).

Lucid Desktop modules (LS3081D / LS6081D / LS1291D) do not expose the HID
interface; they enumerate as a Silicon Labs CP2130 USB-to-SPI bridge
(VID 0x10C4, PID 0x87A0) and take the **binary** SPI command set from the
Lucid Programming Manual (chapter 2), not ASCII SCPI.

Verified against a live LS1291D on 2026-12-22:

  * 0xD2 system info  -> 24-byte block: model name ASCII at bytes 3..9
    ('LS1291D'), options at 10..11, serial field at 12..17 (this unit returns
    00 04 06 09 ff ff, i.e. unpopulated), calibration at 18..23, HW version
    at 24 ('D').
  * 0x01 set frequency (6-byte LE, units of 1 mHz) / 0x81 query -> 6 bytes LE
  * 0x03 set output power (2-byte signed LE, units of 0.01 dBm) / 0x83 query
  * 0x04 set RF output (1 byte 0/1) / 0x84 query
  * 0x22 set run mode (0 trigger / 1 continuous / 2 gate) / 0xA2 query
  * 0x23 set trigger source (0 ext / 1 bus / 2 timer / 3 SPI) / 0xA3 query
  * 0x20 set trigger edge (0 pos / 1 neg) / 0xA0 query
  * 0x21 set trigger advance (0 once / 1 step) / 0xA1 query
  * 0x1D set list on/off / 0x9D query
  * ASCII SCPI ('*IDN?', ':SER?', ...) returns zeros over this bridge.

Wire framing: an 8-byte little-endian CP2130 header <HBBI>
(report id 0x0000, command, reserved 0x00, length) followed by the payload.
command 0x01 = write-only (set), 0x02 = write-read (query).
"""

import struct
import time

import numpy as np
import usb.core
import usb.util

from qudi.core.configoption import ConfigOption
from qudi.hardware.microwave.mw_source_tabor_base import MicrowaveTaborBase


class MicrowaveTabor(MicrowaveTaborBase):
    """CP2130 binary-transport driver for the Lucid Desktop modules."""

    cp2130VendorId = ConfigOption('cp2130VendorId', default=0x10C4)
    cp2130ProductId = ConfigOption('cp2130ProductId', default=0x87A0)

    # Query code -> (payload bytes, response bytes) from the manual tables.
    # These are the queries the base class needs; sets go through _bin_set.
    QUERY_FREQ = 0x81          # 7-byte response: 1 status + 6 LE mHz
    QUERY_POWER = 0x83         # 3-byte response: 1 status + 2 LE 0.01 dBm
    QUERY_RF_OUTPUT = 0x84     # 2-byte response: 1 status + 1 bit
    QUERY_RUN_MODE = 0xA2
    QUERY_TRIG_SOURCE = 0xA3
    QUERY_TRIG_EDGE = 0xA0
    QUERY_TRIG_ADVANCE = 0xA1
    QUERY_LIST = 0x9D
    QUERY_SWEEP = 0x91
    QUERY_SYSINFO = 0xD2       # 24-byte system information block

    def on_activate(self):
        """ Initialisation performed during activation of the module."""
        self._device = self._find_cp2130()
        self._transport = 'cp2130'

        # System information replaces *IDN? on this transport (ASCII SCPI
        # returns zeros). Gives the model name and HW version.
        info = self._query_sysinfo()
        self._model = info.get('model', '')
        self._idn = self._model
        self._hw_version = info.get('hw_version', '')
        self._serial = info.get('serial', '')

        # Sensible defaults matching the HID path: continuous run mode,
        # external trigger, positive edge, step advance, gate off.
        self._bin_set(0x22, bytes([0x01]))   # continuous run mode
        self._bin_set(0x23, bytes([0x00]))   # external trigger source
        self._bin_set(0x20, bytes([0x00]))   # positive edge
        self._bin_set(0x21, bytes([0x01]))   # trigger advance step

        self._build_constraints()

    def on_deactivate(self):
        """ Cleanup performed during deactivation of the module. """
        try:
            usb.util.dispose_resources(self._device)
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Transport plumbing
    # ------------------------------------------------------------------

    def _find_cp2130(self):
        device = None
        try:
            device = usb.core.find(idVendor=int(self.cp2130VendorId),
                                    idProduct=int(self.cp2130ProductId))
        except usb.core.NoBackendError:
            # On Windows pyusb has no built-in backend and libusb-package
            # is not found by the default search. Retry with the DLL path
            # that libusb-package ships.
            device = self._find_cp2130_with_package_backend()
        if device is None:
            raise RuntimeError(
                'No CP2130 bridge 0x{:04X}:0x{:04X} found on USB.'.format(
                    self.cp2130VendorId, self.cp2130ProductId))
        device.set_configuration()
        usb.util.claim_interface(device, 0)
        return device

    def _find_cp2130_with_package_backend(self):
        """Locate the bridge using libusb-package's bundled libusb DLL."""
        try:
            import libusb_package
        except ImportError:
            raise usb.core.NoBackendError(
                'No USB backend available. On Windows install libusb-package '
                'into the qudi environment: pip install libusb-package')
        backend = libusb_package.get_libusb1_backend()
        if backend is None:
            raise usb.core.NoBackendError(
                'libusb-package was found but its libusb backend failed to load.')
        return usb.core.find(backend=backend,
                             idVendor=int(self.cp2130VendorId),
                             idProduct=int(self.cp2130ProductId))

    def _cp2130_endpoints(self):
        """Bulk endpoints from usbConfig TransferPriority (see AN792)."""
        write_ep, read_ep = 0x01, 0x82
        try:
            cfg = self._device.ctrl_transfer(0xC0, 0x60, 0, 0, 9)
            if cfg and len(cfg) >= 9 and not cfg[8]:
                write_ep, read_ep = 0x02, 0x81
        except Exception:
            pass
        return write_ep, read_ep

    def _bin_xfer(self, payload, write_only, read_len=None):
        """Send a CP2130 command block; return the response bytes or None.

        `read_len` is the number of response bytes to read back. The bridge
        sizes a write-read reply to the request, so this defaults to the
        payload length; queries whose response is larger than the command
        (e.g. System Information: 2-byte command, 24-byte reply) pass it
        explicitly.
        """
        write_ep, read_ep = self._cp2130_endpoints()
        cmd = 0x01 if write_only else 0x02
        header = struct.pack('<HBBI', 0x0000, cmd, 0x00, len(payload))
        try:
            self._device.write(write_ep, header + payload, timeout=1500)
        except Exception as exc:
            raise RuntimeError('CP2130 bulk write failed: {}'.format(exc))
        if write_only:
            return None
        try:
            # Read back exactly the response length. A fixed 64-byte read
            # gets a short packet and libusb pads it, which is why queries
            # were coming back as 0xFF fill.
            length = len(payload) if read_len is None else read_len
            raw = self._device.read(read_ep, length, timeout=1500)
        except Exception:
            return None
        return bytes(raw)

    def _bin_set(self, code, params):
        """Write-only binary command: [code] + params."""
        return self._bin_xfer(bytes([code]) + params, write_only=True)

    def _bin_query(self, code, nparams=1, response_len=None):
        """Write-read binary query: [code] + nparams don't-care bytes.

        The manual's 'Query Length' counts the 2-byte command header
        (code + don't-care), so a 1-byte-response query sends 2 bytes.
        """
        payload = bytes([code]) + bytes(nparams)
        raw = self._bin_xfer(payload, write_only=False, read_len=response_len)
        if raw is None:
            return None
        return raw if response_len is None else raw[:response_len]

    # ------------------------------------------------------------------
    # Binary command encoding (manual chapter 2)
    # ------------------------------------------------------------------

    def _query_sysinfo(self):
        """0xD2 system information block."""
        raw = self._bin_query(self.QUERY_SYSINFO, nparams=1, response_len=24)
        info = {}
        if not raw or len(raw) < 10:
            return info
        info['model'] = raw[3:10].split(b'\x00')[0].decode('latin1', 'ignore')
        info['options'] = raw[10:12].hex()
        serial_raw = raw[12:18]
        info['serial'] = serial_raw.rstrip(b'\xff').hex()
        info['calibration'] = raw[18:24].hex()
        if len(raw) > 24:
            info['hw_version'] = chr(raw[24]) if 32 <= raw[24] < 127 else ''
        return info

    def _query_freq(self):
        raw = self._bin_query(self.QUERY_FREQ, nparams=6, response_len=7)
        if not raw or len(raw) < 7:
            return None
        # 6-byte little-endian, units of 1 mHz -> Hz
        mhz = int.from_bytes(raw[1:7], 'little')
        return mhz / 1000.0

    def _escape(self, text):
        """Normalise a SCPI call from the base class for conversion."""
        return text.strip().upper().rstrip('\\n')

    def _command_wait(self, command_str):
        """Translate the base class's SCPI command string into binary.

        The base class was written against the HID/SCPI transport. For the
        Desktop the same logical operations map to binary codes:

          FREQuency <hz> / *FREQuency?   -> 0x01 / 0x81
          POWer <dbm> / *POWer?          -> 0x03 / 0x83
          :OUTP ON|OFF / :OUTP?          -> 0x04 / 0x84
          :INIT:CONT ON|OFF              -> 0x22 (1 continuous, 0 trigger)
          :TRIG:SOUR EXT|INT|BUS         -> 0x23
          :TRIG:EDG POS|NEG              -> 0x20
          :TRIG:ADV STEP|ONC             -> 0x21
          :LIST ON|OFF                   -> 0x1D
          :FRSW ON|OFF / :FRSW?          -> 0x11 / 0x91
          :FRSW:STAR <hz>                -> 0x12 (6-byte LE mHz)
          :FRSW:STOP <hz>                -> 0x13 (6-byte LE mHz)
          :FRSW:STEP <n>                 -> 0x14 (2-byte LE steps)
          :FRSW:TIME <s>                 -> 0x15 (5-byte LE, 6.4 ns units)
          :FRSW:DIR NORM|UPD             -> 0x16 (0 normal / 1 updown)
          :LIST:DEF ...                  -> list upload (see _write_list)
        """
        cmd = self._escape(command_str)
        if cmd == '':
            return None

        # Queries first: they contain '?'
        if '?' in cmd:
            if 'FREQ' in cmd:
                f = self._query_freq()
                return None if f is None else '{}\n'.format(f)
            if 'POW' in cmd:
                raw = self._bin_query(self.QUERY_POWER, nparams=2, response_len=3)
                if not raw or len(raw) < 3:
                    return None
                val = int.from_bytes(raw[1:3], 'little', signed=True)
                self._cw_power = val / 100.0
                return '{}\n'.format(val / 100.0)
            if ':OUTP' in cmd:
                raw = self._bin_query(self.QUERY_RF_OUTPUT, nparams=1, response_len=2)
                if not raw or len(raw) < 2:
                    return None
                return 'ON' if (raw[1] & 0x01) else 'OFF'
            if 'FRSW' in cmd:
                raw = self._bin_query(self.QUERY_SWEEP, nparams=1, response_len=2)
                if not raw or len(raw) < 2:
                    return 'OFF'
                return 'ON' if (raw[1] & 0x01) else 'OFF'
            return None

        # Sets
        if cmd.startswith('FREQ') or cmd.startswith(':FREQ'):
            value = float(cmd.split()[-1])
            mhz = int(round(value * 1000.0))
            return self._bin_set(0x01, mhz.to_bytes(6, 'little'))
        if cmd.startswith('POW') or cmd.startswith(':POW'):
            value = float(cmd.split()[-1])
            raw = int(round(value * 100.0))
            return self._bin_set(0x03, struct.pack('<h', raw))
        if cmd.startswith(':OUTP'):
            on = cmd.split()[-1] == 'ON'
            return self._bin_set(0x04, bytes([1 if on else 0]))
        if cmd.startswith(':INIT:CONT'):
            cont = cmd.split()[-1] == 'ON'
            return self._bin_set(0x22, bytes([1 if cont else 0]))
        if cmd.startswith(':TRIG:SOUR'):
            src = cmd.split()[-1]
            code = {'EXT': 0, 'EXTernal': 0, 'BUS': 1, 'TIM': 2, 'EXTernal': 0}.get(src, 0)
            return self._bin_set(0x23, bytes([code]))
        if cmd.startswith(':TRIG:EDG'):
            neg = 'NEG' in cmd.split()[-1] or cmd.split()[-1] == 'NEG'
            return self._bin_set(0x20, bytes([1 if neg else 0]))
        if cmd.startswith(':TRIG:ADV'):
            step = 'ONCE' not in cmd and 'ONC' not in cmd
            return self._bin_set(0x21, bytes([1 if step else 0]))
        if cmd.startswith(':LIST ') and 'DEF' not in cmd:
            on = cmd.split()[-1] == 'ON'
            self._list_state = 1 if on else 0
            return self._bin_set(0x1D, bytes([1 if on else 0]))
        if cmd.startswith(':FRSW'):
            parts = cmd.split()
            if ':STAR' in cmd:
                value = float(parts[-1])
                return self._bin_set(0x12, int(round(value * 1000)).to_bytes(6, 'little'))
            if ':STOP' in cmd:
                value = float(parts[-1])
                return self._bin_set(0x13, int(round(value * 1000)).to_bytes(6, 'little'))
            if ':STEP' in cmd:
                return self._bin_set(0x14, int(round(float(parts[-1]))).to_bytes(2, 'little'))
            if ':TIME' in cmd:
                # 6.4 ns units
                value = float(parts[-1])
                ticks = int(round(value / 6.4e-9))
                return self._bin_set(0x15, ticks.to_bytes(5, 'little'))
            if ':DIR' in cmd:
                updown = 'UPD' in parts[-1].upper()
                return self._bin_set(0x16, bytes([1 if updown else 0]))
            if parts[-1] == 'ON':
                return self._bin_set(0x11, bytes([0x01]))
            if parts[-1] == 'OFF':
                return self._bin_set(0x11, bytes([0x00]))
            return None
        if cmd in ('*CLS', '*RST'):
            return None
        if cmd.startswith('INST:NSEL'):
            return None
        if cmd.startswith(':INIT:GATE'):
            return None
        if cmd.startswith(':LIST:DEF'):
            return None
        return None

    # ------------------------------------------------------------------
    # Transport-specific overrides for the list/sweep helpers
    # ------------------------------------------------------------------

    def _in_sweep_mode(self):
        raw = self._bin_query(self.QUERY_SWEEP, nparams=1, response_len=2)
        if not raw or len(raw) < 2:
            return False
        return bool(raw[1] & 0x01)

    def _write_sweep(self):
        """Configure and arm a frequency sweep over CP2130.

        Mirrors the HID path (triggered run mode, timer trigger source, one
        trigger runs the whole sweep) using the binary sweep commands:
          0x11 on/off, 0x12 start (6B LE mHz), 0x13 stop (6B LE mHz),
          0x14 steps (2B LE), 0x15 step time (5B LE, 6.4 ns units),
          0x16 direction (0 normal / 1 updown).
        """
        if self._in_list_mode():
            self._command_wait(':LIST OFF')
            self._list_state = 0

        sweep = self._scan_frequencies
        if isinstance(sweep, tuple) and len(sweep) == 3:
            start, stop, steps = float(sweep[0]), float(sweep[1]), int(sweep[2])
        else:
            points = np.asarray(sweep, dtype=np.float64)
            start, stop, steps = float(points[0]), float(points[-1]), len(points)

        dwell = 1.0 / float(self._scan_sample_rate) if self._scan_sample_rate else 1e-3
        if dwell < 100e-6:
            dwell = 100e-6

        # Triggered run mode with the timer as trigger source (same as HID).
        self._command_wait(':INIT:CONT OFF')
        self._command_wait(':TRIG:SOUR 2')
        self._command_wait(':TRIG:ADV ONC')

        self._command_wait(':POWer {}'.format(self._scan_power))
        self._command_wait(':FRSW:STAR {}'.format(int(start)))
        self._command_wait(':FRSW:STOP {}'.format(int(stop)))
        self._command_wait(':FRSW:STEP {}'.format(steps))
        self._command_wait(':FRSW:TIME {}'.format(dwell))
        self._command_wait(':FRSW:DIR NORM')
        self._command_wait(':FRSW ON')

    def _list_entry(self, step, frequency_hz, power_dbm, dwell_s, advance, last):
        """Build a 0x1F list entry (16 bytes, verified on an LS1291D).

        Layout from Table 2.86, confirmed by read-back with 0x9F:
          bits  15:0   step number (2..4096)
          bits  63:16  frequency in units of 1 mHz (48-bit LE)
          bits  79:64  power in units of 0.01 dBm (signed 16-bit)
          bit   80     last entry flag
          bit   81     advance flag (1 = wait for trigger)
          bits  87:82  don't care
          bits  119:88 dwell time in units of 1 us
        """
        dwell_us = max(100, int(round(dwell_s * 1e6)))
        power_raw = int(round(power_dbm * 100)) & 0xFFFF
        freq_mhz = int(round(frequency_hz * 1000))
        value = step & 0xFFFF
        value |= (freq_mhz & 0xFFFFFFFFFFFF) << 16
        value |= power_raw << 64
        value |= (1 if last else 0) << 80
        value |= (1 if advance else 0) << 81
        value |= (dwell_us & 0xFFFFFFFF) << 88
        return bytes([0x1F]) + value.to_bytes(15, 'little')

    def _write_list(self):
        """Upload a frequency list and configure list mode over CP2130.

        Each entry goes out as a 0x1F command (Table 2.86). Step numbers
        start at 2, matching the HID/SCPI path where step 1 is implicit.
        """
        if not self._in_list_mode():
            self._bin_set(0x1D, bytes([0x01]))
            self._list_state = 1
            time.sleep(0.3)

        dwell = 1.0 / float(self._scan_sample_rate) if self._scan_sample_rate else 1e-3
        if dwell < 100e-6:
            dwell = 100e-6

        triggered = str(self._advance_mode).upper().startswith('TRIG')
        advance = 1 if triggered else 0

        count = len(self._scan_frequencies)
        for index in range(count):
            last = 1 if index == count - 1 else 0
            entry = self._list_entry(
                index + 2,
                float(self._scan_frequencies[index]),
                self._scan_power,
                dwell,
                advance,
                last,
            )
            self._bin_xfer(entry, write_only=True)

        if triggered:
            self._set_trigger_edge()
            self._command_wait(':TRIG:SOUR EXTernal')
            self._command_wait(':INIT:CONT OFF')
            self._command_wait(':TRIG:ADV STEP')
        else:
            self._command_wait(':INIT:CONT ON')
