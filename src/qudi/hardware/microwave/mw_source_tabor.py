# -*- coding: utf-8 -*-
"""Tabor Lucid microwave source — HID transport (Portable / Benchtop).

The Portable and Benchtop modules expose a 256-byte HID interface and speak
ASCII SCPI. Desktop modules are handled by mw_source_tabor_cp2130 instead.
"""

import time

import pywinusb.hid as hid

from qudi.core.configoption import ConfigOption
from qudi.hardware.microwave.mw_source_tabor_base import MicrowaveTaborBase


class MicrowaveTabor(MicrowaveTaborBase):
    """HID transport for the Lucid Portable/Benchtop modules."""

    teVendorId = ConfigOption('teVendorId', default=0x168C)
    teLucidPortableId = ConfigOption('teLucidPortableId', default=0x6081)
    teLucidBenchtopId = ConfigOption('teLucidBenchtopId', default=0x3002)

    def on_activate(self):
        """ Initialisation performed during activation of the module."""
        device_ids = []
        for candidate in (self.teLucidPortableId, self.teLucidBenchtopId):
            try:
                value = int(candidate)
            except (TypeError, ValueError):
                continue
            if value not in device_ids:
                device_ids.append(value)

        devices = []
        for pid in device_ids:
            found = hid.HidDeviceFilter(
                vendor_id=self.teVendorId,
                product_id=pid
            ).get_devices()
            devices.extend(found)

        if devices:
            self._device = devices[0]
            self._transport = 'hid'
        else:
            raise RuntimeError(
                'No Tabor Lucid HID device found on USB. Searched HID vendor 0x{:04X} '
                'with product IDs {}.'.format(
                    self.teVendorId,
                    ', '.join('0x{:04X}'.format(p) for p in device_ids))
            )

        # Reset device
        self._command_wait('*CLS\n')
        self._command_wait('*RST\n')  # reset the whole Tabor
        idn = self._command_wait('*IDN?\n')
        if idn:
            self._idn = idn.strip()
            self._model = self._idn.split(',')[1] if ',' in self._idn else self._idn

        command_channel = 'INST:NSEL {}'.format(self.channel)  # choose channel
        self._command_wait(command_channel)
        self._command_wait(':INIT:GATE OFF')
        self._command_wait(':TRIG:SOUR EXTernal')
        self._command_wait(':TRIG:EDG POS')
        self._command_wait(':TRIG:ADV STEP')  # only running with trigger

        self._build_constraints()

    def on_deactivate(self):
        """ Cleanup performed during deactivation of the module. """
        self._device.close()

    def _command_wait(self, command_str):
        """Write the SCPI command over HID and wait for the response."""
        if not self._device:
            print("No device provided")
            return None

        response = self._command_hid(command_str)
        if response is not None and 'SCPI ERROR' in response.upper():
            raise RuntimeError(
                'Instrument rejected command {!r}: {}'.format(
                    command_str.strip(), response.strip())
            )
        return response

    def _command_hid(self, command_str):
        """HID transport for Portable/Benchtop (256-byte report, byte 3)."""
        self._temp_read = None
        buffer = [0x00] * self.BUFFER_SIZE
        sendData = bytearray(command_str, 'utf-8')
        for i in range(len(sendData)):
            buffer[i + 3] = sendData[i]

        self._device.open()
        self._device.set_raw_data_handler(self.readData)
        self._device.send_output_report(buffer)

        for _ in range(75):
            if self._temp_read is not None:
                break
            time.sleep(0.02)
        self._device.close()
        return self._temp_read

    def readData(self, data):
        """Raw HID data handler; accumulates the text response."""
        strData = ''.join([str(elem) for i, elem in enumerate(data)])
        text = ''
        if len(data) == 0:
            print("Data is empty")
        elif strData:
            for c in data:
                if c != 0:
                    text += chr(c)
            self._temp_read = text
        return None
