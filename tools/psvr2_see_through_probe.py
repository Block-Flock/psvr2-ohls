#!/usr/bin/env python3
# Copyright 2026, Monado contributors
# SPDX-License-Identifier: BSL-1.0
"""Try the PS VR2's own see-through mode without rebuilding or restarting Monado.

This turns see-through on, waits, and turns it off again. It only uses the
control endpoint, so it can run while Monado is using the headset, but it also
works without Monado and without a DisplayPort signal.

Needs libusb-1.0 and write access to the USB device.
"""
from __future__ import annotations

import argparse
import ctypes
import ctypes.util
import signal
import struct
import sys
import time

VID, PID = 0x054C, 0x0CDE
REPORT_SET, REPORT_GET, SUBCOMMAND = 0x17, 0x97, 1
SPEEDS = {1: "1.5 Mbps", 2: "12 Mbps", 3: "480 Mbps", 4: "5 Gbps", 5: "10 Gbps"}


class Headset:
    def __init__(self) -> None:
        name = ctypes.util.find_library("usb-1.0")
        if name is None:
            raise SystemExit("libusb-1.0 is not installed.")
        self.usb = usb = ctypes.CDLL(name)
        usb.libusb_open_device_with_vid_pid.restype = ctypes.c_void_p
        usb.libusb_open_device_with_vid_pid.argtypes = [ctypes.c_void_p, ctypes.c_uint16, ctypes.c_uint16]
        usb.libusb_get_device.restype = ctypes.c_void_p
        usb.libusb_get_device.argtypes = [ctypes.c_void_p]
        usb.libusb_get_device_speed.argtypes = [ctypes.c_void_p]
        usb.libusb_error_name.restype = ctypes.c_char_p
        usb.libusb_error_name.argtypes = [ctypes.c_int]
        usb.libusb_control_transfer.argtypes = [
            ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint16, ctypes.c_uint16,
            ctypes.c_char_p, ctypes.c_uint16, ctypes.c_uint]
        self.context = ctypes.c_void_p()
        if usb.libusb_init(ctypes.byref(self.context)) < 0:
            raise SystemExit("Could not start libusb.")
        self.handle = usb.libusb_open_device_with_vid_pid(self.context, VID, PID)
        if not self.handle:
            raise SystemExit("Could not open the headset. Check that it is on and shows up in lsusb as "
                             "054c:0cde, and that your user may write to it (or run this with sudo).")

    def speed(self) -> str:
        return SPEEDS.get(self.usb.libusb_get_device_speed(self.usb.libusb_get_device(self.handle)), "unknown")

    def transfer(self, request_type: int, request: int, value: int, packet: bytes) -> bytes:
        buffer = ctypes.create_string_buffer(packet, len(packet))
        result = self.usb.libusb_control_transfer(
            self.handle, request_type, request, value, 0, buffer, len(packet), 500)
        if result < 0:
            raise OSError(self.usb.libusb_error_name(result).decode())
        return buffer.raw[:result]

    def set(self, on: bool, value: int = REPORT_SET) -> None:
        self.transfer(0x42, 0x9, value, struct.pack("<HHIBB", REPORT_SET, SUBCOMMAND, 2, on, 3))

    def get(self) -> int:
        reply = self.transfer(0xC2, 0x1, REPORT_GET, struct.pack("<HHIB", REPORT_GET, SUBCOMMAND, 1, 0))
        if len(reply) < 9:
            raise OSError(f"short reply ({reply.hex()})")
        return reply[8]


def report_state(headset: Headset, when: str) -> int | None:
    try:
        state = headset.get()
    except OSError as error:
        print(f"Could not read the state {when}: {error}")
        return None
    print(f"Headset reports {state} {when}")
    return state


def wait_for_state(headset: Headset, state: int, when: str) -> bool:
    """The headset can go on reporting the old state for a while after a switch."""
    for _ in range(10):
        time.sleep(0.2)
        try:
            if headset.get() == state:
                break
        except OSError:
            break
    return report_state(headset, when) == state


def turn_on(headset: Headset) -> bool:
    """Try the request as Monado sends commands, then as Sony's driver does."""
    accepted = False
    for name, value in (("Monado", REPORT_SET), ("Sony", 0)):
        try:
            headset.set(True, value)
        except OSError as error:
            print(f"The headset refused the {name} form of the command: {error}")
            continue
        accepted = True
        print(f"Sent see-through on ({name} form).")
        if wait_for_state(headset, 1, "while on"):
            break
    return accepted


def turn_off(headset: Headset) -> None:
    failed = []
    for value in (REPORT_SET, 0):
        try:
            headset.set(False, value)
        except OSError as error:
            failed.append(error)
    if len(failed) == 2:
        print(f"Could not turn it off: {failed[0]}. Run this again with --off, or restart the headset.")
    else:
        print("Sent see-through off.")


def interrupted(*_: object) -> None:
    raise KeyboardInterrupt


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--read", action="store_true", help="only read the current state, change nothing")
    parser.add_argument("--off", action="store_true", help="only turn see-through off")
    parser.add_argument("--seconds", type=float, default=10, help="how long to leave it on (default: 10)")
    args = parser.parse_args()

    headset = Headset()
    print(f"Headset found, USB link speed: {headset.speed()}")
    report_state(headset, "before")
    if args.read:
        return 0
    if args.off:
        turn_off(headset)
        wait_for_state(headset, 0, "after turning it off")
        return 0

    accepted = False
    signal.signal(signal.SIGTERM, interrupted)
    try:
        accepted = turn_on(headset)
        if accepted:
            print(f"Look through the headset for {args.seconds:g} seconds.")
            time.sleep(args.seconds)
    except KeyboardInterrupt:
        pass
    finally:
        # Also after a failure, because the command may still have arrived.
        turn_off(headset)
    wait_for_state(headset, 0, "after")
    return 0 if accepted else 1


if __name__ == "__main__":
    sys.exit(main())
