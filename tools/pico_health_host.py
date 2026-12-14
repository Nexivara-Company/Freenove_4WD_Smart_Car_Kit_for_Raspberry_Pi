#!/usr/bin/env python3
"""
Host-side Pico 2 W health check over USB serial.

Runs on the PC or the Pi 5 (needs `pip install pyserial`). It:
  1. finds the Pico's USB serial port (Raspberry Pi VID 0x2E8A),
  2. tells you what is running on it (MicroPython, Pico SDK/micro-ROS, other),
  3. if MicroPython: runs pico_health_check.py on the board through the raw
     REPL and returns its result (exit code 0 = no FAIL).

Usage:
    python pico_health_host.py                 # auto-detect port
    python pico_health_host.py --port COM5     # or /dev/ttyACM0
    python pico_health_host.py --list          # just list candidate ports
    python pico_health_host.py --timeout 30

Nothing is written to the board's flash; the script is sent to RAM only.
"""

import argparse
import sys
import time
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is required: pip install pyserial")

RPI_VID = 0x2E8A
PID_NAMES = {
    0x0005: "MicroPython CDC",
    0x000A: "Pico SDK CDC (stdio / micro-ROS firmware)",
    0x0003: "RP2040 BOOTSEL",
    0x000F: "RP2350 BOOTSEL",
}
SCRIPT = Path(__file__).with_name("pico_health_check.py")
MAIN_GUARD = 'if __name__ == "__main__":'


def find_ports():
    return [p for p in list_ports.comports() if p.vid == RPI_VID]


def describe(p):
    return "{}  VID:PID={:04X}:{:04X}  {}  serial={}".format(
        p.device, p.vid, p.pid, PID_NAMES.get(p.pid, "unknown Pico mode"),
        p.serial_number)


def read_until(ser, marker, timeout):
    buf = b""
    end = time.time() + timeout
    while time.time() < end:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf += chunk
            if buf.endswith(marker):
                return buf
    raise TimeoutError("timed out waiting for {!r}; got {!r}".format(
        marker, buf[-200:]))


def enter_raw_repl(ser):
    ser.write(b"\r\x03\x03")          # interrupt anything running
    time.sleep(0.2)
    ser.reset_input_buffer()
    ser.write(b"\r\x01")              # Ctrl-A: raw REPL
    read_until(ser, b"raw REPL; CTRL-B to exit\r\n>", 5)


def exec_raw(ser, code, timeout):
    """Send code to the raw REPL; return (stdout, stderr)."""
    data = code.encode()
    for i in range(0, len(data), 128):  # small chunks: USB CDC buffer is tiny
        ser.write(data[i:i + 128])
        time.sleep(0.01)
    ser.write(b"\x04")                # Ctrl-D: execute
    read_until(ser, b"OK", 5)
    out = read_until(ser, b"\x04", timeout)[:-1]
    err = read_until(ser, b"\x04", 5)[:-1]
    return out.decode(errors="replace"), err.decode(errors="replace")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", help="serial port (default: auto-detect)")
    ap.add_argument("--list", action="store_true", help="list Pico ports")
    ap.add_argument("--timeout", type=float, default=20,
                    help="seconds to wait for the on-board checks")
    args = ap.parse_args()

    ports = find_ports()
    if args.list:
        for p in ports:
            print(describe(p))
        if not ports:
            print("no Raspberry Pi USB serial devices found")
        return 0

    if args.port:
        device = args.port
    elif len(ports) == 1:
        device = ports[0].device
        print("Found:", describe(ports[0]))
    elif not ports:
        print("[FAIL] No Pico found. Check the USB cable (data, not "
              "charge-only), that the board is powered, and that it is not "
              "in BOOTSEL mode (a drive named RP2350 means BOOTSEL).")
        return 1
    else:
        print("[FAIL] Several Picos found; choose one with --port:")
        for p in ports:
            print("   ", describe(p))
        return 1

    pid = next((p.pid for p in ports if p.device == device), None)
    if pid is not None and pid != 0x0005:
        print("[WARN] {} is not running MicroPython ({}). The on-board "
              "check only works with MicroPython; the link itself is up."
              .format(device, PID_NAMES.get(pid, "unknown")))
        return 0 if pid == 0x000A else 1

    if not SCRIPT.exists():
        print("[FAIL] missing", SCRIPT)
        return 1
    src = SCRIPT.read_text(encoding="utf-8")
    code = src.split(MAIN_GUARD)[0] + "\nrun_ok = run()\n"

    try:
        with serial.Serial(device, 115200, timeout=0.1) as ser:
            enter_raw_repl(ser)
            out, err = exec_raw(ser, code, args.timeout)
            ser.write(b"\x02")        # Ctrl-B: back to the normal REPL
    except (serial.SerialException, TimeoutError) as e:
        print("[FAIL] serial link:", e)
        return 1

    print(out.replace("\r\n", "\n").rstrip())
    if err.strip():
        print("[FAIL] error on the board:\n" + err.strip())
        return 1
    return 1 if "[FAIL]" in out else 0


if __name__ == "__main__":
    sys.exit(main())
