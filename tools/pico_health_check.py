"""
Raspberry Pi Pico 2 W health check (MicroPython).

Copy to the Pico and run:
    mpremote connect auto run pico_health_check.py
or save it as main.py / import it from the REPL and call run().

Checks: board/firmware info, reset cause, CPU clock, die temperature,
VSYS voltage, RAM, flash filesystem, I2C bus (PCA9685 expected),
Wi-Fi chip, and a CPU timing sanity test.

Needs a MicroPython build for the Pico 2 W (RP2350 + CYW43 Wi-Fi).
Nothing here drives motors or pins other than reading I2C and ADC.
"""

import gc
import os
import sys
import time

import machine

# ---- Configure for your wiring ------------------------------------------
I2C_ID = 0
I2C_SDA = 4          # GP4
I2C_SCL = 5          # GP5
I2C_FREQ = 100_000
EXPECTED_I2C = {0x40: "PCA9685 (motor PWM)"}   # add addresses you expect
TEMP_RANGE_C = (5.0, 70.0)                      # warn outside this
VSYS_RANGE_V = (4.5, 5.5)                       # USB / 5 V buck supply
MIN_FREE_RAM = 40_000                           # bytes
MIN_FREE_FLASH = 100_000                        # bytes
EXPECTED_FREQ_HZ = 150_000_000                  # RP2350 default; None to skip
CHECK_WIFI = True
# --------------------------------------------------------------------------

PASS, WARN, FAIL = "PASS", "WARN", "FAIL"
_results = []


def _report(name, status, detail=""):
    _results.append(status)
    print("[{}] {:<14} {}".format(status, name, detail))


def check_board():
    uname = os.uname()
    uid = "".join("{:02x}".format(b) for b in machine.unique_id())
    _report("board", PASS, "{} | MicroPython {} | id {}".format(
        uname.machine, uname.release, uid))
    if "Pico 2" not in uname.machine and "RP2350" not in uname.machine:
        _report("board-type", WARN, "not reported as Pico 2 / RP2350")


def check_reset_cause():
    cause = machine.reset_cause()
    names = {
        machine.PWRON_RESET: "power-on",
        machine.WDT_RESET: "WATCHDOG reset",
    }
    status = WARN if cause == machine.WDT_RESET else PASS
    _report("reset-cause", status, names.get(cause, str(cause)))


def check_clock():
    f = machine.freq()
    ok = EXPECTED_FREQ_HZ is None or f == EXPECTED_FREQ_HZ
    _report("cpu-clock", PASS if ok else WARN, "{:.1f} MHz".format(f / 1e6))


def check_temperature():
    adc = machine.ADC(4)  # internal temperature sensor
    raw = sum(adc.read_u16() for _ in range(16)) / 16
    volts = raw * 3.3 / 65535
    temp = 27 - (volts - 0.706) / 0.001721
    lo, hi = TEMP_RANGE_C
    ok = lo <= temp <= hi
    _report("die-temp", PASS if ok else WARN, "{:.1f} C".format(temp))


def check_vsys():
    # VSYS/3 on ADC3 (GP29). Can read low/noisy while Wi-Fi is transmitting.
    try:
        adc = machine.ADC(3)
        raw = sum(adc.read_u16() for _ in range(16)) / 16
        vsys = raw * 3.3 / 65535 * 3
    except Exception as e:  # noqa: BLE001
        _report("vsys", WARN, "cannot read: {}".format(e))
        return
    lo, hi = VSYS_RANGE_V
    status = PASS if lo <= vsys <= hi else WARN
    _report("vsys", status, "{:.2f} V (expected {}-{} V)".format(vsys, lo, hi))


def check_ram():
    gc.collect()
    free, used = gc.mem_free(), gc.mem_alloc()
    status = PASS if free >= MIN_FREE_RAM else WARN
    _report("ram", status, "{} B free / {} B used".format(free, used))


def check_flash():
    s = os.statvfs("/")
    free = s[0] * s[3]
    total = s[0] * s[2]
    status = PASS if free >= MIN_FREE_FLASH else WARN
    detail = "{} KB free of {} KB".format(free // 1024, total // 1024)
    try:  # write/read/delete round trip proves the filesystem works
        with open("_health.tmp", "w") as f:
            f.write("ok")
        with open("_health.tmp") as f:
            assert f.read() == "ok"
        os.remove("_health.tmp")
    except Exception as e:  # noqa: BLE001
        status, detail = FAIL, "filesystem write test failed: {}".format(e)
    _report("flash", status, detail)


def check_i2c():
    try:
        i2c = machine.I2C(
            I2C_ID, sda=machine.Pin(I2C_SDA), scl=machine.Pin(I2C_SCL),
            freq=I2C_FREQ)
        found = set(i2c.scan())
    except Exception as e:  # noqa: BLE001
        _report("i2c", FAIL, "bus error: {}".format(e))
        return
    print("       found: {}".format([hex(a) for a in sorted(found)]) or "none")
    for addr, label in EXPECTED_I2C.items():
        if addr in found:
            _report("i2c-" + hex(addr), PASS, label)
        else:
            _report("i2c-" + hex(addr), FAIL, "{} not found".format(label))


def check_wifi():
    if not CHECK_WIFI:
        return
    try:
        import network
        wlan = network.WLAN(network.STA_IF)
        wlan.active(True)
        mac = ":".join("{:02x}".format(b) for b in wlan.config("mac"))
        nets = wlan.scan()
        _report("wifi", PASS, "chip ok, MAC {}, {} networks seen".format(
            mac, len(nets)))
        wlan.active(False)
    except Exception as e:  # noqa: BLE001
        _report("wifi", FAIL, "CYW43 not responding: {}".format(e))


def check_timing():
    # A busy loop should take a stable time; wild jitter hints at a clock or
    # interrupt problem.
    samples = []
    for _ in range(5):
        t0 = time.ticks_us()
        x = 0
        for i in range(20000):
            x += i
        samples.append(time.ticks_diff(time.ticks_us(), t0))
    spread = (max(samples) - min(samples)) / max(min(samples), 1)
    status = PASS if spread < 0.10 else WARN
    _report("cpu-timing", status,
            "{} us avg, spread {:.1f}%".format(sum(samples) // 5, spread * 100))


def run():
    print("=== Pico 2 W health check ===")
    for check in (check_board, check_reset_cause, check_clock,
                  check_temperature, check_vsys, check_ram, check_flash,
                  check_i2c, check_wifi, check_timing):
        try:
            check()
        except Exception as e:  # noqa: BLE001
            _report(check.__name__, FAIL, "check crashed: {!r}".format(e))
    fails, warns = _results.count(FAIL), _results.count(WARN)
    print("=== {} fail, {} warn, {} pass ===".format(
        fails, warns, _results.count(PASS)))
    return fails == 0


if __name__ == "__main__":
    ok = run()
    sys.exit(0 if ok else 1)
