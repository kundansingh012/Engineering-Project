# Power logger (2026-11-06): the Nano keeps losing power while driving.
# Logs the Nano's own input power sensor (INA3221: board input voltage + current,
# CPU and GPU rails) every 50 ms to power_log.csv, flushed to disk every line, so
# after a power cut the last lines show what the voltage did just before.
#
# The sensor needs root:   sudo python3 power_log.py          (Ctrl+C to stop)
# Run it in a second terminal while driving / during load_test_power.py.

import glob
import os
import sys
import time

LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "power_log.csv")
PERIOD = 0.05


def sensor_dir():
    for d in glob.glob("/sys/bus/i2c/drivers/ina3221x/*/iio:device*"):
        return d
    return None


def read(path):
    with open(path) as f:
        return int(f.read().strip())


if __name__ == "__main__":
    d = sensor_dir()
    if d is None:
        sys.exit("no INA3221 sensor found")
    names = []
    for i in range(3):
        try:
            names.append(open(os.path.join(d, "rail_name_%d" % i)).read().strip())
        except OSError:
            names.append("ch%d" % i)
    try:
        read(os.path.join(d, "in_voltage0_input"))
    except PermissionError:
        sys.exit("needs root: sudo python3 power_log.py")
    new = not os.path.exists(LOG)
    f = open(LOG, "a")
    if new:
        f.write("time,%s\n" % ",".join("%s_mV,%s_mA" % (n, n) for n in names))
    print("logging %s to %s every %.0f ms (Ctrl+C to stop)" % (", ".join(names), LOG, PERIOD * 1000))
    low = {}
    last_print = 0.0
    try:
        while True:
            vals = []
            for i in range(3):
                v = read(os.path.join(d, "in_voltage%d_input" % i))
                a = read(os.path.join(d, "in_current%d_input" % i))
                vals += [v, a]
                low[names[i]] = min(low.get(names[i], v), v)
            f.write("%s,%s\n" % (time.strftime("%H:%M:%S") + ("%.2f" % (time.time() % 1))[1:], ",".join(map(str, vals))))
            f.flush()
            os.fsync(f.fileno())
            if time.time() - last_print >= 1.0:
                last_print = time.time()
                print("%s  %s: %d mV %d mA  (lowest so far %d mV)" % (time.strftime("%H:%M:%S"), names[0], vals[0],
                                                                     vals[1], low[names[0]]), flush=True)
            time.sleep(PERIOD)
    except KeyboardInterrupt:
        print("lowest:", low)
