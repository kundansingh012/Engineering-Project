# Power load test: idle, then 4 CPU cores, then 4 cores + GPU.
# Checks that the 5 V supply holds when the GPU starts (as YOLO will).
# Every stage is written to load_test.log and synced to disk, so after a
# power cut the log shows how far it got.
#
#   python3 load_test.py

import glob
import multiprocessing as mp
import os
import time

os.environ["PATH"] = "/usr/local/cuda/bin:" + os.environ["PATH"]   # pycuda needs nvcc

LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "load_test.log")


def log(msg):
    temps = [int(open(f).read()) // 1000
             for f in glob.glob("/sys/devices/virtual/thermal/thermal_zone*/temp")]
    line = "%s  %s  max temp %d C" % (time.strftime("%H:%M:%S"), msg, max(temps))
    print(line, flush=True)
    with open(LOG, "a") as f:
        f.write(line + "\n")
        f.flush()
        os.fsync(f.fileno())


def burn(stop):
    x = 1.0001
    while not stop.is_set():
        for _ in range(100000):
            x = x * x % 7.3


def gpu(stop):
    import pycuda.autoinit
    import pycuda.driver as cuda
    from pycuda.compiler import SourceModule

    kernel = SourceModule("""
        __global__ void f(float *a) {
            int i = blockIdx.x * blockDim.x + threadIdx.x;
            float x = a[i];
            for (int j = 0; j < 20000; j++) x = x * 1.000001f + 0.5f;
            a[i] = x;
        }""").get_function("f")
    a = cuda.mem_alloc(4 * 256 * 1024)
    while not stop.is_set():
        kernel(a, block=(256, 1, 1), grid=(1024, 1))
        cuda.Context.synchronize()


if __name__ == "__main__":
    stop = mp.Event()
    procs = []

    log("START idle (10 s)")
    time.sleep(10)

    for _ in range(4):
        procs.append(mp.Process(target=burn, args=(stop,)))
        procs[-1].start()
    log("STAGE 4 cores (10 s)")
    time.sleep(10)

    procs.append(mp.Process(target=gpu, args=(stop,)))
    procs[-1].start()
    log("STAGE 4 cores + GPU (30 s)")
    for _ in range(6):
        time.sleep(5)
        log("  still alive, 4 cores + GPU" if procs[-1].is_alive() else "  GPU worker DIED (see error above)")

    stop.set()
    for p in procs:
        p.join()
    log("DONE - survived all stages")
