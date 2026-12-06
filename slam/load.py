"""Generate a controlled competing CPU workload for a simulation trial."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import signal
from threading import Event
import time


def sample(workers):
    stop = Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())

    def burn():
        while not stop.is_set():
            # The native hash releases the GIL, allowing one CPU worker per thread.
            hashlib.pbkdf2_hmac("sha256", b"warehouse-simulation", b"profile", 30_000)

    cpu_start, wall_start = time.process_time(), time.monotonic()
    with ThreadPoolExecutor(max_workers=workers) as pool:
        tasks = [pool.submit(burn) for _ in range(workers)]
        print(json.dumps(dict(event="start", workers=workers)), flush=True)
        stop.wait()
        for task in tasks:
            task.result()
    wall = time.monotonic() - wall_start
    cpu = time.process_time() - cpu_start
    print(json.dumps(dict(event="stop", workers=workers, wall_s=wall, cpu_s=cpu,
                          mean_cpu_cores=cpu/wall)), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("workers", type=int)
    args = parser.parse_args()
    if not 1 <= args.workers <= 16:
        parser.error("workers must be between 1 and 16")
    sample(args.workers)
