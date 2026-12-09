"""Stop the Webots controller and its subprocesses together."""

import os
import signal
import subprocess
import sys
import time


def main():
    stopping = False

    def request_stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    child = subprocess.Popen(sys.argv[1:], start_new_session=True)

    try:
        while not stopping:
            try:
                return child.wait(timeout=0.2)
            except subprocess.TimeoutExpired:
                continue
        return 0
    finally:
        for sig, grace in ((signal.SIGINT, 1.5), (signal.SIGTERM, 1.0), (signal.SIGKILL, 0)):
            try:
                os.killpg(child.pid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + grace
            while time.monotonic() < deadline:
                child.poll()
                try:
                    os.killpg(child.pid, 0)
                except ProcessLookupError:
                    break
                time.sleep(0.1)
        child.wait()


if __name__ == "__main__":
    sys.exit(main())
