"""Supervise an engine process even if its API parent exits without cleanup.

The parent passes a pipe read descriptor and a shared job-root lock lease. Only
this local launcher uses these arguments; they are not exposed to API requests.
"""
import argparse
import os
import select
import signal
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--parent-fd', type=int, required=True)
    parser.add_argument('--lease-fd', type=int, required=True)
    parser.add_argument('--timeout', type=float, required=True)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command:
        raise ValueError('Missing engine command')
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    # The child also holds a lease, so no new backend can own the same root while
    # an engine from the previous owner is still alive.
    child = subprocess.Popen(command, start_new_session=True, pass_fds=(args.lease_fd,))
    started = time.monotonic()
    exit_code = None
    try:
        while child.poll() is None:
            readable, _, _ = select.select([args.parent_fd], [], [], .05)
            parent_closed = bool(readable) and not os.read(args.parent_fd, 1)
            if parent_closed or stopping:
                exit_code = 125
                break
            if time.monotonic() - started >= args.timeout:
                exit_code = 124
                break
        if exit_code is None:
            return child.returncode
    finally:
        if child.poll() is None:
            try:
                os.killpg(child.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                child.wait(timeout=3)
        os.close(args.parent_fd)
        os.close(args.lease_fd)
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
