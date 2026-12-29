#!/usr/bin/env python3
"""Generate heat to hold the CPU temperature steady, using a PI controller.

One controller sets a duty cycle that 3 workers on CPUs 1-3 follow, leaving CPU 0 for chrony and PPS:
    ntpheat.py -t 57
To log the temperature only, with no heating:
    ntpheat.py --monitor
"""

# Adapted from contrib/ntpheat in the NTPsec project (https://github.com/ntpsec/ntpsec).
# Copyright the NTPsec project contributors
# SPDX-License-Identifier: BSD-2-Clause
#
# Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
# following conditions are met:
# 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
#    disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided with the distribution.
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
# INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
# WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

import argparse
import ctypes
import hashlib
import mmap
import os
import signal
import struct
import time

ZONE = '/sys/class/thermal/thermal_zone0/temp'
PERIOD = 0.01     # duty cycle period, seconds
SAMPLE = 0.1      # between temperature readings
SAMPLES = 10      # readings averaged for each correction


class Controller:
    """PI controller: temperature error in, duty cycle (0 to 1) out."""

    def __init__(self, target, kp, ki):
        self.target, self.kp, self.ki = target, kp, ki
        self.integral = 0.3

    def update(self, temp, dt):
        error = self.target - temp
        # the integral is limited to the usable range, so it cannot wind up
        self.integral = min(1.0, max(0.0, self.integral + self.ki * error * dt))
        return min(1.0, max(0.0, self.integral + self.kp * error))


def read_temp(path):
    with open(path) as zone:
        return int(zone.read()) / 1000


def worker(shared, offset):
    md5 = hashlib.md5()
    start = time.monotonic() + offset
    while True:
        duty = struct.unpack_from('d', shared)[0]
        busy_until = start + duty * PERIOD
        while time.monotonic() < busy_until:
            md5.update(b'Nobody inspects the spammish repetition')
        start += PERIOD
        rest = start - time.monotonic()
        if rest > 0:
            time.sleep(rest)
        elif rest < -PERIOD:        # fell behind (preempted): don't try to catch up
            start = time.monotonic()


def main():
    parser = argparse.ArgumentParser(description='make heat, steadily')
    parser.add_argument('-c', '--copies', type=int, default=3, help='workers (default 3)')
    parser.add_argument('-t', '--temp', type=float, default=57.0, help='target, deg C (default 57)')
    parser.add_argument('--cpus', default='1,2,3', help='CPUs to run on (default 1,2,3)')
    parser.add_argument('--kp', type=float, default=0.1, help='duty per deg C (default 0.1)')
    parser.add_argument('--ki', type=float, default=0.004, help='duty per deg C per second (default 0.004)')
    parser.add_argument('--log', type=float, default=600.0, help='seconds between log lines (default 600)')
    parser.add_argument('--monitor', action='store_true', help='only log the temperature')
    parser.add_argument('--zone', default=ZONE, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.copies < 1:
        parser.error('copies must be 1 or more')

    try:
        os.sched_setaffinity(0, {int(c) for c in args.cpus.split(',')})
    except (ValueError, OSError) as err:
        parser.error('cannot use CPUs %s: %s' % (args.cpus, err))
    os.nice(19)

    shared = mmap.mmap(-1, 8)       # the duty cycle, shared with the workers
    parent = os.getpid()
    if not args.monitor:
        for n in range(args.copies):
            if os.fork() == 0:
                # stop when the controller stops (PR_SET_PDEATHSIG)
                ctypes.CDLL(None).prctl(1, signal.SIGTERM)
                if os.getppid() != parent:
                    os._exit(0)
                # staggered, so the workers don't all switch together
                signal.signal(signal.SIGINT, signal.SIG_DFL)
                worker(shared, n * PERIOD / args.copies)

    control = Controller(args.temp, args.kp, args.ki)
    duty = 0.0
    seen, duties = [], []
    logged = last = time.monotonic()
    while True:
        readings = []
        for _ in range(SAMPLES):
            readings.append(read_temp(args.zone))
            time.sleep(SAMPLE)
        now = time.monotonic()
        temp = sum(readings) / len(readings)
        if not args.monitor:
            duty = control.update(temp, now - last)
            struct.pack_into('d', shared, 0, duty)
        last = now
        seen.append(temp)
        duties.append(duty)
        if now - logged >= args.log:
            mean = sum(seen) / len(seen)
            sd = (sum((t - mean) ** 2 for t in seen) / len(seen)) ** 0.5
            line = 'temp mean %.2f sd %.2f min %.2f max %.2f' % (mean, sd, min(seen), max(seen))
            if not args.monitor:
                line += ' duty %.0f%%' % (100 * sum(duties) / len(duties))
            print(time.strftime('%H:%M:%S'), line, flush=True)
            seen, duties = [], []
            logged = now


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:    # Ctrl-C: nothing to report
        pass
