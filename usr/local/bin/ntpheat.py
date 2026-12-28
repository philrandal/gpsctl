#!/usr/bin/env python3
"""Generate heat to hold the CPU temperature steady.

Run 3 copies on CPUs 1-3, leaving CPU 0 for chrony and PPS:
    ntpheat.py -t 57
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
import os
import signal
import time

ZONE = '/sys/class/thermal/thermal_zone0/temp'


def positive(text):
    value = int(text)
    if value < 1:
        raise argparse.ArgumentTypeError('must be 1 or more')
    return value


parser = argparse.ArgumentParser(description='make heat')
parser.add_argument('-c', '--copies', type=positive, default=3,
                    help='number of copies to run (default 3)')
parser.add_argument('-t', '--temp', type=float, default=57.0,
                    help='temperature to hold, deg C (default 57)')
parser.add_argument('-w', '--wait', type=float, default=0.001,
                    help='delay factor in seconds (default 0.001)')
parser.add_argument('--cpus', default='1,2,3',
                    help='CPUs to run on (default 1,2,3)')
args = parser.parse_args()

# Keep off CPU 0, and give way to any real work on the other CPUs.
# The copies inherit both settings.
try:
    os.sched_setaffinity(0, {int(c) for c in args.cpus.split(',')})
except (ValueError, OSError) as err:
    parser.error('cannot use CPUs %s: %s' % (args.cpus, err))
os.nice(19)

parent = os.getpid()
for _ in range(args.copies - 1):
    if os.fork() == 0:
        # A copy: stop when the first process stops (PR_SET_PDEATHSIG).
        ctypes.CDLL(None).prctl(1, signal.SIGTERM)
        if os.getppid() != parent:
            raise SystemExit
        break

md5 = hashlib.md5()
temp = 0.0
count = 0
max_count = args.wait * 200000

while True:
    delta = args.temp - temp
    if delta > 0:
        md5.update(b'Nobody inspects the spammish repetition')
    else:
        # Cooling is slower than heating: sleep longer the further over.
        time.sleep(max(args.wait * 10.0 * -delta, 0.001))
        count = max_count

    count += 1
    if count > max_count:
        count = 0
        with open(ZONE) as zone:
            temp = int(zone.read()) / 1000
