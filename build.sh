#!/bin/bash
cd ~/gpsctl
# The build time that --version prints.  SOURCE_DATE_EPOCH, which packaging tools set, makes the binary reproducible;
# without it, use the current time in UTC.
if [ -n "${SOURCE_DATE_EPOCH:-}" ]; then
    build_date=$(date -u -d "@$SOURCE_DATE_EPOCH" '+%Y-%m-%d %H:%M:%S UTC') || exit 1
else
    build_date=$(date -u '+%Y-%m-%d %H:%M:%S UTC')
fi
gcc -Wall -DGPSCTL_BUILD_DATE="\"$build_date\"" -rdynamic -g0 -fno-omit-frame-pointer -funwind-tables -o gpsctl gpsctl.c sl_general.c sl_serial.c sl_return.c sl_buffer.c sl_bits.c sl_options.c cJSON.c ublox.c iniparser.c dictionary.c
#
# -rdynamic                                                            // allows stack dumps to include symbols
# -g -fno-omit-frame-pointer -funwind-tables -mapcs -mno-sched-prolog  // magic that allows gdbserver to work
# -o gpsctl                                                            // specifies output file name
# -DGPSCTL_BUILD_DATE                                                  // the build time (SOURCE_DATE_EPOCH, else now), shown by --version
