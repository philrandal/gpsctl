#!/bin/bash
cd ~/gpsctl
# The build time that --version prints.  SOURCE_DATE_EPOCH, which packaging tools set, makes the binary reproducible;
# if it is unset or not a whole number of seconds, use the current time, as gpsctl-rs's build.rs does.
epoch=${SOURCE_DATE_EPOCH:-}
case "$epoch" in ''|*[!0-9]*) epoch=$(date +%s) ;; esac
build_date=$(date -u -d "@$epoch" '+%Y-%m-%d %H:%M:%S UTC' 2>/dev/null) ||
    build_date=$(date -u '+%Y-%m-%d %H:%M:%S UTC')
gcc -Wall -DGPSCTL_BUILD_DATE="\"$build_date\"" -rdynamic -g0 -fno-omit-frame-pointer -funwind-tables -o gpsctl gpsctl.c sl_general.c sl_serial.c sl_return.c sl_buffer.c sl_bits.c sl_options.c cJSON.c ublox.c confcheck.c iniparser.c dictionary.c
#
# -rdynamic                                                            // allows stack dumps to include symbols
# -g -fno-omit-frame-pointer -funwind-tables -mapcs -mno-sched-prolog  // magic that allows gdbserver to work
# -o gpsctl                                                            // specifies output file name
# -DGPSCTL_BUILD_DATE                                                  // the build time (SOURCE_DATE_EPOCH, else now), shown by --version
# gpsfeed: feeds chrony's SOCK refclock from the receiver, in place of gpsd; see README.md
gcc -Wall -DGPSCTL_BUILD_DATE="\"$build_date\"" -g0 -o gpsfeed gpsfeed.c sl_general.c sl_serial.c sl_return.c sl_buffer.c sl_bits.c sl_options.c cJSON.c ublox.c confcheck.c iniparser.c dictionary.c
