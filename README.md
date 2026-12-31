<h1 align="center"><b>gpsctl 3.1.7</b></h1>

## What is gpsctl?
*gpsctl* is a utility program written for Raspberry Pi computers using a U-Blox GPS board.  The
author's rig is a
[Raspberry Pi 3 Model B](https://www.raspberrypi.org/products/raspberry-pi-3-model-b/) with a
[Uputronix GPS board](https://store.uputronics.com/index.php?route=product/product&product*id=81),
which uses a [U-Blox MAX-M8Q](https://www.u-blox.com/en/product/max-m8-series) GPS module.  Some
of *gpsctl*'s functions are generic for any GPS that streams NMEA data to a Linux serial port, and
these should work on any Linux system.  Most of *gpsctl*'s functions, however, are quite specific
to the U-Blox products, and use their proprietary UBX protocol (again, on a serial port).

### Which receivers?
*gpsctl* is written and tested for the u-blox 8 (M8) generation, which reports a UBX protocol version up to 23
(the author's module reports 18).  Newer generations (u-blox 9 and later, protocol 27 and up) are configured with a
different, key-based interface that *gpsctl* does not use, so some of its settings may not apply to them.  If a
newer receiver is detected, *gpsctl* says so on stderr before it queries the version or changes the satellites or
timing configuration, and carries on.  The restriction on using BeiDou and GLONASS together (see the configuration
file section below) is a limit of the M8, not of newer receivers; *gpsctl* does not yet know how to lift it for them.

## Why does the world need gpsctl?
Well, probably the world doesn't actually need *gpsctl* - but if you happen to be attempting the same
thing the author was, you might find it useful.  Configuring and controlling a U-Blox GPS connected to a
Linux host is a frustrating exercise.  The author ran into this when implementing a
[stratum 1 NTP server](https://www.endruntechnologies.com/stratum1.htm) using the aforementioned
hardware.  He needed to make some configuration changes to better support this.  Those configuration
changes required the use of the UBX protocol, and support for this on Linux is ... minimal.  Hence
*gpsctl*!  

On the other hand, anyone trying to "talk" to a U-Blox GPS from a C program might find the
code in *gpsctl* to be a useful building block.  The code in *gpsctl* includes functions for sending and
receiving UBX protocol messages, for interpreting them, modifying them, etc.  This could easily be extended to
serve other purposes; after all, not everyone lusts for a stratum 1 NTP server, and there might actually be other
useful purposes for a GPS (though I can't think of one right now).

## What, exactly, does *gpsctl* do?
Some *gpsctl* functions work for any GPS streaming NMEA data over a serial port:
* Echoes NMEA data to stdout, optionally filtered by NMEA message type.
* Infers the GPS' baud rate from the stream of NMEA data.

Other *gpsctl* functions are specific to U-Blox GPS hardware:
* Configures the baud rate that the U-Blox GPS uses for communication.
* Configures whether the U-Blox GPS transmits NMEA data.
* Infers the GPS' baud rate using the UBX protocol only.
* Configures the use of the European Galileo satellites (which is off by default in U-Blox 3.01 firmware)
and enables NMEA version 4.1 output for Galileo
* Queries the U-Blox GPS for position, time, GPS version, GPS configuration, and GPS satellite information.
  The format of query results are selectable: either plain English or JSON.
* Reports the U-Blox GPS' time pulse (PPS) settings: whether it is enabled, its frequency or period, its alignment
  and polarity, and the antenna cable and RF group delays (`-Q config`), and the quantization error of the next pulse
  edge, the pulse's time base, and whether UTC parameters are available (`-Q fix`).  It does not measure the pulse
  itself; use `ppstest` (from the `pps-tools` package) for that.
* Checks that the U-Blox GPS is set up for timing and has a good time (`--check_timing`): the receiver's settings against
  `gpsctl.conf`, a valid fix and time, the time accuracy, and the time pulse's time base.
* Configures the U-Blox GPS for maximum timing pulse accuracy (useful for building a stratum 1 NTP server
based on the GPS' notion of time).
* Disables NMEA RMC, VTG, GSA, GSV, GLL, GGA messages and enables ZDA (for NTP driver 20 mode 8)
* Saves the U-Blox GPS configuration to on-module battery-backed RAM, and to flash, EEPROM and SPI flash if the module has them.
* Resets the U-Blox GPS, or restores its factory defaults.

## Dependencies
The only dependencies *gpsctl* has (other than the standard C library) is on the JSON library
[cJSON](https://github.com/DaveGamble/cJSON), and [iniparser](https://github.com/philrandal/iniparser). The source for iniparser and cJSON (which have MIT licenses) are incorporated in this project.  

## Is there a Rust version?
Yes: [gpsctl-rs](https://github.com/philrandal/gpsctl-rs) is a Rust port with the same options, configuration
file, output and exit status as this program (it follows release 3.0.0).  It uses only the Rust standard library,
and comes with a `build.sh` that builds a 64-bit Raspberry Pi (aarch64) binary.  This C version remains the reference.

## Why is *gpsctl*'s code so awful?
Mainly because this is the first C program the author has written in over 30 years, but also because the author
has serious deficiencies in aptitude, intelligence, and knowledge (not to mention choices of hobbies).
You can also blame Claude and DeepSeek for making things better or worse, if you want.

## How is *gpsctl* licensed?
*gpsctl* is licensed with the quite permissive MIT license:
> Created: October 18, 2017
> Author: Tom Dilatush <tom@dilatush.com>  
> Github:  
> License: MIT
>
> Copyright 2017 Tom Dilatush
>
> Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
> documentation files (the "Software"), to deal in the Software without restriction, including without limitation
> the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and
> to permit persons to whom the Software is furnished to do so.
>
> The above copyright notice and this permission notice shall be included in all copies or substantial portions of
> the Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO
> THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE A
> AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
> TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
> SOFTWARE.

## A stratum 1 server with chrony and gpsd
`etc/` holds a working set of files for a Raspberry Pi stratum 1 NTP server: a u-blox M8 on `/dev/ttyAMA0` with its
PPS signal on `/dev/pps-gps`, gpsd reading both, and chrony as the time daemon.  They have been run on a Raspberry Pi 5
with Raspberry Pi OS (NetworkManager); other setups may need adjusting.

| file | install to | what it does |
|---|---|---|
| `etc/systemd/system/ublox-init.service` | `/etc/systemd/system/` | runs gpsctl at boot, before chrony and gpsd, with options from `/etc/default/gpsctl`, then checks the timing setup and logs the result (`journalctl -u ublox-init`) |
| `etc/systemd/system/chrony.service.d/wait-for-network.conf` | `/etc/systemd/system/chrony.service.d/` | starts chrony after `network-online.target` |
| `etc/systemd/system/chrony.service.d/cpu.conf` | `/etc/systemd/system/chrony.service.d/` | keeps chrony on CPU 0 |
| `etc/systemd/system/gpsd.service.d/override.conf` | `/etc/systemd/system/gpsd.service.d/` | starts gpsd after chrony, and restarts it whenever chrony restarts |
| `etc/systemd/system/ntp-hw-tune.service` | `/etc/systemd/system/` | sets the CPU governor to `performance`, tries to turn EEE off on `eth0` with `ethtool` (ignored where the driver does not offer that, as on the Pi 5, which needs `dtparam=eee=off` instead: see below) and, on a Pi 5, keeps the RP1's PCIe link out of its L1 low-power state (see below) |
| `etc/udev/rules.d/10-pps-gps.rules` | `/etc/udev/rules.d/` | names the GPIO PPS device `/dev/pps-gps`, which `chrony.conf` reads |
| `etc/chrony/chrony.conf` | `/etc/chrony/chrony.conf` | chrony configuration for the GPS and PPS sources |
| `etc/chrony/chrony.tempcomp` | `/etc/chrony/chrony.tempcomp` | optional temperature-compensation table for the `tempcomp` line in `chrony.conf` (hardware dependent, see below) |
| `etc/gpsctl.conf` | `/etc/gpsctl.conf` | the receiver settings gpsctl applies at boot and checks against (the variants `gpsctl.conf.default`, `.loose` and `.ublox` are alternatives) |
| `etc/default/gpsctl` | `/etc/default/gpsctl` | commented-out examples of the options the units pass to gpsctl (`PARAMS`), to the boot check (`CHECK_PARAMS`) and to gpsfeed (`FEED_PARAMS`); the units' own defaults apply until you uncomment one |
| `etc/default/gpsd` | `/etc/default/gpsd` | gpsd's devices (`/dev/ttyAMA0` and `/dev/pps-gps`) and options |
| `etc/systemd/system/gpsfeed.service` | `/etc/systemd/system/` | optional: runs `gpsfeed` in place of gpsd (see below) |

Boot order is `ublox-init`, then `chrony`, then `gpsd`.  gpsd must start after chrony because it connects to the SOCK
refclock socket that chrony creates, and `PartOf=chrony.service` makes systemd restart gpsd whenever chrony is restarted
so that it reconnects to the new socket.  `After=network-online.target` only waits if a wait-online service is
enabled (`NetworkManager-wait-online` on Raspberry Pi OS, or `systemd-networkd-wait-online`).

**The shipped `gpsctl.conf` turns NMEA off**, which suits `gpsfeed` with `source = ubx`.  gpsd is run read-only, so it
cannot ask for UBX messages itself: to use gpsd, set `enabled = true` under `[NMEA]` before installing.

To install:

    sudo cp etc/systemd/system/*.service /etc/systemd/system/
    sudo cp -r etc/systemd/system/*.service.d /etc/systemd/system/
    sudo cp etc/udev/rules.d/10-pps-gps.rules /etc/udev/rules.d/
    sudo cp etc/chrony/chrony.conf /etc/chrony/chrony.conf
    sudo cp etc/gpsctl.conf /etc/gpsctl.conf
    sudo cp etc/default/gpsctl etc/default/gpsd /etc/default/
    sudo systemctl daemon-reload
    sudo systemctl enable ublox-init ntp-hw-tune
    sudo reboot

`ntp-hw-tune` needs `ethtool` installed.  `etc/default/gpsd` runs gpsd with
`--nowait --badtime --readonly --speed 115200 /dev/ttyAMA0 /dev/pps-gps`; it replaces the file the gpsd package installs.

### How `chrony.conf` is arranged
* Two refclocks: the time that `gpsfeed` or gpsd passes over `/var/run/chrony.clk.ttyAMA0.sock` (`refid GPS`, `noselect`) only
  gives the second; the PPS edge, which chrony reads itself from `/dev/pps-gps` (`refid PPS`, `lock GPS`, `prefer`), gives
  the precision.
* The receiver gives 8 pulses a second (`Locked pulse period = 125000` and `Locked pulse length = 62500` in
  `gpsctl.conf`, `rate 8 dpoll -3` in `chrony.conf`; change them together).  chrony only accepts a pulse if the GPS
  source is good to 0.4 of the pulse interval, hence `precision 1e-2` on that line, and `maxlockage 16` lets a pulse
  pair with a GPS sample up to 2 seconds old.
* The PPS source uses `filter 32 minsamples 8 maxsamples 24`: at `poll 2` the thirty-two pulses of each poll are median
  filtered, chrony waits for eight measurements before its first update, and the regression window is capped at 24.
* Network servers stay in the configuration as a cross-check.  `trust` is deliberately not set on the PPS source:
  with it, chrony excludes the network servers (they show as `^?`) instead of just not combining them (`^-`).
* `local stratum 10` keeps the server answering if neither GPS nor network is available.
* `leapseclist /usr/share/zoneinfo/leap-seconds.list` supplies leap seconds.  `leapsectz right/UTC` is not used
  because chrony rejected that zone on Raspberry Pi OS ("failed leap second check").  The list comes with the
  `tzdata` package, so normal upgrades keep it current.
* `hwtimestamp`, `lock_all` and `sched_priority 10` reduce timing jitter on a lightly loaded machine.

**Temperature compensation is optional, hardware dependent, and probably not worth it.**  `etc/chrony/chrony.tempcomp` maps
the SoC temperature (millidegrees, from `/sys/class/thermal/thermal_zone0/temp`) to the oscillator's frequency in ppm.  It
was measured on one Raspberry Pi 5 only (stress-ng runs on 1, 2 and 3 CPUs to sweep the temperature, logged overnight in
an unheated room with outdoor temperatures of about -2 C) and was not tested on any other board; another board's
oscillator, and even another unit of the same model, will behave differently.  **The author's limited testing has shown no
real benefit**, so the `tempcomp` line in `chrony.conf` is commented out.  There are reasons not to expect much.  That
sensor reads the temperature of the SoC die, not of the crystal next to it, so a CPU load spike (NTP traffic, say) moves
the reading while the crystal lags behind, and the table then applies a correction the oscillator does not need; only a
steady load, or a separate sensor beside the oscillator, avoids that.  And with a PPS source chrony already tracks the
frequency drift itself, so any benefit would mostly be in holdover, when the GPS is lost.  To try it anyway, copy the
table to `/etc/chrony/`, uncomment the line, add `tempcomp` to the `log` line and restart chrony.  Check the sign and
effect by watching the PPS `Frequency` column in `chronyc sourcestats`: with a good table it stays near zero as the
board warms and cools.  For another board, record the frequency at several temperatures and write your own table.

**Kernel command line (optional).**  The author appends `nohz=off cpuidle.off=1` to the end of the single line in
`/boot/firmware/cmdline.txt` and reboots (the file stays one line, so add a space and no newline).  `nohz=off` keeps the
timer tick running while the CPU is idle, and `cpuidle.off=1` stops the CPU entering idle states, both to shorten and
steady the latency of the PPS interrupt.  They cost a little power and heat, which also moves the oscillator's frequency
slightly.  Only tried on a Raspberry Pi 5, and their benefit has not been measured separately.  After the reboot,
`cat /proc/cmdline` should end with `nohz=off cpuidle.off=1`.

**Energy Efficient Ethernet on a Raspberry Pi 5 (optional).**  EEE lets the Ethernet link drop into a low-power state, which
can add latency to packets, so a time server is better without it.  The Pi 5's driver does not offer EEE control through
`ethtool` (`ethtool --show-eee eth0` says "EEE status: not supported"), so the `ethtool` line in `ntp-hw-tune.service`
does nothing there; it stays for boards whose driver supports it.  Raspberry Pi's overlay documentation lists an `eee`
parameter for the Pi 4 and Pi 5 (default on): add `dtparam=eee=off` to `/boot/firmware/config.txt` and reboot.  Newer
kernels may add `ethtool` support for the Pi 5.

**PPS input on a 64-bit Raspberry Pi.**  The receiver's time pulse (TIMEPULSE) output goes to GPIO 18 (pin 12 on the header),
and the kernel's `pps-gpio` driver turns it into a `/dev/ppsN` device (usually `/dev/pps0`, but the number
is not fixed), which chrony reads as `/dev/pps-gps`.  Put the overlay in
`/boot/firmware/config.txt` and reboot.  Model filters keep one entry per board, so the same SD card can move between
the 64-bit boards:

    # Raspberry Pi 5: the RP1-specific PPS overlay
    [pi5]
    dtoverlay=pps-rp1,pin=18

    # Pi Zero 2 W, Pi 3 and Pi 4 (including the 400 and the compute modules): the generic overlay
    [pi02]
    dtoverlay=pps-gpio,gpiopin=18
    [pi3]
    dtoverlay=pps-gpio,gpiopin=18
    [pi4]
    dtoverlay=pps-gpio,gpiopin=18

    # Back to the settings that apply to all hardware
    [all]

18 is the default pin for both overlays.  `pps-rp1` adds a Schmitt trigger input (`schmitt-trigger`), pull resistor flags
and an optional echo output (`echo`, `echo-pin`, `echo-ms`) that re-emits each pulse, handy for measuring the delay with
an oscilloscope.  Check with `sudo ppstest /dev/pps-gps` (from the `pps-tools` package): it should show one assert per
second.  The filters and parameter names come from Raspberry Pi's documentation (the `config.txt` page and
`/boot/firmware/overlays/README` on the Pi); only `pps-rp1,pin=18` has been run by the author, so the `pps-gpio` entries
are untested.

**Systematic PPS delay on a Raspberry Pi 5.**  The kernel timestamps each PPS edge a few microseconds after it reaches the
pin, mostly because the RP1 chip sleeps between pulses.  chrony cannot see this: its offsets are relative to the stamped
edges, so a constant delay never shows up, and it is small beside network jitter.  [Measuring systematic PPS bias on the
Raspberry Pi 5](https://satpulse.net/2026/09/06/measuring-systematic-pps-bias-on-the-raspberry-pi-5.html) measures it
(about 11.7 µs, or about 6.2 µs with the RP1's L1 power state disabled), describes how to disable that state and how to
compensate with the `offset` option on the chrony `refclock PPS` line, and provides the `ppsbias` tool for measuring it
in software.  `ntp-hw-tune.service` writes 0 to the RP1's `l1_aspm` file at boot, so the link stays awake (a small increase
in power use); a board without that device is left alone.  On the author's board that took `ppsbias` from about 8.5 µs to
about 3.0 to 3.2 µs, while chrony's own statistics showed no difference in jitter, as expected, since chrony cannot see a
constant delay.  An `offset` is not part of the shipped files, because the delay depends on the board, kernel and load.

**Temperature and the fan on a Raspberry Pi 5 (optional).**  The oscillator's frequency follows the board temperature: on the
author's board it rose about 0.115 ppm per °C between 45 and 50 °C, and chrony's offsets were largest just after the
temperature moved.  The default fan curve starts the fan at 50 °C (`fan_temp0` 50000) and stops it about 5 °C lower
(`fan_temp0_hyst` 5000), so an idle server's temperature swings by about 4 °C over and over.  A steady temperature suits a
time server better than a low one.  One way to get it is to raise the first threshold above where the board settles,
so the fan stays off in normal use and remains as a safety net, for example:

    [pi5]
    dtparam=fan_temp0=65000

Watch the temperature (`/sys/class/thermal/thermal_zone0/temp`, in millidegrees) to check that it settles below the
threshold.  If it does not, the alternative is a fan that runs all the time at low speed, for example
`dtparam=fan_temp0=35000` with `dtparam=fan_temp0_speed=75`.  The fan parameters are in the base `dtparam` section of
`/boot/firmware/overlays/README`.  The fan settings have not been tested.

A healthy `chronyc sources` shows the PPS source selected (`#*`) with an offset of a few hundred nanoseconds or
less, and the network servers as `^-`.

### gpsfeed: feeding chrony without gpsd
`gpsfeed` is an optional, experimental program that does gpsd's one job in this setup: it tells chrony which second each
PPS pulse belongs to.  It reads the receiver's time messages and writes a sample to the same chrony SOCK refclock socket
that gpsd uses, so gpsd can be left out.  chrony still reads the PPS signal itself, and `chrony.conf` does not change
(keep the `refclock SOCK ... refid GPS ... noselect` line and the PPS line with `lock GPS`).  It reads `/etc/gpsctl.conf`
and, apart from the port, uses a new section:

    [gpsfeed]
    # must match the path in chrony.conf's "refclock SOCK" line (this is the default)
    socket = /var/run/chrony.clk.ttyAMA0.sock
    # nmea (default): time from NMEA ZDA, or RMC if no ZDA arrives for 3 s; both need a valid fix (RMC status A).
    # ubx: time and fix from UBX-NAV-PVT, which gpsfeed asks the receiver to send once a second, so every NMEA
    # sentence can be off
    source = ubx
    # send the leap-second indicator (UBX-NAV-TIMELS, polled every 30 s)
    leap = yes
    # a pseudo-terminal for gpsctl -Q while gpsfeed runs (see "Querying the receiver while gpsfeed runs" below)
    query port = /run/gpsfeed.tty
    # who may use it (default: the group of the receiver's own port)
    #query group = dialout

* The sample is the arrival time and the difference between it and the receiver's UTC time.  chrony only needs the second
  to be right (within half a second), so the few-millisecond jitter of a serial read does not matter, but the delay does
  show up in the `GPS` line of `chronyc sources`; on the author's Pi 5 it is about 45 ms with either source, against the
  41.5 ms `offset` that was set for gpsd, so the `GPS` line reads about +4 ms.  The `offset` option can be changed to match.
* With `-a`, gpsfeed listens at `-B` first and, if no valid NMEA sentence or UBX frame comes through, at the other
  standard rates between `autobaud minimum` and `autobaud maximum` in `[gpsctl]` (the keys gpsctl uses), highest first,
  1.5 s each.  It listens: a request sent at a wrong rate causes frame errors, and after about 100 the receiver switches
  its UART receiver off for minutes.  The one exception is at the start with `source = ubx`, when the receiver may have
  NMEA off and say nothing until asked: one read-only poll is sent at the first rate.  The search also runs when bytes
  keep arriving but none of it has been valid for 10 s (a receiver that was reset comes back at 9600), at most once a
  minute.  Valid messages without a fix are not a rate problem and start no search.  gpsfeed then follows the receiver
  to the rate it found and does not set it back: that is `ublox-init`'s job at the next boot.  Without `-a`, garbled
  data is reported once ("wrong baud rate? (see -a)"), and its own requests (the leap poll, the NAV-PVT request) are not
  sent while the data is garbled.
* With `source = ubx`, gpsfeed leaves the receiver's NAV-PVT setting as it found it.  Before it enables NAV-PVT it asks the
  receiver for the message's rate on the port it uses (UART1; USB for a `ttyACM` device), and on a clean exit (SIGTERM or
  SIGINT, so `systemctl stop gpsfeed`) it puts the rate back: off if it was off, the old rate if it was on at another
  rate, nothing if it was already once a second.  If the receiver does not answer the question, gpsfeed enables NAV-PVT
  anyway and leaves it on at exit.  The setting is only held in the receiver's RAM, but a `gpsctl --save_config` run while
  gpsfeed was running would otherwise have saved it.  After `kill -9`, a crash or a lost port nothing is put back (a
  receiver reset clears it).  `-v` says what it found and what it did.
* Nothing is sent without a valid fix.  If no sample has been sent for 10 s, it says so once (for example when RMC
  has been turned off in `gpsctl.conf`; ZDA is optional).  If the port hangs up it is reopened every 2 s.  If chrony is restarted it
  reports that sending failed, once, and carries on when the socket is back.
* `-v` prints each sample, `-vv` also the leap data from the receiver and bad checksums.  `-B` is the baud rate (a standard one; anything else is refused) (default:
  `baud rate` in `gpsctl.conf`, else 115200), `-a` finds the receiver's rate (see the next point; the unit uses `-a`), `-c` another config file (default `$GPSCTL_CONF`, else `/etc/gpsctl.conf`), `--validate[=file]` checks the config file as gpsfeed reads it (its own `[gpsfeed]` entries and the few `[gpsctl]` ones it uses, with typos, repeats and bad values anywhere in the file) and exits without touching the receiver (see `gpsctl --validate`), `-s` another socket,
  `-q` the query port (below), `-V` prints the version and build details (the same four lines as `gpsctl -V`) and `-h` or `--help` lists the options;
  every option also has a long form (`--baud`, `--config`, `--query-port`, `--socket`, `--verbose`, `--version`, `--help`).
* It must run as root: chrony's socket is `root:root` with mode 0755.
* Run by hand on a Raspberry Pi 5 with a u-blox M8Q (NMEA source, then UBX source): chrony kept the PPS source selected
  (`#*`) with the `GPS` source reachable, restarting chrony for a few seconds was recovered, and the receiver answered the
  leap query (18 s, no leap second pending), and the query port below answered all five `gpsctl -Q` queries.  Not yet run: the
  systemd unit, a long run, a leap second, unplugging a real port, and RMC as the time source on a real receiver.
* The sample's leap field is 1 (insert) or 2 (delete) only when the receiver says a leap second is due within 24 hours;
  chrony may ignore it from a `noselect` source, and `leapseclist` in `chrony.conf` still applies either way.

To use it instead of gpsd (`gpsfeed.service` stops gpsd when it starts):

        gcc -Wall -o gpsfeed gpsfeed.c sl_general.c sl_serial.c sl_return.c sl_buffer.c sl_bits.c sl_options.c cJSON.c ublox.c iniparser.c dictionary.c
    sudo cp gpsfeed /usr/local/bin/
    sudo cp etc/systemd/system/gpsfeed.service /etc/systemd/system/
    sudo systemctl daemon-reload
    sudo systemctl disable --now gpsd.socket gpsd
    sudo systemctl enable --now gpsfeed

(`./build.sh` builds `gpsfeed` too.)

`ublox-init` still runs first and configures the receiver as before.  To go back, `sudo systemctl disable --now gpsfeed`
and re-enable `gpsd` (and `gpsd.socket`).

#### Querying the receiver while gpsfeed runs
gpsfeed holds the receiver's serial port, so `gpsctl` cannot open it while gpsfeed runs (it refuses, naming the process).
With `query port = /run/gpsfeed.tty` in `[gpsfeed]` (or `gpsfeed -q /run/gpsfeed.tty`), gpsfeed also makes a pseudo-terminal
there, and `gpsctl -Q` uses it:

    gpsctl -Q fix           # the five query types all work: fix, satellites, hardware, config, version
    gpsctl -vv -Q config    # -vv says "Using gpsfeed's query port ..."

* When no `-p` is given and the query port exists and can be opened, `gpsctl` uses it and never touches the receiver's own port:
  `-Q`, `-e` (echo, which only reads) and `--check_timing` go through it; the baud options (`-a -b -B -M -X -s`) are ignored with a warning when a query goes
  with them (alone they are refused); and everything that would change the receiver (`-n --save_config
  --reset --factory_reset --configure_for_timing --satellites`) is refused, with a message that says to stop gpsfeed
  (`sudo systemctl stop gpsfeed`) or to give `-p /dev/ttyAMA0`.  An explicit `-p` goes to that port as always, so `ublox-init` at boot,
  before gpsfeed has started and before its port exists, is unchanged.  If the query port cannot be opened (a stale link left by a
  crash, or no permission), gpsctl says so on stderr and uses the receiver's own port.
* gpsfeed sets `TIOCEXCL` on the receiver's port, so another program run as an ordinary user that opens it gets "Device or resource busy"
  (as with gpsd); gpsctl's own check for another process holding the port can only see other users' processes when run as root.
* Only read-only requests get through: UBX polls (NAV, MON, TIM and CFG requests, which change nothing).  Anything else
  (a setting, a save, a reset, a baud rate change) is refused with a NAK, so `gpsctl -p /run/gpsfeed.tty --save_config` says
  `Received a NAK (gpsfeed query port: only polls are allowed (refused 06-09))`.  Bytes that are not a valid UBX message are dropped.
  `gpsctl --reset`, `--factory_reset` and the restart after a GNSS change listen for 0.2 s after sending, so that a refusal is
  reported: a real receiver never acknowledges a reset, and the 0.2 s is added to those commands.
* The port is `root:` the group of the receiver's own port (so whoever can use `/dev/ttyAMA0` can query), mode 0660;
  `query group` in `[gpsfeed]` names another group.  gpsctl only accepts a query port that is a pty owned by root.
* While nobody has the port open gpsfeed ignores it, and it keeps feeding chrony during a query. Queries are not
  answered while the receiver's port is down or garbled (gpsctl times out). Only one gpsctl uses the port at a time:
  another waits up to 5 s for its turn, then gives up with a "still in use" error. A `gpsctl -e` with no time limit
  holds the port until it is stopped, so queries (and a status page that makes them) fail meanwhile. Tried on a
  Raspberry Pi 5 with an M8Q: all five queries, a refused `--save_config`, and `chronyc tracking` stayed at PPS with
  sub-microsecond offsets.

### A web status page

[gpsstatus](https://github.com/philrandal/gpsstatus) is a separate project: a small web page showing whether a
chrony, gpsfeed and gpsctl time server is healthy, with graphs and a sky view. It reads the receiver through
gpsfeed's query port.

### Keeping the CPU temperature steady (ntpheat, optional)

The frequency of the Pi's crystal changes with its temperature.  `ntpheat.py` does just enough busy work to hold the CPU
at a set temperature, so that it moves less.  A controller adjusts the share of the time its workers are busy, once a
second.  It is adapted from `contrib/ntpheat` in [NTPsec](https://github.com/ntpsec/ntpsec)
(BSD 2-Clause).  It needs `python3`, and nothing else here depends on it.

    sudo install -m 755 usr/local/bin/ntpheat.py /usr/local/bin/
    sudo cp etc/systemd/system/ntpheat.service /etc/systemd/system/
    sudo systemctl daemon-reload
    sudo systemctl enable --now ntpheat

* The unit holds 57 °C (`-t 57`).  Choose a temperature a few degrees above what your Pi settles at without it: it can
  only add heat, so below that it does nothing.  Check with `cat /sys/class/thermal/thermal_zone0/temp` (thousandths of
  a degree), then change `-t` with `sudo systemctl edit --full ntpheat`.
* It runs 3 workers on CPUs 1 to 3 at the lowest priority (`-c`, `--cpus`), leaving CPU 0 to chrony, which
  `chrony.service.d/cpu.conf` pins there.
* Every 10 minutes (`--log`) it logs the temperature and the share of time busy: `journalctl -u ntpheat`.  A share near
  0% or 100% means the temperature is out of its reach.  `ntpheat.py --monitor` logs the temperature without heating.
* It costs power and runs the Pi warmer.
* Measured on the author's Pi 5 (idle 48 °C): holding a temperature, with an earlier on/off version, took PPS jitter
  from about 400 ns to about 285 ns.  Later, with 4 pulses a second, this controller gave about 90 ns against the on/off
  version's 160 ns, holding the temperature equally steadily.  Your case, cooling and room will give different figures.

## Usage

    Options for gpsctl:

    -V, --version               display the version of this program
    -U, --usage                 display a short description of this program's usage
    -?, --help                  display this help message
    -v, --verbose               get verbose messages (may repeat up to 2 times)
    -q, --quiet                 suppress normal output
    -c, --config <file>         configuration file (default $GPSCTL_CONF, else /etc/gpsctl.conf)
    -p, --port <device>         specify the port device (default is '/dev/serial0')
    -j, --json                  select JSON query output (may repeat up to 3 times)
        --shared_port           allow use of a serial port that another process has open
    -a, --autobaud[=method]     infer baud rate using ascii, nmea, ubx data (default is ubx)
    -b, --baud <baud rate>      specify different host baud rate; any standard rate is allowed
    -M, --minbaud <baud rate>   specify minimum baud rate for autobaud (default is '9600', or "autobaud minimum" in gpsctl.conf); any standard rate is allowed
    -X, --maxbaud <baud rate>   specify maximum baud rate for autobaud (default is '921600', or "autobaud maximum" in gpsctl.conf); any standard rate is allowed
    -s, --sync[=method]         synchronize using ascii, nmea, ubx data (default is ubx)
    -B, --newbaud <baud rate>   change the U-Blox and host baud rates to the specified standard rate, from the rate given by -b or found by -a (with -a, that rate is also tried first); overrides "baud rate" in gpsctl.conf, which only --configure_for_timing applies
    -n, --nmea <yes/no>         configure whether the GPS sends NMEA data to the serial port (see "Yes or no values" below)
    -Q, --query <query type>    query the GPS for info (see "Query types" below)
        --satellites            configure the GPS Satellites only
        --configure_for_timing  configure the GPS for maximum timing precision
        --check_timing          check that the GPS matches the timing settings in gpsctl.conf and has a valid, accurate time; exits with an error if not
        --validate[=file]       check a configuration file (--validate=<file>, or the one gpsctl would read) without using the receiver; exits with an error if it has errors
        --save_config           save the GPS configuration to battery-backed RAM, and to flash, EEPROM and SPI flash if the module has them
        --reset                 reset the GPS
        --factory_reset=yes     restore the GPS to its factory defaults, erasing its saved configuration; the GPS goes back to 9600 baud
    -e, --echo[=seconds]        echo human-readable GPS data to stdout for the given time (0 or unspecified means forever)

    Arguments in <angle brackets> are required; they MUST be supplied.
    Arguments in [square brackets] are optional; they may be omitted.

    Additional information:

    Query types:
      fix         returns position, altitude, time and time pulse information
      version     returns hardware and software version of the GPS
      config      returns GPS configuration information
      satellites  returns currently visible satellite information from the GPS
      hardware    returns antenna, interference (jamming), noise and gain information from the GPS

    Yes or no values:
      yes         indicated by an initial character of 'y', 'Y', 't', 'T', or '1', or by 'on'
      no          indicated by anything else

    Examples:
      gpsctl --port=/dev/serial1 --baud 9600 --echo=5
        Selects the serial port "/dev/serial1", sets the host serial port baud rate to 9600, and
        echoes any received characters (presumably NMEA data) to stdout.
      gpsctl -p /dev/serial1 -b 9600 -e=5
        Exactly the same as the preceding example, using short options.

    Environment:
      GPSCTL_CONF=file  the configuration file, if -c is not given
      GPSCTL_TRACE=1  prints every byte sent to and received from the serial port, with times, to stderr
                      (for finding out what really happens on the port; unset or 0 turns it off)

### Autobaud
With `-a`, *gpsctl* works out the receiver's baud rate by trying the standard rates from the maximum down to the
minimum (921600 down to 9600 unless told otherwise).  Each rate costs about 1.5 seconds when the receiver is sending
NMEA, and more when it is not, so narrowing the range or saying where to look first saves time at every start-up:
* `baud rate = 115200` in the `[gpsctl]` section of `gpsctl.conf` says where the receiver belongs.  With `-a` that rate
  is tried first, with a single UBX poll, so a receiver that is already there is found at once, whether or not it is
  sending NMEA.  The usual boot-time `-a` finds a receiver at 115200 in well under a second.
  `--configure_for_timing` then moves the receiver to that rate (nothing is sent if it is already there); `gpsfeed` and
  the other programs only look.  `0`, or no line, means no preference: nothing is changed and `-a` starts from the top of
  the range.  `-B <rate>` on the command line overrides the file and, unlike the file, changes the
  receiver on every run, not only with `--configure_for_timing`.  It is applied before the other options, starting from
  wherever the receiver is now (the rate `-b` gives, or the one `-a` finds, so use `-a` unless you are sure), and nothing
  is sent if the receiver is already at that rate.  The change is not saved in the receiver by itself (add
  `--save_config`): after a reset or power loss it goes back to its saved rate.
  The shipped `ublox-init.service`, `etc/default/gpsctl` and `gpsfeed.service` no longer pass `-B 115200`, so an
  `/etc/gpsctl.conf` from an earlier version needs the `baud rate = 115200` line (or put `-B 115200` back in `PARAMS`,
  `CHECK_PARAMS` and `FEED_PARAMS`).  If it is not there, the rest of the range is tried as normal (the receiver is still
  changed to that rate afterwards); a miss costs one poll timeout, about 1.2 seconds, and sends the receiver only
  one short message at the wrong rate.
* `-M, --minbaud` and `-X, --maxbaud` set the lowest and highest rate tried.  The defaults can be set in the
  `[gpsctl]` section of `gpsctl.conf` as `autobaud minimum` and `autobaud maximum`; the command line overrides the file.
  A minimum above the maximum is an error.  A `baud rate` or `-B` rate outside the range is still tried first.

### Checking the timing setup
`gpsctl -a --check_timing` asks whether the receiver is set up for timing and has a good time, and prints
one line per check.  For example:

    PASS  Navigation engine: matches the configuration
    PASS  Time pulse settings: matches the configuration
    PASS  NMEA output: matches the configuration (RMC, ZDA on, the rest off)
    PASS  Satellites: matches the configuration (GPS, Galileo, GLONASS on, the rest off)
    PASS  Hardware: antenna OK (power on), jamming OK, noise 85, AGC 52.3%
    PASS  Fix: valid, 3D, 13 satellites used
    PASS  Time: valid and resolved
    PASS  Time accuracy: 8 ns (limit 1000 ns)
    PASS  Time pulse: UTC time base, UTC parameters available, next edge quantization error -8.415 ns
    Timing check: 9 passed, 0 failed, 0 skipped

* The first four compare the receiver with the settings in `gpsctl.conf`, the ones `--configure_for_timing` would
  apply: the navigation engine (dynamic model, fix mode, elevation, DoP and accuracy masks, C/No thresholds, the minimum satellite C/No if one
  is set, UTC standard), the time pulse (delays, periods and lengths, and its fixed settings: enabled, locked to GNSS, aligned to the
  top of the second, rising edge, UTC time grid), whether NMEA output is on and which sentences are selected, and which satellite
  systems are on, with the channel limits of those that are.  A difference is described
  (`dynamic model is Portable, the configuration says Stationary`); after three in one line, the rest are only counted.
  The fixed altitude is not compared (it only matters for 2D fixes).
* **Hardware** asks the receiver for UBX-MON-HW (also `-Q hardware`) and fails if the antenna supervisor reports a
  short or open circuit, or the interference monitor reports a warning or critical state.  A receiver without an
  antenna supervisor reports the antenna as unknown, and one with the interference monitor off reports "unknown or
  monitoring off"; neither is a failure.  The noise level and the gain (AGC) are shown but not judged.  `SKIP` if the
  receiver does not answer.
* The last four look at the receiver now: a valid fix, a valid and fully resolved time, a time accuracy of at most
  1000 ns (a receiver that has locked reports tens of nanoseconds), and the time pulse's time base being UTC with UTC
  parameters available (from `-Q fix`'s time pulse line; `SKIP` if the receiver does not answer).
* Any `FAIL` makes gpsctl exit with an error (`timing check failed: 1 of 9 checks failed`), so scripts can test it.
  A `SKIP` is not a failure.  The output is plain text; `-j` does not change it.
* Run it after `--configure_for_timing` (options run in a fixed order, so
  `gpsctl -a --configure_for_timing --check_timing` does both).  Right after a cold start the receiver may
  have no fix yet, so the live checks can fail until it has one.
* `ublox-init.service` runs it after configuring, with the options in `CHECK_PARAMS` (`/etc/default/gpsctl`), and the
  result is in the journal (`journalctl -u ublox-init`).  A failed check never stops chrony or gpsd from starting.
  Set `CHECK_PARAMS=` to switch it off.

### Looking at what happened at boot
`journalctl -u ublox-init -b` shows this boot's run of `ublox-init.service`: the version, whether the receiver was found
at once (`Synchronized on 115200 baud`) or after a search, the change of rate, and the timing check.
* A receiver that is already at the `baud rate` in `gpsctl.conf` is found with one poll.  A receiver at another rate (after
  `--factory_reset=yes` or a reset, or because you changed it) logs `No answer at 115200 baud; trying the other rates...`,
  listens at each rate in turn, and then moves the receiver to `baud rate`.  That has taken 14 to 24 seconds on the
  author's Pi 5.  Twice it took about a minute.  In the one of those where the receiver's NMEA was
  captured it carried `More than 100 frame errors, UART RX was disabled`: the receiver's serial input had been switched
  off, and it answers no poll until it comes back (it did, by itself, both times).  What caused the frame errors is
  not known.
* After `--factory_reset=yes` the receiver is at 9600 baud with its factory settings and nothing saved.  It can keep
  sending at the old rate for a few seconds before it changes; `gpsctl` asks again.  The next boot's `ublox-init`, or
  `gpsctl -a --configure_for_timing`, puts the receiver back as `gpsctl.conf` says.
* Straight after a reset the `Time pulse` check has been seen to `SKIP` (the receiver did not answer UBX-TIM-TP) for
  a minute or more, with the `Hardware` line saying `antenna initializing`.  A skip is not a failure.
* To see every byte, with times, add the line `GPSCTL_TRACE=1` to `/etc/default/gpsctl` and reboot (or stop `gpsfeed`
  and `gpsd` and run `systemctl restart ublox-init`).  A search at wrong rates logs thousands of lines, so save them with
  `journalctl -u ublox-init -b > ublox-init.txt`.  Remove the line afterwards.

## Examples
To autodetect the current baud rate, set the pi and u-blox module to 115200 baud, configure stationary mode, Galileo satellites, and NMEA ZDA output only, and to see what it's doing

     gpsctl -a --configure_for_timing -vv

To autodetect the current baud rate and configure satellites only

     gpsctl -a --satellites

To view the current u-blox config

     gpsctl -a -Q config

 ## New in version 0.7 and later

 At long last, the file /etc/gpsctl.conf is parsed for configuration options.

 The file is the one named by `-c` (`--config`), else by the environment variable `GPSCTL_CONF`, else `/etc/gpsctl.conf`. A file named with `-c` must be readable; otherwise a missing file leaves gpsctl on its defaults (gpsfeed needs one).

 A line that is neither `[section]` nor `name = value` stops both gpsctl and gpsfeed, which print the line and exit. That includes a comment after a section header (`[GPS] ; satellites`); a comment after a value is fine.

 The [gpsctl] section is used to determine which serial port gpsctl uses.

 The other sections are honoured by --satellites and --configure_for_timing, and override the defaults if present.

 Without the gpsctl.conf file the program's behaviour will be the same as with version 0.6.

 Numbers must be written as numbers and nothing else: a value that isn't entirely a number, or is outside the range its
 field allows, is reported on stderr and the default is used.  Anything else on the line (units, remarks) goes in a
 comment, which starts with ';' or '#' and runs to the end of the line, e.g. `Antenna cable delay = 56 ; nanoseconds`.
 (A value can therefore not contain ';' or '#'.)

 `gpsctl --validate` (or `--validate=<file>`, or `-c`, for another file) checks the file without touching the receiver, so it can be run
 anywhere, before or after editing it.  It reports, with the line number:
 * sections and entries that gpsctl does not read, which are otherwise ignored without a word (`[Galilei]` for `[Galileo]`,
   `Minimun elevation`), with the nearest real name.  A section whose name is nothing like a real one is matched by
   the entries in it, if more than half of them belong to one section;
 * entries that are given twice (only the last one counts);
 * values that are not what the entry takes (not a number, out of range, not yes/no, not a known name), using the same checks
   that a real run makes;
 * settings that contradict each other or could never work (minimum channels above maximum, no satellite system enabled,
   a pulse longer than its period, `gpsfeed` taking its time from NMEA while NMEA or RMC is off, ...);
 * entries that are missing, which is only a warning, as the default is used.  The `[gpsfeed]` section is not asked for, as
   gpsctl does not use it (some systems never run gpsfeed), but what is there is checked.  `gpsfeed --validate` asks for it instead.

 It exits with 1 if there are errors (warnings alone give 0) and 0 otherwise.  A finding marked `fatal:` means the program would stop or refuse to run; `error:` means something is wrong but it carries on, and the line says what it does instead.  It cannot be combined with other options, except `-c`.

 Note: Either BeiDou or Glonass can be configured, but not both at the same time as GPS or Galileo.  If neither GPS nor Galileo are enabled, you can enable both BeiDou and Glonass.  If you try with GPS or Galileo enabled, the [gpsctl] option "prefer beidou to glonass if both enabled" (default: no) will override one of them.


 An example which configures for Galileo satellites:

    #
    # example gpsctl.conf which enables Galileo
    #   C/No threshold reduced to 20 from the original gpsctl's 40
    #   This gets a fix on 14 satellites in my home testing with an indoor GPS antenna 
    #
    [gpsctl]
    port = /dev/ttyAMA0
    # sync method: ascii = 1, nmea = 2, ubx = 3 (write the number or the name)
    sync method = ubx
    verbosity = 0
    # the rate the receiver belongs at: --configure_for_timing moves it there, -a tries it first (0 or no line: leave it alone)
    baud rate = 115200
    # the range of baud rates that -a (autobaud) tries; -M and -X on the command line override these
    autobaud minimum = 9600
    autobaud maximum = 921600
    # Only one of Beidou and GLONASS can be used at the same time
    # so rather than error out trying to enable both
    # choose which one to use
    prefer beidou to glonass if both enabled = no

    [NMEA]
    # enabled = true / false
    enabled = true
    # version = 2.1 / 2.3 / 4.0 / 4.1 / 4.11
    version = 4.1
    GGA = off
    GLL = off
    GSA = off
    GSV = off
    RMC = on
    VTG = off
    GRS = off
    GST = off
    ZDA = on

    [GPS]
    enabled = yes
    minimum channels=8
    maximum channels=16

    [SBAS]
    enabled = no
    minimum channels=1
    maximum channels=3

    [Galileo]
    enabled = yes
    minimum channels=4
    maximum channels=8

    [Beidou]
    enabled = no
    minimum channels=8
    maximum channels=16

    [IMES]
    enabled = no
    minimum channels=0
    maximum channels=8

    [QZSS]
    enabled = no
    minimum channels=0
    maximum channels=3

    [GLONASS]
    enabled = yes
    minimum channels=8
    maximum channels=14

    [Navigation Engine]
    # Dynamic model: Portable = 0, Stationary = 2, Pedestrian = 3, Automotive = 4, Sea = 5, Air1G = 6, Air2G = 7, Air4G = 8, Watch = 9, Bike = 10
    # (write the number or the name, in any case: 2, Stationary or stationary)
    Dynamic model =                Stationary
    # Fix mode: 2D only = 1, 3D only = 2, auto 2D/3D = 3
    # (write the number or the name, in any case)
    Fix mode =                     3D only
    Fixed altitude (2D) =          0.00 ; meters
    Fixed altitude variance (2D) = 0.0000 ; meters^2
    Minimum elevation =            20 ; degrees
    Position DoP mask =            10.0
    Time DoP mask =                10.0
    Position accuracy mask =       40 ; meters
    Time accuracy mask =           40 ; meters
    Static hold threshold =        0 ; cm/s
    Dynamic GNSS timeout =         60 ; seconds
    Threshold above C/No =         8 ; satellites
    C/No threshold =               20 ; dBHz
    # Minimum satellite C/No: a satellite weaker than this is not used (UBX-CFG-NAVX5 minCNO).  This is not the same as
    # "C/No threshold" above, which works on the whole solution.  0 leaves the receiver's own value alone (about 6 dBHz).
    # 25 drops weak, low satellites that add little; lower it (20, or 0) if the antenna has a poor view of the sky.
    Minimum satellite C/No =       25 ; dBHz
    Static hold max distance =     0 ; meters
    # UTC standard: Auto = 0, USNO = 3, GLONASS = 6, BeiDou = 7 (write the number or the name, in any case)
    # u-blox documents only those four for the u-blox 8 (protocol 15 to 23; BeiDou needs protocol 16 or later).  The
    # numbers EU = 5, NPLI = 8 and NICT = 9 are accepted too, but belong to newer receivers and an M8 may ignore them.
    UTC standard =                 USNO

    [Time Pulse]
    # the nanoseconds / microseconds after the numbers are just reminders, they don't mean anything to the config parser
    Antenna cable delay = 56 ; nanoseconds
    RF group delay = 20 ; ns
    Unlocked pulse period = 1000000 ; microseconds
    Unlocked pulse length = 0
    Locked pulse period = 1000000 ; microseconds
    Locked pulse length = 500000 ; microseconds
    User configurable delay = 0

## Version numbers
From release 2.1.0, *gpsctl* uses [semantic versioning](https://semver.org/), `MAJOR.MINOR.PATCH`: the major number
changes when options, configuration settings, output or exit status change in a way that could break existing use, the
minor number when something is added in a compatible way (a new option or setting, say), and the patch number for bug
fixes only.  Earlier releases (up to 2.00) used two-part numbers; 2.00 corresponds to 2.0.0.  The Rust port
([gpsctl-rs](https://github.com/philrandal/gpsctl-rs)) uses the same number as the C release it matches.

`gpsctl -V` (or `--version`) also says when and for what the program was built, which helps when reporting a problem:

    gpsctl version 3.1.7
    built 2026-12-15 08:31:01 UTC
    architecture aarch64, 64-bit, little-endian
    compiler gcc 14.2.0    

The build time is in UTC; `build.sh` and the CMake build take it from `SOURCE_DATE_EPOCH` when that is set, so a packaged
build is reproducible.  A plain `gcc` build, with no build system to supply a time, shows `unknown` (and can be given one
with `-DGPSCTL_BUILD_DATE='"yyyy-mm-dd hh:mm:ss UTC"'`).

## Why did you fork it, Phil?

It all started when I decided to build a [Raspberry Pi Stratum 1 NTP server](http://www.philrandal.co.uk/blog/archives/2019/04/entry_213.html).

I found Tom Dilatush's original gpsctl when looking for something to configure my Raspberry Pi plus u-blox GPS to receive Galileo
satellite output.  And then I tinkered a bit, tweaking settings, recompiling, tweaking again, and so on.

Hence the idea to use a configuration file to drive it.

Enjoy.

## In Memoriam

Tom Dilatush (aka slightlyloony on here, slightlyloony1 on Twitter), sadly passed away on February 14th, 2024, from Amyotrophic lateral sclerosis (ALS), also known as motor neurone disease (MND).

If you find this program useful, please consider donating to your local ALS / MND charity.
