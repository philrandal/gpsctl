# What's new since v1.22 (up to 3.1.7)

This covers everything after v1.22 (2026-10-27): releases 1.23 to 3.1.7 (2026-12-31). The Changelog has the full detail.

## New in 3.1.7
- **`--check_timing` checks the satellite systems:** which are on, and their channel limits, against `gpsctl.conf`.

## New in 3.1.6
- **8 time pulses a second.** The example `chrony.conf` and `gpsctl.conf` go together: install both or neither. On a Pi 5 this gave about 90 ns of PPS jitter against about 155 ns at 4 a second.
- **`--check_timing` notices NMEA output being off**, and fails if that contradicts `[NMEA] enabled`. It used to report the selected sentences as on.

## New in 3.1.5
- **`gpsctl -e` asks the receiver whether NMEA output is on** and says when it is off. 3.1.4 went by `gpsctl.conf`, which may have changed since the receiver was set up.
- **`ntpheat.py` is rewritten** around a PI controller with a steady duty cycle, giving less PPS jitter in testing. It logs every 10 minutes, and `-w` has gone.

## New in 3.1.4
- **Before you upgrade**
  - **4 time pulses a second.** The example `chrony.conf` and `gpsctl.conf` now go together: install both or neither.
  - **The example `gpsctl.conf` turns NMEA off**, for gpsfeed with `source = ubx`. **gpsd users must set `enabled = true` under `[NMEA]`**, as the gpsd setup is read-only.
- **gpsfeed starts without a wait when NMEA is off.** With `source = ubx`, `-a` polls the receiver once instead of listening in vain for about 13 seconds.
- **A busy query port is now an error.** A query that cannot get gpsfeed's query port within 5 seconds (during `gpsctl -e`, say) fails instead of reading alongside and garbling both.
- **`gpsctl -e` says when NMEA is turned off** in the configuration.
- **ntpheat (optional).** `ntpheat.py` and its systemd unit hold the CPU temperature steady. It is adapted from NTPsec's `ntpheat`.

## New in 3.1.1 to 3.1.3
- **Errors and warnings go to standard error (3.1.3).** A script that looks for them on standard output needs `2>&1`.
- **PPS is read from `/dev/pps-gps` (3.1.1).** Install `etc/udev/rules.d/10-pps-gps.rules` along with the new `chrony.conf` and `/etc/default/gpsd`, or the device will not exist.
- **Queries through gpsfeed are more reliable.** Queries take turns at the query port (3.1.3), and a different NMEA setting in `gpsctl.conf` no longer causes a NAK there (3.1.2, and with `-p` in 3.1.3).
- **An unknown `-Q` type now lists the valid ones (3.1.1).**

## New in 3.1.0
- **`--validate[=file]` in gpsctl and gpsfeed.** It checks a configuration file without using the receiver.
  - It flags unknown or misspelt sections and entries, and suggests the likely real name.
  - It flags missing and repeated entries, bad values and settings that contradict each other.
  - It exits with 1 if there is an error.
- **`gpsctl -c, --config=file`.** gpsfeed already had it. `-c` wins over `$GPSCTL_CONF`, then `/etc/gpsctl.conf`.
- **Stricter baud rates in gpsfeed.** `-B` must be a standard rate, and a bad one in the configuration is warned about and ignored.

The sections below cover v1.22 to 3.0.0.

## Breaking changes
- **Config numbers must be plain numbers (1.39).** Units or trailing text after a value now give a warning, and the default is used. Put units in `;` comments.
- **`--galileo` is removed (3.0.0).** Use `--satellites`; they did the same thing.
- **An `/etc/gpsctl.conf` from before 2.5.0 needs `baud rate = 115200` (2.5.0).** The units no longer pass `-B 115200`. Without the line, the receiver's rate is left alone and `-a` starts from the top.
- **`-a`/`-s` methods must be spelled in full as `ascii`, `nmea` or `ubx` (2.2.3).** Abbreviations such as `u` no longer work.
- **The gpsfeed settings section is now `[gpsfeed]`, not `[chrony]` (2.5.0).** It was never tagged, so only users of the unreleased code are affected.
- **The `--test` PPS option is gone (1.42).** Use `ppstest /dev/pps0`.
- **Stray command-line words are now an error (2.00).** The check never fired before.

## New features
- **`--check_timing` (2.2.0).** It prints PASS, FAIL or SKIP for each timing check and exits with an error on any FAIL. `ublox-init` runs it at boot and logs the result, and a failed check never stops chrony or gpsd. It has eight checks since 2.4.0.
- **`-Q hardware` (2.4.0).** Shows antenna status, jamming state, noise and AGC. A short or open antenna, or a jamming warning, fails the new "Hardware" check.
- **`-Q fix` shows the time pulse (2.2.0).** It adds the quantization error, time base and UTC availability, in JSON too.
- **Minimum satellite C/No setting (2.4.0).** Satellites weaker than the setting are not used. The default of 0 leaves the receiver alone, and the shipped config sets 25.
- **`baud rate` setting (2.5.0).** `-a` tries it first, `--configure_for_timing` moves the receiver to it, and gpsfeed expects it. `-B` overrides it.
- **Names in `gpsctl.conf` (2.3.0).** `sync method`, `dynamic model`, `fix mode` and `utc standard` accept names as well as numbers.
- **`--factory_reset=yes` (1.41).** Restores factory defaults, follows the receiver to 9600 baud and restarts it.
- **Autobaud improvements:** The first pass only listens (1.42), because wrong-rate polls can disable the receiver's UART. `-X`/`--maxbaud` and the `autobaud minimum`/`maximum` settings bound the search (2.1.0). `-a -B <rate>` probes that rate first (2.2.0).
- **`gpsfeed` (2.5.0).** A separate program that feeds chrony's SOCK refclock instead of gpsd.
  - It takes time from NMEA ZDA, falling back to RMC, or from UBX NAV-PVT.
  - It sends the leap indicator and reopens the port after a hangup.
  - It finds the receiver's rate with `-a` and has a systemd unit.
  - It has not been tried through a real leap second or a real port unplug.
- **gpsfeed query port (3.0.0).** `gpsctl -Q` works while gpsfeed holds the port, through a pty that passes only read-only polls. gpsctl uses it automatically when no `-p` is given.
  - It allows only `-Q`, `-e` (echo, which only reads) and `--check_timing`.
  - It ignores baud options with a warning and refuses anything that changes the receiver.
  - gpsfeed now holds the port exclusively, so non-root programs get "Device or resource busy".
  - With `source = ubx`, gpsfeed puts the receiver's NAV-PVT setting back as it found it when it exits cleanly.
  - gpsfeed shows the reason after a NAK. Reset commands now report a refusal instead of a false success.
- **Other:**
  - `-V` prints build date, architecture and compiler (2.2.2).
  - Warning for receivers newer than an M8 (2.1.0).
  - `GPSCTL_TRACE=1` byte trace (1.42).
  - `--help`, `--version` and `-U` work without a serial port (1.28).
  - gpsctl retries up to three times at boot (1.33).

## Fixes you might notice
- **Correct output:** `-e` no longer shows binary UBX frames between the NMEA lines (3.0.0). NMEA 4.11 is displayed and sent correctly (1.42). Negative `--echo` seconds are rejected and `fixedAltVarM2` is decoded as signed (2.00).
- **Configuration and timing:**
  - Out-of-range config values are range-checked instead of wrapping.
  - The GNSS configuration is sent only if it changes something.
  - Enabling Galileo triggers the save and reset that u-blox requires (1.40).
  - A wait for a quiet line follows host baud changes (1.42).
- **Memory and stability:** many leak, overflow and null-pointer fixes in 1.23, 1.24, 1.28, 1.31, 1.33, 1.35 and 1.42. A security fix in `cjson.c` landed in 1.22, so v1.22 already has it. The 2.4.1 hardening adds bounds and overflow checks.
- **Receiver-side:** a receiver with more than 100 frame errors switches its UART off for a few minutes. The listen-first autobaud avoids this.

## Example files (`etc/`) and README
- **chrony** (2.1.0 onward):
  - The example chrony setup reads PPS directly and uses the NMEA source only as a `noselect` label (2.4.1).
  - It also has a `leapseclist` leap-second setup and an RFC1918 allow list.
- **systemd and defaults:**
  - Systemd units run in the order `ublox-init`, `chrony`, `gpsd`, and `gpsd` restarts with `chrony` through `PartOf=` (2.4.1).
  - `etc/default/gpsd` is new, and `etc/default/gpsctl` is now only commented examples (2.5.0).
- **Pi 5 tuning:** The `ntp-hw-tune.service` keeps the RP1 PCIe link out of its L1 state (2.5.0). In the author's measurement this cut the PPS delay from about 8.5 µs to about 3 µs. The README also covers EEE, the PPS overlays, the fan and the kernel options.
- **`tempcomp` stays off:** The `chrony.tempcomp` table is new and was made on one Pi 5. The `tempcomp` line stays commented out because the author's limited testing showed no real benefit.
- **Boot journal:** A new README section on reading the boot journal.
