/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * *
 *
 * G P S C T L
 * (GPS control)
 *
 * A utility for querying, configuring, and using a U-Blox GPS on Linux.
 *
 * This program was tested on Raspberry Pi Models 4B and 5, running Trixie,
 * with Uputronics boards that use a U-Blox M8 GPS module.
 *
 * Created: October 18, 2017
 *  Author: Tom Dilatush <tom@dilatush.com>
 *  Github:
 *  Author: Phil Randal
 *  Github: philrandal
 * License: MIT
 *
 * Copyright 2017 Tom Dilatush
 * Copyright 2026 Phil Randal
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
 * documentation files (the "Software"), to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and
 * to permit persons to whom the Software is furnished to do so.
 *
 * The above copyright notice and this permission notice shall be included in all copies or substantial portions of
 * the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO
 * THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE A
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 * TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 *
 * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

#include "gpsctl_ver.h"

// TODO: make sure we free any allocated slBuffers!
// TODO: add needed printfs for verbose mode...
// TODO: troll all headers, inserting parameter names and return value comments

// these defines allow compiling on both an OS X development machine and the target Raspberry Pi.  If different
// development environments or target machines are needed, these will likely need to be tweaked.
#define _XOPEN_SOURCE 700
#define _DARWIN_C_SOURCE
#define _POSIX_C_SOURCE 199309L
#define _GNU_SOURCE

#include <stdlib.h>
#include <stdbool.h>
#include <stdio.h>
#include <limits.h>
#include <getopt.h>
#include <string.h>
#include <fcntl.h>
#include <errno.h>
#include <unistd.h>
#include <math.h>
#include <sys/stat.h>
#include <sys/file.h>
#include <time.h>
#include "sl_return.h"
#include "sl_options.h"
#include "sl_general.h"
#include "sl_serial.h"
#include "confcheck.h"
#include "ublox.h"
#include "cJSON.h"

typedef enum { fixQuery, versionQuery, configQuery, satelliteQuery, hardwareQuery } queryType;
typedef enum { syncNone, syncASCII, syncNMEA, syncUBX } syncType;
typedef struct { char* name; syncType type; } syncTypeRec;

static syncTypeRec syncTypeRecs[] = {
        { "ascii", syncASCII },
        { "nmea",  syncNMEA  },
        { "ubx",   syncUBX   }
};

struct clientData_slOptions {
    int verbosity;
    syncType syncMethod;
    const char *port;
    int baud;
    int minBaud;
    int maxBaud;
    int newbaud;
    int configBaud;     // "baud rate" in gpsctl.conf: the rate the receiver belongs at (0 = leave it alone)
    bool report;
    bool echo;
    int nmea;
    bool json;
    int echoSeconds;
    queryType queryType;
    bool error;
    int fdPort;
    bool ubxSynchronized;
    bool nmeaApplied;
    bool nmeaGiven;      // -n was on the command line
    bool queryPort;      // the open port is gpsfeed's query port
    bool queryBusy;      // gpsfeed's query port was held by someone else for too long
    bool sharedPort;
    bool feedPort;      // the port is gpsfeed's query port, chosen automatically for a -Q-only command line
    bool validate;      // --validate: check a configuration file, and touch nothing else
    const char *validatePath;   // the file --validate=<file> names, or NULL
    const char *configPath;     // -c, --config, or NULL
};

dictionary *gpsctlConf;

// Forward declarations for the NMEA configuration helpers, which are defined below the action functions...
static slReturn syncAndApplyNMEA(clientData_slOptions* cd);
static void applyNMEASettingBestEffort(clientData_slOptions* cd);

// Set the sync method to that specified in the argument.  Returns Ok if there's no argument (and do nothing) or the
// argument was recognized; or an Error if there was an unrecognizable argument.
static slReturn setSyncMethod(const char* arg, clientData_slOptions* clientData) {

    // if no argument was supplied, don't do anything at all...
    if (arg == NULL) return makeOkReturn();

    // otherwise, the argument must be one of the method names in full (a prefix such as "u" is not accepted, and neither is
    // an empty argument)...
    for (size_t i = 0; i < ARRAY_SIZE(syncTypeRecs); i++) {
        if (0 == strcmp(arg, syncTypeRecs[i].name)) {
            clientData->syncMethod = syncTypeRecs[i].type;
            return makeOkReturn();
        }
    }

    // if we get here, we couldn't find the method, so do nothing but return a problem...
    return makeErrorFmtMsgReturn(ERR_ROOT, "\"%s\" is not a recognized synchronization method", arg);
}


// NMEA baud rate synchronizer. This looks for a complete, valid NMEA sentence and then declares victory.
// Returns Ok with true if synchronized, false if timed out.
static slReturn nmeaBaudRateSynchronizer(int fdPort, int maxTimeMs, int verbosity) {

    bool inLine = false;
    unsigned char last[3] = {0};
    int cksm = 0;
    int lineLen = 0;  // characters received since the '$', including the "*HH" checksum...
    long long start = currentTimeMs();

    // flush any junk we might have in the receiver buffer...
    slReturn frResp = flushRx(fdPort);
    if (isErrorReturn(frResp))
        return makeErrorMsgReturn(ERR_CAUSE(frResp), "could not flush receiver prior to synchronization");

    // read characters until either we appear to be synchronized or we run out of time...
    while (currentTimeMs() < start + maxTimeMs) {

        slReturn rscResp = readSerialChar(fdPort, start + maxTimeMs - currentTimeMs());
        if (isErrorReturn(rscResp))
            return makeErrorMsgReturn(ERR_CAUSE(rscResp), "problem reading a character while synchronizing");
        if (isWarningReturn(rscResp)) {
            freeReturn(rscResp);
            return makeOkInfoReturn(bool2info(false));
        }

        unsigned char c = getReturnInfoChar(rscResp);
        freeReturn(rscResp);
        if (inLine) {
            if ((c == '\r') || (c == '\n')) {
                // a real sentence has at least a talker and a sentence formatter ("GPGGA", say) before the "*HH";
                // without that test an empty "$*00" line passes, because its checksum and the "00" are both zero...
                if ((last[0] == '*') && (lineLen >= 8)) {
                    int un = hex2int(last[1]);
                    if (un >= 0) {
                        int ln = hex2int(last[2]);
                        if (ln >= 0) {
                            int ck = (un << 4) | ln;

                            // correct checksum for the last three characters received...
                            cksm ^= last[0];
                            cksm ^= last[1];
                            cksm ^= last[2];

                            if (ck == cksm) {
                                return makeOkInfoReturn(bool2info(true));
                            }
                        }
                    }
                }
                inLine = false;
            }
            else {
                cksm ^= c;
                lineLen++;
                last[0] = last[1];
                last[1] = last[2];
                last[2] = c;
            }
        }
        else if (c == '$') {
            inLine = true;
            cksm = 0;
            lineLen = 0;
            last[0] = last[1] = last[2] = 0;  // don't let a very short line reuse the previous line's "*XX" tail...
        }
    }
    return makeOkInfoReturn(bool2info(false));
}


// Attempt to synchronize, using the given method at the current host baud rate.  On an Ok response, returns true
// or false for synchronization success as a bool in additional info.
static slReturn syncSerial(const syncType type, clientData_slOptions* clientData) {

    // we're going to allow 250 character times, or 1.5 seconds, whichever is greater...
    speedInfo si;
    slReturn gsiResp = getSpeedInfo(clientData->fdPort, &si);
    if (isErrorReturn(gsiResp))
        return makeErrorMsgReturn(ERR_CAUSE(gsiResp), "problem getting speed information");
    long long maxMsLL = max_ll(1500LL, (long long) si.nsChar * 250 / 1000000);
    int maxMs = (maxMsLL > INT_MAX) ? INT_MAX : (int) maxMsLL;

    switch (type) {
        case syncNMEA:  return nmeaBaudRateSynchronizer(clientData->fdPort, maxMs, clientData->verbosity);
        case syncASCII: return asciiBaudRateSynchronizer(clientData->fdPort, maxMs, clientData->verbosity);
        case syncUBX:
            if (clientData->ubxSynchronized) return makeOkInfoReturn(bool2info(true));
            slReturn ubsxResp = ubxSynchronizer(clientData->fdPort, maxMs, clientData->verbosity);
            if (isErrorReturn(ubsxResp)) return ubsxResp;
            if (getReturnInfoBool(ubsxResp)) clientData->ubxSynchronized = true;
            return ubsxResp;
        default: return makeErrorFmtMsgReturn(ERR_ROOT, "unknown synchronization type: %d", type);
    }
}


// Outputs a fix query, in English or JSON.
static slReturn doFixQuery(const clientData_slOptions* clientData) {

    ubxFix fix = {0}; // zeroes all elements...
    slReturn result = ubxGetFix(clientData->fdPort, clientData->verbosity, &fix);
    if (isErrorReturn(result))
        return makeErrorMsgReturn(ERR_CAUSE(result), "Problem obtaining fix from GPS");
    freeReturn(result);

    // convert the units we have into the ones we want to show...
    double msl_height_feet = 0.00328084 * fix.height_above_sea_level_mm;
    double height_accuracy_feet = 0.00328084 * fix.height_accuracy_mm;
    double horizontal_accuracy_feet = 0.00328084 * fix.horizontal_accuracy_mm;
    double speed_mph = fix.ground_speed_mm_s * 0.00223694;
    double speed_accuracy_mph = fix.ground_speed_accuracy_mm_s * 0.00223694;

    if (clientData->json) {
        cJSON* root   = cJSON_CreateObject();
        cJSON* objFix = cJSON_CreateObject();
        cJSON* time   = cJSON_CreateObject();

        cJSON_AddItemToObject(root, "fix", objFix);
        cJSON_AddNumberToObject(objFix, "latitude_deg", fix.latitude_deg);
        cJSON_AddNumberToObject(objFix, "longitude_deg", fix.longitude_deg);
        cJSON_AddNumberToObject(objFix, "height_above_ellipsoid_mm", fix.height_above_ellipsoid_mm);
        cJSON_AddNumberToObject(objFix, "height_above_mean_sea_level_mm", fix.height_above_sea_level_mm);
        cJSON_AddNumberToObject(objFix, "horizontal_accuracy_mm", fix.horizontal_accuracy_mm);
        cJSON_AddNumberToObject(objFix, "height_accuracy_mm", fix.height_accuracy_mm);
        cJSON_AddNumberToObject(objFix, "ground_speed_mm_sec", fix.ground_speed_mm_s);
        cJSON_AddNumberToObject(objFix, "ground_speed_accuracy_mm_sec", fix.ground_speed_accuracy_mm_s);
        cJSON_AddNumberToObject(objFix, "heading_deg", fix.heading_deg);
        cJSON_AddNumberToObject(objFix, "heading_accuracy_deg", fix.heading_accuracy_deg);
        cJSON_AddBoolToObject(objFix, "valid", fix.fix_valid);
        cJSON_AddBoolToObject(objFix, "3d", fix.fix_is_3d);

        cJSON_AddNumberToObject(root,   "number_of_satellites_used", fix.number_of_satellites_used);

        cJSON_AddItemToObject(root, "time", time);
        cJSON_AddNumberToObject(time, "year", fix.year);
        cJSON_AddNumberToObject(time, "month", fix.month);
        cJSON_AddNumberToObject(time, "day", fix.day);
        cJSON_AddNumberToObject(time, "hour", fix.hour);
        cJSON_AddNumberToObject(time, "minute", fix.minute);
        cJSON_AddNumberToObject(time, "second", fix.second);
        cJSON_AddNumberToObject(time, "accuracy_ns", fix.time_accuracy_ns);
        cJSON_AddBoolToObject(time, "valid", fix.time_valid);
        cJSON_AddBoolToObject(time, "resolved", fix.time_resolved);

        if (fix.time_pulse_known) {
            cJSON* pulse = cJSON_CreateObject();
            cJSON_AddItemToObject(root, "time_pulse", pulse);
            cJSON_AddNumberToObject(pulse, "quantization_error_ps", fix.time_pulse_qerr_ps);
            cJSON_AddStringToObject(pulse, "time_base", fix.time_pulse_utc_base ? "UTC" : "GNSS");
            cJSON_AddBoolToObject(pulse, "utc_available", fix.time_pulse_utc_available);
        }

        char *jsonStr = cJSON_PrintUnformatted(root);
        printf("%s\n", jsonStr);
        free(jsonStr);
        cJSON_Delete(root);
    }
    else {
        if (fix.time_resolved && fix.time_valid && fix.date_valid)
            printf(" Time (UTC): %04d-%02d-%02d %02d:%02d:%02d (yyyy-mm-dd hh:mm:ss)\n",
                    fix.year, fix.month, fix.day, fix.hour, fix.minute, (int) fix.second);
        else
            printf(" Time (UTC): not resolved or not valid\n");
        if (fix.fix_valid) {
            printf("   Latitude: %12.8f %c\n", fabs(fix.latitude_deg),  (fix.latitude_deg < 0)  ? 'S' : 'N');
            printf("  Longitude: %12.8f %c\n", fabs(fix.longitude_deg), (fix.longitude_deg < 0) ? 'W' : 'E');
            if (fix.fix_is_3d)
                printf("   Altitude: %.3f feet\n", msl_height_feet);
            else
                printf("   Altitude: unknown\n");
            printf("     Motion: %.3f mph at %.3f degrees heading\n", speed_mph, fix.heading_deg);
        }
        else
            printf("        Fix: invalid\n");
        printf(" Satellites: %u used for computing this fix\n", fix.number_of_satellites_used);
        printf("   Accuracy: time (%u ns), height (+/-%.3f feet), position (+/-%.3f feet), heading(+/-%.3f degrees), speed(+/-%.3f mph)\n",
                fix.time_accuracy_ns, height_accuracy_feet, horizontal_accuracy_feet, fix.heading_accuracy_deg, speed_accuracy_mph);
        if (fix.time_pulse_known)
            printf(" Time pulse: next edge quantization error %+.3f ns, time base %s, UTC parameters %s\n",
                    fix.time_pulse_qerr_ps / 1000.0, fix.time_pulse_utc_base ? "UTC" : "GNSS",
                    fix.time_pulse_utc_available ? "available" : "not available");
    }

    return makeOkReturn();
}


// Outputs a hardware query (antenna, interference, noise and gain), in English or JSON.
static slReturn doHardwareQuery(const clientData_slOptions* clientData) {

    ubxHardware hw = {0};  // zeroes all elements...
    slReturn result = ubxGetHardware(clientData->fdPort, clientData->verbosity, &hw);
    if (isErrorReturn(result))
        return makeErrorMsgReturn(ERR_CAUSE(result), "Problem obtaining hardware information from GPS");
    freeReturn(result);

    if (clientData->json) {
        cJSON* root    = cJSON_CreateObject();
        cJSON* antenna = cJSON_CreateObject();
        cJSON* jamming = cJSON_CreateObject();
        cJSON* agc     = cJSON_CreateObject();

        cJSON_AddItemToObject(root, "antenna", antenna);
        cJSON_AddStringToObject(antenna, "status", ubxAntennaStatusName(hw.antenna_status));
        cJSON_AddStringToObject(antenna, "power", ubxAntennaPowerName(hw.antenna_power));
        cJSON_AddItemToObject(root, "jamming", jamming);
        cJSON_AddStringToObject(jamming, "state", ubxJammingStateName(hw.jamming_state));
        cJSON_AddNumberToObject(jamming, "indicator", hw.jamming_indicator);
        cJSON_AddNumberToObject(root, "noise_per_ms", hw.noise_per_ms);
        cJSON_AddItemToObject(root, "agc", agc);
        cJSON_AddNumberToObject(agc, "count", hw.agc_count);
        cJSON_AddNumberToObject(agc, "max", UBX_AGC_MAX);

        char *jsonStr = cJSON_PrintUnformatted(root);
        printf("%s\n", jsonStr);
        free(jsonStr);
        cJSON_Delete(root);
    }
    else {
        printf("    Antenna: %s, power %s\n", ubxAntennaStatusName(hw.antenna_status), ubxAntennaPowerName(hw.antenna_power));
        printf("    Jamming: %s (continuous-wave indicator %u of 255)\n", ubxJammingStateName(hw.jamming_state), hw.jamming_indicator);
        printf("      Noise: %u\n", hw.noise_per_ms);
        printf("        AGC: %.1f%% (%u of %d)\n", hw.agc_count * 100.0 / UBX_AGC_MAX, hw.agc_count, UBX_AGC_MAX);
    }

    return makeOkReturn();
}


// Frees the memory allocated by ubxGetVersion().
static void freeVersionInfo(ubxVersion* version) {
    free(version->software);
    free(version->hardware);
    if (version->extensions) {
        for (int i = 0; i < version->number_of_extensions; i++)
            free(version->extensions[i]);
        free(version->extensions);
    }
}


// Warns (once per run) if the receiver reports a protocol version newer than any u-blox 8, since gpsctl was written and
// tested for the M8 and newer receivers use a different configuration interface.  Best effort: if the receiver
// doesn't answer, or has no protocol version, nothing is said...
static void warnIfNotM8(const clientData_slOptions* cd, const ubxVersion* known) {
    static bool warned = false;
    if (warned) return;

    int major;
    if (known != NULL)
        major = ubxProtocolMajor(known);
    else {
        ubxVersion version = {0};
        slReturn result = ubxGetVersion(cd->fdPort, 0, &version);
        if (isErrorReturn(result)) {
            freeReturn(result);
            return;
        }
        freeReturn(result);
        major = ubxProtocolMajor(&version);
        freeVersionInfo(&version);
    }

    if (major > UBX_LAST_M8_PROTOCOL_MAJOR) {
        warned = true;
        fprintf(stderr, "Warning: this receiver reports protocol version %d, which is newer than any u-blox 8 (up to %d).\n"
                        "         gpsctl is written and tested for the u-blox 8, so some settings may not apply to it\n"
                        "         (u-blox 9 and later receivers use a different configuration interface).\n",
                major, UBX_LAST_M8_PROTOCOL_MAJOR);
    }
}

// Outputs a version query, in English or JSON.
static slReturn doVersionQuery(const clientData_slOptions* clientData) {

    ubxVersion version = {0};  // zeroes all elements...
    slReturn result = ubxGetVersion(clientData->fdPort, clientData->verbosity, &version);
    if (isErrorReturn(result))
        return makeErrorMsgReturn(ERR_CAUSE(result), "Problem obtaining version information from GPS");
    freeReturn(result);
    warnIfNotM8(clientData, &version);

    if (clientData->json) {

        cJSON *root = cJSON_CreateObject();
        cJSON_AddItemToObject(root, "software_version", cJSON_CreateString(version.software));
        cJSON_AddItemToObject(root, "hardware_version", cJSON_CreateString(version.hardware));
        cJSON_AddItemToObject(root, "extensions",
                              cJSON_CreateStringArray((const char *const *) version.extensions, version.number_of_extensions));

        char *jsonStr = cJSON_PrintUnformatted(root);
        printf("%s\n", jsonStr);
        free(jsonStr);
        cJSON_Delete(root);
    }
    else {
        printf("Software version: %s\n", version.software);
        printf("Hardware version: %s\n", version.hardware);
        char **ptr = version.extensions;
        if (ptr) {
            while ((*ptr) != NULL) {
                printf("       Extension: %s\n", *ptr);
                ptr++;
            }
        }
    }

    freeVersionInfo(&version);
    return makeOkReturn();
}


// comparison function for satellite search...
static int cmpSatellite(const void* a, const void* b) {

    const ubxSatellite* c = (const ubxSatellite*) a;
    const ubxSatellite* d = (const ubxSatellite*) b;

    if (c->used && !d->used) return -1;
    if (d->used && !c->used) return 1;
    return d->cno - c->cno;
}


// Outputs a satellite query, in English or JSON.
static slReturn doSatelliteQuery(const clientData_slOptions* clientData) {

    // get the satellite data from the GPS...
    ubxSatellites satellites = {0};  // zeroes all elements...
    slReturn ugsResp = ubxGetSatellites(clientData->fdPort, clientData->verbosity, &satellites);
    if (isErrorReturn(ugsResp))
        return makeErrorMsgReturn(ERR_CAUSE(ugsResp), "Problem obtaining satellites information from GPS");
    freeReturn(ugsResp);

    // sort the result by used or not, then in descending order of CNo...
    if (satellites.numberOfSatellites > 0 && satellites.satellites != NULL)
        qsort(satellites.satellites, (unsigned) satellites.numberOfSatellites, sizeof(ubxSatellite), cmpSatellite);

    if (clientData->json) {

        cJSON* root = cJSON_CreateObject();
        cJSON* sats = cJSON_CreateArray();

        cJSON_AddNumberToObject(root, "number_of_satellites", satellites.numberOfSatellites);
        cJSON_AddItemToObject(root, "satellites", sats);

        for (int i = 0; i < satellites.numberOfSatellites; i++) {
            ubxSatellite* s = satellites.satellites + i;
            cJSON* sat = cJSON_CreateObject();
            cJSON_AddItemToArray(sats, sat);
            cJSON_AddStringToObject(sat, "gnssID", getGnssName(s->gnssID));
            cJSON_AddNumberToObject(sat, "satelliteID",                       s->satelliteID);
            cJSON_AddNumberToObject(sat, "CNo",                               s->cno);
            cJSON_AddNumberToObject(sat, "elevation",                         s->elevation);
            cJSON_AddNumberToObject(sat, "azimuth",                           s->azimuth);
            cJSON_AddNumberToObject(sat, "pseudoRangeResidual_meters",        s->pseudoRangeResidualM);
            cJSON_AddStringToObject(sat, "signalQuality", getSignalQuality(s->signalQuality));
            cJSON_AddBoolToObject(sat, "used",                                s->used);
            cJSON_AddStringToObject(sat, "satelliteHealth", getSatelliteHealth(s->health));
            cJSON_AddBoolToObject(sat, "diffCorr",                            s->diffCorr);
            cJSON_AddBoolToObject(sat, "smoothed",                            s->smoothed);
            cJSON_AddStringToObject(sat, "orbitSource", getOrbitSource(s->orbitSource));
            cJSON_AddBoolToObject(sat, "haveEphemeris",                       s->haveEphemeris);
            cJSON_AddBoolToObject(sat, "haveAlmanac",                         s->haveAlmanac);
            cJSON_AddBoolToObject(sat, "haveAssistNowOff",                    s->haveAssistNowOff);
            cJSON_AddBoolToObject(sat, "haveAssistNowAuto",                   s->haveAssistNowAuto);
            cJSON_AddBoolToObject(sat, "sbasCorrUsed",                        s->sbasCorrUsed);
            cJSON_AddBoolToObject(sat, "rtcmCorrUsed",                        s->rtcmCorrUsed);
            cJSON_AddBoolToObject(sat, "prCorrUsed",                          s->prCorrUsed);
            cJSON_AddBoolToObject(sat, "crCorrUsed",                          s->crCorrUsed);
            cJSON_AddBoolToObject(sat, "doCorrUsed",                          s->doCorrUsed);
        }

        char *jsonStr = cJSON_PrintUnformatted(root);
        printf("%s\n", jsonStr);
        free(jsonStr);
        cJSON_Delete(root);
    }
    else {

        // print out our column headers.  The PRr (pseudorange residual) column is wide enough for any value the
        // receiver can report - an int16 in tenths of a metre, so -3276.8 to 3276.7 - because a negative residual
        // is one character wider than a positive one, and at a width of five it shoved the rest of the row along...
        printf("\n%-8s%3s %3s %3s %3s %7s %-20s%-8s%-15sFlags\n", "GNSS",     "ID", "CNo",  "El", "Azi",   "PRr", "Signal qual",         "Sat Hlt", "Orbit Src");
        printf("%-8s%3s %3s %3s %3s %7s %-20s%-8s%-15s=====\n",  "=======", "===", "===", "===", "===", "=======", "===================", "=======", "==============");

        // now print out all our satellites...
        for (int i = 0; i < satellites.numberOfSatellites; i++) {

            // build up our flags string...
            ubxSatellite* s = satellites.satellites + i;
            char* flags = NULL;
            if (s->used)          append(&flags, "u");
            if (s->diffCorr)      append(&flags, "d");
            if (s->smoothed)      append(&flags, "s");
            if (s->haveEphemeris) append(&flags, "e");
            if (s->haveAlmanac)   append(&flags, "a");
            if (s->sbasCorrUsed)  append(&flags, "S");
            if (s->rtcmCorrUsed)  append(&flags, "R");
            if (s->prCorrUsed)    append(&flags, "P");
            if (s->crCorrUsed)    append(&flags, "C");
            if (s->doCorrUsed)    append(&flags, "D");
            if (flags == NULL)    append(&flags, "");

            // print our satellite line...
            printf("%-8s%3d %3d %3d %3d %7.1f %-20s%-8s%-15s%s\n",
                    getGnssName(s->gnssID), s->satelliteID, s->cno, s->elevation, s->azimuth, s->pseudoRangeResidualM,
                    getSignalQuality(s->signalQuality), getSatelliteHealth(s->health), getOrbitSource(s->orbitSource), flags);

            free(flags);
        }
        printf("\nFlags:\n"
                "  u - used for navigation fix\n"
                "  d - differential correction is available\n"
                "  s - carrier-smoothed pseudorange used\n"
                "  e - ephemeris is available\n"
                "  a - almanac is available\n"
                "  S - SBAS corrections used\n"
                "  R - RTCM corrections used\n"
                "  P - pseudorange corrections used\n"
                "  C - carrier range corrections used\n"
                "  D - range rate (Doppler) corrections used\n"
);
    }

    // free up the memory we allocated...
    free(satellites.satellites);

    return makeOkReturn();
}


// Outputs a configuration query, in English or JSON.
static slReturn doConfigQuery(const clientData_slOptions* clientData) {

    ubxConfig config = {};  // zeroes all elements...
    slReturn result = ubxGetConfig(clientData->fdPort, clientData->verbosity, &config);
    if (isErrorReturn(result)) {
        free(config.gnss);
        return makeErrorMsgReturn(ERR_CAUSE(result), "Problem obtaining configuration information from GPS");
    }
    freeReturn(result);

    if (clientData->json) {

        cJSON* root     = cJSON_CreateObject();
        cJSON* ant      = cJSON_CreateObject();
        cJSON* gnss     = cJSON_CreateObject();
        cJSON* gnssRecs = cJSON_CreateArray();
        cJSON* nav      = cJSON_CreateObject();
        cJSON* time     = cJSON_CreateObject();
        cJSON* rate     = cJSON_CreateObject();
        cJSON* pwr      = cJSON_CreateObject();
        cJSON* nmea     = cJSON_CreateObject();
        cJSON_AddItemToObject(root, "antenna",    ant);
        cJSON_AddItemToObject(root, "GNSS",       gnss);
        cJSON_AddItemToObject(gnss, "GNSS_records", gnssRecs);
        cJSON_AddItemToObject(root, "navigation", nav);
        cJSON_AddItemToObject(root, "time_pulse", time);
        cJSON_AddItemToObject(root, "fix_rate",   rate);
        cJSON_AddItemToObject(root, "power_mode", pwr);
        cJSON_AddItemToObject(root, "nmea", nmea);

        cJSON_AddBoolToObject(ant, "power_on", config.antPwr);
        cJSON_AddBoolToObject(ant, "short_detection", config.antShrtDet);
        cJSON_AddBoolToObject(ant, "open_detection", config.antOpenDet);
        cJSON_AddBoolToObject(ant, "power_down_on_short", config.antPwrDwnOnShrt);
        cJSON_AddBoolToObject(ant, "auto_recover_from_short", config.antAutoRec);

        cJSON_AddNumberToObject(gnss, "number_of_tracking_channels", config.trkChnnls);
        for (int i = 0; i < config.gnssRecs; i++) {
            cJSON* gnssRec = cJSON_CreateObject();
            cJSON_AddStringToObject(gnssRec, "name", getGnssName(config.gnss[i].id));
            cJSON_AddBoolToObject(gnssRec, "enabled", config.gnss[i].enabled);
            cJSON_AddNumberToObject(gnssRec, "min_channels", config.gnss[i].minChnnls);
            cJSON_AddNumberToObject(gnssRec, "max_channels", config.gnss[i].maxChnnls);
            cJSON_AddItemToArray(gnssRecs, gnssRec);
        }

        cJSON_AddStringToObject(nav, "dynamic_model", getDynamicModelName(config.model));
        cJSON_AddStringToObject(nav, "fix_mode", getFixModeName(config.mode));
        cJSON_AddNumberToObject(nav, "fixed_altitude_2D_meters", config.fixedAltM);
        cJSON_AddNumberToObject(nav, "fixed_altitude_2D_variance_m2", config.fixedAltVarM2);
        cJSON_AddNumberToObject(nav, "min_elevation", config.minElevDeg);
        cJSON_AddNumberToObject(nav, "position_dop_mask", config.pDoP);
        cJSON_AddNumberToObject(nav, "time_dop_mask", config.tDoP);
        cJSON_AddNumberToObject(nav, "position_accuracy_mask", config.pAccM);
        cJSON_AddNumberToObject(nav, "time_accuracy_mask", config.tAccM);
        cJSON_AddNumberToObject(nav, "static_hold_threshold_cms", config.staticHoldThreshCmS);
        cJSON_AddNumberToObject(nav, "dgnss_timeout_secs", config.dgnssTimeoutS);
        cJSON_AddNumberToObject(nav, "threshold_satellites_above_cno", config.cnoThreshNumSVs);
        cJSON_AddNumberToObject(nav, "cno_threshold_dbhz", config.cnoThreshDbHz);
        if (config.minCnoDbHz >= 0) cJSON_AddNumberToObject(nav, "min_satellite_cno_dbhz", config.minCnoDbHz);
        cJSON_AddNumberToObject(nav, "static_hold_max_distance_meters", config.staticHoldMaxDistM);
        cJSON_AddStringToObject(nav, "utc_standard", getUTCTypeName(config.utcStandard));

        cJSON_AddBoolToObject(time, "enabled", config.timePulse0Enabled);
        cJSON_AddBoolToObject(time, "is_freq", config.isFreq);
        cJSON_AddBoolToObject(time, "is_length", config.isLength);
        cJSON_AddBoolToObject(time, "lock_on_gps_freq", config.lockGpsFreq);
        cJSON_AddBoolToObject(time, "locked_other_set", config.lockedOtherSet);
        cJSON_AddBoolToObject(time, "align_to_top_of_second", config.alignToTow);
        cJSON_AddBoolToObject(time, "polarity_rising_edge", config.polarity);
        cJSON_AddStringToObject(time, "time_grid", getTimeGridTypeName(config.gridUtcTnss));
        cJSON_AddNumberToObject(time, "antenna_cable_delay_ns", config.antCableDelayNs);
        cJSON_AddNumberToObject(time, "rf_group_delay_ns", config.rfGroupDelayNs);
        cJSON_AddNumberToObject(time, "user_configured_delay_ns", config.userConfigDelay);
        cJSON_AddNumberToObject(time, "freq_period_lock", config.freqPeriodLock * (config.isFreq ? 1 : 0.000001));
        cJSON_AddNumberToObject(time, "freq_period", config.freqPeriod * (config.isFreq ? 1 : 0.000001));
        cJSON_AddNumberToObject(time, "pulse_length_ratio_lock", config.pulseLenRatioLock * (config.isLength ? 0.000001 : 0.000000023283064));
        cJSON_AddNumberToObject(time, "pulse_length_ratio", config.pulseLenRatio * (config.isLength ? 0.000001 : 0.000000023283064));

        cJSON_AddNumberToObject(rate, "measurement_rate_ms", config.measRateMs);
        cJSON_AddNumberToObject(rate, "measurements_per_fix", config.navRate);
        cJSON_AddStringToObject(rate, "time_reference", getFixTimeRefName(config.timeRef));

        cJSON_AddStringToObject(pwr, "power_setup", getPowerModeName(config.powerSetup));
        cJSON_AddNumberToObject(pwr, "period_secs_for_interval", config.powerIntervalSecs);
        cJSON_AddNumberToObject(pwr, "on_time_secs_for_interval", config.powerOnTimeSecs);

        cJSON_AddBoolToObject(nmea, "enabled", config.nmeaEnabled);
        double nmeaver = (config.nmeaVersion == 0x4B) ? 4.11 : ((config.nmeaVersion / 16) + (config.nmeaVersion % 16) * 0.1);
        cJSON_AddNumberToObject(nmea, "version", nmeaver);
        cJSON_AddBoolToObject(nmea, "GGA", config.GGA);
        cJSON_AddBoolToObject(nmea, "GLL", config.GLL);
        cJSON_AddBoolToObject(nmea, "GSA", config.GSA);
        cJSON_AddBoolToObject(nmea, "GSV", config.GSV);
        cJSON_AddBoolToObject(nmea, "RMC", config.RMC);
        cJSON_AddBoolToObject(nmea, "VTG", config.VTG);
        cJSON_AddBoolToObject(nmea, "GRS", config.GRS);
        cJSON_AddBoolToObject(nmea, "GST", config.GST);
        cJSON_AddBoolToObject(nmea, "ZDA", config.ZDA);

        char *jsonStr = cJSON_PrintUnformatted(root);
        printf("%s\n", jsonStr);
        free(jsonStr);
        cJSON_Delete(root);
    }
    else {
        printf("U-Blox GPS configuration\n");

        printf("  Antenna:\n");
        printf("    Power enabled:                %s\n", yesNo(config.antPwr));
        printf("    Short detection:              %s\n", yesNo(config.antShrtDet));
        printf("    Open detection:               %s\n", yesNo(config.antOpenDet));
        printf("    Power down on short:          %s\n", yesNo(config.antPwrDwnOnShrt));
        printf("    Auto recovery from short:     %s\n", yesNo(config.antAutoRec));

        printf("  GNSS:\n");
        printf("    Tracking channels:            %d\n", config.trkChnnls);
        for (int i = 0; i < config.gnssRecs; i++) {
            printf("    Type: %s\n", getGnssName(config.gnss[i].id));
            printf("      Enabled:                    %s\n", yesNo(config.gnss[i].enabled));
            printf("      Minimum channels:           %d\n", config.gnss[i].minChnnls);
            printf("      Maximum channels:           %d\n", config.gnss[i].maxChnnls);
        }

        printf("  Navigation engine:\n");
        printf("    Dynamic model:                %s\n", getDynamicModelName(config.model));
        printf("    Fix mode:                     %s\n", getFixModeName(config.mode));
        printf("    Fixed altitude (2D):          %.2f meters\n",             config.fixedAltM);
        printf("    Fixed altitude variance (2D): %.4f meters^2\n",           config.fixedAltVarM2);
        printf("    Minimum elevation:            %d degrees\n",              config.minElevDeg);
        printf("    Position DoP mask:            %.1f\n",                    config.pDoP);
        printf("    Time DoP mask:                %.1f\n",                    config.tDoP);
        printf("    Position accuracy mask:       %d meters\n",               config.pAccM);
        printf("    Time accuracy mask:           %d meters\n",               config.tAccM);
        printf("    Static hold threshold:        %d cm/s\n",                 config.staticHoldThreshCmS);
        printf("    Dynamic GNSS timeout:         %d seconds\n",              config.dgnssTimeoutS);
        printf("    Threshold above C/No:         %d satellites\n",           config.cnoThreshNumSVs);
        printf("    C/No threshold:               %d dBHz\n",                 config.cnoThreshDbHz);
        if (config.minCnoDbHz >= 0)
            printf("    Minimum satellite C/No:       %d dBHz\n",                config.minCnoDbHz);
        else
            printf("    Minimum satellite C/No:       not available from the GPS\n");
        printf("    Static hold max distance:     %d meters\n",               config.staticHoldMaxDistM);
        printf("    UTC standard:                 %s\n", getUTCTypeName(config.utcStandard));

        printf("  Time pulse:\n");
        printf("    Time pulse 0 enabled:         %s\n", yesNo(config.timePulse0Enabled));
        printf("    Use frequency vs. period:     %s\n", yesNo(config.isFreq));
        printf("    Use length vs. duty cycle:    %s\n", yesNo(config.isLength));
        printf("    Lock on GPS frequency:        %s\n", yesNo(config.lockGpsFreq));
        printf("    Lock use other set:           %s\n", yesNo(config.lockedOtherSet));
        printf("    Align to top of second:       %s\n", yesNo(config.alignToTow));
        printf("    Polarity rising edge:         %s\n", yesNo(config.polarity));
        printf("    Time grid:                    %s\n", getTimeGridTypeName(config.gridUtcTnss));
        printf("    Antenna cable delay:          %d nanoseconds\n",          config.antCableDelayNs);
        printf("    RF group delay:               %d nanoseconds\n",          config.rfGroupDelayNs);
        if (config.isFreq) {
            printf("    Locked pulse frequency:       %u Hz\n",               config.freqPeriodLock);
            printf("    Unlocked pulse frequency:     %u Hz\n",               config.freqPeriod);
        } else {
            printf("    Locked pulse period:          %u microseconds\n",     config.freqPeriodLock);
            printf("    Unlocked pulse period:        %u microseconds\n",     config.freqPeriod);
        }
        if (config.isLength) {
            printf("    Locked pulse length:          %u microseconds\n",     config.pulseLenRatioLock);
            printf("    Unlocked pulse length:        %u microseconds\n",     config.pulseLenRatio);
        } else {
            printf("    Locked pulse duty cycle:      %.2f%%\n",              config.pulseLenRatioLock * 0.000000023283064);
            printf("    Unlocked pulse duty cycle:    %.2f%%\n",              config.pulseLenRatio * 0.000000023283064);
        }
        printf("    User configurable delay:      %d nanoseconds\n",          config.userConfigDelay);

        printf("  Fix rate:\n");
        printf("    Measurement rate:             %d milliseconds\n",         config.measRateMs);
        printf("    Measurements per fix:         %d\n",                      config.navRate);
        printf("    Time reference:               %s\n", getFixTimeRefName(config.timeRef));

        printf("  Power mode:\n");
        printf("    Power setup:                  %s\n", getPowerModeName(config.powerSetup));
        printf("    Period (if interval):         %d seconds\n",              config.powerIntervalSecs);
        printf("    On time (if interval):        %d seconds\n",              config.powerOnTimeSecs);

        printf("  NMEA:\n");
        printf("    Enabled:                      %s\n", yesNo(config.nmeaEnabled));
        if (config.nmeaVersion == 0x4B)
            printf("    Version:                      4.11\n");
        else
            printf("    Version:                      %01x.%01x\n",           (unsigned) config.nmeaVersion / 16, (unsigned) config.nmeaVersion % 16);
        printf("    GGA:                          %s\n", onOff(config.GGA));
        printf("    GLL:                          %s\n", onOff(config.GLL));
        printf("    GSA:                          %s\n", onOff(config.GSA));
        printf("    GSV:                          %s\n", onOff(config.GSV));
        printf("    RMC:                          %s\n", onOff(config.RMC));
        printf("    VTG:                          %s\n", onOff(config.VTG));
        printf("    GRS:                          %s\n", onOff(config.GRS));
        printf("    GST:                          %s\n", onOff(config.GST));
        printf("    ZDA:                          %s\n", onOff(config.ZDA));

    }

    free(config.gnss);
    return makeOkReturn();
}


static slReturn parseMsgHelper(errorInfo_slReturn error, const optionDef_slOptions* def, char *pattern, ...) {

    char* resolved = NULL;

    // first resolve the pattern we were given...
    va_list args;
    va_start(args, pattern);
    int status = vasprintf(&resolved, pattern, args);
    va_end(args);
    if (status < 0) resolved = NULL;

    // return our bad news; the option name is allocated, so it must be freed too...
    char* name = getName_slOptions(def);
    slReturn result = makeErrorFmtMsgReturn(error, "option parsing problem: [%s] %s", name,
                                            resolved ? resolved : "(out of memory)");
    free(name);
    free(resolved);
    return result;
}

// Test the argument to see if it represents a valid serial port.  On failure, return an error.
static slReturn parsePort(void* ptrArg, int intArg, const optionDef_slOptions *def, const char *arg, clientData_slOptions *clientData) {

    slReturn vsd = verifySerialDevice(arg);
    clientData->port = arg;
    if (isErrorReturn(vsd))
        return makeErrorFmtMsgReturn(ERR_CAUSE(vsd), "device \"%s\" is not a terminal", arg);

    // stuff it away to the given pointer...
    return makeOkReturn();
}


// Converts the whole of the given argument to an int.  Returns 0 and stores the result if that worked, 1 if the argument
// is not an integer (an empty argument isn't one: strtol() would happily call it zero), or 2 if it is too big or too
// small for an int (a plain cast from long would silently wrap it into some other, perfectly valid-looking, value).
static int argToInt(const char* arg, int* result) {

    if (*arg == 0) return 1;

    char *endPtr;
    errno = 0;
    long n = strtol(arg, &endPtr, 10);
    if (*endPtr != 0) return 1;
    if ((errno == ERANGE) || (n < INT_MIN) || (n > INT_MAX)) return 2;

    *result = (int) n;
    return 0;
}


// Parse the given argument, which is presumed to be a string representing a positive integer that is one of the
// standard baud rates.  If the parsing fails for any reason, return an error
static slReturn parseBaud(void* ptrArg, int intArg, const optionDef_slOptions* def, const char* arg, clientData_slOptions* clientData) {

    // make sure we can parse the entire argument into an integer...
    int baud = 0;
    int status = argToInt(arg, &baud);
    if (status == 1)
        return parseMsgHelper(ERR_ROOT, def, "the specified baud rate (\"%s\") is not an integer", arg);
    if (status == 2)
        return parseMsgHelper(ERR_ROOT, def, "the specified baud rate (\"%s\") is out of range", arg);

    // make sure the result is a valid baud rate...
    if (getBaudRateCookie(baud) < 0)
        return parseMsgHelper(ERR_ROOT, def, "the specified baud rate (\"%s\") is not a valid one (4800, 9600, 19200, etc.)", arg);

    // we have a valid baud rate, so stuff it away and return in victory...
    *((int*)ptrArg) = baud;
    return makeOkReturn();
}


// Parse autobaud or sync, which have an optional argument of ascii, nmea, or ubx.
static slReturn parseSyncMethod(void* ptrArg, int intArg, const optionDef_slOptions* def, const char* arg, clientData_slOptions* clientData) {

    // set up the sync method...
    slReturn ssmResp = setSyncMethod(arg, clientData);
    if (isErrorReturn(ssmResp))
        return parseMsgHelper(ERR_CAUSE(ssmResp), def, "the specified baud rate inference method (\"%s\") is unrecognizable; should be \"ascii\", \"nmea\", or \"ubx\"", arg);

    return makeOkReturn();
}


// Parse the given argument, which is presumed to be a string representing a yes or no value, which if parsed without
// error is stored to the argPtr. If the parsing fails for any reason, return an error.
static slReturn parseBool(void* ptrArg, int intArg, const optionDef_slOptions* def, const char* arg, clientData_slOptions* clientData) {

    // see if we've got anything that like a yes or true (otherwise, we make it a false)...
    *((int*)ptrArg) = 0;
    if (arg && *arg) {  // (an empty argument is no answer at all: strchr() finds the terminator in any string)
        *((int*)ptrArg) = (strchr("yYtT1", *arg) != NULL ? 1 : 0);
        // now look for "on" and treat it as true
        if (strlen(arg) > 1) {
            if ((tolower((unsigned char) arg[0]) == 'o') && (tolower((unsigned char) arg[1]) == 'n')) {
                *((int*)ptrArg) = 1;
            }
        }
    }
    // then return with no error...
    return makeOkReturn();
}


// Parse the argument of --factory_reset, which must be the word "yes": the option wipes the GPS's saved configuration,
// so it has to be asked for in full.
static slReturn parseFactoryConfirm(void* ptrArg, int intArg, const optionDef_slOptions* def, const char* arg, clientData_slOptions* clientData) {
    if (arg && strcmp(arg, "yes") == 0)
        return makeOkReturn();
    return parseMsgHelper(ERR_ROOT, def, "%s", "the argument must be the word \"yes\", to confirm that the GPS's saved configuration is to be erased");
}


// Parse the given argument, which is presumed to be a string representing an integer, which if parsed without error is
// stored to the argPtr. If the parsing fails for any reason, return an error.
static slReturn parseInt(void* ptrArg, int intArg, const optionDef_slOptions* def, const char* arg, clientData_slOptions* clientData) {

    // make sure we can parse the entire argument into an integer...
    int n = 0;
    if (arg != NULL) {
        int status = argToInt(arg, &n);
        if (status == 1)
            return parseMsgHelper(ERR_ROOT, def, "the specified %s (\"%s\") is not an integer", def->argName, arg);
        if (status == 2)
            return parseMsgHelper(ERR_ROOT, def, "the specified %s (\"%s\") is out of range", def->argName, arg);
    }

    // stuff it away to the given pointer...
    *((int*)ptrArg) = n;

    // then return with no error...
    return makeOkReturn();
}


// --validate[=file]: the file to check, /etc/gpsctl.conf if none is given.
static slReturn parseValidate(void* ptrArg, int intArg, const optionDef_slOptions* def, const char* arg, clientData_slOptions* clientData) {
    clientData->validate = true;
    clientData->validatePath = (arg != NULL && *arg != '\0') ? arg : NULL;
    return makeOkReturn();
}


// -c, --config=file: the configuration file to use.  (main() has already loaded it: it is needed before the options are.)
static slReturn parseConfigPath(void* ptrArg, int intArg, const optionDef_slOptions* def, const char* arg, clientData_slOptions* clientData) {
    clientData->configPath = arg;
    return makeOkReturn();
}


// The configuration file when no option names one: $GPSCTL_CONF, else /etc/gpsctl.conf.
static const char* defaultConfigPath(void) {
    const char* env = getenv("GPSCTL_CONF");
    return (env != NULL && *env != '\0') ? env : "/etc/gpsctl.conf";
}


// --validate looks at a file and nothing else, so it can't go with any other option (they all want the receiver)...
static slReturn constrainValidate(const optionDef_slOptions* defs, const psloConfig* config, const state_slOptions* state) {
    for (const optionDef_slOptions* o = defs; o->maxCount != 0; o++) {     // (the terminator is the entry with a zero maxCount; its other fields are not set)
        if (o->longOpt != NULL && (strcmp(o->longOpt, "validate") == 0 || strcmp(o->longOpt, "config") == 0)) continue;
        if ((o->longOpt != NULL && hasLongOption_slOptions(o->longOpt, state)) ||
            (o->shortOpt != 0 && o->shortOpt != ' ' && hasShortOption_slOptions(o->shortOpt, state)))
            return makeErrorFmtMsgReturn(ERR_ROOT, "--validate only checks the configuration file, so it can't be used with %s%s",
                                         o->longOpt ? "--" : "-", o->longOpt ? o->longOpt : (char[]) { o->shortOpt, 0 });
    }
    const clientData_slOptions* cd = config->clientData;
    if (cd->validatePath != NULL && cd->configPath != NULL && strcmp(cd->validatePath, cd->configPath) != 0)
        return makeErrorMsgReturn(ERR_ROOT, "--validate=<file> and -c, --config name different files; give one of them");
    return makeOkReturn();
}


// Checks the configuration file, prints what is wrong with it, and exits: 1 if there are errors, else 0...
static slReturn actionValidate(const optionDef_slOptions* defs, const psloConfig* config) {
    clientData_slOptions* cd = config->clientData;
    const char* path = cd->validatePath ? cd->validatePath : cd->configPath ? cd->configPath : defaultConfigPath();
    int status = validateConfig(path, false);
    fflush(stdout);
    exit(status);
}


// Set a boolean flag at the given ptrArg to the given intArg.
static slReturn parseFlag(void* ptrArg, int intArg, const optionDef_slOptions* def, const char* arg, clientData_slOptions* clientData) {

    // do what we've been told to do...
    *((bool*)ptrArg) = (bool) intArg;

    // then return with no error...
    return makeOkReturn();
}

typedef struct { char* name; queryType queryType; } queryDef;
static queryDef queryDefs[] = {
        { "fix",        fixQuery       },
        { "version",    versionQuery   },
        { "satellites", satelliteQuery },
        { "config",     configQuery    },
        { "hardware",   hardwareQuery  }
};


// Parse the given query type and store the results.  Returns an error on any parsing problem.
static slReturn parseQuery(void* ptrArg, int intArg, const optionDef_slOptions* def, const char* arg, clientData_slOptions* clientData) {

    // see what kind of query we've got here...
    for (size_t i = 0; i < ARRAY_SIZE(queryDefs); i++) {
        if (0 == strcmp(arg, queryDefs[i].name)) {
            clientData->queryType = queryDefs[i].queryType;
            return makeOkReturn();
        }
    }

    // if we get here then we have a bogus query type, so say what the good ones are...
    char valid[100] = "";
    size_t count = ARRAY_SIZE(queryDefs);
    for (size_t i = 0; i < count; i++) {
        const char* sep = (i == 0) ? "" : (i == count - 1) ? " or " : ", ";
        snprintf(valid + strlen(valid), sizeof(valid) - strlen(valid), "%s%s", sep, queryDefs[i].name);
    }
    return parseMsgHelper(ERR_ROOT, def, "the specified %s (\"%s\") is not a valid query type (use %s)", def->argName, arg, valid);
}


// Increment the int counter at the given ptrArg.
static slReturn parseCount(void* ptrArg, int intArg, const optionDef_slOptions* def, const char* arg, clientData_slOptions* clientData) {

    // do what we've been told to do...
    (*((int*)ptrArg))++;

    // then return with no error...
    return makeOkReturn();
}

#undef V3
#undef V2
#undef V1
#undef V0
#undef CD


// A running gpsfeed owns the receiver's port, so anything that touches the port would fight it for the bytes (and could
// confuse it).  gpsfeed can offer a query port instead ([gpsfeed] query port in gpsctl.conf: a pseudo-terminal that passes
// only read-only UBX polls to the receiver).  When no port was named with -p and that port is there and usable, gpsctl
// uses it and nothing else: -Q, -e (which only reads) and --check_timing go through it, the baud options (-a -b -B -M -X -s) are ignored with a
// warning, and every action that changes the receiver or reads its stream is refused, naming the way out (stop gpsfeed,
// or give -p).  An explicit -p goes to that port as always, and so does ublox-init at boot, before gpsfeed starts and
// before its port exists.  A stale symlink left by a crashed gpsfeed is not usable (the pty is gone), and an open that
// fails later falls back to the receiver's own port (see actionSetup).  The checks make sure that what the link points
// at is a pty made by root, not some other device.
static slReturn chooseFeedPort(clientData_slOptions* cd, const state_slOptions* state) {

    cd->nmeaGiven = hasShortOption_slOptions('n', state);

    if (hasShortOption_slOptions('p', state))
        return makeOkReturn();

    const char* path = iniparser_getstring(gpsctlConf, "gpsfeed:query port", NULL);
    if (path == NULL || *path == '\0') return makeOkReturn();
    char* resolved = realpath(path, NULL);
    if (resolved == NULL) return makeOkReturn();
    struct stat st;
    bool ok = strncmp(resolved, "/dev/pts/", 9) == 0 && stat(resolved, &st) == 0 && S_ISCHR(st.st_mode) && st.st_uid == 0;
    free(resolved);
    if (!ok) return makeOkReturn();
    if (access(path, R_OK | W_OK) != 0) {
        fprintf(stderr, "Note: gpsfeed's query port \"%s\" could not be used (%s); using the receiver's own port\n",
                path, strerror(errno));
        return makeOkReturn();
    }

    // the query port is usable: see what was asked for...
    bool query = hasShortOption_slOptions('Q', state) || hasShortOption_slOptions('e', state)
                 || hasLongOption_slOptions("check_timing", state);
    static const char shortRefused[] = "n";
    static const char* longRefused[] = { "save_config", "reset", "factory_reset", "configure_for_timing",
                                         "satellites" };
    for (const char* c = shortRefused; *c; c++)
        if (hasShortOption_slOptions(*c, state))
            return makeErrorFmtMsgReturn(ERR_ROOT, "gpsfeed is running and owns the receiver's port, so -%c is not possible "
                                         "(only -Q, -e and --check_timing are, through its query port); stop gpsfeed first "
                                         "(sudo systemctl stop gpsfeed), or give -p with the receiver's own port", *c);
    for (size_t i = 0; i < ARRAY_SIZE(longRefused); i++)
        if (hasLongOption_slOptions(longRefused[i], state))
            return makeErrorFmtMsgReturn(ERR_ROOT, "gpsfeed is running and owns the receiver's port, so --%s is not possible "
                                         "(only -Q, -e and --check_timing are, through its query port); stop gpsfeed first "
                                         "(sudo systemctl stop gpsfeed), or give -p with the receiver's own port", longRefused[i]);
    static const char baudOpts[] = "abBMXs";
    if (!query) {
        // nothing to ask the query port, so a baud option on its own has nothing left to do: say so, rather than
        // silently going to the receiver's own port...
        for (const char* c = baudOpts; *c; c++)
            if (hasShortOption_slOptions(*c, state))
                return makeErrorFmtMsgReturn(ERR_ROOT, "gpsfeed is running and owns the receiver's port, so -%c is not possible "
                                             "(only -Q, -e and --check_timing are, through its query port); stop gpsfeed first "
                                             "(sudo systemctl stop gpsfeed), or give -p with the receiver's own port", *c);
        return makeOkReturn();
    }
    for (const char* c = baudOpts; *c; c++)
        if (hasShortOption_slOptions(*c, state))
            fprintf(stderr, "Warning: -%c is ignored, as gpsfeed's query port is used (the receiver's port is gpsfeed's)\n", *c);
    cd->port = path;
    cd->feedPort = true;
    return makeOkReturn();
}


// gpsctl takes no positional arguments, so any word left over after option processing means the command line was not
// understood.  Ignoring it silently made a mistyped command do nothing at all, and made "-e 5" (the optional argument
// must be attached: "-e5" or "--echo=5") run the echo without its argument, which means forever...
static slReturn  constrainNoExtras(const optionDef_slOptions* defs, const psloConfig* config, const state_slOptions* state) {

    const char* extra = firstUnusedArg_slOptions(state);
    if (extra != NULL)
        return makeErrorFmtMsgReturn(ERR_ROOT, "unexpected command-line argument \"%s\"", extra);

    return chooseFeedPort(config->clientData, state);
}


// Sync may only be specified if auto baud rate was NOT specified...
static slReturn  constrainSync(const optionDef_slOptions* defs, const psloConfig* config, const state_slOptions* state) {

    if (hasShortOption_slOptions('a', state))
        return makeErrorMsgReturn(ERR_ROOT, "-s, --sync may only be specified if -a, --autobaud is NOT specified");

    return makeOkReturn();
}


// JSON may only be specified if a query was specified...
static slReturn  constrainJSON(const optionDef_slOptions* defs, const psloConfig* config, const state_slOptions* state) {

    if (!hasShortOption_slOptions('Q', state))
        return makeErrorMsgReturn(ERR_ROOT, "-j, --json may only be specified if -Q, --query is also specified");

    return makeOkReturn();
}


// Baud may only be specified if auto baud rate was NOT specified...
static slReturn  constrainBaud(const optionDef_slOptions* defs, const psloConfig* config, const state_slOptions* state) {

    if (hasShortOption_slOptions('a', state))
        return makeErrorMsgReturn(ERR_ROOT, "-b, --baud may only be specified if -a, --autobaud is NOT specified");

    return makeOkReturn();
}


// Maxbaud may only be specified if auto baud rate was specified...
static slReturn  constrainMaxBaud(const optionDef_slOptions* defs, const psloConfig* config, const state_slOptions* state) {

    if (!hasShortOption_slOptions('a', state))
        return makeErrorMsgReturn(ERR_ROOT, "-X, --maxbaud may only be specified if -a, --autobaud is also specified");

    return makeOkReturn();
}


// The autobaud range must not be empty.  Either end may come from gpsctl.conf or from the command line, so say which...
static slReturn  constrainBaudRange(const optionDef_slOptions* defs, const psloConfig* config, const state_slOptions* state) {

    if (!hasShortOption_slOptions('a', state))
        return makeOkReturn();

    const clientData_slOptions* cd = config->clientData;
    if (cd->minBaud > cd->maxBaud)
        return makeErrorFmtMsgReturn(ERR_ROOT, "the minimum autobaud rate (%d, from %s) is above the maximum (%d, from %s)",
                cd->minBaud, hasShortOption_slOptions('M', state) ? "-M, --minbaud" : "gpsctl.conf or the default",
                cd->maxBaud, hasShortOption_slOptions('X', state) ? "-X, --maxbaud" : "gpsctl.conf or the default");

    return makeOkReturn();
}


// Minbaud may only be specified if auto baud rate was specified...
static slReturn  constrainMinBaud(const optionDef_slOptions* defs, const psloConfig* config, const state_slOptions* state) {

    if (!hasShortOption_slOptions('a', state))
        return makeErrorMsgReturn(ERR_ROOT, "-M, --minbaud may only be specified if -a, --autobaud is also specified");

    return makeOkReturn();
}


// Verbosity may only be specified if quiet was NOT specified...
static slReturn  constrainVerbosity(const optionDef_slOptions* defs, const psloConfig* config, const state_slOptions* state) {

    if (hasShortOption_slOptions('q', state))
        return makeErrorMsgReturn(ERR_ROOT, "-v, --verbosity d may only be specified if -q, --quiet is NOT specified");

    return makeOkReturn();
}


// The echo time may not be negative: actionEcho() would compute a deadline in the past, read nothing, and still
// report success...
static slReturn  constrainEchoSeconds(const optionDef_slOptions* defs, const psloConfig* config, const state_slOptions* state) {

    if (config->clientData->echoSeconds < 0)
        return makeErrorMsgReturn(ERR_ROOT, "-e, --echo may not be given a negative number of seconds");

    return makeOkReturn();
}

#define CD (config->clientData)
#define V0 (CD->verbosity >= 0)
#define V1 (CD->verbosity >= 1)
#define V2 (CD->verbosity >= 2)
#define V3 (CD->verbosity >= 3)


// Passive synchronizer for the first autobaud pass: listens, sending nothing, for a valid NMEA sentence.  It is given
// at most PASSIVE_LISTEN_MS (a receiver with NMEA on sends something every second or so), however long autoBaudRate()
// would allow, so a silent receiver doesn't make the pass slow.
#define PASSIVE_LISTEN_MS 1500
static slReturn passiveBaudRateSynchronizer(int fdPort, int maxTimeMs, int verbosity) {
    return nmeaBaudRateSynchronizer(fdPort, (maxTimeMs < PASSIVE_LISTEN_MS) ? maxTimeMs : PASSIVE_LISTEN_MS, verbosity);
}

// The rate the receiver is expected to be at, and belongs at: -B if it was given, else "baud rate" in gpsctl.conf, else 0
// (no expectation)...
static int expectedBaud(const clientData_slOptions* cd) {
    return (cd->newbaud > 0) ? cd->newbaud : cd->configBaud;
}


// Autobaud action function, which infers the GPS baud rate by trying to synchronize at various baud rates.
static slReturn actionAutoBaud(const optionDef_slOptions* defs, const psloConfig* config) {
    if (((clientData_slOptions*) config->clientData)->feedPort) return makeOkReturn();   // gpsfeed's port: no baud rate

    // first we figure out what synchronization type we're going to use...
    baudRateSynchronizer* synchronizer;
    clientData_slOptions* cd = config->clientData;
    switch (cd->syncMethod) {
        case syncASCII:
            synchronizer = asciiBaudRateSynchronizer;
            break;
        case syncNMEA:
            synchronizer = nmeaBaudRateSynchronizer;
            break;
        case syncUBX:
            synchronizer = ubxSynchronizer;
            break;
        default: return makeErrorFmtMsgReturn(ERR_ROOT, "invalid synchronization type: %d", cd->syncMethod);
    }

    if (V2) printf("Automatically determining baud rate...\n");

    // now we set the correct options (the first baud rate, 8 data bits, 1 stop bit, no parity)
    slReturn result = setTermOptions(cd->fdPort, cd->maxBaud, 8, 1, false, false);
    if (isErrorReturn(result)) {
        close(cd->fdPort);
        cd->fdPort = -1;
        return makeErrorMsgReturn(ERR_CAUSE(result), "Error when setting terminal options");
    }
    freeReturn(result);

    // Anything we send at the wrong baud rate is a burst of frame errors in the receiver, and a u-blox that sees more
    // than 100 of them switches its UART receiver off ("UART RX was disabled") for a few minutes, deaf even at the
    // right rate.  So for UBX, first listen at each rate, sending nothing, for the receiver's own NMEA, and poll only
    // at the rate where that is heard.  A receiver with NMEA off says nothing, and then we fall back to polling at
    // every rate...
    slReturn abResp = makeOkReturn();
    bool found = false;
    int expected = expectedBaud(cd);
    int firstBaud = expected;        // the rate the polling sweep tries first (0 for none)
    if (cd->syncMethod == syncUBX && expected > 0) {
        // The expected rate (-B, or "baud rate" in gpsctl.conf) is the likeliest, and works even when the receiver's NMEA output is off, which the
        // listening pass below can't tell.  Send one poll there: a miss costs the receiver one short message...
        if (V2) printf("Probing the expected %d baud with a single UBX poll first...\n", expected);
        abResp = autoBaudRate(cd->fdPort, expected, expected, expected, ubxProbe, 0);
        if (isOkReturn(abResp)) {
            found = true;
            if (V1) printf("Synchronized on %d baud...\n", expected);
        }
        else {
            if (V1) printf("No answer at %d baud; trying the other rates...\n", expected);
            freeReturn(abResp);
            abResp = NULL;
            firstBaud = 0;           // the sweep needn't poll there a second time
        }
    }
    if (!found && cd->syncMethod == syncUBX) {
        if (V2) printf("Listening for the receiver's NMEA output first (nothing is sent)...\n");
        abResp = autoBaudRate(cd->fdPort, cd->minBaud, cd->maxBaud, expected, passiveBaudRateSynchronizer, cd->verbosity);
        if (isOkReturn(abResp)) {
            // confirm with a poll, at what should now be the right rate...
            slReturn cfResp = ubxSynchronizer(cd->fdPort, 4000, cd->verbosity);
            if (isOkReturn(cfResp) && getReturnInfoBool(cfResp)) found = true;
            else if (V1) printf("Heard NMEA at %d baud but the receiver did not answer a UBX poll there; trying every rate...\n",
                                getReturnInfoInt32(abResp));
            freeReturn(cfResp);
        }
        else {
            if (V2) printf("Heard no NMEA output at any rate; polling at each rate instead...\n");
            freeReturn(abResp);
            abResp = NULL;  // (freed: testing or freeing it again would read a freed record)
        }
        if (!found && (abResp != NULL)) {
            freeReturn(abResp);
            abResp = NULL;
        }
        if (!found) {
            // the passive pass leaves the port at some rate; start the polling sweep from the top again...
            result = setTermOptions(cd->fdPort, cd->maxBaud, 8, 1, false, false);
            if (isErrorReturn(result)) {
                close(cd->fdPort);
                cd->fdPort = -1;
                return makeErrorMsgReturn(ERR_CAUSE(result), "Error when setting terminal options");
            }
            freeReturn(result);
        }
    }

    // now we do the actual work (unless the passive pass already found the rate)...
    if (!found) abResp = autoBaudRate(cd->fdPort, cd->minBaud, cd->maxBaud, firstBaud, synchronizer, cd->verbosity);
    if (isErrorReturn(abResp)) {
        close(cd->fdPort);
        cd->fdPort = -1;
        return makeErrorFmtMsgReturn(ERR_CAUSE(abResp), "problem while automatically determining baud rate");
    }
        
    // change the client data to reflect the detected baud rate...
    cd->baud = getReturnInfoInt32(abResp);
    freeReturn(abResp);

    // cross-check a UBX result: the receiver itself must report the rate we found.  Anything else answering on
    // the port (and re-setting its speed) can make autobaud settle on a rate the receiver isn't using...
    if (cd->syncMethod == syncUBX) {
        unsigned int reported = 0;
        slReturn gbResp = ubxGetUartBaudRate(cd->fdPort, &reported);
        if (isErrorReturn(gbResp)) {
            if (V1) fprintf(stderr, "Warning: could not confirm the detected baud rate with the receiver.\n");
            if (V2) printReturn(gbResp, true, false);
            freeReturn(gbResp);
        }
        else {
            freeReturn(gbResp);
            if (reported != (unsigned int) cd->baud) {
                close(cd->fdPort);
                cd->fdPort = -1;
                return makeErrorFmtMsgReturn(ERR_ROOT,
                        "autobaud found %d baud but the receiver reports %u: something else may be using the port",
                        cd->baud, reported);
            }
            if (V1) printf("Confirmed: the receiver reports %d baud.\n", cd->baud);
        }
    }

    // autoBaudRate() has already synchronized using the selected method; if that was UBX, remember
    // it so that the NMEA setup below does not synchronize a second time...
    if (cd->syncMethod == syncUBX)
        cd->ubxSynchronized = true;

    // now that the baud rate is known, apply the configured NMEA setting (best effort)...
    applyNMEASettingBestEffort(cd);

    return makeOkReturn();
}


// Baud action function, which sets the host's port to the specified baud rate.
static slReturn actionBaud(const optionDef_slOptions* defs, const psloConfig* config) {
    if (((clientData_slOptions*) config->clientData)->feedPort) return makeOkReturn();   // gpsfeed's port: no baud rate

    clientData_slOptions* cd = config->clientData;
    if (V2) printf("Setting baud rate to %d...\n", cd->baud);

    // now we set the correct options (the specified baud rate, 8 data bits, 1 stop bit, no parity)
    slReturn result = setTermOptions(cd->fdPort, cd->baud, 8, 1, false, false);
    if (isErrorReturn(result)) {
        close(cd->fdPort);
        cd->fdPort = -1;
        return makeErrorMsgReturn(ERR_CAUSE(result), "Error when setting terminal options");
    }
    freeReturn(result);

    // let the line go quiet before the first command: see waitForQuietLine()...
    slReturn quietResp = waitForQuietLine(cd->fdPort, QUIET_LINE_MS, QUIET_LINE_MAX_MS);
    if (isErrorReturn(quietResp)) {
        close(cd->fdPort);
        cd->fdPort = -1;
        return makeErrorMsgReturn(ERR_CAUSE(quietResp), "Error when waiting for the serial line to go quiet");
    }
    freeReturn(quietResp);

    // the port is now usable, so apply the configured NMEA setting (best effort)...
    applyNMEASettingBestEffort(cd);

    return makeOkReturn();
}


// Changes both the receiver's UART baud rate and the host's to the given rate (nothing is sent if the receiver is
// already there), and keeps our idea of the current rate in step with the port...
static slReturn changeBaudTo(clientData_slOptions* cd, int rate) {

    if (cd->verbosity >= 2) printf("Changing baud rate to %d...\n", rate);
    slReturn resp = ubxChangeBaudRate(cd->fdPort, (unsigned) rate, cd->verbosity);
    if (isErrorReturn(resp)) {
        // ubxChangeBaudRate() leaves the port at a rate it can be used at, so there is nothing to gain by closing it
        // here: that would only throw away a working port...
        return makeErrorMsgReturn(ERR_CAUSE(resp), "failed to change baud rate");
    }
    freeReturn(resp);

    // ubxChangeBaudRate() has verified the change, so keep our idea of the current baud rate in step with the port...
    cd->baud = rate;
    return makeOkReturn();
}


// New baud rate action function, which changes both the U-Blox GPS baud rate and the host baud rate.
static slReturn actionNewBaud(const optionDef_slOptions* defs, const psloConfig* config) {
    if (((clientData_slOptions*) config->clientData)->feedPort) return makeOkReturn();   // gpsfeed's port: no baud rate

    clientData_slOptions* cd = config->clientData;
    slReturn resp = changeBaudTo(cd, cd->newbaud);
    if (isErrorReturn(resp))
        return resp;
    freeReturn(resp);

    // the port is now usable at the new baud rate, so apply the configured NMEA setting (best effort)...
    applyNMEASettingBestEffort(cd);

    return makeOkReturn();
}


// Sync action function, which synchronizes serial port receiver with the data stream using the configured method.
static slReturn actionSync(const optionDef_slOptions* defs, const psloConfig* config) {
    if (((clientData_slOptions*) config->clientData)->feedPort) return makeOkReturn();   // gpsfeed's port: no baud rate

    clientData_slOptions* cd = config->clientData;
    slReturn ssResp = syncSerial(cd->syncMethod, cd);
    if (isErrorReturn(ssResp))
        return makeErrorMsgReturn(ERR_CAUSE(ssResp), "error while synchronizing on serial data");

    bool success = getReturnInfoBool(ssResp);
    freeReturn(ssResp);
    if (success) {
        // the link is usable, so apply the configured NMEA setting (best effort)...
        applyNMEASettingBestEffort(cd);
        return makeOkReturn();
    }
    else
        return makeErrorMsgReturn(ERR_ROOT, "failed to synchronize");
}


// Applies the NMEA on/off setting derived from the configuration file (or from -n), if one was
// given. The GPS can only be configured once the UBX link is usable, so this must not be called
// before the port has been synchronized (in particular, not from actionSetup).
static slReturn applyNMEASetting(clientData_slOptions* cd) {
    // If nmea flag is not explicitly 0 or 1 return without touching it
    //   so nmea enabled option 'enabled=statusquo' wouldn't change setting
    if (cd->nmea < 0 || cd->nmea > 1)
        return makeOkReturn();

    // don't repeat the same configuration if an earlier action already applied it successfully...
    if (cd->nmeaApplied)
        return makeOkReturn();

    // gpsfeed's query port only passes polls, so the receiver's NMEA setting stays as it is...
    // However the port was chosen, -p included; an explicit -n is still sent, and refused there...
    if (cd->queryPort && !cd->nmeaGiven) {
        if (cd->verbosity >= 3) printf("%s\n", "Leaving the GPS's NMEA setting alone, as gpsfeed's query port is used...");
        return makeOkReturn();
    }

    slReturn resp = ubxSetNMEAData(cd->fdPort, cd->verbosity, cd->nmea);
    if (isErrorReturn(resp))
        return makeErrorFmtMsgReturn(ERR_CAUSE(resp), "failed to turn NMEA data %s", cd->nmea ? "on" : "off");
    freeReturn(resp);
    cd->nmeaApplied = true;
    return makeOkReturn();
}


// Synchronizes with the GPS and, once the link is usable, applies the configured NMEA setting.
// A timeout is reported by syncSerial() as Ok with a false info value, so that case is treated
// as an error here rather than falling through to send commands over an unusable link.
static slReturn syncAndApplyNMEA(clientData_slOptions* cd) {
    // A timeout may just mean the GPS was busy or the first bytes were garbled, so retry twice (three
    // attempts in all) before giving up.  A real error is not retried...
    slReturn usResp = syncSerial(syncUBX, cd);
    for (int retry = 0; retry < 2 && !isErrorReturn(usResp) && !getReturnInfoBool(usResp); retry++) {
        if (cd->verbosity >= 1) printf("UBX synchronization timed out, retrying (%d of 2)...\n", retry + 1);
        freeReturn(usResp);
        usResp = syncSerial(syncUBX, cd);
    }
    if (isErrorReturn(usResp))
        return makeErrorMsgReturn(ERR_CAUSE(usResp), "could not synchronize UBX protocol");
    if (!getReturnInfoBool(usResp)) {
        freeReturn(usResp);
        return makeErrorMsgReturn(ERR_ROOT, "could not synchronize UBX protocol with GPS");
    }

    // apply the NMEA setting, then release the synchronization result...
    slReturn applyResp = applyNMEASetting(cd);
    freeReturn(usResp);
    return applyResp;
}


// Synchronizes with the GPS and applies the configured NMEA setting, but reports any failure as a
// warning instead of an error.  Used by actions that benefit from NMEA data being enabled but that
// should not fail merely because the GPS could not be configured (for example, echo or baud setup).
static void applyNMEASettingBestEffort(clientData_slOptions* cd) {
    // If nmea flag is not explicitly 0 or 1 return without touching it, so that the "statusquo"
    // setting does not cause a needless synchronization attempt.
    if (cd->nmea < 0 || cd->nmea > 1)
        return;
    slReturn resp = syncAndApplyNMEA(cd);
    if (isErrorReturn(resp) && (cd->verbosity >= 1))
        printReturn(resp, true, false);
    freeReturn(resp);
}


// NMEA action function, which turns NMEA data on or off on the U-Blox GPS.
static slReturn  actionNMEA(const optionDef_slOptions* defs, const psloConfig* config) {
    return syncAndApplyNMEA(config->clientData);
}


// Query action function, which queries the U-Blox GPS for the specified data.
static slReturn  actionQuery(const optionDef_slOptions* defs, const psloConfig* config) {

    clientData_slOptions* cd = config->clientData;
    slReturn usResp = syncAndApplyNMEA(cd);
    if (isErrorReturn(usResp))
        return usResp;
    freeReturn(usResp);

    slReturn resp;
    switch (cd->queryType) {

        case fixQuery:       resp = doFixQuery(cd); break;
        case versionQuery:   resp = doVersionQuery(cd); break;
        case configQuery:    resp = doConfigQuery(cd); break;
        case satelliteQuery: resp = doSatelliteQuery(cd); break;
        case hardwareQuery:  resp = doHardwareQuery(cd); break;

        default: return makeErrorFmtMsgReturn(ERR_ROOT, "invalid query type: %d", cd->queryType);
    }
    if (isErrorReturn(resp))
        return makeErrorMsgReturn(ERR_CAUSE(resp), "problem executing GPS query");
    freeReturn(resp);
    return makeOkReturn();
}


// Save configuration action function, which saves the current U-Blox GPS configuration (ports, messages, navigation,
// receiver manager and antenna settings) to battery-backed RAM, and to flash, EEPROM and SPI flash if the module has them.
static slReturn  actionSaveConfig(const optionDef_slOptions* defs, const psloConfig* config) {

    // make sure we're synchronized...
    clientData_slOptions* cd = config->clientData;
    slReturn usResp = syncAndApplyNMEA(cd);
    if (isErrorReturn(usResp))
        return usResp;
    freeReturn(usResp);

    // save the GPS configuration...
    slReturn uscResp = ubxSaveConfig(cd->fdPort, cd->verbosity);
    if (isErrorReturn(uscResp))
        return makeErrorMsgReturn(ERR_CAUSE(uscResp), "problem saving GPS configuration");
    freeReturn(uscResp);

    return makeOkReturn();
}


// Reset action function, which resets U-Blox GPS via a software-provoked hardware reset.
static slReturn  actionReset(const optionDef_slOptions* defs, const psloConfig* config) {

    // make sure we're synchronized...
    clientData_slOptions* cd = config->clientData;
    slReturn usResp = syncAndApplyNMEA(cd);
    if (isErrorReturn(usResp))
        return usResp;
    freeReturn(usResp);

    // reset the GPS...
    slReturn urResp = ubxReset(cd->fdPort, cd->verbosity);
    if (isErrorReturn(urResp))
        return makeErrorMsgReturn(ERR_CAUSE(urResp), "problem resetting the GPS");
    freeReturn(urResp);

    // the reset may restore the receiver's default port and NMEA configuration, so anything we
    // previously applied is no longer known to be in effect...
    cd->ubxSynchronized = false;
    cd->nmeaApplied = false;

    return makeOkReturn();
}


// Factory reset action function, which sets the GPS back to its factory defaults (and so back to 9600 baud)...
static slReturn  actionFactoryReset(const optionDef_slOptions* defs, const psloConfig* config) {

    // make sure we're synchronized...
    clientData_slOptions* cd = config->clientData;
    slReturn usResp = syncAndApplyNMEA(cd);
    if (isErrorReturn(usResp))
        return usResp;
    freeReturn(usResp);

    // restore the factory defaults, which leaves the receiver at its default rate...
    slReturn frResp = ubxFactoryReset(cd->fdPort, cd->verbosity);
    if (isErrorReturn(frResp)) {
        // we don't know what state the link is in, so don't carry on as if it were usable...
        cd->ubxSynchronized = false;
        cd->nmeaApplied = false;
        return makeErrorMsgReturn(ERR_CAUSE(frResp), "problem restoring the GPS to its factory defaults");
    }
    freeReturn(frResp);

    // the port is now at the receiver's default rate, and nothing we applied before is in effect any more...
    cd->baud = ubxFactoryBaud();
    cd->ubxSynchronized = true;
    cd->nmeaApplied = false;
    return makeOkReturn();
}


// Configure for timing action function, which configures the GPS for maximum timing accuracy...
static slReturn actionConfigForTiming(const optionDef_slOptions* defs, const psloConfig* config) {

    // make sure we're synchronized...
    clientData_slOptions* cd = config->clientData;
    slReturn usResp = syncAndApplyNMEA(cd);
    if (isErrorReturn(usResp))
        return usResp;
    freeReturn(usResp);

    // warn if this isn't a receiver we know...
    warnIfNotM8(cd, NULL);

    // "baud rate" in gpsctl.conf says where the receiver belongs, so move it there (-B, if given, has already done
    // that, as its action comes first; nothing is sent if the receiver is already at the rate)...
    if (cd->configBaud > 0 && cd->newbaud == 0) {
        slReturn cbResp = changeBaudTo(cd, cd->configBaud);
        if (isErrorReturn(cbResp))
            return cbResp;
        freeReturn(cbResp);
    }

    // configure the GPS...
    slReturn ucftResp = ubxConfigForTiming(cd->fdPort, cd->verbosity);
    if (isErrorReturn(ucftResp))
        return makeErrorMsgReturn(ERR_CAUSE(ucftResp), "problem configuring the GPS for timing");
    freeReturn(ucftResp);

    return makeOkReturn();

}

// Check timing action function, which compares the GPS with the timing settings in gpsctl.conf and looks at its live
// time state.  Every result is printed (unless quiet); any failed check makes the run fail, so scripts can test it...
static slReturn actionCheckTiming(const optionDef_slOptions* defs, const psloConfig* config) {

    // make sure we're synchronized...
    clientData_slOptions* cd = config->clientData;
    slReturn usResp = syncAndApplyNMEA(cd);
    if (isErrorReturn(usResp))
        return usResp;
    freeReturn(usResp);

    // run the checks...
    ubxCheck checks[UBX_MAX_TIMING_CHECKS];
    int numChecks = 0;
    slReturn ctResp = ubxCheckTiming(cd->fdPort, cd->verbosity, checks, &numChecks);
    if (isErrorReturn(ctResp))
        return makeErrorMsgReturn(ERR_CAUSE(ctResp), "problem checking the GPS for timing");
    freeReturn(ctResp);

    // report them...
    int passed = 0, failed = 0, skipped = 0;
    for (int i = 0; i < numChecks; i++) {
        const char* label = "PASS";
        if (checks[i].status == CHECK_FAIL) { label = "FAIL"; failed++; }
        else if (checks[i].status == CHECK_SKIP) { label = "SKIP"; skipped++; }
        else passed++;
        printf("%s  %s: %s\n", label, checks[i].name, checks[i].detail);
    }
    printf("Timing check: %d passed, %d failed, %d skipped\n", passed, failed, skipped);
    if (failed > 0)
        return makeErrorFmtMsgReturn(ERR_ROOT, "timing check failed: %d of %d checks failed", failed, numChecks);

    return makeOkReturn();
}

// Configure Satellites only...
static slReturn actionConfigSatellites(const optionDef_slOptions* defs, const psloConfig* config) {

    // make sure we're synchronized...
    clientData_slOptions* cd = config->clientData;
    slReturn usResp = syncAndApplyNMEA(cd);
    if (isErrorReturn(usResp))
        return usResp;
    freeReturn(usResp);

    // warn if this isn't a receiver we know...
    warnIfNotM8(cd, NULL);

    // configure the GPS...
    slReturn ucftResp = ubxConfigSatellites(cd->fdPort, cd->verbosity);
    if (isErrorReturn(ucftResp))
        return makeErrorMsgReturn(ERR_CAUSE(ucftResp), "problem configuring the GPS satellites");
    freeReturn(ucftResp);

    return makeOkReturn();

}

// Echo action function, which echoes NMEA data to stdout for a configurable period of time.
// The receiver's output can hold UBX frames (NAV-PVT, which gpsfeed asks for, or anything enabled in it), which are
// binary, so they are left out of the echo.  A frame is held back until it is complete and its checksum is right; bytes
// that turn out not to be a frame (no 0x62 after the 0xB5, a length over ECHO_UBX_MAX, a bad checksum) are printed as
// they came.  A frame cut short by the end of the echo is dropped.
#define ECHO_UBX_MAX 1024
typedef struct { unsigned char hold[ECHO_UBX_MAX + 8]; size_t n; } echoState;

static void echoFlush(echoState* e) {
    for (size_t i = 0; i < e->n; i++) printf("%c", e->hold[i]);
    e->n = 0;
}

static void echoByte(echoState* e, unsigned char c) {
    if (e->n == 0) {
        if (c == 0xB5) e->hold[e->n++] = c;
        else printf("%c", c);
        return;
    }
    if (e->n == 1 && c != 0x62) {               // not a frame start after all; c may start another
        echoFlush(e);
        echoByte(e, c);
        return;
    }
    e->hold[e->n++] = c;
    if (e->n == 6) {
        size_t len = e->hold[4] | ((size_t) e->hold[5] << 8);
        if (len > ECHO_UBX_MAX) echoFlush(e);
        return;
    }
    if (e->n >= 8) {
        size_t len = e->hold[4] | ((size_t) e->hold[5] << 8);
        if (e->n == len + 8) {
            unsigned char a = 0, b = 0;
            for (size_t i = 2; i < e->n - 2; i++) { a += e->hold[i]; b += a; }
            if (a == e->hold[e->n - 2] && b == e->hold[e->n - 1]) e->n = 0;   // a good frame: drop it
            else echoFlush(e);
        }
    }
}

static slReturn  actionEcho(const optionDef_slOptions* defs, const psloConfig* config) {

    if (V2) printf("Starting echo...\n");
    clientData_slOptions* cd = config->clientData;
    echoState echo = { .n = 0 };

    // make sure NMEA data is enabled before we try to echo it (best effort)...
    applyNMEASettingBestEffort(cd);

    // an echo of nothing is a puzzle, so say why it may be one.  Ask the receiver: the configuration file may have been
    // changed since the receiver was last set up.  If it doesn't answer, say nothing...
    bool nmeaOn = true;
    slReturn nmeaResp = ubxGetNMEAData(cd->fdPort, &nmeaOn);
    if (isOkReturn(nmeaResp) && !nmeaOn)
        fprintf(stderr, "Note: NMEA output is off on the receiver, so there may be no NMEA to echo\n");
    freeReturn(nmeaResp);

    // figure out our timing...
    long long startTime = currentTimeMs();
    long long maxEchoMS = 1000LL * cd->echoSeconds;

    while ((cd->echoSeconds == 0) || ((currentTimeMs() - startTime) < maxEchoMS)) {
        slReturn rscResp = readSerialChar(cd->fdPort, 1000);
        if (isErrorReturn(rscResp))
            return makeErrorMsgReturn(ERR_CAUSE(rscResp), "couldn't read character while echoing");
        if (isWarningReturn(rscResp)) {
            freeReturn(rscResp);
            continue;  // we timed out; just try again...
        }
        int c = getReturnInfoChar(rscResp);
        freeReturn(rscResp);
        if (c >= 0) echoByte(&echo, (unsigned char) c);

        // stdout is only line-buffered on a terminal; redirected to a pipe or a file it is block-buffered, and an echo
        // that runs for a long time (or forever) would show nothing until the buffer filled up or the program exited,
        // so push each line out as soon as it is complete...
        if (c == '\n') fflush(stdout);
    }

    if (V2) printf("\nEnding echo...\n"); else printf("\n");

    return makeOkReturn();
}


// Quiet action function, which simply sets verbosity to zero.
static slReturn  actionQuiet(const optionDef_slOptions* defs, const psloConfig* config) {
    clientData_slOptions* cd = config->clientData;
    cd->verbosity = 0;
    return makeOkReturn();
}

// Opens the port named by cd->port and puts it into raw 8N1 mode, so that no echo, canonical processing, or line
// editing gets between us and the protocols.  If no baud rate was specified, the port's current rate is kept: that is
// best-effort, so that an autobaud run can still proceed if the current rate is unusual.
// True if the given port is gpsfeed's query port ([gpsfeed] query port in gpsctl.conf), however it was named.
static bool isQueryPort(const char* port) {
    const char* query = iniparser_getstring(gpsctlConf, "gpsfeed:query port", NULL);
    if ((query == NULL) || (*query == '\0')) return false;
    char* a = realpath(port, NULL);
    char* b = realpath(query, NULL);
    bool same = (a != NULL) && (b != NULL) && (strcmp(a, b) == 0);
    free(a);
    free(b);
    return same;
}


// Programs talking to gpsfeed's query port at the same time would read each other's replies, so each one locks it and
// the next waits its turn.  The lock goes when the port is closed.  A holder that never lets go (an echo, say) is only
// waited for so long, and then we give up: two readers would each get only some of the bytes, and spoil both.
// It is tried every couple of milliseconds: a program run over and over leaves only a few between one run letting
// go and the next taking the lock, and a waiter that looks less often than that can miss every one.
#define QUERY_LOCK_WAIT_MS 5000
#define QUERY_LOCK_RETRY_MS 2
static bool lockQueryPort(int fd) {
    struct timespec pause = {0, QUERY_LOCK_RETRY_MS * 1000000L}, start, now;
    clock_gettime(CLOCK_MONOTONIC, &start);
    while (flock(fd, LOCK_EX | LOCK_NB) != 0) {
        clock_gettime(CLOCK_MONOTONIC, &now);
        if ((now.tv_sec - start.tv_sec) * 1000 + (now.tv_nsec - start.tv_nsec) / 1000000 >= QUERY_LOCK_WAIT_MS) {
            return false;
        }
        nanosleep(&pause, NULL);
    }
    return true;
}


static slReturn openSerialPort(const psloConfig* config) {

    clientData_slOptions* cd = config->clientData;

    // another process using the port (gpsd, say) answers our polls and changes the port's speed, so what we see
    // can't be trusted; refuse unless told otherwise.  gpsfeed's query port is taken in turns instead (see below)...
    bool queryPort = isQueryPort(cd->port);
    cd->queryPort = queryPort;
    if (!cd->sharedPort && !queryPort) {
        slReturn shResp = checkSerialPortNotShared(cd->port);
        if (isErrorReturn(shResp))
            return shResp;
        freeReturn(shResp);
    }

    int fdPort = open(cd->port, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fdPort < 0)
        return makeErrorFmtMsgReturn(ERR_ROOT, "can't open \"%s\": %s", cd->port, strerror(errno));

    // wait for our turn before reading or setting anything...
    if (queryPort && !lockQueryPort(fdPort)) {
        close(fdPort);
        cd->queryBusy = true;
        return makeErrorFmtMsgReturn(ERR_ROOT, "gpsfeed's query port \"%s\" is still in use after %d s (by an echo, perhaps); "
                                     "try again later", cd->port, QUERY_LOCK_WAIT_MS / 1000);
    }

    // stuff our file descriptor in place...
    cd->fdPort = fdPort;
    if (V2) printf("Serial port (\"%s\") open...\n", cd->port);

    // if we have no baud rate yet, keep whatever rate the port is already using...
    int baud = cd->baud;
    if (baud == 0) {
        speedInfo si;
        slReturn gsiResp = getSpeedInfo(fdPort, &si);
        if (isErrorReturn(gsiResp)) {
            if (V2) printReturn(gsiResp, true, false);
            freeReturn(gsiResp);
        }
        else baud = si.baudRate;
    }

    // this is best-effort too, so that an autobaud run can still proceed if the port won't take these options...
    if (baud != 0) {
        slReturn stoResp = setTermOptions(fdPort, baud, 8, 1, false, false);
        if (isErrorReturn(stoResp)) {
            if (V2) printReturn(stoResp, true, false);
            freeReturn(stoResp);
        }
    }

    if (V2) printf("Serial port open and configured...\n");
    return makeOkReturn();
}


// Setup action function, which opens and configures the serial port.
static slReturn actionSetup(const optionDef_slOptions* defs, const psloConfig* config) {
    clientData_slOptions* cd = config->clientData;

    // --validate reads a file and nothing else; there is no port to open...
    if (cd->validate) return makeOkReturn();

    // gpsfeed's query port, if one was chosen: when it can't be opened (nobody home, or no permission) fall back to the
    // receiver's own port, and say so on stderr so that -j output stays clean...
    if (cd->feedPort) {
        slReturn feedResp = openSerialPort(config);
        if (isOkReturn(feedResp)) {
            freeReturn(feedResp);
            if (cd->verbosity >= 2)
                printf("Using gpsfeed's query port (-p %s to use the receiver's own port)\n",
                       iniparser_getstring(gpsctlConf, "gpsctl:port", "/dev/serial0"));
            return makeOkReturn();
        }
        // a busy query port means gpsfeed is running, so its receiver's port is not for us either...
        if (cd->queryBusy) return feedResp;
        fprintf(stderr, "Note: gpsfeed's query port \"%s\" could not be used (%s); using the receiver's own port\n",
                cd->port, getReturnMsg(feedResp));
        freeReturn(feedResp);
        cd->feedPort = false;
        cd->port = NULL;
    }

    if (cd->port == NULL) {
        cd->port = iniparser_getstring(gpsctlConf, "gpsctl:port", "/dev/serial0");
        slReturn vsd = verifySerialDevice(cd->port);
        if (isErrorReturn(vsd)) {
            fprintf(stderr, "Error: device \"%s\" is not a terminal\n", cd->port);
            exit(EXIT_FAILURE);
        }
    }

    // first we try opening the device for the port...
    slReturn openResp = openSerialPort(config);
    if (isErrorReturn(openResp)) {
        fprintf(stderr, "Error: %s\n", getReturnMsg(openResp));
        exit(1);
    }
    freeReturn(openResp);

    // NOTE: NMEA configuration is deliberately not applied here. This runs before any baud
    // rate or autobaud option, so the UBX link is not yet usable. It is applied by the
    // individual actions once synchronization has succeeded.
    return makeOkReturn();
}


// Teardown action function, which closes the serial port.
static slReturn actionTeardown(const optionDef_slOptions* defs, const psloConfig* config) {

    clientData_slOptions* cd = config->clientData;
    if (cd->fdPort >= 0) close(cd->fdPort);
    cd->fdPort = -1;
    return makeOkReturn();
}


// How long to wait for a serial device to come back after it has gone away, and how often to look for it...
#define SERIAL_RETURN_MS   5000
#define SERIAL_LOOK_MS      200


// Waits for the serial device to become usable again, then opens it and puts it back into the mode that
// openSerialPort() establishes.  The old file descriptor is hung up for good, so it is closed first: no amount of
// flushing or reconfiguring can bring it back.  An open that succeeds is not enough on its own, either: while a device
// is going away its node can linger long enough to be opened, and the port it hands back is just as dead, so the new
// descriptor has to pass the same test before the device can be said to have come back.
static slReturn reopenSerialPort(const psloConfig* config) {

    clientData_slOptions* cd = config->clientData;

    if (cd->fdPort >= 0) close(cd->fdPort);
    cd->fdPort = -1;

    long long deadline = currentTimeMs() + SERIAL_RETURN_MS;
    while (true) {

        slReturn openResp = openSerialPort(config);
        if (isOkReturn(openResp)) {
            freeReturn(openResp);
            if (!portHungUp(cd->fdPort)) return makeOkReturn();
            if (V2) printf("Serial port (\"%s\") opened but is still hung up...\n", cd->port);
            if (cd->fdPort >= 0) close(cd->fdPort);
            cd->fdPort = -1;
        }

        if (currentTimeMs() >= deadline) {
            if (isErrorReturn(openResp))
                return makeErrorMsgReturn(ERR_CAUSE(openResp), "serial device did not come back");
            freeReturn(openResp);
            return makeErrorMsgReturn(ERR_ROOT, "serial device is still hung up");
        }

        freeReturn(openResp);
        sleep_ns(SERIAL_LOOK_MS * 1000 * 1000);
    }
}


// Recovery function for the action phase.  When an action fails because the serial port is no longer usable (it has
// been hung up, because the device went away, or the action closed it behind us), wait for the device to come back,
// reopen it, and ask for the action to be tried again.  Anything else is left alone: a warning says that the
// original error stands, because reopening the port would not help it.
static slReturn actionRecover(const optionDef_slOptions* defs, const psloConfig* config) {

    clientData_slOptions* cd = config->clientData;

    // only a port that is no longer usable can be helped by reopening it...
    if (!portHungUp(cd->fdPort)) {
        if (V2) printf("Serial port (\"%s\") is still usable, so not reopening it...\n", cd->port);
        return makeWarningReturn();
    }

    if (V1) printf("Serial port (\"%s\") is not usable, reopening it...\n", cd->port);

    slReturn reopenResp = reopenSerialPort(config);
    if (isErrorReturn(reopenResp))
        return makeErrorMsgReturn(ERR_CAUSE(reopenResp), "serial port is not usable and could not be reopened");
    freeReturn(reopenResp);

    // Whatever we knew about the link is stale: the device may have reset, and the receiver's configuration is
    // whatever it saved, so the UBX synchronization has to be re-established, and the NMEA setting re-applied,
    // before either can be trusted again...
    cd->ubxSynchronized = false;
    cd->nmeaApplied = false;

    if (V1) printf("Serial port (\"%s\") reopened, retrying...\n", cd->port);
    return makeOkReturn();
}


static optionDef_slOptions* getOptionDefs(clientData_slOptions* clientData) {

    optionDef_slOptions echoDef = {
            1, "echo", 'e', argOptional,                                        // max, long, short, arg
            parseInt, (void*) &clientData->echoSeconds, 0,                      // parser, ptrArg, intArg
            constrainEchoSeconds,                                               // constrainer
            actionEcho,                                                         // action
            "seconds",                                                          // argument name
            "echo human-readable GPS data to stdout for the given time (0 or unspecified means forever)"
    };

    optionDef_slOptions portDef = {
            1, "port", 'p', argRequired,                                        // max, long, short, arg
            parsePort, (void *) &clientData->port, 0,                           // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            NULL,                                                               // action
            "device",                                                           // argument name
            "specify the port device (default is '/dev/serial0', or [gpsctl] port in gpsctl.conf); while gpsfeed is running, its query "
            "port ([gpsfeed] query port) is used instead, for -Q, -e and --check_timing only, unless -p is given"
    };

    optionDef_slOptions autobaudDef = {
            1, "autobaud", 'a', argOptional,                                    // max, long, short, arg
            parseSyncMethod, NULL, 0,                                           // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            actionAutoBaud,                                                     // action
            "method",                                                           // argument name
            "infer baud rate using ascii, nmea, ubx data (default is ubx)"
    };


    optionDef_slOptions verboseDef = {
            2, "verbose", 'v', argNone,                                         // max, long, short, arg
            parseCount, (void*) &clientData->verbosity, 0,                      // parser, ptrArg, intArg
            constrainVerbosity,                                                 // constrainer
            NULL,                                                               // action
            NULL,                                                               // argument name
            "get verbose messages"
    };


    optionDef_slOptions quietDef = {
            1, "quiet", 'q', argNone,                                           // max, long, short, arg
            NULL, NULL, 0,                                                      // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            actionQuiet,                                                        // action
            NULL,                                                               // argument name
            "suppress normal output"
    };


    optionDef_slOptions jsonDef = {
            3, "json", 'j', argNone,                                            // max, long, short, arg
            parseFlag, (void*) &clientData->json, 1,                            // parser, ptrArg, intArg
            constrainJSON,                                                      // constrainer
            NULL,                                                               // action
            NULL,                                                               // argument name
            "select JSON query output"
    };


    optionDef_slOptions sharedPortDef = {
            1, "shared_port", 0, argNone,                                       // max, long, short, arg
            parseFlag, (void*) &clientData->sharedPort, 1,                      // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            NULL,                                                               // action
            NULL,                                                               // argument name
            "allow use of a serial port that another process has open"
    };


    optionDef_slOptions baudDef = {
            1, "baud", 'b', argRequired,                                        // max, long, short, arg
            parseBaud, (void*) &clientData->baud, 0,                            // parser, ptrArg, intArg
            constrainBaud,                                                      // constrainer
            actionBaud,                                                         // action
            "baud rate",                                                        // argument name
            "specify different host baud rate; any standard rate is allowed"
    };


    optionDef_slOptions minBaudDef = {
            1, "minbaud", 'M', argRequired,                                     // max, long, short, arg
            parseBaud, (void*) &clientData->minBaud, 0,                         // parser, ptrArg, intArg
            constrainMinBaud,                                                   // constrainer
            NULL,                                                               // action
            "baud rate",                                                        // argument name
            "specify minimum baud rate for autobaud (default is '9600', or \"autobaud minimum\" in gpsctl.conf); any standard rate is allowed"
    };


    optionDef_slOptions maxBaudDef = {
            1, "maxbaud", 'X', argRequired,                                     // max, long, short, arg
            parseBaud, (void*) &clientData->maxBaud, 0,                         // parser, ptrArg, intArg
            constrainMaxBaud,                                                   // constrainer
            NULL,                                                               // action
            "baud rate",                                                        // argument name
            "specify maximum baud rate for autobaud (default is '921600', or \"autobaud maximum\" in gpsctl.conf); any standard rate is allowed"
    };


    optionDef_slOptions newbaudDef = {
            1, "newbaud", 'B', argRequired,                                     // max, long, short, arg
            parseBaud, (void*) &clientData->newbaud, 0,                         // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            actionNewBaud,                                                      // action
            "baud rate",                                                        // argument name
            "change the U-Blox and host baud rates to the specified standard rate, from the rate given by -b or found by -a (with -a, that rate is also tried first); overrides \"baud rate\" in gpsctl.conf, which only --configure_for_timing applies"
    };

    optionDef_slOptions queryOptionDef = {
            1, "query", 'Q', argRequired,                                       // max, long, short, arg
            parseQuery, NULL, 0,                                                // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            actionQuery,                                                        // action
            "query type",                                                       // argument name
            "query the GPS for info (see \"Query types\" below); while gpsfeed is running this goes through its query port"
    };

    optionDef_slOptions nmeaDef = {
            1, "nmea", 'n', argRequired,                                        // max, long, short, arg
            parseBool, (void*) &clientData->nmea, 0,                            // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            actionNMEA,                                                         // action
            "yes/no",                                                           // argument name
            "configure whether the GPS sends NMEA data to the serial port (see \"Yes or no values\" below)"
    };

    optionDef_slOptions syncDef = {
            1, "sync", 's', argOptional,                                        // max, long, short, arg
            parseSyncMethod, NULL, 0,                                           // parser, ptrArg, intArg
            constrainSync,                                                      // constrainer
            actionSync,                                                         // action
            "method",                                                           // argument name
            "synchronize using ascii, nmea, ubx data (default is ubx)"
    };

    optionDef_slOptions saveConfigDef = {
            1, "save_config", 0, argNone,                                       // max, long, short, arg
            NULL, NULL, 0,                                                      // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            actionSaveConfig,                                                   // action
            NULL,                                                               // argument name
            "save the GPS configuration to battery-backed RAM, and to flash, EEPROM and SPI flash if the module has them"
    };

    optionDef_slOptions resetDef = {
            1, "reset", 0, argNone,                                             // max, long, short, arg
            NULL, NULL, 0,                                                      // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            actionReset,                                                        // action
            NULL,                                                               // argument name
            "reset the GPS"
    };

    optionDef_slOptions factoryResetDef = {
            1, "factory_reset", 0, argRequired,                                 // max, long, short, arg
            parseFactoryConfirm, NULL, 0,                                       // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            actionFactoryReset,                                                 // action
            "yes",                                                              // argument name
            "restore the GPS to its factory defaults, erasing its saved configuration; the GPS goes back to 9600 baud"
    };

    optionDef_slOptions checkTimingDef = {
            1, "check_timing", 0, argNone,                                      // max, long, short, arg
            NULL, NULL, 0,                                                      // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            actionCheckTiming,                                                  // action
            NULL,                                                               // argument name
            "check that the GPS matches the timing settings in gpsctl.conf and has a valid, accurate time; exits with an error if not"
    };

    optionDef_slOptions validateDef = {
            1, "validate", 0, argOptional,                                      // max, long, short, arg
            parseValidate, NULL, 0,                                             // parser, ptrArg, intArg
            constrainValidate,                                                  // constrainer
            actionValidate,                                                     // action
            "file",                                                             // argument name
            "check a configuration file (--validate=<file>, or the one gpsctl would read) without using the receiver: reports unknown or misspelt sections and entries, entries that are missing or given twice, bad values and settings that contradict each other; exits with an error if there are errors"
    };

    optionDef_slOptions configDef = {
            1, "config", 'c', argRequired,                                      // max, long, short, arg
            parseConfigPath, NULL, 0,                                           // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            NULL,                                                               // action
            "file",                                                             // argument name
            "configuration file (default $GPSCTL_CONF, else /etc/gpsctl.conf)"
    };

    optionDef_slOptions configureForTimingDef = {
            1, "configure_for_timing", 0, argNone,                              // max, long, short, arg
            NULL, NULL, 0,                                                      // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            actionConfigForTiming,                                              // action
            NULL,                                                               // argument name
            "configure the GPS for maximum timing precision"
    };

   optionDef_slOptions configureSatellitesDef = {
            1, "satellites", 0, argNone,                                        // max, long, short, arg
            NULL, NULL, 0,                                                      // parser, ptrArg, intArg
            NULL,                                                               // constrainer
            actionConfigSatellites,                                             // action
            NULL,                                                               // argument name
            "configure the GPS Satellites only"
    };

    optionDef_slOptions optionDefs[] = {

            // initialization elements...
            verboseDef,
            quietDef,
            configDef,
            portDef,
            jsonDef,
            sharedPortDef,
            autobaudDef,
            baudDef,
            minBaudDef,
            maxBaudDef,

            // all the above MUST come before those below, or port won't be initialized correctly...
            syncDef,
            factoryResetDef,
            newbaudDef,
            nmeaDef,
            queryOptionDef,
            configureSatellitesDef,
            configureForTimingDef,
            checkTimingDef,
            validateDef,
            saveConfigDef,
            resetDef,
            echoDef,
            { 0 }  // terminator; MUST be at the end of this list...
    };

    // allocate memory for our option definitions, and copy them in...
    int numDefs = ARRAY_SIZE(optionDefs);
    optionDef_slOptions* result = safeMalloc(sizeof(optionDefs));
    for (int i = 0; i < numDefs; i++)
        result[i] = optionDefs[i];

    return result;
}

static char* exampleText =
    "Additional information:\n"
    "\n"
    "  Query types:\n"
    "    fix         returns position, altitude, time and time pulse information\n"
    "    version     returns hardware and software version of the GPS\n"
    "    config      returns GPS configuration information\n"
    "    satellites  returns currently visible satellite information from the GPS\n"
    "    hardware    returns antenna, interference (jamming), noise and gain information from the GPS\n"
    "\n"
    "  Yes or no values:\n"
    "    yes         indicated by an initial character of 'y', 'Y', 't', 'T', or '1', or by 'on'\n"
    "    no          indicated by anything else\n"
    "\n"
    "Examples:\n"
    "   gpsctl --port=/dev/serial1 --baud 9600 --echo=5\n"
    "      Selects the serial port \"/dev/serial1\", sets the host serial port baud rate to 9600, and\n"
    "      echoes any received characters (presumably NMEA data) to stdout.\n"
    "   gpsctl -p /dev/serial1 -b 9600 -e=5\n"
    "      Exactly the same as the preceding example, using short options.\n"
    "";


// What --version prints besides the number: when and for what this binary was built.  build.sh and CMake pass the build
// time in UTC as GPSCTL_BUILD_DATE (both honour SOURCE_DATE_EPOCH); without it a plain gcc build says "unknown" rather
// than embedding the compiler's __DATE__ and __TIME__, so that the binary does not change from build to build...
#if defined(__aarch64__)
#define BUILD_ARCH "aarch64"
#elif defined(__arm__)
#define BUILD_ARCH "arm"
#elif defined(__x86_64__)
#define BUILD_ARCH "x86_64"
#elif defined(__i386__)
#define BUILD_ARCH "x86"
#elif defined(__riscv) && (__riscv_xlen == 64)
#define BUILD_ARCH "riscv64"
#elif defined(__riscv)
#define BUILD_ARCH "riscv32"
#else
#define BUILD_ARCH "unknown"
#endif

#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
#define BUILD_ENDIAN "big-endian"
#else
#define BUILD_ENDIAN "little-endian"
#endif

#if defined(__clang__)
#define BUILD_COMPILER "clang " __clang_version__
#elif defined(__GNUC__)
#define BUILD_COMPILER "gcc " __VERSION__
#else
#define BUILD_COMPILER "unknown"
#endif

// Builds the text that follows "gpsctl version " (slOptions prints it as is, so extra lines are fine).  Static, so it
// lives for the whole run...
static char* versionText(void) {
    static char text[ 512 ];
#ifdef GPSCTL_BUILD_DATE
    const char* built = GPSCTL_BUILD_DATE;
#else
    // No build system passed a date: do not fall back to __DATE__ or __TIME__, which would make every build different.
    const char* built = "unknown";
#endif
    snprintf(text, sizeof text, "%s\nbuilt %s\narchitecture %s, %d-bit, %s\ncompiler %s",
             GPSCTL_VER, built, BUILD_ARCH, (int) (sizeof(void*) * 8), BUILD_ENDIAN, BUILD_COMPILER);
    return text;
}


// The entry point for gpsctl...
int main(int argc, char *argv[]) {
    // initialize our client data structure, and set defaults...
    clientData_slOptions clientData = { 0 };
    clientData.baud = 0;            // triggers actionSetup to keep existing terminal options, including baud rate
    clientData.minBaud = 9600;
    clientData.maxBaud = 921600;
    clientData.ubxSynchronized = false;
    clientData.port = NULL;

    psloConfig config = {
            getOptionDefs(&clientData),                         // our command-line option definitions...
            &clientData,                                        // our options processing data structure...
            constrainNoExtras, constrainBaudRange,              // before, after constraint-checking functions...
            actionSetup, actionTeardown,                        // before, after action functions.
            "gpsctl",                                           // name of gpsctl...
            versionText(),                                      // version of gpsctl (with its build details)...
            exampleText,                                        // usage examples...
            SL_OPTIONS_CONFIG_NORMAL,                           // slOptions configuration options...
            actionRecover                                       // action failure recovery function...
    };

    // Which configuration file?  -c, else $GPSCTL_CONF, else /etc/gpsctl.conf.  It is loaded before the options are
    // processed (they override it), so look ahead for -c.  --validate reads its file itself, and must be able to say what is
    // wrong with one that can't be loaded, so nothing is loaded for it...
    const char* configPath = NULL;
    bool haveConfig = peekOption_slOptions(argc, (const char *const *) argv, &config, "config", &configPath);
    if (!peekOption_slOptions(argc, (const char *const *) argv, &config, "validate", NULL)) {
        const char* inifile = (haveConfig && configPath != NULL) ? configPath : defaultConfigPath();
        if (access(inifile, R_OK) == 0) {
            gpsctlConf = iniparser_load(inifile);
            if (gpsctlConf == NULL) {
                exit(EXIT_FAILURE);
            }
        } else if (haveConfig) {
            fprintf(stderr, "Error: cannot read the configuration file \"%s\" (%s)\n", inifile, strerror(errno));
            exit(EXIT_FAILURE);
        }
    }
    clientData.verbosity  = getConfigInt("gpsctl:verbosity", 1, INT_MIN, INT_MAX);               // (any int, but it must be a number)
    static const configName syncMethodNames[] = { { "ascii", syncASCII }, { "nmea", syncNMEA }, { "ubx", syncUBX } };
    clientData.syncMethod = (syncType) getConfigChoice("gpsctl:sync method", syncUBX, syncASCII, syncUBX, syncMethodNames,
                                                       ARRAY_SIZE(syncMethodNames), ARRAY_SIZE(syncMethodNames));
    clientData.minBaud = getConfigBaud("gpsctl:autobaud minimum", clientData.minBaud);
    clientData.maxBaud = getConfigBaud("gpsctl:autobaud maximum", clientData.maxBaud);
    clientData.configBaud = getConfigBaudOrNone("gpsctl:baud rate");
    clientData.nmea =   getConfigBool("nmea:enabled", -1);
    // iniparser_dump_ini(gpsctlConf, stdout);

    slReturn resp = process_slOptions(argc, (const char *const *) argv, &config);

    bool failed = isErrorReturn(resp);
    // fetch the unparsed-argument list before releasing the return value...
    args_slOptions* args = failed ? NULL : (args_slOptions*) getReturnInfo(resp);

    // A failed run always says why, even in quiet mode: a one-line error is not the chatter that -q suppresses, and
    // "Errors occurred!" left the user unable to tell which option or setting was wrong...
    if (failed)
        switch (clientData.verbosity) {
            case 0:
            case 1:  printReturn(resp, false, false); break;
            case 2:  printReturn(resp, true, false); break;
            case 3:  printReturn(resp, true, true); break;
            default: printReturn(resp, true, true); break;
        }

    freeReturn(resp);

    // release the argument list and option definitions that we allocated...
    if (args) {
        free(args->argv);
        free(args);
    }
    free((void*) config.optionDefs);
    if (gpsctlConf != NULL) {
        iniparser_freedict(gpsctlConf);
        gpsctlConf = NULL;
    }

    exit(failed ? EXIT_FAILURE : EXIT_SUCCESS);
}
