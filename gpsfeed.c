//
// gpsfeed - feeds chrony's SOCK refclock from a u-blox receiver, in place of gpsd
//
// Reads NMEA from the GPS and feeds chrony's SOCK refclock directly, so gpsd is not needed.
// chrony reads the PPS edge itself; this program only labels the second (use it with "noselect"
// in chrony.conf, exactly as gpsd's SOCK is used).
//
//   gpsfeed [-a] [-B baud] [-c conf] [-s socket] [-v] [-V] [-h]    (see gpsfeed --help)
//
// Configuration (gpsctl.conf):  [gpsctl] port = ...   and, new:  [gpsfeed] socket = ..., leap = yes/no,
//   source = nmea (default) or ubx.  With ubx the NMEA sentences are ignored (they may all be off): gpsfeed asks the
//   receiver for UBX-NAV-PVT once a second on its port and takes date, time and fix status from that.
//
// Sample sent per good ZDA sentence (when the latest RMC says status A, no older than 2 s):
//   tv     = system time when the sentence arrived
//   offset = (UTC time in the sentence) - tv        (a negative number of a few tens of ms)
//   (the time comes from ZDA; if no ZDA arrives for 3 s, from RMC, which also carries date and time)
//   pulse  = 0
//   leap   = 1 (insert) or 2 (delete) when the receiver says a leap second is due within the next 24 hours,
//            otherwise 0.  NMEA carries no leap information, so every 30 s the program polls UBX-NAV-TIMELS
//            (it owns the port, so the reply simply arrives in the NMEA stream).  [gpsfeed] leap = no turns this off.
//
// If the port hangs up (USB unplug, receiver reset) it is closed and reopened every 2 s until it works again.
//
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <stdbool.h>
#include <stdint.h>
#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <time.h>
#include <poll.h>
#include <getopt.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <grp.h>
#include <sys/stat.h>
#include "gpsctl_ver.h"
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include "iniparser.h"
#include "sl_return.h"
#include "sl_serial.h"
#include "confcheck.h"
#include "ublox.h"

dictionary *gpsctlConf;   // ublox.h declares it extern; gpsctl.c normally owns it

#define SOCK_MAGIC 0x534f434b   // "SOCK", chrony's refclock_sock.c

struct sock_sample {            // layout chrony expects
    struct timeval tv;
    double offset;
    int pulse;
    int leap;
    int _pad;
    int magic;
};

// What -V prints besides the number: when and for what this binary was built (the same four lines as gpsctl -V).
// build.sh and CMake pass GPSCTL_BUILD_DATE; a plain gcc build says "unknown".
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
#ifdef GPSCTL_BUILD_DATE
#define BUILD_DATE GPSCTL_BUILD_DATE
#else
#define BUILD_DATE "unknown"
#endif

static void printVersion( void ) {
    printf( "gpsfeed version %s\nbuilt %s\narchitecture %s, %d-bit, %s\ncompiler %s\n",
            GPSCTL_VER, BUILD_DATE, BUILD_ARCH, (int) (sizeof(void*) * 8), BUILD_ENDIAN, BUILD_COMPILER );
}

static void printHelp( void ) {
    printf(
"gpsfeed - feed chrony's SOCK refclock from a u-blox receiver, in place of gpsd\n"
"\n"
"usage: gpsfeed [options]\n"
"\n"
"  -a, --autobaud       find the receiver's rate: listen at -B (or \"baud rate\") first, then at the other rates between\n"
"                       [gpsctl] autobaud minimum and maximum, at the start and whenever the data turns\n"
"                       garbled (it listens; with source = ubx, one poll is sent\n"
"                       at the first rate at the start)\n"
"  -B, --baud=RATE      serial rate of the receiver (default: \"baud rate\" in\n"
"                       gpsctl.conf, else 115200); with -a, the first rate tried\n"
"  -c, --config=FILE    configuration file (default $GPSCTL_CONF, else /etc/gpsctl.conf)\n"
"      --validate[=FILE]  check the configuration file (FILE, or see -c) as gpsfeed reads it, without touching the receiver: unknown, misspelt\n"
"                       or repeated entries, missing entries, bad values; exits with 1 if there are errors.  Not to be used with other options\n"
"  -q, --query-port=PATH  make a pseudo-terminal, with a symlink at PATH, that gpsctl can use as its port to query the\n"
"                       receiver while gpsfeed runs: gpsctl -p PATH -Q fix.  Only UBX polls (read-only requests) get\n"
"                       through; anything else is refused.  Or [gpsfeed] query port in the configuration.  Its group is the\n"
"                       receiver port's, or [gpsfeed] query group; mode 0660\n"
"  -s, --socket=PATH    chrony's SOCK refclock socket (default: [gpsfeed] socket in the\n"
"                       configuration, else /var/run/chrony.clk.ttyAMA0.sock)\n"
"  -v, --verbose        show each sample; given twice, also the leap data and bad checksums\n"
"  -V, --version        print the version and exit\n"
"  -h, --help           print this help and exit\n"
"\n"
"The configuration file is gpsctl's: [gpsctl] port, and [gpsfeed] socket, source (nmea or ubx),\n"
"leap (yes or no), query port and query group.  Run it as root; chrony's socket is root-only.  Use it instead of gpsd,\n"
"not with it: they would both want the port.\n" );
}

static volatile sig_atomic_t stopping;
static void onSignal( int sig ) { (void) sig; stopping = 1; }

static int verbose;

static bool nmeaChecksumOk( const char *line ) {   // line is "$....*HH" without line end
    const char *star = strrchr( line, '*' );
    if( line[0] != '$' || star == NULL || strlen( star ) < 3 ) return false;
    unsigned sum = 0;
    for( const char *p = line + 1; p < star; p++ ) sum ^= (unsigned char) *p;
    char *end;
    unsigned want = (unsigned) strtoul( star + 1, &end, 16 );
    return end == star + 3 && sum == want;
}

// Splits a sentence body in place on commas; returns the number of fields.
static int splitFields( char *line, char **field, int max ) {
    int n = 0;
    char *star = strrchr( line, '*' );
    if( star ) *star = '\0';
    char *p = line + 1;
    while( n < max ) {
        field[n++] = p;
        p = strchr( p, ',' );
        if( p == NULL ) break;
        *p++ = '\0';
    }
    return n;
}

static double now_mono( void ) {
    struct timespec ts;
    clock_gettime( CLOCK_MONOTONIC, &ts );
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

static int sendSample( int sock, const char *path, const struct timeval *tv, double offset, int leap ) {
    struct sock_sample s;
    memset( &s, 0, sizeof s );
    s.tv = *tv;
    s.offset = offset;
    s.leap = leap;
    s.magic = SOCK_MAGIC;
    struct sockaddr_un addr;
    memset( &addr, 0, sizeof addr );
    addr.sun_family = AF_UNIX;
    snprintf( addr.sun_path, sizeof addr.sun_path, "%s", path );
    return (int) sendto( sock, &s, sizeof s, 0, (struct sockaddr *) &addr, sizeof addr );
}


// ---- UBX-NAV-TIMELS (leap seconds) ----------------------------------------------------------------------------

static void sendTimelsPoll( int fd ) {
    uint8_t f[8] = { 0xB5, 0x62, 0x01, 0x26, 0x00, 0x00, 0, 0 };
    uint8_t a = 0, b = 0;
    for( int i = 2; i < 6; i++ ) { a += f[i]; b += a; }
    f[6] = a; f[7] = b;
    if( write( fd, f, sizeof f ) < 0 && verbose > 1 ) fprintf( stderr, "gpsfeed: poll write failed: %s\n", strerror( errno ) );
}

typedef struct {
    enum { U_IDLE, U_SYNC2, U_HEADER, U_PAYLOAD, U_CKA, U_CKB } state;
    uint8_t cls, id;
    unsigned len, got;        // got counts header bytes, then payload bytes
    uint8_t payload[128];
    uint8_t ckA, ckB;
} ubxParser;

static void ubxStart( ubxParser *p ) { p->state = U_SYNC2; }

// Feeds one byte of a frame that began with 0xB5.  Returns true when a complete, checksum-correct frame is in
// p->cls, p->id, p->payload and p->len.  While p->state != U_IDLE the byte belongs to the frame, not to NMEA.
static bool ubxFeed( ubxParser *p, uint8_t c ) {
    switch( p->state ) {
        case U_SYNC2:
            if( c == 0x62 ) { p->state = U_HEADER; p->got = 0; p->ckA = p->ckB = 0; } else p->state = U_IDLE;
            return false;
        case U_HEADER:
            p->ckA += c; p->ckB += p->ckA;
            if( p->got == 0 ) p->cls = c;
            else if( p->got == 1 ) p->id = c;
            else if( p->got == 2 ) p->len = c;
            else p->len |= (unsigned) c << 8;
            if( ++p->got == 4 ) {
                if( p->len > sizeof p->payload ) { p->state = U_IDLE; return false; }   // not one we want
                p->got = 0;
                p->state = p->len ? U_PAYLOAD : U_CKA;
            }
            return false;
        case U_PAYLOAD:
            p->payload[p->got++] = c;
            p->ckA += c; p->ckB += p->ckA;
            if( p->got == p->len ) p->state = U_CKA;
            return false;
        case U_CKA:
            p->state = (c == p->ckA) ? U_CKB : U_IDLE;
            return false;
        case U_CKB:
            p->state = U_IDLE;
            return c == p->ckB;
        default:
            p->state = U_IDLE;
            return false;
    }
}

// Result of the last good NAV-TIMELS: 0, 1 (insert) or 2 (delete); "valid until" is a monotonic deadline.
static int leapFromTimels( const uint8_t *pl, unsigned len ) {
    if( len != 24 ) return -1;
    uint8_t valid = pl[23];
    int8_t lsChange = (int8_t) pl[11];
    int32_t tto = (int32_t) ((uint32_t) pl[12] | (uint32_t) pl[13] << 8 | (uint32_t) pl[14] << 16 | (uint32_t) pl[15] << 24);
    if( !(valid & 0x02) ) return 0;                       // time to the next event not known: say nothing
    if( lsChange == 0 || tto <= 0 || tto > 86400 ) return 0;
    return lsChange > 0 ? 1 : 2;
}

typedef struct {
    int sock;
    const char *sockPath;
    bool leapEnabled;
    bool useUbx;              // time from UBX-NAV-PVT instead of NMEA
    // NMEA line assembly
    char line[256];
    size_t len;
    bool overflow;
    // state
    double lastGood;          // monotonic time of the last RMC with status A
    double lastZda;           // monotonic time of the last ZDA that was used (or of opening the port)
    double lastSample;        // monotonic time of the last sample sent (or of opening the port)
    bool silentWarned;        // "no sample for 10 s" has been said
    bool rmcNoted;            // "taking the time from RMC" has been said (once per run, not per port open)
    double lastValid;         // monotonic time of the last checksum-valid NMEA sentence or UBX frame
    double lastByte;          // monotonic time of the last byte received
    double openedAt;          // monotonic time the port was (re)opened or the rate last changed
    bool garbledWarned;       // "data is not valid" has been said
    bool autobaud;            // -a: search for the receiver's rate when the data is garbled
    int baud;                 // the rate in use now (for messages)
    bool sendFailing;
    long sent;
    int leap;                 // 0, 1 or 2, from the last NAV-TIMELS
    double leapUntil;         // monotonic time after which that answer is too old to use
    ubxParser ubx;
    // NAV-PVT, source = ubx: the receiver is left as it was found.  Before enabling it, the message's rate is polled (CFG-MSG);
    // if it was off it is switched off again on a clean exit.  If the poll gets no answer, nothing is switched off.
    int pvtState;             // 0 not asked yet, 1 asked and waiting for the answer, 2 known (or given up on)
    double pvtAskedAt;        // monotonic time of the CFG-MSG poll
    int pvtPort;              // index of our port in the CFG-MSG answer: 1 for UART1 (the default), 3 for USB
    int pvtOrig;              // the rate the answer gave for our port (0 off), or -1 if not known
    bool pvtEnabled;          // we have sent the enable
} feed;

static void feedReset( feed *s ) {      // after (re)opening the port
    s->len = 0; s->overflow = false; s->lastGood = -1e9; s->lastZda = now_mono(); s->lastSample = now_mono(); s->silentWarned = false;
    s->lastValid = -1e9; s->lastByte = -1e9; s->openedAt = now_mono(); s->garbledWarned = false; s->ubx.state = U_IDLE;
}

// Bytes are arriving but none of it has been valid NMEA or UBX for 10 s: the usual cause is the wrong baud rate.  (No
// bytes at all is a dead receiver or UART, and valid messages without samples is a fix or settings problem: neither
// is a rate problem.)
static bool garbled( const feed *s ) {
    double ref = s->lastValid > s->openedAt ? s->lastValid : s->openedAt;
    return now_mono() - ref >= 10.0 && s->lastByte > ref;
}

static void markValid( feed *s ) {
    s->lastValid = now_mono();
    if( s->garbledWarned ) { fprintf( stderr, "gpsfeed: valid data again at %d baud\n", s->baud ); s->garbledWarned = false; }
}

// Builds and sends one sample for the UTC time given.  fixOk says the receiver reported a valid fix.
static void emitSample( feed *s, int year, int mon, int day, int hh, int mm, int ss, double frac,
                        bool fixOk, const struct timeval *arrival, const char *from ) {
    if( year < 2020 || mon < 1 || mon > 12 || day < 1 || day > 31 || hh > 23 || mm > 59 || ss > 60 ) return;
    struct tm tm;
    memset( &tm, 0, sizeof tm );
    tm.tm_year = year - 1900; tm.tm_mon = mon - 1; tm.tm_mday = day;
    tm.tm_hour = hh; tm.tm_min = mm; tm.tm_sec = ss;          // ss may be 60: timegm carries it into the next minute
    double gps = (double) timegm( &tm ) + frac;
    double arr = arrival->tv_sec + arrival->tv_usec / 1e6;
    double offset = gps - arr;

    if( !fixOk || offset < -0.9 || offset > 0.9 ) {
        if( verbose ) fprintf( stderr, "skipped %s: %s\n", from, fixOk ? "offset out of range" : "no valid fix" );
        return;
    }
    int leap = (s->leapEnabled && now_mono() < s->leapUntil) ? s->leap : 0;
    if( sendSample( s->sock, s->sockPath, arrival, offset, leap ) < 0 ) {
        if( !s->sendFailing )
            fprintf( stderr, "gpsfeed: cannot send to %s: %s (will keep trying)\n", s->sockPath, strerror( errno ) );
        s->sendFailing = true;
        return;
    }
    if( s->sendFailing ) fprintf( stderr, "gpsfeed: sending again\n" );
    s->sendFailing = false;
    s->sent++;
    s->lastSample = now_mono();
    if( s->silentWarned ) { fprintf( stderr, "gpsfeed: samples are flowing again\n" ); s->silentWarned = false; }
    if( verbose ) fprintf( stderr, "sample %ld (%s) offset %+.6f leap %d\n", s->sent, from, offset, leap );
}

static void handleSentence( feed *s, char *line, const struct timeval *arrival ) {
    if( !nmeaChecksumOk( line ) ) {
        if( verbose > 1 ) fprintf( stderr, "bad checksum: %s\n", line );
        return;
    }
    char *f[24];
    int nf = splitFields( line, f, 24 );
    if( nf < 3 || strlen( f[0] ) != 5 ) return;

    int hh, mm, ss;
    if( strcmp( f[0] + 2, "RMC" ) == 0 ) {
        if( f[2][0] != 'A' ) return;
        s->lastGood = now_mono();
        // Fallback: RMC carries the date and time too.  Used only when no ZDA has been seen for 3 s (or since the
        // port was opened), so with ZDA enabled there is still one sample a second.
        if( nf < 10 || now_mono() - s->lastZda < 3.0 ) return;
        int d, mo, y;
        if( sscanf( f[1], "%2d%2d%2d", &hh, &mm, &ss ) != 3 || sscanf( f[9], "%2d%2d%2d", &d, &mo, &y ) != 3 ) return;
        const char *dot = strchr( f[1], '.' );
        if( !s->rmcNoted ) {
            s->rmcNoted = true;
            fprintf( stderr, "gpsfeed: no ZDA is arriving; taking the time from RMC\n" );
        }
        emitSample( s, 2000 + y, mo, d, hh, mm, ss, dot ? atof( dot ) : 0, true, arrival, "RMC" );
        return;
    }
    if( strcmp( f[0] + 2, "ZDA" ) != 0 || nf < 5 ) return;

    if( sscanf( f[1], "%2d%2d%2d", &hh, &mm, &ss ) != 3 ) return;
    const char *dot = strchr( f[1], '.' );
    bool fixOk = now_mono() - s->lastGood < 2.0;
    if( fixOk ) s->lastZda = now_mono();
    emitSample( s, atoi( f[4] ), atoi( f[3] ), atoi( f[2] ), hh, mm, ss, dot ? atof( dot ) : 0, fixOk, arrival, "ZDA" );
}

// UBX-NAV-PVT (M8, 92 bytes): year U2 @4, month @6, day @7, hour @8, min @9, sec @10, valid @11 (bit0 date, bit1 time),
// nano I4 @16 (can be negative), fixType @20, flags @21 (bit0 gnssFixOK).
static void handlePvt( feed *s, const uint8_t *pl, const struct timeval *arrival ) {
    int year = pl[4] | pl[5] << 8;
    int32_t nano = (int32_t) ((uint32_t) pl[16] | (uint32_t) pl[17] << 8 | (uint32_t) pl[18] << 16 | (uint32_t) pl[19] << 24);
    bool timeOk = (pl[11] & 0x03) == 0x03;
    bool fixOk = timeOk && (pl[21] & 0x01) && pl[20] >= 2;
    emitSample( s, year, pl[6], pl[7], pl[8], pl[9], pl[10], nano / 1e9, fixOk, arrival, "PVT" );
}

// Asks the receiver to send NAV-PVT every second on the port we are using (the 3-byte CFG-MSG form applies to the
// current port only).  Sent again every 30 s, so a receiver reset does not leave us without data.
// Sets NAV-PVT's rate on the port we are using (0 off, 1 every solution).
static void sendPvtRate( int fd, uint8_t rate ) {
    uint8_t f[11] = { 0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0x01, 0x07, rate, 0, 0 };
    uint8_t a = 0, b = 0;
    for( int i = 2; i < 9; i++ ) { a += f[i]; b += a; }
    f[9] = a; f[10] = b;
    if( write( fd, f, sizeof f ) < 0 && verbose > 1 ) fprintf( stderr, "gpsfeed: enable write failed: %s\n", strerror( errno ) );
}

// Asks for NAV-PVT's rate on every port (CFG-MSG poll, 2 bytes: class 0x01, id 0x07).
static void sendPvtRatePoll( int fd ) {
    uint8_t f[10] = { 0xB5, 0x62, 0x06, 0x01, 0x02, 0x00, 0x01, 0x07, 0, 0 };
    uint8_t a = 0, b = 0;
    for( int i = 2; i < 8; i++ ) { a += f[i]; b += a; }
    f[8] = a; f[9] = b;
    if( write( fd, f, sizeof f ) < 0 && verbose > 1 ) fprintf( stderr, "gpsfeed: poll write failed: %s\n", strerror( errno ) );
}

// On a clean exit: if NAV-PVT was off when we came and we switched it on, switch it off again, so the receiver is left as
// it was found (an unsaved setting, but a later gpsctl --save_config would otherwise save it as on).
static void restorePvt( int fd, const feed *s ) {
    if( !s->useUbx || !s->pvtEnabled || s->pvtState != 2 ) return;
    if( s->pvtOrig < 0 || s->pvtOrig == 1 ) {      // not known, or what we set anyway
        if( verbose ) fprintf( stderr, "gpsfeed: leaving UBX-NAV-PVT as it is\n" );
        return;
    }
    sendPvtRate( fd, (uint8_t) s->pvtOrig );
    tcdrain( fd );
    if( verbose ) {
        if( s->pvtOrig == 0 ) fprintf( stderr, "gpsfeed: UBX-NAV-PVT switched off again\n" );
        else fprintf( stderr, "gpsfeed: UBX-NAV-PVT set back to its rate of %d\n", s->pvtOrig );
    }
}

// Said once when nothing has been sent for 10 s although the port is open: the usual cause is a receiver that is not
// sending the sentences (or the UBX message) the chosen source needs, and chrony would otherwise just see a dead source.
static void checkSilence( feed *s ) {
    if( garbled( s ) ) {          // a rate problem, not a settings problem: say that instead (-a says it when it searches)
        if( !s->garbledWarned && !s->autobaud ) {
            fprintf( stderr, "gpsfeed: data is arriving at %d baud but none of it is valid NMEA or UBX: wrong baud rate? (see -a)\n", s->baud );
            s->garbledWarned = true;
        }
        return;
    }
    if( s->silentWarned || s->sendFailing || now_mono() - s->lastSample < 10.0 ) return;
    s->silentWarned = true;
    if( s->useUbx )
        fprintf( stderr, "gpsfeed: no sample sent for 10 s: no UBX-NAV-PVT with a valid fix is arriving\n" );
    else
        fprintf( stderr, "gpsfeed: no sample sent for 10 s: no RMC with a valid fix is arriving; "
                         "enable NMEA RMC (ZDA is optional) in gpsctl.conf, or set [gpsfeed] source = ubx\n" );
}

static void handleBytes( feed *s, const uint8_t *buf, ssize_t n, const struct timeval *arrival ) {
    if( n > 0 ) s->lastByte = now_mono();
    for( ssize_t i = 0; i < n; i++ ) {
        uint8_t c = buf[i];
        if( s->ubx.state != U_IDLE ) {                     // inside a UBX frame: these bytes are not NMEA
            if( ubxFeed( &s->ubx, c ) ) {
                markValid( s );
                if( s->ubx.cls == 0x06 && s->ubx.id == 0x01 && s->ubx.len == 8 && s->pvtState == 1
                    && s->ubx.payload[0] == 0x01 && s->ubx.payload[1] == 0x07 ) {
                    s->pvtOrig = s->ubx.payload[2 + s->pvtPort];
                    s->pvtState = 2;
                    if( verbose ) {
                        if( s->pvtOrig == 0 ) fprintf( stderr, "gpsfeed: UBX-NAV-PVT was off (it will be switched off again on exit)\n" );
                        else fprintf( stderr, "gpsfeed: UBX-NAV-PVT was already on (rate %d; it will be left as it was)\n", s->pvtOrig );
                    }
                    continue;
                }
                if( s->ubx.cls != 0x01 ) continue;
                if( s->ubx.id == 0x26 ) {
                    int l = leapFromTimels( s->ubx.payload, s->ubx.len );
                    if( verbose > 1 && s->ubx.len == 24 ) {
                        const uint8_t *pl = s->ubx.payload;
                        int32_t tto = (int32_t) ((uint32_t) pl[12] | (uint32_t) pl[13] << 8 | (uint32_t) pl[14] << 16 | (uint32_t) pl[15] << 24);
                        fprintf( stderr, "gpsfeed: NAV-TIMELS: current %d s, next change %d s in %ld s, valid 0x%02x\n",
                                 (int8_t) pl[9], (int8_t) pl[11], (long) tto, pl[23] );
                    }
                    if( l >= 0 ) {
                        if( verbose && l != s->leap ) fprintf( stderr, "gpsfeed: leap indicator now %d\n", l );
                        s->leap = l;
                        s->leapUntil = now_mono() + 120;
                    }
                } else if( s->ubx.id == 0x07 && s->ubx.len == 92 && s->useUbx ) {
                    handlePvt( s, s->ubx.payload, arrival );
                }
            }
            continue;
        }
        if( c == 0xB5 ) { ubxStart( &s->ubx ); s->len = 0; continue; }
        if( c == '$' ) { s->len = 0; s->overflow = false; }
        if( c == '\r' || c == '\n' ) {
            if( s->len > 0 && !s->overflow ) {
                s->line[s->len] = '\0';
                if( nmeaChecksumOk( s->line ) ) markValid( s );
                if( !s->useUbx ) handleSentence( s, s->line, arrival );
            }
            s->len = 0;
        } else if( s->len < sizeof s->line - 1 ) {
            s->line[s->len++] = (char) c;
        } else {
            s->overflow = true;
        }
    }
}

// ---- finding the receiver's baud rate (-a): listen, sending at most one poll ------------------------------------------
// gpsctl learned the hard way that every request sent at a wrong rate makes frame errors, and after about 100 of them the
// receiver switches its UART receiver off for minutes.  So gpsfeed only listens: a rate is accepted when a
// checksum-valid NMEA sentence or UBX frame comes through at it.
// One exception: with source = ubx the receiver may have NMEA off and say nothing until asked, so a start-up search sends
// one read-only poll (NAV-PVT's rate) at the first, expected, rate only.

typedef struct { char line[256]; size_t len; bool overflow; ubxParser ubx; } detector;

static bool detectByte( detector *d, uint8_t c ) {
    if( d->ubx.state != U_IDLE ) return ubxFeed( &d->ubx, c );
    if( c == 0xB5 ) { ubxStart( &d->ubx ); d->len = 0; return false; }
    if( c == '$' ) { d->len = 0; d->overflow = false; }
    if( c == '\r' || c == '\n' ) {
        bool ok = false;
        if( d->len > 0 && !d->overflow ) { d->line[d->len] = '\0'; ok = nmeaChecksumOk( d->line ); }
        d->len = 0;
        return ok;
    }
    if( d->len < sizeof d->line - 1 ) d->line[d->len++] = (char) c; else d->overflow = true;
    return false;
}

static bool listenAtRate( int fd, int baud, int ms, bool poll1 ) {
    slReturn r = setTermOptionsBaud( fd, baud );
    if( isErrorReturn( r ) ) return false;
    flushRx( fd );
    if( poll1 ) sendPvtRatePoll( fd );
    detector d;
    memset( &d, 0, sizeof d );
    double end = now_mono() + ms / 1000.0;
    while( !stopping && now_mono() < end ) {
        struct pollfd p = { .fd = fd, .events = POLLIN };
        if( poll( &p, 1, 100 ) <= 0 ) continue;
        uint8_t buf[256];
        ssize_t n = read( fd, buf, sizeof buf );
        if( n <= 0 ) return false;
        for( ssize_t i = 0; i < n; i++ ) if( detectByte( &d, buf[i] ) ) return true;
    }
    return false;
}

// Tries `first` (if above 0), then the standard rates from maxBaud down to minBaud.  Returns the rate that has valid data
// (the port is left at it), or 0 (the port is left at the last rate tried).
static int findRate( int fd, int first, int minBaud, int maxBaud, bool poll1 ) {
    static const int rates[] = { 921600, 460800, 230400, 115200, 57600, 38400, 19200, 9600, 4800 };
    if( first > 0 ) {
        if( verbose ) fprintf( stderr, "gpsfeed: listening at %d baud\n", first );
        if( listenAtRate( fd, first, 1500, poll1 ) ) return first;
    }
    for( size_t i = 0; i < sizeof rates / sizeof rates[0] && !stopping; i++ ) {
        int b = rates[i];
        if( b == first || b < minBaud || b > maxBaud || getBaudRateCookie( b ) < 0 ) continue;
        if( verbose ) fprintf( stderr, "gpsfeed: listening at %d baud\n", b );
        if( listenAtRate( fd, b, 1500, false ) ) return b;
    }
    return 0;
}

// ---- query port (-q): a pty that gpsctl can use as its port ------------------------------------------------------
// gpsfeed owns the receiver's port, so gpsctl cannot open it.  With -q PATH gpsfeed makes a pseudo-terminal and a
// symlink PATH to its slave side; "gpsctl -p PATH -Q fix" then talks to it as if it were the receiver.  Everything the
// receiver sends is copied to the pty (when nobody has it open the data just falls away) and what the client writes
// goes to the receiver only if it is a UBX *poll* (a read-only request): a set or command is refused with a UBX-ACK-NAK
// so the client fails at once.  Anything that is not a complete, checksum-valid UBX frame is dropped.

static int qMaster = -1;
static char qSlave[128];
static const char *qPath = NULL;
static ubxParser qParser;
static double qSkipUntil = 0;     // the pty reports hangup while nobody has its slave open: leave it alone until then

// Who may open the pty: group-readable and writable by the group given (or, by default, the group of the receiver's own
// port, so whoever can use /dev/ttyAMA0 can use this), because gpsfeed runs as root and a pty is otherwise root:tty 0620.
static int openQueryPty( const char *path, const char *portPath, const char *group ) {
    int m = posix_openpt( O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC );
    if( m < 0 ) return -1;
    if( grantpt( m ) < 0 || unlockpt( m ) < 0 || ptsname_r( m, qSlave, sizeof qSlave ) != 0 ) { close( m ); return -1; }
    struct termios t;
    if( tcgetattr( m, &t ) == 0 ) { cfmakeraw( &t ); tcsetattr( m, TCSANOW, &t ); }   // no echo of the client's own bytes
    gid_t gid = (gid_t) -1;
    struct stat st;
    if( group && *group ) {
        struct group *g = getgrnam( group );
        if( g ) gid = g->gr_gid; else fprintf( stderr, "gpsfeed: [gpsfeed] query group \"%s\" is not a group; using the port's\n", group );
    }
    if( gid == (gid_t) -1 && portPath && stat( portPath, &st ) == 0 ) gid = st.st_gid;
    if( gid != (gid_t) -1 && chown( qSlave, (uid_t) -1, gid ) == 0 ) chmod( qSlave, 0660 );
    unlink( path );
    if( symlink( qSlave, path ) < 0 ) { close( m ); return -1; }
    qPath = path;
    return m;
}

static void queryClose( void ) {
    if( qMaster >= 0 ) { close( qMaster ); qMaster = -1; }
    if( qPath ) { unlink( qPath ); qPath = NULL; }
}

static void ubxSendFrame( int fd, uint8_t cls, uint8_t id, const uint8_t *pl, unsigned len ) {
    uint8_t f[8 + 128];
    if( len > 128 ) return;
    f[0] = 0xB5; f[1] = 0x62; f[2] = cls; f[3] = id; f[4] = (uint8_t) len; f[5] = (uint8_t) (len >> 8);
    if( len ) memcpy( f + 6, pl, len );
    uint8_t a = 0, b = 0;
    for( unsigned i = 2; i < 6 + len; i++ ) { a += f[i]; b += a; }
    f[6 + len] = a; f[7 + len] = b;
    ssize_t w = write( fd, f, 8 + len );
    (void) w;       // the pty is non-blocking and the port is the receiver's: a lost frame is a client timeout
}

// A poll asks the receiver for something and changes nothing.  Class 0x01 NAV, 0x0A MON, 0x0D TIM: an empty message is a
// poll (except NAV-RESETODO, which is a command).  Class 0x06 CFG: empty, or the one-byte (PRT, INF, TP5) or two-byte
// (MSG) forms that name what to poll.  Everything else (rate changes, resets, saves, ...) is refused.
static bool queryAllowed( const ubxParser *p ) {
    switch( p->cls ) {
        case 0x01: return p->len == 0 && p->id != 0x10;
        case 0x0A:
        case 0x0D: return p->len == 0;
        case 0x06:
            if( p->len == 0 ) return true;
            if( p->len == 1 ) return p->id == 0x00 || p->id == 0x02 || p->id == 0x31;
            if( p->len == 2 ) return p->id == 0x01;
            return false;
        default: return false;
    }
}

// Bytes the client wrote: forward the permitted polls to the receiver (fd), answer the others with a NAK on the pty.
static void queryClientBytes( int fd, bool portOk, const uint8_t *buf, ssize_t n ) {
    for( ssize_t i = 0; i < n; i++ ) {
        uint8_t c = buf[i];
        if( qParser.state == U_IDLE ) { if( c == 0xB5 ) ubxStart( &qParser ); continue; }
        if( !ubxFeed( &qParser, c ) ) continue;
        if( queryAllowed( &qParser ) ) {
            if( !portOk ) { if( verbose ) fprintf( stderr, "gpsfeed: query %02x-%02x not sent: the port is not delivering valid data\n", qParser.cls, qParser.id ); continue; }
            if( verbose > 1 ) fprintf( stderr, "gpsfeed: query %02x-%02x sent to the receiver\n", qParser.cls, qParser.id );
            ubxSendFrame( fd, qParser.cls, qParser.id, qParser.payload, qParser.len );
        } else {
            if( verbose ) fprintf( stderr, "gpsfeed: query %02x-%02x (%u bytes) refused: only polls are allowed\n", qParser.cls, qParser.id, qParser.len );
            char note[100];     // UBX-INF-NOTICE with the reason, then the NAK: gpsctl adds the text to its error message
            int nl = snprintf( note, sizeof note, "gpsfeed query port: only polls are allowed (refused %02x-%02x)", qParser.cls, qParser.id );
            ubxSendFrame( qMaster, 0x04, 0x02, (const uint8_t *) note, (unsigned) nl );
            uint8_t nak[2] = { qParser.cls, qParser.id };
            ubxSendFrame( qMaster, 0x05, 0x00, nak, 2 );
        }
    }
}

static int openPort( const char *port, int baud ) {
    int fd = open( port, O_RDWR | O_NOCTTY | O_CLOEXEC );
    if( fd < 0 ) return -1;
    ioctl( fd, TIOCEXCL );      // exclusive: other opens by non-root users fail with EBUSY, as gpsd's would (root is caught by gpsctl's /proc check)
    slReturn r = setTermOptions( fd, baud, 8, 1, false, false );
    if( isErrorReturn( r ) ) { close( fd ); return -1; }
    return fd;
}

static void pause_s( double seconds ) {      // sleeps in 100 ms steps so a signal ends it promptly
    for( int i = 0; i < (int) (seconds * 10) && !stopping; i++ ) usleep( 100000 );
}

int main( int argc, char **argv ) {
    const char *env = getenv( "GPSCTL_CONF" );
    const char *confFile = (env != NULL && *env != '\0') ? env : "/etc/gpsctl.conf";
    const char *configArg = NULL, *validateArg = NULL;
    const char *sockOverride = NULL;
    const char *queryOverride = NULL;
    int baud = 0;             // -B, else "baud rate" in gpsctl.conf, else 115200 (settled once the config is read)
    bool autobaud = false;
    int opt;
    static const struct option longOptions[] = {
        { "autobaud", no_argument, NULL, 'a' }, { "baud", required_argument, NULL, 'B' }, { "config", required_argument, NULL, 'c' },
        { "query-port", required_argument, NULL, 'q' }, { "socket", required_argument, NULL, 's' }, { "verbose", no_argument, NULL, 'v' },
        { "version", no_argument, NULL, 'V' }, { "help", no_argument, NULL, 'h' }, { "validate", optional_argument, NULL, 1000 }, { NULL, 0, NULL, 0 } };
    bool validate = false, others = false;
    while( (opt = getopt_long( argc, argv, "aB:c:q:s:vVh", longOptions, NULL )) != -1 ) {
        switch( opt ) {
            case 'a': autobaud = true; others = true; break;
            case 'B': {
                // the whole argument must be a number, and one of the standard rates (as gpsctl's -B requires)...
                char *end;
                errno = 0;
                long b = strtol( optarg, &end, 10 );
                if( !(isdigit( (unsigned char) optarg[0] ) || optarg[0] == '+') || *end != 0 || errno == ERANGE || b < 1 || b > INT_MAX || getBaudRateCookie( (int) b ) < 0 ) {
                    fprintf( stderr, "gpsfeed: the specified baud rate (\"%s\") is not a valid one (4800, 9600, 19200, etc.)\ntry gpsfeed --help\n", optarg );
                    return 2;
                }
                baud = (int) b;
                others = true;
                break;
            }
            case 'c': confFile = configArg = optarg; break;
            case 'q': queryOverride = optarg; others = true; break;
            case 's': sockOverride = optarg; others = true; break;
            case 'v': verbose++; others = true; break;
            case 1000: validate = true; if( optarg != NULL && *optarg != '\0' ) validateArg = optarg; break;
            case 'V': printVersion(); return 0;
            case 'h': printHelp(); return 0;
            default:
                fprintf( stderr, "try gpsfeed --help\n" );
                return 2;
        }
    }
    if( optind < argc ) { fprintf( stderr, "gpsfeed: unexpected argument \"%s\"; try gpsfeed --help\n", argv[optind] ); return 2; }

    if( validate ) {
        if( others ) { fprintf( stderr, "gpsfeed: --validate only checks the configuration file (-c names it), so it can't be used with other options\n" ); return 2; }
        if( validateArg != NULL && configArg != NULL && strcmp( validateArg, configArg ) != 0 ) {
            fprintf( stderr, "gpsfeed: --validate=<file> and -c, --config name different files; give one of them\n" );
            return 2;
        }
        int status = validateConfig( validateArg != NULL ? validateArg : confFile, true );
        fflush( stdout );
        return status;
    }

    gpsctlConf = iniparser_load( confFile );
    if( gpsctlConf == NULL ) { fprintf( stderr, "gpsfeed: cannot read %s\n", confFile ); return 1; }
    const char *port = iniparser_getstring( gpsctlConf, "gpsctl:port", "/dev/serial0" );
    if( baud == 0 ) {
        // the rate gpsctl keeps the receiver at (0 or no entry: no preference)...
        baud = getConfigBaudOrNone( "gpsctl:baud rate" );      // (a bad value is warned about and ignored)
        if( baud == 0 ) baud = 115200;
    }

    feed s;
    memset( &s, 0, sizeof s );
    s.sockPath = sockOverride ? sockOverride
               : iniparser_getstring( gpsctlConf, "gpsfeed:socket", "/var/run/chrony.clk.ttyAMA0.sock" );
    s.leapEnabled = iniparser_getboolean( gpsctlConf, "gpsfeed:leap", 1 ) != 0;
    s.autobaud = autobaud;
    int minBaud = getConfigBaud( "gpsctl:autobaud minimum", 9600 );      // (a bad value is warned about, and the default used)
    int maxBaud = getConfigBaud( "gpsctl:autobaud maximum", 921600 );
    if( autobaud && minBaud > maxBaud ) {
        fprintf( stderr, "gpsfeed: the minimum autobaud rate (%d) is above the maximum (%d): see [gpsctl] autobaud minimum and maximum\n", minBaud, maxBaud );
        return 1;
    }
    const char *source = iniparser_getstring( gpsctlConf, "gpsfeed:source", "nmea" );
    if( strcasecmp( source, "ubx" ) == 0 ) s.useUbx = true;
    else if( strcasecmp( source, "nmea" ) != 0 )
        fprintf( stderr, "gpsfeed: [gpsfeed] source = \"%s\" is not nmea or ubx; using nmea\n", source );
    s.sock = socket( AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0 );
    if( s.sock < 0 ) { perror( "gpsfeed: socket" ); return 1; }

    const char *queryPath = queryOverride ? queryOverride : iniparser_getstring( gpsctlConf, "gpsfeed:query port", NULL );
    if( queryPath && *queryPath ) {
        qMaster = openQueryPty( queryPath, port, iniparser_getstring( gpsctlConf, "gpsfeed:query group", NULL ) );
        if( qMaster < 0 ) fprintf( stderr, "gpsfeed: cannot make the query port %s (%s); continuing without it\n", queryPath, strerror( errno ) );
        else fprintf( stderr, "gpsfeed: query port %s (for gpsctl -p %s -Q ...)\n", queryPath, queryPath );
    }

    signal( SIGINT, onSignal );
    signal( SIGTERM, onSignal );

    fprintf( stderr, "gpsfeed: %s at %d baud%s -> %s, leap info %s, time from %s\n", port, baud, autobaud ? " (searching if needed)" : "",
             s.sockPath, s.leapEnabled ? "on" : "off", s.useUbx ? "UBX-NAV-PVT" : "NMEA" );
    int curBaud = baud;       // the rate that worked last (a reopened port starts there)

    bool openFailed = false;
    while( !stopping ) {
        int fd = openPort( port, curBaud );
        if( fd < 0 ) {
            if( !openFailed ) fprintf( stderr, "gpsfeed: cannot open %s (%s), retrying every 2 s\n", port, strerror( errno ) );
            openFailed = true;
            pause_s( 2 );
            continue;
        }
        if( openFailed ) fprintf( stderr, "gpsfeed: %s opened again\n", port );
        openFailed = false;
        if( autobaud ) {
            int found = findRate( fd, curBaud, minBaud, maxBaud, s.useUbx );
            if( found ) {
                fprintf( stderr, "gpsfeed: receiver found at %d baud%s\n", found, found != baud ? " (not the expected rate)" : "" );
                curBaud = found;
            } else {
                fprintf( stderr, "gpsfeed: no receiver data found from %d to %d baud; staying at %d baud\n", minBaud, maxBaud, curBaud );
                setTermOptionsBaud( fd, curBaud );
            }
        }
        feedReset( &s );
        s.baud = curBaud;
        s.pvtPort = strstr( port, "ACM" ) ? 3 : 1;
        double nextPoll = 0, nextSweep = 0;

        while( !stopping ) {
            if( s.autobaud && garbled( &s ) && now_mono() >= nextSweep ) {
                fprintf( stderr, "gpsfeed: data at %d baud is not valid NMEA or UBX; searching for the receiver's rate\n", curBaud );
                int found = findRate( fd, curBaud, minBaud, maxBaud, false );   // (known wrong rate: no poll)
                if( found ) {
                    fprintf( stderr, "gpsfeed: receiver found at %d baud\n", found );
                    curBaud = found;
                    feedReset( &s );
                    s.baud = curBaud;
                    nextPoll = 0;
                } else {
                    fprintf( stderr, "gpsfeed: no receiver data found from %d to %d baud; staying at %d baud, trying again in 60 s\n",
                             minBaud, maxBaud, curBaud );
                    setTermOptionsBaud( fd, curBaud );
                    nextSweep = now_mono() + 60;
                }
            }
            // requests are never sent while the data is garbled: at a wrong rate they only make frame errors
            if( now_mono() >= nextPoll && !garbled( &s ) ) {
                bool waiting = false;                               // the NAV-PVT rate answer is still awaited: ask nothing else yet
                if( s.useUbx ) {
                    if( s.pvtState == 0 ) {                          // first: what is the rate now?
                        sendPvtRatePoll( fd );
                        s.pvtState = 1;
                        s.pvtAskedAt = now_mono();
                    }
                    if( s.pvtState == 1 && now_mono() - s.pvtAskedAt >= 1.5 ) {     // no answer: enable, but do not switch off later
                        if( verbose ) fprintf( stderr, "gpsfeed: no answer to the UBX-NAV-PVT rate poll; it will be left on at exit\n" );
                        s.pvtOrig = -1;
                        s.pvtState = 2;
                    }
                    if( s.pvtState == 2 ) { sendPvtRate( fd, 1 ); s.pvtEnabled = true; nextPoll = now_mono() + 30; }
                    else { waiting = true; nextPoll = now_mono() + 0.25; }
                } else
                    nextPoll = now_mono() + 30;
                if( s.leapEnabled && !waiting ) sendTimelsPoll( fd );
            }

            checkSilence( &s );
            bool qWatch = qMaster >= 0 && now_mono() >= qSkipUntil;
            struct pollfd pf[2] = { { .fd = fd, .events = POLLIN }, { .fd = qWatch ? qMaster : -1, .events = POLLIN } };
            int pr = poll( pf, 2, 1000 );
            if( pr < 0 ) { if( errno == EINTR ) continue; perror( "gpsfeed: poll" ); break; }
            if( pr == 0 ) continue;
            if( pf[1].revents ) {
                uint8_t qb[256];
                ssize_t qn = (pf[1].revents & POLLIN) ? read( qMaster, qb, sizeof qb ) : -1;
                if( qn > 0 ) queryClientBytes( fd, !garbled( &s ), qb, qn );
                else if( !(qn < 0 && (errno == EINTR || errno == EAGAIN)) ) { qSkipUntil = now_mono() + 0.2; qParser.state = U_IDLE; }
            }
            struct pollfd p = pf[0];
            if( p.revents == 0 ) continue;
            if( (p.revents & (POLLHUP | POLLERR | POLLNVAL)) && !(p.revents & POLLIN) ) break;

            uint8_t buf[512];
            ssize_t n = read( fd, buf, sizeof buf );
            if( n == 0 ) break;
            if( n < 0 ) { if( errno == EINTR || errno == EAGAIN ) continue; break; }   // EIO: the port is gone

            struct timeval arrival;           // stamped once per read(), see "known weaknesses" below
            gettimeofday( &arrival, NULL );
            if( qMaster >= 0 ) { ssize_t w = write( qMaster, buf, (size_t) n ); (void) w; }   // copy for the client, if any
            handleBytes( &s, buf, n, &arrival );
        }
        if( stopping ) restorePvt( fd, &s );
        close( fd );
        if( !stopping ) {
            fprintf( stderr, "gpsfeed: lost %s, reopening\n", port );
            pause_s( 1 );
        }
    }
    close( s.sock );
    queryClose();
    iniparser_freedict( gpsctlConf );
    return 0;
}

// Known weaknesses (deliberately not fixed):
//  - arrival is stamped once per read(), so a ZDA that arrives in the same chunk as other sentences gets the
//    chunk's time, late by the other sentences' transmission time (a few ms at 115200).  Harmless for labelling
//    a second (needs < 0.5 s) but the offset then carries that error; chrony's `offset` option absorbs the mean.
//  - the leap indicator comes from UBX-NAV-TIMELS (M8, 24-byte body), polled every 30 s and trusted for 2 minutes;
//    if the receiver does not answer, leap stays 0.  Whether chrony uses it depends on the source being selected
//    (here it is noselect and leapseclist in chrony.conf still applies).
//  - -a does not configure the receiver; it follows the receiver to whatever rate it finds and does not set it back (ublox-init does that
//    at the next boot).
