//
// gpsfeed - PROTOTYPE (not part of the build, not reviewed for release)
//
// Reads NMEA from the GPS and feeds chrony's SOCK refclock directly, so gpsd is not needed.
// chrony reads the PPS edge itself; this program only labels the second (use it with "noselect"
// in chrony.conf, exactly as gpsd's SOCK is used).
//
//   gpsfeed [-B baud] [-c conf] [-s socket] [-v]
//
// Configuration (gpsctl.conf):  [gpsctl] port = ...   and, new:  [chrony] socket = ..., leap = yes/no,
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
//            (it owns the port, so the reply simply arrives in the NMEA stream).  [chrony] leap = no turns this off.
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
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <time.h>
#include <poll.h>
#include <getopt.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include "iniparser.h"
#include "sl_return.h"
#include "sl_serial.h"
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
    bool sendFailing;
    long sent;
    int leap;                 // 0, 1 or 2, from the last NAV-TIMELS
    double leapUntil;         // monotonic time after which that answer is too old to use
    ubxParser ubx;
} feed;

static void feedReset( feed *s ) {      // after (re)opening the port
    s->len = 0; s->overflow = false; s->lastGood = -1e9; s->lastZda = now_mono(); s->ubx.state = U_IDLE;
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
static void sendPvtEnable( int fd ) {
    uint8_t f[11] = { 0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0x01, 0x07, 0x01, 0, 0 };
    uint8_t a = 0, b = 0;
    for( int i = 2; i < 9; i++ ) { a += f[i]; b += a; }
    f[9] = a; f[10] = b;
    if( write( fd, f, sizeof f ) < 0 && verbose > 1 ) fprintf( stderr, "gpsfeed: enable write failed: %s\n", strerror( errno ) );
}

static void handleBytes( feed *s, const uint8_t *buf, ssize_t n, const struct timeval *arrival ) {
    for( ssize_t i = 0; i < n; i++ ) {
        uint8_t c = buf[i];
        if( s->ubx.state != U_IDLE ) {                     // inside a UBX frame: these bytes are not NMEA
            if( ubxFeed( &s->ubx, c ) && s->ubx.cls == 0x01 ) {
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

static int openPort( const char *port, int baud ) {
    int fd = open( port, O_RDWR | O_NOCTTY | O_CLOEXEC );
    if( fd < 0 ) return -1;
    slReturn r = setTermOptions( fd, baud, 8, 1, false, false );
    if( isErrorReturn( r ) ) { close( fd ); return -1; }
    return fd;
}

static void pause_s( double seconds ) {      // sleeps in 100 ms steps so a signal ends it promptly
    for( int i = 0; i < (int) (seconds * 10) && !stopping; i++ ) usleep( 100000 );
}

int main( int argc, char **argv ) {
    const char *confFile = "/etc/gpsctl.conf";
    const char *sockOverride = NULL;
    int baud = 115200;
    int opt;
    while( (opt = getopt( argc, argv, "B:c:s:v" )) != -1 ) {
        switch( opt ) {
            case 'B': baud = atoi( optarg ); break;
            case 'c': confFile = optarg; break;
            case 's': sockOverride = optarg; break;
            case 'v': verbose++; break;
            default:
                fprintf( stderr, "usage: gpsfeed [-B baud] [-c conf] [-s socket] [-v]\n" );
                return 2;
        }
    }

    gpsctlConf = iniparser_load( confFile );
    if( gpsctlConf == NULL ) { fprintf( stderr, "gpsfeed: cannot read %s\n", confFile ); return 1; }
    const char *port = iniparser_getstring( gpsctlConf, "gpsctl:port", "/dev/serial0" );

    feed s;
    memset( &s, 0, sizeof s );
    s.sockPath = sockOverride ? sockOverride
               : iniparser_getstring( gpsctlConf, "chrony:socket", "/var/run/chrony.clk.ttyAMA0.sock" );
    s.leapEnabled = iniparser_getboolean( gpsctlConf, "chrony:leap", 1 ) != 0;
    const char *source = iniparser_getstring( gpsctlConf, "chrony:source", "nmea" );
    if( strcasecmp( source, "ubx" ) == 0 ) s.useUbx = true;
    else if( strcasecmp( source, "nmea" ) != 0 )
        fprintf( stderr, "gpsfeed: [chrony] source = \"%s\" is not nmea or ubx; using nmea\n", source );
    s.sock = socket( AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0 );
    if( s.sock < 0 ) { perror( "gpsfeed: socket" ); return 1; }

    signal( SIGINT, onSignal );
    signal( SIGTERM, onSignal );

    fprintf( stderr, "gpsfeed: %s at %d baud -> %s, leap info %s, time from %s\n", port, baud, s.sockPath,
             s.leapEnabled ? "on" : "off", s.useUbx ? "UBX-NAV-PVT" : "NMEA" );

    bool openFailed = false;
    while( !stopping ) {
        int fd = openPort( port, baud );
        if( fd < 0 ) {
            if( !openFailed ) fprintf( stderr, "gpsfeed: cannot open %s (%s), retrying every 2 s\n", port, strerror( errno ) );
            openFailed = true;
            pause_s( 2 );
            continue;
        }
        if( openFailed ) fprintf( stderr, "gpsfeed: %s opened again\n", port );
        openFailed = false;
        feedReset( &s );
        double nextPoll = 0;

        while( !stopping ) {
            if( now_mono() >= nextPoll ) {
                if( s.leapEnabled ) sendTimelsPoll( fd );
                if( s.useUbx ) sendPvtEnable( fd );
                nextPoll = now_mono() + 30;
            }

            struct pollfd p = { .fd = fd, .events = POLLIN };
            int pr = poll( &p, 1, 1000 );
            if( pr < 0 ) { if( errno == EINTR ) continue; perror( "gpsfeed: poll" ); break; }
            if( pr == 0 ) continue;
            if( (p.revents & (POLLHUP | POLLERR | POLLNVAL)) && !(p.revents & POLLIN) ) break;

            uint8_t buf[512];
            ssize_t n = read( fd, buf, sizeof buf );
            if( n == 0 ) break;
            if( n < 0 ) { if( errno == EINTR || errno == EAGAIN ) continue; break; }   // EIO: the port is gone

            struct timeval arrival;           // stamped once per read(), see "known weaknesses" below
            gettimeofday( &arrival, NULL );
            handleBytes( &s, buf, n, &arrival );
        }
        close( fd );
        if( !stopping ) {
            fprintf( stderr, "gpsfeed: lost %s, reopening\n", port );
            pause_s( 1 );
        }
    }
    close( s.sock );
    iniparser_freedict( gpsctlConf );
    return 0;
}

// Known weaknesses of this prototype (deliberately not fixed):
//  - arrival is stamped once per read(), so a ZDA that arrives in the same chunk as other sentences gets the
//    chunk's time, late by the other sentences' transmission time (a few ms at 115200).  Harmless for labelling
//    a second (needs < 0.5 s) but the offset then carries that error; chrony's `offset` option absorbs the mean.
//  - the leap indicator comes from UBX-NAV-TIMELS (M8, 24-byte body), polled every 30 s and trusted for 2 minutes;
//    if the receiver does not answer, leap stays 0.  Whether chrony uses it depends on the source being selected
//    (here it is noselect and leapseclist in chrony.conf still applies).
//  - the baud rate is not discovered (gpsctl/ublox-init has already configured the receiver).
