//
// gpsfeed - PROTOTYPE (not part of the build, not reviewed for release)
//
// Reads NMEA from the GPS and feeds chrony's SOCK refclock directly, so gpsd is not needed.
// chrony reads the PPS edge itself; this program only labels the second (use it with "noselect"
// in chrony.conf, exactly as gpsd's SOCK is used).
//
//   gpsfeed [-B baud] [-c conf] [-s socket] [-v]
//
// Configuration (gpsctl.conf):  [gpsctl] port = ...   and, new:  [chrony] socket = ...
//
// Sample sent per good ZDA sentence (when the latest RMC says status A, no older than 2 s):
//   tv     = system time when the sentence arrived
//   offset = (UTC time in the sentence) - tv        (a negative number of a few tens of ms)
//   pulse  = 0, leap = 0 (leap seconds come from chrony's leapseclist)
//
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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

static int sendSample( int sock, const char *path, const struct timeval *tv, double offset ) {
    struct sock_sample s;
    memset( &s, 0, sizeof s );
    s.tv = *tv;
    s.offset = offset;
    s.magic = SOCK_MAGIC;
    struct sockaddr_un addr;
    memset( &addr, 0, sizeof addr );
    addr.sun_family = AF_UNIX;
    snprintf( addr.sun_path, sizeof addr.sun_path, "%s", path );
    return (int) sendto( sock, &s, sizeof s, 0, (struct sockaddr *) &addr, sizeof addr );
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
    const char *sockPath = sockOverride ? sockOverride
                         : iniparser_getstring( gpsctlConf, "chrony:socket", "/var/run/chrony.clk.ttyAMA0.sock" );

    int fd = open( port, O_RDWR | O_NOCTTY | O_CLOEXEC );
    if( fd < 0 ) { fprintf( stderr, "gpsfeed: cannot open %s: %s\n", port, strerror( errno ) ); return 1; }
    slReturn r = setTermOptions( fd, baud, 8, 1, false, false );
    if( isErrorReturn( r ) ) { fprintf( stderr, "gpsfeed: cannot set up %s at %d baud\n", port, baud ); return 1; }

    int sock = socket( AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0 );
    if( sock < 0 ) { perror( "gpsfeed: socket" ); return 1; }

    signal( SIGINT, onSignal );
    signal( SIGTERM, onSignal );

    char line[256];
    size_t len = 0;
    bool overflow = false;
    double lastGood = -1e9;       // monotonic time of the last RMC with status A
    bool sendFailing = false;
    long sent = 0;

    fprintf( stderr, "gpsfeed: %s at %d baud -> %s\n", port, baud, sockPath );
    while( !stopping ) {
        struct pollfd p = { .fd = fd, .events = POLLIN };
        int pr = poll( &p, 1, 1000 );
        if( pr < 0 ) { if( errno == EINTR ) continue; perror( "gpsfeed: poll" ); break; }
        if( pr == 0 ) continue;
        if( p.revents & (POLLHUP | POLLERR) && !(p.revents & POLLIN) ) { fprintf( stderr, "gpsfeed: port hung up\n" ); break; }

        char buf[512];
        ssize_t n = read( fd, buf, sizeof buf );
        if( n == 0 ) { fprintf( stderr, "gpsfeed: port closed\n" ); break; }
        if( n < 0 ) { if( errno == EINTR || errno == EAGAIN ) continue; perror( "gpsfeed: read" ); break; }

        struct timeval arrival;                         // stamped once per read(), see "known weaknesses" below
        gettimeofday( &arrival, NULL );

        for( ssize_t i = 0; i < n; i++ ) {
            char c = buf[i];
            if( c == '$' ) { len = 0; overflow = false; }
            if( c == '\r' || c == '\n' ) {
                if( len > 0 && !overflow ) {
                    line[len] = '\0';
                    if( nmeaChecksumOk( line ) ) {
                        char *f[24];
                        int nf = splitFields( line, f, 24 );
                        // talker id is 2 characters, then the sentence type
                        if( nf >= 3 && strlen( f[0] ) == 5 && strcmp( f[0] + 2, "RMC" ) == 0 ) {
                            if( f[2][0] == 'A' ) lastGood = now_mono();
                        } else if( nf >= 5 && strlen( f[0] ) == 5 && strcmp( f[0] + 2, "ZDA" ) == 0 ) {
                            int hh, mm, ss, day, mon, year;
                            double frac = 0;
                            if( sscanf( f[1], "%2d%2d%2d", &hh, &mm, &ss ) == 3 ) {
                                const char *dot = strchr( f[1], '.' );
                                if( dot ) frac = atof( dot );
                                day = atoi( f[2] ); mon = atoi( f[3] ); year = atoi( f[4] );
                                if( year >= 2020 && mon >= 1 && mon <= 12 && day >= 1 && day <= 31 &&
                                    hh < 24 && mm < 60 && ss < 61 ) {
                                    struct tm tm;
                                    memset( &tm, 0, sizeof tm );
                                    tm.tm_year = year - 1900; tm.tm_mon = mon - 1; tm.tm_mday = day;
                                    tm.tm_hour = hh; tm.tm_min = mm; tm.tm_sec = ss;
                                    double gps = (double) timegm( &tm ) + frac;
                                    double arr = arrival.tv_sec + arrival.tv_usec / 1e6;
                                    double offset = gps - arr;
                                    bool fixOk = now_mono() - lastGood < 2.0;
                                    if( fixOk && offset > -0.9 && offset < 0.9 ) {
                                        if( sendSample( sock, sockPath, &arrival, offset ) < 0 ) {
                                            if( !sendFailing )
                                                fprintf( stderr, "gpsfeed: cannot send to %s: %s (will keep trying)\n",
                                                         sockPath, strerror( errno ) );
                                            sendFailing = true;
                                        } else {
                                            if( sendFailing ) fprintf( stderr, "gpsfeed: sending again\n" );
                                            sendFailing = false;
                                            sent++;
                                            if( verbose ) fprintf( stderr, "sample %ld offset %+.6f\n", sent, offset );
                                        }
                                    } else if( verbose ) {
                                        fprintf( stderr, "skipped ZDA: %s\n", fixOk ? "offset out of range" : "no valid fix" );
                                    }
                                }
                            }
                        }
                    } else if( verbose > 1 ) {
                        fprintf( stderr, "bad checksum: %s\n", line );
                    }
                }
                len = 0;
            } else if( len < sizeof line - 1 ) {
                line[len++] = c;
            } else {
                overflow = true;
            }
        }
    }
    close( sock );
    close( fd );
    iniparser_freedict( gpsctlConf );
    return 0;
}

// Known weaknesses of this prototype (deliberately not fixed):
//  - arrival is stamped once per read(), so a ZDA that arrives in the same chunk as other sentences gets the
//    chunk's time, late by the other sentences' transmission time (a few ms at 115200).  Harmless for labelling
//    a second (needs < 0.5 s) but the offset then carries that error; chrony's `offset` option absorbs the mean.
//  - leap is always 0, no leap-second awareness; no reconnect after port hangup (exits, systemd restarts it);
//  - the baud rate is not discovered (gpsctl/ublox-init has already configured the receiver).
