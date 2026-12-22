/*
 * confcheck.c: gpsctl --validate, which checks a gpsctl.conf and says what is wrong with it.
 *
 * The file is checked in four ways:
 *   - every section and entry in it must be one that gpsctl or gpsfeed reads (a misspelt one is otherwise ignored without
 *     a word, and the default is used), and is reported with the nearest real name;
 *   - every entry that gpsctl reads should be in it (missing entries are only a warning: the default is used).  gpsfeed's
 *     entries are not asked for, as gpsctl does not need them, but they are checked when they are there;
 *   - every value is read by the same functions that gpsctl itself reads it with, so "nonsensical" means exactly what it
 *     means in a real run (not a number, out of range, not a yes/no, not a name that is known, ...);
 *   - an entry given twice (iniparser keeps the last one without saying so), and settings that contradict each other.
 *
 * The table of entries below is the list of everything gpsctl and gpsfeed read from the file.  When a getConfig...() call
 * is added, changed or removed in ublox.c, gpsctl.c or gpsfeed.c, change the table to match (types, ranges and defaults
 * are repeated here, as the readers take them as arguments).
 */

#include <ctype.h>
#include <grp.h>
#include <limits.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>
#include "confcheck.h"
#include "dictionary.h"
#include "iniparser.h"
#include "ublox.h"

typedef enum {
    tBool, tInt, tDouble, tBaud, tBaudOrNone, tSync, tNmeaVersion, tUtc, tDynModel, tFixMode, tChannels,
    tSocketPath,    // an absolute path
    tDevicePath,    // an absolute path, usually under /dev
    tSource,        // nmea or ubx
    tGroup          // a group name
} valueType;

typedef struct {
    const char *section;    // as the example file writes it
    const char *key;
    valueType   type;
    double      def;        // the default (a number, as the reader takes it)
    const char *defText;    // the default as it is written in the file, for messages
    double      lo, hi;     // the range, for tInt and tDouble
    bool        optional;   // no line means something deliberate, so a missing entry is not mentioned
} entry;

#define I32MAX 2147483647.0
#define CHANNELS(sec, mn, mx) \
    { sec, "minimum channels", tChannels, mn, #mn, 0, 255, false }, \
    { sec, "maximum channels", tChannels, mx, #mx, 0, 255, false }

static const entry table[] = {
    { "gpsctl", "port",                 tDevicePath, 0, "/dev/serial0", 0, 0, false },
    { "gpsctl", "sync method",          tSync, 3, "ubx", 0, 0, false },
    { "gpsctl", "verbosity",            tInt, 1, "1", INT_MIN, INT_MAX, false },
    { "gpsctl", "baud rate",            tBaudOrNone, 0, "leave the receiver alone", 0, 0, false },
    { "gpsctl", "autobaud minimum",     tBaud, 9600, "9600", 0, 0, false },
    { "gpsctl", "autobaud maximum",     tBaud, 921600, "921600", 0, 0, false },
    { "gpsctl", "prefer beidou to glonass if both enabled", tBool, 0, "no", 0, 0, false },

    { "gpsfeed", "socket",              tSocketPath, 0, "/var/run/chrony.clk.ttyAMA0.sock", 0, 0, false },
    { "gpsfeed", "source",              tSource, 0, "nmea", 0, 0, false },
    { "gpsfeed", "leap",                tBool, 1, "yes", 0, 0, false },
    { "gpsfeed", "query port",          tSocketPath, 0, "none", 0, 0, true },
    { "gpsfeed", "query group",         tGroup, 0, "the receiver port's group", 0, 0, true },

    { "NMEA", "enabled",                tBool, -1, "leave it alone", 0, 0, false },
    { "NMEA", "version",                tNmeaVersion, 0x41, "4.1", 0, 0, false },
    { "NMEA", "GGA", tBool, 0, "off", 0, 0, false }, { "NMEA", "GLL", tBool, 0, "off", 0, 0, false },
    { "NMEA", "GSA", tBool, 0, "off", 0, 0, false }, { "NMEA", "GSV", tBool, 0, "off", 0, 0, false },
    { "NMEA", "RMC", tBool, 1, "on", 0, 0, false },  { "NMEA", "VTG", tBool, 0, "off", 0, 0, false },
    { "NMEA", "GRS", tBool, 0, "off", 0, 0, false }, { "NMEA", "GST", tBool, 0, "off", 0, 0, false },
    { "NMEA", "ZDA", tBool, 1, "on", 0, 0, false },

    { "GPS",     "enabled", tBool, 1, "yes", 0, 0, false }, CHANNELS("GPS", 8, 16),
    { "SBAS",    "enabled", tBool, 0, "no",  0, 0, false }, CHANNELS("SBAS", 1, 3),
    { "Galileo", "enabled", tBool, 1, "yes", 0, 0, false }, CHANNELS("Galileo", 4, 8),
    { "Beidou",  "enabled", tBool, 0, "no",  0, 0, false }, CHANNELS("Beidou", 8, 16),
    { "IMES",    "enabled", tBool, 0, "no",  0, 0, false }, CHANNELS("IMES", 0, 8),
    { "QZSS",    "enabled", tBool, 0, "no",  0, 0, false }, CHANNELS("QZSS", 0, 3),
    { "GLONASS", "enabled", tBool, 1, "yes", 0, 0, false }, CHANNELS("GLONASS", 8, 14),

    { "Navigation Engine", "Dynamic model",                  tDynModel, 2, "Stationary", 0, 0, false },
    { "Navigation Engine", "Fix mode",                       tFixMode, 2, "3D only", 0, 0, false },
    { "Navigation Engine", "Fixed altitude (2D)",            tDouble, 0, "0", -21474836.48, 21474836.47, false },
    { "Navigation Engine", "Fixed altitude variance (2D)",   tDouble, 0, "0", 0.0, 429496.7295, false },
    { "Navigation Engine", "Minimum elevation",              tInt, 20, "20", -90, 90, false },
    { "Navigation Engine", "Position DoP mask",              tDouble, 10, "10", 0.0, 6553.5, false },
    { "Navigation Engine", "Time DoP mask",                  tDouble, 10, "10", 0.0, 6553.5, false },
    { "Navigation Engine", "Position accuracy mask",         tInt, 40, "40", 0, 65535, false },
    { "Navigation Engine", "Time accuracy mask",             tInt, 40, "40", 0, 65535, false },
    { "Navigation Engine", "Static hold threshold",          tInt, 0, "0", 0, 255, false },
    { "Navigation Engine", "Dynamic GNSS timeout",           tInt, 60, "60", 0, 255, false },
    { "Navigation Engine", "Threshold above C/No",           tInt, 8, "8", 0, 255, false },
    { "Navigation Engine", "C/No threshold",                 tInt, 20, "20", 0, 255, false },
    { "Navigation Engine", "Minimum satellite C/No",         tInt, 0, "the receiver's own", 0, 255, false },
    { "Navigation Engine", "Static hold max distance",       tInt, 0, "0", 0, 65535, false },
    { "Navigation Engine", "UTC standard",                   tUtc, 3, "USNO", 0, 0, false },

    { "Time Pulse", "Antenna cable delay",      tInt, 56, "56", -32768, 32767, false },
    { "Time Pulse", "RF group delay",           tInt, 20, "20", -32768, 32767, false },
    { "Time Pulse", "Unlocked pulse period",    tInt, 1000000, "1000000", 0, I32MAX, false },
    { "Time Pulse", "Unlocked pulse length",    tInt, 0, "0", 0, I32MAX, false },
    { "Time Pulse", "Locked pulse period",      tInt, 1000000, "1000000", 0, I32MAX, false },
    { "Time Pulse", "Locked pulse length",      tInt, 500000, "500000", 0, I32MAX, false },
    { "Time Pulse", "User configurable delay",  tInt, 0, "0", -I32MAX - 1, I32MAX, false },
};
#define NENTRIES (sizeof table / sizeof table[0])

// Who is asking.  gpsctl and gpsfeed read the same file but different parts of it, and gpsfeed is not run everywhere, so
// each is asked about its own entries: gpsctl is not asked for [gpsfeed] entries (they are checked if they are there), and
// gpsfeed is asked for its own and for the few of gpsctl's that it reads ([gpsctl] port, baud rate, autobaud minimum and
// maximum), and not for the rest.  A misspelt or repeated entry is reported whoever asks, as it is the file's fault.
static bool forFeed;

static bool isFeedEntry(const entry *e) { return strcmp(e->section, "gpsfeed") == 0; }

// gpsfeed reads these entries of gpsctl's sections
static bool feedReadsOfGpsctl(const entry *e) {
    return strcmp(e->section, "gpsctl") == 0 &&
           (strcmp(e->key, "port") == 0 || strcmp(e->key, "baud rate") == 0 ||
            strcmp(e->key, "autobaud minimum") == 0 || strcmp(e->key, "autobaud maximum") == 0);
}

// Should a missing entry be mentioned?
static bool asked(const entry *e) {
    if (e->optional) return false;
    return forFeed ? (isFeedEntry(e) || feedReadsOfGpsctl(e)) : !isFeedEntry(e);
}

// Is the entry's value worth checking?  (The NMEA entries gpsfeed doesn't read, but it needs RMC, which they decide.)
static bool checked(const entry *e) {
    if (!forFeed) return true;
    return isFeedEntry(e) || feedReadsOfGpsctl(e) ||
           (strcmp(e->section, "NMEA") == 0 && (strcmp(e->key, "enabled") == 0 || strcmp(e->key, "RMC") == 0));
}


// ---------------------------------------------------------------------------------------------------------------
// The report

// fatal: the program would stop or refuse to start.  error: something is wrong, but the program carries on (the message says
// what it does instead).  warning: probably not what was meant.  note: for information.
typedef enum { levelFatal, levelError, levelWarning, levelNote } level;

static int fatals, errors, warnings;

// The findings are collected and printed in the order of the file's lines
typedef struct { level lv; int line; char text[ 700 ]; int order; } finding;
static finding *found;
static size_t nfound, capFound;

// where the lines of the file are, found by a scan of the text (iniparser keeps no line numbers)
typedef struct { int line; char section[ 80 ]; char key[ 160 ]; char raw[ 160 ]; bool isSection; } fileLine;
static fileLine *lines;
static size_t nlines;

static void say(level lv, int line, const char *where, const char *fmt, ...) __attribute__((format(printf, 4, 5)));
static void say(level lv, int line, const char *where, const char *fmt, ...) {
    char text[ 600 ];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    if (lv == levelFatal) fatals++;
    else if (lv == levelError) errors++;
    else if (lv == levelWarning) warnings++;
    if (nfound == capFound) {
        capFound = capFound ? capFound * 2 : 64;
        found = realloc(found, capFound * sizeof *found);
        if (found == NULL) { nfound = capFound = 0; return; }
    }
    finding *f = &found[nfound];
    f->lv = lv;
    f->line = line;
    f->order = (int) nfound;
    snprintf(f->text, sizeof f->text, "%s%s%s", where ? where : "", where ? ": " : "", text);
    nfound++;
}

static int byLine(const void *pa, const void *pb) {
    const finding *a = pa, *b = pb;
    int la = a->line ? a->line : INT_MAX, lb = b->line ? b->line : INT_MAX;   // findings about no one line come last
    if (la != lb) return la < lb ? -1 : 1;
    return a->order - b->order;
}

static void printFindings(void) {
    if (nfound > 0) qsort(found, nfound, sizeof *found, byLine);
    for (size_t i = 0; i < nfound; i++) {
        char place[ 24 ] = "";
        if (found[i].line > 0) snprintf(place, sizeof place, "line %d: ", found[i].line);
        printf("  %-8s %s%s\n", found[i].lv == levelFatal ? "fatal:" : found[i].lv == levelError ? "error:" : found[i].lv == levelWarning ? "warning:" : "note:",
               place, found[i].text);
    }
}

static void lower(char *dst, size_t size, const char *src) {
    size_t i = 0;
    for (; src[i] && i + 1 < size; i++) dst[i] = (char) tolower((unsigned char) src[i]);
    dst[i] = 0;
}

static char *trim(char *s) {
    while (isspace((unsigned char) *s)) s++;
    size_t n = strlen(s);
    while (n > 0 && isspace((unsigned char) s[n - 1])) s[--n] = 0;
    return s;
}

// Reads the file's lines, noting each section header and each "key = value" with the section it is in.
static void scanFile(const char *path) {
    FILE *f = fopen(path, "r");
    if (f == NULL) return;
    char buf[ 1024 ], section[ 80 ] = "";
    int number = 0;
    size_t cap = 0;
    while (fgets(buf, sizeof buf, f)) {
        number++;
        char *s = trim(buf);
        if (*s == 0 || *s == ';' || *s == '#') continue;
        fileLine fl = { number, "", "", "", false };
        if (*s == '[') {
            char *close = strchr(s, ']');
            if (close == NULL) continue;
            *close = 0;
            char *name = trim(s + 1);
            snprintf(fl.raw, sizeof fl.raw, "%s", name);
            lower(section, sizeof section, name);
            snprintf(fl.section, sizeof fl.section, "%s", section);
            fl.isSection = true;
        } else {
            char *eq = strchr(s, '=');
            if (eq == NULL) continue;
            *eq = 0;
            char *name = trim(s);
            snprintf(fl.raw, sizeof fl.raw, "%s", name);
            lower(fl.key, sizeof fl.key, name);
            snprintf(fl.section, sizeof fl.section, "%s", section);
        }
        if (nlines == cap) {
            cap = cap ? cap * 2 : 128;
            lines = realloc(lines, cap * sizeof *lines);
            if (lines == NULL) { nlines = 0; fclose(f); return; }
        }
        lines[nlines++] = fl;
    }
    fclose(f);
}

// The line of an entry (the last one, which is the one that counts), or 0; prior, if given, gets the one before it.
static int lineOf(const char *lsection, const char *lkey, int *prior) {
    int last = 0, before = 0;
    for (size_t i = 0; i < nlines; i++)
        if (!lines[i].isSection && strcmp(lines[i].section, lsection) == 0 && strcmp(lines[i].key, lkey) == 0) {
            before = last;
            last = lines[i].line;
        }
    if (prior) *prior = before;
    return last;
}

static int lineOfSection(const char *lsection) {
    for (size_t i = 0; i < nlines; i++)
        if (lines[i].isSection && strcmp(lines[i].section, lsection) == 0) return lines[i].line;
    return 0;
}


// ---------------------------------------------------------------------------------------------------------------
// Names that are nearly right

static int distance(const char *a, const char *b) {
    size_t la = strlen(a), lb = strlen(b);
    if (la > 90 || lb > 90) return 99;
    int row[ 92 ];
    for (size_t j = 0; j <= lb; j++) row[j] = (int) j;
    for (size_t i = 1; i <= la; i++) {
        int diag = row[0];
        row[0] = (int) i;
        for (size_t j = 1; j <= lb; j++) {
            int up = row[j];
            int cost = (a[i - 1] == b[j - 1]) ? 0 : 1;
            int best = diag + cost;
            if (row[j] + 1 < best) best = row[j] + 1;
            if (row[j - 1] + 1 < best) best = row[j - 1] + 1;
            row[j] = best;
            diag = up;
        }
    }
    return row[lb];
}

static bool near(int d, const char *name) {
    int len = (int) strlen(name);
    return d <= 2 || d <= len / 4;
}

// Is this section one the table has?  (case does not matter)
static bool knownSection(const char *lsection) {
    char l[ 80 ];
    for (size_t i = 0; i < NENTRIES; i++) {
        lower(l, sizeof l, table[i].section);
        if (strcmp(l, lsection) == 0) return true;
    }
    return false;
}

static const char *nearestSection(const char *lsection) {
    const char *best = NULL;
    int bestd = 99;
    char l[ 80 ];
    for (size_t i = 0; i < NENTRIES; i++) {
        lower(l, sizeof l, table[i].section);
        int d = distance(lsection, l);
        if (d < bestd && near(d, l)) { bestd = d; best = table[i].section; }
    }
    return best;
}

// The nearest of some names to what was written (ignoring case and spaces around it), or NULL if none is near.
static const char *nearestName(const char *text, const char *const *names, size_t count) {
    char t[ 160 ];
    lower(t, sizeof t, text);
    char *start = trim(t);
    const char *best = NULL;
    int bestd = 99;
    for (size_t i = 0; i < count; i++) {
        char l[ 160 ];
        lower(l, sizeof l, names[i]);
        int d = distance(start, l);
        if (d < bestd && near(d, l)) { bestd = d; best = names[i]; }
    }
    return best;
}

// The names that the settings written as a number or a name may be written as (as the readers in ublox.c and gpsctl.c have them)
static const char *const syncNames[]  = { "ascii", "nmea", "ubx" };
static const char *const dynNames[]   = { "Portable", "Stationary", "Pedestrian", "Automotive", "Sea", "Air1G", "Air2G", "Air4G", "Watch", "Bike" };
static const char *const fixNames[]   = { "2D only", "3D only", "Auto 2D/3D" };
static const char *const utcNames[]   = { "Auto", "USNO", "GLONASS", "BeiDou" };
static const char *const sourceNames[] = { "nmea", "ubx" };
#define NAMES(list) list, sizeof list / sizeof list[0]

static const entry *nearestKey(const char *lsection, const char *lkey) {
    const entry *best = NULL;
    int bestd = 99;
    char ls[ 80 ], lk[ 160 ];
    for (size_t i = 0; i < NENTRIES; i++) {
        lower(ls, sizeof ls, table[i].section);
        if (strcmp(ls, lsection) != 0) continue;
        lower(lk, sizeof lk, table[i].key);
        int d = distance(lkey, lk);
        if (d < bestd && near(d, lk)) { bestd = d; best = &table[i]; }
    }
    return best;
}

static const entry *findEntry(const char *lsection, const char *lkey) {
    char ls[ 80 ], lk[ 160 ];
    for (size_t i = 0; i < NENTRIES; i++) {
        lower(ls, sizeof ls, table[i].section);
        lower(lk, sizeof lk, table[i].key);
        if (strcmp(ls, lsection) == 0 && strcmp(lk, lkey) == 0) return &table[i];
    }
    return NULL;
}


// For a section whose name is nothing like a real one: the one section that has more than half of its entries, if any.
static const char *sectionByEntries(const dictionary *d, const char *lsection, int count) {
    const char *best = NULL, *previous = "";
    int bestn = 0;
    bool tie = false;
    size_t len = strlen(lsection);
    for (size_t i = 0; i < NENTRIES; i++) {
        if (strcmp(table[i].section, previous) == 0) continue;      // (the table is grouped by section)
        previous = table[i].section;
        char ls[ 80 ];
        lower(ls, sizeof ls, previous);
        int n = 0;
        for (unsigned j = 0; j < d->n; j++)
            if (strncmp(d->key[j], lsection, len) == 0 && d->key[j][len] == ':' && findEntry(ls, d->key[j] + len + 1)) n++;
        if (n > bestn) { bestn = n; best = previous; tie = false; }
        else if (n == bestn) tie = true;
    }
    return (!tie && bestn * 2 > count) ? best : NULL;
}

static const entry *lookup(const char *section, const char *key) {
    char ls[ 80 ], lk[ 160 ];
    lower(ls, sizeof ls, section);
    lower(lk, sizeof lk, key);
    return findEntry(ls, lk);
}


// ---------------------------------------------------------------------------------------------------------------
// Values

typedef struct { char key[ 256 ]; char text[ 512 ]; bool present; bool bad; double value; } valueInfo;
static valueInfo values[ NENTRIES ];
static char lastWarning[ 512 ];
static bool warned;

static void collect(const char *message) {
    snprintf(lastWarning, sizeof lastWarning, "%s", message);
    warned = true;
}

static void fullKey(const entry *e, char *out, size_t size) {
    char k[ 256 ];
    snprintf(k, sizeof k, "%s:%s", e->section, e->key);
    lower(out, size, k);
}

// Reads an entry exactly as the program does, and notes whether the reader complained.
static double readEntry(const entry *e, bool *bad) {
    char key[ 256 ];
    fullKey(e, key, sizeof key);
    warned = false;
    lastWarning[0] = 0;
    double v = 0;
    switch (e->type) {
        case tBool:        v = getConfigBool(key, (int) e->def); break;
        case tInt:         v = getConfigInt(key, (long) e->def, (long) e->lo, (long) e->hi); break;
        case tDouble:      v = getConfigDouble(key, e->def, e->lo, e->hi); break;
        case tBaud:        v = getConfigBaud(key, (int) e->def); break;
        case tBaudOrNone:  v = getConfigBaudOrNone(key); break;
        case tSync: {
            static const configName names[] = { { "ascii", 1 }, { "nmea", 2 }, { "ubx", 3 } };
            v = getConfigChoice(key, (long) e->def, 1, 3, names, 3, 3);
            break;
        }
        case tNmeaVersion: v = getConfigNMEAVersion(key, (int) e->def); break;
        case tUtc:         v = getConfigUTCStandard(key, (int) e->def); break;
        case tDynModel:    v = getConfigDynamicModel(key, (int) e->def); break;
        case tFixMode:     v = getConfigFixMode(key, (int) e->def); break;
        case tChannels:    v = getConfigChannels(key, (int) e->def); break;
        default: break;    // the text types are checked by the caller
    }
    *bad = warned;
    return v;
}

static const char *textOf(const dictionary *d, const entry *e) {
    char key[ 256 ];
    fullKey(e, key, sizeof key);
    return iniparser_getstring((dictionary *) d, key, NULL);
}

// the entry's name as it is written in the example file...
static void shown(const entry *e, char *out, size_t size) {
    snprintf(out, size, "[%s] %s", e->section, e->key);
}

static double valueOf(const entry *e) {
    return values[e - table].value;
}

static bool usable(const entry *e) {
    return !values[e - table].bad;
}

#define V(sec, k) valueOf(lookup(sec, k))
#define OK(sec, k) usable(lookup(sec, k))


static int entryLine(const entry *e) {
    char ls[ 80 ], lk[ 160 ];
    lower(ls, sizeof ls, e->section);
    lower(lk, sizeof lk, e->key);
    return lineOf(ls, lk, NULL);
}

// Checks one entry that is in the file.
static void checkValue(const dictionary *d, const entry *e) {
    valueInfo *vi = &values[e - table];
    const char *text = textOf(d, e);
    vi->present = (text != NULL);
    vi->value = e->def;
    if (text == NULL || !checked(e)) return;
    char name[ 300 ];
    shown(e, name, sizeof name);
    int line = entryLine(e);

    switch (e->type) {
        case tSocketPath:
        case tDevicePath:
            if (*text == 0) {
                if (!e->optional) say(levelError, line, name, "is empty");
            } else if (text[0] != '/') {
                say(levelError, line, name, "\"%s\" is not an absolute path; it would be used as written, relative to the directory the program runs in", text);
                vi->bad = true;
            } else if (e->type == tDevicePath && strncmp(text, "/dev/", 5) != 0) {
                say(levelWarning, line, name, "\"%s\" is not under /dev/, so it is not a serial port", text);
            }
            return;
        case tSource:
            if (strcasecmp(text, "nmea") != 0 && strcasecmp(text, "ubx") != 0) {
                const char *guess = nearestName(text, NAMES(sourceNames));
                if (guess) say(levelError, line, name, "\"%s\" is not nmea or ubx; gpsfeed would use nmea; did you mean \"%s\"?", text, guess);
                else say(levelError, line, name, "\"%s\" is not nmea or ubx; gpsfeed would use nmea", text);
                vi->bad = true;
            }
            return;
        case tGroup:
            if (*text && getgrnam(text) == NULL)
                say(levelWarning, line, name, "there is no group called \"%s\" on this machine", text);
            return;
        default:
            break;
    }

    bool bad;
    vi->value = readEntry(e, &bad);
    vi->bad = bad;
    if (bad) {
        // the readers' message begins with the key and " = "; the report says that part itself...
        char key[ 256 ];
        fullKey(e, key, sizeof key);
        const char *m = lastWarning;
        if (strncmp(m, key, strlen(key)) == 0) m += strlen(key);
        if (strncmp(m, " = ", 3) == 0) m += 3;
        char msg[ 512 ];
        snprintf(msg, sizeof msg, "%s", m);
        size_t n = strlen(msg);
        while (n > 0 && (msg[n - 1] == '\n' || msg[n - 1] == ' ')) msg[--n] = 0;
        // a name that is nearly right?  (only for the settings that take names, and when it is not a number)
        const char *guess = NULL;
        char *numEnd;
        (void) strtol(text, &numEnd, 0);
        if (numEnd == text || *numEnd != 0) {
            switch (e->type) {
                case tSync:     guess = nearestName(text, NAMES(syncNames)); break;
                case tDynModel: guess = nearestName(text, NAMES(dynNames)); break;
                case tFixMode:  guess = nearestName(text, NAMES(fixNames)); break;
                case tUtc:      guess = nearestName(text, NAMES(utcNames)); break;
                default: break;
            }
        }
        if (guess) say(levelError, line, name, "value %s; did you mean \"%s\"?", msg, guess);
        else say(levelError, line, name, "value %s", msg);
    }
}


// ---------------------------------------------------------------------------------------------------------------
// Entries and sections that are not known, that are missing, or that are there twice

static bool covered[ NENTRIES ];            // an unknown entry looked like this one, so don't also say it is missing

static const char *rawName(const char *lsection, const char *lkey) {
    for (size_t i = 0; i < nlines; i++)
        if (lines[i].isSection ? (!lkey && strcmp(lines[i].section, lsection) == 0)
                               : (lkey && strcmp(lines[i].section, lsection) == 0 && strcmp(lines[i].key, lkey) == 0))
            return lines[i].raw;
    return lkey ? lkey : lsection;
}

static void checkUnknown(const dictionary *d) {
    // sections first, so that a misspelt one is reported once and not once per entry in it...
    for (unsigned i = 0; i < d->n; i++) {
        const char *k = d->key[i];
        if (strchr(k, ':') != NULL) continue;
        if (d->val[i] != NULL) continue;
        if (knownSection(k)) continue;
        int count = 0;
        size_t klen = strlen(k);
        for (unsigned j = 0; j < d->n; j++)
            if (strncmp(d->key[j], k, klen) == 0 && d->key[j][klen] == ':') count++;
        const char *near_ = nearestSection(k), *going = "";
        if (near_ == NULL && (near_ = sectionByEntries(d, k, count)) != NULL) going = "going by its entries, ";
        char where[ 100 ];
        snprintf(where, sizeof where, "[%s]", rawName(k, NULL));
        char lnear[ 80 ] = "";
        if (near_) lower(lnear, sizeof lnear, near_);
        int already = near_ ? lineOfSection(lnear) : 0;
        if (near_ && already) {
            say(levelError, lineOfSection(k), where,
                "unknown section, so its %d entr%s ignored; %sdid you mean [%s]? There is already a [%s] section at line %d: "
                "move any of these that you want into it", count, count == 1 ? "y is" : "ies are", going, near_, near_, already);
        } else if (near_) {
            say(levelError, lineOfSection(k), where, "unknown section, so its %d entr%s ignored; %sdid you mean [%s]?",
                count, count == 1 ? "y is" : "ies are", going, near_);
        } else {
            say(levelError, lineOfSection(k), where, "unknown section, so its %d entr%s ignored", count,
                count == 1 ? "y is" : "ies are");
        }
    }
    // then entries in the sections that are known...
    for (unsigned i = 0; i < d->n; i++) {
        const char *k = d->key[i];
        const char *colon = strchr(k, ':');
        if (colon == NULL) continue;
        char lsection[ 80 ];
        size_t sl = (size_t) (colon - k);
        if (sl >= sizeof lsection) continue;
        memcpy(lsection, k, sl);
        lsection[sl] = 0;
        const char *lkey = colon + 1;
        if (sl == 0) {
            say(levelError, lineOf("", lkey, NULL), rawName("", lkey), "entry before any [section] is ignored");
            continue;
        }
        if (!knownSection(lsection)) continue;      // said above
        if (findEntry(lsection, lkey) != NULL) continue;
        char where[ 300 ];
        const char *sname = NULL;
        for (size_t t = 0; t < NENTRIES && !sname; t++)
            if (strcasecmp(table[t].section, lsection) == 0) sname = table[t].section;
        snprintf(where, sizeof where, "[%s] %s", sname, rawName(lsection, lkey));
        int line = lineOf(lsection, lkey, NULL);
        const entry *best = nearestKey(lsection, lkey);
        if (best) {
            covered[best - table] = true;
            say(levelError, line, where, "unknown entry, ignored; did you mean \"%s\"?", best->key);
            continue;
        }
        // the right name in the wrong section?
        char others[ 120 ] = "";
        int nother = 0;
        for (size_t t = 0; t < NENTRIES; t++) {
            char lk[ 160 ];
            lower(lk, sizeof lk, table[t].key);
            if (strcmp(lk, lkey) == 0 && nother < 3) {
                size_t used = strlen(others);
                snprintf(others + used, sizeof others - used, "%s[%s]", nother ? ", " : "", table[t].section);
                nother++;
            }
        }
        if (nother) say(levelError, line, where, "unknown entry, ignored (there is one of that name in %s)", others);
        else say(levelError, line, where, "unknown entry, ignored");
    }
}

static void checkDuplicates(void) {
    for (size_t i = 0; i < nlines; i++) {
        if (lines[i].isSection) continue;
        for (size_t j = i + 1; j < nlines; j++) {
            if (lines[j].isSection) continue;
            if (strcmp(lines[i].section, lines[j].section) != 0 || strcmp(lines[i].key, lines[j].key) != 0) continue;
            char where[ 300 ];
            const entry *e = findEntry(lines[i].section, lines[i].key);
            if (e) shown(e, where, sizeof where);
            else snprintf(where, sizeof where, "[%s] %s", lines[i].section, lines[i].raw);
            say(levelWarning, lines[i].line, where, "set again on line %d; only the last one counts, so this one is ignored",
                lines[j].line);
            break;
        }
    }
}

static void checkMissing(const dictionary *d) {
    for (size_t i = 0; i < NENTRIES; i++) {
        if (i > 0 && strcmp(table[i].section, table[i - 1].section) == 0) continue;     // the table is in section order
        const char *section = table[i].section;
        char lsection[ 80 ];
        lower(lsection, sizeof lsection, section);
        char list[ 500 ] = "";
        int n = 0, total = 0;
        for (size_t j = i; j < NENTRIES && strcmp(table[j].section, section) == 0; j++) {
            if (!asked(&table[j])) continue;
            total++;
            if (values[j].present || covered[j]) continue;
            size_t used = strlen(list);
            if (used + 80 < sizeof list)
                snprintf(list + used, sizeof list - used, "%s%s (%s)", n ? ", " : "", table[j].key, table[j].defText);
            n++;
        }
        if (n == 0) continue;
        int sline = lineOfSection(lsection);
        char where[ 100 ];
        snprintf(where, sizeof where, "[%s]", section);
        if (sline == 0)
            say(levelWarning, 0, where, "section is missing; the defaults are used: %s", list);
        else
            say(levelWarning, sline, where, "%d entr%s not set; the default%s used: %s", n, n == 1 ? "y is" : "ies are",
                n == 1 ? " is" : "s are", list);
    }
    (void) d;
}


// ---------------------------------------------------------------------------------------------------------------
// Settings that don't agree with each other, or that no receiver could do anything with

static int lineFor(const char *section, const char *key) {
    const entry *e = lookup(section, key);
    return e ? entryLine(e) : 0;
}

static void crossChecks(const dictionary *d) {
    static const char *const systems[] = { "GPS", "SBAS", "Galileo", "Beidou", "IMES", "QZSS", "GLONASS" };
    for (size_t i = 0; !forFeed && i < sizeof systems / sizeof systems[0]; i++) {
        const char *s = systems[i];
        if (OK(s, "minimum channels") && OK(s, "maximum channels") && V(s, "minimum channels") > V(s, "maximum channels")) {
            char where[ 100 ];
            snprintf(where, sizeof where, "[%s] minimum channels", s);
            say(levelError, lineFor(s, "minimum channels"), where, "%d is above maximum channels (%d); the defaults (%.0f and %.0f) are used for both",
                (int) V(s, "minimum channels"), (int) V(s, "maximum channels"),
                lookup(s, "minimum channels")->def, lookup(s, "maximum channels")->def);
        }
    }

    bool gps = V("GPS", "enabled") != 0, galileo = V("Galileo", "enabled") != 0;
    bool beidou = V("Beidou", "enabled") != 0, glonass = V("GLONASS", "enabled") != 0;
    if (!forFeed && OK("GPS", "enabled") && OK("Galileo", "enabled") && OK("Beidou", "enabled") && OK("GLONASS", "enabled")) {
        if (!gps && !galileo && !beidou && !glonass)
            say(levelError, 0, "satellite systems", "none of GPS, Galileo, BeiDou and GLONASS is enabled, so the receiver could not get a fix");
        if (beidou && glonass && (gps || galileo)) {
            bool preferBeidou = V("gpsctl", "prefer beidou to glonass if both enabled") != 0;
            say(levelWarning, lineFor("Beidou", "enabled"), "[Beidou] enabled",
                "BeiDou and GLONASS are both enabled, but they cannot run together with GPS or Galileo; "
                "\"prefer beidou to glonass if both enabled\" is %s, so %s is switched off",
                preferBeidou ? "yes" : "no", preferBeidou ? "GLONASS" : "BeiDou");
        }
    }

    // the time pulse: a pulse can't be longer than its period...
    static const char *const phases[] = { "Unlocked", "Locked" };
    for (int i = 0; !forFeed && i < 2; i++) {
        char period[ 40 ], length[ 40 ];
        snprintf(period, sizeof period, "%s pulse period", phases[i]);
        snprintf(length, sizeof length, "%s pulse length", phases[i]);
        if (OK("Time Pulse", period) && OK("Time Pulse", length) && V("Time Pulse", period) > 0 &&
            V("Time Pulse", length) > V("Time Pulse", period)) {
            char where[ 100 ];
            snprintf(where, sizeof where, "[Time Pulse] %s", length);
            say(levelError, lineFor("Time Pulse", length), where, "%.0f is longer than the %s (%.0f)",
                V("Time Pulse", length), period, V("Time Pulse", period));
        }
    }

    if (OK("gpsctl", "autobaud minimum") && OK("gpsctl", "autobaud maximum") &&
        V("gpsctl", "autobaud minimum") > V("gpsctl", "autobaud maximum"))
        say(levelFatal, lineFor("gpsctl", "autobaud minimum"), "[gpsctl] autobaud minimum", "%.0f is above autobaud maximum (%.0f); with -a, gpsctl and gpsfeed refuse to run",
            V("gpsctl", "autobaud minimum"), V("gpsctl", "autobaud maximum"));

    // values that are allowed but could never be what was meant...
    static const char *const cno[] = { "C/No threshold", "Minimum satellite C/No" };
    for (int i = 0; !forFeed && i < 2; i++)
        if (OK("Navigation Engine", cno[i]) && V("Navigation Engine", cno[i]) > 60) {
            char where[ 100 ];
            snprintf(where, sizeof where, "[Navigation Engine] %s", cno[i]);
            say(levelWarning, lineFor("Navigation Engine", cno[i]), where,
                "%.0f dBHz is higher than any receiver reports, so no satellite would pass", V("Navigation Engine", cno[i]));
        }
    static const char *const dop[] = { "Position DoP mask", "Time DoP mask" };
    for (int i = 0; !forFeed && i < 2; i++)
        if (OK("Navigation Engine", dop[i]) && values[lookup("Navigation Engine", dop[i]) - table].present &&
            V("Navigation Engine", dop[i]) < 1.0) {
            char where[ 100 ];
            snprintf(where, sizeof where, "[Navigation Engine] %s", dop[i]);
            say(levelWarning, lineFor("Navigation Engine", dop[i]), where,
                "%g is below 1, and DoP is never below 1, so no fix would pass", V("Navigation Engine", dop[i]));
        }
    if (!forFeed && OK("Navigation Engine", "Minimum elevation") && V("Navigation Engine", "Minimum elevation") > 60)
        say(levelWarning, lineFor("Navigation Engine", "Minimum elevation"), "[Navigation Engine] Minimum elevation",
            "%.0f degrees leaves very few satellites to use", V("Navigation Engine", "Minimum elevation"));

    // NMEA, and what gpsfeed needs of it...
    static const char *const msgs[] = { "GGA", "GLL", "GSA", "GSV", "RMC", "VTG", "GRS", "GST", "ZDA" };
    double nmeaEnabled = V("NMEA", "enabled");
    bool anyMsg = false;
    for (size_t i = 0; i < sizeof msgs / sizeof msgs[0]; i++) if (V("NMEA", msgs[i]) != 0) anyMsg = true;
    const char *source = textOf(d, lookup("gpsfeed", "source"));
    bool feedNmea = (source == NULL) || strcasecmp(source, "ubx") != 0;
    if (feedNmea) {
        int line = lineFor("gpsfeed", "source");
        if (nmeaEnabled == 0)
            say(levelError, line ? line : lineFor("NMEA", "enabled"), "[gpsfeed] source",
                "gpsfeed takes the time from NMEA (source = nmea%s), but [NMEA] enabled turns NMEA off; use source = ubx or turn NMEA on",
                source ? "" : ", the default");
        else if (V("NMEA", "RMC") == 0)
            say(levelError, lineFor("NMEA", "RMC"), "[NMEA] RMC",
                "off, but gpsfeed takes the time from NMEA (source = nmea%s) and needs RMC; turn RMC on or use source = ubx",
                source ? "" : ", the default");
    }
    if (!forFeed && nmeaEnabled != 0 && !anyMsg)
        say(levelWarning, lineFor("NMEA", "enabled"), "[NMEA]", "NMEA is enabled but every message is off, so the receiver sends none");
    if (!forFeed && OK("NMEA", "version") && V("NMEA", "version") < 0x41 && (galileo || beidou))
        say(levelNote, lineFor("NMEA", "version"), "[NMEA] version",
            "Galileo and BeiDou need NMEA 4.1 or later, so gpsctl raises it to 4.1");

    // gpsfeed's files must be different files...
    const char *port = textOf(d, lookup("gpsctl", "port"));
    const char *sock = textOf(d, lookup("gpsfeed", "socket"));
    const char *qport = textOf(d, lookup("gpsfeed", "query port"));
    if (qport && *qport) {
        if (sock && strcmp(qport, sock) == 0)
            say(levelError, lineFor("gpsfeed", "query port"), "[gpsfeed] query port", "is the same file as socket (%s)", sock);
        if (port && strcmp(qport, port) == 0)
            say(levelError, lineFor("gpsfeed", "query port"), "[gpsfeed] query port", "is the same file as the receiver's port (%s)", port);
    }
}


// ---------------------------------------------------------------------------------------------------------------

// Says which lines iniparser can't make anything of (by its rules: blank, a comment, "[...]" and nothing after it, or
// something before an "="; a line ending in "\" goes on to the next).  Nothing else is checked until they are put right.
static void reportBadLines(const char *path) {
    FILE *f = fopen(path, "r");
    char line[ 2048 ], whole[ 4096 ] = "";
    int number = 0, bad = 0;
    while (f != NULL && fgets(line, sizeof line, f)) {
        number++;
        char *s = trim(line);
        size_t n = strlen(s), used = strlen(whole);
        bool more = n > 0 && s[n - 1] == '\\';
        if (more) s[--n] = 0;
        snprintf(whole + used, sizeof whole - used, "%s", s);
        if (more) continue;
        char *w = trim(whole);
        size_t len = strlen(w);
        bool understood = len == 0 || *w == ';' || *w == '#' || (*w == '[' && w[len - 1] == ']') || (strchr(w, '=') > w);
        if (!understood) {
            printf("  fatal:   line %d: not a \"name = value\" or \"[section]\" line (a comment can't follow a section); gpsctl and gpsfeed refuse to start with a file like that\n", number);
            bad++;
        }
        whole[0] = 0;
    }
    if (f != NULL) fclose(f);
    if (bad == 0) printf("  fatal:   it cannot be read as a configuration file (a line too long?); gpsctl and gpsfeed refuse to start with a file like that\n");
    else printf("  Nothing else is checked until %s put right.\n", bad == 1 ? "that line is" : "those lines are");
}

extern int validateConfig(const char *path, bool asGpsfeed) {
    forFeed = asGpsfeed;
    printf("Checking %s%s\n", path, asGpsfeed ? " as gpsfeed reads it" : "");
    // a file that isn't there, or can't be opened: gpsctl goes on with its defaults, but gpsfeed will not start...
    struct stat st;
    const char *why = NULL;
    if (stat(path, &st) != 0) why = "there is no such file";
    else if (S_ISDIR(st.st_mode)) {
        printf("  error:   this is a directory, not a configuration file\n");
        return 1;
    } else if (access(path, R_OK) != 0) why = "it cannot be read (no permission?)";
    if (why) {
        if (asGpsfeed) printf("  fatal:   %s; gpsfeed refuses to start without it\n", why);
        else printf("  error:   %s; gpsctl would run on its built-in defaults (gpsfeed refuses to start without it)\n", why);
        return 1;
    }
    dictionary *d = iniparser_load(path);
    if (d == NULL) {
        reportBadLines(path);
        return 1;
    }
    scanFile(path);

    dictionary *saved = gpsctlConf;
    gpsctlConf = d;
    setConfigWarningHook(collect);

    for (size_t i = 0; i < NENTRIES; i++) checkValue(d, &table[i]);
    checkUnknown(d);
    checkDuplicates();
    checkMissing(d);
    // (the readers only complain about values the file really has, so the effective values are quiet to ask for)
    crossChecks(d);

    setConfigWarningHook(NULL);
    gpsctlConf = saved;

    printFindings();
    if (fatals == 0 && errors == 0 && warnings == 0) printf("  No problems found.\n");
    else {
        char fatal[ 32 ] = "";
        if (fatals > 0) snprintf(fatal, sizeof fatal, "%d fatal, ", fatals);
        printf("  %s%d error%s, %d warning%s\n", fatal, errors, errors == 1 ? "" : "s", warnings, warnings == 1 ? "" : "s");
    }
    int status = (fatals || errors) ? 1 : 0;
    iniparser_freedict(d);
    free(lines);
    free(found);
    return status;
}
