#include <stdbool.h>
// gpsctl --validate and gpsfeed --validate: checks a gpsctl.conf (see confcheck.c).  Prints the report on stdout; returns 0 if there is
// nothing wrong enough to stop at (warnings don't count), 1 if the file can't be read or has errors in it.
int validateConfig( const char *path, bool asGpsfeed );   // asGpsfeed: ask for and check what gpsfeed reads, not all of gpsctl's
