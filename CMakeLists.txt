cmake_minimum_required(VERSION 3.8)
project(gpsctl)

set(CMAKE_C_STANDARD 11)

# build.sh has always compiled with -Wall; make the CMake build agree with it, so the IDE shows the same warnings...
add_compile_options(-Wall)

include_directories( /usr/local/include )

set(SOURCE_FILES gpsctl.c confcheck.c confcheck.h sl_general.c sl_general.h ublox.c ublox.h sl_serial.c sl_serial.h sl_buffer.c sl_buffer.h sl_bits.c sl_bits.h cJSON.h cJSON.c sl_options.c sl_options.h sl_return.c sl_return.h iniparser.c iniparser.h dictionary.c dictionary.h)
add_executable(gpsctl ${SOURCE_FILES})

# gpsfeed: feeds chrony's SOCK refclock from the receiver, in place of gpsd; see README.md
set(GPSFEED_SOURCE_FILES gpsfeed.c confcheck.c confcheck.h sl_general.c sl_general.h ublox.c ublox.h sl_serial.c sl_serial.h sl_buffer.c sl_buffer.h sl_bits.c sl_bits.h cJSON.h cJSON.c sl_options.c sl_options.h sl_return.c sl_return.h iniparser.c iniparser.h dictionary.c dictionary.h)
add_executable(gpsfeed ${GPSFEED_SOURCE_FILES})

# The build time that --version prints.  string(TIMESTAMP ... UTC) honours SOURCE_DATE_EPOCH, so a packaged build is
# reproducible, but it stops with an error on a malformed value.  Treat anything that is not a non-negative 64-bit
# timestamp as unset and use the current time, as gpsctl-rs's build.rs does.
set(gpsctl_epoch "$ENV{SOURCE_DATE_EPOCH}")
string(STRIP "${gpsctl_epoch}" gpsctl_epoch)
set(gpsctl_epoch_ok FALSE)
if(gpsctl_epoch MATCHES "^[0-9]+$")
    string(REGEX REPLACE "^0+" "" gpsctl_epoch "${gpsctl_epoch}")
    if(gpsctl_epoch STREQUAL "")
        set(gpsctl_epoch "0")
    endif()
    string(LENGTH "${gpsctl_epoch}" gpsctl_epoch_len)
    if(gpsctl_epoch_len LESS 19)
        set(gpsctl_epoch_ok TRUE)
    elseif(gpsctl_epoch_len EQUAL 19 AND NOT gpsctl_epoch STRGREATER "9223372036854775807")
        set(gpsctl_epoch_ok TRUE)
    endif()
endif()
if(gpsctl_epoch_ok)
    set(ENV{SOURCE_DATE_EPOCH} "${gpsctl_epoch}")
else()
    unset(ENV{SOURCE_DATE_EPOCH})
endif()
string(TIMESTAMP GPSCTL_BUILD_DATE "%Y-%m-%d %H:%M:%S UTC" UTC)
if(GPSCTL_BUILD_DATE STREQUAL "")
    # CMake 3.8 cannot format some extreme timestamps; use the current time rather than an empty date.
    unset(ENV{SOURCE_DATE_EPOCH})
    string(TIMESTAMP GPSCTL_BUILD_DATE "%Y-%m-%d %H:%M:%S UTC" UTC)
endif()
target_compile_definitions(gpsctl PRIVATE "GPSCTL_BUILD_DATE=\"${GPSCTL_BUILD_DATE}\"")
target_compile_definitions(gpsfeed PRIVATE "GPSCTL_BUILD_DATE=\"${GPSCTL_BUILD_DATE}\"")
