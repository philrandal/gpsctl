//
// Created by Tom Dilatush on 10/20/17.
//

// these defines allow compiling on both an OS X development machine and the target Raspberry Pi.  If different
// development environments or target machines are needed, these will likely need to be tweaked.
#define _XOPEN_SOURCE 700
#define _DARWIN_C_SOURCE
#define _POSIX_C_SOURCE 199309L

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <strings.h>
#include "ublox.h"

// for best time pulse:
//   - disable SBAS, IMES, and QZSS (UBX-CFG-GNSS)
//   - stationary mode (UBX-CFG-NAV5)
//   - calibrate antenna delay (UBX-CFG-TP5)
//   - set measurement rate (UBX-CFG-RATE) and time pulse frequency (UBX-CFG-TP5) to 1Hz
//   - set UTC variant to GPS (UBX-CFG-NAV5)


#define UBX_ACK      0x05
#define UBX_ACK_ACK  0x01
#define UBX_ACK_NAK  0x00
#define UBX_CFG      0x06
#define UBX_CFG_PRT  0x00
#define UBX_CFG_ANT  0x13
#define UBX_CFG_NAV5 0x24
#define UBX_CFG_NAVX5 0x23
#define UBX_CFG_GNSS 0x3E
#define UBX_CFG_TP5  0x31
#define UBX_CFG_PMS  0x86
#define UBX_CFG_RATE 0x08
#define UBX_CFG_RST  0x04
#define UBX_CFG_CFG  0x09
#define UBX_CFG_NMEA 0x17
#define UBX_CFG_MSG  0x01
#define UBX_MON      0x0A
#define UBX_MON_VER  0x04
#define UBX_MON_HW   0x09
#define UBX_NAV      0x01
#define UBX_NAV_PVT  0x07
#define UBX_NAV_SAT  0x35
#define UBX_TIM      0x0D
#define UBX_TIM_TP   0x01

#define NAV_PVT_MAX_MS      2000
#define NAV_SAT_MAX_MS      2000
#define TIM_TP_MAX_MS       1000
#define MON_HW_MAX_MS       1000
#define CFG_NAV5_MAX_MS     2000
#define CFG_NAVX5_MAX_MS    2000
#define MON_VER_MAX_MS      2000
#define MON_VER_SYNC_MAX_MS 1200
#define UBX_SYNC_BACKLOG_CHARS 1024  // allowance for queued output ahead of a reply, in characters at the line rate
#define CFG_GNSS_MAX_MS     1000
#define GNSS_SETTLE_MS      500   // u-blox: after the ACK of a UBX-CFG-GNSS, wait this long before the next command
#define GNSS_RESTART_WAIT_MS 500  // after asking for a restart, leave the receiver this long to go down before polling it
#define GNSS_RESTART_MAX_MS 10000 // ...and up to this long, in all, for it to answer again
#define FACTORY_BAUD 9600         // the receiver's default UART rate
#define CFG_ANT_MAX_MS      1000
#define CFG_PRT_MAX_MS      1000
#define CFG_NMEA_MAX_MS     1000
#define CFG_TP5_MAX_MS      1000
#define CFG_RATE_MAX_MS     1000
#define CFG_PMS_MAX_MS      1000

static ubxType ut_ACK_NAK = { UBX_ACK, UBX_ACK_NAK };
static ubxType ut_CFG_PRT = { UBX_CFG, UBX_CFG_PRT };
static ubxType ut_NAV_PVT = { UBX_NAV, UBX_NAV_PVT };
static ubxType ut_TIM_TP = { UBX_TIM, UBX_TIM_TP };
static ubxType ut_MON_HW = { UBX_MON, UBX_MON_HW };
static ubxType ut_CFG_CFG = { UBX_CFG, UBX_CFG_CFG };
static ubxType ut_CFG_MSG = { UBX_CFG, UBX_CFG_MSG };

typedef struct ubxMsg {
    ubxType type;
    slBuffer *body;
    ubxChecksum checksum;
} ubxMsg;

// Forward declaration: the body-size check is defined below the message decoders that use it...
static slReturn validateBodySize(ubxMsg* msg, size_t minSize, const char* name);


static void updateUbxChecksum(byte b, ubxChecksum *checksum) {
    checksum->ck_a += b;
    checksum->ck_b += checksum->ck_a;
}


// Calculate and return the Fletcher checksum for the given UBX message, without modifying the message at all.
static ubxChecksum calcFletcherChecksum(const ubxMsg msg) {

    ubxChecksum result = {0, 0};

    // first we get the class and id...
    updateUbxChecksum(msg.type.class, &result);
    updateUbxChecksum(msg.type.id, &result);

    // then the length, little-endian...
    updateUbxChecksum((byte) (size_slBuffer(msg.body)), &result);
    updateUbxChecksum((byte) (size_slBuffer(msg.body) >> 8), &result);

    // and finally the body itself...
    for (size_t i = 0; i < size_slBuffer(msg.body); i++) {
        updateUbxChecksum(buffer_slBuffer(msg.body)[i], &result);
    }

    return result;
}


static ubxMsg createUbxMsg(ubxType type, slBuffer *body) {

    ubxMsg result;
    result.type     = type;
    result.body     = body;
    result.checksum = calcFletcherChecksum(result);
    return result;
}


// Bytes from a frame that failed its checksum.  A bad frame doesn't mean its bytes are junk: a corrupt or bogus length
// (typical when the receive buffer starts mid-message) can swallow the start of the real message that follows, so those
// bytes are fed back through the synchronizer, minus the sync pair that led to the bad frame, before reading any more
// from the port.
typedef struct ubxReplay {
    byte   *data;
    size_t  len;
    size_t  pos;
} ubxReplay;


// Reads one byte for the UBX parser: from the replay buffer if it has any left, otherwise from the serial port.
// Returns what readSerialChar() does: Ok with the byte as info, a warning on timeout, or an error.
static slReturn readUbxByte(int fdPort, ubxReplay *replay, long long msTimeout) {

    if (replay->pos < replay->len)
        return makeOkInfoReturn(char2info(replay->data[replay->pos++]));
    return readSerialChar(fdPort, msTimeout);
}


// Returns if all the requested bytes were successfully read.
static slReturn readUbxBytes(int fdPort, ubxReplay *replay, byte *buffer, int *count, size_t max, int max_ms, long long startTime, long long charWaitMs) {

    *count = 0;

    // (bytes being replayed after a bad frame don't wait on the port, so they're not bound by the time limit)...
    while ((((currentTimeMs() - startTime) < max_ms) || (replay->pos < replay->len)) && ((size_t) *count < max)) {
        slReturn rscResp = readUbxByte(fdPort, replay, charWaitMs);

        if (isErrorReturn(rscResp))
            return makeErrorMsgReturn(ERR_CAUSE(rscResp), "couldn't read serial character");

        if (isWarningReturn(rscResp)) {
            freeReturn(rscResp);
            return makeErrorMsgReturn(ERR_ROOT, "timed out while trying to read UBX message");
        }

        int c = getReturnInfoChar(rscResp);
        freeReturn(rscResp);
        if (c >= 0) {
            buffer[*count] = (byte) c;
            (*count)++;
        }
    }
    return ((size_t) *count >= max) ? makeOkReturn() : makeErrorMsgReturn(ERR_ROOT, "insufficient bytes read");
}


// Called when the frame just read (type, length, body and checksum) turned out to be bad: queues everything after its
// first byte-pair of sync for another look, ahead of anything still unread on the port.  Anything not yet consumed from
// an earlier replay is kept, after the new bytes.
static void queueReplay(ubxReplay *replay, const byte *hdr, slBuffer *body, const byte *chk) {

    size_t bodyLen = size_slBuffer(body);
    size_t leftover = replay->len - replay->pos;
    size_t total = 4 + bodyLen + 2 + leftover;
    byte *data = safeMalloc(total);

    memcpy(data, hdr, 4);
    memcpy(data + 4, buffer_slBuffer(body), bodyLen);
    memcpy(data + 4 + bodyLen, chk, 2);
    if (leftover > 0) memcpy(data + 4 + bodyLen + 2, replay->data + replay->pos, leftover);

    free(replay->data);
    replay->data = data;
    replay->len  = total;
    replay->pos  = 0;
}


// Queues the four header bytes (class, id, length) that followed a B5 62 pair we've decided wasn't a frame start, for
// another look ahead of anything still unread on the port.  Anything not yet consumed from an earlier replay is kept,
// after the new bytes.
static void queueReplayHeader(ubxReplay *replay, const byte *hdr) {

    size_t leftover = replay->len - replay->pos;
    byte *data = safeMalloc(4 + leftover);

    memcpy(data, hdr, 4);
    if (leftover > 0) memcpy(data + 4, replay->data + replay->pos, leftover);

    free(replay->data);
    replay->data = data;
    replay->len  = 4 + leftover;
    replay->pos  = 0;
}


// The longest message body we'll believe.  The biggest the receiver sends us (NAV-SAT with every channel, CFG-GNSS,
// MON-VER with its extensions) is well under 4 KB, so a longer length means the B5 62 before it was noise, and waiting
// for that many bytes could swallow a genuine reply that arrives meanwhile.
#define UBX_MAX_BODY 4096


// Waits up to max_ms for a UBX message to be received.  The body (an slBuffer) is only allocated if returns Ok.
#define UBX_SYNC1 (0xB5)
#define UBX_SYNC2 (0x62)
// gpsfeed's query port says why it refuses a command in a UBX-INF-NOTICE sent just before the NAK.  Only text that starts
// with "gpsfeed" is kept (a real receiver's own INF messages say other things and are none of a NAK's business), and
// it is added to the NAK's error message.
static char lastFeedNote[100] = "";

static void noteFeedInfo(const ubxMsg* msg) {
    if (msg->type.class != 0x04 || msg->body == NULL) return;
    size_t len = size_slBuffer(msg->body);
    if (len < 7 || len >= sizeof lastFeedNote) return;
    const char* text = (const char*) buffer_slBuffer(msg->body);
    if (strncmp(text, "gpsfeed", 7) != 0) return;
    for (size_t i = 0; i < len; i++) if ((unsigned char) text[i] < 0x20 || (unsigned char) text[i] > 0x7e) return;
    memcpy(lastFeedNote, text, len);
    lastFeedNote[len] = '\0';
}

// The error for a NAK, with gpsfeed's explanation after it if there is one.
static slReturn nakError(const char* what) {
    if (lastFeedNote[0] == '\0') return makeErrorMsgReturn(ERR_ROOT, what);
    slReturn r = makeErrorFmtMsgReturn(ERR_ROOT, "%s (%s)", what, lastFeedNote);
    lastFeedNote[0] = '\0';
    return r;
}

static slReturn rcvUbxMsgReplay(int fdPort, ubxMsg* msg, int max_ms, ubxReplay *replay) {

    ubxMsg nomsg = { {0, 0}, NULL, {0, 0}};
    *msg = nomsg;

    long long startTime = currentTimeMs();

    // keep going while there's time, or while bytes from a bad frame are still waiting to be re-examined...
    while (((currentTimeMs() - startTime) < max_ms) || (replay->pos < replay->len)) {

        // first we synchronize on the 0xB5, 0x62 byte pair that starts every UBX message...
        int count = 0;
        while ((((currentTimeMs() - startTime) < max_ms) || (replay->pos < replay->len)) && (count < 2)) {
            slReturn rscResp = readUbxByte(fdPort, replay, startTime + max_ms - currentTimeMs());

            if (isErrorReturn(rscResp))
                return makeErrorMsgReturn(ERR_CAUSE(rscResp), "couldn't read serial character");

            if (isWarningReturn(rscResp)) {
                freeReturn(rscResp);
                break;  // if we timed out...
            }

            int c= getReturnInfoChar(rscResp);
            freeReturn(rscResp);
            if (c >= 0) {
                if ((count == 0) && (c == UBX_SYNC1)) {
                    count++;
                    continue;
                }
                if ((count == 1) && (c == UBX_SYNC2)) {
                    count++;
                    continue;
                }
                // a byte that breaks the pair may itself be the first half of the next pair (B5 B5 62...), so keep it...
                count = (c == UBX_SYNC1) ? 1 : 0;
            }
        }
        if (count < 2) continue;

        // we're synchronized, so it's time to get the message type and the body length (kept, with the checksum
        // below, so that a bad frame can be replayed)...
        byte hdr[4];
        slReturn rubResp = readUbxBytes(fdPort, replay, hdr, &count, 4, max_ms, startTime, startTime + max_ms - currentTimeMs());
        if (isErrorReturn(rubResp))
            return makeErrorMsgReturn(ERR_CAUSE(rubResp), "couldn't read serial characters while receiving UBX message header");
        freeReturn(rubResp);
        if (count < 4) continue;
        ubxType type = {hdr[0], hdr[1]};
        msg->type = type;
        size_t length = hdr[2] | (hdr[3] << 8);  // little-endian...

        // a length no real message has means this wasn't a frame start: look through the header bytes again instead
        // of waiting for up to 64 KB of "body" that would swallow whatever genuine message comes next...
        if (length > UBX_MAX_BODY) {
            queueReplayHeader(replay, hdr);
            continue;
        }

        // now get the body...
        msg->body = create_slBuffer(length, LittleEndian);
        rubResp = readUbxBytes(fdPort, replay, buffer_slBuffer(msg->body), &count, length, max_ms, startTime, startTime + max_ms - currentTimeMs());
        if (isErrorReturn(rubResp)) {
            free(msg->body);
            msg->body = NULL;
            return makeErrorFmtMsgReturn(ERR_CAUSE(rubResp),
                                          "couldn't read serial characters while receiving UBX message body (0x%02x/0x%02x, %zu bytes)",
                                          type.class, type.id, length);
        }
        freeReturn(rubResp);
        msg->checksum = calcFletcherChecksum(*msg);  // this calculates what the checksum SHOULD be...
        if ((size_t) count >= length) {

            // finally, get the checksum...
            byte buff[2];
            rubResp = readUbxBytes(fdPort, replay, buff, &count, 2, max_ms, startTime, startTime + max_ms - currentTimeMs());
            if (isErrorReturn(rubResp)) {
                free(msg->body);
                msg->body = NULL;
                return makeErrorMsgReturn(ERR_CAUSE(rubResp), "couldn't read serial characters while receiving UBX message checksum");
            }
            freeReturn(rubResp);
            if (count >= 2) {
                if ((buff[0] == msg->checksum.ck_a) && (buff[1] == msg->checksum.ck_b)) {
                    noteFeedInfo(msg);
                    return makeOkReturn();
                }

                // A bad checksum usually means we synchronized on a B5 62 that wasn't really a frame start (the
                // receive buffer began mid-message, or a payload happened to contain the pair), so what we took for
                // this frame may have swallowed the start of a genuine one.  Look through its bytes again, and keep
                // hunting rather than giving up on the first bad frame...
                queueReplay(replay, hdr, msg->body, buff);
            }
        }
        free(msg->body);
        msg->body = NULL;
    }

    return makeErrorMsgReturn(ERR_ROOT, "timed out while waiting to receive UBX message");
}


// Waits up to max_ms for a UBX message to be received.  A frame with a bad checksum is skipped and the search for a
// good one goes on, so the error only shows up (as a timeout) if no good message arrives in time.  The body (an
// slBuffer) is only allocated if returns Ok.
static slReturn rcvUbxMsg(int fdPort, ubxMsg* msg, int max_ms) {

    ubxReplay replay = { NULL, 0, 0 };
    slReturn result = rcvUbxMsgReplay(fdPort, msg, max_ms, &replay);
    free(replay.data);
    return result;
}


// Extra time to allow, on top of a fixed wait for a reply, for output the receiver has already queued ahead of it: the
// time to receive UBX_SYNC_BACKLOG_CHARS characters at the port's current rate.  Negligible at 115200 baud and above
// (under 90 ms), but about a second at 9600 baud, where the line carries only 960 characters a second and a reply can
// sit behind a second's worth of NMEA.  Returns 0 if the rate can't be read.
static long long lineBacklogMs(int fdPort) {

    speedInfo si;
    slReturn gsiResp = getSpeedInfo(fdPort, &si);
    long long ms = isOkReturn(gsiResp) ? (long long) si.nsChar * UBX_SYNC_BACKLOG_CHARS / 1000000 : 0;
    freeReturn(gsiResp);
    return ms;
}


// Waits for the ACK/NAK that refers to the given message type, for at most max_ms milliseconds.  An ACK or NAK for
// some other message (one left over from an earlier command, or from a poll) is not ours to interpret and is
// ignored, so that a stale ACK can never be mistaken for the answer to the command we just sent.  Anything else is
// most likely a late reply to an earlier poll, so it's remembered and ignored too, until our waiting time runs out.
#define ACK_WAIT_MS 1500
#define POLL_ACK_DRAIN_MS 250
static slReturn ubxAckWait(int fdPort, ubxType sentType, int max_ms) {

    long long startTime = currentTimeMs();
    ubxType lastOther = { 0, 0 };
    while (true) {

        // work out what's left of our waiting time, so that ignoring stray messages can't extend it...
        long long remaining = max_ms - (currentTimeMs() - startTime);
        if (remaining <= 0) {
            if ((lastOther.class != 0) || (lastOther.id != 0))
                return makeErrorFmtMsgReturn(ERR_ROOT, "timed out waiting for ACK, last message received was 0x%02x-0x%02x",
                                             lastOther.class, lastOther.id);
            return makeErrorMsgReturn(ERR_ROOT, "timed out while waiting for ACK message");
        }

        // get the next message...
        ubxMsg ackMsg;
        slReturn result = rcvUbxMsg(fdPort, &ackMsg, (int) remaining);
        if (isErrorReturn(result)) return makeErrorMsgReturn(ERR_CAUSE(result), "Problem receiving ACK message");
        freeReturn(result);

        // anything that isn't an ACK/NAK is not for us, so remember it and keep waiting...
        if (ackMsg.type.class != UBX_ACK) {
            lastOther = ackMsg.type;
            free(ackMsg.body);
            continue;
        }

        // an ACK/NAK names the message it refers to, so drop any that isn't about ours (a stale one)...
        uint8_t ackClass = get_uint8_slBuffer(ackMsg.body, 0);
        uint8_t ackId    = get_uint8_slBuffer(ackMsg.body, 1);
        free(ackMsg.body);
        if ((ackClass != sentType.class) || (ackId != sentType.id))
            continue;

        // this one is ours...
        if (ackMsg.type.id == UBX_ACK_ACK)
            return makeOkReturn();

        return nakError("Received a NAK");
    }
}


// Transmits the given message to the UBX GPS, waiting for completion.
static slReturn sendUbxMsg(int fdPort, ubxMsg msg) {

    // first we send out our sync bytes, message type, and body length...
    byte buff[6] = { UBX_SYNC1,
                     UBX_SYNC2,
                     msg.type.class,
                     msg.type.id,
                     (byte) size_slBuffer(msg.body),
                     (byte)(size_slBuffer(msg.body) >> 8)
    };

    // the writes below may take only part of what they are given, or none of it, and the rest still has to go out:
    // a half-sent message would leave the receiver waiting for an end that never comes...
    slReturn hdrResp = writeSerialData(fdPort, buff, sizeof(buff));
    if (isErrorReturn(hdrResp))
        return makeErrorMsgReturn(ERR_CAUSE(hdrResp), "error writing UBX message header");
    freeReturn(hdrResp);

    // then we send out the body itself...
    slReturn bodyResp = writeSerialData(fdPort, buffer_slBuffer(msg.body), size_slBuffer(msg.body));
    if (isErrorReturn(bodyResp))
        return makeErrorMsgReturn(ERR_CAUSE(bodyResp), "error writing UBX message body");
    freeReturn(bodyResp);

    // and finally, out goes the checksum...
    byte buffChk[2] = {msg.checksum.ck_a, msg.checksum.ck_b};
    slReturn chkResp = writeSerialData(fdPort, buffChk, sizeof(buffChk));
    if (isErrorReturn(chkResp))
        return makeErrorMsgReturn(ERR_CAUSE(chkResp), "error writing UBX message checksum");
    freeReturn(chkResp);

    // now we wait for everything to actually be sent...
    if (tcdrain(fdPort))
        return makeErrorFmtMsgReturn(ERR_ROOT, "error waiting for tcdrain: %s", strerror(errno));

    return makeOkReturn();
}


// Send the given ubxMsg, then wait for an ACK and return the result.
static slReturn sendUbxAckedMsg(int fdPort, ubxMsg msg) {
    slReturn result = sendUbxMsg(fdPort, msg);
    if (isErrorReturn(result)) return result;
    freeReturn(result);
    return ubxAckWait(fdPort, msg.type, (int) (ACK_WAIT_MS + lineBacklogMs(fdPort)));  // (queued output can delay the ACK at slow rates)
}


// Returns true if the two given ubxType arguments are equal.
static bool cmpUbxType(ubxType a, ubxType b) {
    return (a.class == b.class) && (a.id == b.id);
}


// For a command that a receiver never acknowledges (a reset): send it, then listen for a moment for a NAK.  A real
// receiver that takes the command says nothing (it is restarting) and the wait ends quietly; gpsfeed's query port
// refuses anything but a poll with a NAK, and without this the caller would report success for a command that never
// reached the receiver.  Errors while listening are ignored: a receiver that is already restarting may not read cleanly.
#define REFUSAL_WAIT_MS 200
static slReturn sendUbxUnackedMsg(int fdPort, ubxMsg msg) {
    slReturn sent = sendUbxMsg(fdPort, msg);
    if (isErrorReturn(sent)) return sent;
    freeReturn(sent);

    long long start = currentTimeMs();
    while (true) {
        long long remaining = REFUSAL_WAIT_MS - (currentTimeMs() - start);
        if (remaining <= 0) break;
        ubxMsg in;
        slReturn rr = rcvUbxMsg(fdPort, &in, (int) remaining);
        if (isErrorReturn(rr)) { freeReturn(rr); break; }
        freeReturn(rr);
        bool ack = in.type.class == UBX_ACK && size_slBuffer(in.body) >= 2 &&
                   get_uint8_slBuffer(in.body, 0) == msg.type.class && get_uint8_slBuffer(in.body, 1) == msg.type.id;
        bool nak = ack && in.type.id == UBX_ACK_NAK;
        free(in.body);
        if (nak) return nakError("Received a NAK");
        if (ack) break;
    }
    return makeOkReturn();
}

// Polls the GPX with the given message, then waits for the response and possibly an ACK/NAK.  NOTE: pollUbx takes
// ownership of pollMsg.body and frees it; callers must NOT free or reuse it afterwards.  The response message
// body is only allocated on an ok response.
static slReturn pollUbx(int fdPort, ubxMsg pollMsg, int max_ms, ubxMsg* answer) {

    // discard anything already sitting in the receiver before we ask our question: late replies to earlier
    // polls (the synchronizer may send several before one succeeds) and NMEA remnants can be queued up, and
    // we must not mistake one of them for the answer to this poll...
    slReturn frResp = flushRx(fdPort);
    freeReturn(frResp);

    // send the poll message...
    slReturn txResult = sendUbxMsg(fdPort, pollMsg);
    free(pollMsg.body);
    if (isErrorReturn(txResult)) return makeErrorMsgReturn(ERR_CAUSE(txResult), "Problem sending poll message");
    freeReturn(txResult);

    // A poll may be answered by more than one message, and the receiver is free to send them in any order.  It
    // may also still have an ACK-ACK, or a reply to an earlier poll, queued up or in flight.  So keep reading
    // until we see the response we actually asked for, noting any ACK-ACK along the way...
    long long startTime = currentTimeMs();
    max_ms += (int) lineBacklogMs(fdPort);  // (queued output can delay the reply at slow rates)
    bool gotAck = false;
    ubxType unexpectedType = {0, 0};
    bool sawUnexpected = false;
    while (true) {

        // work out what's left of our overall polling time, so that skipping stray messages can't extend it...
        long long remaining = max_ms - (currentTimeMs() - startTime);
        if (remaining <= 0) {
            if (sawUnexpected)
                return makeErrorFmtMsgReturn(ERR_ROOT, "received unexpected message type (0x%02x-0x%02x) in response to UBX poll",
                                             unexpectedType.class, unexpectedType.id);
            return makeErrorMsgReturn(ERR_ROOT, "timed out while waiting for UBX poll response");
        }

        // now get the next message...
        slReturn resp = rcvUbxMsg(fdPort, answer, (int) remaining);
        if (isErrorReturn(resp)) return makeErrorMsgReturn(ERR_CAUSE(resp), "Problem receiving poll response");
        freeReturn(resp);

        // if this is the response we asked for, we're done...
        if (cmpUbxType(pollMsg.type, answer->type))
            break;

        // we might have received a NAK (in the case of an invalid poll message being sent)...
        if (cmpUbxType(answer->type, ut_ACK_NAK)) {
            free(answer->body);
            answer->body = NULL;
            return nakError("received NAK in response to UBX poll");
        }

        // or an ACK-ACK that arrived ahead of the response itself; remember it and keep waiting...
        if ((answer->type.class == UBX_ACK) && (answer->type.id == UBX_ACK_ACK)) {
            gotAck = true;
            free(answer->body);
            answer->body = NULL;
            continue;
        }

        // anything else is most likely a late reply to an earlier poll, so note it and keep waiting for our
        // own response rather than giving up on it...
        unexpectedType = answer->type;
        sawUnexpected = true;
        free(answer->body);
        answer->body = NULL;
    }

    // certain poll messages (notably configuration) ALSO send an ACK-ACK, but the response itself already tells us
    // the poll succeeded, so the ACK is best effort.  If it does show up, consume it so that it can't later be
    // mistaken for the ACK of a set command; if it doesn't, so be it...
    if ((pollMsg.type.class == UBX_CFG) && !gotAck) {
        ubxMsg ackMsg;
        slReturn ackResp = rcvUbxMsg(fdPort, &ackMsg, POLL_ACK_DRAIN_MS + (int) lineBacklogMs(fdPort));
        if (isOkReturn(ackResp)) free(ackMsg.body);
        freeReturn(ackResp);
    }

    return makeOkReturn();
}


// Corrects the raw time as reported by the GPS.
static void correctTime(ubxFix *fix) {

    // no matter what, we're gonna add the nanoseconds correction to the seconds...
    fix->second += ((int64_t) fix->nanoseconds_correction) * 1e-9;

    // if the result is positive, we're done...
    if (fix->second >= 0.0) return;

    // otherwise, the time was rounded up and now we have to undo that...
    fix->second += 60;  // fix the seconds wrap-around - note this is wrong for leap-seconds, but how to fix that?

    // now fix the minutes...
    fix->minute--;
    if (fix->minute >= 0) return;
    fix->minute += 60;

    // then the hours...
    fix->hour--;
    if (fix->hour >= 0) return;
    fix->hour += 24;

    // we rounded to the next day - sheesh, fix it (but without a valid date there is no day to step back from)...
    if (!fix->date_valid) return;
    fix->day--;
    if (fix->day >= 1) return;

    // oh oh - we rounded up from the preceding month!
    // now this starts to get a little complicated - we have to know the days in a month, which means leap years...
    fix->month--;
    if (fix->month >= 1) {
        fix->day = daysInMonth((unsigned) fix->year, (unsigned) fix->month);
        return;
    }

    // sheesh - we even rounded up the year!
    fix->year--;
    fix->month = 12;
    fix->day = daysInMonth((unsigned) fix->year, (unsigned) fix->month);
}


// Resets the U-Blox GPS (hardware reset).
extern slReturn ubxReset(int fdPort, int verbosity) {

    // construct our reset message (which won't be acknowledged in any way)...
    slBuffer* body = create_slBuffer(4, LittleEndian);
    put_uint16_slBuffer(body, 0, 0xffff);  // navBbrMask: cold start
    put_uint8_slBuffer(body, 2, 0);        // resetMode:  immediate restart
    put_uint8_slBuffer(body, 3, 0);        // reserved
    ubxType type = { UBX_CFG, UBX_CFG_RST };
    ubxMsg msg = createUbxMsg(type, body);
    slReturn sumResp = sendUbxUnackedMsg(fdPort, msg);
    free(body);
    return sumResp;
}

// Query NMEA Message config
extern slReturn isNMEAmsgEnabled(int fdPort, int verbosity, nmeaMSG messageID) {
    // poll for the current configuration...
    ubxMsg poll = createUbxMsg(ut_CFG_MSG, init_slBuffer(LittleEndian, 0xf0, messageID));
    ubxMsg current;
    slReturn resp = pollUbx(fdPort, poll, CFG_NMEA_MAX_MS, &current);
    if (isErrorReturn(resp)) return resp;
    freeReturn(resp);

    // The body comes from the device, so never trust it: the rate for UART1 is the fourth byte, and a reply too short
    // to hold that byte would otherwise read as "disabled", reporting a configuration the receiver never sent...
    slReturn sizeResp = validateBodySize(&current, 4, "CFG-MSG");
    if (isErrorReturn(sizeResp)) return sizeResp;
    freeReturn(sizeResp);

    bool state =  get_uint8_slBuffer(current.body, 3);
    free(current.body);
    return makeOkInfoReturn(bool2info(state));
}

// Enable / disable NMEA Message types on the UART.  The message's current output rates are polled first, and only the
// UART1 rate is changed: a CFG-MSG sets the rate for every port, so sending zeros for the others (as this once did)
// would silently switch the message off on I2C, USB, and SPI.
extern slReturn ubxEnableNMEAMsg(int fdPort, int verbosity, nmeaMSG messageID, bool enable) {

    // poll for the message's current rates...
    ubxMsg poll = createUbxMsg(ut_CFG_MSG, init_slBuffer(LittleEndian, 0xf0, messageID));
    ubxMsg current;
    slReturn pollResp = pollUbx(fdPort, poll, CFG_NMEA_MAX_MS, &current);
    if (isErrorReturn(pollResp))
        return makeErrorMsgReturn(ERR_CAUSE(pollResp), "failed to get current NMEA MSG configuration");
    freeReturn(pollResp);

    // the body comes from the device and goes straight back to it, so it must be complete: msgClass, msgID, then one
    // rate for each of six ports (I2C, UART1, UART2, USB, SPI, reserved)...
    slReturn sizeResp = validateBodySize(&current, 8, "CFG-MSG");
    if (isErrorReturn(sizeResp)) return sizeResp;
    freeReturn(sizeResp);

    // if the serial port is already the way we want it, there's nothing to do...
    slBuffer* body = current.body;
    if ((get_uint8_slBuffer(body, 3) != 0) == enable) {
        free(body);
        return makeOkReturn();
    }

    // change only the rate for the serial port (UART1), leaving every other port as the receiver has it...
    put_uint8_slBuffer(body, 3, (enable) ? 1 : 0);
    ubxMsg nmeaMsg = createUbxMsg(ut_CFG_MSG, body);

    // now send it, and wait for our ack...
    slReturn nmeaResp = sendUbxAckedMsg(fdPort, nmeaMsg);
    free(body);
    if (isErrorReturn(nmeaResp))
        return makeErrorMsgReturn(ERR_CAUSE(nmeaResp), "failed to enable /disable NMEA MSG");
    freeReturn(nmeaResp);

    return makeOkReturn();
}


extern slReturn ubxConfigNMEAVersion(int fdPort, int verbosity, uint8_t nmeaVersion) {
    // configure the NMEA version...
    // get the NMEA configuration...
    ubxType nmeaType = { UBX_CFG, UBX_CFG_NMEA };
    slBuffer* body = create_slBuffer(0, LittleEndian);
    ubxMsg msg = createUbxMsg(nmeaType, body);
    ubxMsg nmeaMsg;
    slReturn nmeaResp = pollUbx(fdPort, msg, CFG_NMEA_MAX_MS, &nmeaMsg);
    if (isErrorReturn(nmeaResp))
        return makeErrorMsgReturn(ERR_CAUSE(nmeaResp), "problem getting NMEA Version information from GPS");
    freeReturn(nmeaResp);

    // the body comes from the device and goes straight back to it, so it must be complete: the NMEA version is byte 1,
    // and a short body would otherwise be sent back unchanged (the put below is silently skipped)...
    slReturn nmeaSize = validateBodySize(&nmeaMsg, 4, "CFG-NMEA");
    if (isErrorReturn(nmeaSize)) return nmeaSize;
    freeReturn(nmeaSize);

    // make the changes we need to make only if we need to...
    slBuffer* b = nmeaMsg.body;
    if (get_uint8_slBuffer(b,  1) != nmeaVersion) {
        put_uint8_slBuffer(b,  1,      nmeaVersion);
        // now send it back to the GPS...
        ubxMsg newnmeaMsg = createUbxMsg(nmeaMsg.type, b);
        nmeaResp = sendUbxAckedMsg(fdPort, newnmeaMsg);
        if (isErrorReturn(nmeaResp)) {
            free(nmeaMsg.body);
            return makeErrorMsgReturn(ERR_CAUSE(nmeaResp), "problem sending NMEA Version configuration to GPS");
        }
        freeReturn(nmeaResp);
    }
    free(nmeaMsg.body);

    return makeOkReturn();
}


// Where the configuration readers below report a bad value.  Normally that is stderr, as "Warning: ..."; --validate sets
// a hook instead, so that the very same checks that the real run makes (and so the very same messages) can be collected
// and reported with the file, line and section they belong to.
static void (*configWarnHook)(const char *message) = NULL;

extern void setConfigWarningHook(void (*hook)(const char *message)) {
    configWarnHook = hook;
}

static void configWarn(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void configWarn(const char *fmt, ...) {
    char message[ 512 ];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(message, sizeof message, fmt, ap);
    va_end(ap);
    if (configWarnHook) configWarnHook(message);
    else fprintf(stderr, "Warning: %s", message);
}


// Reads a yes/no value from the configuration.  iniparser_getboolean() decides on the first character(s) only and quietly
// returns the default for any other text, so "enabled = disabled" would leave a default-on setting ON.  A recognised
// value gives the same answer whatever default is passed, so asking with both defaults tells us whether the text was
// understood; if it wasn't, say so (on stderr) rather than silently doing something the user didn't ask for.  The
// result is the same as iniparser_getboolean()'s.
extern int getConfigBool(const char *key, int notfound) {
    int result = iniparser_getboolean(gpsctlConf, key, notfound);
    if (iniparser_find_entry(gpsctlConf, key) &&
        (iniparser_getboolean(gpsctlConf, key, 0) != iniparser_getboolean(gpsctlConf, key, 1))) {
        configWarn("%s = \"%s\" is not a recognised yes/no value (use yes/no, true/false, on/off or 1/0); "
                        "using the default\n", key, iniparser_getstring(gpsctlConf, key, ""));
    }
    return result;
}


// Reads an integer setting from the configuration and checks that it is a number that fits the field it is going into.
// iniparser_getint() returns an int, and putting that into a byte or a 16-bit field used to truncate it silently:
// "maximum channels = 300" was sent as 44, and a negative unsigned value became a huge one.  It also reads text that
// isn't a number as 0 ("abc") or as its numeric prefix ("12abc" is 12), so a typo quietly became a setting.  Text that
// isn't entirely a number, or a value outside min..max, is reported (on stderr) and the default is used instead.
// Anything after the number (a unit, say) must be a comment: write "56 ; nanoseconds", not "56 nanoseconds".
// Numbers are read as iniparser reads them (strtol, base 0: decimal, 0x hex, leading-0 octal), as a long: the int
// that iniparser_getint() returns wraps a long value, so 2^32 + 10 would have arrived as a perfectly good 10.
extern int getConfigInt(const char *key, long notfound, long min, long max) {
    const char *text = iniparser_getstring(gpsctlConf, key, NULL);
    if (text == NULL) return (int) notfound;                         // not in the configuration: the default

    char *end;
    errno = 0;
    long value = strtol(text, &end, 0);
    bool rangeError = (errno == ERANGE);   // overflow/underflow: value is LONG_MAX or LONG_MIN
    if ((end == text) || (*end != 0)) {
        configWarn("%s = \"%s\" is not a whole number; using the default (%ld)\n", key, text, notfound);
        return (int) notfound;
    }
    if (rangeError) {
        configWarn("%s = \"%s\" is outside the range of a long; using the default (%ld)\n",
                key, text, notfound);
        return (int) notfound;
    }
    if ((value < min) || (value > max)) {
        configWarn("%s = %ld is outside %ld..%ld; using the default (%ld)\n", key, value, min, max, notfound);
        return (int) notfound;
    }
    return (int) value;
}

// True if the text between start and start + length is the name, ignoring case.
static bool sameName(const char *start, size_t length, const char *name) {
    return (strlen(name) == length) && (strncasecmp(start, name, length) == 0);
}


// Reads a setting that may be written as a number or as one of a few names ("Stationary" for dynamic model 2, say).
// names has count entries; the first `canonical` are the names the messages mention, the rest are other spellings that
// are accepted too (the ones -Q config prints).  A name is matched whole, ignoring case and any spaces around it.  Text
// that is neither a name nor a number is reported (on stderr) and the default is used; a number is read and range
// checked by getConfigInt(), as before, so every file that worked still does.
extern int getConfigChoice(const char *key, long notfound, long min, long max, const configName *names, size_t count, size_t canonical) {
    const char *text = iniparser_getstring(gpsctlConf, key, NULL);
    if (text == NULL) return (int) notfound;                         // not in the configuration: the default

    // look for a name (ignoring spaces around it)...
    const char *start = text;
    while (isspace((unsigned char) *start)) start++;
    size_t length = strlen(start);
    while ((length > 0) && isspace((unsigned char) start[length - 1])) length--;
    for (size_t i = 0; i < count; i++)
        if (sameName(start, length, names[i].name))
            return names[i].value;

    // not a name, so it has to be a number (which getConfigInt() checks); say so if it isn't one...
    char *end;
    (void) strtol(text, &end, 0);
    if ((end == text) || (*end != 0)) {
        char list[ 256 ] = "";
        char defName[ 64 ];
        snprintf(defName, sizeof defName, "%ld", notfound);
        for (size_t i = 0; i < canonical; i++) {
            if (i > 0) strncat(list, ", ", sizeof list - strlen(list) - 1);
            strncat(list, names[i].name, sizeof list - strlen(list) - 1);
            if (names[i].value == notfound) snprintf(defName, sizeof defName, "%s", names[i].name);
        }
        configWarn("%s = \"%s\" is not a number or a recognised name (use %s); using the default (%s)\n",
                key, text, list, defName);
        return (int) notfound;
    }
    return getConfigInt(key, notfound, min, max);
}


// Reads a decimal setting from the configuration, as strictly as getConfigInt() reads an integer.  iniparser_getdouble()
// uses atof(), which reads "abc" as 0 and "2.5m" as 2.5, so a typo quietly became a setting.  Text that isn't entirely a
// finite number, or a value outside min..max, is reported (on stderr) and the default is used instead.  Units or other
// remarks belong in a comment (after ';' or '#').
extern double getConfigDouble(const char *key, double notfound, double min, double max) {
    const char *text = iniparser_getstring(gpsctlConf, key, NULL);
    if (text == NULL) return notfound;                               // not in the configuration: the default

    char *end;
    double value = strtod(text, &end);
    if ((end == text) || (*end != 0) || !isfinite(value)) {
        configWarn("%s = \"%s\" is not a number; using the default (%g)\n", key, text, notfound);
        return notfound;
    }
    if ((value < min) || (value > max)) {
        configWarn("%s = %.10g is outside %.10g..%.10g; using the default (%g)\n",
                key, value, min, max, notfound);
        return notfound;
    }
    return value;
}


// Reads the NMEA version from the configuration.  UBX-CFG-NMEA's nmeaVersion is one byte, and u-blox defines five values
// for it: 0x21 (NMEA 2.1), 0x23 (2.3), 0x40 (4.0), 0x41 (4.1, also written 4.10) and 0x4B (4.11).  The configuration may
// give the version as it is written (2.1, 2.3, 4.0, 4.1, 4.10 or 4.11), or as the decimal digits of that byte (21, 23, 40,
// 41, 410 or 411).  Anything else is reported (on stderr) and the default is used, rather than sending the receiver a
// version byte it does not define.
extern int getConfigNMEAVersion(const char *key, int notfound) {
    const char *text = iniparser_getstring(gpsctlConf, key, NULL);
    if (text == NULL) return notfound;                               // not in the configuration: the default

    char *end;
    double value = strtod(text, &end);
    if ((end == text) || (*end != 0) || !isfinite(value)) {
        configWarn("%s = \"%s\" is not a number; using the default (0x%02X)\n", key, text, notfound);
        return notfound;
    }

    // 4.11 has three digits, not two, so work in hundredths: 2.1 -> 210, 4.1 (or 4.10) -> 410, 4.11 -> 411.  The digits
    // form is already in that scale once the point is dropped: 21 -> 210, 41 -> 410, 411 -> 411.  Anything outside
    // 0..999 is not a version at all; keep the conversion (and its cast to int) inside that...
    int digits = -1;
    if ((value >= 0.0) && (value < 10.0))
        digits = (int) (value * 100.0 + 0.5);
    else if ((value >= 10.0) && (value < 100.0))
        digits = (int) (value + 0.5) * 10;
    else if ((value >= 100.0) && (value < 1000.0))
        digits = (int) (value + 0.5);

    int version;
    switch (digits) {
        case 210: version = 0x21; break;                             // NMEA 2.1
        case 230: version = 0x23; break;                             // NMEA 2.3
        case 400: version = 0x40; break;                             // NMEA 4.0
        case 410: version = 0x41; break;                             // NMEA 4.1, also written 4.10
        case 411: version = 0x4B; break;                             // NMEA 4.11
        default:
            configWarn("%s = %s is not 2.1, 2.3, 4.0, 4.1 or 4.11; using the default (0x%02X)\n",
                    key, text, notfound);
            return notfound;
    }
    return version;
}


// UTC standards u-blox defines for CFG-NAV5 that ublox.h's utcType does not name.  (The values are those of the protocol
// description: 0 automatic, 3 USNO (GPS), 5 the European laboratories (Galileo), 6 SU (GLONASS), 7 NTSC (BeiDou), 8 NPLI
// (India), 9 NICT (Japan).  The set is the one this project's Changelog (1.41) lists; 5, 8 and 9 are newer than the M8
// SPG 3.01 protocol 18 receiver that gpsctl has been tested on, and are not confirmed against its interface description.)
enum { EU_UTC = 5, NPLI_UTC = 8, NICT_UTC = 9 };

// Reads the UTC standard from the configuration.  It is a U1, but only these values mean anything to the receiver, so a
// typo is reported (on stderr) and the default used, rather than sent.
static const configName utcStandardNames[] = {
    { "Auto", AutoUTC }, { "USNO", USNO_UTC }, { "GLONASS", GLONASS_UTC }, { "BeiDou", BeiDou_UTC },
};

extern int getConfigUTCStandard(const char *key, int notfound) {
    int utc = getConfigChoice(key, notfound, 0, 255, utcStandardNames, ARRAY_SIZE(utcStandardNames), ARRAY_SIZE(utcStandardNames));
    switch (utc) {
        case AutoUTC:
        case USNO_UTC:
        case EU_UTC:
        case GLONASS_UTC:
        case BeiDou_UTC:
        case NPLI_UTC:
        case NICT_UTC:
            return utc;
        default:
            configWarn("%s = %d is not a UTC standard u-blox defines (0, 3, 5, 6, 7, 8 or 9); using the default (%d)\n",
                    key, utc, notfound);
            return notfound;
    }
}


// Reads the dynamic model from the configuration.  The model is a U1, so 0..255 all fit the field, but u-blox defines
// only 0 (portable) and 2..10 (1 is not used); a receiver refuses the rest.  Check the published values rather than the
// width of the field, so a typo is reported instead of sent.  (Bike, 10, needs protocol 19.20 or newer.)
static const configName dynamicModelNames[] = {
    { "Portable", Portable }, { "Stationary", Stationary }, { "Pedestrian", Pedestrian }, { "Automotive", Automotive },
    { "Sea", Sea }, { "Air1G", Air1G }, { "Air2G", Air2G }, { "Air4G", Air4G }, { "Watch", Watch }, { "Bike", Bike },
    // (the longer spellings that -Q config prints; not mentioned in the messages)...
    { "Air (less than 1G acceleration)", Air1G }, { "Air (less than 2G acceleration)", Air2G },
    { "Air (less than 4G acceleration)", Air4G },
};

extern int getConfigDynamicModel(const char *key, int notfound) {
    int model = getConfigChoice(key, notfound, Portable, Bike, dynamicModelNames, ARRAY_SIZE(dynamicModelNames), 10);
    switch (model) {
        case Portable:
        case Stationary:
        case Pedestrian:
        case Automotive:
        case Sea:
        case Air1G:
        case Air2G:
        case Air4G:
        case Watch:
        case Bike:
            return model;
        default:
            configWarn("%s = %d is not one of the dynamic models u-blox defines; using the default (%d)\n",
                    key, model, notfound);
            return notfound;
    }
}


// Reads the fix mode from the configuration: a number from 1 to 3 or one of the names -Q config prints.
static const configName fixModeNames[] = { { "2D only", Only2D }, { "3D only", Only3D }, { "Auto 2D/3D", Auto2D3D } };

extern int getConfigFixMode(const char *key, int notfound) {
    return getConfigChoice(key, notfound, Only2D, Auto2D3D, fixModeNames, ARRAY_SIZE(fixModeNames), ARRAY_SIZE(fixModeNames));
}


// Reads a baud rate from the configuration: a whole number that is one of the standard rates (as the command line
// requires).  Anything else is reported and the default is used...
extern int getConfigBaud(const char *key, int notfound) {
    int baud = getConfigInt(key, notfound, 1, INT_MAX);
    if (getBaudRateCookie(baud) < 0) {
        configWarn("%s = %d is not a valid baud rate (4800, 9600, 19200, etc.); using the default (%d)\n",
                   key, baud, notfound);
        return notfound;
    }
    return baud;
}


// Reads "baud rate" from the configuration: 0 (or no entry) means leave the receiver alone, anything else must be one of
// the standard rates.  A bad value is reported and ignored...
extern int getConfigBaudOrNone(const char *key) {
    int baud = getConfigInt(key, 0, 0, INT_MAX);
    if (baud != 0 && getBaudRateCookie(baud) < 0) {
        configWarn("%s = %d is not a valid baud rate (4800, 9600, 19200, etc.); ignoring it\n", key, baud);
        return 0;
    }
    return baud;
}


// A channel count goes into a single byte of the CFG-GNSS message.
extern int getConfigChannels(const char *key, int notfound) {
    return getConfigInt(key, notfound, 0, 255);
}


// Reads a satellite system's minimum and maximum channel counts.  The receiver reserves at least the minimum and uses at
// most the maximum, so a minimum above the maximum is a mistake in the configuration: it is reported (on stderr) and the
// defaults are used for both, as for any other bad value.  The check is made for every system, enabled or not...
static void getConfigChannelRange(const char *minKey, const char *maxKey, int minDefault, int maxDefault, int *minch, int *maxch) {
    *minch = getConfigChannels(minKey, minDefault);
    *maxch = getConfigChannels(maxKey, maxDefault);
    if (*minch > *maxch) {
        configWarn("%s = %d is above %s = %d; using the defaults (%d and %d)\n",
                minKey, *minch, maxKey, *maxch, minDefault, maxDefault);
        *minch = minDefault;
        *maxch = maxDefault;
    }
}


// Configure satellites
// Sleep for a number of milliseconds.
static void sleepMs(int ms) {
    struct timespec ts = { ms / 1000, (long) (ms % 1000) * 1000000L };
    while (nanosleep(&ts, &ts) != 0 && errno == EINTR)
        ;
}

// Asks the receiver for a hardware reset after a controlled shutdown (CFG-RST resetMode 0x04) that keeps the ephemeris
// (navBbrMask 0, a hot start), then waits for it to come back and answer.  A hardware reset reloads the saved
// configuration and discards the current one.
static slReturn ubxHardwareRestartAndWait(int fdPort, int verbosity) {

    slBuffer* body = create_slBuffer(4, LittleEndian);
    put_uint16_slBuffer(body, 0, 0x0000);  // navBbrMask: hot start (nothing cleared)
    put_uint8_slBuffer(body, 2, 0x04);     // resetMode:  hardware reset (watchdog) after a controlled shutdown
    put_uint8_slBuffer(body, 3, 0);        // reserved
    ubxType type = { UBX_CFG, UBX_CFG_RST };
    ubxMsg msg = createUbxMsg(type, body);
    slReturn sendResp = sendUbxUnackedMsg(fdPort, msg);  // (never acknowledged)
    free(body);
    if (isErrorReturn(sendResp))
        return makeErrorMsgReturn(ERR_CAUSE(sendResp), "problem restarting the GPS");
    freeReturn(sendResp);

    // let it go down before we start asking whether it is there...
    sleepMs(GNSS_RESTART_WAIT_MS);
    slReturn syncResp = ubxSynchronizer(fdPort, GNSS_RESTART_MAX_MS, verbosity);
    if (isErrorReturn(syncResp))
        return makeErrorMsgReturn(ERR_CAUSE(syncResp), "problem waiting for the GPS to restart");
    bool answered = getReturnInfoBool(syncResp);
    freeReturn(syncResp);
    if (!answered)
        return makeErrorMsgReturn(ERR_ROOT, "the GPS did not answer after it was restarted (try the -a option)");
    if (verbosity >= 2) printf("GPS restarted...\n");
    return makeOkReturn();
}

// u-blox M8 (SPG 3.01, SPG 3.51, EXT CORE 3.01): "If Galileo is enabled, UBX-CFG-GNSS must be followed by UBX-CFG-RST
// with resetMode set to Hardware reset."  A hardware reset reloads the saved configuration and discards the current
// one, so the new GNSS configuration (and everything else we have changed so far) is saved first.
static slReturn ubxRestartAfterGnssChange(int fdPort, int verbosity) {

    if (verbosity >= 1)
        printf("Saving the GPS configuration and restarting the GPS, as u-blox requires after changing GNSS with Galileo enabled...\n");
    slReturn saveResp = ubxSaveConfig(fdPort, verbosity);
    if (isErrorReturn(saveResp))
        return makeErrorMsgReturn(ERR_CAUSE(saveResp), "problem saving the GPS configuration before restarting the GPS");
    freeReturn(saveResp);

    return ubxHardwareRestartAndWait(fdPort, verbosity);
}

// Sets the receiver back to its factory defaults: CFG-CFG with every section cleared (clearMask 0xFFFF, which deletes
// the saved configuration) and loaded (loadMask 0xFFFF, which makes the defaults current), in battery-backed RAM,
// flash, EEPROM and SPI flash (deviceMask 0x17; devices the receiver doesn't have are ignored).  The defaults put the
// UART back at 9600 baud, so the host follows it there; the receiver is then restarted (as with any GNSS change, since
// the defaults include a GNSS configuration) from the now-empty saved configuration.  On success the port is at 9600.
extern slReturn ubxFactoryReset(int fdPort, int verbosity) {

    if (verbosity >= 1) printf("Restoring the GPS to its factory defaults (its serial port will be at %d baud)...\n", FACTORY_BAUD);

    slBuffer* body = create_slBuffer(13, LittleEndian);
    put_uint32_slBuffer(body,  0, 0xFFFF);  // clear mask: all sections
    put_uint32_slBuffer(body,  4, 0x0000);  // save mask: nothing
    put_uint32_slBuffer(body,  8, 0xFFFF);  // load mask: all sections
    put_uint8_slBuffer(body, 12, 0x17);     // BBR, flash, EEPROM, SPI flash
    ubxMsg msg = createUbxMsg(ut_CFG_CFG, body);
    slReturn sendResp = sendUbxUnackedMsg(fdPort, msg);
    free(body);
    if (isErrorReturn(sendResp))
        return makeErrorMsgReturn(ERR_CAUSE(sendResp), "problem sending the factory reset to the GPS");
    freeReturn(sendResp);

    // The receiver may ACK at the old rate, at the new one, or not at all, so don't depend on it: give it time to apply
    // the defaults, move the host to their rate (which also throws away anything unread), and see whether it answers...
    sleepMs(GNSS_RESTART_WAIT_MS);
    slReturn stoResp = setTermOptionsBaud(fdPort, FACTORY_BAUD);
    if (isErrorReturn(stoResp))
        return makeErrorMsgReturn(ERR_CAUSE(stoResp), "problem changing the host baud rate after the factory reset");
    freeReturn(stoResp);
    slReturn wqResp = waitForQuietLine(fdPort, QUIET_LINE_MS, QUIET_LINE_MAX_MS);
    if (isErrorReturn(wqResp))
        return makeErrorMsgReturn(ERR_CAUSE(wqResp), "problem waiting for the line to go quiet after the factory reset");
    freeReturn(wqResp);

    slReturn syncResp = ubxSynchronizer(fdPort, GNSS_RESTART_MAX_MS, verbosity);
    if (isErrorReturn(syncResp))
        return makeErrorMsgReturn(ERR_CAUSE(syncResp), "problem waiting for the GPS after the factory reset");
    bool answered = getReturnInfoBool(syncResp);
    freeReturn(syncResp);
    if (!answered)
        return makeErrorMsgReturn(ERR_ROOT, "the GPS did not answer at 9600 baud after the factory reset (try the -a option)");
    if (verbosity >= 2) printf("GPS answers at %d baud...\n", FACTORY_BAUD);

    slReturn restartResp = ubxHardwareRestartAndWait(fdPort, verbosity);
    if (isErrorReturn(restartResp))
        return makeErrorMsgReturn(ERR_CAUSE(restartResp), "problem restarting the GPS after the factory reset");
    freeReturn(restartResp);
    return makeOkReturn();
}

// The receiver's default UART rate, which ubxFactoryReset() leaves the port at.  gpsctl.c keeps the client's idea of the
// port's rate in step with it.
extern int ubxFactoryBaud(void) {
    return FACTORY_BAUD;
}

extern slReturn ubxConfigSatellites(int fdPort, int verbosity) {

    // configure the GNSS for GPS, GLONASS, BeiDou, and Galileo, with no SBAS.
    // first read the current configuration...
    int minch, maxch, enabled, beidou_enabled, galileo_enabled, glonass_enabled, gps_enabled, nmeaver;

    gps_enabled = getConfigBool("gps:enabled", true);
    galileo_enabled = getConfigBool("galileo:enabled", true);

    // only one of BeiDou and Glonass can be enabled at the same time if GPS or Galileo are enabled
    beidou_enabled = getConfigBool("beidou:enabled", false);
    glonass_enabled = getConfigBool("glonass:enabled", true);
    if (beidou_enabled && glonass_enabled && (gps_enabled || galileo_enabled)) {
      if (getConfigBool("gpsctl:prefer beidou to glonass if both enabled", false))
        glonass_enabled = false;
      else
        beidou_enabled = false;
    }
    ubxType gnssType = { UBX_CFG, UBX_CFG_GNSS };
    slBuffer* body = create_slBuffer(0, LittleEndian);
    ubxMsg msg = createUbxMsg(gnssType, body);
    ubxMsg gnssMsg;
    slReturn gnssResp = pollUbx(fdPort, msg, CFG_GNSS_MAX_MS, &gnssMsg);
    if (isErrorReturn(gnssResp))
        return makeErrorMsgReturn(ERR_CAUSE(gnssResp), "problem getting GNSS information from GPS");
    freeReturn(gnssResp);

    // make the changes we need to make...
    slBuffer* b = gnssMsg.body;

    // the body comes from the device, so never trust its record count further than the body can actually hold
    // (4 header bytes, then 8 per block), and reject a body too short to hold even one block...
    size_t bodySize = size_slBuffer(b);
    if (bodySize < 12) {
        free(gnssMsg.body);
        return makeErrorFmtMsgReturn(ERR_ROOT, "unexpected CFG-GNSS message body size: %zu bytes", bodySize);
    }

    // keep what the receiver has now, to see whether we change anything...
    byte* before = safeMalloc(bodySize);
    if (before == NULL) {
        free(gnssMsg.body);
        return makeErrorMsgReturn(ERR_ROOT, "out of memory");
    }
    memcpy(before, buffer_slBuffer(b), bodySize);
    uint8_t gnssRecs = get_uint8_slBuffer(b, 3);  // number of configuration blocks...
    size_t maxRecs = (bodySize - 4) / 8;  // (not uint8_t: a long body would wrap this, e.g. 256 blocks to 0)
    if (gnssRecs > maxRecs) gnssRecs = maxRecs;
    for (int i = 0; i < gnssRecs; i++) {

        size_t o = 4 + 8 * (size_t)i;
        gnssID id = (gnssID) get_uint8_slBuffer(b,  o + 0);
        uint32_t flags;
        switch (id) {

            case GPS:

                // enable it...
                flags = (uint32_t) setBit_slBits(get_uint32_slBuffer(b, o + 4), 0, gps_enabled);
                put_uint32_slBuffer(b, o + 4, flags);

                // set our min and max channels...
                getConfigChannelRange("gps:minimum channels", "gps:maximum channels", 8, 16, &minch, &maxch);
                put_uint8_slBuffer(b, o + 1,  minch);  // min of 8...
                put_uint8_slBuffer(b, o + 2,  maxch);  // max of 16...

                break;

            case SBAS:

                // disable everything else...
                enabled = getConfigBool("sbas:enabled", false);
                flags = (uint32_t) setBit_slBits(get_uint32_slBuffer(b, o + 4), 0, enabled);
                put_uint32_slBuffer(b, o + 4, flags);

                // set our min and max channels...
                getConfigChannelRange("sbas:minimum channels", "sbas:maximum channels", 1, 3, &minch, &maxch);
                put_uint8_slBuffer(b, o + 1,  minch);  // min of 8...
                put_uint8_slBuffer(b, o + 2,  maxch);  // max of 16...

                break;

            case Galileo:

                // enable it...
                flags = (uint32_t) setBit_slBits(get_uint32_slBuffer(b, o + 4), 0, galileo_enabled);
                put_uint32_slBuffer(b, o + 4, flags);

                // set our min and max channels...
                getConfigChannelRange("galileo:minimum channels", "galileo:maximum channels", 4, 8, &minch, &maxch);
                put_uint8_slBuffer(b, o + 1,  minch);  // min of 4...
                put_uint8_slBuffer(b, o + 2,  maxch);  // max of 8...

                break;

            case BeiDou:

                // disable everything else...
                flags = (uint32_t) setBit_slBits(get_uint32_slBuffer(b, o + 4), 0, beidou_enabled);
                put_uint32_slBuffer(b, o + 4, flags);

                // set our min and max channels...
                getConfigChannelRange("beidou:minimum channels", "beidou:maximum channels", 8, 16, &minch, &maxch);
                put_uint8_slBuffer(b, o + 1,  minch);  // min of 8...
                put_uint8_slBuffer(b, o + 2,  maxch);  // max of 16...

                break;

            case IMES:

                // disable everything else...
                enabled = getConfigBool("imes:enabled", false);
                flags = (uint32_t) setBit_slBits(get_uint32_slBuffer(b, o + 4), 0, enabled);
                put_uint32_slBuffer(b, o + 4, flags);

                // set our min and max channels...
                getConfigChannelRange("imes:minimum channels", "imes:maximum channels", 0, 8, &minch, &maxch);
                put_uint8_slBuffer(b, o + 1,  minch);  // min of 0...
                put_uint8_slBuffer(b, o + 2,  maxch);  // max of 8...

                break;

            case QZSS:

                // disable everything else...
                enabled = getConfigBool("qzss:enabled", false);
                flags = (uint32_t) setBit_slBits(get_uint32_slBuffer(b, o + 4), 0, enabled);
                put_uint32_slBuffer(b, o + 4, flags);

                // set our min and max channels...
                getConfigChannelRange("qzss:minimum channels", "qzss:maximum channels", 0, 3, &minch, &maxch);
                put_uint8_slBuffer(b, o + 1,  minch);  // min of 0...
                put_uint8_slBuffer(b, o + 2,  maxch);  // max of 3...

                break;

            case GLONASS:

                // enable it...
                flags = (uint32_t) setBit_slBits(get_uint32_slBuffer(b, o + 4), 0, glonass_enabled);
                put_uint32_slBuffer(b, o + 4, flags);

                // set our min and max channels...
                getConfigChannelRange("glonass:minimum channels", "glonass:maximum channels", 8, 14, &minch, &maxch);
                put_uint8_slBuffer(b, o + 1,  minch);  // min of 8...
                put_uint8_slBuffer(b, o + 2,  maxch);  // max of 14...

                break;

        }
    }

    // if nothing changed there is nothing to send: every UBX-CFG-GNSS makes the receiver restart its GNSS engine
    // ("Resetting GNSS"), whether or not anything changed...
    bool gnssChanged = memcmp(before, buffer_slBuffer(b), bodySize) != 0;
    free(before);
    if (!gnssChanged) {
        if (verbosity >= 2) printf("GNSS configuration is already as requested...\n");
        free(gnssMsg.body);
    } else {

        // now send it back to the GPS...
        ubxMsg newGnssMsg = createUbxMsg(gnssMsg.type, b);  // this recomputes the checksum...
        slReturn suamResp = sendUbxAckedMsg(fdPort, newGnssMsg);
        if (isErrorReturn(suamResp)) {
            free(gnssMsg.body);
            return makeErrorMsgReturn(ERR_CAUSE(suamResp), "problem sending GNSS configuration to GPS");
        }
        freeReturn(suamResp);
        free(gnssMsg.body);

        // u-blox: wait for the ACK and then 0.5 seconds before sending the next command; and if Galileo is enabled,
        // follow it with a hardware reset...
        sleepMs(GNSS_SETTLE_MS);
        if (galileo_enabled) {
            slReturn restartResp = ubxRestartAfterGnssChange(fdPort, verbosity);
            if (isErrorReturn(restartResp))
                return makeErrorMsgReturn(ERR_CAUSE(restartResp), "problem restarting the GPS after changing its GNSS configuration");
            freeReturn(restartResp);
        }
    }

    // read the NMEA version, checking it against the versions u-blox defines...
    nmeaver = getConfigNMEAVersion("nmea:version", 0x41);
    // force nmea version 4.1 (0x41) or higher if BeiDou or Galileo are enabled; 0x4B (4.11) is higher...
    if ((beidou_enabled || galileo_enabled) && (nmeaver < 0x41)) {
        nmeaver = 0x41;
    }
    slReturn nmeaVerResp = ubxConfigNMEAVersion(fdPort, verbosity, (uint8_t) nmeaver);
    if (isErrorReturn(nmeaVerResp)) {
        if (verbosity >= 1)
            fprintf(stderr, "Warning: problem configuring NMEA version: %s\n", getReturnMsg(nmeaVerResp));
        freeReturn(nmeaVerResp);
    }

    return makeOkReturn();
}


// Configure Time Pulse
extern slReturn ubxConfigTimePulse(int fdPort, int verbosity) {
    // configure the time pulse...
    // get the time pulse configuration...
    ubxType tp5Type = { UBX_CFG, UBX_CFG_TP5 };
    slBuffer* body = create_slBuffer(1, LittleEndian);
    *buffer_slBuffer(body) = 0;  // we only look at time pulse zero...
    ubxMsg msg = createUbxMsg(tp5Type, body);
    ubxMsg tp5Msg;
    slReturn tp5Resp = pollUbx(fdPort, msg, CFG_TP5_MAX_MS, &tp5Msg);
    if (isErrorReturn(tp5Resp))
        return makeErrorMsgReturn(ERR_CAUSE(tp5Resp), "problem getting time pulse information from GPS");
    freeReturn(tp5Resp);
    slReturn tp5Size = validateBodySize(&tp5Msg, 32, "CFG-TP5");
    if (isErrorReturn(tp5Size)) return tp5Size;
    freeReturn(tp5Size);

    // make the changes we need to make...
    slBuffer* b = tp5Msg.body;
    put_uint16_slBuffer(b,  4, getConfigInt("time pulse:antenna cable delay", 56, -32768, 32767));         // set the antenna cable delay to 56 ns...
    put_uint16_slBuffer(b,  6, getConfigInt("time pulse:rf group delay", 20, -32768, 32767));              // set the RF group delay to 20 ns...
    put_uint32_slBuffer(b,  8, getConfigInt("time pulse:unlocked pulse period", 1000000, 0, 2147483647));  // set the unlocked period to 1 second (1,000,000 microseconds)...
    put_uint32_slBuffer(b, 16, getConfigInt("time pulse:unlocked pulse length", 0, 0, 2147483647));        // set the unlocked pulse length to 0 seconds...
    put_uint32_slBuffer(b, 12, getConfigInt("time pulse:locked pulse period", 1000000, 0, 2147483647));    // set the locked period to 1 second (1,000,000 microseconds)...
    put_uint32_slBuffer(b, 20, getConfigInt("time pulse:locked pulse length", 500000, 0, 2147483647));     // set the locked pulse length to 0.5 seconds (500,000 microseconds)...
    put_uint32_slBuffer(b, 24, getConfigInt("time pulse:user configurable delay", 0, INT32_MIN, 2147483647));      // set the user-configurable delay to zero...
    put_uint32_slBuffer(b, 28,    0x77);  // set the flags...

    // now send it back to the GPS...
    ubxMsg newTp5Msg = createUbxMsg(tp5Msg.type, b);
    slReturn suamResp = sendUbxAckedMsg(fdPort, newTp5Msg);
    if (isErrorReturn(suamResp)) {
        free(tp5Msg.body);
        return makeErrorMsgReturn(ERR_CAUSE(suamResp), "problem sending time pulse configuration to GPS");
    }
    freeReturn(suamResp);
    free(tp5Msg.body);

    return makeOkReturn();
}

// Scales a configuration value to the integer the receiver wants, rounding to nearest.  Plain (int) truncation is wrong
// here: 1.15 * 100.0 is 114.99999999999999, which would be sent as 114.  (Done by hand to avoid needing libm.)  The
// result is wide enough for the largest field (fixed altitude variance, a U4 scaled by 10000).
static long long scaleRound(double value, double scale) {
    double v = value * scale;
    return (long long) ((v < 0.0) ? (v - 0.5) : (v + 0.5));
}


// The minimum signal strength (C/No, dBHz) a satellite must have to be used, which is UBX-CFG-NAVX5 minCNO (a filter on
// each satellite; the NAV5 "C/No threshold" is a different thing).  0, the default, leaves the receiver's own value alone
// and sends no CFG-NAVX5 message at all.
static int getConfigMinCno(void) {
    return getConfigInt("navigation engine:minimum satellite c/no", 0, 0, 255);
}

// Polls CFG-NAVX5, which is 40 bytes with minCNO at offset 12 (we only ever read or set that one field).
static slReturn pollNavx5(int fdPort, ubxMsg* navx5Msg) {
    ubxType navx5Type = { UBX_CFG, UBX_CFG_NAVX5 };
    slBuffer* body = create_slBuffer(0, LittleEndian);
    ubxMsg msg = createUbxMsg(navx5Type, body);
    slReturn resp = pollUbx(fdPort, msg, CFG_NAVX5_MAX_MS, navx5Msg);
    if (isErrorReturn(resp))
        return makeErrorMsgReturn(ERR_CAUSE(resp), "problem getting minimum satellite C/No (CFG-NAVX5) from GPS");
    freeReturn(resp);
    slReturn size = validateBodySize(navx5Msg, 40, "CFG-NAVX5");
    if (isErrorReturn(size)) { free(navx5Msg->body); return size; }
    freeReturn(size);
    return makeOkReturn();
}

// Sets the receiver's minimum satellite C/No.  Only the minCNO field is applied (mask1 bit 3, mask2 none), so the rest
// of CFG-NAVX5 is left as the receiver has it.
static slReturn ubxConfigMinCno(int fdPort, int minCno) {
    ubxMsg navx5Msg;
    slReturn polled = pollNavx5(fdPort, &navx5Msg);
    if (isErrorReturn(polled)) return polled;
    freeReturn(polled);
    slBuffer* b = navx5Msg.body;
    put_uint16_slBuffer(b, 2, 0x0008);   // mask1: apply minCNO only...
    put_uint32_slBuffer(b, 4, 0);        // mask2: nothing...
    put_uint8_slBuffer(b, 12, (uint8_t) minCno);
    ubxMsg newMsg = createUbxMsg(navx5Msg.type, b);
    slReturn sent = sendUbxAckedMsg(fdPort, newMsg);
    free(navx5Msg.body);
    if (isErrorReturn(sent))
        return makeErrorMsgReturn(ERR_CAUSE(sent), "problem sending minimum satellite C/No (CFG-NAVX5) to GPS");
    freeReturn(sent);
    return makeOkReturn();
}

extern slReturn ubxConfigNavEngine(int fdPort, int verbosity) {
    // get the navigation engine configuration...
    ubxType nav5Type = { UBX_CFG, UBX_CFG_NAV5 };
    slBuffer* body = create_slBuffer(0, LittleEndian);
    ubxMsg msg = createUbxMsg(nav5Type, body);
    ubxMsg nav5Msg;
    slReturn nav5Resp = pollUbx(fdPort, msg, CFG_NAV5_MAX_MS, &nav5Msg);
    if (isErrorReturn(nav5Resp))
        return makeErrorMsgReturn(ERR_CAUSE(nav5Resp), "problem getting navigation engine information from GPS");
    freeReturn(nav5Resp);
    slReturn nav5Size = validateBodySize(&nav5Msg, 36, "CFG-NAV5");
    if (isErrorReturn(nav5Size)) return nav5Size;
    freeReturn(nav5Size);

    // make our changes...
    slBuffer* b = nav5Msg.body;
    put_uint16_slBuffer(b,  0, 0x05F7);  // configure all settings (including DGPS/DGNSS)...
    put_uint8_slBuffer(b,  2, getConfigDynamicModel("navigation engine:dynamic model", Stationary));                 // use stationary mode...
    put_uint8_slBuffer(b,  3, getConfigFixMode("navigation engine:fix mode", Only3D));               // use any mode...
    put_uint32_slBuffer(b,  4, (uint32_t) scaleRound(getConfigDouble("navigation engine:fixed altitude (2d)", 0, -21474836.48, 21474836.47), 100.0));// fixed altitude for 2D (not used)...
    put_uint32_slBuffer(b,  8, (uint32_t) scaleRound(getConfigDouble("navigation engine:fixed altitude variance (2d)", 0, 0.0, 429496.7295), 10000.0));  // fixed altitude variance for 2D (1 m^2)...
    put_uint8_slBuffer(b, 12, getConfigInt("navigation engine:minimum elevation", 20, -90, 90));                         // minimum elevation is 5 degrees...
    put_uint16_slBuffer(b, 14, (uint16_t) scaleRound(getConfigDouble("navigation engine:position dop mask", 10, 0.0, 6553.5), 10.0));   // position DoP mask is 10.0...
    put_uint16_slBuffer(b, 16, (uint16_t) scaleRound(getConfigDouble("navigation engine:time dop mask", 10, 0.0, 6553.5), 10.0));       // time DoP mask is 10.0...
    put_uint16_slBuffer(b, 18, getConfigInt("navigation engine:position accuracy mask", 40, 0, 65535));               // position accuracy mask is 100 meters...
    put_uint16_slBuffer(b, 20, getConfigInt("navigation engine:time accuracy mask", 40, 0, 65535));                   // time accuracy mask is 300 m...
    put_uint8_slBuffer(b, 22, getConfigInt("navigation engine:static hold threshold", 0, 0, 255));                   // static hold threshold is 0 cm/s...
    put_uint8_slBuffer(b, 23, getConfigInt("navigation engine:dynamic gnss timeout", 60, 0, 255));                   // dynamic GNSS timeout is 60 seconds (not used)...
    put_uint8_slBuffer(b, 24, getConfigInt("navigation engine:threshold above c/no", 8, 0, 255));                    // number of satellites that must be above CNo threshold...
    put_uint8_slBuffer(b, 25, getConfigInt("navigation engine:c/no threshold", 20, 0, 255));                          // CNo threshold...
    put_uint16_slBuffer(b, 28, getConfigInt("navigation engine:static hold max distance", 0, 0, 65535));               // static hold distance threshold...
    put_uint8_slBuffer(b, 30, getConfigUTCStandard("navigation engine:utc standard", USNO_UTC));                               // use USNO UTC...

    // send it back to the GPS...
    ubxMsg newNav5Msg = createUbxMsg(nav5Msg.type, b);
    slReturn suamResp = sendUbxAckedMsg(fdPort, newNav5Msg);
    if (isErrorReturn(suamResp)) {
        free(nav5Msg.body);
        return makeErrorMsgReturn(ERR_CAUSE(suamResp), "problem sending navigation engine configuration to GPS");
    }
    freeReturn(suamResp);
    free(nav5Msg.body);

    // the minimum satellite C/No, only if the configuration asks for one...
    int minCno = getConfigMinCno();
    if (minCno > 0) return ubxConfigMinCno(fdPort, minCno);

    return makeOkReturn();
}

// The NMEA messages that --configure_for_timing sets (and --check_timing checks), with the configuration keys and
// defaults they come from...
static const struct {
    nmeaMSG id;
    const char *name;
    const char *key;
    bool def;
} timingNmeaMsgs[] = {
    { GGA, "GGA", "nmea:gga", false },
    { GLL, "GLL", "nmea:gll", false },
    { GSA, "GSA", "nmea:gsa", false },
    { GSV, "GSV", "nmea:gsv", false },
    { RMC, "RMC", "nmea:rmc", true  },
    { VTG, "VTG", "nmea:vtg", false },
    { GRS, "GRS", "nmea:grs", false },
    { GST, "GST", "nmea:gst", false },
    { ZDA, "ZDA", "nmea:zda", true  },
};

// Configures the GPS for maximum timing accuracy...
extern slReturn ubxConfigForTiming(int fdPort, int verbosity) {

    slReturn resp;

    // configure the GNSS for GPS, GLONASS, BeiDou, and Galileo, with no SBAS.
    resp = ubxConfigSatellites(fdPort, verbosity);
    if (isErrorReturn(resp))
        return makeErrorMsgReturn(ERR_CAUSE(resp), "problem configuring GNSS satellites for timing");

    // configure the time pulse...
    resp = ubxConfigTimePulse(fdPort, verbosity);
    if (isErrorReturn(resp))
        return makeErrorMsgReturn(ERR_CAUSE(resp), "problem configuring time pulse for timing");

    // configure the navigation engine...
    resp = ubxConfigNavEngine(fdPort, verbosity);
    if (isErrorReturn(resp))
        return makeErrorMsgReturn(ERR_CAUSE(resp), "problem configuring navigation engine for timing");

    // Suppress NMEA output except for the messages enabled in gpsctl.conf...
    for (size_t i = 0; i < ARRAY_SIZE(timingNmeaMsgs); i++) {
        resp = ubxEnableNMEAMsg(fdPort, verbosity, timingNmeaMsgs[i].id,
                                getConfigBool(timingNmeaMsgs[i].key, timingNmeaMsgs[i].def));
        if (isErrorReturn(resp)) {
            if (verbosity >= 1)
                fprintf(stderr, "Warning: problem configuring NMEA message output for timing: %s\n", getReturnMsg(resp));
            freeReturn(resp);
        }
    }

    return makeOkReturn();
}


// The satellite systems as the configuration asks for them, indexed by gnssID, with ubxConfigSatellites()'s defaults
// and its rule that BeiDou and GLONASS cannot both be on alongside GPS or Galileo...
#define GNSS_SYSTEMS 7

typedef struct {
    bool enabled;
    int  minChnnls;
    int  maxChnnls;
} expectedGnss;

static void getExpectedGnss(expectedGnss* exp) {
    static const struct { gnssID id; const char *enabled, *min, *max; bool def; int minDef, maxDef; } systems[ GNSS_SYSTEMS ] = {
        { GPS,     "gps:enabled",     "gps:minimum channels",     "gps:maximum channels",     true,  8, 16 },
        { SBAS,    "sbas:enabled",    "sbas:minimum channels",    "sbas:maximum channels",    false, 1,  3 },
        { Galileo, "galileo:enabled", "galileo:minimum channels", "galileo:maximum channels", true,  4,  8 },
        { BeiDou,  "beidou:enabled",  "beidou:minimum channels",  "beidou:maximum channels",  false, 8, 16 },
        { IMES,    "imes:enabled",    "imes:minimum channels",    "imes:maximum channels",    false, 0,  8 },
        { QZSS,    "qzss:enabled",    "qzss:minimum channels",    "qzss:maximum channels",    false, 0,  3 },
        { GLONASS, "glonass:enabled", "glonass:minimum channels", "glonass:maximum channels", true,  8, 14 },
    };
    for (int i = 0; i < GNSS_SYSTEMS; i++) {
        expectedGnss* e = &exp[systems[i].id];
        e->enabled = getConfigBool(systems[i].enabled, systems[i].def);
        getConfigChannelRange(systems[i].min, systems[i].max, systems[i].minDef, systems[i].maxDef, &e->minChnnls, &e->maxChnnls);
    }
    if (exp[BeiDou].enabled && exp[GLONASS].enabled && (exp[GPS].enabled || exp[Galileo].enabled)) {
        if (getConfigBool("gpsctl:prefer beidou to glonass if both enabled", false))
            exp[GLONASS].enabled = false;
        else
            exp[BeiDou].enabled = false;
    }
}


// ---------------------------------------------------------------------------------------------------------------
// The timing health check (--check_timing): the receiver's settings against the timing settings in gpsctl.c's
// configuration (read exactly as ubxConfigForTiming() reads them), and the receiver's live state.

#define TIMING_CHECK_MAX_TACC_NS 1000   // a receiver that has locked reports a few tens of nanoseconds at most
#define MISMATCHES_SHOWN         3

// The differences found in one group of settings: the first few are described, the rest only counted...
typedef struct {
    char text[ 400 ];
    int  count;
} mismatchList;

static void addMismatch(mismatchList* m, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
static void addMismatch(mismatchList* m, const char* fmt, ...) {
    if (m->count < MISMATCHES_SHOWN) {
        size_t used = strlen(m->text);
        if (used > 0 && used + 3 < sizeof(m->text)) { strcpy(m->text + used, "; "); used += 2; }
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(m->text + used, sizeof(m->text) - used, fmt, ap);
        va_end(ap);
    }
    m->count++;
}

static void setCheck(ubxCheck* c, const char* name, ubxCheckStatus status, const char* fmt, ...) __attribute__((format(printf, 4, 5)));
static void setCheck(ubxCheck* c, const char* name, ubxCheckStatus status, const char* fmt, ...) {
    c->name = name;
    c->status = status;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(c->detail, sizeof(c->detail), fmt, ap);
    va_end(ap);
}

// A group of settings is right if nothing differed...
static void setMismatchCheck(ubxCheck* c, const char* name, const mismatchList* m, const char* okText) {
    if (m->count == 0) {
        setCheck(c, name, CHECK_PASS, "%s", okText);
    }
    else if (m->count > MISMATCHES_SHOWN) {
        setCheck(c, name, CHECK_FAIL, "%s; and %d more differ", m->text, m->count - MISMATCHES_SHOWN);
    }
    else {
        setCheck(c, name, CHECK_FAIL, "%s", m->text);
    }
}

#define CHECK_NUM(m, label, unit, got, expected) \
    do { long long g_ = (long long) (got), e_ = (long long) (expected); \
         if (g_ != e_) addMismatch(m, "%s is %lld%s, the configuration says %lld%s", label, g_, unit, e_, unit); } while (0)
#define CHECK_BOOL(m, label, got, expected) \
    do { bool g_ = (got), e_ = (expected); \
         if (g_ != e_) addMismatch(m, "%s is %s, expected %s", label, checkYesNo(g_), checkYesNo(e_)); } while (0)

static const char* checkYesNo(bool b) { return b ? "yes" : "no"; }

// Runs the timing health check, filling in checks[] (at most UBX_MAX_TIMING_CHECKS) and setting *numChecks.  A check
// that fails is a result, not an error: an error return means the receiver could not be asked at all.
extern slReturn ubxCheckTiming(int fdPort, int verbosity, ubxCheck* checks, int* numChecks) {
    int n = 0;
    *numChecks = 0;

    // the receiver's configuration...
    ubxConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    slReturn gcResp = ubxGetConfig(fdPort, verbosity, &cfg);
    if (isErrorReturn(gcResp)) {
        free(cfg.gnss);  // ubxGetConfig() may have allocated it before failing on a later message...
        return makeErrorMsgReturn(ERR_CAUSE(gcResp), "problem getting the GPS configuration to check");
    }
    freeReturn(gcResp);

    // the navigation engine, against the settings ubxConfigNavEngine() would apply...
    mismatchList nav = { "", 0 };
    int expModel = getConfigDynamicModel("navigation engine:dynamic model", Stationary);
    if ((int) cfg.model != expModel)
        addMismatch(&nav, "dynamic model is %s, the configuration says %s", getDynamicModelName(cfg.model), getDynamicModelName((dynModel) expModel));
    // (the fixed altitude and its variance are left out: they only matter for 2D fixes, and the receiver does not take
    // the variance from the settings message, so it would always differ)
    int expMode = getConfigFixMode("navigation engine:fix mode", Only3D);
    if ((int) cfg.mode != expMode)
        addMismatch(&nav, "fix mode is %s, the configuration says %s", getFixModeName(cfg.mode), getFixModeName((fixMode) expMode));
    CHECK_NUM(&nav, "minimum elevation", " degrees", cfg.minElevDeg, getConfigInt("navigation engine:minimum elevation", 20, -90, 90));
    CHECK_NUM(&nav, "position DoP mask", " (0.1)", scaleRound(cfg.pDoP, 10.0), scaleRound(getConfigDouble("navigation engine:position dop mask", 10, 0.0, 6553.5), 10.0));
    CHECK_NUM(&nav, "time DoP mask", " (0.1)", scaleRound(cfg.tDoP, 10.0), scaleRound(getConfigDouble("navigation engine:time dop mask", 10, 0.0, 6553.5), 10.0));
    CHECK_NUM(&nav, "position accuracy mask", " m", cfg.pAccM, getConfigInt("navigation engine:position accuracy mask", 40, 0, 65535));
    CHECK_NUM(&nav, "time accuracy mask", " m", cfg.tAccM, getConfigInt("navigation engine:time accuracy mask", 40, 0, 65535));
    CHECK_NUM(&nav, "static hold threshold", " cm/s", cfg.staticHoldThreshCmS, getConfigInt("navigation engine:static hold threshold", 0, 0, 255));
    CHECK_NUM(&nav, "dynamic GNSS timeout", " s", cfg.dgnssTimeoutS, getConfigInt("navigation engine:dynamic gnss timeout", 60, 0, 255));
    CHECK_NUM(&nav, "satellites above the C/No threshold", "", cfg.cnoThreshNumSVs, getConfigInt("navigation engine:threshold above c/no", 8, 0, 255));
    CHECK_NUM(&nav, "C/No threshold", " dBHz", cfg.cnoThreshDbHz, getConfigInt("navigation engine:c/no threshold", 20, 0, 255));
    CHECK_NUM(&nav, "static hold max distance", " m", cfg.staticHoldMaxDistM, getConfigInt("navigation engine:static hold max distance", 0, 0, 65535));
    int expUtc = getConfigUTCStandard("navigation engine:utc standard", USNO_UTC);
    if ((int) cfg.utcStandard != expUtc)
        addMismatch(&nav, "UTC standard is %s, the configuration says %s", getUTCTypeName(cfg.utcStandard), getUTCTypeName((utcType) expUtc));
    // the minimum satellite C/No (CFG-NAVX5), only checked if the configuration asks for one...
    int expMinCno = getConfigMinCno();
    if (expMinCno > 0) {
        if (cfg.minCnoDbHz < 0)
            addMismatch(&nav, "minimum satellite C/No could not be read from the receiver, the configuration says %d dBHz", expMinCno);
        else
            CHECK_NUM(&nav, "minimum satellite C/No", " dBHz", cfg.minCnoDbHz, expMinCno);
    }
    setMismatchCheck(&checks[n++], "Navigation engine", &nav, "matches the configuration");

    // the time pulse, against the settings ubxConfigTimePulse() would apply (flags 0x77: enabled, locked to GNSS,
    // "locked" set used, period and length (not frequency and duty cycle), aligned to the top of the second, rising
    // edge, UTC time grid)...
    mismatchList tp = { "", 0 };
    CHECK_NUM(&tp, "antenna cable delay", " ns", cfg.antCableDelayNs, getConfigInt("time pulse:antenna cable delay", 56, -32768, 32767));
    CHECK_NUM(&tp, "RF group delay", " ns", cfg.rfGroupDelayNs, getConfigInt("time pulse:rf group delay", 20, -32768, 32767));
    CHECK_NUM(&tp, "unlocked pulse period", " us", cfg.freqPeriod, getConfigInt("time pulse:unlocked pulse period", 1000000, 0, 2147483647));
    CHECK_NUM(&tp, "unlocked pulse length", " us", cfg.pulseLenRatio, getConfigInt("time pulse:unlocked pulse length", 0, 0, 2147483647));
    CHECK_NUM(&tp, "locked pulse period", " us", cfg.freqPeriodLock, getConfigInt("time pulse:locked pulse period", 1000000, 0, 2147483647));
    CHECK_NUM(&tp, "locked pulse length", " us", cfg.pulseLenRatioLock, getConfigInt("time pulse:locked pulse length", 500000, 0, 2147483647));
    CHECK_NUM(&tp, "user configurable delay", " ns", cfg.userConfigDelay, getConfigInt("time pulse:user configurable delay", 0, INT32_MIN, 2147483647));
    CHECK_BOOL(&tp, "time pulse 0 enabled", cfg.timePulse0Enabled, true);
    CHECK_BOOL(&tp, "lock on GPS frequency", cfg.lockGpsFreq, true);
    CHECK_BOOL(&tp, "lock use other set", cfg.lockedOtherSet, true);
    CHECK_BOOL(&tp, "use frequency vs. period", cfg.isFreq, false);
    CHECK_BOOL(&tp, "use length vs. duty cycle", cfg.isLength, true);
    CHECK_BOOL(&tp, "align to top of second", cfg.alignToTow, true);
    CHECK_BOOL(&tp, "polarity rising edge", cfg.polarity, true);
    if (cfg.gridUtcTnss != tgUTC)
        addMismatch(&tp, "time grid is %s, expected UTC", getTimeGridTypeName(cfg.gridUtcTnss));
    setMismatchCheck(&checks[n++], "Time pulse settings", &tp, "matches the configuration");

    // the NMEA messages, against the ones ubxConfigForTiming() would leave on...
    mismatchList nm = { "", 0 };
    // whether NMEA is sent at all comes first: the sentences chosen below mean nothing while it is off.  [NMEA] enabled
    // may be left unset, to leave the receiver's setting alone...
    int expEnabled = getConfigBool("nmea:enabled", -1);
    if (expEnabled >= 0 && cfg.nmeaEnabled != (expEnabled != 0))
        addMismatch(&nm, "NMEA output is %s, the configuration says %s", cfg.nmeaEnabled ? "on" : "off", expEnabled ? "on" : "off");
    char onList[ 64 ] = "";
    for (size_t i = 0; i < ARRAY_SIZE(timingNmeaMsgs); i++) {
        bool got = false;
        switch (timingNmeaMsgs[i].id) {
            case GGA: got = cfg.GGA; break;
            case GLL: got = cfg.GLL; break;
            case GSA: got = cfg.GSA; break;
            case GSV: got = cfg.GSV; break;
            case RMC: got = cfg.RMC; break;
            case VTG: got = cfg.VTG; break;
            case GRS: got = cfg.GRS; break;
            case GST: got = cfg.GST; break;
            case ZDA: got = cfg.ZDA; break;
        }
        bool expected = getConfigBool(timingNmeaMsgs[i].key, timingNmeaMsgs[i].def);
        if (got != expected)
            addMismatch(&nm, "%s is %s, the configuration says %s", timingNmeaMsgs[i].name, got ? "on" : "off", expected ? "on" : "off");
        if (expected) {
            if (onList[0] != 0) strncat(onList, ", ", sizeof(onList) - strlen(onList) - 1);
            strncat(onList, timingNmeaMsgs[i].name, sizeof(onList) - strlen(onList) - 1);
        }
    }
    char nmOk[ 128 ];
    snprintf(nmOk, sizeof(nmOk), "matches the configuration (%s on, the rest off)", (onList[0] != 0) ? onList : "none");
    if (onList[0] == 0) snprintf(nmOk, sizeof(nmOk), "matches the configuration (all off)");
    if (!cfg.nmeaEnabled)
        snprintf(nmOk, sizeof(nmOk), "off%s (sentences selected for when on: %s)",
                 (expEnabled == 0) ? ", as the configuration says" : "", (onList[0] != 0) ? onList : "none");
    setMismatchCheck(&checks[n++], "NMEA output", &nm, nmOk);

    // the satellite systems, against the ones ubxConfigSatellites() would set up...
    mismatchList sm = { "", 0 };
    char satList[ 80 ] = "";
    expectedGnss exp[ GNSS_SYSTEMS ];
    getExpectedGnss(exp);
    for (int i = 0; i < cfg.gnssRecs; i++) {
        const ubxGNSSConfig* got = &cfg.gnss[i];
        if ((int) got->id < 0 || (int) got->id >= GNSS_SYSTEMS) continue;   // one that is not configured
        const expectedGnss* want = &exp[got->id];
        const char* sat = getGnssName(got->id);
        if (got->enabled != want->enabled)
            addMismatch(&sm, "%s is %s, the configuration says %s", sat, got->enabled ? "on" : "off", want->enabled ? "on" : "off");
        if (!want->enabled) continue;     // the channel limits of a system that is off do not matter
        if (got->minChnnls != want->minChnnls)
            addMismatch(&sm, "%s minimum channels is %d, the configuration says %d", sat, got->minChnnls, want->minChnnls);
        if (got->maxChnnls != want->maxChnnls)
            addMismatch(&sm, "%s maximum channels is %d, the configuration says %d", sat, got->maxChnnls, want->maxChnnls);
        if (satList[0] != 0) strncat(satList, ", ", sizeof(satList) - strlen(satList) - 1);
        strncat(satList, sat, sizeof(satList) - strlen(satList) - 1);
    }
    free(cfg.gnss);
    char satOk[ 144 ];
    snprintf(satOk, sizeof(satOk), "matches the configuration (%s on, the rest off)", (satList[0] != 0) ? satList : "none");
    setMismatchCheck(&checks[n++], "Satellites", &sm, satOk);

    // the receiver's hardware: the antenna supervisor and the interference monitor.  A short or open antenna, or jamming
    // that the receiver reports as a warning or worse, is a failure; a receiver without an antenna supervisor reports
    // "unknown", and one with the interference monitor off reports "unknown or monitoring off", neither a failure.
    // Older firmware may not answer, and then the check is skipped...
    ubxHardware hw = {0};
    slReturn hwResp = ubxGetHardware(fdPort, verbosity, &hw);
    if (isErrorReturn(hwResp)) {
        setCheck(&checks[n++], "Hardware", CHECK_SKIP, "the GPS did not answer UBX-MON-HW");
        if (verbosity >= 2)
            printf("No hardware information (MON-HW) from the GPS: %s\n", getReturnMsg(hwResp));
    }
    else {
        bool hwBad = (hw.antenna_status == 3) || (hw.antenna_status == 4) || (hw.jamming_state == 2) || (hw.jamming_state == 3);
        setCheck(&checks[n++], "Hardware", hwBad ? CHECK_FAIL : CHECK_PASS, "antenna %s (power %s), jamming %s, noise %u, AGC %.1f%%",
                 ubxAntennaStatusName(hw.antenna_status), ubxAntennaPowerName(hw.antenna_power), ubxJammingStateName(hw.jamming_state),
                 hw.noise_per_ms, hw.agc_count * 100.0 / UBX_AGC_MAX);
    }
    freeReturn(hwResp);

    // now the live state...
    ubxFix fix = {0};
    slReturn gfResp = ubxGetFix(fdPort, verbosity, &fix);
    if (isErrorReturn(gfResp)) {
        setCheck(&checks[n++], "Fix", CHECK_FAIL, "no fix information from the GPS: %s", getReturnMsg(gfResp));
        freeReturn(gfResp);
        setCheck(&checks[n++], "Time", CHECK_SKIP, "no fix information");
        setCheck(&checks[n++], "Time accuracy", CHECK_SKIP, "no fix information");
        setCheck(&checks[n++], "Time pulse", CHECK_SKIP, "no fix information");
        *numChecks = n;
        return makeOkReturn();
    }
    freeReturn(gfResp);

    if (fix.fix_valid)
        setCheck(&checks[n++], "Fix", CHECK_PASS, "valid, %s, %u satellites used", fix.fix_is_3d ? "3D" : "2D", fix.number_of_satellites_used);
    else
        setCheck(&checks[n++], "Fix", CHECK_FAIL, "no valid fix (%u satellites used)", fix.number_of_satellites_used);

    bool timeGood = fix.time_valid && fix.time_resolved && fix.date_valid;
    if (timeGood)
        setCheck(&checks[n++], "Time", CHECK_PASS, "valid and resolved");
    else
        setCheck(&checks[n++], "Time", CHECK_FAIL, "%s", !fix.time_valid ? "time not valid" : !fix.date_valid ? "date not valid" : "time not resolved");

    if (!timeGood)
        setCheck(&checks[n++], "Time accuracy", CHECK_SKIP, "the time is not valid");
    else if (fix.time_accuracy_ns <= TIMING_CHECK_MAX_TACC_NS)
        setCheck(&checks[n++], "Time accuracy", CHECK_PASS, "%u ns (limit %d ns)", fix.time_accuracy_ns, TIMING_CHECK_MAX_TACC_NS);
    else
        setCheck(&checks[n++], "Time accuracy", CHECK_FAIL, "%u ns, above the %d ns limit", fix.time_accuracy_ns, TIMING_CHECK_MAX_TACC_NS);

    if (!fix.time_pulse_known)
        setCheck(&checks[n++], "Time pulse", CHECK_SKIP, "the GPS did not answer UBX-TIM-TP");
    else if (fix.time_pulse_utc_base && fix.time_pulse_utc_available)
        setCheck(&checks[n++], "Time pulse", CHECK_PASS, "UTC time base, UTC parameters available, next edge quantization error %+.3f ns", fix.time_pulse_qerr_ps / 1000.0);
    else
        setCheck(&checks[n++], "Time pulse", CHECK_FAIL, "%s time base, UTC parameters %s", fix.time_pulse_utc_base ? "UTC" : "GNSS", fix.time_pulse_utc_available ? "available" : "not available");

    *numChecks = n;
    return makeOkReturn();
}


// Fills the fix structure at the given pointer with information about a time and position fix obtained from the
// GPS system.
#define NAV_PVT_BODY_SIZE 92
#define TIM_TP_BODY_SIZE  16
extern slReturn ubxGetFix(int fdPort, int verbosity, ubxFix* fix) {

    // get a fix from the GPS...
    ubxMsg fixMsg;
    slReturn pollResp = pollUbx(fdPort, createUbxMsg(ut_NAV_PVT, create_slBuffer(0, LittleEndian)), NAV_PVT_MAX_MS, &fixMsg);
    if (isErrorReturn(pollResp)) return pollResp;
    freeReturn(pollResp);
    if (size_slBuffer(fixMsg.body) < NAV_PVT_BODY_SIZE) {
        size_t actualSize = size_slBuffer(fixMsg.body);
        free(fixMsg.body);
        return makeErrorFmtMsgReturn(ERR_ROOT, "unexpected NAV_PVT message body size: %zu bytes", actualSize);
    }

    // convenience variable...
    slBuffer *body = fixMsg.body;

    fix->year                              = get_uint16_slBuffer(body, 4);
    fix->month                             = get_uint8_slBuffer(body, 6);
    fix->day                               = get_uint8_slBuffer(body, 7);
    fix->hour                              = get_uint8_slBuffer(body, 8);
    fix->minute                            = get_uint8_slBuffer(body, 9);
    fix->second                            = get_uint8_slBuffer(body, 10);
    fix->nanoseconds_correction            = get_int32_slBuffer(body, 16);
    fix->time_accuracy_ns                  = get_uint32_slBuffer(body, 12);
    fix->date_valid                        = isBitSet_slBits(get_uint8_slBuffer(body, 11), 0);
    fix->time_valid                        = isBitSet_slBits(get_uint8_slBuffer(body, 11), 1);
    fix->time_resolved                     = isBitSet_slBits(get_uint8_slBuffer(body, 11), 2);
    // fixType 4 is GNSS + dead reckoning, which is still a 3D fix with a valid height...
    fix->fix_is_3d                         = (get_uint8_slBuffer(body, 20) == 3) ||
                                             (get_uint8_slBuffer(body, 20) == 4);
    fix->fix_valid                         = isBitSet_slBits(get_uint8_slBuffer(body, 21), 0);
    fix->number_of_satellites_used         = get_uint8_slBuffer(body, 23);
    fix->latitude_deg                      = get_int32_slBuffer(body, 28) * 1e-7;
    fix->longitude_deg                     = get_int32_slBuffer(body, 24) * 1e-7;
    fix->height_above_ellipsoid_mm         = get_int32_slBuffer(body, 32);
    fix->height_above_sea_level_mm         = get_int32_slBuffer(body, 36);
    fix->height_accuracy_mm                = get_uint32_slBuffer(body, 44);
    fix->horizontal_accuracy_mm            = get_uint32_slBuffer(body, 40);
    fix->ground_speed_mm_s                 = get_int32_slBuffer(body, 60);
    fix->ground_speed_accuracy_mm_s        = get_uint32_slBuffer(body, 68);
    fix->heading_deg                       = get_int32_slBuffer(body, 64) * 1e-5;
    fix->heading_accuracy_deg              = get_uint32_slBuffer(body, 72) * 1e-5;
    free(fixMsg.body);

    // the correction only means something once the receiver has a valid time: before that the time fields are zero,
    // and a negative correction would turn them into nonsense (a second of -0.3 becomes 59.7 of minute -1, and so on)...
    if (fix->time_valid) correctTime(fix);

    // The time pulse details come from a second message, TIM-TP.  They are an extra: older firmware may not answer,
    // and then the fix is reported without them, so a failure here is not an error...
    fix->time_pulse_known = false;
    ubxMsg tpMsg;
    slReturn tpResp = pollUbx(fdPort, createUbxMsg(ut_TIM_TP, create_slBuffer(0, LittleEndian)), TIM_TP_MAX_MS, &tpMsg);
    if (isOkReturn(tpResp)) {
        if (size_slBuffer(tpMsg.body) >= TIM_TP_BODY_SIZE) {
            uint8_t tpFlags = get_uint8_slBuffer(tpMsg.body, 14);
            fix->time_pulse_known          = true;
            fix->time_pulse_qerr_ps        = get_int32_slBuffer(tpMsg.body, 8);
            fix->time_pulse_utc_base       = isBitSet_slBits(tpFlags, 0);
            fix->time_pulse_utc_available  = isBitSet_slBits(tpFlags, 1);
        }
        free(tpMsg.body);
    }
    else if (verbosity >= 2)
        printf("No time pulse information (TIM-TP) from the GPS: %s\n", getReturnMsg(tpResp));
    freeReturn(tpResp);

    return makeOkReturn();
}


// The words for the receiver's hardware codes (anything the receiver sends that is not listed is "undefined")...
extern const char* ubxAntennaStatusName(unsigned int status) {
    switch (status) {
        case 0: return "initializing";
        case 1: return "unknown";
        case 2: return "OK";
        case 3: return "short circuit";
        case 4: return "open circuit";
        default: return "undefined";
    }
}

extern const char* ubxAntennaPowerName(unsigned int power) {
    switch (power) {
        case 0: return "off";
        case 1: return "on";
        case 2: return "unknown";
        default: return "undefined";
    }
}

extern const char* ubxJammingStateName(unsigned int state) {
    switch (state) {
        case 0: return "unknown or monitoring off";
        case 1: return "OK";
        case 2: return "warning";
        case 3: return "critical";
        default: return "undefined";
    }
}


// Fills the ubxHardware structure at the given pointer from the receiver's UBX-MON-HW message (60 bytes on a u-blox 8;
// only the fields up to offset 46 are used).
#define MON_HW_BODY_SIZE 60
extern slReturn ubxGetHardware(int fdPort, int verbosity, ubxHardware* hw) {

    ubxMsg hwMsg;
    slReturn pollResp = pollUbx(fdPort, createUbxMsg(ut_MON_HW, create_slBuffer(0, LittleEndian)), MON_HW_MAX_MS, &hwMsg);
    if (isErrorReturn(pollResp)) return pollResp;
    freeReturn(pollResp);
    slReturn sizeResp = validateBodySize(&hwMsg, MON_HW_BODY_SIZE, "MON-HW");
    if (isErrorReturn(sizeResp)) return sizeResp;
    freeReturn(sizeResp);

    slBuffer *body = hwMsg.body;
    hw->noise_per_ms       = get_uint16_slBuffer(body, 16);
    hw->agc_count          = get_uint16_slBuffer(body, 18);
    hw->antenna_status     = get_uint8_slBuffer(body, 20);
    hw->antenna_power      = get_uint8_slBuffer(body, 21);
    hw->jamming_state      = (get_uint8_slBuffer(body, 22) >> 2) & 3;
    hw->jamming_indicator  = get_uint8_slBuffer(body, 45);
    free(hwMsg.body);

    return makeOkReturn();
}


// Returns a newly allocated, always NUL-terminated copy of the string that starts at the given offset within a
// message body of the given size.  The string is at most maxLen characters long and never extends past the end of the
// body, even if the device didn't NUL-terminate it (or sent a body that is too short to contain it at all, in which
// case the result is an empty string).
static char* copyBodyString(const char* body, size_t bodySize, size_t offset, size_t maxLen) {

    size_t avail = (offset < bodySize) ? (bodySize - offset) : 0;
    size_t limit = (avail < maxLen) ? avail : maxLen;
    size_t len = (limit > 0) ? strnlen(body + offset, limit) : 0;
    char* result = safeMalloc(len + 1);
    if (len > 0) memcpy(result, body + offset, len);
    result[len] = 0;
    return result;
}


// Returns the major protocol version in a receiver's MON-VER extensions ("PROTVER=18.00" gives 18), or -1 if there is none...
extern int ubxProtocolMajor(const ubxVersion* version) {
    if (version == NULL || version->extensions == NULL) return -1;
    for (char** ext = version->extensions; *ext != NULL; ext++) {
        const char* p = strstr(*ext, "PROTVER");
        if (p == NULL) continue;
        p += strlen("PROTVER");
        while (*p == '=' || *p == ' ') p++;
        if (*p < '0' || *p > '9') continue;
        return (int) strtol(p, NULL, 10);
    }
    return -1;
}

// Fills the ubxVersion structure at the given pointer with information about the GPS's version.
extern slReturn ubxGetVersion(int fdPort, int verbosity, ubxVersion* version) {

    ubxType type = { UBX_MON, UBX_MON_VER };
    slBuffer* body = create_slBuffer(0, LittleEndian);
    ubxMsg msg = createUbxMsg(type, body);
    ubxMsg versionMsg;
    slReturn result = pollUbx(fdPort, msg, MON_VER_MAX_MS, &versionMsg);
    if (isErrorReturn(result)) return result;
    freeReturn(result);

    // decode the message and print the results...
    char* buf = (char *) buffer_slBuffer(versionMsg.body);

    // the body comes from the device, so never trust it: software version is 30 bytes, hardware version 10 bytes,
    // and each extension 30 bytes, none of them guaranteed to be NUL-terminated or even present...
    size_t bodyLen = size_slBuffer(versionMsg.body);
    version->software = copyBodyString(buf, bodyLen, 0, 30);
    version->hardware = copyBodyString(buf, bodyLen, 30, 10);

    // calculate the number of extension entries we have...
    // (round up so the count matches the number of loop iterations below, and never go negative)...
    int bodySize = (int) bodyLen;
    int ne = (bodySize > 40) ? ((bodySize - 40) + 29) / 30 : 0;
    version->number_of_extensions = ne;

    // always allocate room for ne pointers PLUS the NULL terminator, even when ne is zero, so that callers that
    // walk the array until NULL never dereference a NULL array pointer...
    version->extensions = safeMalloc((size_t) (ne + 1) * sizeof(char*));
    char** ptr = version->extensions;
    for (int i = 0; i < ne; i++) {
        *ptr = copyBodyString(buf, bodyLen, 40 + 30 * (size_t) i, 30);
        ptr++;
    }
    *ptr = NULL;

    free(versionMsg.body);
    return makeOkReturn();
}


extern char* getSignalQuality(signalQuality qual) {
    switch (qual) {
        case signalNone: return "None";
        case signalAcquired: return "Acquired";
        case signalCodeCarrierLocked: return "Code/carrier locked";
        case signalCodeLocked: return "Code locked";
        case signalSearching: return "Searching";
        case signalUnusable: return "Unusable";
        default: return "Unknown";
    }
}


extern char* getSatelliteHealth(satelliteHealth health) {
    switch (health) {
        case healthUnknown: return "Unknown";
        case healthOk: return "Ok";
        case healthBad: return "Bad";
        default: return "Unknown";
    }
}


extern char* getOrbitSource(orbitSource source) {
    switch (source) {
        case osNone: return "None";
        case osAlmanac: return "Almanac";
        case osAssistNowAutonomous: return "AssistNow auto";
        case osAssistNowOffline: return "AssistNow off";
        case osEphemeris: return "Ephemeris";
        case osOther: return "Other";
        default: return "Unknown";
    }
}


// Fills the ubxSatellites structure at the given pointer with information about the GPS satellites.
extern slReturn ubxGetSatellites(int fdPort, int verbosity, ubxSatellites* satellites) {

    ubxType type = { UBX_NAV, UBX_NAV_SAT };
    slBuffer* body = create_slBuffer(0, LittleEndian);
    ubxMsg msg = createUbxMsg(type, body);
    ubxMsg satMsg;
    slReturn nsResp = pollUbx(fdPort, msg, NAV_SAT_MAX_MS, &satMsg);
    if (isErrorReturn(nsResp)) return nsResp;
    freeReturn(nsResp);

    // now decode our message, starting with the number of satellites...  The body comes from the device, so never
    // trust its satellite count further than the body can actually hold (8 header bytes, then 12 per satellite)...
    void* b = satMsg.body;
    ubxSatellites* ss = satellites;
    size_t bodySize = size_slBuffer(satMsg.body);
    if (bodySize < 8) {
        free(satMsg.body);
        return makeErrorFmtMsgReturn(ERR_ROOT, "unexpected NAV-SAT message body size: %zu bytes", bodySize);
    }
    ss->numberOfSatellites = get_uint8_slBuffer(b, 5);
    int maxSatellites = (int) ((bodySize - 8) / 12);
    if (ss->numberOfSatellites > maxSatellites)
        ss->numberOfSatellites = maxSatellites;

    // make a place to store our results...
    ss->satellites = safeMalloc(ss->numberOfSatellites * sizeof(ubxSatellite));

    // now examine each of our satellites...
    for (int i = 0; i < ss->numberOfSatellites; i++) {
        ubxSatellite* s = ss->satellites + i;
        size_t o = (unsigned) (8 + 12 * i);

        s->gnssID               = get_uint8_slBuffer(b, o + 0);
        s->satelliteID          = get_uint8_slBuffer(b, o + 1);
        s->cno                  = get_uint8_slBuffer(b, o + 2);
        s->elevation            = get_int8_slBuffer(b, o + 3);
        s->azimuth              = get_int16_slBuffer(b, o + 4);
        s->pseudoRangeResidualM = get_int16_slBuffer(b, o + 6) * 0.1;

        uint32_t flags       = get_uint32_slBuffer(b, o + 8);
        s->signalQuality     = (signalQuality) min_i((int) getBitField_slBits(flags, 0x07), 5);
        s->used              = isBitSet_slBits(flags, 3);
        s->health            = (satelliteHealth) getBitField_slBits(flags, 0x30);
        s->diffCorr          = isBitSet_slBits(flags, 6);
        s->smoothed          = isBitSet_slBits(flags, 7);
        s->orbitSource       = (orbitSource) min_i((int) getBitField_slBits(flags, 0x700), 5);
        s->haveEphemeris     = isBitSet_slBits(flags, 11);
        s->haveAlmanac       = isBitSet_slBits(flags, 12);
        s->haveAssistNowOff  = isBitSet_slBits(flags, 13);
        s->haveAssistNowAuto = isBitSet_slBits(flags, 14);
        s->sbasCorrUsed      = isBitSet_slBits(flags, 16);
        s->rtcmCorrUsed      = isBitSet_slBits(flags, 17);
        s->prCorrUsed        = isBitSet_slBits(flags, 20);
        s->crCorrUsed        = isBitSet_slBits(flags, 21);
        s->doCorrUsed        = isBitSet_slBits(flags, 22);
    }

    free(satMsg.body);
    return makeOkReturn();
}


extern char* getGnssName(gnssID id) {
    switch (id) {
        case GPS:     return "GPS";
        case SBAS:    return "SBAS";
        case Galileo: return "Galileo";
        case BeiDou:  return "BeiDou";
        case IMES:    return "IMES";
        case QZSS:    return "QZSS";
        case GLONASS: return "GLONASS";
        default:      return "unknown";
    }
}


extern char* getDynamicModelName(dynModel model) {
    switch (model) {
        case Portable:   return "Portable";
        case Stationary: return "Stationary";
        case Pedestrian: return "Pedestrian";
        case Automotive: return "Automotive";
        case Sea:        return "Sea";
        case Air1G:      return "Air (less than 1G acceleration)";
        case Air2G:      return "Air (less than 2G acceleration)";
        case Air4G:      return "Air (less than 4G acceleration)";
        case Watch:      return "Watch";
        case Bike:       return "Bike";
        default:         return "unknown";
    }
}


extern char* getFixModeName(fixMode mode) {
    switch (mode) {
        case Only2D:   return "2D only";
        case Only3D:   return "3D only";
        case Auto2D3D: return "Auto 2D/3D";
        default:       return "unknown";
    }
}


extern char* getUTCTypeName(utcType utc) {
    switch ((int) utc) {                   // (int: some values are not in the utcType enum)
        case AutoUTC:     return "Auto";
        case USNO_UTC:    return "USNO";
        case GLONASS_UTC: return "GLONASS";
        case BeiDou_UTC:  return "BeiDou";
        case EU_UTC:      return "EU";
        case NPLI_UTC:    return "NPLI";
        case NICT_UTC:    return "NICT";
        default:          return "unknown";
    }
}


extern char* getFixTimeRefName(fixTimeRefType type) {
    switch (type) {
        case fixUTC:     return "UTC";
        case fixGPS:     return "GPS";
        case fixGLONASS: return "GLONASS";
        case fixBeiDou:  return "BeiDou";
        case fixGalileo: return "Galileo";
        default:         return "unknown";
    }
}


extern char* getPowerModeName(powerModeType type) {
    switch (type) {
        case pmFull:          return "Full";
        case pmBalanced:      return "Balanced";
        case pmInterval:      return "Interval";
        case pmAggressive1Hz: return "Aggressive (1 Hz)";
        case pmAggressive2Hz: return "Aggressive (2 Hz)";
        case pmAggressive4Hz: return "Aggressive (4 Hz)";
        case pmInvalid:       return "Invalid";
        default:              return "unknown";
    }
}


// Fills the ubxVersion structure at the given pointer with information about the GPS's version.  Returns the
// appropriate reportResponse value.
extern char* getTimeGridTypeName(timegridType type) {
    switch (type) {
        case tgUTC: return "UTC";
        case tgGPS: return "GPS";
        case tgGLONASS: return "GLONASS";
        case tgBeiDou: return "BeiDou";
        case tgGalileo: return "Galileo";
        default: return "unknown";
    }
}

// Returns the current state of NMEA data on the GPS's UART.  If the return value is ok, the result is stored
// as a bool in the information field.
static slReturn isNmeaOn(int fdPort) {

    // poll for the current configuration...
    ubxMsg poll = createUbxMsg(ut_CFG_PRT, init_slBuffer(LittleEndian, 1 /* UBX_CFG_PRT_UART_ID */));
    ubxMsg current;
    slReturn resp = pollUbx(fdPort, poll, CFG_PRT_MAX_MS, &current);
    if (isErrorReturn(resp)) return resp;
    freeReturn(resp);

    // The body comes from the device, so never trust it: the UART flags are bytes 14 and 15, and a reply too short to
    // hold them would otherwise read as "NMEA off", reporting a configuration the receiver never sent...
    slReturn sizeResp = validateBodySize(&current, 16, "CFG-PRT");
    if (isErrorReturn(sizeResp)) return sizeResp;
    freeReturn(sizeResp);

    bool state =  isBitSet_slBits(get_uint16_slBuffer(current.body, 14), 1);
    free(current.body);
    return makeOkInfoReturn(bool2info(state));
}

// Returns an Ok if the given message body is at least the given size, so that a short or corrupt reply from the
// device is reported rather than silently decoded into a zeroed configuration.  On failure the body is freed,
// since there is nothing left for the caller to do with it.
static slReturn validateBodySize(ubxMsg* msg, size_t minSize, const char* name) {

    if (size_slBuffer(msg->body) >= minSize) return makeOkReturn();

    size_t actualSize = size_slBuffer(msg->body);
    free(msg->body);
    msg->body = NULL;
    return makeErrorFmtMsgReturn(ERR_ROOT, "unexpected %s message body size: %zu bytes", name, actualSize);
}


// Does the work of ubxGetConfig().  It can fail after it has allocated config->gnss, which is why ubxGetConfig() wraps it.
static slReturn getConfigFromGps(int fdPort, int verbosity, ubxConfig* config) {

    // get the antenna configuration...
    ubxType antType = { UBX_CFG, UBX_CFG_ANT };
    slBuffer* body = create_slBuffer(0, LittleEndian);
    ubxMsg msg = createUbxMsg(antType, body);
    ubxMsg antMsg;
    slReturn antResp = pollUbx(fdPort, msg, CFG_ANT_MAX_MS, &antMsg);
    if (isErrorReturn(antResp))
        return makeErrorMsgReturn(ERR_CAUSE(antResp), "problem getting antenna information from GPS");
    freeReturn(antResp);
    slReturn antSize = validateBodySize(&antMsg, 4, "CFG-ANT");
    if (isErrorReturn(antSize)) return antSize;
    freeReturn(antSize);
    uint16_t antMask = get_uint16_slBuffer(antMsg.body, 0);
    free(antMsg.body);
    config->antPwr          = isBitSet_slBits(antMask, 0);
    config->antShrtDet      = isBitSet_slBits(antMask, 1);
    config->antOpenDet      = isBitSet_slBits(antMask, 2);
    config->antPwrDwnOnShrt = isBitSet_slBits(antMask, 3);
    config->antAutoRec      = isBitSet_slBits(antMask, 4);

    // get the GNSS configuration...
    ubxType gnssType = { UBX_CFG, UBX_CFG_GNSS };
    body = create_slBuffer(0, LittleEndian);
    msg = createUbxMsg(gnssType, body);
    ubxMsg gnssMsg;
    slReturn gnssResp = pollUbx(fdPort, msg, CFG_GNSS_MAX_MS, &gnssMsg);
    if (isErrorReturn(gnssResp))
        return makeErrorMsgReturn(ERR_CAUSE(gnssResp), "problem getting GNSS information from GPS");
    freeReturn(gnssResp);
    slReturn gnssSize = validateBodySize(&gnssMsg, 12, "CFG-GNSS");
    if (isErrorReturn(gnssSize)) return gnssSize;
    freeReturn(gnssSize);
    config->trkChnnls = get_uint8_slBuffer(gnssMsg.body, 1);
    config->gnssRecs = get_uint8_slBuffer(gnssMsg.body, 3);  // number of configuration blocks...

    // the body comes from the device, so never trust its record count further than the body can actually hold
    // (4 header bytes, then 8 per block), and a body that claims no blocks at all can't describe a configuration...
    int maxGnssRecs = (int) ((size_slBuffer(gnssMsg.body) - 4) / 8);
    if (config->gnssRecs > maxGnssRecs) config->gnssRecs = maxGnssRecs;
    if (config->gnssRecs <= 0) {
        free(gnssMsg.body);
        return makeErrorMsgReturn(ERR_ROOT, "CFG-GNSS message reports no configuration blocks");
    }
    config->gnss = safeMalloc(sizeof(ubxGNSSConfig) * config->gnssRecs);
    for (int i = 0; i < config->gnssRecs; i++) {
        config->gnss[i].id        = (gnssID) get_uint8_slBuffer(gnssMsg.body,  4 + 8 * (size_t)i);
        config->gnss[i].minChnnls =          get_uint8_slBuffer(gnssMsg.body,  5 + 8 * (size_t)i);
        config->gnss[i].maxChnnls =          get_uint8_slBuffer(gnssMsg.body,  6 + 8 * (size_t)i);
        config->gnss[i].enabled   = (bool)  (get_uint8_slBuffer(gnssMsg.body,  8 + 8 * (size_t)i) & 0x01);
        config->gnss[i].sigConfig =          get_uint8_slBuffer(gnssMsg.body, 10 + 8 * (size_t)i);
    }
    free(gnssMsg.body);

    // get the navigation engine configuration...
    ubxType nav5Type = { UBX_CFG, UBX_CFG_NAV5 };
    body = create_slBuffer(0, LittleEndian);
    msg = createUbxMsg(nav5Type, body);
    ubxMsg nav5Msg;
    slReturn nav5Resp = pollUbx(fdPort, msg, CFG_NAV5_MAX_MS, &nav5Msg);
    if (isErrorReturn(nav5Resp))
        return makeErrorMsgReturn(ERR_CAUSE(nav5Resp), "problem getting navigation engine information from GPS");
    freeReturn(nav5Resp);
    slReturn nav5Size = validateBodySize(&nav5Msg, 36, "CFG-NAV5");
    if (isErrorReturn(nav5Size)) return nav5Size;
    freeReturn(nav5Size);
    config->model               = (dynModel) get_uint8_slBuffer(nav5Msg.body,  2);
    config->mode                = (fixMode)  get_uint8_slBuffer(nav5Msg.body,  3);
    config->fixedAltM           = 0.01 *     get_int32_slBuffer(nav5Msg.body,  4);
    config->fixedAltVarM2       = 0.0001 *   get_uint32_slBuffer(nav5Msg.body,  8);
    config->minElevDeg          =            get_int8_slBuffer(nav5Msg.body, 12);
    config->pDoP                = 0.1 *      get_uint16_slBuffer(nav5Msg.body, 14);
    config->tDoP                = 0.1 *      get_uint16_slBuffer(nav5Msg.body, 16);
    config->pAccM               =            get_uint16_slBuffer(nav5Msg.body, 18);
    config->tAccM               =            get_uint16_slBuffer(nav5Msg.body, 20);
    config->staticHoldThreshCmS =            get_uint8_slBuffer(nav5Msg.body, 22);
    config->dgnssTimeoutS       =            get_uint8_slBuffer(nav5Msg.body, 23);
    config->cnoThreshNumSVs     =            get_uint8_slBuffer(nav5Msg.body, 24);
    config->cnoThreshDbHz       =            get_uint8_slBuffer(nav5Msg.body, 25);
    config->staticHoldMaxDistM  =            get_uint16_slBuffer(nav5Msg.body, 28);
    config->utcStandard         = (utcType)  get_uint8_slBuffer(nav5Msg.body, 30);
    free(nav5Msg.body);

    // the minimum satellite C/No (CFG-NAVX5) is an extra: if the GPS does not give it, it is left out, not an error...
    ubxMsg navx5Msg;
    slReturn navx5Resp = pollNavx5(fdPort, &navx5Msg);
    if (isErrorReturn(navx5Resp)) {
        config->minCnoDbHz = -1;
    }
    else {
        config->minCnoDbHz = get_uint8_slBuffer(navx5Msg.body, 12);
        free(navx5Msg.body);
    }
    freeReturn(navx5Resp);

    // get the time pulse configuration...
    ubxType tp5Type = { UBX_CFG, UBX_CFG_TP5 };
    body = create_slBuffer(1, LittleEndian);
    *buffer_slBuffer(body) = 0;  // we only look at time pulse zero...
    msg = createUbxMsg(tp5Type, body);
    ubxMsg tp5Msg;
    slReturn tp5Resp = pollUbx(fdPort, msg, CFG_TP5_MAX_MS, &tp5Msg);
    if (isErrorReturn(tp5Resp))
        return makeErrorMsgReturn(ERR_CAUSE(tp5Resp), "problem getting time pulse information from GPS");
    freeReturn(tp5Resp);
    slReturn tp5Size = validateBodySize(&tp5Msg, 32, "CFG-TP5");
    if (isErrorReturn(tp5Size)) return tp5Size;
    freeReturn(tp5Size);
    config->antCableDelayNs   = get_int16_slBuffer(tp5Msg.body,  4);
    config->rfGroupDelayNs    = get_int16_slBuffer(tp5Msg.body,  6);
    config->freqPeriod        = get_uint32_slBuffer(tp5Msg.body,  8);
    config->freqPeriodLock    = get_uint32_slBuffer(tp5Msg.body, 12);
    config->pulseLenRatio     = get_uint32_slBuffer(tp5Msg.body, 16);
    config->pulseLenRatioLock = get_uint32_slBuffer(tp5Msg.body, 20);
    config->userConfigDelay   = get_int32_slBuffer(tp5Msg.body, 24);
    uint32_t flags            = get_uint32_slBuffer(tp5Msg.body, 28);
    config->timePulse0Enabled = isBitSet_slBits(flags, 0);
    config->lockGpsFreq      = isBitSet_slBits(flags, 1);
    config->lockedOtherSet    = isBitSet_slBits(flags, 2);
    config->isFreq            = isBitSet_slBits(flags, 3);
    config->isLength          = isBitSet_slBits(flags, 4);
    config->alignToTow        = isBitSet_slBits(flags, 5);
    config->polarity          = isBitSet_slBits(flags, 6);
    config->gridUtcTnss       = (timegridType) getBitField_slBits(flags, 0x000000780);
    free(tp5Msg.body);

    // get the fix rate configuration...
    ubxType rateType = { UBX_CFG, UBX_CFG_RATE };
    body = create_slBuffer(0, LittleEndian);
    msg = createUbxMsg(rateType, body);
    ubxMsg rateMsg;
    slReturn rateResp = pollUbx(fdPort, msg, CFG_RATE_MAX_MS, &rateMsg);
    if (isErrorReturn(rateResp))
        return makeErrorMsgReturn(ERR_CAUSE(rateResp), "problem getting fix rate information from GPS");
    freeReturn(rateResp);
    slReturn rateSize = validateBodySize(&rateMsg, 6, "CFG-RATE");
    if (isErrorReturn(rateSize)) return rateSize;
    freeReturn(rateSize);
    config->measRateMs =                  get_uint16_slBuffer(rateMsg.body, 0);
    config->navRate    =                  get_uint16_slBuffer(rateMsg.body, 2);
    config->timeRef    = (fixTimeRefType) get_uint16_slBuffer(rateMsg.body, 4);
    free(rateMsg.body);

    // get the power mode configuration...
    ubxType pmsType = { UBX_CFG, UBX_CFG_PMS };
    body = create_slBuffer(0, LittleEndian);
    msg = createUbxMsg(pmsType, body);
    ubxMsg pmsMsg;
    slReturn pmsResp = pollUbx(fdPort, msg, CFG_PMS_MAX_MS, &pmsMsg);
    if (isErrorReturn(pmsResp))
        return makeErrorMsgReturn(ERR_CAUSE(pmsResp), "problem getting power mode information from GPS");
    freeReturn(pmsResp);
    slReturn pmsSize = validateBodySize(&pmsMsg, 8, "CFG-PMS");
    if (isErrorReturn(pmsSize)) return pmsSize;
    freeReturn(pmsSize);
    config->powerSetup        = (powerModeType) get_uint8_slBuffer(pmsMsg.body, 1);
    config->powerIntervalSecs =                 get_uint16_slBuffer(pmsMsg.body, 2);
    config->powerOnTimeSecs   =                 get_uint16_slBuffer(pmsMsg.body, 4);
    free(pmsMsg.body);

    // get the NMEA configuration...
    // is NMEA enabled?
    slReturn cn = isNmeaOn(fdPort);
    if (isErrorReturn(cn)) return cn;
    config->nmeaEnabled = getReturnInfoBool(cn);
    freeReturn(cn);

    // get NMEA Version
    ubxType nmeaType = { UBX_CFG, UBX_CFG_NMEA };
    body = create_slBuffer(0, LittleEndian);
    msg = createUbxMsg(nmeaType, body);
    ubxMsg nmeaMsg;
    slReturn nmeaResp = pollUbx(fdPort, msg, CFG_NMEA_MAX_MS, &nmeaMsg);
    if (isErrorReturn(nmeaResp))
        return makeErrorMsgReturn(ERR_CAUSE(nmeaResp), "problem getting NMEA Version information from GPS");
    freeReturn(nmeaResp);
    slReturn nmeaSize = validateBodySize(&nmeaMsg, 12, "CFG-NMEA");
    if (isErrorReturn(nmeaSize)) return nmeaSize;
    freeReturn(nmeaSize);
    config->nmeaVersion        = get_uint8_slBuffer(nmeaMsg.body, 1);
    free(nmeaMsg.body);

    // Get NMEA sentence config
    cn = isNMEAmsgEnabled(fdPort, verbosity, GGA);
    if (isErrorReturn(cn)) return cn;
    config->GGA = getReturnInfoBool(cn);
    freeReturn(cn);
    cn = isNMEAmsgEnabled(fdPort, verbosity, GLL);
    if (isErrorReturn(cn)) return cn;
    config->GLL = getReturnInfoBool(cn);
    freeReturn(cn);
    cn = isNMEAmsgEnabled(fdPort, verbosity, GSA);
    if (isErrorReturn(cn)) return cn;
    config->GSA = getReturnInfoBool(cn);
    freeReturn(cn);
    cn = isNMEAmsgEnabled(fdPort, verbosity, GSV);
    if (isErrorReturn(cn)) return cn;
    config->GSV = getReturnInfoBool(cn);
    freeReturn(cn);
    cn = isNMEAmsgEnabled(fdPort, verbosity, RMC);
    if (isErrorReturn(cn)) return cn;
    config->RMC = getReturnInfoBool(cn);
    freeReturn(cn);
    cn = isNMEAmsgEnabled(fdPort, verbosity, VTG);
    if (isErrorReturn(cn)) return cn;
    config->VTG = getReturnInfoBool(cn);
    freeReturn(cn);
    cn = isNMEAmsgEnabled(fdPort, verbosity, GRS);
    if (isErrorReturn(cn)) return cn;
    config->GRS = getReturnInfoBool(cn);
    freeReturn(cn);
    cn = isNMEAmsgEnabled(fdPort, verbosity, GST);
    if (isErrorReturn(cn)) return cn;
    config->GST = getReturnInfoBool(cn);
    freeReturn(cn);
    cn = isNMEAmsgEnabled(fdPort, verbosity, ZDA);
    if (isErrorReturn(cn)) return cn;
    config->ZDA = getReturnInfoBool(cn);
    freeReturn(cn);

    return makeOkReturn();
}


// Fills the ubxConfig structure at the given pointer with information about the GPS's configuration.  The structure
// should be zeroed first.  On success, config->gnss (config->gnssRecs entries) is allocated and the caller must free()
// it.  On failure, anything allocated so far has been freed, config->gnss is NULL and config->gnssRecs is 0, so a caller
// that frees it anyway is harmless.
extern slReturn ubxGetConfig(int fdPort, int verbosity, ubxConfig* config) {

    slReturn result = getConfigFromGps(fdPort, verbosity, config);
    if (isErrorReturn(result)) {
        free(config->gnss);
        config->gnss = NULL;
        config->gnssRecs = 0;
    }
    return result;
}


// Returns Ok with additional information true if synchronized, false if timed out.  Note that this function
// should be called prior to any series of UBX operations to ensure the UART receiver is synced to the data stream.
extern slReturn ubxSynchronizer(int fdPort, int maxTimeMs, int verbosity) {

    long long start = currentTimeMs();

    // flush any junk we might have in the receiver buffer...
    slReturn frResp = flushRx(fdPort);
    if (isErrorReturn(frResp))
        return makeErrorMsgReturn(ERR_CAUSE(frResp), "could not flush receiver prior to synchronization");

    // pollUbx() allows for output queued ahead of the reply (see lineBacklogMs()), so a poll can take that much longer
    // than MON_VER_SYNC_MAX_MS; make sure the overall limit allows for at least two of them...
    long long pollMs = MON_VER_SYNC_MAX_MS + lineBacklogMs(fdPort);
    if (pollMs > INT_MAX / 2) pollMs = INT_MAX / 2;
    if (maxTimeMs < 2 * pollMs) maxTimeMs = (int) (2 * pollMs);

    // poll until either we appear to be synchronized or there isn't time for another whole poll.  Starting a poll
    // that can't finish only sends more bytes: at the wrong baud rate each one is a burst of frame errors in the
    // receiver, and a u-blox disables its UART receiver after more than 100 of them ("UART RX was disabled")...
    while (currentTimeMs() + pollMs <= start + maxTimeMs) {

        // send the request message and wait for the response...
        ubxType type = {UBX_MON, UBX_MON_VER};
        slBuffer *body = create_slBuffer(0, LittleEndian);
        ubxMsg msg = createUbxMsg(type, body);
        ubxMsg ans;
        slReturn result = pollUbx(fdPort, msg, MON_VER_SYNC_MAX_MS, &ans);
        if (isOkReturn(result)) {
            free(ans.body);
            return makeOkInfoReturn(bool2info(true));
        }
        freeReturn(result);
    }
    return makeOkInfoReturn(bool2info(false));
}


// A single-poll version of ubxSynchronizer(), for testing whether the receiver answers at an expected baud rate.
// ubxSynchronizer() always sends at least two polls; this sends one, so that a wrong guess costs the receiver only
// the few frame errors of one short message (a u-blox switches its UART receiver off after more than 100 of them)
// and costs us one poll timeout.  The time argument is ignored; it is there so that this can be used as a
// baudRateSynchronizer.  Returns Ok with additional information true if the receiver answered, false if not.
extern slReturn ubxProbe(int fdPort, int maxTimeMs, int verbosity) {
    (void) maxTimeMs;
    (void) verbosity;

    slReturn frResp = flushRx(fdPort);
    if (isErrorReturn(frResp))
        return makeErrorMsgReturn(ERR_CAUSE(frResp), "could not flush receiver prior to probing");
    freeReturn(frResp);

    ubxType type = {UBX_MON, UBX_MON_VER};
    ubxMsg msg = createUbxMsg(type, create_slBuffer(0, LittleEndian));
    ubxMsg ans;
    slReturn result = pollUbx(fdPort, msg, MON_VER_SYNC_MAX_MS, &ans);
    if (isOkReturn(result)) {
        free(ans.body);
        return makeOkInfoReturn(bool2info(true));
    }
    freeReturn(result);
    return makeOkInfoReturn(bool2info(false));
}


extern slReturn ubxSaveConfig(int fdPort, int verbosity) {

    // construct the save configuration message...
    slBuffer* saveMsgBody = create_slBuffer(13, LittleEndian);
    put_uint32_slBuffer(saveMsgBody,  0, 0x0000);  // clear mask all off...
    put_uint32_slBuffer(saveMsgBody,  4, 0x041B);  // save mask: ioPort, msgConf, navConf, rxmConf, antConf all on...
    put_uint32_slBuffer(saveMsgBody,  8, 0x0000);  // load mask all off...
    put_uint8_slBuffer(saveMsgBody, 12, 0x17);     // BBR|flash|EEPROM|SPI flash
    ubxMsg saveMsg = createUbxMsg(ut_CFG_CFG, saveMsgBody);

    // now send it, and wait for our ack...
    slReturn submResp = sendUbxAckedMsg(fdPort, saveMsg);
    free(saveMsgBody);
    if (isErrorReturn(submResp))
        return makeErrorMsgReturn(ERR_CAUSE(submResp), "failed to save GPS configuration");
    freeReturn(submResp);

    if (verbosity >= 1) printf("Saved GPS configuration\n");
    return makeOkReturn();
}


// Asks the receiver whether NMEA is among its UART's output protocols.
extern slReturn ubxGetNMEAData(int fdPort, bool* nmeaOn) {
    slReturn cn = isNmeaOn(fdPort);
    if (isErrorReturn(cn)) return cn;
    *nmeaOn = getReturnInfoBool(cn);
    freeReturn(cn);
    return makeOkReturn();
}


// Configures whether the GPS transmits NMEA periodically on the UART.  Returns success or failure.
extern slReturn ubxSetNMEAData(int fdPort, int verbosity, bool nmeaOn) {

    char* onoff = nmeaOn ? "on" : "off";

    // first we poll for the current configuration...
    if (verbosity >= 3) printf("Querying to see if GPS UART already has NMEA data turned %s...\n", onoff);
    slReturn cn = isNmeaOn(fdPort);
    if (isErrorReturn(cn)) return cn;

    // extract our state information...
    bool currentState = getReturnInfoBool(cn);
    freeReturn(cn);

    // if we're already in the state we want, just leave...
    if (currentState == nmeaOn) {
        if (verbosity >= 3) printf("GPS UART already has NMEA data turned %s...\n", onoff);
        return makeOkReturn();
    }

    // change the configuration to the way we want it, starting with polling it again...
    if (verbosity >= 3) printf("Polling GPS UART configuration...\n");
    ubxMsg poll = createUbxMsg(ut_CFG_PRT, init_slBuffer(LittleEndian, 1));  // UART is index 1; defines won't work here...
    ubxMsg current;
    slReturn resp = pollUbx(fdPort, poll, CFG_PRT_MAX_MS, &current);
    if (isErrorReturn(resp)) return resp;
    freeReturn(resp);

    // The body comes from the device and goes straight back to it, so it must be complete: the UART flags are bytes
    // 14 and 15, and a short body would otherwise be sent back as a truncated (and so rejected) configuration...
    slReturn sizeResp = validateBodySize(&current, 20, "CFG-PRT");
    if (isErrorReturn(sizeResp)) return sizeResp;
    freeReturn(sizeResp);

    // now change the bit we need to diddle...
    slBuffer *bdy = current.body;
    put_uint16_slBuffer(bdy, 14, (uint16_t) setBit_slBits(get_uint16_slBuffer(bdy, 14), 1, nmeaOn));

    // send out the message to actually make the change...
    if (verbosity >= 3) printf("Sending new configuration to GPS with NMEA data turned %s for the UART...\n", onoff);
    slReturn ackResp = sendUbxAckedMsg(fdPort, createUbxMsg(ut_CFG_PRT, bdy));
    free(bdy);
    if (isOkReturn(ackResp)) {
        freeReturn(ackResp);
        if (verbosity >= 1) printf("Successfully set new configuration to turn NMEA data %s for GPS UART...\n", onoff);
        return makeOkReturn();
    }
    else {
        if (verbosity >= 1) fprintf(stderr, "Failed to change GPS UART configuration to turn NMEA data %s...\n", onoff);
        return makeErrorFmtMsgReturn(ERR_CAUSE(ackResp), "failed to change GPS UART configuration to turn NMEA data %s: %s", onoff, getReturnMsg(ackResp));
    }
}


// Polls the receiver's UART configuration and returns the baud rate it reports.  The host port must already be at
// the rate the receiver is actually using, or there will be no valid answer.
static slReturn pollUartBaudRate(int fdPort, unsigned int* baudRate) {

    ubxMsg pollMsg = createUbxMsg(ut_CFG_PRT, init_slBuffer(LittleEndian, 1 /* UBX_CFG_PRT_UART_ID */));
    ubxMsg current;
    slReturn pollAns = pollUbx(fdPort, pollMsg, CFG_PRT_MAX_MS, &current);
    if (isErrorReturn(pollAns)) return pollAns;
    freeReturn(pollAns);

    slReturn sizeResp = validateBodySize(&current, 20, "CFG-PRT");
    if (isErrorReturn(sizeResp)) return sizeResp;
    freeReturn(sizeResp);

    *baudRate = get_uint32_slBuffer(current.body, 8);
    free(current.body);
    return makeOkReturn();
}


// Asks the receiver which baud rate it reports for its UART (see pollUartBaudRate).  Used to confirm an autobaud
// result: if something else is answering on the port, the rate we found may not be the receiver's.
slReturn ubxGetUartBaudRate(int fdPort, unsigned int* baudRate) {
    return pollUartBaudRate(fdPort, baudRate);
}


// Sends the receiver its UART configuration with the new baud rate, then moves the host to that rate.  The ACK is
// only swallowed, never trusted: the receiver sends it at the old rate, so switching the host first can lose it,
// and the ACK for an earlier CFG-PRT poll names the same message type, so it cannot be told apart from this one.
static slReturn sendUartBaudRate(int fdPort, unsigned int newBaudRate) {

    // poll for the current configuration, so that we change the baud rate and leave everything else alone...
    ubxMsg current;
    ubxMsg pollMsg = createUbxMsg(ut_CFG_PRT, init_slBuffer(LittleEndian, 1 /* UBX_CFG_PRT_UART_ID */));
    slReturn pollAns = pollUbx(fdPort, pollMsg, CFG_PRT_MAX_MS, &current);
    if (isErrorReturn(pollAns))
        return makeErrorMsgReturn(ERR_CAUSE(pollAns), "Problem polling for current configuration before changing baud rate");
    freeReturn(pollAns);

    // this body goes straight back to the receiver, so it must be complete: the baud rate is bytes 8 to 11, and a short
    // body would otherwise be sent back unchanged, and reported as a failed change...
    slReturn sizeResp = validateBodySize(&current, 20, "CFG-PRT");
    if (isErrorReturn(sizeResp)) return sizeResp;
    freeReturn(sizeResp);

    // update the baud rate in the configuration and send it back to the receiver...
    put_uint32_slBuffer(current.body, 8, newBaudRate);
    slReturn sendResp = sendUbxMsg(fdPort, createUbxMsg(ut_CFG_PRT, current.body));
    free(current.body);
    if (isErrorReturn(sendResp))
        return makeErrorMsgReturn(ERR_CAUSE(sendResp), "Problem sending message to change baud rate");
    freeReturn(sendResp);

    // change our host's baud rate to the new one, then give the ACK a moment to show up (best effort).  It proves
    // nothing, and it is easily lost: the receiver may send it before the change, in which case the flush in
    // setTermOptionsBaud() throws it away, or at the old rate, in which case the host reads garbage.  So wait a short
    // time rather than the full ACK wait - the change itself is confirmed by asking the receiver what rate it is
    // really using, which is what the caller does next...
    slReturn stoResp = setTermOptionsBaud(fdPort, (int) newBaudRate);
    if (isErrorReturn(stoResp))
        return makeErrorMsgReturn(ERR_CAUSE(stoResp), "Problem changing the host baud rate");
    freeReturn(stoResp);

    slReturn ackResp = ubxAckWait(fdPort, ut_CFG_PRT, POLL_ACK_DRAIN_MS);
    freeReturn(ackResp);

    return makeOkReturn();
}


// Changes both the receiver's UART baud rate and the host's, and proves that it worked.  An ACK proves nothing on
// its own: the receiver may acknowledge a command it has not applied, and that ACK is easily lost when the host
// switches rate.  So the new rate is confirmed by asking the receiver what it is actually using, and a missing
// answer is asked for again before it is believed, because the receiver can be briefly deaf at the new rate.  Only
// if it still won't confirm is the host put back where the receiver is and the change sent once more.  If that fails
// too, the receiver is asked which rate it actually answers on, and the host is left there, so that the port is still
// usable.
extern slReturn ubxChangeBaudRate(int fdPort, unsigned int newBaudRate, int verbosity) {

    // find out where we are now, both to report it and so that the host can be put back there if the change fails...
    unsigned int oldBaudRate = 0;
    slReturn oldResp = pollUartBaudRate(fdPort, &oldBaudRate);
    if (isErrorReturn(oldResp))
        return makeErrorMsgReturn(ERR_CAUSE(oldResp), "Problem polling for current configuration before changing baud rate");
    freeReturn(oldResp);

    if (verbosity >= 3) printf("GPS UART is currently at %u baud...\n", oldBaudRate);

    // if it is already at the rate we want, there is nothing to send.  Rewriting the same configuration would only
    // cost a write and an ACK wait - and if that write went unanswered, it would report a change that was never
    // needed as a failure...
    if (oldBaudRate == newBaudRate) {
        if (verbosity >= 1) printf("GPS UART is already at %u baud...\n", newBaudRate);
        return makeOkReturn();
    }

    for (int attempt = 0; attempt < 2; attempt++) {

        // send the new configuration and move the host to the new rate...
        slReturn changeResp = sendUartBaudRate(fdPort, newBaudRate);
        if (isErrorReturn(changeResp))
            return makeErrorMsgReturn(ERR_CAUSE(changeResp), "Problem changing the baud rate");
        freeReturn(changeResp);

        // Ask the receiver what rate it is actually using now, and believe only that.  The first exchange at the new
        // rate can be lost, so ask twice before concluding that the change didn't take...
        bool verified = false;
        for (int ask = 0; (ask < 2) && !verified; ask++) {

            unsigned int actualBaudRate = 0;
            slReturn verifyResp = pollUartBaudRate(fdPort, &actualBaudRate);
            verified = isOkReturn(verifyResp) && (actualBaudRate == newBaudRate);
            freeReturn(verifyResp);

            if (!verified && (ask == 0) && (verbosity >= 2))
                printf("No confirmation at %u baud, asking again...\n", newBaudRate);
        }

        if (verified) {
            if (verbosity >= 1) printf("Successfully changed baud rate to %u...\n", newBaudRate);
            return makeOkReturn();
        }

        // The change didn't take, or the replies were lost after it did.  Put the host back at the old rate for the
        // retry; whether that is really where the receiver is gets settled below, once the retry has had its chance...
        if (verbosity >= 2)
            printf("GPS did not answer at %u baud, %s...\n", newBaudRate, (attempt == 0) ? "retrying" : "giving up");
        slReturn backResp = setTermOptionsBaud(fdPort, (int) oldBaudRate);
        if (isErrorReturn(backResp))
            return makeErrorMsgReturn(ERR_CAUSE(backResp), "Problem restoring the host baud rate after a failed change");
        freeReturn(backResp);
    }

    // Neither attempt could confirm the new rate, but that does not mean the receiver is still at the old one: it may
    // have taken the change and lost the replies.  The host is at the old rate now (each failed attempt put it back),
    // so ask there first, and if that gets no answer, ask at the new rate: that keeps the host at a rate the receiver
    // still answers on whenever there is one...
    slReturn backResp = setTermOptionsBaud(fdPort, (int) oldBaudRate);
    if (isErrorReturn(backResp))
        return makeErrorMsgReturn(ERR_CAUSE(backResp), "Problem restoring the host baud rate after a failed change");
    freeReturn(backResp);

    unsigned int probedBaudRate = 0;
    slReturn askResp = pollUartBaudRate(fdPort, &probedBaudRate);
    bool answered = isOkReturn(askResp);
    freeReturn(askResp);

    if (!answered) {
        slReturn newResp = setTermOptionsBaud(fdPort, (int) newBaudRate);
        if (isErrorReturn(newResp))
            return makeErrorMsgReturn(ERR_CAUSE(newResp), "Problem changing the host baud rate after a failed change");
        freeReturn(newResp);

        askResp = pollUartBaudRate(fdPort, &probedBaudRate);
        answered = isOkReturn(askResp);
        freeReturn(askResp);
    }

    // if the receiver reports the rate we asked for, the change did take, and only its confirmations were lost...
    if (answered && (probedBaudRate == newBaudRate)) {
        if (verbosity >= 1) printf("Successfully changed baud rate to %u...\n", newBaudRate);
        return makeOkReturn();
    }

    if (answered)
        return makeErrorFmtMsgReturn(ERR_ROOT, "GPS did not change to %u baud (it is at %u)", newBaudRate, probedBaudRate);
    return makeErrorFmtMsgReturn(ERR_ROOT, "GPS did not change to %u baud (it answers at neither %u nor %u)",
                                 newBaudRate, oldBaudRate, newBaudRate);
}
