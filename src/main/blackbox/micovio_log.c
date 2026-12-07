/*
 * Paired Blackbox and MAVLink SD recording for INAV.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "platform.h"
#include "blackbox/micovio_log.h"

#ifdef USE_MICOVIO_LOG

#include <string.h>
#include "common/maths.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#include "common/mavlink.h"
#pragma GCC diagnostic pop
#include "common/printf.h"
#include "drivers/time.h"
#include "io/micovio.h"

// All file access runs on the cooperative scheduler. No SD access in the UART ISR.
// A record is an 8-byte big-endian FC uptime followed by an intact MAVLink packet.
#define RECORD_COUNT 128U
#define TXT_QUEUE_SIZE 32768U
#define SD_WRITE_CHUNK 512U
#define DRAIN_TIMEOUT_MS 3000U

typedef struct {
    uint8_t bytes[8 + MAVLINK_MAX_PACKET_LEN];
    uint16_t length;
    bool sensor;
} logRecord_t;

static logRecord_t records[RECORD_COUNT];
static unsigned firstRecord, numRecords, recordOffset;
static uint8_t txtQueue[TXT_QUEUE_SIZE];
static unsigned txtRead, txtUsed;
static afatfsFilePtr_t txtFile, sideFile;
static bool opening, closing, retiring, waitingTxtClose, syncing;
static bool draining, finalQueued, headerComplete;
static uint32_t stoppedMs, nextOpenMs, lastReportMs;
static uint64_t endTimeUs;
static micovioLogStats_t stats;
static micoVioStats_t startRx, endRx;
static mavlink_status_t txStatus;
static uint64_t uptimeMs;
static uint32_t lastMillis;

static uint64_t uptimeUs(uint32_t rxUs)
{
    // micros wraps at ~71 min. Anchor it to the extended millis counter.
    uint32_t now = millis();
    uptimeMs += (uint32_t)(now - lastMillis);
    lastMillis = now;
    uint64_t base = uptimeMs * 1000;
    return base + (int32_t)(rxUs - (uint32_t)base);
}

const micovioLogStats_t *micovioLogGetStats(void)
{
    return &stats;
}

bool micovioLogInSession(void)
{
    return stats.capturing || draining;
}

bool micovioLogBusy(void)
{
    return micovioLogInSession() || retiring || opening || closing || waitingTxtClose || syncing;
}

void micovioLogStart(void)
{
    if (!micoVioGetStats()->portOpen || micovioLogInSession()) {
        return;
    }
    stats = (micovioLogStats_t){ .capturing = true };
    startRx = *micoVioGetStats();
    firstRecord = numRecords = recordOffset = 0;
    txtRead = txtUsed = 0;
    txtFile = NULL;
    finalQueued = headerComplete = false;
    lastReportMs = nextOpenMs = millis();
    txStatus = (mavlink_status_t){0};
}

void micovioLogSetFile(afatfsFilePtr_t file, uint32_t logNumber)
{
    txtFile = file;
    waitingTxtClose = true;
    stats.logNumber = logNumber;
}

void micovioLogTxtClosed(void)
{
    waitingTxtClose = false;
    syncing = true;
}

void micovioLogSetHeaderComplete(void)
{
    headerComplete = true;
}

uint32_t micovioLogTxtFree(void)
{
    return TXT_QUEUE_SIZE - txtUsed;
}

bool micovioLogTxtEmpty(void)
{
    return txtUsed == 0;
}

bool micovioLogWriteTxt(const uint8_t *bytes, uint32_t length)
{
    if (!micovioLogInSession()) {
        return false;
    }
    unsigned accepted = MIN(length, micovioLogTxtFree());
    unsigned pos = (txtRead + txtUsed) % TXT_QUEUE_SIZE;
    if (accepted == 1) {
        txtQueue[pos] = *bytes;
    } else if (accepted) {
        unsigned first = MIN(accepted, TXT_QUEUE_SIZE - pos);
        memcpy(txtQueue + pos, bytes, first);
        memcpy(txtQueue, bytes + first, accepted - first);
    }
    txtUsed += accepted;
    stats.txtDroppedBytes += length - accepted;
    return true;
}

static void appendRecord(uint64_t stamp, const uint8_t *wire, uint16_t length, bool sensor)
{
    logRecord_t *record = &records[(firstRecord + numRecords) % RECORD_COUNT];
    for (int i = 7; i >= 0; i--) {
        record->bytes[i] = (uint8_t)stamp;
        stamp >>= 8;
    }
    memcpy(record->bytes + 8, wire, length);
    record->length = 8 + length;
    record->sensor = sensor;
    numRecords++;
    stats.peakPackets = MAX(stats.peakPackets, numRecords);
}

void micovioLogFrame(uint32_t rxTimeUs, const uint8_t *wire, uint16_t length)
{
    if (!stats.capturing) {
        return;
    }
    stats.received++;
    if (numRecords == RECORD_COUNT || length > MAVLINK_MAX_PACKET_LEN) {
        stats.overflow++;
        return;
    }
    appendRecord(uptimeUs(rxTimeUs), wire, length, true);
}

void micovioLogStop(void)
{
    if (stats.capturing) {
        stats.capturing = false;
        draining = true;
        stoppedMs = millis();
        endTimeUs = uptimeUs(micros());
        endRx = *micoVioGetStats();
    }
}

static void fileOpened(afatfsFilePtr_t file)
{
    opening = false;
    sideFile = file;
    if (!file) {
        stats.ioErrors++;
        nextOpenMs = millis() + 100;
    }
}

static void fileClosed(void)
{
    closing = false;
}

static bool closeSideFile(void)
{
    if (opening || closing) {
        return false;
    }
    if (sideFile) {
        closing = true;
        if (!afatfs_fclose(sideFile, fileClosed)) {
            closing = false;
            return false;
        }
        sideFile = NULL;
    }
    return !closing;
}

static void abandon(void)
{
    stats.ioErrors++;
    stats.abandoned = stats.received - stats.written - stats.overflow;
    stats.txtDroppedBytes += txtUsed;
    txtUsed = numRecords = recordOffset = 0;
    txtFile = NULL;
    stats.capturing = draining = false;
    // A callback can still complete after a timeout. Close the stale handle
    // before opening a new sidecar; never write bytes across session numbers.
    retiring = true;
}

static void appendText(uint64_t stamp, char text[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN])
{
    size_t length = strlen(text);
    memset(text + length, 0, MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN - length);
    mavlink_message_t msg;
    uint8_t packet[MAVLINK_MSG_ID_STATUSTEXT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES];
    mavlink_msg_statustext_pack_status(1, MAV_COMP_ID_LOG, &txStatus, &msg, MAV_SEVERITY_INFO, text, 0, 0);
    appendRecord(stamp, packet, mavlink_msg_to_send_buffer(packet, &msg), false);
}

static void appendReport(uint64_t stamp, const micoVioStats_t *rx, bool final)
{
    char text[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN] = {0};
    tfp_snprintf(text, sizeof(text), "MV2 B %u %u %u %u", (unsigned)(rx->rxBytes - startRx.rxBytes),
        (unsigned)(rx->rxOverruns - startRx.rxOverruns), (unsigned)(rx->frameErrors - startRx.frameErrors),
        (unsigned)(rx->sequenceGaps - startRx.sequenceGaps));
    appendText(stamp, text);
    tfp_snprintf(text, sizeof(text), "MV2 F %u %u %u", (unsigned)(rx->validFrames - startRx.validFrames),
        (unsigned)(rx->distanceFrames - startRx.distanceFrames), (unsigned)(rx->odometryFrames - startRx.odometryFrames));
    appendText(stamp, text);
    tfp_snprintf(text, sizeof(text), "MV2 Q %u %u %u %u", (unsigned)stats.received,
        (unsigned)stats.written, (unsigned)stats.overflow, (unsigned)stats.abandoned);
    appendText(stamp, text);
    tfp_snprintf(text, sizeof(text), "MV2 S %u %u %u %u", (unsigned)stats.txtDroppedBytes,
        (unsigned)stats.peakPackets, (unsigned)stats.ioErrors, (unsigned)stats.logNumber);
    appendText(stamp, text);
    if (final) {
        tfp_snprintf(text, sizeof(text), "MV2 END %u", (unsigned)stats.logNumber);
        appendText(stamp, text);
    }
}

void micovioLogPoll(void)
{
    uint32_t now = millis();
    // Keep the anchor current even during very long idle periods.
    uptimeMs += (uint32_t)(now - lastMillis);
    lastMillis = now;
    if (retiring) {
        retiring = !closeSideFile();
    }
    if (syncing) {
        if (afatfs_isSynchronized()) {
            syncing = false;
        } else if (now - stoppedMs > DRAIN_TIMEOUT_MS) {
            stats.ioErrors++;
            syncing = false;
        }
    }
    if (!micovioLogInSession()) {
        return;
    }
    if ((draining && now - stoppedMs >= DRAIN_TIMEOUT_MS) || afatfs_isFull()
        || afatfs_getFilesystemState() == AFATFS_FILESYSTEM_STATE_FATAL) {
        abandon();
        return;
    }
    if (txtUsed && txtFile) {
        unsigned chunk = MIN(txtUsed, TXT_QUEUE_SIZE - txtRead);
        unsigned n = afatfs_fwrite(txtFile, txtQueue + txtRead, MIN(chunk, SD_WRITE_CHUNK));
        txtRead = (txtRead + n) % TXT_QUEUE_SIZE;
        txtUsed -= n;
    }
    // AFATFS flush at the end of the TXT header requires an idle cache.
    // Capture frames throughout that period; delay opening/writing the sidecar.
    if (!txtFile || retiring || (!headerComplete && !draining)) {
        return;
    }
    if (!sideFile && !opening && !closing && !finalQueued && (int32_t)(now - nextOpenMs) >= 0) {
        char name[] = "LOG00000.TLM";
        uint32_t number = stats.logNumber;
        for (int i = 7; i >= 3; i--) {
            name[i] = '0' + number % 10;
            number /= 10;
        }
        opening = true; // callback may run before fopen returns
        afatfs_fopen(name, "ap", fileOpened);
    }
    if (stats.capturing && now - lastReportMs >= 1000 && numRecords + 4 < RECORD_COUNT) {
        lastReportMs = now;
        appendReport(uptimeUs(micros()), micoVioGetStats(), false);
    }
    if (draining && !numRecords && !txtUsed) {
        if (!finalQueued && sideFile) {
            // All complete sensor packets are now reflected in the final Q report.
            appendReport(endTimeUs, &endRx, true);
            finalQueued = true;
        } else if (finalQueued && closeSideFile()) {
            txtFile = NULL;
            draining = false;
        }
    }
    if (!numRecords || !sideFile || (stats.capturing && afatfs_getFreeBufferSpace() < 2 * SD_WRITE_CHUNK)) {
        return;
    }
    logRecord_t *record = &records[firstRecord];
    recordOffset += afatfs_fwrite(sideFile, record->bytes + recordOffset, record->length - recordOffset);
    if (recordOffset == record->length) {
        stats.written += record->sensor;
        firstRecord = (firstRecord + 1) % RECORD_COUNT;
        numRecords--;
        recordOffset = 0;
    }
}
#endif
