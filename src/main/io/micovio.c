/*
 * This file is part of INAV.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef MICOVIO_HOST_REPLAY
#include "platform.h"
#endif

#ifdef USE_MICOVIO

#include <math.h>
#include <string.h>

#include "io/micovio.h"
#include "blackbox/micovio_log.h"

#ifdef USE_RANGEFINDER
#include "drivers/rangefinder/rangefinder.h"
#include "drivers/rangefinder/rangefinder_virtual.h"
#endif
#if defined(USE_RANGEFINDER) || !defined(MICOVIO_HOST_REPLAY)
#include "drivers/time.h"
#endif
#ifndef MICOVIO_HOST_REPLAY
#include "io/serial.h"
#endif

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#define MAVLINK_COMM_NUM_BUFFERS 1
#include "common/mavlink.h"
#pragma GCC diagnostic pop

// The task processes complete packets outside the ISR. At the measured combined
// report rate the FIFO holds more than 200 ms of input; indexing is power-of-two.
#define RX_CAPACITY 4096
#define RX_MASK (RX_CAPACITY - 1)
#define RX_AFTER_DROP 0x100
#define RX_TASK_BUDGET 384
#define FRAME_GAP_US 20000

static uint32_t rxTime[RX_CAPACITY];
static uint16_t rxData[RX_CAPACITY];
static unsigned rxHead, rxTail;
static bool dropPending;
static mavlink_message_t message;
static mavlink_status_t parser;
static uint8_t wire[MAVLINK_MAX_PACKET_LEN];
static unsigned wireLength;
static uint32_t lastByteUs;
static micoVioStats_t stats;
static micoVioObservation_t observation;
static void (*odometryObserver)(const micoVioObservation_t *);
static bool rangePending;
static bool rangeExpired;

typedef struct {
    bool used;
    uint8_t systemId;
    uint8_t componentId;
    uint8_t sequence;
    uint32_t lastUs;
} sender_t;

static sender_t senders[4];
#ifndef MICOVIO_HOST_REPLAY
static serialPort_t *port;
#endif

// Only the UART ISR writes the head. Publishing it after data and time lets a
// scheduler task take a consistent sample even when interrupted mid-read.
void micoVioReceiveByte(uint8_t byte, uint32_t rxTimeUs)
{
    ++stats.rxBytes;
    const unsigned head = __atomic_load_n(&rxHead, __ATOMIC_RELAXED);
    const unsigned next = (head + 1) & RX_MASK;
    if (next == __atomic_load_n(&rxTail, __ATOMIC_ACQUIRE)) {
        ++stats.rxOverruns;
        dropPending = true;
        return;
    }
    rxTime[head] = rxTimeUs;
    rxData[head] = byte | (dropPending ? RX_AFTER_DROP : 0);
    dropPending = false;
    __atomic_store_n(&rxHead, next, __ATOMIC_RELEASE);
}

#ifndef MICOVIO_HOST_REPLAY
static void receiveUartByte(uint16_t data, void *context)
{
    (void)context;
    micoVioReceiveByte((uint8_t)data, microsISR());
}

static bool micoVioUartConfigured(void)
{
    const serialPortConfig_t *config = serialFindPortConfiguration(SERIAL_PORT_USART4);
    return config && config->functionMask == FUNCTION_NONE;
}
#endif

bool micoVioInit(void)
{
#ifndef MICOVIO_HOST_REPLAY
    if (port) {
        closeSerialPort(port);
        port = NULL;
    }
#endif
    stats = (micoVioStats_t){0};
    observation = (micoVioObservation_t){0};
    rangePending = false;
    rangeExpired = false;
    parser = (mavlink_status_t){0};
    memset(senders, 0, sizeof(senders));
    wireLength = 0;
    rxHead = rxTail = 0;
    dropPending = false;
#ifndef MICOVIO_HOST_REPLAY
    if (micoVioUartConfigured()) {
        port = openSerialPort(SERIAL_PORT_USART4, FUNCTION_MICOVIO, receiveUartByte, NULL,
            921600, MODE_RX, SERIAL_NOT_INVERTED);
    }
    stats.portOpen = port != NULL;
#else
    stats.portOpen = true;
#endif
    return stats.portOpen;
}

static void countSequence(uint32_t nowUs)
{
    sender_t *slot = &senders[0];
    for (unsigned i = 0; i < sizeof(senders) / sizeof(senders[0]); i++) {
        sender_t *s = &senders[i];
        if (s->used && s->systemId == message.sysid && s->componentId == message.compid) {
            const uint8_t advance = message.seq - s->sequence;
            if (nowUs - s->lastUs < 1000000U) {
                if (advance > 128 || advance == 0) {
                    return; // Late or duplicate. Do not move the sequence baseline backwards.
                }
                stats.sequenceGaps += advance - 1;
            }
            slot = s;
            break;
        }
        if (!s->used || (slot->used && nowUs - s->lastUs > nowUs - slot->lastUs)) {
            slot = s;
        }
    }
    *slot = (sender_t){true, message.sysid, message.compid, message.seq, nowUs};
}

static void decodeOdometry(uint32_t nowUs)
{
    mavlink_odometry_t o;
    mavlink_msg_odometry_decode(&message, &o);
    observation.odometryRxTimeUs = nowUs;
    observation.odometrySystem = message.sysid;
    observation.odometryComponent = message.compid;
    observation.odometryTimeUs = o.time_usec;
    observation.frameId = o.frame_id;
    observation.childFrameId = o.child_frame_id;
    observation.resetCounter = o.reset_counter;
    observation.quality = o.quality;
    observation.positionValid = false;
    observation.positionVarianceValid = false;
    observation.altitudeValid = false;
    observation.velocityValid = false;
    observation.yawValid = false;
    observation.northCm = observation.eastCm = observation.altitudeCm = NAN;
    observation.positionVarianceCm2 = NAN;
    observation.northVelocityCms = observation.eastVelocityCms = NAN;
    observation.yawDegrees = NAN;
    if (o.frame_id != MAV_FRAME_LOCAL_FRD || o.quality <= 0 || o.quality > 100) {
        return;
    }

    const float north = 100.0f * o.x;
    const float east = 100.0f * o.y;
    if (isfinite(north) && isfinite(east)) {
        observation.northCm = north;
        observation.eastCm = east;
        observation.positionValid = true;
    }
    const float covX = o.pose_covariance[0];
    const float covY = o.pose_covariance[6];
    if (isfinite(covX) && isfinite(covY) && covX > 0.0f && covY > 0.0f && covX <= 1e4f && covY <= 1e4f) {
        observation.positionVarianceCm2 = fmaxf(covX, covY) * 10000.0f;
        observation.positionVarianceValid = true;
    }
    const float altitudeCm = -100.0f * o.z;
    if (isfinite(altitudeCm) && fabsf(altitudeCm) <= 1e7f) {
        observation.altitudeCm = altitudeCm;
        observation.altitudeValid = true;
    }
    const float w = o.q[0], x = o.q[1], y = o.q[2], z = o.q[3];
    const float normSq = w*w + x*x + y*y + z*z;
    if (!isfinite(normSq) || normSq < 0.81f || normSq > 1.21f) {
        return;
    }
    // First two rows of the BODY_FRD -> LOCAL_FRD rotation.
    const float k = 2.0f / normSq;
    const float northForward = 1.0f - k * (y*y + z*z);
    const float eastForward = k * (x*y + w*z);
    if (northForward*northForward + eastForward*eastForward >= 1e-6f) {
        observation.yawDegrees = atan2f(eastForward, northForward) * (180.0f / 3.14159265358979323846f);
        observation.yawValid = true;
    }
    if (o.child_frame_id == MAV_FRAME_BODY_FRD) {
        const float vn = 100.0f * (northForward * o.vx + k * (x*y - w*z) * o.vy + k * (x*z + w*y) * o.vz);
        const float ve = 100.0f * (eastForward * o.vx + (1.0f - k * (x*x + z*z)) * o.vy + k * (y*z - w*x) * o.vz);
        if (isfinite(vn) && isfinite(ve)) {
            observation.northVelocityCms = vn;
            observation.eastVelocityCms = ve;
            observation.velocityValid = true;
        }
    }
}

static void decodeDistance(uint32_t nowUs)
{
    mavlink_distance_sensor_t range;
    mavlink_msg_distance_sensor_decode(&message, &range);
    if (range.id != 0 || range.orientation != MAV_SENSOR_ROTATION_PITCH_270) {
        return;
    }

    if (observation.distanceReceived) {
        const int32_t deltaMs = (int32_t)(range.time_boot_ms - observation.distanceTimeMs);
        // A frozen sensor timestamp must never renew freshness. A backwards
        // timestamp after loss of the stream permits a reboot of the sensor.
        if (deltaMs == 0 || (deltaMs < 0 && nowUs - observation.distanceRxTimeUs < MICOVIO_RANGE_TIMEOUT_US)) {
            return;
        }
    }
    observation.distanceCm = range.current_distance;
    observation.distanceTimeMs = range.time_boot_ms;
    observation.distanceRxTimeUs = nowUs;
    observation.distanceQuality = range.signal_quality;
    observation.distanceOrientation = range.orientation;
    observation.distanceMinCm = range.min_distance;
    observation.distanceMaxCm = range.max_distance;
    observation.distanceReceived = true;
    rangePending = true;
    rangeExpired = false;
}

micoVioRangeResult_e micoVioReadRange(uint32_t nowUs, uint16_t *distanceCm)
{
    if (!observation.distanceReceived || rangeExpired) {
        return MICOVIO_RANGE_NO_UPDATE;
    }
    if (nowUs - observation.distanceRxTimeUs >= MICOVIO_RANGE_TIMEOUT_US) {
        rangePending = false;
        rangeExpired = true;
        return MICOVIO_RANGE_STALE;
    }
    if (!rangePending) {
        return MICOVIO_RANGE_NO_UPDATE;
    }
    rangePending = false;
    // MAVLink quality 0 is unspecified, 1 explicitly invalid, and 2..100 valid.
    if (observation.distanceQuality == 1 || observation.distanceQuality > 100 ||
        observation.distanceCm == 0 || observation.distanceCm < observation.distanceMinCm ||
        observation.distanceCm > observation.distanceMaxCm) {
        return MICOVIO_RANGE_INVALID;
    }
    *distanceCm = observation.distanceCm;
    return MICOVIO_RANGE_VALID;
}

#ifdef USE_RANGEFINDER
static void micoVioRangefinderInit(rangefinderDev_t *dev)
{
    dev->detectionConeDeciDegrees = RANGEFINDER_VIRTUAL_DETECTION_CONE_DECIDEGREES;
    dev->detectionConeExtendedDeciDegrees = RANGEFINDER_VIRTUAL_DETECTION_CONE_DECIDEGREES;
}

static int32_t micoVioRangefinderRead(rangefinderDev_t *dev)
{
    uint16_t distanceCm;
    const micoVioRangeResult_e result = micoVioReadRange(micros(), &distanceCm);
    if (result == MICOVIO_RANGE_VALID || result == MICOVIO_RANGE_INVALID) {
        dev->maxRangeCm = observation.distanceMaxCm > INT16_MAX ? INT16_MAX : observation.distanceMaxCm;
        return result == MICOVIO_RANGE_VALID ? distanceCm : RANGEFINDER_OUT_OF_RANGE;
    }
    return result == MICOVIO_RANGE_STALE ? RANGEFINDER_HARDWARE_FAILURE : RANGEFINDER_NO_NEW_DATA;
}

bool micoVioRangefinderDetect(rangefinderDev_t *dev)
{
#ifndef MICOVIO_HOST_REPLAY
    // Sensor detection precedes fcTasksInit(), where the dedicated UART is opened.
    if (!micoVioUartConfigured()) {
        return false;
    }
#endif
    *dev = (rangefinderDev_t){
        .delayMs = 10,  // Poll at 100 Hz; the sensor streams at ~43 Hz.
        .init = micoVioRangefinderInit,
        .read = micoVioRangefinderRead,
    };
    return true;
}
#endif

void micoVioSetOdometryObserver(void (*observer)(const micoVioObservation_t *))
{
    odometryObserver = observer;
}

static void acceptFrame(uint32_t nowUs)
{
    ++stats.validFrames;
    countSequence(nowUs); // Includes other messages from the same component, such as heartbeat.
    switch (message.msgid) {
    case MAVLINK_MSG_ID_DISTANCE_SENSOR:
        decodeDistance(nowUs);
        ++stats.distanceFrames;
        break;
    case MAVLINK_MSG_ID_ODOMETRY:
        decodeOdometry(nowUs);
        if (odometryObserver) odometryObserver(&observation);
        ++stats.odometryFrames;
        break;
    default:
        return;
    }
    micovioLogFrame(nowUs, wire, wireLength);
}

static void abandonPartial(void)
{
    if (wireLength) {
        ++stats.frameErrors;
        wireLength = 0;
        parser.parse_state = MAVLINK_PARSE_STATE_IDLE;
    }
}

static void parseByte(uint8_t byte, uint32_t nowUs)
{
    if (wireLength && (nowUs - lastByteUs > FRAME_GAP_US || wireLength == sizeof(wire))) {
        abandonPartial();
    }
    if (wireLength == 0 && byte != MAVLINK_STX) {
        return;
    }
    lastByteUs = nowUs;
    wire[wireLength++] = byte;
    const uint8_t result = mavlink_frame_char_buffer(&message, &parser, byte, NULL, NULL);
    if (parser.parse_state != MAVLINK_PARSE_STATE_IDLE) {
        return; // Includes signed frames while signature bytes are arriving.
    }
    if (result == MAVLINK_FRAMING_OK && message.len > 0) {
        acceptFrame(nowUs);
        wireLength = 0;
    } else {
        abandonPartial();
        if (byte == MAVLINK_STX) {
            wire[wireLength++] = byte; // A missing final checksum byte may have consumed the next STX.
            mavlink_frame_char_buffer(&message, &parser, byte, NULL, NULL);
        }
    }
}

void micoVioUpdate(uint32_t nowUs)
{
    unsigned tail = __atomic_load_n(&rxTail, __ATOMIC_RELAXED);
    for (unsigned i = 0; i < RX_TASK_BUDGET; i++) {
        if (tail == __atomic_load_n(&rxHead, __ATOMIC_ACQUIRE)) {
            if ((int32_t)(nowUs - lastByteUs) > FRAME_GAP_US) {
                abandonPartial();
            }
            break;
        }
        const uint16_t data = rxData[tail];
        const uint32_t byteUs = rxTime[tail];
        tail = (tail + 1) & RX_MASK;
        __atomic_store_n(&rxTail, tail, __ATOMIC_RELEASE);
        if (data & RX_AFTER_DROP) {
            abandonPartial();
        }
        parseByte((uint8_t)data, byteUs);
    }
    micovioLogPoll();
}

const micoVioStats_t *micoVioGetStats(void)
{
    return &stats;
}

const micoVioObservation_t *micoVioGetObservation(void)
{
    return &observation;
}
#endif
