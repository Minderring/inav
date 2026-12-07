/*
 * This file is part of INAV.
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Delayed position measurement and inertial projection follow the MicoVIO
 * Betaflight port in flight/micovio_prediction.c and flight/position_filter.c.
 */
#include "platform.h"
#ifdef USE_MICOVIO

#include <math.h>
#include <stddef.h>

#include "navigation/navigation_micovio.h"

#define OBSERVATION_DELAY_US    50000U
#define OBSERVATION_TIMEOUT_US 250000U
#define IMU_PERIOD_US           10000U
#define IMU_GAP_US              30000U
#define HISTORY_LENGTH             40U  // 400 ms covers the delay and stale timeout
#define POSITION_VARIANCE_CM2     25.0f
#define ACCEL_VARIANCE         50000.0f // (cm/s^2)^2 per prediction input
#define MAX_ACCEL_CMSS         40000.0f // above full scale for a 32 g accelerometer
#define YAW_ALIGNMENT_TAU_S        0.25f
#define DEG_TO_RAD_F               0.017453292519943295f

typedef struct {
    uint32_t time;
    float north, east, yaw;
} imuSample_t;

typedef struct {
    float x, y, vx, vy;
} motion_t;

// X and Y use the same observation times, scalar noise and independent axes,
// so their position/velocity Kalman covariances are identical.
typedef struct {
    float pp, pv, vv;
} covariance_t;

static imuSample_t history[HISTORY_LENGTH];
static unsigned latest, sampleCount;
static bool initialized, warmedUp, haveSensorClock, sensorClockStale, haveRestartCandidate;
static uint64_t lastSensorTime, restartCandidateTime;
static uint32_t lastDistinctRx, fusedTime, firstTime;
static uint8_t lastReset, sourceSystem, sourceComponent;
static unsigned warmupSamples;
static float yawOffset, alignmentSin, alignmentCos;
static motion_t posterior;             // posterior at fusedTime (FC clock, not sensor clock)
static covariance_t covariance;
static navMicoVioEstimate_t estimate;

static int32_t elapsed(uint32_t a, uint32_t b)
{
    return (int32_t)(a - b);
}

static float wrapDegrees(float value)
{
    // Inputs are bounded headings or their differences.
    while (value >= 180.0f) value -= 360.0f;
    while (value < -180.0f) value += 360.0f;
    return value;
}

static void invalidate(navMicoVioStatus_e status)
{
    if (estimate.status == NAV_MICOVIO_TRACKING) estimate.trackingLosses++;
    initialized = false;
    warmedUp = false;
    warmupSamples = 0;
    estimate.status = status;
}

void navMicoVioReset(void)
{
    sampleCount = 0;
    latest = 0;
    haveSensorClock = false;
    sensorClockStale = false;
    haveRestartCandidate = false;
    estimate = (navMicoVioEstimate_t){0};
    invalidate(NAV_MICOVIO_WAIT);
}

void navMicoVioImuUnavailable(void)
{
    sampleCount = 0;
    invalidate(NAV_MICOVIO_IMU_GAP);
}

// Get the bracketing history interval. The last sample can itself be an
// observation boundary, in which case there is no interpolation interval.
static bool historyIndex(uint32_t time, unsigned *index)
{
    if (!sampleCount || elapsed(time, history[latest].time) > 0) return false;
    unsigned i = latest;
    for (unsigned n = 0; n < sampleCount; n++) {
        if (elapsed(time, history[i].time) >= 0) {
            *index = i;
            return true;
        }
        i = (i + HISTORY_LENGTH - 1) % HISTORY_LENGTH;
    }
    return false;
}

static float fraction(uint32_t time, const imuSample_t *left, const imuSample_t *right)
{
    return (float)(time - left->time) / (float)(right->time - left->time);
}

static float headingAt(uint32_t time, unsigned i)
{
    const imuSample_t *left = &history[i];
    if (i == latest) return left->yaw;
    const imuSample_t *right = &history[(i + 1) % HISTORY_LENGTH];
    return wrapDegrees(left->yaw + fraction(time, left, right) * wrapDegrees(right->yaw - left->yaw));
}

static bool predictTo(motion_t *s, covariance_t *p, uint32_t from, uint32_t to)
{
    unsigned i;
    if (!historyIndex(from, &i) || elapsed(to, from) < 0 || elapsed(to, history[latest].time) > 0) return false;
    while (elapsed(to, from) > 0) {
        const imuSample_t *left = &history[i];
        i = (i + 1) % HISTORY_LENGTH;
        const imuSample_t *right = &history[i];
        const uint32_t end = elapsed(to, right->time) < 0 ? to : right->time;
        const float middle = 0.5f * (fraction(from, left, right) + fraction(end, left, right));
        const float n = left->north + middle * (right->north - left->north);
        const float e = left->east + middle * (right->east - left->east);
        const float ax = alignmentCos * n - alignmentSin * e;
        const float ay = alignmentSin * n + alignmentCos * e;
        const float dt = (end - from) * 1e-6f;
        const float dt2 = dt * dt;
        s->x += dt * s->vx + 0.5f * dt2 * ax;
        s->y += dt * s->vy + 0.5f * dt2 * ay;
        s->vx += dt * ax;
        s->vy += dt * ay;
        if (p) {
            p->pp += dt * (2.0f * p->pv + dt * p->vv) + 0.25f * dt2 * dt2 * ACCEL_VARIANCE;
            p->pv += dt * p->vv + 0.5f * dt2 * dt * ACCEL_VARIANCE;
            p->vv += dt2 * ACCEL_VARIANCE;
        }
        from = end;
    }
    return true;
}

static void publish(void)
{
    motion_t current = posterior;
    if (!predictTo(&current, NULL, fusedTime, history[latest].time)) {
        invalidate(NAV_MICOVIO_IMU_GAP);
        return;
    }
    estimate.xCm = current.x;
    estimate.yCm = current.y;
    estimate.vxCms = current.vx;
    estimate.vyCms = current.vy;
    estimate.yawDeg = wrapDegrees(history[latest].yaw + yawOffset);
}

void navMicoVioImu(uint32_t nowUs, float accelNorthCmss, float accelEastCmss, float fcYawDeg)
{
    if (!isfinite(accelNorthCmss) || !isfinite(accelEastCmss) || !isfinite(fcYawDeg) ||
        fabsf(accelNorthCmss) > MAX_ACCEL_CMSS || fabsf(accelEastCmss) > MAX_ACCEL_CMSS || fabsf(fcYawDeg) > 360.0f) {
        navMicoVioImuUnavailable();
        return;
    }
    if (haveSensorClock && nowUs - lastDistinctRx > OBSERVATION_TIMEOUT_US) {
        sensorClockStale = true;
        if (estimate.status == NAV_MICOVIO_BAD_OBSERVATION) {
            invalidate(NAV_MICOVIO_STALE);
        }
    }
    if (sampleCount) {
        const int32_t dt = elapsed(nowUs, history[latest].time);
        if (dt >= 0 && (uint32_t)dt < IMU_PERIOD_US) return;
        if (dt < 0 || (uint32_t)dt > IMU_GAP_US || fabsf(wrapDegrees(fcYawDeg - history[latest].yaw)) > 45.0f) {
            navMicoVioImuUnavailable();
        }
    }
    latest = (latest + 1) % HISTORY_LENGTH;
    history[latest] = (imuSample_t){nowUs, accelNorthCmss, accelEastCmss, fcYawDeg};
    if (sampleCount < HISTORY_LENGTH) sampleCount++;
    if (initialized) {
        if (elapsed(nowUs, estimate.lastAcceptedRxUs) > (int32_t)OBSERVATION_TIMEOUT_US) invalidate(NAV_MICOVIO_STALE);
        else if (estimate.status != NAV_MICOVIO_BAD_OBSERVATION) publish();
    }
}

void navMicoVioObserve(const micoVioObservation_t *o)
{
    const uint32_t rx = o->odometryRxTimeUs;
    const uint32_t observed = rx - OBSERVATION_DELAY_US;
    if (!sampleCount || elapsed(history[latest].time, rx) > (int32_t)OBSERVATION_TIMEOUT_US) return;

    // Horizontal position and heading must both describe the known local frame.
    // Vertical and velocity fields of the ODOMETRY packet do not affect validity.
    const bool validPose = o->frameId == 20 && o->childFrameId == 12 && o->quality > 0 && o->quality <= 100 &&
        o->positionValid && o->yawValid && isfinite(o->northCm) && isfinite(o->eastCm) && isfinite(o->yawDegrees) &&
        fabsf(o->yawDegrees) <= 180.0f && fabsf(o->northCm) <= 1e7f && fabsf(o->eastCm) <= 1e7f;
    const bool sameSource = haveSensorClock && sourceSystem == o->odometrySystem && sourceComponent == o->odometryComponent;
    if (!sameSource && !validPose) {
        // A broken or unrelated sender must not claim the port or invalidate the current source.
        if (!haveSensorClock) estimate.status = NAV_MICOVIO_BAD_OBSERVATION;
        return;
    }
    if (haveSensorClock) {
        const int32_t gap = elapsed(rx, lastDistinctRx);
        if (gap < 0 && !sensorClockStale) return;
        const bool expired = sensorClockStale || (uint32_t)gap > OBSERVATION_TIMEOUT_US;
        if (!sameSource && !expired) return;
        if (sameSource) {
            if (o->odometryTimeUs == lastSensorTime) return;
            if (o->odometryTimeUs < lastSensorTime) {
                // Distinguish a rebooted clock from a frozen, delayed packet. The
                // lower clock must advance before it can reacquire after timeout.
                const bool advancing = haveRestartCandidate && o->odometryTimeUs > restartCandidateTime;
                haveRestartCandidate = true;
                restartCandidateTime = o->odometryTimeUs;
                if (!expired || !advancing) return;
            }
        }
        if (!sameSource || expired || o->resetCounter != lastReset) {
            invalidate(NAV_MICOVIO_WARMUP);
        }
    }
    sourceSystem = o->odometrySystem;
    sourceComponent = o->odometryComponent;
    haveSensorClock = true;
    sensorClockStale = false;
    haveRestartCandidate = false;
    lastSensorTime = o->odometryTimeUs;
    lastDistinctRx = rx;
    lastReset = o->resetCounter;

    if (!validPose) {
        invalidate(NAV_MICOVIO_BAD_OBSERVATION);
        return;
    }
    unsigned i;
    if (!historyIndex(observed, &i)) {
        invalidate(NAV_MICOVIO_IMU_GAP);
        return;
    }
    const float heading = headingAt(observed, i);
    if (initialized && elapsed(rx, estimate.lastAcceptedRxUs) > (int32_t)OBSERVATION_TIMEOUT_US) invalidate(NAV_MICOVIO_STALE);
    if (initialized) {
        motion_t s = posterior;
        covariance_t p = covariance;
        if (!predictTo(&s, &p, fusedTime, observed)) {
            invalidate(NAV_MICOVIO_IMU_GAP);
            return;
        }
        const float dx = o->northCm - s.x;
        const float dy = o->eastCm - s.y;
        const float dyaw = wrapDegrees(o->yawDegrees - wrapDegrees(heading + yawOffset));
        estimate.innovationXCm = dx;
        estimate.innovationYCm = dy;
        estimate.innovationYawDeg = dyaw;
        if (dx * dx + dy * dy > 100.0f * 100.0f || fabsf(dyaw) > 45.0f) {
            // Preserve the last posterior. A single jump cannot become a velocity impulse.
            if (estimate.status == NAV_MICOVIO_TRACKING) estimate.trackingLosses++;
            estimate.status = NAV_MICOVIO_BAD_OBSERVATION;
            return;
        }
        const float invS = 1.0f / (p.pp + POSITION_VARIANCE_CM2);
        const float kp = p.pp * invS;
        const float kv = p.pv * invS;
        s.x += kp * dx;
        s.y += kp * dy;
        s.vx += kv * dx;
        s.vy += kv * dy;
        covariance = (covariance_t){kp * POSITION_VARIANCE_CM2, kv * POSITION_VARIANCE_CM2, p.vv - kv * p.pv};
        posterior = s;
        const float dt = (observed - fusedTime) * 1e-6f;
        yawOffset = wrapDegrees(yawOffset + (dt / (YAW_ALIGNMENT_TAU_S + dt)) * dyaw);
        if (warmupSamples < 3) warmupSamples++;
    } else {
        posterior = (motion_t){o->northCm, o->eastCm, 0.0f, 0.0f};
        covariance = (covariance_t){POSITION_VARIANCE_CM2, 0.0f, 10000.0f};
        yawOffset = wrapDegrees(o->yawDegrees - heading);
        estimate.innovationXCm = estimate.innovationYCm = estimate.innovationYawDeg = 0;
        estimate.epoch++;
        firstTime = observed;
        warmupSamples = 1;
        initialized = true;
    }
    alignmentSin = sinf(yawOffset * DEG_TO_RAD_F);
    alignmentCos = cosf(yawOffset * DEG_TO_RAD_F);
    fusedTime = observed;
    estimate.lastAcceptedRxUs = rx;
    estimate.acceptedCount++;
    if (!warmedUp && warmupSamples >= 3 && observed - firstTime >= OBSERVATION_DELAY_US) {
        warmedUp = true;
    }
    estimate.status = warmedUp ? NAV_MICOVIO_TRACKING : NAV_MICOVIO_WARMUP;
    publish();
}

bool navMicoVioTracking(uint32_t nowUs)
{
    return estimate.status == NAV_MICOVIO_TRACKING && nowUs - estimate.lastAcceptedRxUs <= OBSERVATION_TIMEOUT_US;
}

const navMicoVioEstimate_t *navMicoVioEstimate(void)
{
    return &estimate;
}
#endif
