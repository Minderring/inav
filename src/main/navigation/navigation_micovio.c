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

#define OBSERVATION_DELAY_US    15000U  // measured 10-15 ms on updated MicoVIO firmware
#define OBSERVATION_TIMEOUT_US 250000U
#define IMU_PERIOD_US           10000U
#define IMU_GAP_US              30000U
#define HISTORY_LENGTH             40U  // 400 ms covers the delay and stale timeout
#define POSITION_VARIANCE_CM2      9.0f // nominal healthy hover variance (3 cm)^2 to damp sub-cm visual jitter
#define POSITION_VARIANCE_MAX_CM2 400.0f // degraded texture cap (20 cm)^2
#define NOMINAL_POSE_COV_CM2      16.0f // MicoVIO healthy 1 m hover pose_covariance[0,6] baseline (~15.3 cm^2)
#define QUALITY_DEGRADED_THRESH    50   // inflate R quadratically when quality drops below 50
#define ACCEL_NOISE_PSD         1600.0f // continuous accel white-noise PSD (cm^2/s^3)
#define ACCEL_BIAS_RW_PSD         16.0f // continuous bias random-walk PSD (cm^2/s^5)
#define ACCEL_BIAS_LIMIT_CMSS    100.0f // +/- 0.1 g horizontal accel bias clamp
#define INIT_VEL_VARIANCE       2500.0f // (50 cm/s)^2
#define INIT_BIAS_VARIANCE       400.0f // (20 cm/s^2)^2
#define STEP_JUMP_MIN_CM           0.60f // non-kinematic VIO backend micro-step threshold (catches 0.6-1.4 cm keyframe snaps)
#define STEP_JUMP_RATE_CMS        25.0f // linear gate relaxation for gaps > 20 ms
#define STEP_JUMP_MAX_CM         100.0f // catastrophic outlier rejection threshold
#define MAX_ACCEL_CMSS         40000.0f // above full scale for a 32 g accelerometer
#define YAW_ALIGNMENT_TAU_S        0.25f
#define DEG_TO_RAD_F               0.017453292519943295f

// World-frame ODOMETRY (-z) 3-state [z, vz, bz] delayed Z-KF (primary indoor abs Z).
// Measured MicoVIO ODOMETRY(-z) lags FC boxcar IMU (~20 ms with 15 Hz BIQUAD acc_lpf_hz)
// by ~85-110 ms (100 ms nominal); soft observer poles (R=16, Sa=18, Sb=0.6) keep ~37 deg
// closed-loop phase margin while exploiting sub-mm ODOM-z smoothness.
#ifndef Z_OBSERVATION_DELAY_US
#define Z_OBSERVATION_DELAY_US  100000U // 100 ms ODOMETRY(-z) lag relative to FC IMU history
#endif
#ifndef Z_POS_VARIANCE_CM2
#define Z_POS_VARIANCE_CM2       16.0f  // (4 cm)^2 nominal vertical variance
#endif
#define Z_POS_VARIANCE_MAX_CM2  256.0f  // (16 cm)^2 degraded texture cap
#ifndef Z_ACCEL_NOISE_PSD
#define Z_ACCEL_NOISE_PSD        18.0f  // cm^2/s^3
#endif
#ifndef Z_BIAS_RW_PSD
#define Z_BIAS_RW_PSD             0.6f  // cm^2/s^5
#endif
#define Z_BIAS_LIMIT_CMSS       150.0f  // +/- 150 cm/s^2 vertical accel bias clamp
#define Z_INIT_VEL_VAR          400.0f  // (20 cm/s)^2
#define Z_INIT_BIAS_VAR         400.0f  // (20 cm/s^2)^2
#define Z_STEP_JUMP_CM            8.0f  // single-frame raw ODOM-z discontinuity threshold (cm)
#define Z_STEP_JUMP_RATE_CMS    300.0f  // gate relaxation for packet gaps > 20 ms
#define Z_RESET_JUMP_CM          30.0f  // reset Z-KF on >30 cm raw relocalization jump
#define Z_MAX_INNOVATION_CM     100.0f  // reset Z-KF if state diverges >100 cm from ODOM-z

// Independent 3-state [z, vz, bz] delayed Z-KF for tilt-compensated laser ToF (hot-standby
// fallback for abs Z on VIO loss).
#define TOF_Z_OBSERVATION_DELAY_US 50000U  // 50 ms laser ToF lag compensated via IMU history
#define TOF_Z_TIMEOUT_US          100000U  // 100 ms freshness window
#define TOF_Z_POS_VARIANCE_CM2      25.0f  // cm^2: rejects 1 cm laser quantization & flicker
#define TOF_Z_ACCEL_NOISE_PSD       18.0f  // cm^2/s^3
#define TOF_Z_BIAS_RW_PSD            0.6f  // cm^2/s^5
#define TOF_Z_BIAS_LIMIT_CMSS      150.0f  // cm/s^2
#define TOF_Z_INIT_VEL_VAR         400.0f  // (20 cm/s)^2
#define TOF_Z_INIT_BIAS_VAR        400.0f  // (20 cm/s^2)^2
#define TOF_Z_STEP_GATE_CM          50.0f  // physical step rejection threshold
#define TOF_Z_STEP_MAX_REJECTS      10U    // re-anchor position-only after sustained step

typedef struct {
    uint32_t time;
    float north, east, up, yaw;
} imuSample_t;

typedef struct {
    float x, y, vx, vy, bx, by;
} motion_t;

typedef struct {
    float z, v, b;
} verticalMotion_t;

// X and Y use the same observation times, scalar noise and independent axes,
// so their 3-state (position, velocity, accel-bias) Kalman covariances are identical.
typedef struct {
    float pp, pv, pb, vv, vb, bb;
} covariance_t;

static imuSample_t history[HISTORY_LENGTH];
static unsigned latest, sampleCount;
static float accNorthSum, accEastSum, accUpSum;
static unsigned accSampleCount;
static uint32_t lastImuCallUs;
static bool initialized, warmedUp, haveSensorClock, sensorClockStale, haveRestartCandidate;
static uint64_t lastSensorTime, restartCandidateTime;
static uint32_t lastDistinctRx, fusedTime, firstTime;
static uint8_t lastReset, sourceSystem, sourceComponent;
static unsigned warmupSamples;
static float yawOffset, alignmentSin, alignmentCos;
static motion_t posterior;             // posterior at fusedTime (FC clock, not sensor clock)
static covariance_t covariance;
static navMicoVioEstimate_t estimate;
static verticalMotion_t zPost;
static covariance_t zCov;
static uint32_t zFusedTime, zLastAcceptedRx;
static bool zInitialized;
static float zFrameOffset;
static float zLastRawAltCm;
static navMicoVioVertical_t vertical;

static verticalMotion_t tofPost;
static covariance_t tofCov;
static uint32_t tofFusedTime, tofLastAcceptedRx;
static bool tofInitialized;
static uint8_t tofStepRejects;
static navMicoVioVertical_t tofVertical;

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

static void zReset(void)
{
    zInitialized = false;
    zFrameOffset = 0.0f;
    zLastRawAltCm = 0.0f;
    vertical.valid = false;
}

static void tofReset(void)
{
    tofInitialized = false;
    tofStepRejects = 0;
    tofVertical.valid = false;
}

void navMicoVioReset(void)
{
    sampleCount = 0;
    latest = 0;
    accNorthSum = 0.0f;
    accEastSum = 0.0f;
    accUpSum = 0.0f;
    accSampleCount = 0;
    haveSensorClock = false;
    sensorClockStale = false;
    haveRestartCandidate = false;
    estimate = (navMicoVioEstimate_t){0};
    vertical = (navMicoVioVertical_t){0};
    tofVertical = (navMicoVioVertical_t){0};
    invalidate(NAV_MICOVIO_WAIT);
    zReset();
    tofReset();
}

void navMicoVioImuUnavailable(void)
{
    sampleCount = 0;
    accNorthSum = 0.0f;
    accEastSum = 0.0f;
    accUpSum = 0.0f;
    accSampleCount = 0;
    invalidate(NAV_MICOVIO_IMU_GAP);
    zReset();
    tofReset();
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
        const float ax = alignmentCos * n - alignmentSin * e + s->bx;
        const float ay = alignmentSin * n + alignmentCos * e + s->by;
        const float dt = (end - from) * 1e-6f;
        const float dt2 = dt * dt;
        const float hdt2 = 0.5f * dt2;
        s->x += dt * s->vx + hdt2 * ax;
        s->y += dt * s->vy + hdt2 * ay;
        s->vx += dt * ax;
        s->vy += dt * ay;
        if (p) {
            // Exact continuous-time F*P*F^T + Q propagation for state [p, v, b_a]
            const float a00 = p->pp + dt * p->pv + hdt2 * p->pb;
            const float a01 = p->pv + dt * p->vv + hdt2 * p->vb;
            const float a02 = p->pb + dt * p->vb + hdt2 * p->bb;
            const float a11 = p->vv + dt * p->vb;
            const float a12 = p->vb + dt * p->bb;
            p->pp = a00 + dt * a01 + hdt2 * a02 + ACCEL_NOISE_PSD * (dt2 * dt * (1.0f / 3.0f));
            p->pv = a01 + dt * a02 + ACCEL_NOISE_PSD * hdt2;
            p->pb = a02;
            p->vv = a11 + dt * a12 + ACCEL_NOISE_PSD * dt;
            p->vb = a12 + ACCEL_BIAS_RW_PSD * hdt2;
            p->bb = p->bb + ACCEL_BIAS_RW_PSD * dt;
        }
        from = end;
    }
    return true;
}

static bool predictZToWithNoise(verticalMotion_t *s, covariance_t *p, uint32_t from, uint32_t to,
                                float accelNoisePsd, float biasRwPsd)
{
    unsigned i;
    if (!historyIndex(from, &i) || elapsed(to, from) < 0 || elapsed(to, history[latest].time) > 0) return false;
    while (elapsed(to, from) > 0) {
        const imuSample_t *left = &history[i];
        i = (i + 1) % HISTORY_LENGTH;
        const imuSample_t *right = &history[i];
        const uint32_t end = elapsed(to, right->time) < 0 ? to : right->time;
        const float middle = 0.5f * (fraction(from, left, right) + fraction(end, left, right));
        const float a = left->up + middle * (right->up - left->up) + s->b;
        const float dt = (end - from) * 1e-6f;
        const float dt2 = dt * dt;
        const float hdt2 = 0.5f * dt2;
        s->z += dt * s->v + hdt2 * a;
        s->v += dt * a;
        if (p) {
            const float a00 = p->pp + dt * p->pv + hdt2 * p->pb;
            const float a01 = p->pv + dt * p->vv + hdt2 * p->vb;
            const float a02 = p->pb + dt * p->vb + hdt2 * p->bb;
            const float a11 = p->vv + dt * p->vb;
            const float a12 = p->vb + dt * p->bb;
            p->pp = a00 + dt * a01 + hdt2 * a02 + accelNoisePsd * (dt2 * dt * (1.0f / 3.0f));
            p->pv = a01 + dt * a02 + accelNoisePsd * hdt2;
            p->pb = a02;
            p->vv = a11 + dt * a12 + accelNoisePsd * dt;
            p->vb = a12 + biasRwPsd * hdt2;
            p->bb = p->bb + biasRwPsd * dt;
        }
        from = end;
    }
    return true;
}

static bool predictZTo(verticalMotion_t *s, covariance_t *p, uint32_t from, uint32_t to)
{
    return predictZToWithNoise(s, p, from, to, Z_ACCEL_NOISE_PSD, Z_BIAS_RW_PSD);
}

static void publishRange(void)
{
    if (!tofInitialized) return;
    verticalMotion_t cur = tofPost;
    if (!predictZToWithNoise(&cur, NULL, tofFusedTime, history[latest].time,
                             TOF_Z_ACCEL_NOISE_PSD, TOF_Z_BIAS_RW_PSD)) {
        tofReset();
        return;
    }
    if (!isfinite(cur.z) || !isfinite(cur.v)) {
        tofReset();
        return;
    }
    tofVertical.altCm = cur.z;
    tofVertical.velCms = cur.v;
    tofVertical.accelBiasCmss = tofPost.b;
    tofVertical.pubTimeUs = history[latest].time;
    tofVertical.lastAcceptedRxUs = tofLastAcceptedRx;
    tofVertical.valid = true;
}

void navMicoVioObserveRange(float aglCm, uint32_t rxTimeUs)
{
    if (!isfinite(aglCm) || aglCm < 0.0f || aglCm > 1500.0f || !sampleCount) {
        return;
    }
    const uint32_t observed = rxTimeUs - TOF_Z_OBSERVATION_DELAY_US;
    unsigned i;
    if (!historyIndex(observed, &i)) {
        return;
    }
    if (tofInitialized && elapsed(rxTimeUs, tofLastAcceptedRx) > (int32_t)OBSERVATION_TIMEOUT_US) {
        tofReset();
    }
    if (tofInitialized && elapsed(observed, tofFusedTime) <= 0) {
        return;
    }

    const float obsVar = TOF_Z_POS_VARIANCE_CM2;
    if (!tofInitialized) {
        tofPost = (verticalMotion_t){aglCm, 0.0f, 0.0f};
        tofCov = (covariance_t){obsVar, 0.0f, 0.0f, TOF_Z_INIT_VEL_VAR, 0.0f, TOF_Z_INIT_BIAS_VAR};
        tofStepRejects = 0;
        tofVertical.epoch++;
        tofInitialized = true;
    } else {
        verticalMotion_t s = tofPost;
        covariance_t p = tofCov;
        if (!predictZToWithNoise(&s, &p, tofFusedTime, observed,
                                 TOF_Z_ACCEL_NOISE_PSD, TOF_Z_BIAS_RW_PSD)) {
            tofReset();
            return;
        }
        const float d = aglCm - s.z;
        if (fabsf(d) > TOF_Z_STEP_GATE_CM) {
            if (++tofStepRejects < TOF_Z_STEP_MAX_REJECTS) {
                return;
            }
            // Sustained step (e.g. flying over a table): re-anchor position without velocity spike.
            tofStepRejects = 0;
            s.z = aglCm;
            tofCov = p;
            tofPost = s;
            tofVertical.stepCount++;
        } else {
            tofStepRejects = 0;
            const float invS = 1.0f / (p.pp + obsVar);
            const float kp = p.pp * invS;
            const float kv = p.pv * invS;
            const float kb = p.pb * invS;
            s.z += kp * d;
            s.v += kv * d;
            s.b = fmaxf(-TOF_Z_BIAS_LIMIT_CMSS, fminf(TOF_Z_BIAS_LIMIT_CMSS, s.b + kb * d));
            tofCov = (covariance_t){
                kp * obsVar,
                kv * obsVar,
                kb * obsVar,
                fmaxf(0.0f, p.vv - kv * p.pv),
                p.vb - kv * p.pb,
                fmaxf(0.0f, p.bb - kb * p.pb),
            };
            tofPost = s;
        }
    }
    tofFusedTime = observed;
    tofLastAcceptedRx = rxTimeUs;
    publishRange();
}

static float verticalObservationVarianceCm2(const micoVioObservation_t *o)
{
    float scale = 1.0f;
    if (o->quality > 0 && o->quality < QUALITY_DEGRADED_THRESH) {
        const float qRatio = (float)QUALITY_DEGRADED_THRESH / (float)o->quality;
        scale = qRatio * qRatio;
    }
    return fmaxf(Z_POS_VARIANCE_CM2, fminf(Z_POS_VARIANCE_MAX_CM2, Z_POS_VARIANCE_CM2 * scale));
}

static void publishVertical(void)
{
    if (!zInitialized) return;
    verticalMotion_t cur = zPost;
    if (!predictZTo(&cur, NULL, zFusedTime, history[latest].time)) {
        zReset();
        return;
    }
    if (!isfinite(cur.z) || !isfinite(cur.v)) {
        zReset();
        return;
    }
    vertical.altCm = cur.z;
    vertical.velCms = cur.v;
    vertical.accelBiasCmss = zPost.b;
    vertical.pubTimeUs = history[latest].time;
    vertical.lastAcceptedRxUs = zLastAcceptedRx;
    vertical.valid = true;
}

static void observeVertical(const micoVioObservation_t *o, uint32_t rx)
{
    if (o->frameId != 20 || o->quality <= 0 || o->quality > 100 ||
        !o->altitudeValid || !isfinite(o->altitudeCm) || fabsf(o->altitudeCm) > 1e7f) {
        return;
    }
    const uint32_t observed = rx - Z_OBSERVATION_DELAY_US;
    unsigned i;
    if (!historyIndex(observed, &i)) {
        return;
    }
    if (zInitialized && elapsed(rx, zLastAcceptedRx) > (int32_t)OBSERVATION_TIMEOUT_US) {
        zReset();
    }
    if (zInitialized && elapsed(observed, zFusedTime) <= 0) {
        return;
    }

    const float obsVar = verticalObservationVarianceCm2(o);
    if (!zInitialized) {
        zPost = (verticalMotion_t){o->altitudeCm, 0.0f, 0.0f};
        zCov = (covariance_t){obsVar, 0.0f, 0.0f, Z_INIT_VEL_VAR, 0.0f, Z_INIT_BIAS_VAR};
        zFrameOffset = 0.0f;
        zLastRawAltCm = o->altitudeCm;
        vertical.epoch++;
        zInitialized = true;
    } else {
        verticalMotion_t s = zPost;
        covariance_t p = zCov;
        if (!predictZTo(&s, &p, zFusedTime, observed)) {
            zReset();
            return;
        }
        // Detect non-kinematic VIO map snaps strictly on raw inter-frame discontinuities
        // (not KF innovation) so velocity/bias observability is never lost on fast stops.
        const float dtS = (observed - zFusedTime) * 1e-6f;
        const float rawDeltaCm = o->altitudeCm - zLastRawAltCm;
        const float gapSlackCm = Z_STEP_JUMP_RATE_CMS * fmaxf(0.0f, dtS - 0.02f);
        zLastRawAltCm = o->altitudeCm;

        if (fabsf(rawDeltaCm) > Z_RESET_JUMP_CM + gapSlackCm) {
            zReset();
            return;
        }
        if (fabsf(rawDeltaCm) > Z_STEP_JUMP_CM + gapSlackCm) {
            zFrameOffset += rawDeltaCm;
            zCov = p;
            zPost = s;
            vertical.stepCount++;
        } else {
            const float d = (o->altitudeCm - zFrameOffset) - s.z;
            if (fabsf(d) > Z_MAX_INNOVATION_CM) {
                zReset();
                return;
            }
            const float invS = 1.0f / (p.pp + obsVar);
            const float kp = p.pp * invS;
            const float kv = p.pv * invS;
            const float kb = p.pb * invS;
            s.z += kp * d;
            s.v += kv * d;
            s.b = fmaxf(-Z_BIAS_LIMIT_CMSS, fminf(Z_BIAS_LIMIT_CMSS, s.b + kb * d));
            zCov = (covariance_t){
                kp * obsVar,
                kv * obsVar,
                kb * obsVar,
                fmaxf(0.0f, p.vv - kv * p.pv),
                p.vb - kv * p.pb,
                fmaxf(0.0f, p.bb - kb * p.pb),
            };
            zPost = s;
        }
    }
    zFusedTime = observed;
    zLastAcceptedRx = rx;
    publishVertical();
}

static float observationVarianceCm2(const micoVioObservation_t *o)
{
    float scale = 1.0f;
    if (o->positionVarianceValid && isfinite(o->positionVarianceCm2)) {
        const float covScale = o->positionVarianceCm2 / NOMINAL_POSE_COV_CM2;
        if (covScale > scale) {
            scale = covScale;
        }
    }
    if (o->quality > 0 && o->quality < QUALITY_DEGRADED_THRESH) {
        const float qRatio = (float)QUALITY_DEGRADED_THRESH / (float)o->quality;
        const float qScale = qRatio * qRatio;
        if (qScale > scale) {
            scale = qScale;
        }
    }
    return fmaxf(POSITION_VARIANCE_CM2, fminf(POSITION_VARIANCE_MAX_CM2, POSITION_VARIANCE_CM2 * scale));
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
    estimate.accelBiasXCmss = posterior.bx;
    estimate.accelBiasYCmss = posterior.by;
    estimate.yawDeg = wrapDegrees(history[latest].yaw + yawOffset);
    estimate.updateSeq++;
}

void navMicoVioImu(uint32_t nowUs, float accelNorthCmss, float accelEastCmss, float fcYawDeg, float accelUpCmss)
{
    if (!isfinite(accelNorthCmss) || !isfinite(accelEastCmss) || !isfinite(accelUpCmss) || !isfinite(fcYawDeg) ||
        fabsf(accelNorthCmss) > MAX_ACCEL_CMSS || fabsf(accelEastCmss) > MAX_ACCEL_CMSS ||
        fabsf(accelUpCmss) > MAX_ACCEL_CMSS || fabsf(fcYawDeg) > 360.0f) {
        navMicoVioImuUnavailable();
        return;
    }
    if (haveSensorClock && nowUs - lastDistinctRx > OBSERVATION_TIMEOUT_US) {
        sensorClockStale = true;
        if (estimate.status == NAV_MICOVIO_BAD_OBSERVATION) {
            invalidate(NAV_MICOVIO_STALE);
        }
    }
    if (accSampleCount) {
        const int32_t callDt = elapsed(nowUs, lastImuCallUs);
        if (callDt < 0 || (uint32_t)callDt > IMU_GAP_US) {
            navMicoVioImuUnavailable();
        }
    }
    // Boxcar-average high-rate (1 kHz) IMU samples across each 10 ms history bin to prevent aliasing.
    accNorthSum += accelNorthCmss;
    accEastSum += accelEastCmss;
    accUpSum += accelUpCmss;
    accSampleCount++;
    lastImuCallUs = nowUs;

    if (sampleCount) {
        const int32_t dt = elapsed(nowUs, history[latest].time);
        if (dt >= 0 && (uint32_t)dt < IMU_PERIOD_US) return;
        if (dt < 0 || (uint32_t)dt > IMU_GAP_US || fabsf(wrapDegrees(fcYawDeg - history[latest].yaw)) > 45.0f) {
            navMicoVioImuUnavailable();
            accNorthSum = accelNorthCmss;
            accEastSum = accelEastCmss;
            accUpSum = accelUpCmss;
            accSampleCount = 1;
            lastImuCallUs = nowUs;
        }
    }
    const float invCount = 1.0f / (float)accSampleCount;
    latest = (latest + 1) % HISTORY_LENGTH;
    history[latest] = (imuSample_t){nowUs, accNorthSum * invCount, accEastSum * invCount, accUpSum * invCount, fcYawDeg};
    accNorthSum = 0.0f;
    accEastSum = 0.0f;
    accUpSum = 0.0f;
    accSampleCount = 0;
    if (sampleCount < HISTORY_LENGTH) sampleCount++;
    if (initialized) {
        if (elapsed(nowUs, estimate.lastAcceptedRxUs) > (int32_t)OBSERVATION_TIMEOUT_US) invalidate(NAV_MICOVIO_STALE);
        else if (estimate.status != NAV_MICOVIO_BAD_OBSERVATION) publish();
    }
    if (zInitialized) {
        if (elapsed(nowUs, zLastAcceptedRx) > (int32_t)OBSERVATION_TIMEOUT_US) zReset();
        else publishVertical();
    }
    if (tofInitialized) {
        if (elapsed(nowUs, tofLastAcceptedRx) > (int32_t)OBSERVATION_TIMEOUT_US) tofReset();
        else publishRange();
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
            zReset();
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

    observeVertical(o, rx);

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
    const float obsVarCm2 = observationVarianceCm2(o);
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
        const float distSq = dx * dx + dy * dy;
        if (distSq > STEP_JUMP_MAX_CM * STEP_JUMP_MAX_CM || fabsf(dyaw) > 45.0f) {
            // Preserve the last posterior. A catastrophic jump cannot become a velocity impulse.
            if (estimate.status == NAV_MICOVIO_TRACKING) estimate.trackingLosses++;
            estimate.status = NAV_MICOVIO_BAD_OBSERVATION;
            return;
        }
        const float dt = (observed - fusedTime) * 1e-6f;
        const float jumpGate = STEP_JUMP_MIN_CM + STEP_JUMP_RATE_CMS * fmaxf(0.0f, dt - 0.02f);
        if (warmedUp && distSq > jumpGate * jumpGate) {
            // Non-kinematic VIO backend map step: absorb offset into position without
            // injecting a spurious velocity/bias impulse or breaking covariance PSD.
            s.x = o->northCm;
            s.y = o->eastCm;
            covariance = p;
        } else {
            const float invS = 1.0f / (p.pp + obsVarCm2);
            const float kp = p.pp * invS;
            const float kv = p.pv * invS;
            const float kb = p.pb * invS;
            s.x += kp * dx;
            s.y += kp * dy;
            s.vx += kv * dx;
            s.vy += kv * dy;
            s.bx = fmaxf(-ACCEL_BIAS_LIMIT_CMSS, fminf(ACCEL_BIAS_LIMIT_CMSS, s.bx + kb * dx));
            s.by = fmaxf(-ACCEL_BIAS_LIMIT_CMSS, fminf(ACCEL_BIAS_LIMIT_CMSS, s.by + kb * dy));
            covariance = (covariance_t){
                kp * obsVarCm2,
                kv * obsVarCm2,
                kb * obsVarCm2,
                fmaxf(0.0f, p.vv - kv * p.pv),
                p.vb - kv * p.pb,
                fmaxf(0.0f, p.bb - kb * p.pb),
            };
        }
        posterior = s;
        yawOffset = wrapDegrees(yawOffset + (dt / (YAW_ALIGNMENT_TAU_S + dt)) * dyaw);
        if (warmupSamples < 3) warmupSamples++;
    } else {
        posterior = (motion_t){o->northCm, o->eastCm, 0.0f, 0.0f, 0.0f, 0.0f};
        covariance = (covariance_t){obsVarCm2, 0.0f, 0.0f, INIT_VEL_VARIANCE, 0.0f, INIT_BIAS_VARIANCE};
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

const navMicoVioVertical_t *navMicoVioVertical(void)
{
    return &vertical;
}

bool navMicoVioVerticalValid(uint32_t nowUs)
{
    return vertical.valid && (uint32_t)(nowUs - vertical.lastAcceptedRxUs) <= OBSERVATION_TIMEOUT_US;
}

const navMicoVioVertical_t *navMicoVioRange(void)
{
    return &tofVertical;
}

bool navMicoVioRangeValid(uint32_t nowUs)
{
    return tofVertical.valid && (uint32_t)(nowUs - tofVertical.lastAcceptedRxUs) <= TOF_Z_TIMEOUT_US;
}
#endif
