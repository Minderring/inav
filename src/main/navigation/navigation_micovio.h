/*
 * This file is part of INAV.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include "io/micovio.h"

typedef enum {
    NAV_MICOVIO_WAIT,
    NAV_MICOVIO_WARMUP,
    NAV_MICOVIO_TRACKING,
    NAV_MICOVIO_BAD_OBSERVATION,
    NAV_MICOVIO_STALE,
    NAV_MICOVIO_IMU_GAP,
} navMicoVioStatus_e;

// Local horizontal axes of MAV_FRAME_LOCAL_FRD. The heading is clockwise from X,
// in [-180,180) degrees. Only TRACKING has a fully initialized velocity estimate.
typedef struct {
    float xCm, yCm, vxCms, vyCms, yawDeg;
    float accelBiasXCmss, accelBiasYCmss;                 // estimated LOCAL_FRD horizontal accel bias
    float innovationXCm, innovationYCm, innovationYawDeg; // pre-update at observation time
    uint32_t lastAcceptedRxUs, acceptedCount, epoch;       // epoch increments on reinitialization
    uint32_t updateSeq;                                   // monotonic counter incremented on each publish
    uint32_t trackingLosses;    // catches transient losses between flight-control ticks
    navMicoVioStatus_e status;                            // non-tracking fields may retain their last value
} navMicoVioEstimate_t;

typedef struct {
    float altCm, velCms, accelBiasCmss;
    uint32_t pubTimeUs, lastAcceptedRxUs, epoch, stepCount;
    bool valid;
} navMicoVioVertical_t;

bool navMicoVioHoldEnabled(void);
bool navMicoVioTracking(uint32_t nowUs);
void navMicoVioReset(void);
void navMicoVioImuUnavailable(void);
void navMicoVioImu(uint32_t nowUs, float accelNorthCmss, float accelEastCmss, float fcYawDeg, float accelUpCmss);
void navMicoVioObserve(const micoVioObservation_t *observation);
void navMicoVioObserveRange(float aglCm, uint32_t rxTimeUs);
const navMicoVioEstimate_t *navMicoVioEstimate(void);
const navMicoVioVertical_t *navMicoVioVertical(void);
bool navMicoVioVerticalValid(uint32_t nowUs);
const navMicoVioVertical_t *navMicoVioRange(void);
bool navMicoVioRangeValid(uint32_t nowUs);
