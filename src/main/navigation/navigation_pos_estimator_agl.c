/*
 * This file is part of INAV Project.
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this file,
 * You can obtain one at http://mozilla.org/MPL/2.0/.
 *
 * Alternatively, the contents of this file may be used under the terms
 * of the GNU General Public License Version 3, as described below:
 *
 * This file is free software: you may copy, redistribute and/or modify
 * it under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General
 * Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see http://www.gnu.org/licenses/.
 */

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#include "platform.h"

#include "build/build_config.h"
#include "build/debug.h"

#include "navigation/navigation.h"
#include "navigation/navigation_private.h"
#include "navigation/navigation_pos_estimator_private.h"

#include "sensors/rangefinder.h"
#include "sensors/barometer.h"

extern navigationPosEstimator_t posEstimator;

#ifdef USE_RANGEFINDER
/**
 * Read surface and update alt/vel topic
 *  Function is called from TASK_RANGEFINDER at arbitrary rate - as soon as new measurements are available
 */
void updatePositionEstimator_SurfaceTopic(timeUs_t currentTimeUs, float newSurfaceAlt)
{
    const float surfaceDtUs = currentTimeUs - posEstimator.surface.lastUpdateTime;
    uint8_t newReliabilityMeasurement = 0;  // default to 0 for negative values, out of range or failed hardware
    bool surfaceMeasurementWithinRange = false;
    bool resetReliability = surfaceDtUs > MS2US(INAV_SURFACE_TIMEOUT_MS);
#ifdef USE_MICOVIO
    // Time spent without a usable sample is not evidence of a good return.
    if (rangefinderConfig()->rangefinder_hardware == RANGEFINDER_MICOVIO && posEstimator.surface.alt < 0) {
        resetReliability = true;
    }
#endif

    posEstimator.surface.lastUpdateTime = currentTimeUs;

    if (newSurfaceAlt >= 0 && newSurfaceAlt <= positionEstimationConfig()->max_surface_altitude) {
        newReliabilityMeasurement = 1;
        surfaceMeasurementWithinRange = true;
        posEstimator.surface.alt = newSurfaceAlt;
    }
#ifdef USE_MICOVIO
    else if (rangefinderConfig()->rangefinder_hardware == RANGEFINDER_MICOVIO) {
        // The adapter reports loss once. Retire the previous observation now,
        // then let subsequent good observations build confidence again.
        posEstimator.surface.alt = RANGEFINDER_OUT_OF_RANGE;
        posEstimator.surface.reliability = 0.0f;
        return;
    }
#endif

    /* Reliability is a measure of confidence of rangefinder measurement. It's increased with each valid sample and decreased with each invalid sample */
    if (resetReliability) {
        posEstimator.surface.reliability = 0.0f;
    }
    else {
        const float surfaceDt = US2S(surfaceDtUs);
        const float relAlpha = surfaceDt / (surfaceDt + RANGEFINDER_RELIABILITY_RC_CONSTANT);
        posEstimator.surface.reliability = posEstimator.surface.reliability * (1.0f - relAlpha) + newReliabilityMeasurement * relAlpha;

        // Update average sonar altitude if range is good
        if (surfaceMeasurementWithinRange) {
            pt1FilterApply3(&posEstimator.surface.avgFilter, newSurfaceAlt, surfaceDt);
        }
    }
}
#endif

#if defined(USE_MICOVIO) && defined(USE_RANGEFINDER) && defined(USE_BARO)
#define AGL_INERTIAL_COAST_S           0.5f
#define AGL_GLOBAL_RAMP_S              1.5f
#define AGL_GLOBAL_FREQUENCY           0.8f  // rad/s
#define AGL_GLOBAL_CORRECTION_CMSS   100.0f
#define AGL_NO_REFERENCE_DAMPING_HZ    1.0f
#define AGL_ACCEL_BIAS_LIMIT_CMSS     15.0f
#define AGL_ACCEL_BIAS_TAU_S           2.0f
#define AGL_RANGE_RAMP_S               0.4f
#define AGL_GLOBAL_RESET_CM           10.0f  // unexpected change within one estimator tick

static void bridgeMicoVioRangeLoss(const estimationContext_t *ctx, bool entering, float previousAlt, float previousVel)
{
    navPositionEstimatorESTIMATE_t *est = &posEstimator.est;
    navMicoVioAglBridge_t *bridge = &est->aglBridge;
    const float dt = ctx->dt;
    bridge->rangeAccelCorrection /= 1.0f + dt / AGL_ACCEL_BIAS_TAU_S;
    float accel = posEstimator.imu.accelNEU.z * posEstimator.imu.accWeightFactor + bridge->rangeAccelCorrection;
    const bool globalAvailable = (ctx->newFlags & (EST_BARO_VALID | EST_GPS_Z_VALID)) &&
        est->epv < positionEstimationConfig()->max_eph_epv;
    const float globalStep = est->pos.z - bridge->previousGlobalAlt;
    // Use a currently valid global reference at loss. If that reference is
    // subsequently lost or reset, short validity pulses cannot establish a datum.
    if (entering || !globalAvailable || fabsf(globalStep - est->vel.z * dt) > AGL_GLOBAL_RESET_CM) {
        bridge->globalValidAge = entering && globalAvailable ? AGL_INERTIAL_COAST_S : 0;
    } else {
        bridge->globalValidAge = MIN(bridge->globalValidAge + dt, AGL_INERTIAL_COAST_S);
    }
    const bool globalValid = globalAvailable && bridge->globalValidAge >= AGL_INERTIAL_COAST_S;
    if (globalValid && (entering || !bridge->hasGlobalReference)) {
        // Only changes in global Z since acquiring this datum convey AGL information.
        bridge->globalOffset = est->pos.z - previousAlt;
    }
    bridge->previousGlobalAlt = est->pos.z;
    bridge->hasGlobalReference = globalValid;
    // A flickering global reference must not restart the inertial-only interval.
    if (entering) {
        bridge->lossAge = 0;
    }
    const float weight = constrainf((bridge->lossAge - AGL_INERTIAL_COAST_S) / AGL_GLOBAL_RAMP_S, 0, 1);
    bridge->lossAge = MIN(bridge->lossAge + dt, AGL_INERTIAL_COAST_S + AGL_GLOBAL_RAMP_S);
    float nextVel;
    if (globalValid) {
        const float positionError = (est->pos.z - bridge->globalOffset) - previousAlt;
        const float velocityError = est->vel.z - previousVel;
        const float correction = sq(AGL_GLOBAL_FREQUENCY) * positionError + 2.0f * AGL_GLOBAL_FREQUENCY * velocityError;
        accel += weight * constrainf(correction, -AGL_GLOBAL_CORRECTION_CMSS, AGL_GLOBAL_CORRECTION_CMSS);
        nextVel = previousVel + accel * dt;
    } else {
        // No height reference. Coast briefly, then remove inertial bias drive
        // and damp velocity so a stationary vehicle cannot drift indefinitely.
        nextVel = (previousVel + (1.0f - weight) * accel * dt) / (1.0f + weight * AGL_NO_REFERENCE_DAMPING_HZ * dt);
    }
    est->aglAlt = previousAlt + 0.5f * (previousVel + nextVel) * dt;
    est->aglVel = nextVel;
}
#endif

void estimationCalculateAGL(estimationContext_t * ctx)
{
#if defined(USE_RANGEFINDER) && defined(USE_BARO)
#ifdef USE_MICOVIO
    const bool useMicoVio = rangefinderConfig()->rangefinder_hardware == RANGEFINDER_MICOVIO;
    const navAGLEstimateQuality_e previousQuality = posEstimator.est.aglQual;
    const float previousAlt = posEstimator.est.aglAlt;
    const float previousVel = posEstimator.est.aglVel;
#endif
    if ((ctx->newFlags & EST_SURFACE_VALID) && (ctx->newFlags & EST_BARO_VALID)) {
        navAGLEstimateQuality_e newAglQuality = posEstimator.est.aglQual;
        bool resetSurfaceEstimate = false;
        switch (posEstimator.est.aglQual) {
            case SURFACE_QUAL_LOW:
                if (posEstimator.surface.reliability >= RANGEFINDER_RELIABILITY_HIGH_THRESHOLD) {
                    newAglQuality = SURFACE_QUAL_HIGH;
                    resetSurfaceEstimate = true;
                }
                else if (posEstimator.surface.reliability >= RANGEFINDER_RELIABILITY_LOW_THRESHOLD) {
                    newAglQuality = SURFACE_QUAL_LOW;
                }
                else {
                    newAglQuality = SURFACE_QUAL_LOW;
                }
                break;

            case SURFACE_QUAL_MID:
                if (posEstimator.surface.reliability >= RANGEFINDER_RELIABILITY_HIGH_THRESHOLD) {
                    newAglQuality = SURFACE_QUAL_HIGH;
                }
                else if (posEstimator.surface.reliability >= RANGEFINDER_RELIABILITY_LOW_THRESHOLD) {
                    newAglQuality = SURFACE_QUAL_MID;
                }
                else {
                    newAglQuality = SURFACE_QUAL_LOW;
                }
                break;

            case SURFACE_QUAL_HIGH:
                if (posEstimator.surface.reliability >= RANGEFINDER_RELIABILITY_HIGH_THRESHOLD) {
                    newAglQuality = SURFACE_QUAL_HIGH;
                }
                else if (posEstimator.surface.reliability >= RANGEFINDER_RELIABILITY_LOW_THRESHOLD) {
                    newAglQuality = SURFACE_QUAL_MID;
                }
                else {
                    newAglQuality = SURFACE_QUAL_LOW;
                }
                break;
        }

        posEstimator.est.aglQual = newAglQuality;

#ifdef USE_MICOVIO
        if (useMicoVio && resetSurfaceEstimate && posEstimator.est.aglBridge.hadTrustedRange) {
            // Continue from the inertial bridge; converge to range through the native innovations.
            resetSurfaceEstimate = false;
            posEstimator.est.aglBridge.recoveryRemaining = AGL_RANGE_RAMP_S;
        }
#endif
        if (resetSurfaceEstimate) {
            posEstimator.est.aglAlt = pt1FilterGetLastOutput(&posEstimator.surface.avgFilter);
            // If we have acceptable average estimate
            if (posEstimator.est.epv < positionEstimationConfig()->max_eph_epv) {
                posEstimator.est.aglVel = posEstimator.est.vel.z;
                posEstimator.est.aglOffset = posEstimator.est.pos.z - posEstimator.surface.alt;
            }
            else {
                posEstimator.est.aglVel = 0;
                posEstimator.est.aglOffset = 0;
            }
        }

        // Update estimate
        posEstimator.est.aglAlt += posEstimator.est.aglVel * ctx->dt;
        posEstimator.est.aglAlt += posEstimator.imu.accelNEU.z * sq(ctx->dt) / 2.0f * posEstimator.imu.accWeightFactor;
        posEstimator.est.aglVel += posEstimator.imu.accelNEU.z * ctx->dt * posEstimator.imu.accWeightFactor;

        // Apply correction
        if (posEstimator.est.aglQual == SURFACE_QUAL_HIGH) {
            // Correct estimate from rangefinder
            const float surfaceResidual = posEstimator.surface.alt - posEstimator.est.aglAlt;
            const float bellCurveScaler = scaleRangef(bellCurve(surfaceResidual, 75.0f), 0.0f, 1.0f, 0.1f, 1.0f);

            const float velocityInnovation = surfaceResidual * positionEstimationConfig()->w_z_surface_v * sq(bellCurveScaler) * sq(posEstimator.surface.reliability);
            float correctionDt = ctx->dt;
#ifdef USE_MICOVIO
            if (useMicoVio && posEstimator.est.aglBridge.recoveryRemaining > 0) {
                correctionDt *= 1.0f - posEstimator.est.aglBridge.recoveryRemaining / AGL_RANGE_RAMP_S;
                posEstimator.est.aglBridge.recoveryRemaining = MAX(0.0f, posEstimator.est.aglBridge.recoveryRemaining - ctx->dt);
            } else if (useMicoVio) {
                // The slow, bounded part of the velocity innovation estimates
                // the acceleration correction lost when range updates stop.
                const float sample = constrainf(velocityInnovation, -AGL_ACCEL_BIAS_LIMIT_CMSS, AGL_ACCEL_BIAS_LIMIT_CMSS);
                posEstimator.est.aglBridge.rangeAccelCorrection += ctx->dt / (AGL_ACCEL_BIAS_TAU_S + ctx->dt) *
                    (sample - posEstimator.est.aglBridge.rangeAccelCorrection);
            }
#endif
            posEstimator.est.aglAlt += surfaceResidual * positionEstimationConfig()->w_z_surface_p * bellCurveScaler * posEstimator.surface.reliability * correctionDt;
            posEstimator.est.aglVel += velocityInnovation * correctionDt;

            // Update estimate offset
            if ((posEstimator.est.aglQual == SURFACE_QUAL_HIGH) && (posEstimator.est.epv < positionEstimationConfig()->max_eph_epv)) {
                posEstimator.est.aglOffset = posEstimator.est.pos.z - pt1FilterGetLastOutput(&posEstimator.surface.avgFilter);
            }
        }
        else if (posEstimator.est.aglQual == SURFACE_QUAL_MID) {
            // Correct estimate from altitude fused from rangefinder and global altitude
            const float estAltResidual = (posEstimator.est.pos.z - posEstimator.est.aglOffset) - posEstimator.est.aglAlt;
            const float surfaceResidual = posEstimator.surface.alt - posEstimator.est.aglAlt;
            const float surfaceWeightScaler = scaleRangef(bellCurve(surfaceResidual, 50.0f), 0.0f, 1.0f, 0.1f, 1.0f) * posEstimator.surface.reliability;
            const float mixedResidual = surfaceResidual * surfaceWeightScaler + estAltResidual * (1.0f - surfaceWeightScaler);

            posEstimator.est.aglAlt += mixedResidual * positionEstimationConfig()->w_z_surface_p * ctx->dt;
            posEstimator.est.aglVel += mixedResidual * positionEstimationConfig()->w_z_surface_v * ctx->dt;
        }
        else {  // SURFACE_QUAL_LOW
            // In this case rangefinder can't be trusted - simply use global altitude
            posEstimator.est.aglAlt = posEstimator.est.pos.z - posEstimator.est.aglOffset;
            posEstimator.est.aglVel = posEstimator.est.vel.z;
        }
    }
    else {
        posEstimator.est.aglAlt = posEstimator.est.pos.z - posEstimator.est.aglOffset;
        posEstimator.est.aglVel = posEstimator.est.vel.z;
        posEstimator.est.aglQual = SURFACE_QUAL_LOW;
    }

#ifdef USE_MICOVIO
    if (useMicoVio) {
        if (posEstimator.est.aglQual == SURFACE_QUAL_HIGH) {
            posEstimator.est.aglBridge.hadTrustedRange = true;
        } else if (posEstimator.est.aglQual == SURFACE_QUAL_LOW && posEstimator.est.aglBridge.hadTrustedRange) {
            bridgeMicoVioRangeLoss(ctx, previousQuality != SURFACE_QUAL_LOW, previousAlt, previousVel);
        }
    }
#endif

    DEBUG_SET(DEBUG_AGL, 0, posEstimator.surface.reliability * 1000);
    DEBUG_SET(DEBUG_AGL, 1, posEstimator.est.aglQual);
    DEBUG_SET(DEBUG_AGL, 2, posEstimator.est.aglAlt);
    DEBUG_SET(DEBUG_AGL, 3, posEstimator.est.aglVel);

#else
    UNUSED(ctx);
    posEstimator.est.aglAlt = posEstimator.est.pos.z;
    posEstimator.est.aglVel = posEstimator.est.vel.z;
    posEstimator.est.aglQual = SURFACE_QUAL_LOW;
#endif
}
