/*
 * This file is part of INAV.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <cmath>
#include <cstdint>

extern "C" {
#include "platform.h"
#include "navigation/navigation_micovio.h"
}

#include "gtest/gtest.h"

namespace {

micoVioObservation_t makeOdom(uint32_t rxUs, uint64_t sensorUs, float northCm, float eastCm,
                              float altCm, float yawDeg, int8_t quality = 100, uint8_t resetCounter = 0)
{
    micoVioObservation_t o = {};
    o.odometryTimeUs = sensorUs;
    o.odometryRxTimeUs = rxUs;
    o.odometrySystem = 1;
    o.odometryComponent = 197;
    o.frameId = 20;
    o.childFrameId = 12;
    o.quality = quality;
    o.resetCounter = resetCounter;
    o.northCm = northCm;
    o.eastCm = eastCm;
    o.altitudeCm = altCm;
    o.yawDegrees = yawDeg;
    o.positionVarianceCm2 = 15.0f;
    o.positionVarianceValid = true;
    o.positionValid = true;
    o.altitudeValid = true;
    o.yawValid = true;
    return o;
}

class NavMicoVioTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        navMicoVioReset();
    }
};

TEST_F(NavMicoVioTest, OdomZTracks100msDelayedMotionAbsorbsRawStepAndAvoidsStopRunaway)
{
    uint32_t t = 1000000;
    // Warm up ODOM-z Z-KF at 100 cm with -10 cm/s^2 vertical IMU bias.
    for (int step = 0; step < 800; step++) {
        t += 10000;
        navMicoVioImu(t, 0.0f, 0.0f, 0.0f, -10.0f);
        if (step >= 12 && step % 2 == 0) {
            const micoVioObservation_t o = makeOdom(t, (uint64_t)t, 0.0f, 0.0f, 100.0f, 0.0f);
            navMicoVioObserve(&o);
        }
    }
    ASSERT_TRUE(navMicoVioVerticalValid(t));
    const navMicoVioVertical_t *vz = navMicoVioVertical();
    EXPECT_NEAR(vz->altCm, 100.0f, 0.5f);
    EXPECT_NEAR(vz->velCms, 0.0f, 1.0f);
    EXPECT_NEAR(vz->accelBiasCmss, +10.0f, 2.5f);

    // Track C1-smooth 0.4 Hz, 20 cm p2p oscillation with 100 ms ODOM-z lag.
    const float ampCm = 10.0f;
    const float omega = 2.0f * 3.14159265f * 0.4f;
    const uint32_t tSinStart = t;
    float maxPosErr = 0.0f;
    float maxVelErr = 0.0f;
    for (int step = 1; step <= 250; step++) {
        t += 10000;
        const float sNow = (t - tSinStart) * 1e-6f;
        const float trueZ = 100.0f + ampCm * (1.0f - cosf(omega * sNow));
        const float trueV = ampCm * omega * sinf(omega * sNow);
        const float trueA = ampCm * omega * omega * cosf(omega * sNow);
        navMicoVioImu(t, 0.0f, 0.0f, 0.0f, trueA - 10.0f);
        if (step % 2 == 0) {
            const float sObs = fmaxf(0.0f, sNow - 0.100f);
            const float obsZ = 100.0f + ampCm * (1.0f - cosf(omega * sObs));
            const micoVioObservation_t o = makeOdom(t, (uint64_t)t, 0.0f, 0.0f, obsZ, 0.0f);
            navMicoVioObserve(&o);
        }
        if (step >= 50) {
            vz = navMicoVioVertical();
            maxPosErr = fmaxf(maxPosErr, fabsf(vz->altCm - trueZ));
            maxVelErr = fmaxf(maxVelErr, fabsf(vz->velCms - trueV));
        }
    }
    EXPECT_LT(maxPosErr, 0.45f);
    EXPECT_LT(maxVelErr, 1.2f);

    // Inject a 12 cm raw VIO Z map snap (8..30 cm) -> absorbed cleanly with zero velocity spike.
    const float zBeforeStep = navMicoVioVertical()->altCm;
    t += 20000;
    navMicoVioImu(t - 10000, 0.0f, 0.0f, 0.0f, -10.0f);
    navMicoVioImu(t, 0.0f, 0.0f, 0.0f, -10.0f);
    {
        const micoVioObservation_t o = makeOdom(t, (uint64_t)t, 0.0f, 0.0f, zBeforeStep + 12.0f, 0.0f);
        navMicoVioObserve(&o);
    }
    vz = navMicoVioVertical();
    EXPECT_TRUE(vz->valid);
    EXPECT_EQ(vz->stepCount, 1u);
    EXPECT_NEAR(vz->altCm, zBeforeStep, 1.5f);
    EXPECT_NEAR(vz->velCms, 0.0f, 2.0f);

    // Inject a >30 cm raw relocalization jump -> resets Z-KF and increments epoch on next packet.
    const uint32_t epochBefore = vz->epoch;
    t += 20000;
    navMicoVioImu(t - 10000, 0.0f, 0.0f, 0.0f, -10.0f);
    navMicoVioImu(t, 0.0f, 0.0f, 0.0f, -10.0f);
    {
        const micoVioObservation_t o = makeOdom(t, (uint64_t)t, 0.0f, 0.0f, zBeforeStep + 60.0f, 0.0f);
        navMicoVioObserve(&o);
    }
    EXPECT_FALSE(navMicoVioVerticalValid(t));

    t += 20000;
    navMicoVioImu(t - 10000, 0.0f, 0.0f, 0.0f, -10.0f);
    navMicoVioImu(t, 0.0f, 0.0f, 0.0f, -10.0f);
    {
        const micoVioObservation_t o = makeOdom(t, (uint64_t)t, 0.0f, 0.0f, zBeforeStep + 60.0f, 0.0f);
        navMicoVioObserve(&o);
    }
    vz = navMicoVioVertical();
    EXPECT_TRUE(navMicoVioVerticalValid(t));
    EXPECT_EQ(vz->epoch, epochBefore + 1u);
}

TEST_F(NavMicoVioTest, DirectRangeZTracks50msDelayedMotionAndRejectsTransientObstacle)
{
    uint32_t t = 1000000;
    for (int step = 0; step < 800; step++) {
        t += 10000;
        navMicoVioImu(t, 0.0f, 0.0f, 0.0f, -15.0f);
        if (step >= 10 && step % 2 == 0) {
            navMicoVioObserveRange(100.0f, t);
        }
    }
    ASSERT_TRUE(navMicoVioRangeValid(t));
    const navMicoVioVertical_t *rz = navMicoVioRange();
    EXPECT_NEAR(rz->altCm, 100.0f, 0.5f);
    EXPECT_NEAR(rz->velCms, 0.0f, 1.0f);
    EXPECT_NEAR(rz->accelBiasCmss, +15.0f, 2.5f);

    const float ampCm = 10.0f;
    const float omega = 2.0f * 3.14159265f * 0.4f;
    const uint32_t tSinStart = t;
    float maxPosErr = 0.0f;
    float maxVelErr = 0.0f;
    for (int step = 1; step <= 250; step++) {
        t += 10000;
        const float sNow = (t - tSinStart) * 1e-6f;
        const float trueZ = 100.0f + ampCm * (1.0f - cosf(omega * sNow));
        const float trueV = ampCm * omega * sinf(omega * sNow);
        const float trueA = ampCm * omega * omega * cosf(omega * sNow);
        navMicoVioImu(t, 0.0f, 0.0f, 0.0f, trueA - 15.0f);
        if (step % 2 == 0) {
            const float sObs = fmaxf(0.0f, sNow - 0.050f);
            const float obsZ = 100.0f + ampCm * (1.0f - cosf(omega * sObs));
            navMicoVioObserveRange(obsZ, t);
        }
        if (step >= 50) {
            rz = navMicoVioRange();
            maxPosErr = fmaxf(maxPosErr, fabsf(rz->altCm - trueZ));
            maxVelErr = fmaxf(maxVelErr, fabsf(rz->velCms - trueV));
        }
    }
    EXPECT_LT(maxPosErr, 0.35f);
    EXPECT_LT(maxVelErr, 1.0f);

    // Reject transient 80 cm table step for < 10 frames, then re-anchor cleanly at 10.
    const float zBeforeStep = navMicoVioRange()->altCm;
    for (int k = 0; k < 5; k++) {
        t += 20000;
        navMicoVioImu(t - 10000, 0.0f, 0.0f, 0.0f, -15.0f);
        navMicoVioImu(t, 0.0f, 0.0f, 0.0f, -15.0f);
        navMicoVioObserveRange(zBeforeStep + 80.0f, t);
    }
    rz = navMicoVioRange();
    EXPECT_EQ(rz->stepCount, 0u);
    EXPECT_NEAR(rz->altCm, zBeforeStep, 1.0f);

    for (int k = 0; k < 5; k++) {
        t += 20000;
        navMicoVioImu(t - 10000, 0.0f, 0.0f, 0.0f, -15.0f);
        navMicoVioImu(t, 0.0f, 0.0f, 0.0f, -15.0f);
        navMicoVioObserveRange(zBeforeStep + 80.0f, t);
    }
    rz = navMicoVioRange();
    EXPECT_EQ(rz->stepCount, 1u);
    EXPECT_NEAR(rz->altCm, zBeforeStep + 80.0f, 1.0f);
}

} // namespace
