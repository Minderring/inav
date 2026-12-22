/*
 * This file is part of INAV.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    volatile uint32_t rxBytes;     // Bytes delivered by the UART driver, including FIFO drops.
    volatile uint32_t rxOverruns;  // Bytes discarded when the receiver FIFO is full.
    uint32_t validFrames;          // CRC-valid MAVLink 2 frames in the common dialect.
    uint32_t distanceFrames;
    uint32_t odometryFrames;
    uint32_t frameErrors;          // Invalid frames, or partial frames abandoned on timeout/overflow.
    uint32_t sequenceGaps;         // Inferred forward gaps, tracked per system/component.
    bool portOpen;
} micoVioStats_t;

// Latest decoded sensor reports. Local north/east name the sensor's fixed
// local X/Y axes; geographical north is not established by the sensor.
typedef struct {
    uint32_t distanceRxTimeUs;
    uint32_t distanceTimeMs;
    uint16_t distanceCm;
    uint8_t distanceQuality;
    uint8_t distanceOrientation;

    uint32_t odometryRxTimeUs;
    uint8_t odometrySystem, odometryComponent;
    uint64_t odometryTimeUs;
    uint8_t frameId;
    uint8_t childFrameId;
    uint8_t resetCounter;
    int8_t quality;
    float northCm;
    float eastCm;
    float altitudeCm;    // Upwards from local origin (-z * 100).
    float positionVarianceCm2; // Max horizontal position variance from pose_covariance[0,6] (cm^2).
    float northVelocityCms;
    float eastVelocityCms;
    float yawDegrees;    // Clockwise from the local X axis.
    bool positionValid;
    bool positionVarianceValid;
    bool altitudeValid;
    bool velocityValid;
    bool yawValid;

    // Range fields describe the last distinct report from the downward sensor (ID 0).
    bool distanceReceived;
    uint16_t distanceMinCm;
    uint16_t distanceMaxCm;
} micoVioObservation_t;

#define MICOVIO_RANGE_TIMEOUT_US 150000U

typedef enum {
    MICOVIO_RANGE_NO_UPDATE,
    MICOVIO_RANGE_VALID,
    MICOVIO_RANGE_INVALID,
    MICOVIO_RANGE_STALE
} micoVioRangeResult_e;

// Single consumer. Reports each sample or timeout once; distance is along the beam.
micoVioRangeResult_e micoVioReadRange(uint32_t nowUs, uint16_t *distanceCm);
struct rangefinderDev_s;
bool micoVioRangefinderDetect(struct rangefinderDev_s *dev);

bool micoVioInit(void);
void micoVioUpdate(uint32_t nowUs);
// Single-producer entry point. Timestamps are the FC microsecond clock at byte arrival.
void micoVioReceiveByte(uint8_t byte, uint32_t rxTimeUs);
const micoVioStats_t *micoVioGetStats(void);
const micoVioObservation_t *micoVioGetObservation(void);

// Called once after decoding each #331, in cooperative task context.
void micoVioSetOdometryObserver(void (*observer)(const micoVioObservation_t *));
