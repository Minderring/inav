/*
 * This file is part of INAV.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    NAV_MICOVIO_HOLD_OFF,
    NAV_MICOVIO_HOLD_WAIT,
    NAV_MICOVIO_HOLD_LOCKED,
    NAV_MICOVIO_HOLD_ATTI,
    NAV_MICOVIO_HOLD_CRUISE,
} navMicoVioHoldStatus_e;

typedef struct {
    float targetX, targetY;       // LOCAL_FRD cm
    float targetVx, targetVy;     // LOCAL_FRD cm/s
    float targetYawDeg;           // LOCAL_FRD heading lock target [-180, 180) deg
    int16_t rollDd, pitchDd;      // automatic deci-degree demands, positive right / forward
    uint32_t locks;               // increments on acquisition and stick-release lock
    navMicoVioHoldStatus_e status;
    bool headingLocked;
} navMicoVioHold_t;

const navMicoVioHold_t *navMicoVioHold(void);
bool navMicoVioHoldRequested(void);
void navMicoVioHoldStop(void);
bool navMicoVioHeadingErrorDeg(float *errorDeg);
