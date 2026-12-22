#pragma once
#ifdef FIELD_LOG

#include <Arduino.h>
#include "IMUSensor.h"

// Field logger — records what the ears sense and do while worn, so the headpat
// filter and the animation can be tuned on real data (real hair, real ceilings,
// real head motion) instead of desk tests. Only compiled with -D FIELD_LOG
// (env foc_ears_fieldlog); the normal build contains none of this.
//
// Storage is the unused "spiffs" flash partition, append-only: flash can only be
// written after an erase, and an erase freezes both cores for tens of ms — too long
// for the FOC loop. So nothing is ever erased while the motors run. Recording
// continues across power cycles and stops when the partition is full.
//
// Boot button: a press is stored as a marker with its duration (short press =
// "that twitch was wrong"). Holding it for CLEAR_HOLD_MS reboots the board and
// erases the recordings during startup, before the motors are initialised.
//
// Read out with esptool (read_flash at the partition offset) and decode with
// the parser script; the record layout is defined in FieldLog.cpp.
namespace FieldLog
{
    // Call in setup() before the motors are initialised: erases the recordings if
    // a clear was requested, finds the end of earlier recordings, queues a boot record.
    void begin(uint8_t bootButtonPin);

    // Starts the writer task on core 1. Call after the other tasks are created.
    void startTask();

    // Called by Anim_Task on every sample (200 Hz). Gyro and acceleration are
    // averaged over 4 samples, everything else is taken from the latest one; one
    // record is stored per 4 samples (50 Hz).
    void addMotionSample(const IMUSensor::State &imu, float rightTarget, float leftTarget, float headpatIntensity);

    // Called by Anim_Task on every new distance reading (~10 Hz).
    void addDistanceReading(uint16_t distanceMm, uint8_t rangeStatus, float signalMcps, float ambientMcps, float activePixels);
}

#endif
