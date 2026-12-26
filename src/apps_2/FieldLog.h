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

    // What the animation layers did on one sample, so the gates (walking, social)
    // and the random layers (listen, flicks) can be checked on real data instead of
    // re-derived offline.
    struct AnimationState
    {
        float gaitLateral = 0.0f, gaitVertical = 0.0f; // envelopes / GAIT_SATURATION; the walking gate uses the smaller one
        float nod = 0.0f, look = 0.0f, social = 0.0f;   // normalised indices, 0..1
        float rightListenIntensity = 0.0f, leftListenIntensity = 0.0f;
        float rightListenPosition = 0.0f, leftListenPosition = 0.0f; // rad: where listening pulls each ear
        float rightFlick = 0.0f, leftFlick = 0.0f;                   // rad
        float turnHold = 0.0f;                                       // rad: trailing head turn
    };

    // What the motors actually did, to compare against the commanded targets (26.12: an ear
    // was seen releasing slowly while its command released in 0.2 s).
    struct MotorState
    {
        float rightAngle = 0.0f, leftAngle = 0.0f;               // rad, measured by the encoder, same frame as the targets
        float rightVoltage = 0.0f, leftVoltage = 0.0f;           // V, |q-axis voltage| applied
        float rightVoltageLimit = 0.0f, leftVoltageLimit = 0.0f; // V, after the I²t limiter
    };

    // Called by Anim_Task on every sample (200 Hz). Gyro and acceleration are
    // averaged over 4 samples, everything else is taken from the latest one; one
    // motion record is stored per 4 samples (50 Hz), one animation record per 8 (25 Hz).
    void addMotionSample(const IMUSensor::State &imu, float rightTarget, float leftTarget, float headpatIntensity,
                         const AnimationState &animation);

    // Called by Anim_Task on every sample (200 Hz); one motor record per 8 samples (25 Hz).
    void addMotorSample(const MotorState &motors);

    // Called by Anim_Task on every new distance reading (~10 Hz).
    void addDistanceReading(uint16_t distanceMm, uint8_t rangeStatus, float signalMcps, float ambientMcps, float activePixels);
}

#endif
