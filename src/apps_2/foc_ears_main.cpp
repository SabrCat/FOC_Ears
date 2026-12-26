#include "Arduino.h"
#include "esp_task_wdt.h"
#include "esp_system.h"
#include "SPI.h"
#include "SimpleFOC.h"
#include "SimpleFOCDrivers.h"
#include "encoders/MT6701/MagneticSensorMT6701SSI.h"
#include <FastLED.h>
#include <VL53L1X.h>
#include "IMUSensor.h"
#include "EarMotor.h"
#include "board_config.h" // ACTIVE_BOARD — per-unit calibration + capability profile
#include "HeadpatSwitch.h"
#include "PoseMix.h"
#ifdef FIELD_LOG
#include "FieldLog.h"
#endif

// ============================================================================
#pragma region CONFIGURATION
// ============================================================================

// Pins - I2C
#define I2C_SDA 17
#define I2C_SCL 18

// Pins - SPI (Angle Sensors)
#define SENSOR_SPI_CLK 9
#define SENSOR_SPI_MISO 10
#define SENSOR_SPI_MOSI 11 // MOSI is not used but must be specified

// Pins - Board 1
#define B1_SENSOR_CS_PIN 12
#define B1_MOTOR_PWM_A 13
#define B1_MOTOR_PWM_B 14
#define B1_MOTOR_PWM_C 15
#define B1_MOTOR_ENABLE 16

// Pins - Board 2
#define B2_SENSOR_CS_PIN 48
#define B2_MOTOR_PWM_A 26
#define B2_MOTOR_PWM_B 47
#define B2_MOTOR_PWM_C 33
#define B2_MOTOR_ENABLE 34

// Pins - I/O
#define BOOT_BUTTON_PIN 0
#define RGB_LED_PIN 8
#define MPU_ADDR 0x68

// Motor Electrical
#define MOTOR_POLE_PAIRS 7           // Mitoot 2804: 7 pole pairs
#define MOTOR_PHASE_RESISTANCE 3.25f // Ohms (6.5 / 2)
#define MOTOR_KV 330                 // RPM/V

// Driver / Controller
#define VOLTAGE_POWER_SUPPLY 12.0f
#define PWM_FREQUENCY 40000
#define TARGET_FOC_LOOP_HZ 10000 // target FOC loop rate in Hz; 0 = unlimited

// Command LPF cutoff — smooths position steps from the 200 Hz animation task
// at the 10 kHz FOC rate. Tf = 1/(2π·fc) is computed in setup() from this value.
// Lower = quieter/smoother (more Tf), higher = more responsive (less Tf).
// Default 0.02 s ≈ 8 Hz. Go lower to reduce noise: 5 Hz → 0.032 s, 3 Hz → 0.053 s.
static constexpr float COMMAND_LPF_HZ = 8.0f;

// ============================================================================
#pragma endregion

// ============================================================================
#pragma region HARDWARE
// ============================================================================

// IMU calibration offsets now live in the active board profile (ACTIVE_BOARD),
// selected at build time via board_config.h.

// IMU Sample rate (must match value passed to begin())
static constexpr float SAMPLE_HZ = 200.0f;

// Sensor Objects
IMUSensor imu;
VL53L1X distanceSensor;

// Motor Objects — mot1 = right ear (Board 1), mot2 = left ear (Board 2)
static EarMotor *mot1 = nullptr;
static EarMotor *mot2 = nullptr;

// LED
CRGB onboard_led[1];

// System status — written from setup() or any task; uint8_t writes are atomic on ESP32.
enum class SystemStatus : uint8_t
{
    STARTING,     // dim white
    INIT_TOF,     // cyan
    INIT_IMU,     // blue
    INIT_MOTOR_1, // yellow — right ear aligning
    INIT_MOTOR_2, // orange — left ear aligning
    RUNNING,      // green breathing (thermal auto-overrides in LED_Task)
    ERROR,        // solid red — dead/missing hardware; stuck in while(true)
    ERROR_CALIB,  // slow amber blink — boot position off-arc (recalibrate, not dead hw)
};
volatile SystemStatus g_status = SystemStatus::STARTING;

// Distance-sensor runtime state — written in setup(), read by Anim_Task (to skip
// reads) and the LED task (fault indication). bool writes are atomic on ESP32.
volatile bool g_tofActive = false; // sensor present and initialised → safe to read
volatile bool g_tofFault = false;  // board expects a sensor but it failed to init → warn

// ============================================================================
#pragma endregion

// ============================================================================
#pragma region TASKS
// ============================================================================

// Thermal thresholds for LED warning override during RUNNING state.
static constexpr float LED_THERMAL_CAUTION_RATIO = 0.5f;  // tripRatio above this → amber
static constexpr float LED_THERMAL_CRITICAL_VOLTS = 5.0f; // voltageLimit below this → red pulse

#pragma region LED_Task

// Derives LED color from g_status and motor thermal state, then calls FastLED.show().
// Called from LED_Task at 10 Hz, and directly from setup() after each g_status change
// so init stages are immediately visible without starting the task early.
void updateStatusLED()
{
    const float t = (float)millis() * 1e-3f;

    // Thermal override — only when motors are initialised and system is running.
    if (g_status == SystemStatus::RUNNING && mot1 != nullptr && mot2 != nullptr)
    {
        const float minVoltLimit = min(mot1->diagState().voltageLimit,
                                       mot2->diagState().voltageLimit);
        const float maxTripRatio = max(mot1->diagState().tripRatio,
                                       mot2->diagState().tripRatio);

        if (minVoltLimit < LED_THERMAL_CRITICAL_VOLTS)
        {
            float pulse = 0.5f + 0.5f * sinf(2.0f * PI * 2.0f * t);
            onboard_led[0] = CRGB((uint8_t)(pulse * 200.0f), 0, 0);
            FastLED.show();
            return;
        }
        if (maxTripRatio > LED_THERMAL_CAUTION_RATIO)
        {
            onboard_led[0] = CRGB(200, 60, 0);
            FastLED.show();
            return;
        }
    }

    switch (g_status)
    {
    case SystemStatus::STARTING:
        onboard_led[0] = CRGB(40, 40, 40);
        break;
    case SystemStatus::INIT_TOF:
        onboard_led[0] = CRGB(0, 200, 200);
        break;
    case SystemStatus::INIT_IMU:
        onboard_led[0] = CRGB(0, 0, 200);
        break;
    case SystemStatus::INIT_MOTOR_1:
        onboard_led[0] = CRGB(200, 200, 0);
        break;
    case SystemStatus::INIT_MOTOR_2:
        onboard_led[0] = CRGB(255, 100, 0);
        break;
    case SystemStatus::RUNNING:
    {
        // ToF fault overlay — board expected a distance sensor but it didn't init.
        // Green breathing with a periodic cyan double-blink: distinct from the solid-red
        // hard error and the thermal amber/red states, mnemonically tied to INIT_TOF cyan.
        if (g_tofFault)
        {
            float cycle = fmodf(t, 3.0f); // 3 s period
            bool blink = (cycle < 0.2f) || (cycle >= 0.4f && cycle < 0.6f);
            if (blink)
            {
                onboard_led[0] = CRGB(0, 150, 150);
                break;
            }
        }
        float breath = 0.9f + 0.15f * sinf(2.0f * PI / 2.0f * t);
        onboard_led[0] = CRGB(0, (uint8_t)(breath * 20.0f), 0);
        break;
    }
    case SystemStatus::ERROR:
        onboard_led[0] = CRGB(200, 0, 0);
        break;
    case SystemStatus::ERROR_CALIB:
    {
        // Slow amber blink — positional/calibration boot fault. Deliberately distinct
        // from the solid-red hard fault: the ear booted off its arc (recalibrate or
        // reseat), not a dead sensor. ~1.3 Hz. Needs repeated calls to animate, so the
        // halt loop keeps calling updateStatusLED() rather than blocking on delay.
        bool on = fmodf(t, 0.75f) < 0.375f;
        onboard_led[0] = on ? CRGB(200, 60, 0) : CRGB::Black;
        break;
    }
    }
    FastLED.show();
}

// LED Task — drives the status LED at 10 Hz during normal operation.
void LED_Task(void *param)
{
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(100));
        updateStatusLED();
    }
}
#pragma endregion

// Animation Task — IMU + ToF + animation driver, runs at SAMPLE_HZ on core 1.
#pragma region Anim_Task
void Anim_Task(void *param)
{
    // ── Tuning — all animation knobs live here, next to the code that reads them ──

    const float MOTOR_THROW = 2.5f; // rad — hardware limit, matches EarMotorConfig

    // IMU → ear position gains
    const float ROLL_GAIN = 0.018f;   // rad ear offset per degree of head roll
    const float PITCH_GAIN = -0.010f; // rad ear offset per degree of head pitch (flip sign if wrong)

    // Gait index: bandpass lateral accel (HPF 1 Hz / LPF 4 Hz) → asymmetric EMA
    const float GAIT_HPF_HZ = 1.0f;      // Hz  — kills slow tilt drift
    const float GAIT_LPF_HZ = 4.0f;      // Hz  — smooths step-to-step spikes
    const float GAIT_ATTACK_TAU = 1.0f;  // s   — rise time (slow = needs sustained walking)
    const float GAIT_DECAY_TAU = 1.5f;   // s   — fall time between steps
    const float GAIT_SATURATION = 0.04f; // g   — min(envLay,envLaz) at "fully walking" (tune this)
    // Nods and head shakes shake the head mount like steps do (26.12: vigorous nods read as
    // walking and switched social off for 3-5 s). While the head turns fast, the walking
    // envelopes get no input and fade.
    const float GAIT_GATE_DPS = 60.0f;      // head rotation above this does not count as steps
    const uint32_t GAIT_GATE_HOLD_MS = 200; // a nod turns around (rate ~0, acceleration peak) within this

    // Nod index: pitch gyro magnitude (gy) → asymmetric EMA
    const float NOD_ATTACK_TAU = 0.10f;  // s   — snappy social response
    const float NOD_DECAY_TAU = 1.0f;    // s   — lingers after activity stops
    const float NOD_SATURATION = 75.0f; // °/s — gy level at "fully nodding" (tune this; was 150 while the gyro read 2x)

    // Look index: yaw gyro magnitude (gz) → asymmetric EMA (head shake / scan)
    const float LOOK_ATTACK_TAU = 0.15f;  // s
    const float LOOK_DECAY_TAU = 0.75f;   // s
    const float LOOK_SATURATION = 400.0f; // °/s — gz level at "actively scanning" (tune this; was 800 while the gyro read 2x)

    // Social layer: (nod + look), suppressed by gait → ears perk forward
    const float SOCIAL_DEPTH = 1.5f;        // rad shift toward forward at full social
    const float GAIT_SUPPRESS_START = 0.3f; // gait below this has zero effect on social

    // Movement bob layer: gait → periodic ear oscillation
    const float MOVEMENT_DEPTH = 0.25f; // rad amplitude
    const float MOVEMENT_FREQ = 1.8f;   // Hz  (walking cadence)

    // (flick + headpat constants are local to their blocks below)

    // ── Filter & index state ──────────────────────────────────────────────────
    float hpLay = 0.0f, prevLay = 0.0f;
    float hpLaz = 0.0f, prevLaz = 0.0f;
    float bpLay = 0.0f, bpLaz = 0.0f;
    float gaitEnvLay = 0.0f, gaitEnvLaz = 0.0f; // separate envelopes, min'd into gaitIdx
    float gaitIdx = 0.0f;
    uint32_t lastFastRotationTime = 0;
    float nodIdx = 0.0f;
    float lookIdx = 0.0f;

    float distSmoothed = 150.0f; // starts at threshold — see headpat block
    float headpatIntensity = 0.0f;
    bool lastReadingWasHand = false;
    HeadpatSwitch headpatSwitch;
    headpatSwitch.begin(BOOT_BUTTON_PIN);
    // Per-ear memory of the behaviours that run independently on each ear.
    struct ListenEar
    {
        bool active = false;
        bool isGlance = false; // short glance while engaged (true) or long listen while idle (false)
        bool flickWhenBack = false; // close this glance/listen with a flick once the ear is back
        float intensity = 0.0f;
        float direction = 0.0f;      // rad, ear angle toward the sound when it was heard
        float turnSinceHeard = 0.0f; // rad the head turned since, around the true vertical
        uint32_t holdUntil = 0;
    };
    struct FlickEar
    {
        uint32_t start = 0;
        float amplitude = 1.0f;
    };
    ListenEar listenEars[2];
    FlickEar flickEars[2];
    // A petting session ends with a reaction: both ears huff back, hold, come back and grumble
    // with a few flicks, one ear a little behind the other, a bit different each time.
    struct PettingSession
    {
        float pattedMs = 0.0f;            // time the hand was really patting in this session
        uint32_t handLastSeen = 0;        // ms
        bool reacting = false;            // huff + grumble flicks running
        uint32_t reactionStart = 0;       // ms
        float huffDepth = 0.0f;           // rad back
        float huffHoldMs = 0.0f;
        float earLagMs[2] = {0.0f, 0.0f}; // one ear trails the other
        int flickCount = 0;
        float flickStartMs[3] = {};       // from the reaction start
        float flickAmplitude[3] = {};
    };
    PettingSession petting;
    float directionHold = 0.0f;
    uint32_t lastTurningTime = 0;

    // ── Derived constants (computed once from tuning values above) ────────────
    const float dt = 1.0f / SAMPLE_HZ;
    const float hpAlpha = 1.0f / (1.0f + dt * 2.0f * PI * GAIT_HPF_HZ);
    const float bpLpAlpha = dt * 2.0f * PI * GAIT_LPF_HZ;
    const float gaitAttackAlpha = dt / GAIT_ATTACK_TAU;
    const float gaitDecayAlpha = dt / GAIT_DECAY_TAU;
    const float nodAttackAlpha = dt / NOD_ATTACK_TAU;
    const float nodDecayAlpha = dt / NOD_DECAY_TAU;
    const float lookAttackAlpha = dt / LOOK_ATTACK_TAU;
    const float lookDecayAlpha = dt / LOOK_DECAY_TAU;
    TickType_t xLastWakeTime = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5)); // 200 Hz

        // ── Sensor reads ─────────────────────────────────────────────────────

        imu.update();
        const IMUSensor::State &imuState = imu.state();

        // Serial.printf(">ax:%f\n", imuState.ax);
        // Serial.printf(">ay:%f\n", imuState.ay);
        // Serial.printf(">az:%f\n", imuState.az);

        // Serial.printf(">gx:%f\n", imuState.gx);
        // Serial.printf(">gy:%f\n", imuState.gy);
        // Serial.printf(">gz:%f\n", imuState.gz);

        // Serial.printf(">pitch:%f\n", imuState.pitch);
        // Serial.printf(">roll:%f\n", imuState.roll);
        // Serial.printf(">yaw:%f\n", imuState.yaw);

        // ToF: only consume a new measurement when one is ready.
        // EMA smoothing filters jitter while close; clamp keeps distSmoothed at the
        // threshold when nothing is nearby so the filter responds instantly on approach.
        if (g_tofActive && distanceSensor.dataReady())
        {
            const float HEADPAT_THRESHOLD_MM = 150.0f;
            const float HEADPAT_ATTACK_ALPHA = 0.8f; // per sensor reading (~16 Hz), not per loop pass
            // Only a hand counts. A hand returns much more light per active pixel than hair at the
            // same distance (desk test 22.12, field log 23.12). For a hand that light falls
            // exponentially with distance (fit: 58.7 * exp(-d / 37.5 mm)); the bar sits at 0.8x the
            // hand fit: a hair clump lying on the window reached that (26.12), direct pats ~1x.
            const float HAND_BAR_AT_30MM = 21.1f;     // MCPS per active pixel
            const float HAND_BAR_FALLOFF_MM = 37.5f;  // bar drops by a factor e per 37.5 mm
            // Pixel count must be read before read() clears the measurement.
            const float activePixels = distanceSensor.readReg16Bit(VL53L1X::RESULT__DSS_ACTUAL_EFFECTIVE_SPADS_SD0) / 256.0f;
            float rawDist = (float)distanceSensor.read(false);
#ifdef FIELD_LOG
            FieldLog::addDistanceReading(distanceSensor.ranging_data.range_mm, distanceSensor.ranging_data.range_status,
                                         distanceSensor.ranging_data.peak_signal_count_rate_MCPS,
                                         distanceSensor.ranging_data.ambient_count_rate_MCPS, activePixels);
#endif
            // Serial.printf(">RawDist:%f\n", rawDist);
            const float lightPerPixel = distanceSensor.ranging_data.peak_signal_count_rate_MCPS / max(activePixels, 0.5f);
            const float handBar = HAND_BAR_AT_30MM * expf(-(rawDist - 30.0f) / HAND_BAR_FALLOFF_MM);
            // The sensor alternates two internal measurements whose light differs by ~25 % (26.12:
            // hair at the bar passed every other reading and held a pat for 5 s). A hand passes both.
            const bool isHand = distanceSensor.ranging_data.range_status == VL53L1X::RangeValid &&
                                lightPerPixel >= handBar;
            const bool handConfirmed = isHand && lastReadingWasHand;
            lastReadingWasHand = isHand;
            if (handConfirmed)
            {
                distSmoothed += (rawDist - distSmoothed) * HEADPAT_ATTACK_ALPHA;
                // Serial.printf(">DistSmooth:%f\n", distSmoothed);
                if (distSmoothed > HEADPAT_THRESHOLD_MM)
                    distSmoothed = HEADPAT_THRESHOLD_MM;
            }
            else
            {
                distSmoothed = 150.0f;
            }
            // Serial.printf(">DistSmooth:%f\n:", distSmoothed);
        }

        // ── Activity indices ──────────────────────────────────────────────────

        // Gait: require BOTH lateral and vertical envelopes to be elevated.
        // Head turns spike lay but not laz. Sit/stand spikes laz but not lay.
        // min() of the two envelopes rejects both false-positive sources.
        hpLay = hpAlpha * (hpLay + imuState.lay - prevLay);
        prevLay = imuState.lay;
        hpLaz = hpAlpha * (hpLaz + imuState.laz - prevLaz);
        prevLaz = imuState.laz;
        bpLay += (hpLay - bpLay) * bpLpAlpha;
        bpLaz += (hpLaz - bpLaz) * bpLpAlpha;
        float laySig = fabsf(bpLay), lazSig = fabsf(bpLaz);
        const float headRotation = sqrtf(imuState.gx * imuState.gx + imuState.gy * imuState.gy + imuState.gz * imuState.gz);
        if (headRotation > GAIT_GATE_DPS)
            lastFastRotationTime = millis();
        if (millis() - lastFastRotationTime < GAIT_GATE_HOLD_MS)
            laySig = lazSig = 0.0f;
        gaitEnvLay += (laySig - gaitEnvLay) * ((laySig > gaitEnvLay) ? gaitAttackAlpha : gaitDecayAlpha);
        gaitEnvLaz += (lazSig - gaitEnvLaz) * ((lazSig > gaitEnvLaz) ? gaitAttackAlpha : gaitDecayAlpha);
        gaitIdx = min(gaitEnvLay, gaitEnvLaz);

        // Nod: pitch gyro magnitude → asymmetric EMA
        float nodSig = fabsf(imuState.gy);
        nodIdx += (nodSig - nodIdx) * ((nodSig > nodIdx) ? nodAttackAlpha : nodDecayAlpha);

        // Look: yaw gyro magnitude → asymmetric EMA
        float lookSig = fabsf(imuState.gz);
        lookIdx += (lookSig - lookIdx) * ((lookSig > lookIdx) ? lookAttackAlpha : lookDecayAlpha);

        float gaitNorm = constrain(gaitIdx / GAIT_SATURATION, 0.0f, 1.0f);
        float nodNorm = sqrtf(constrain(nodIdx / NOD_SATURATION, 0.0f, 1.0f));
        float lookNorm = sqrtf(constrain(lookIdx / LOOK_SATURATION, 0.0f, 1.0f));
        float gaitSuppress = constrain((gaitNorm - GAIT_SUPPRESS_START) / (1.0f - GAIT_SUPPRESS_START), 0.0f, 1.0f);
        float socialNorm = constrain(nodNorm + lookNorm, 0.0f, 1.0f) * (1.0f - gaitSuppress);

        // Serial.printf(">gaitLay:%f\n", gaitEnvLay / GAIT_SATURATION);
        // Serial.printf(">gaitLaz:%f\n", gaitEnvLaz / GAIT_SATURATION);
        // Serial.printf(">gait:%f\n", gaitNorm);
        // Serial.printf(">nod:%f\n", nodNorm);
        // Serial.printf(">look:%f\n", lookNorm);
        // Serial.printf(">social:%f\n", socialNorm);

        // ── Animation: each behaviour says what it wants, the mixer decides (PoseMix.h) ──

        const float REST_ANGLE = 1.5f;  // rad: ears sideways
        const float STOP_MARGIN = 0.1f; // rad, ~6°: forward/back are calibrated AT the stops, so stay off them
        const uint32_t now = millis();
#ifdef FIELD_LOG
        FieldLog::AnimationState animationLog;
#endif

        // Social — ears perk forward with conversation activity, suppressed while walking.
        const Pose socialPose{.angle = REST_ANGLE - 1.0f, .weight = socialNorm, .level = Level::Social};

        // Nod bob — the ears bob along with a nod while talking.
        const float nodBob = imuState.gy / 100.0f * 0.3f * socialNorm;

        // Head turn rate in °/s around the true vertical, not the board's z axis: a side tilt rotates
        // about a horizontal axis and must not count (26.12: tilting left-right read as 80 °/s of
        // turning and held the ears back for half a second). Up = IMUSensor's gravity direction.
        const float rollRad = imuState.roll * DEG_TO_RAD, pitchRad = imuState.pitch * DEG_TO_RAD;
        const float turnRate = -imuState.gx * sinf(pitchRad) + imuState.gy * sinf(rollRad) * cosf(pitchRad) +
                               imuState.gz * cosf(rollRad) * cosf(pitchRad);

        // Head turn: the ears keep pointing at their spot in the room while the head turns,
        // then move to the new resting pose once it stops.
        {
            const float TURNING_DPS = 15.0f;       // slower than this: the ears just move along
            const uint32_t STOPPED_AFTER_MS = 100; // a head shake reverses faster than this
            const float RETURN_ALPHA = 0.04f;      // τ ≈ 120 ms at 200 Hz
            const float HOLD_LIMIT = 0.8f;         // rad, stays off the back stop

            if (fabsf(turnRate) > TURNING_DPS)
                lastTurningTime = now;
            directionHold += turnRate * DEG_TO_RAD * dt;
            if (now - lastTurningTime > STOPPED_AFTER_MS)
                directionHold -= directionHold * RETURN_ALPHA;
            directionHold = constrain(directionHold, -HOLD_LIMIT, HOLD_LIMIT);
        }

        // Walking bob — vertical acceleration while walking.
        const float walkingBob = constrain(imuState.laz * 2.0f * 0.6f * gaitSuppress, -0.3f, 0.3f);

        // Sideways angle of the head. Roll alone goes wild when lying on the back.
        const float headLean = RAD_TO_DEG * asinf(sinf(imuState.roll * DEG_TO_RAD) * cosf(imuState.pitch * DEG_TO_RAD));
        // Lean: up to SHOW_OFF_START_DEG the lower ear follows the lean back; past it (show-off)
        // the lower ear goes the rest of the way back and the upper ear sweeps forward.
        const float SHOW_OFF_START_DEG = 45.0f;
        const float SHOW_OFF_FULL_DEG = 60.0f;
        const float LOWER_EAR_AT_START = 0.8f; // rad back at 45°: ~11° off the stop
        const float LOWER_EAR_AT_FULL = 0.90f; // rad back at 60°: ~6° off the stop
        const float UPPER_EAR_AT_FULL = 1.3f;  // rad forward at 60°: ~11° short of the front stop
        const Level LEAN_LEVEL = Level::Social; // listen fades a normal lean, as before; to experiment: Level::BodyPose keeps it
        const float normalLean = constrain(fabsf(headLean) / SHOW_OFF_START_DEG, 0.0f, 1.0f);
        const float showOff = constrain((fabsf(headLean) - SHOW_OFF_START_DEG) / (SHOW_OFF_FULL_DEG - SHOW_OFF_START_DEG), 0.0f, 1.0f);

        // Look up — the ears rotate outward when the head tips back past 20°.
        const Pose lookUpPose{.angle = REST_ANGLE + 1.0f, .weight = constrain(-(imuState.pitch + 20) / 45, 0, 1), .level = Level::BodyPose};

        // Headpat — asymmetric EMA on proximity: fast attack, slow release.
        // distSmoothed is clamped to threshold when the hand is absent, so rawProximity
        // snaps to 0 instantly on dropout; headpatIntensity then decays via RELEASE_ALPHA.
        const float HEADPAT_ANGLE = REST_ANGLE + 0.85f; // rad: 0.15 short of the back stop, so a flick still has room
        float flutter[2];
        {
            const float HEADPAT_THRESHOLD_MM = 150.0f;
            const float HEADPAT_ATTACK_ALPHA = 0.5f;      // τ ≈ 20 ms at 200 Hz
            const float HEADPAT_RELEASE_ALPHA = 0.08f;    // τ ≈ 60 ms at 200 Hz (0.04 felt slow, 26.12)
            const float HEADPAT_FLUTTER_START = 0.6f;     // intensity where flutter starts …
            const float HEADPAT_FLUTTER_FULL = 0.85f;     // … and is full: a hand over hair peaks ~0.88 (26.12)
            const float HEADPAT_FLUTTER_FREQ_HZ = 10.0f;  // 6 Hz felt too slow (26.12)
            const float HEADPAT_FLUTTER_AMPLITUDE = 0.4f; // rad, forward swing: the old ±0.3 at a real pat's intensity, unclipped (0.8 too big, 26.12)
            const float HEADPAT_FLUTTER_PHASE = 0.8f;     // rad, the left ear lags the right

            headpatSwitch.update(now);
            float rawProximity = headpatSwitch.enabled() ? 1.0f - distSmoothed / HEADPAT_THRESHOLD_MM : 0.0f;
            rawProximity = max(rawProximity, headpatSwitch.confirmationPat(now));
            float headpatAlpha = (rawProximity > headpatIntensity) ? HEADPAT_ATTACK_ALPHA : HEADPAT_RELEASE_ALPHA;
            headpatIntensity += (rawProximity - headpatIntensity) * headpatAlpha;

            // Flutter — oscillation envelope opens only at high intensity (very close contact).
            float flutterEnv = constrain(
                (headpatIntensity - HEADPAT_FLUTTER_START) / (HEADPAT_FLUTTER_FULL - HEADPAT_FLUTTER_START),
                0.0f, 1.0f);
            float t = (float)now * 1e-3f;
            // Forward only: the pose sits just under the command limit, a backward swing would be cut off.
            for (Side side : BOTH_EARS)
                flutter[side.index] = -flutterEnv * HEADPAT_FLUTTER_AMPLITUDE * 0.5f *
                                      (1.0f - cosf(2.0f * PI * HEADPAT_FLUTTER_FREQ_HZ * t + side.index * HEADPAT_FLUTTER_PHASE));
            // Serial.printf(">headpat:%f\n", headpatIntensity);
        }
        const Pose headpatPose{.angle = HEADPAT_ANGLE, .weight = headpatIntensity, .level = Level::Touch};

        // Listen — now and then an ear orients toward an imagined sound. While engaged (social) it is
        // a short GLANCE, one ear at a time: snap out, hold briefly, snap back to the partner. While
        // idle it is a longer LISTEN; when a conversation starts, a running listen is cut short.
        // The sound stays put in the room: the head turn since it was heard is integrated like the
        // turn hold. Also while walking (cats listen on the move). A pat, a lean past 30° or a head
        // tilted well back cancel it: the sound is forgotten, not resumed afterwards.
        Pose listenPoses[2];
        bool backFromSound[2] = {false, false}; // this ear just came back from a glance/listen
        {
            const float GLANCE_RATE_HZ = 1.0f / 20.0f; // per ear, while engaged
            const float LISTEN_RATE_HZ = 1.0f / 15.0f; // per ear, while idle
            const float ENGAGED_SOCIAL = 0.4f;         // social above this counts as engaged
            const uint32_t GLANCE_HOLD_MIN_MS = 600, GLANCE_HOLD_MAX_MS = 2000;
            const uint32_t LISTEN_HOLD_MIN_MS = 3000, LISTEN_HOLD_MAX_MS = 8000;
            const float ORIENT_ALPHA = 0.15f;        // τ ≈ 33 ms at 200 Hz: snap toward the sound
            const float RETURN_ALPHA = 0.04f;        // τ ≈ 125 ms at 200 Hz: back to the other poses
            const float LISTEN_DIRECTION_MIN = 0.6f; // rad: idle listening may also go forward …
            const float GLANCE_DIRECTION_MIN = 1.3f; // … a glance goes clearly sideways or back,
            const float DIRECTION_MAX = 2.3f;        // … off the back stop
            const float BLOCK_HEADPAT = 0.3f;
            const float BLOCK_LEAN_DEG = 30.0f;
            const float BLOCK_LOOK_UP = 0.5f;
            const float BACK_INTENSITY = 0.05f; // ≈ 375 ms after the hold ends: the ear is back

            const bool engaged = socialNorm > ENGAGED_SOCIAL;
            const bool blocked = headpatIntensity > BLOCK_HEADPAT || fabsf(headLean) > BLOCK_LEAN_DEG ||
                                 lookUpPose.weight > BLOCK_LOOK_UP;
            // 24-bit resolution: with 16 bits any rate below 1 per 328 s rounds to "never".
            const int32_t trigger = (int32_t)((engaged ? GLANCE_RATE_HZ : LISTEN_RATE_HZ) * dt * 16777216.0f);

            for (Side side : BOTH_EARS)
            {
                ListenEar &listen = listenEars[side.index];
                const ListenEar &otherEar = listenEars[1 - side.index];
                if (!listen.active && !blocked && !(engaged && otherEar.active) && random(16777216) < trigger)
                {
                    listen.active = true;
                    listen.isGlance = engaged;
                    listen.flickWhenBack = true;
                    listen.turnSinceHeard = 0.0f;
                    const float directionMin = engaged ? GLANCE_DIRECTION_MIN : LISTEN_DIRECTION_MIN;
                    listen.direction = directionMin + (float)random(0, 1001) / 1000.0f * (DIRECTION_MAX - directionMin);
                    const uint32_t holdMin = engaged ? GLANCE_HOLD_MIN_MS : LISTEN_HOLD_MIN_MS;
                    const uint32_t holdMax = engaged ? GLANCE_HOLD_MAX_MS : LISTEN_HOLD_MAX_MS;
                    listen.holdUntil = now + holdMin + (uint32_t)random(0L, (long)(holdMax - holdMin));
                }
                if (blocked)
                {
                    listen.holdUntil = now;
                    listen.flickWhenBack = false; // whatever took the ear (a pat) closes it, not the sound
                }
                if (engaged && listen.active && !listen.isGlance)
                {
                    listen.holdUntil = min(listen.holdUntil, now + GLANCE_HOLD_MIN_MS); // back to the partner soon
                    listen.isGlance = true;
                }
                const bool holding = listen.active && now < listen.holdUntil;
                const float desired = holding ? 1.0f : 0.0f;
                listen.intensity += (desired - listen.intensity) * (desired > listen.intensity ? ORIENT_ALPHA : RETURN_ALPHA);
                if (listen.flickWhenBack && !holding && listen.intensity < BACK_INTENSITY)
                {
                    listen.flickWhenBack = false;
                    backFromSound[side.index] = true;
                }
                if (listen.active && !holding && listen.intensity < 0.01f)
                    listen.active = false;
                if (listen.active)
                    listen.turnSinceHeard += turnRate * DEG_TO_RAD * dt;
                const float listenAngle = constrain(listen.direction + side.sign * listen.turnSinceHeard, 0.2f, 2.3f);
                listenPoses[side.index] = {.angle = listenAngle, .weight = listen.intensity, .level = Level::Attention};
            }
        }

        // Flicks — dampened sine wave transient. Besides the random ones an ear flicks once when it
        // is back from a glance or listen ("nothing there"). When a petting session is over, both
        // ears react: huff back, hold, come back, then 2-3 grumble flicks; one ear trails the other
        // a little. It rides on the flick channel (also in the log). Random flicks only while the
        // ear is free: no sound, no hand, no reaction. (26.12: a 7-10 Hz shake read as an echo of
        // the pat flutter, a shake after a short huff as overshoot.)
        float flickOffsets[2];
        {
            const uint32_t FLICK_DURATION_MS = 200;
            const float FLICK_RATE_HZ = 0.16f;      // avg flicks/s per ear (0.3 at GPN, but the loop ran at ~108 Hz, not 200)
            const float FLICK_AMPLITUDE_MIN = 1.0f; // rad
            const float FLICK_AMPLITUDE_MAX = 2.0f; // rad
            const float HAND_GONE_INTENSITY = 0.05f; // headpat below this: the hand is gone
            const float REAL_PAT_INTENSITY = 0.5f;   // a pat that got this far makes it a petting session
            const uint32_t SESSION_OVER_MS = 800;    // hand away this long: shake it off (stroke gaps 26.12: up to 0.75 s, one 1.0)
            const float MIN_PATTED_MS = 1500.0f;     // less real patting than this (a false trigger): no reaction
            const float HUFF_RISE_MS = 70.0f, HUFF_RELEASE_MS = 150.0f;
            const float HUFF_DEPTH_MIN = 0.6f, HUFF_DEPTH_MAX = 0.9f;         // rad command back
            const float HUFF_HOLD_MIN_MS = 500.0f, HUFF_HOLD_MAX_MS = 900.0f; // 150-300 ms was gone too soon (26.12)
            const float EAR_LAG_MIN_MS = 30.0f, EAR_LAG_MAX_MS = 90.0f;       // the trailing ear
            const float GRUMBLE_GAP_MIN_MS = 150.0f, GRUMBLE_GAP_MAX_MS = 450.0f; // flick start to flick start

            auto randomBetween = [](float low, float high) { return low + (float)random(0, 1001) / 1000.0f * (high - low); };
            auto smoothStep = [](float x) { return x * x * (3.0f - 2.0f * x); };

            if (headpatIntensity > REAL_PAT_INTENSITY)
                petting.pattedMs += dt * 1000.0f;
            if (headpatIntensity >= HAND_GONE_INTENSITY)
            {
                petting.handLastSeen = now;
                petting.reacting = false; // the hand is back: the pat takes over
            }
            else if (petting.pattedMs > 0.0f && now - petting.handLastSeen > SESSION_OVER_MS)
            {
                const bool pattedEnough = petting.pattedMs >= MIN_PATTED_MS;
                petting.pattedMs = 0.0f; // the session is over either way
                petting.reacting = pattedEnough;
                petting.reactionStart = now;
                petting.huffDepth = randomBetween(HUFF_DEPTH_MIN, HUFF_DEPTH_MAX);
                petting.huffHoldMs = randomBetween(HUFF_HOLD_MIN_MS, HUFF_HOLD_MAX_MS);
                const int leader = (int)random(2);
                petting.earLagMs[leader] = 0.0f;
                petting.earLagMs[1 - leader] = randomBetween(EAR_LAG_MIN_MS, EAR_LAG_MAX_MS);
                petting.flickCount = (int)random(2, 4); // 2 or 3
                float flickAtMs = HUFF_RISE_MS + petting.huffHoldMs + HUFF_RELEASE_MS;
                for (int k = 0; k < petting.flickCount; k++)
                {
                    petting.flickStartMs[k] = flickAtMs;
                    petting.flickAmplitude[k] = randomBetween(FLICK_AMPLITUDE_MIN, FLICK_AMPLITUDE_MAX);
                    flickAtMs += randomBetween(GRUMBLE_GAP_MIN_MS, GRUMBLE_GAP_MAX_MS);
                }
            }
            if (petting.reacting && (float)(now - petting.reactionStart) >
                                        max(petting.earLagMs[0], petting.earLagMs[1]) +
                                            petting.flickStartMs[petting.flickCount - 1] + FLICK_DURATION_MS)
                petting.reacting = false;

            // This ear's part of the reaction at this moment.
            auto reactionOffset = [&](Side side)
            {
                const float elapsedMs = (float)(now - petting.reactionStart) - petting.earLagMs[side.index];
                if (elapsedMs < 0.0f)
                    return 0.0f;
                const float releaseStartMs = HUFF_RISE_MS + petting.huffHoldMs;
                float offset = 0.0f;
                if (elapsedMs < HUFF_RISE_MS)
                    offset = petting.huffDepth * smoothStep(elapsedMs / HUFF_RISE_MS);
                else if (elapsedMs < releaseStartMs)
                    offset = petting.huffDepth;
                else if (elapsedMs < releaseStartMs + HUFF_RELEASE_MS)
                    offset = petting.huffDepth * (1.0f - smoothStep((elapsedMs - releaseStartMs) / HUFF_RELEASE_MS));
                for (int k = 0; k < petting.flickCount; k++)
                {
                    const float ft = (elapsedMs - petting.flickStartMs[k]) / FLICK_DURATION_MS;
                    if (ft >= 0.0f && ft < 1.0f)
                        offset += petting.flickAmplitude[k] * expf(-4.0f * ft) * sinf(ft * PI * 2.0f);
                }
                return offset;
            };

            const int32_t flickTriggerThreshold = (int32_t)(FLICK_RATE_HZ * dt * 65536.0f);
            for (Side side : BOTH_EARS)
            {
                FlickEar &flick = flickEars[side.index];
                const bool flicking = now - flick.start <= FLICK_DURATION_MS;
                const bool earBusy = listenEars[side.index].active || headpatIntensity >= HAND_GONE_INTENSITY ||
                                     petting.reacting;
                if (!flicking && (backFromSound[side.index] || (!earBusy && random(65536) < flickTriggerThreshold)))
                    flick = {.start = now, .amplitude = randomBetween(FLICK_AMPLITUDE_MIN, FLICK_AMPLITUDE_MAX)};
                flickOffsets[side.index] = petting.reacting ? reactionOffset(side) : 0.0f;
                if (now - flick.start < FLICK_DURATION_MS)
                {
                    float ft = (float)(now - flick.start) / FLICK_DURATION_MS;
                    flickOffsets[side.index] += flick.amplitude * expf(-4.0f * ft) * sinf(ft * PI * 2.0f);
                }
            }
        }

        // ── Mix: one list per ear, the level decides who wins ────────────────
        float earTargets[2];
        for (Side side : BOTH_EARS)
        {
            const bool isLowerEar = side.sign * headLean > 0;
            const Pose poses[] = {
                socialPose,
                listenPoses[side.index],
                lookUpPose,
                {.angle = isLowerEar ? REST_ANGLE + LOWER_EAR_AT_FULL : REST_ANGLE - UPPER_EAR_AT_FULL, .weight = showOff, .level = Level::BodyPose},
                headpatPose,
            };
            const Movement movements[] = {
                {.offset = nodBob, .level = Level::Social},
                {.offset = side.sign * directionHold, .level = Level::Social}, // listen corrects for head turns itself
                {.offset = walkingBob, .level = Level::Social},
                {.offset = isLowerEar ? LOWER_EAR_AT_START * normalLean : 0.0f, .level = LEAN_LEVEL}, // stacks, like the bobs
                {.offset = flutter[side.index], .level = Level::Touch},
                {.offset = flickOffsets[side.index], .level = Level::Reflex},
            };
            earTargets[side.index] = mixEar(REST_ANGLE, poses, movements);
        }

        // ── Finalize ───────────────────────────────────────────────────────────

#ifdef FIELD_LOG
        animationLog.gaitLateral = gaitEnvLay / GAIT_SATURATION;
        animationLog.gaitVertical = gaitEnvLaz / GAIT_SATURATION;
        animationLog.nod = nodNorm;
        animationLog.look = lookNorm;
        animationLog.social = socialNorm;
        animationLog.rightListenIntensity = listenEars[RIGHT_EAR.index].intensity;
        animationLog.leftListenIntensity = listenEars[LEFT_EAR.index].intensity;
        animationLog.rightListenPosition = listenPoses[RIGHT_EAR.index].angle;
        animationLog.leftListenPosition = listenPoses[LEFT_EAR.index].angle;
        animationLog.rightFlick = flickOffsets[RIGHT_EAR.index];
        animationLog.leftFlick = flickOffsets[LEFT_EAR.index];
        animationLog.turnHold = directionHold;
        FieldLog::addMotionSample(imuState, earTargets[RIGHT_EAR.index], earTargets[LEFT_EAR.index], headpatIntensity, animationLog);
        FieldLog::addMotorSample({.rightAngle = mot1->getPosition(), .leftAngle = mot2->getPosition(),
                                  .rightVoltage = mot1->diagState().voltageQ, .leftVoltage = mot2->diagState().voltageQ,
                                  .rightVoltageLimit = mot1->diagState().voltageLimit,
                                  .leftVoltageLimit = mot2->diagState().voltageLimit});
#endif

        mot1->setPosition(constrain(earTargets[RIGHT_EAR.index], STOP_MARGIN, MOTOR_THROW - STOP_MARGIN));
        mot2->setPosition(constrain(earTargets[LEFT_EAR.index], STOP_MARGIN, MOTOR_THROW - STOP_MARGIN));
    }
}
#pragma endregion

// FOC Task — motor control and I²t telemetry, runs on core 0 at TARGET_FOC_LOOP_HZ.
#pragma region FOC_Task
void FOC_Task(void *parameter)
{
    for (;;)
    {
#if TARGET_FOC_LOOP_HZ > 0
        static uint32_t nextUs = 0;
        if (nextUs == 0)
            nextUs = micros();
        while (micros() < nextUs)
        {
        }
        nextUs += 1000000UL / TARGET_FOC_LOOP_HZ;
#endif

        mot1->update();
        mot2->update();

        // Telemetry - I²t + FOC rate diagnostic at 1 Hz
        static uint32_t diagCount = 0;
        if (++diagCount >= TARGET_FOC_LOOP_HZ)
        {
            diagCount = 0;
            const auto &d1 = mot1->diagState();
            const auto &d2 = mot2->diagState();
            printf(
                "M1 %.0fHz Vq:%.2fV I:%.2fA accum:%.3f/%.3f trip:%.0f%% Vlim:%.2fV | "
                "M2 %.0fHz Vq:%.2fV I:%.2fA accum:%.3f/%.3f trip:%.0f%% Vlim:%.2fV\n",
                d1.loopFreqHz, d1.voltageQ, d1.currentEst, d1.i2tAccum, d1.i2tThreshold,
                d1.tripRatio * 100.f, d1.voltageLimit,
                d2.loopFreqHz, d2.voltageQ, d2.currentEst, d2.i2tAccum, d2.i2tThreshold,
                d2.tripRatio * 100.f, d2.voltageLimit);
        }
    }
}
#pragma endregion

// ============================================================================
#pragma region SETUP
// ============================================================================

// Names an EarMotor::InitResult for the serial log.
const char *initResultName(EarMotor::InitResult result)
{
    switch (result)
    {
    case EarMotor::InitResult::OK:
        return "OK";
    case EarMotor::InitResult::CONFIG_ERROR:
        return "CONFIG_ERROR";
    case EarMotor::InitResult::FOC_FAILED:
        return "FOC_FAILED";
    case EarMotor::InitResult::OUT_OF_RANGE:
        return "OUT_OF_RANGE";
    }
    return "UNKNOWN";
}

// Halts boot on a motor init failure, forever. OUT_OF_RANGE (the ear booted off its
// arc — a positional/calibration fault) gets its own amber-blink LED code; every
// other failure is dead/missing hardware and shows solid red. Keeps calling
// updateStatusLED() so the blink animates without the LED task running.
void haltOnMotorFault(int motorNumber, EarMotor::InitResult result)
{
    Serial.printf("Motor %d init failed: %s\n", motorNumber, initResultName(result));
    g_status = (result == EarMotor::InitResult::OUT_OF_RANGE)
                   ? SystemStatus::ERROR_CALIB
                   : SystemStatus::ERROR;
    while (true)
    {
        updateStatusLED();
        delay(50);
    }
}

// Applies the per-unit fields shared by both ears (stops flag + control-loop tuning)
// from the active board profile. Per-motor fields (angles, calibration) are set by
// the caller.
void applyUnitTuning(EarMotorConfig &cfg)
{
    cfg.hasMechanicalStops = ACTIVE_BOARD.hasMechanicalStops;
    cfg.anglePidP = ACTIVE_BOARD.anglePidP;
    cfg.anglePidI = ACTIVE_BOARD.anglePidI;
    cfg.anglePidD = ACTIVE_BOARD.anglePidD;
    cfg.anglePidLimit = ACTIVE_BOARD.anglePidLimit;
    cfg.angleLpfTf = ACTIVE_BOARD.angleLpfTf;
    cfg.velPidP = ACTIVE_BOARD.velPidP;
    cfg.velPidI = ACTIVE_BOARD.velPidI;
    cfg.velPidD = ACTIVE_BOARD.velPidD;
    cfg.velLpfTf = ACTIVE_BOARD.velLpfTf;
}

// Bus clear (I2C spec UM10204, 3.1.16): a reset in the middle of a transfer can leave a
// sensor half-way through sending a byte, so the first transfer after boot fails. That
// first transfer is the distance sensor's init → cyan double flash after resets. Nine
// clock pulses let the sensor finish its byte; a STOP condition then frees the bus.
void clearI2cBus()
{
    pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);
    pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(I2C_SDA, HIGH);
    digitalWrite(I2C_SCL, HIGH);
    delayMicroseconds(10);
    for (int pulse = 0; pulse < 9; pulse++)
    {
        digitalWrite(I2C_SCL, LOW);
        delayMicroseconds(10);
        digitalWrite(I2C_SCL, HIGH);
        delayMicroseconds(10);
    }
    // STOP: SDA rises while SCL is high.
    digitalWrite(I2C_SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(I2C_SDA, LOW);
    delayMicroseconds(10);
    digitalWrite(I2C_SCL, HIGH);
    delayMicroseconds(10);
    digitalWrite(I2C_SDA, HIGH);
    delayMicroseconds(10);
}

// Hardware initialization and task dispatch
void setup()
{
    // FastLED first — needed for watchdog blink and init progress before anything else runs
    FastLED.addLeds<SK6812, RGB_LED_PIN, GRB>(onboard_led, 1);
    FastLED.setBrightness(50);

    // Watchdog reset lockout — blink magenta forever, require manual reset.
    // Something went badly wrong; don't attempt re-init automatically.
    esp_reset_reason_t resetReason = esp_reset_reason();
    if (resetReason == ESP_RST_TASK_WDT || resetReason == ESP_RST_INT_WDT)
    {
        // Serial isn't up yet, and USB CDC needs ~1–2 s to re-enumerate after the
        // reset, so start it and print the fault once, mid-blink, when a reconnected
        // monitor can actually receive it. The magenta blink still appears instantly.
        Serial.begin(115200);
        bool faultPrinted = false;
        const uint32_t bootMs = millis();
        for (;;)
        {
            onboard_led[0] = CRGB(200, 0, 200);
            FastLED.show();
            delay(250);
            onboard_led[0] = CRGB::Black;
            FastLED.show();
            delay(250);
            if (!faultPrinted && millis() - bootMs > 1500)
            {
                Serial.printf("FATAL: reset by %s — watchdog lockout, halting. Manual reset required.\n",
                              resetReason == ESP_RST_TASK_WDT ? "task watchdog" : "interrupt watchdog");
                Serial.flush();
                faultPrinted = true;
            }
        }
    }

    g_status = SystemStatus::STARTING;
    updateStatusLED();

    delay(2000);
    Serial.begin(115200);
    delay(100);
    Serial.printf("FOC Ears — active board profile: %s\n", ACTIVE_BOARD.name);

    clearI2cBus();
    Wire.begin(I2C_SDA, I2C_SCL);
    pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
#ifdef FIELD_LOG
    FieldLog::begin(BOOT_BUTTON_PIN); // before motor init: may erase recordings
#endif

    // Distance Sensor — only if this unit is populated with one (board profile).
    //   expected + found     → normal headpat operation
    //   expected + not found → degrade (no headpat) and warn via LED; never brick
    //   not expected         → skip silently, no fault indication
    if (ACTIVE_BOARD.expectsDistanceSensor)
    {
        g_status = SystemStatus::INIT_TOF;
        updateStatusLED();
        distanceSensor.setTimeout(500);
        // Up to 3 attempts: a reset in the middle of a transfer can still garble the
        // first transfer after boot despite the bus clear (1 in 30 resets measured).
        bool tofReady = false;
        for (int attempt = 1; attempt <= 3 && !tofReady; attempt++)
        {
            tofReady = distanceSensor.init();
            if (!tofReady)
                Serial.printf("VL53L1X init attempt %d failed (I2C status %u, timeout %d)\n",
                              attempt, distanceSensor.last_status, distanceSensor.timeoutOccurred());
        }
        if (tofReady)
        {
            distanceSensor.setDistanceMode(VL53L1X::Medium);  // better precision at close range (<1.3 m)
            distanceSensor.setMeasurementTimingBudget(50000); // 50 ms per measurement — the hand filter's bar was fitted at this
            distanceSensor.startContinuous(65);               // ms between starts; at 50 the sensor only ran at 10.5 Hz
            g_tofActive = true;
        }
        else
        {
            g_tofFault = true; // expected but not found → warn via LED, keep running
            Serial.println("VL53L1X expected but not detected — continuing without headpat");
        }
    }
    else
    {
        Serial.println("Distance sensor not populated on this board — headpat disabled");
    }

    // IMU & Mahony
    g_status = SystemStatus::INIT_IMU;
    updateStatusLED();
    if (!imu.begin(Wire, MPU_ADDR,
                   ACTIVE_BOARD.imuAccelOffsetX, ACTIVE_BOARD.imuAccelOffsetY, ACTIVE_BOARD.imuAccelOffsetZ,
                   ACTIVE_BOARD.imuGyroOffsetX, ACTIVE_BOARD.imuGyroOffsetY, ACTIVE_BOARD.imuGyroOffsetZ,
                   SAMPLE_HZ,
                   0.0f)) // yawDecay: surprisingly not necessary
    {
        g_status = SystemStatus::ERROR;
        updateStatusLED();
        Serial.println("IMU not found — check wiring");
        while (true)
        {
            delay(10);
        }
    }

    // SimpleFOC
    SimpleFOCDebug::enable(&Serial);
    SPI.begin(SENSOR_SPI_CLK, SENSOR_SPI_MISO, SENSOR_SPI_MOSI);

    // Command LPF time constant: Tf = 1/(2π·fc), derived from COMMAND_LPF_HZ.
    const float commandLpfTf = 1.0f / (2.0f * PI * COMMAND_LPF_HZ);

    // Motor 1 — right ear (driver board 1). Calibration from the active board profile.
    EarMotorConfig cfg1;
    applyUnitTuning(cfg1);
    cfg1.supplyVoltage = ACTIVE_BOARD.supplyVoltage;
    cfg1.voltageLimit = ACTIVE_BOARD.voltageLimit;
    cfg1.forwardAngle = ACTIVE_BOARD.motor1ForwardLimit;
    cfg1.backAngle = ACTIVE_BOARD.motor1BackLimit;
    cfg1.zeroElectricAngle = ACTIVE_BOARD.motor1ZeroElectricAngle;
    cfg1.sensorDirection = ACTIVE_BOARD.motor1Direction;
    cfg1.commandLpfTf = commandLpfTf;

    // Motor 2 — left ear (driver board 2). Calibration from the active board profile.
    EarMotorConfig cfg2;
    applyUnitTuning(cfg2);
    cfg2.supplyVoltage = ACTIVE_BOARD.supplyVoltage;
    cfg2.voltageLimit = ACTIVE_BOARD.voltageLimit;
    cfg2.forwardAngle = ACTIVE_BOARD.motor2ForwardLimit;
    cfg2.backAngle = ACTIVE_BOARD.motor2BackLimit;
    cfg2.zeroElectricAngle = ACTIVE_BOARD.motor2ZeroElectricAngle;
    cfg2.sensorDirection = ACTIVE_BOARD.motor2Direction;
    cfg2.commandLpfTf = commandLpfTf;

    mot1 = new EarMotor(SPI, B1_SENSOR_CS_PIN,
                        B1_MOTOR_PWM_A, B1_MOTOR_PWM_B, B1_MOTOR_PWM_C, B1_MOTOR_ENABLE, cfg1);
    mot2 = new EarMotor(SPI, B2_SENSOR_CS_PIN,
                        B2_MOTOR_PWM_A, B2_MOTOR_PWM_B, B2_MOTOR_PWM_C, B2_MOTOR_ENABLE, cfg2);

    g_status = SystemStatus::INIT_MOTOR_1;
    updateStatusLED();
    EarMotor::InitResult r1 = mot1->init();
    if (r1 != EarMotor::InitResult::OK)
        haltOnMotorFault(1, r1);

    g_status = SystemStatus::INIT_MOTOR_2;
    updateStatusLED();
    EarMotor::InitResult r2 = mot2->init();
    if (r2 != EarMotor::InitResult::OK)
        haltOnMotorFault(2, r2);

    g_status = SystemStatus::RUNNING;
    updateStatusLED();

    // ============================================================================
    // Task Dispatch
    // ============================================================================

    // FOC on core 0 (non-Arduino core) — busy-wait timing, no idle task
    xTaskCreatePinnedToCore(
        FOC_Task,
        "FOC_Task",
        4096,
        NULL,
        1,
        NULL,
        !ARDUINO_RUNNING_CORE);

    // Core 0 is fully dedicated to FOC_Task; remove its idle task from Task Watch Dog Timer.
    esp_task_wdt_delete(xTaskGetIdleTaskHandleForCore(!ARDUINO_RUNNING_CORE));

    // Animation + sensors on core 1 — uses vTaskDelayUntil, plays nice with idle task
    xTaskCreatePinnedToCore(
        Anim_Task,
        "Anim_Task",
        8192,
        NULL,
        1,
        NULL,
        ARDUINO_RUNNING_CORE);

    // Status LED on core 1 — low rate, updates g_status-driven color at 10 Hz
    xTaskCreatePinnedToCore(
        LED_Task,
        "LED_Task",
        2048,
        NULL,
        1,
        NULL,
        ARDUINO_RUNNING_CORE);

#ifdef FIELD_LOG
    FieldLog::startTask();
#endif
}

#pragma endregion

// ============================================================================
#pragma region MAIN LOOP
// ============================================================================

void loop()
{
    // setup() has started every task, so this one has nothing left to do. Deleting it
    // stops it spinning on core 1 at Anim_Task's priority, where it kept the CPU after
    // every I2C wait until the next 1 ms tick.
    vTaskDelete(NULL);
}

#pragma endregion
