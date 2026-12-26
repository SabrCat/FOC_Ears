#ifdef FIELD_LOG

#include "FieldLog.h"
#include <atomic>
#include "esp_attr.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

namespace FieldLog
{
    namespace
    {
        // ── Record layout ────────────────────────────────────────────────────────
        // Every record is 32 bytes, little-endian, and starts with the same header.
        // The parser script mirrors these structs — change both together and bump
        // FORMAT_VERSION.
        constexpr size_t RECORD_SIZE = 32;
        constexpr uint8_t FORMAT_VERSION = 3; // 2: adds ANIMATION records, 3: adds MOTOR records

        enum RecordType : uint8_t
        {
            BOOT = 1,     // one per start: separates recording sessions
            MOTION = 2,   // 50 Hz: head motion + what the ears were told to do
            DISTANCE = 3, // every distance reading
            MARKER = 4,   // boot button press
            STATS = 5,    // every 10 s: logger health
            ANIMATION = 6, // 25 Hz: what each animation layer contributed
            MOTOR = 7,     // 25 Hz: measured ear angles and motor voltages
        };

        struct __attribute__((packed)) Header
        {
            uint32_t timeMs;  // millis() since this start
            uint8_t type;     // RecordType; 0xFF = erased flash, never written
            uint8_t checksum; // sum of all other bytes — detects a write torn by power loss
        };

        struct __attribute__((packed)) BootRecord
        {
            Header header;
            uint8_t formatVersion;
            uint8_t resetReason; // esp_reset_reason_t — tells crashes from power-ons
            uint8_t unused[24];
        };

        struct __attribute__((packed)) MotionRecord
        {
            Header header;
            int16_t gyro[3];                 // °/s × 10, mean of 4 samples
            int16_t acceleration[3];         // g × 10000, includes gravity, mean of 4 samples
            int16_t roll, pitch, yaw;        // ° × 100
            int16_t rightTarget, leftTarget; // rad × 1000, before the 0..MOTOR_THROW clamp
            int16_t headpatIntensity;        // × 10000
            uint8_t unused[2];
        };

        struct __attribute__((packed)) AnimationRecord
        {
            Header header;
            int16_t gaitLateral, gaitVertical;                 // × 1000 (can exceed 1)
            int16_t nod, look, social;                         // × 10000
            int16_t rightListenIntensity, leftListenIntensity; // × 10000
            int16_t rightListenPosition, leftListenPosition;   // rad × 1000
            int16_t rightFlick, leftFlick;                     // rad × 1000
            int16_t turnHold;                                  // rad × 1000
            uint8_t unused[2];
        };

        struct __attribute__((packed)) MotorRecord
        {
            Header header;
            int16_t rightAngle, leftAngle;               // rad × 1000, measured
            int16_t rightVoltage, leftVoltage;           // V × 1000
            int16_t rightVoltageLimit, leftVoltageLimit; // V × 1000
            uint8_t unused[14];
        };

        struct __attribute__((packed)) DistanceRecord
        {
            Header header;
            uint16_t distanceMm;
            uint8_t rangeStatus; // VL53L1X::RangeStatus, 0 = valid
            uint8_t unused1;
            float signalMcps;   // peak signal count rate
            float ambientMcps;  // ambient count rate
            float activePixels; // effective SPADs; light per pixel = signal / activePixels
            uint8_t unused2[10];
        };

        struct __attribute__((packed)) MarkerRecord
        {
            Header header; // timeMs = moment the button went down
            uint32_t pressDurationMs;
            uint8_t unused[22];
        };

        struct __attribute__((packed)) StatsRecord
        {
            Header header;
            uint32_t bytesUsed;
            uint32_t droppedRecords; // total since start: queue full or partition full
            uint32_t slowestWriteUs; // longest flash write in the last interval ≈ longest FOC stall
            uint8_t unused[14];
        };

        // ── Tuning ───────────────────────────────────────────────────────────────
        constexpr int SAMPLES_PER_MOTION_RECORD = 4;  // 200 Hz Anim_Task → 50 Hz records
        constexpr int SAMPLES_PER_ANIMATION_RECORD = 8; // → 25 Hz: layers change slower than raw motion
        constexpr int SAMPLES_PER_MOTOR_RECORD = 8;     // → 25 Hz: enough to tell a 0.3 s from a 2 s release
        constexpr uint32_t WRITER_PERIOD_MS = 20;     // writer task wake-up + button poll
        constexpr uint32_t MIN_PRESS_MS = 50;         // shorter = contact bounce, ignored
        constexpr uint32_t CLEAR_HOLD_MS = 20000;     // long enough that nobody clears by accident
        constexpr uint32_t STATS_INTERVAL_MS = 10000;
        constexpr size_t QUEUE_DEPTH = 128;           // records ≈ 2 s of logging, 4 KB RAM
        constexpr size_t FLASH_PAGE_SIZE = 256;       // one flash program operation
        constexpr size_t ERASE_STEP = 64 * 1024;      // flash block erase size
        constexpr uint32_t CLEAR_REQUEST_MAGIC = 0xC1EA2DA7;

        // Survives esp_restart() but not a power cycle: carries the clear request
        // from the button hold to the next startup.
        RTC_NOINIT_ATTR uint32_t clearRequest;

        // ── State ────────────────────────────────────────────────────────────────
        const esp_partition_t *partition = nullptr;
        QueueHandle_t queue = nullptr;
        uint8_t bootButton = 0;
        std::atomic<uint32_t> droppedRecords{0};

        // Writer task only (after begin()).
        size_t writeOffset = 0; // first empty byte in the partition
        bool full = false;
        uint8_t pageBuffer[FLASH_PAGE_SIZE];
        size_t pageFill = 0;
        uint32_t slowestWriteUs = 0;

        // Anim_Task only.
        float gyroSum[3] = {};
        float accelerationSum[3] = {};
        int motionSampleCount = 0;
        int animationSampleCount = 0;
        int motorSampleCount = 0;

        // ── Helpers ──────────────────────────────────────────────────────────────

        int16_t toFixed(float value, float scale)
        {
            return (int16_t)constrain(lroundf(value * scale), -32768L, 32767L);
        }

        // Stamps the header and hands the record to the writer task. Never blocks:
        // a full queue drops the record and counts it, so logging can never stall
        // Anim_Task.
        template <typename RecordT>
        void enqueue(RecordT &record, RecordType type, uint32_t timeMs)
        {
            static_assert(sizeof(RecordT) == RECORD_SIZE, "every record must be exactly 32 bytes");
            if (queue == nullptr)
                return;
            record.header.timeMs = timeMs;
            record.header.type = type;
            record.header.checksum = 0;
            uint8_t checksum = 0;
            const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&record);
            for (size_t i = 0; i < RECORD_SIZE; i++)
                checksum += bytes[i];
            record.header.checksum = checksum;
            if (xQueueSend(queue, &record, 0) != pdTRUE)
                droppedRecords++;
        }

        bool isSlotEmpty(size_t offset)
        {
            uint8_t slot[RECORD_SIZE];
            if (esp_partition_read(partition, offset, slot, RECORD_SIZE) != ESP_OK)
                return false;
            for (uint8_t byte : slot)
                if (byte != 0xFF)
                    return false;
            return true;
        }

        // Recordings are one contiguous block from the partition start, so the end
        // is found by binary search over 32-byte slots.
        size_t findEnd()
        {
            size_t low = 0;
            size_t high = partition->size / RECORD_SIZE;
            while (low < high)
            {
                const size_t middle = (low + high) / 2;
                if (isSlotEmpty(middle * RECORD_SIZE))
                    high = middle;
                else
                    low = middle + 1;
            }
            return low * RECORD_SIZE;
        }

        // Erases only the blocks that hold data. Runs before the motors exist, so
        // the long flash freeze is harmless; the delay between blocks lets the idle
        // tasks feed the watchdog.
        void eraseRecordings(size_t usedBytes)
        {
            for (size_t offset = 0; offset < usedBytes; offset += ERASE_STEP)
            {
                esp_partition_erase_range(partition, offset, ERASE_STEP);
                delay(1);
            }
        }

        // Writes the buffered records. Every write ends on a flash page boundary,
        // so each one is a single program operation (~1 ms freeze of both cores).
        void flushPage()
        {
            const uint32_t startUs = micros();
            const esp_err_t result = esp_partition_write(partition, writeOffset, pageBuffer, pageFill);
            const uint32_t tookUs = micros() - startUs;
            if (tookUs > slowestWriteUs)
                slowestWriteUs = tookUs;
            if (result != ESP_OK)
            {
                Serial.printf("FieldLog: flash write failed (%d) — logging stopped\n", result);
                full = true;
                return;
            }
            writeOffset += pageFill;
            pageFill = 0;
            if (writeOffset >= partition->size)
            {
                Serial.println("FieldLog: partition full — logging stopped");
                full = true;
            }
        }

        void appendRecord(const uint8_t *record)
        {
            if (full)
            {
                droppedRecords++;
                return;
            }
            memcpy(pageBuffer + pageFill, record, RECORD_SIZE);
            pageFill += RECORD_SIZE;
            const size_t roomInPage = FLASH_PAGE_SIZE - (writeOffset % FLASH_PAGE_SIZE);
            if (pageFill == roomInPage)
                flushPage();
        }

        // Polled from the writer task. Every press becomes a marker with its
        // duration. A hold of CLEAR_HOLD_MS clears on release, not while held:
        // the boot button is a strapping pin, and a restart while it is held
        // could land in the bootloader instead of the firmware.
        void handleButton()
        {
            static bool pressed = false;
            static uint32_t pressStartMs = 0;
            const bool down = digitalRead(bootButton) == LOW;
            const uint32_t now = millis();
            if (down && !pressed)
            {
                pressed = true;
                pressStartMs = now;
            }
            else if (!down && pressed)
            {
                pressed = false;
                const uint32_t durationMs = now - pressStartMs;
                if (durationMs >= CLEAR_HOLD_MS)
                {
                    Serial.println("FieldLog: clear requested — restarting to erase");
                    clearRequest = CLEAR_REQUEST_MAGIC;
                    delay(50);
                    esp_restart();
                }
                if (durationMs >= MIN_PRESS_MS)
                {
                    MarkerRecord marker = {};
                    marker.pressDurationMs = durationMs;
                    enqueue(marker, MARKER, pressStartMs);
                }
            }
        }

        void addAnimationRecord(const AnimationState &animation)
        {
            AnimationRecord record = {};
            record.gaitLateral = toFixed(animation.gaitLateral, 1000.0f);
            record.gaitVertical = toFixed(animation.gaitVertical, 1000.0f);
            record.nod = toFixed(animation.nod, 10000.0f);
            record.look = toFixed(animation.look, 10000.0f);
            record.social = toFixed(animation.social, 10000.0f);
            record.rightListenIntensity = toFixed(animation.rightListenIntensity, 10000.0f);
            record.leftListenIntensity = toFixed(animation.leftListenIntensity, 10000.0f);
            record.rightListenPosition = toFixed(animation.rightListenPosition, 1000.0f);
            record.leftListenPosition = toFixed(animation.leftListenPosition, 1000.0f);
            record.rightFlick = toFixed(animation.rightFlick, 1000.0f);
            record.leftFlick = toFixed(animation.leftFlick, 1000.0f);
            record.turnHold = toFixed(animation.turnHold, 1000.0f);
            enqueue(record, ANIMATION, millis());
        }

        void writerTask(void *)
        {
            uint32_t lastStatsMs = millis();
            uint8_t record[RECORD_SIZE];
            for (;;)
            {
                vTaskDelay(pdMS_TO_TICKS(WRITER_PERIOD_MS));
                handleButton();
                while (xQueueReceive(queue, record, 0) == pdTRUE)
                    appendRecord(record);

                const uint32_t now = millis();
                if (now - lastStatsMs >= STATS_INTERVAL_MS)
                {
                    lastStatsMs = now;
                    StatsRecord stats = {};
                    stats.bytesUsed = writeOffset + pageFill;
                    stats.droppedRecords = droppedRecords;
                    stats.slowestWriteUs = slowestWriteUs;
                    enqueue(stats, STATS, now);
                    Serial.printf("FieldLog: %u of %u KB used, %u records dropped, slowest write %u us%s\n",
                                  (unsigned)(stats.bytesUsed / 1024), (unsigned)(partition->size / 1024),
                                  (unsigned)stats.droppedRecords, (unsigned)slowestWriteUs, full ? ", FULL" : "");
                    slowestWriteUs = 0;
                }
            }
        }
    }

    void begin(uint8_t bootButtonPin)
    {
        bootButton = bootButtonPin;
        partition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, nullptr);
        if (partition == nullptr)
        {
            Serial.println("FieldLog: no spiffs partition — logging disabled");
            return;
        }

        writeOffset = findEnd();
        if (clearRequest == CLEAR_REQUEST_MAGIC)
        {
            clearRequest = 0;
            Serial.printf("FieldLog: erasing %u KB of recordings\n", (unsigned)(writeOffset / 1024));
            eraseRecordings(writeOffset);
            writeOffset = 0;
        }
        full = writeOffset >= partition->size;
        Serial.printf("FieldLog: %u of %u KB used%s\n", (unsigned)(writeOffset / 1024),
                      (unsigned)(partition->size / 1024), full ? " — FULL, not recording" : "");

        queue = xQueueCreate(QUEUE_DEPTH, RECORD_SIZE);
        BootRecord boot = {};
        boot.formatVersion = FORMAT_VERSION;
        boot.resetReason = (uint8_t)esp_reset_reason();
        enqueue(boot, BOOT, millis());
    }

    void startTask()
    {
        if (queue == nullptr)
            return;
        xTaskCreatePinnedToCore(writerTask, "FieldLog_Task", 4096, NULL, 1, NULL, ARDUINO_RUNNING_CORE);
    }

    void addMotionSample(const IMUSensor::State &imu, float rightTarget, float leftTarget, float headpatIntensity,
                         const AnimationState &animation)
    {
        if (++animationSampleCount >= SAMPLES_PER_ANIMATION_RECORD)
        {
            animationSampleCount = 0;
            addAnimationRecord(animation);
        }

        const float gyro[3] = {imu.gx, imu.gy, imu.gz};
        const float acceleration[3] = {imu.ax, imu.ay, imu.az};
        for (int axis = 0; axis < 3; axis++)
        {
            gyroSum[axis] += gyro[axis];
            accelerationSum[axis] += acceleration[axis];
        }
        if (++motionSampleCount < SAMPLES_PER_MOTION_RECORD)
            return;

        MotionRecord record = {};
        for (int axis = 0; axis < 3; axis++)
        {
            record.gyro[axis] = toFixed(gyroSum[axis] / SAMPLES_PER_MOTION_RECORD, 10.0f);
            record.acceleration[axis] = toFixed(accelerationSum[axis] / SAMPLES_PER_MOTION_RECORD, 10000.0f);
            gyroSum[axis] = 0.0f;
            accelerationSum[axis] = 0.0f;
        }
        motionSampleCount = 0;
        record.roll = toFixed(imu.roll, 100.0f);
        record.pitch = toFixed(imu.pitch, 100.0f);
        record.yaw = toFixed(imu.yaw, 100.0f);
        record.rightTarget = toFixed(rightTarget, 1000.0f);
        record.leftTarget = toFixed(leftTarget, 1000.0f);
        record.headpatIntensity = toFixed(headpatIntensity, 10000.0f);
        enqueue(record, MOTION, millis());
    }

    void addMotorSample(const MotorState &motors)
    {
        if (++motorSampleCount < SAMPLES_PER_MOTOR_RECORD)
            return;
        motorSampleCount = 0;
        MotorRecord record = {};
        record.rightAngle = toFixed(motors.rightAngle, 1000.0f);
        record.leftAngle = toFixed(motors.leftAngle, 1000.0f);
        record.rightVoltage = toFixed(motors.rightVoltage, 1000.0f);
        record.leftVoltage = toFixed(motors.leftVoltage, 1000.0f);
        record.rightVoltageLimit = toFixed(motors.rightVoltageLimit, 1000.0f);
        record.leftVoltageLimit = toFixed(motors.leftVoltageLimit, 1000.0f);
        enqueue(record, MOTOR, millis());
    }

    void addDistanceReading(uint16_t distanceMm, uint8_t rangeStatus, float signalMcps, float ambientMcps, float activePixels)
    {
        DistanceRecord record = {};
        record.distanceMm = distanceMm;
        record.rangeStatus = rangeStatus;
        record.signalMcps = signalMcps;
        record.ambientMcps = ambientMcps;
        record.activePixels = activePixels;
        enqueue(record, DISTANCE, millis());
    }
}

#endif
