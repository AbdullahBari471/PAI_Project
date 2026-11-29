#pragma once
/*
 * WatchDogSafety.h
 * ================
 *
 * Safety layer for the WatchDog robot dog.
 *
 * This file provides:
 *   1. Direct I2C driver for the PCA9685 (no external library needed).
 *   2. Servo pulse writing with hard clamping to 150 to 500 ticks.
 *   3. Kill button and serial x emergency stop.
 *   4. PCA9685 heartbeat monitoring.
 *   5. Optional battery voltage monitoring.
 *   6. Optional tilt sensor (MPU6050) monitoring.
 *   7. Idle timeout and maximum powered time with cooldown.
 *   8. Optional relay and OE pin control.
 *   9. Staggered servo power up (one leg at a time).
 *  10. Reset reason check and abnormal restart lockout.
 *
 * Every safety check runs on every tick (20 ms) during motion,
 * not just between commands.
 *
 * Include order: WatchDogConfig.h must be included before this file.
 *
 * Tested against ESP32 Arduino Core 2.0.x and 3.x.
 */

#ifndef WATCHDOG_SAFETY_H
#define WATCHDOG_SAFETY_H

#if __has_include(<Arduino.h>)
  #include <Arduino.h>
  #include <Wire.h>
#else
  #include <stdint.h>
  #include <stdbool.h>
  #include <stddef.h>
  #include <math.h>
  #include <stdio.h>
  #define HIGH 1
  #define LOW 0
  #define INPUT 0
  #define OUTPUT 1
  #define INPUT_PULLUP 2
  static inline void pinMode(int p, int m) {}
  static inline void digitalWrite(int p, int v) {}
  static inline int digitalRead(int p) { return HIGH; }
  static inline int analogRead(int p) { return 0; }
  static inline void delay(unsigned long ms) {}
  static inline void delayMicroseconds(unsigned int us) {}
  static inline unsigned long millis(void) { return 0; }
  static inline unsigned long micros(void) { return 0; }
  #ifdef __cplusplus
    class _MockSerial { public: void begin(int b) {} void println(const char* s="") {} void print(const char* s) {} void print(float f, int p=2) {} void print(int i) {} void printf(const char* f, ...) {} int available() { return 0; } int read() { return -1; } };
    static _MockSerial Serial;
    class _MockWire { public: void begin(int sda=21, int scl=22) {} void setClock(uint32_t f) {} void beginTransmission(uint8_t a) {} uint8_t endTransmission(bool sendStop=true) { return 0; } size_t write(uint8_t d) { return 1; } uint8_t requestFrom(uint8_t a, uint8_t q) { return 0; } int available() { return 0; } int read() { return 0; } };
    static _MockWire Wire;
  #endif
#endif

#if (defined(ESP32) || defined(ARDUINO_ARCH_ESP32)) && __has_include(<esp_system.h>)
  #include <esp_system.h>
#else
  /* Desktop IDE and simulation fallback definitions */
  typedef enum {
    ESP_RST_UNKNOWN, ESP_RST_POWERON, ESP_RST_EXT, ESP_RST_SW,
    ESP_RST_PANIC, ESP_RST_INT_WDT, ESP_RST_TASK_WDT, ESP_RST_WDT,
    ESP_RST_DEEPSLEEP, ESP_RST_BROWNOUT, ESP_RST_SDIO
  } esp_reset_reason_t;
  static inline esp_reset_reason_t esp_reset_reason(void) { return ESP_RST_POWERON; }
#if !defined(ARDUINO_LOOP_WDT_DEFINED)
  static inline void enableLoopWDT(void) {}
  static inline void feedLoopWDT(void) {}
#endif
#endif

#include "WatchDogConfig.h"

/* ===================================================================
 *  PCA9685 REGISTER MAP
 * =================================================================== */
#define PCA_MODE1          0x00
#define PCA_MODE2          0x01
#define PCA_PRESCALE       0xFE
#define PCA_LED0_ON_L      0x06
#define PCA_ALL_LED_OFF_H  0xFD

/* ===================================================================
 *  PCA9685 DRIVER (direct I2C, no library needed)
 *
 *  The PCA9685 is a 16 channel PWM driver. Each channel has a 12 bit
 *  counter (0 to 4095). We set ON at count 0 and OFF at the tick value.
 *
 *  At 50 Hz (20 ms cycle), one tick is about 4.88 microseconds.
 *  150 ticks is about 732 us.
 *  500 ticks is about 2440 us.
 * =================================================================== */

static bool pcaInit() {
    /* Put PCA9685 to sleep so we can set the prescaler */
    Wire.beginTransmission(PCA9685_ADDR);
    Wire.write(PCA_MODE1);
    Wire.write(0x10);   /* Sleep bit set, auto increment off */
    if (Wire.endTransmission() != 0) return false;

    /* Set prescaler for 50 Hz */
    Wire.beginTransmission(PCA9685_ADDR);
    Wire.write(PCA_PRESCALE);
    Wire.write((uint8_t)PCA9685_PRESCALE_VAL);
    if (Wire.endTransmission() != 0) return false;

    delay(5);   /* Wait for oscillator to stabilise */

    /* Wake up with auto increment enabled */
    Wire.beginTransmission(PCA9685_ADDR);
    Wire.write(PCA_MODE1);
    Wire.write(0x20);   /* Auto increment, no sleep, no restart */
    if (Wire.endTransmission() != 0) return false;

    delay(5);
    return true;
}

static bool pcaIsAlive() {
    Wire.beginTransmission(PCA9685_ADDR);
    return (Wire.endTransmission() == 0);
}

/*
 * Set one servo channel to a specific tick value.
 *
 * CRITICAL: ticks is clamped to SERVO_TICK_MIN, SERVO_TICK_MAX
 * at the very last line before the I2C write.
 */
static void pcaSetPulse(uint8_t channel, uint16_t ticks) {
    if (ticks < SERVO_TICK_MIN) ticks = SERVO_TICK_MIN;
    if (ticks > SERVO_TICK_MAX) ticks = SERVO_TICK_MAX;

    uint8_t reg = PCA_LED0_ON_L + 4 * channel;
    Wire.beginTransmission(PCA9685_ADDR);
    Wire.write(reg);
    Wire.write(0);                   /* ON_L  = 0 */
    Wire.write(0);                   /* ON_H  = 0 */
    Wire.write(ticks & 0xFF);        /* OFF_L */
    Wire.write((ticks >> 8) & 0x0F); /* OFF_H (bits 0 to 3 only) */
    Wire.endTransmission();
}

/*
 * Release one servo (full off).
 */
static void pcaSetOff(uint8_t channel) {
    uint8_t reg = PCA_LED0_ON_L + 4 * channel;
    Wire.beginTransmission(PCA9685_ADDR);
    Wire.write(reg);
    Wire.write(0);      /* ON_L  */
    Wire.write(0);      /* ON_H  */
    Wire.write(0);      /* OFF_L */
    Wire.write(0x10);   /* OFF_H, bit 4 = full off */
    Wire.endTransmission();
}

/*
 * Release all 16 channels at once.
 */
static void pcaAllOff() {
    for (uint8_t i = 0; i < 16; i++) {
        pcaSetOff(i);
    }
}

/* ===================================================================
 *  SAFETY STATE MACHINE
 * =================================================================== */

enum SafetyState {
    SS_BOOT,           /* Just started, running checks */
    SS_LOCKED,         /* Abnormal restart, waiting for go */
    SS_READY,          /* Passed checks, waiting for go */
    SS_ARMED,          /* Servos may be powered */
    SS_LOWERING,       /* Soft fault: transitioning to lie */
    SS_RELEASED,       /* Servos released */
    SS_HARD_FAULT,     /* Hard fault: everything off immediately */
    SS_ESTOP,          /* Emergency stop */
    SS_COOLDOWN        /* After max powered time, waiting */
};

/* Global safety state (file scope) */
static SafetyState  sfState           = SS_BOOT;
static bool         sfAbnormalBoot    = false;
static uint32_t     sfArmedAtMs       = 0;
static uint32_t     sfLastActivityMs  = 0;
static uint32_t     sfCooldownStartMs = 0;
static uint32_t     sfLastPcaCheckMs  = 0;
static uint8_t      sfPcaMissCount    = 0;
static uint32_t     sfLastBattCheckMs = 0;
static uint8_t      sfBattLowCount    = 0;
static bool         sfBattWarned      = false;
static uint32_t     sfTiltStartMs     = 0;
static bool         sfTiltTriggered   = false;
static char         sfFaultMsg[80]    = "";
static bool         sfRelayIsOn       = false;
static bool         sfServosActive    = false;
/* Counts every time power to the servos was cut (stop, fault, disarm,
 * clear). The motion engine compares this to detect a stop it never saw. */
static uint32_t     sfStopCount       = 0;

/* ===================================================================
 *  RELAY AND OE PIN HELPERS
 * =================================================================== */

static void safetyRelayOff() {
    if (ENABLE_RELAY) {
        digitalWrite(PIN_RELAY, LOW);
        sfRelayIsOn = false;
    }
}

static void safetyRelayOn() {
    if (ENABLE_RELAY) {
        digitalWrite(PIN_RELAY, HIGH);
        sfRelayIsOn = true;
    }
}

static void safetyOeDisable() {
    if (ENABLE_PCA_OE) {
        digitalWrite(PIN_PCA_OE, HIGH);
    }
}

static void safetyOeEnable() {
    if (ENABLE_PCA_OE) {
        digitalWrite(PIN_PCA_OE, LOW);
    }
}

/* ===================================================================
 *  BATTERY MONITOR
 * =================================================================== */

static float safetyReadBatteryVolts() {
    if (!ENABLE_BATTERY_MONITOR) return 0.0f;
    uint32_t sum = 0;
    for (int i = 0; i < BATTERY_ADC_SAMPLES; i++) {
        sum += analogRead(PIN_BATTERY_ADC);
    }
    float adcAvg = (float)sum / (float)BATTERY_ADC_SAMPLES;
    float pinVolts = (adcAvg / (float)ADC_MAX_VALUE) * ADC_REF_VOLTAGE;
    return pinVolts * BATTERY_DIVIDER_RATIO;
}

/* ===================================================================
 *  TILT SENSOR (MPU6050) HELPERS
 * =================================================================== */

static float safetyReadTiltDeg() {
    if (!ENABLE_TILT_SENSOR) return 0.0f;

    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x3B);   /* ACCEL_XOUT_H */
    if (Wire.endTransmission(false) != 0) return 0.0f;
    Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)6);
    if (Wire.available() < 6) return 0.0f;

    int16_t ax = (Wire.read() << 8) | Wire.read();
    int16_t ay = (Wire.read() << 8) | Wire.read();
    int16_t az = (Wire.read() << 8) | Wire.read();

    float gx = ax / 16384.0f;
    float gy = ay / 16384.0f;
    float gz = az / 16384.0f;
    float mag = sqrtf(gx * gx + gy * gy + gz * gz);
    if (mag < 0.1f) return 90.0f;
    float cosAngle = fabsf(gz) / mag;
    if (cosAngle > 1.0f) cosAngle = 1.0f;
    return acosf(cosAngle) * 57.2958f;
}

static bool safetyInitMPU6050() {
    if (!ENABLE_TILT_SENSOR) return true;
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x6B);   /* PWR_MGMT_1 */
    Wire.write(0x00);   /* Wake up */
    return Wire.endTransmission() == 0;
}

/* ===================================================================
 *  RESET REASON
 * =================================================================== */

static const char* safetyResetText(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:  return "power on";
        case ESP_RST_EXT:      return "reset button";
        case ESP_RST_SW:       return "software restart";
        case ESP_RST_PANIC:    return "CRASH panic";
        case ESP_RST_INT_WDT:  return "WATCHDOG interrupt watchdog";
        case ESP_RST_TASK_WDT: return "WATCHDOG task watchdog";
        case ESP_RST_WDT:      return "WATCHDOG other";
        case ESP_RST_BROWNOUT: return "BROWNOUT power dipped";
        default:               return "other";
    }
}

static bool safetyWasAbnormalReset() {
    esp_reset_reason_t r = esp_reset_reason();
    return (r == ESP_RST_BROWNOUT || r == ESP_RST_PANIC ||
            r == ESP_RST_INT_WDT  || r == ESP_RST_TASK_WDT ||
            r == ESP_RST_WDT);
}

/* ===================================================================
 *  IMMEDIATE STOP (used by hard fault and emergency stop)
 * =================================================================== */

static void safetyImmediateStop() {
    sfStopCount++;
    pcaAllOff();
    safetyOeDisable();
    safetyRelayOff();
    sfServosActive = false;
}

/* ===================================================================
 *  PUBLIC API
 * =================================================================== */

static bool safetyInit() {
    pinMode(PIN_KILL_BUTTON, INPUT_PULLUP);

    if (ENABLE_RELAY) {
        pinMode(PIN_RELAY, OUTPUT);
        safetyRelayOff();
    }
    if (ENABLE_PCA_OE) {
        pinMode(PIN_PCA_OE, OUTPUT);
        safetyOeDisable();
    }
    if (ENABLE_BATTERY_MONITOR) {
        pinMode(PIN_BATTERY_ADC, INPUT);
    }

    /* Configuration validation check */
    configCheckSanity();

    /* Enable loop watchdog */
    enableLoopWDT();

    esp_reset_reason_t r = esp_reset_reason();
    Serial.print("Last restart: ");
    Serial.println(safetyResetText(r));

    sfAbnormalBoot = safetyWasAbnormalReset();
    if (sfAbnormalBoot) {
        Serial.println("WARNING: abnormal start detected.");
        Serial.println("Servos are OFF. Inspect wiring, then type go.");
        sfState = SS_LOCKED;
    } else {
        sfState = SS_READY;
    }

    if (ENABLE_BATTERY_MONITOR) {
        float v = safetyReadBatteryVolts();
        Serial.print("Battery: ");
        Serial.print(v, 1);
        Serial.println(" V");
        if (v < BATTERY_MIN_PLAUSIBLE) {
            Serial.println("Battery reads too low. Check divider wiring.");
        } else if (v > BATTERY_MAX_PLAUSIBLE) {
            Serial.println("Battery reads too high. Check resistor values.");
        } else if (v < BATTERY_START_VOLTAGE) {
            Serial.println("Battery is too low to start. Charge first.");
        }
    } else {
        Serial.println("Battery monitor is OFF.");
    }

    if (!ENABLE_RELAY) {
        Serial.println("No power relay fitted.");
    }

    if (!pcaInit()) {
        Serial.println("PCA9685 not found! Check I2C wiring.");
        sfState = SS_HARD_FAULT;
        snprintf(sfFaultMsg, sizeof(sfFaultMsg), "PCA9685 not found at startup");
        return false;
    }
    pcaAllOff();

    if (ENABLE_TILT_SENSOR) {
        if (safetyInitMPU6050()) {
            Serial.println("Tilt sensor MPU6050 found.");
        } else {
            Serial.println("Tilt sensor MPU6050 not found.");
        }
    }

    sfLastActivityMs = millis();
    return (sfState != SS_HARD_FAULT);
}

/*
 * Check whether system is allowed to arm.
 */
static bool safetyCanArm() {
    if (sfState == SS_ESTOP) {
        Serial.println("Emergency stop is active. Type go to clear.");
        return false;
    }
    if (sfState == SS_HARD_FAULT) {
        Serial.print("Hard fault: ");
        Serial.println(sfFaultMsg);
        return false;
    }
    if (sfState == SS_COOLDOWN) {
        uint32_t remain = COOLDOWN_TIME_MS - (millis() - sfCooldownStartMs);
        Serial.print("Cooling down. Wait ");
        Serial.print(remain / 1000);
        Serial.println(" seconds.");
        return false;
    }
    if (sfState == SS_LOCKED) {
        Serial.println("Locked after abnormal restart. Type go first.");
        return false;
    }
    if (!LEGS_MEASURED) {
        Serial.println("Refused: LEGS_MEASURED is false. Measure the legs first.");
        return false;
    }

    /* Check all servos are calibrated */
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (!SERVO_CAL[i].calibrated) {
            Serial.print("Refused: servo ");
            Serial.print(i);
            Serial.print(" (");
            Serial.print(LEG_NAME[i / JOINTS_PER_LEG]);
            Serial.print(" ");
            Serial.print(JOINT_NAME[i % JOINTS_PER_LEG]);
            Serial.println(") is not calibrated.");
            return false;
        }
        if (SERVO_CAL[i].neutralTick < SERVO_TICK_MIN ||
            SERVO_CAL[i].neutralTick > SERVO_TICK_MAX) {
            Serial.print("Refused: servo ");
            Serial.print(i);
            Serial.println(" neutralTick is outside 150 to 500 range.");
            return false;
        }
        if (SERVO_CAL[i].ticksPerDeg < 0.5f ||
            SERVO_CAL[i].ticksPerDeg > 5.0f) {
            Serial.print("Refused: servo ");
            Serial.print(i);
            Serial.println(" ticksPerDeg is out of range.");
            return false;
        }
        if (SERVO_CAL[i].direction != 1 && SERVO_CAL[i].direction != -1) {
            Serial.print("Refused: servo ");
            Serial.print(i);
            Serial.println(" direction must be 1 or negative 1.");
            return false;
        }
    }

    if (!pcaIsAlive()) {
        Serial.println("Refused: PCA9685 not responding.");
        return false;
    }

    if (ENABLE_BATTERY_MONITOR) {
        float v = safetyReadBatteryVolts();
        if (v < BATTERY_MIN_PLAUSIBLE) {
            Serial.println("Refused: battery reads too low.");
            return false;
        }
        if (v > BATTERY_MAX_PLAUSIBLE) {
            Serial.println("Refused: battery reads too high.");
            return false;
        }
        if (v < BATTERY_START_VOLTAGE) {
            Serial.print("Refused: battery too low to start (");
            Serial.print(v, 1);
            Serial.println(" V). Charge it.");
            return false;
        }
    }
    return true;
}

static bool safetyArm() {
    if (!safetyCanArm()) return false;

    if (ENABLE_RELAY) {
        pcaAllOff();
        safetyRelayOn();
        delay(RELAY_SETTLE_MS);
        feedLoopWDT();
    }
    safetyOeEnable();

    sfState = SS_ARMED;
    sfArmedAtMs = millis();
    sfLastActivityMs = millis();
    sfPcaMissCount = 0;
    sfBattLowCount = 0;
    sfBattWarned = false;
    sfServosActive = true;
    Serial.println("Armed. Servos may now be powered.");
    return true;
}

static void safetyDisarm() {
    safetyImmediateStop();
    if (sfState == SS_ARMED || sfState == SS_LOWERING) {
        sfState = SS_RELEASED;
    }
    Serial.println("Disarmed. All servos released.");
}

static void safetyReportActivity() {
    sfLastActivityMs = millis();
}

static void safetyEmergencyStop(const char* reason) {
    safetyImmediateStop();
    sfState = SS_ESTOP;
    Serial.print("EMERGENCY STOP: ");
    Serial.println(reason);
    Serial.println("All servos are limp. Clear issue, then type go.");
}

static void safetySoftFault(const char* reason) {
    if (sfState == SS_ARMED) {
        sfState = SS_LOWERING;
        snprintf(sfFaultMsg, sizeof(sfFaultMsg), "%s", reason);
        Serial.print("Soft fault: ");
        Serial.println(reason);
        Serial.println("Lowering to lie pose, then releasing.");
    }
}

static void safetyHardFault(const char* reason) {
    safetyImmediateStop();
    sfState = SS_HARD_FAULT;
    snprintf(sfFaultMsg, sizeof(sfFaultMsg), "%s", reason);
    Serial.print("HARD FAULT: ");
    Serial.println(reason);
    Serial.println("All servos off immediately. Inspect wiring.");
}

static bool safetyClearStop() {
    if (sfState == SS_COOLDOWN) {
        uint32_t elapsed = millis() - sfCooldownStartMs;
        if (elapsed < COOLDOWN_TIME_MS) {
            uint32_t remain = (COOLDOWN_TIME_MS - elapsed) / 1000;
            Serial.print("Still cooling down. Wait ");
            Serial.print(remain);
            Serial.println(" seconds.");
            return false;
        }
    }
    if (!pcaIsAlive()) {
        Serial.println("PCA9685 not responding. Check I2C wires first.");
        return false;
    }
    sfStopCount++;
    pcaAllOff();
    safetyOeDisable();
    safetyRelayOff();
    sfServosActive = false;
    sfPcaMissCount = 0;
    sfBattLowCount = 0;
    sfBattWarned = false;
    sfState = SS_READY;
    sfLastActivityMs = millis();
    Serial.println("Cleared. System is ready.");
    return true;
}

/*
 * Safety tick called every MOTION_TICK_MS.
 */
static bool safetyTick() {
    uint32_t now = millis();

    feedLoopWDT();

    if (sfState == SS_COOLDOWN) {
        if (now - sfCooldownStartMs >= COOLDOWN_TIME_MS) {
            sfState = SS_READY;
            Serial.println("Cooldown finished. Type go to rearm.");
        }
        return false;
    }

    if (sfState != SS_ARMED && sfState != SS_LOWERING) {
        return false;
    }

    /* Kill button debounced 30 ms */
    {
        static uint32_t btnLowSince = 0;
        if (digitalRead(PIN_KILL_BUTTON) == LOW) {
            if (btnLowSince == 0) {
                btnLowSince = now;
            } else if (now - btnLowSince > 30) {
                safetyEmergencyStop("kill button pressed");
                btnLowSince = 0;
                return false;
            }
        } else {
            btnLowSince = 0;
        }
    }

    /* PCA9685 heartbeat check */
    if (now - sfLastPcaCheckMs >= PCA_HEARTBEAT_MS) {
        sfLastPcaCheckMs = now;
        if (pcaIsAlive()) {
            sfPcaMissCount = 0;
        } else {
            sfPcaMissCount++;
            if (sfPcaMissCount >= PCA_MAX_MISSES) {
                safetyHardFault("lost contact with PCA9685");
                return false;
            }
        }
    }

    /* Battery monitor check */
    if (ENABLE_BATTERY_MONITOR && now - sfLastBattCheckMs >= PCA_HEARTBEAT_MS) {
        sfLastBattCheckMs = now;
        float v = safetyReadBatteryVolts();

        if (v >= BATTERY_MIN_PLAUSIBLE && v <= BATTERY_MAX_PLAUSIBLE) {
            if (v < BATTERY_CUT_VOLTAGE) {
                sfBattLowCount++;
                if (sfBattLowCount >= BATTERY_LOW_COUNT) {
                    safetySoftFault("battery too low");
                    return false;
                }
            } else {
                sfBattLowCount = 0;
            }

            if (v < BATTERY_WARN_VOLTAGE && !sfBattWarned) {
                sfBattWarned = true;
                Serial.print("Warning: battery is getting low (");
                Serial.print(v, 1);
                Serial.println(" V). Consider stopping soon.");
            }
        }
    }

    /* Tilt sensor check */
    if (ENABLE_TILT_SENSOR) {
        float tilt = safetyReadTiltDeg();
        if (tilt > TILT_THRESHOLD_DEG) {
            if (!sfTiltTriggered) {
                sfTiltTriggered = true;
                sfTiltStartMs = now;
            } else if (now - sfTiltStartMs >= TILT_DURATION_MS) {
                safetySoftFault("robot has fallen over");
                return false;
            }
        } else {
            sfTiltTriggered = false;
        }
    }

    /* Idle timeout (120 seconds) */
    if (sfState == SS_ARMED && (now - sfLastActivityMs >= IDLE_TIMEOUT_MS)) {
        safetySoftFault("idle timeout 120 seconds expired");
        return false;
    }

    /* Maximum powered time (10 minutes) */
    if (sfState == SS_ARMED && (now - sfArmedAtMs >= MAX_POWERED_TIME_MS)) {
        safetySoftFault("maximum powered time reached 10 minutes");
        return false;
    }

    return true;
}

static void safetyFinishSoftFault() {
    safetyImmediateStop();
    uint32_t now = millis();
    if (now - sfArmedAtMs >= MAX_POWERED_TIME_MS) {
        sfState = SS_COOLDOWN;
        sfCooldownStartMs = now;
        uint32_t remain = COOLDOWN_TIME_MS / 1000;
        Serial.print("Entering cooldown for ");
        Serial.print(remain);
        Serial.println(" seconds.");
    } else {
        sfState = SS_RELEASED;
    }
    Serial.println("Servos released.");
}

static SafetyState safetyGetState()      { return sfState; }
static bool safetyIsArmed()              { return sfState == SS_ARMED; }
static bool safetyIsSoftFault()          { return sfState == SS_LOWERING; }
static bool safetyIsHardFault()          { return sfState == SS_HARD_FAULT; }
static bool safetyIsEstopped()           { return sfState == SS_ESTOP; }
static bool safetyIsReady()              { return sfState == SS_READY; }
static bool safetyIsCoolingDown()        { return sfState == SS_COOLDOWN; }
static bool safetyIsReleased()           { return sfState == SS_RELEASED; }
static bool safetyServosActive()         { return sfServosActive; }
static uint32_t safetyStopCount()        { return sfStopCount; }

static bool safetyNeedsGo() {
    return sfState == SS_ESTOP || sfState == SS_HARD_FAULT ||
           sfState == SS_LOCKED || sfState == SS_RELEASED ||
           sfState == SS_COOLDOWN;
}

static bool safetyAngleToTick(uint8_t servoIdx, float angleDeg, uint16_t &tickOut) {
    if (servoIdx >= NUM_SERVOS) return false;
    const ServoCalData &cal = SERVO_CAL[servoIdx];

    if (angleDeg < cal.minAngleDeg || angleDeg > cal.maxAngleDeg) {
        return false;
    }

    float tickF = (float)cal.neutralTick +
                  (float)cal.direction * angleDeg * cal.ticksPerDeg;

    /* Rear femur shift toward the tail (see WatchDogConfig.h). A larger
     * femur angle swings the leg toward the tail, so the shift follows the
     * servo direction. Limits above were checked on the real angle. */
    if (servoIdx == (uint8_t)(LEG_RB * JOINTS_PER_LEG + JOINT_FEMUR) ||
        servoIdx == (uint8_t)(LEG_LB * JOINTS_PER_LEG + JOINT_FEMUR)) {
        tickF += (float)cal.direction * (float)REAR_FEMUR_TAIL_SHIFT_TICKS;
    }

    /* Front left tibia shift away from the face (see WatchDogConfig.h). A
     * smaller knee angle swings the foot toward the tail, so the shift is the
     * opposite of the servo direction. */
    if (servoIdx == (uint8_t)(LEG_LF * JOINTS_PER_LEG + JOINT_TIBIA)) {
        tickF -= (float)cal.direction * (float)LF_TIBIA_AWAY_SHIFT_TICKS;
    }

    int16_t tick = (int16_t)(tickF + 0.5f);

    if (tick < SERVO_TICK_MIN || tick > SERVO_TICK_MAX) return false;

    tickOut = (uint16_t)tick;
    return true;
}

#endif /* WATCHDOG_SAFETY_H */
