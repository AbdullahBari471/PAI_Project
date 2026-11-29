#pragma once
/*
 * WatchDogConfig.h
 * ================
 *
 * Central configuration file for the WatchDog robot dog.
 * This is the primary file to configure your robot.
 *
 * Before the robot will walk, you must:
 *   1. Measure your leg dimensions and enter them below.
 *   2. Run 01_Calibration to find servo tick values.
 *   3. Enter the calibration values in the table below.
 *   4. Set LEGS_MEASURED to true.
 *   5. Set WD_BENCH_TEST_ONLY to false.
 *
 * Every value you must measure or change is marked with:
 *   MEASURE THIS  : you must measure this on your physical robot
 *   CHANGE THIS   : you must set this to your own value
 *
 * Tested against ESP32 Arduino Core 2.0.x and 3.x.
 * Uses only APIs common to both core versions.
 */

#include <stdint.h>
#include <math.h>

#if __has_include(<Arduino.h>)
  #include <Arduino.h>
#endif

/* ===================================================================
 *  SECTION 1: MASTER FLAGS
 *  Set these after you complete physical bringup.
 * =================================================================== */

#ifndef WD_BENCH_TEST_ONLY
  #define WD_BENCH_TEST_ONLY         false
#endif

#ifndef LEGS_MEASURED
  #define LEGS_MEASURED              true
#endif

/* ===================================================================
 *  SECTION 2: PIN ASSIGNMENTS
 *  Change only if you wire differently.
 * =================================================================== */

/* I2C bus (PCA9685 and optional MPU6050) */
#define PIN_SDA                    21
#define PIN_SCL                    22

/* Kill button: connect GPIO4 to GND through a normally open push button */
#define PIN_KILL_BUTTON            4

/* Optional relay control (normally open, off at boot) */
#define PIN_RELAY                  26

/* Optional PCA9685 Output Enable (active low: HIGH = all outputs off) */
#define PIN_PCA_OE                 27

/* Ultrasonic sensor HY SRF05 */
/* WARNING: echo pin outputs 5 V. Fit a voltage divider to protect ESP32. */
#define PIN_ULTRA_TRIG             25
#define PIN_ULTRA_ECHO             35

/* DFPlayer Mini on UART2 */
/* Series 1 kohm resistor recommended on TX line GPIO17 */
#define PIN_DFPLAYER_RX            16   /* ESP32 receives from DFPlayer */
#define PIN_DFPLAYER_TX            17   /* ESP32 sends to DFPlayer */

/* ESP32 CAM serial link on UART1 */
#define PIN_CAM_RX                 18   /* ESP32 receives from camera */
#define PIN_CAM_TX                 19   /* ESP32 sends to camera */

/* Optional battery voltage divider (ADC1 only, GPIO34 is input only) */
/* Divider: 22 kohm top, 10 kohm bottom, tap to GPIO34 */
#define PIN_BATTERY_ADC            34

/* ===================================================================
 *  SECTION 3: OPTIONAL HARDWARE FLAGS
 *  Enable features only when the hardware is fitted.
 * =================================================================== */

#define ENABLE_RELAY               false   /* Set true if relay is wired */
#define ENABLE_PCA_OE              false   /* Set true if OE pin is wired */
#define ENABLE_BATTERY_MONITOR     false   /* Set true if divider is fitted */
#define ENABLE_TILT_SENSOR         false   /* Set true if MPU6050 is fitted */
#define ENABLE_TROT_GAIT           true    /* Diagonal trot on. Tilt sensor is optional. */
#define ENABLE_CRAWL_GAIT          true    /* Statically stable crawl enabled */

/* ===================================================================
 *  SECTION 4: PCA9685 SERVO DRIVER
 * =================================================================== */

#define PCA9685_ADDR               0x40
#define PCA9685_FREQ_HZ            50
#define PCA9685_PRESCALE_VAL       121

/* Hard absolute pulse limits in PCA9685 ticks. */
/* Never send a pulse outside this range for any reason. */
#define SERVO_TICK_MIN             150
#define SERVO_TICK_MAX             500

#define NUM_SERVOS                 12
#define NUM_LEGS                   4
#define JOINTS_PER_LEG             3

/* ===================================================================
 *  SECTION 5: SERVO CHANNEL MAP
 *  Three channels per leg in order: hip, femur, tibia.
 * =================================================================== */

#define LEG_LF                     3     /* Left Front  (physical leg on channels 9 to 11) */
#define LEG_RF                     2     /* Right Front (physical leg on channels 6 to 8) */
#define LEG_LB                     1     /* Left Back   (physical leg on channels 3 to 5) */
#define LEG_RB                     0     /* Right Back  (physical leg on channels 0 to 2) */

/* The knees point toward the tail, so the x axis of the leg maths is
 * flipped: positive x is toward the head. */
#define X_AXIS_SIGN                (-1.0f)

#define JOINT_HIP                  0
#define JOINT_FEMUR                1
#define JOINT_TIBIA                2

/* Channel assignments: leg * 3 + joint */
/* LF: 0,1,2   RF: 3,4,5   LB: 6,7,8   RB: 9,10,11 */
static const uint8_t SERVO_CHANNEL[NUM_SERVOS] = {
     0,  1,  2,      /* LF hip, femur, tibia */
     3,  4,  5,      /* RF hip, femur, tibia */
     6,  7,  8,      /* LB hip, femur, tibia */
     9, 10, 11       /* RB hip, femur, tibia */
};

/* ===================================================================
 *  SECTION 6: SERVO CALIBRATION TABLE
 *
 *  Run 01_Calibration to find these values for each servo.
 *
 *  Angle convention (0 degrees = neutral position):
 *    Hip:   0 = leg hangs straight down, no sideways tilt.
 *    Femur: 0 = upper leg points straight down.
 *    Tibia: 0 = lower leg aligned with upper leg (straight).
 *           Positive = knee bends (foot goes backward).
 * =================================================================== */

struct ServoCalData {
    int16_t  neutralTick;     /* Tick value at 0 degrees */
    float    ticksPerDeg;     /* Ticks per degree (about 2.05 for MG996R) */
    int8_t   direction;       /* +1 or negative 1 */
    float    minAngleDeg;     /* Safe minimum angle (degrees) */
    float    maxAngleDeg;     /* Safe maximum angle (degrees) */
    bool     calibrated;      /* CHANGE THIS to true after calibration */
};

/* CHANGE THIS: fill in after running 01_Calibration. */
/* Index = leg * 3 + joint, same order as SERVO_CHANNEL. */
static ServoCalData SERVO_CAL[NUM_SERVOS] = {
    /* RB   Hip ch 0 */ {  425, 2.05f, +1,  -25.0f,  25.0f, true  },  /* recalibrated (was 430) */
    /* RB Femur ch 1 */ {  311, 2.05f, -1,  -27.8f,  70.0f, true  },  /* recalibrated (was 348) */
    /* RB Tibia ch 2 */ {  201, 2.05f, +1,      0.0f, 117.0f, true  },  /* recalibrated (was 188) */
    /* LB   Hip ch 3 */ {  337, 2.05f, -1,  -25.0f,  25.0f, true  },  /* STILL UNCALIBRATED (default) */
    /* LB Femur ch 4 */ {  348, 2.05f, +1,  -39.0f,  60.0f, true  },  /* recalibrated (was 325) */
    /* LB Tibia ch 5 */ {  450, 2.05f, -1,      0.0f, 117.0f, true  },  /* STILL UNCALIBRATED (default) */
    /* RF   Hip ch 6 */ {  340, 2.05f, -1,  -25.0f,  25.0f, true  },  /* repaired motor (was 345) */
    /* RF Femur ch 7 */ {  295, 2.05f, -1,  -45.0f,  60.0f, true  },
    /* RF Tibia ch 8 */ {  250, 2.05f, +1,      0.0f, 117.0f, true  },
    /* LF   Hip ch 9 */ {  346, 2.05f, +1,  -25.0f,  25.0f, true  },  /* new motor (was 331) */
    /* LF Femur ch10 */ {  345, 2.05f, +1,  -45.0f,  60.0f, true  },  /* new motor (was 330) */
    /* LF Tibia ch11 */ {  495, 2.05f, -1,      0.0f, 117.0f, true  },
};

/* Rear femur shift toward the tail, in servo ticks. It is added on top of the
 * calibration for BOTH rear femur servos (RB ch 1 and LB ch 4) in every pose,
 * sit, lie, alert and every walking step. The sign is handled automatically
 * from each servo's direction, so a positive number always means toward the
 * tail. 30 ticks is about 14.6 degrees of femur angle. Set 0 to turn it off.
 * If the legs move toward the HEAD instead, use a negative number.
 * The raw tick commands in 01_Calibration are not affected. */
#define REAR_FEMUR_TAIL_SHIFT_TICKS 30

/* Front left tibia (RF is not touched, LF tibia is ch 11) shifted AWAY from the
 * face, in servo ticks. It is added in every pose and every walking step,
 * sit, stand, lie, alert, trot and crawl. The sign is handled automatically
 * from the servo direction, so a positive number always swings the foot toward
 * the tail (away from the face) by making that knee a little straighter.
 * 10 ticks is about 4.9 degrees. Set 0 to turn it off.
 * If the foot moves toward the FACE instead, use a negative number.
 * The raw tick commands in 01_Calibration are not affected. */
#define LF_TIBIA_AWAY_SHIFT_TICKS  10

/* ===================================================================
 *  SECTION 7: LEG DIMENSIONS (centimetres)
 *  MEASURE THIS on your physical robot.
 * =================================================================== */

/* Distance from hip pivot to shoulder pivot (cm) */
#define HIP_OFFSET_CM              3.0f

/* Upper leg length, shoulder pivot to knee pivot (cm) */
#define FEMUR_LENGTH_CM            11.0f

/* Lower leg length, knee pivot to foot contact point (cm) */
#define TIBIA_LENGTH_CM            14.0f

/* ===================================================================
 *  SECTION 8: BODY DIMENSIONS (centimetres)
 *  MEASURE THIS: centre to centre distances between hip joints.
 * =================================================================== */

/* Front hips to back hips (cm) */
#define BODY_LENGTH_CM             19.0f

/* Left hips to right hips (cm) */
#define BODY_WIDTH_CM              7.9f

/* ===================================================================
 *  SECTION 9: STANDING AND POSE PARAMETERS
 *  All foot positions are in the leg local coordinate frame (cm).
 * =================================================================== */

/* Standing height. Lower factor = lower centre of gravity. It was 0.84
 * (21.0 cm). Now 0.80 (20.0 cm). Every pose and gait is built from this
 * number, so the whole dog sits 1 cm lower. Lower it in 0.01 steps, run
 * "check" each time, and do not go below about 0.74. */
#define STAND_HEIGHT_CM            ((FEMUR_LENGTH_CM + TIBIA_LENGTH_CM) * 0.80f)
#define STAND_X_OFFSET_CM          0.0f
#define STAND_Y_OFFSET_CM          (HIP_OFFSET_CM + 1.0f)

/* Fore/aft position of the REAR feet while standing (cm). Positive is toward
 * the head, negative is toward the tail. 0.0 keeps the old behaviour.
 * Try minus 1.0 or minus 2.0 if you want the rear legs reaching a bit further back
 * (wider support area, harder to tip backward). Run "check" after changing. */
#define STAND_REAR_X_OFFSET_CM     0.0f

/* Sit pose. The front legs stand a little taller than in stand so the chest
 * lifts and the dog looks like it is sitting up. SIT_FRONT_RAISE_CM is how
 * much taller (cm). Set 0 for the old look. Keep it under 3.0 (leg reach). */
#define SIT_FRONT_RAISE_CM         2.0f
#define SIT_FRONT_HEIGHT_CM        (STAND_HEIGHT_CM + SIT_FRONT_RAISE_CM)
/* Rear foot height 15.0 cm (stand is 21.0), feet tucked 2 cm toward the head.
 * Joint check: femur 54 deg (limit 60), tibia 105 deg (limit 117). The old
 * values (0.87 and x of minus 3) only dropped the rear by 2.7 cm, so the dog stayed tall.
 * Go lower by reducing 0.715 in 0.02 steps, run "check" after each change. */
#define SIT_REAR_HEIGHT_CM         15.0f
#define SIT_REAR_X_OFFSET_CM       (2.0f)

/* Lie pose: all four legs folded like the sit rear legs (15.0 cm, feet 2 cm
 * toward the head). Joint check: femur 54 deg (limit 60), tibia 105 deg (limit 117). */
#define LIE_HEIGHT_CM              15.0f
#define LIE_X_OFFSET_CM            2.0f

/* Alert growl stance (head up, chest low, rear high). Used by the alert
 * command and by the guard lean. The front legs are bent and lowered, the rear
 * legs are straightened a little above stand height. The body tips forward
 * about 17 degrees. Joint check: front femur 49 deg (limit 60), front tibia
 * 96 deg (limit 117), rear femur 31 deg, rear tibia 56 deg.
 * More growl: lower ALERT_FRONT_HEIGHT_CM in 0.5 cm steps (not below 15.5).
 * Less growl: raise it toward 21.0, or lower ALERT_REAR_HEIGHT_CM. */
#define ALERT_FRONT_HEIGHT_CM      15.5f
#define ALERT_FRONT_X_OFFSET_CM    2.0f
#define ALERT_REAR_HEIGHT_CM       21.0f
#define ALERT_REAR_X_OFFSET_CM     0.0f
#define ALERT_HEIGHT_CM            ALERT_FRONT_HEIGHT_CM

/* Lean forward uses the same growl stance as alert */
#define LEAN_FRONT_HEIGHT_CM       ALERT_FRONT_HEIGHT_CM
#define LEAN_REAR_HEIGHT_CM        ALERT_REAR_HEIGHT_CM

/* ===================================================================
 *  SECTION 10: MOTION ENGINE
 * =================================================================== */

#define MOTION_TICK_MS             20
#define MAX_STEP_DEG_PER_TICK      2.5f
#define MAX_JUMP_DEG_PER_TICK      6.0f
/* Pose to pose transitions move ALL joints together and arrive at the same
 * moment (straight line in joint space), at this speed. 1.2 deg per 20 ms tick
 * is 60 deg per second. Lower it if feet still slip, raise it for faster moves.
 * Walking is unaffected and still uses MAX_STEP_DEG_PER_TICK. */
#define POSE_MAX_STEP_DEG_PER_TICK 1.2f

/* STAND (rising against gravity) uses its own, much slower speed.
 * 0.4 deg per 20 ms tick is 20 deg per second. Raise it a little at a time
 * (0.5, 0.6 ...) once the dog rises smoothly without falling. */
#define POSE_RISE_STEP_DEG_PER_TICK 0.4f

/* Speed ramps up gently over this time at the start of every pose move and
 * slows down again near the end, so there is no sudden jerk. */
#define POSE_RAMP_MS               800

/* Staged stand: when the dog rises from SIT, LIE or power up, the REAR legs
 * rise first, the dog pauses, and then the FRONT legs rise. Set to false to
 * rise with all four legs together (still slow and eased). */
#define STAND_STAGED_RISE          true
#define POSE_STAGE_PAUSE_MS        500

/* Two step moves between poses (a short pause between the two steps):
 *   SIT    : the REAR legs fold first, then the FRONT legs stand up a bit.
 *   STAND from SIT : the FRONT legs go first, then the REAR legs lift.
 *            (STAND from LIE or power up still lifts the rear legs first.)
 *   ALERT  : the FRONT legs bend first, then the REAR legs extend.
 * Set a flag to false to move all four legs together for that pose.
 * STAND_STAGED_RISE above must be true for the stand from sit order. */
#define SIT_STAGED                 true
#define ALERT_STAGED               true
#define POSE_TIMEOUT_MS            8000
#define POSE_THRESHOLD_DEG         0.5f
#define STAGGER_DELAY_MS           300

/* ===================================================================
 *  SECTION 11: GAIT PARAMETERS
 * =================================================================== */

/* Trot gait parameters */
#define TROT_STEP_LENGTH_CM        4.0f
#define TROT_STEP_HEIGHT_CM        2.5f   /* was 3.0, lowered because the body is lower now */
/* Time for one full trot cycle. At 600 ms the leg joints had to swing at up to
 * 215 degrees per second, more than these servos can follow with the dog's
 * weight on them, so the feet never reached their planned spots. At 1200 ms
 * the fastest joint needs about 105 degrees per second. Go lower in steps of
 * 100 only if the dog tracks well (feet land where planned, no stumbling). */
#define TROT_CYCLE_TIME_MS         1200
#define TROT_MAX_CYCLES            200
#define TROT_BODY_SWAY_CM          0.5f

/* Crawl gait parameters (one leg at a time, statically stable) */
#define CRAWL_STEP_LENGTH_CM       3.0f
#define CRAWL_STEP_HEIGHT_CM       2.0f   /* was 3.0, lowered because the body is lower now */
#define CRAWL_CYCLE_TIME_MS        4000   /* slow enough for servo speed limit */
#define GAIT_RAMP_MS               1000   /* ease from stand into the gait */
#define CRAWL_MAX_CYCLES           100
#define CRAWL_BODY_SHIFT_X_CM      1.5f
#define CRAWL_BODY_SHIFT_Y_CM      2.0f
#define CRAWL_STABILITY_MARGIN_CM  0.8f
#define CRAWL_STABILITY_TIMEOUT_MS 800

/* Turn parameters */
#define TURN_ANGLE_PER_STEP_DEG    10.0f

/* Trot left and right turn the dog on the spot using the HIP servos. The feet
 * stay close to where they are and each foot swings sideways. Front and rear
 * feet swing opposite ways, so the body rotates. TURN_HIP_STROKE_CM is how far
 * each foot swings sideways from the middle (cm). Bigger turns faster but
 * slips more. 1.5 cm is about 4 degrees of hip angle. Keep it under 3.0.
 * If "left" turns the dog RIGHT, change TURN_HIP_DIRECTION to negative 1. */
#define TURN_HIP_STROKE_CM         1.5f
#define TURN_HIP_DIRECTION         1

/* Walking safety limits */
#define WALK_MAX_DURATION_MS       60000

/* ===================================================================
 *  SECTION 12: SAFETY TIMERS
 * =================================================================== */

#define IDLE_TIMEOUT_MS            120000  /* 120 seconds */
#define MAX_POWERED_TIME_MS        600000  /* 10 minutes */
#define COOLDOWN_TIME_MS           180000  /* 3 minutes */
#define PCA_HEARTBEAT_MS           500
#define PCA_MAX_MISSES             3
#define LOOP_WDT_TIMEOUT_SEC       5

/* ===================================================================
 *  SECTION 13: BATTERY MONITOR (optional)
 * =================================================================== */

#define BATTERY_DIVIDER_RATIO      3.2f
#define ADC_REF_VOLTAGE            3.3f
#define ADC_MAX_VALUE              4095

#define BATTERY_START_VOLTAGE      7.6f
#define BATTERY_WARN_VOLTAGE       7.4f
#define BATTERY_CUT_VOLTAGE        7.0f

#define BATTERY_MIN_PLAUSIBLE      3.0f
#define BATTERY_MAX_PLAUSIBLE      10.0f

#define BATTERY_ADC_SAMPLES        16
#define BATTERY_LOW_COUNT          10

/* ===================================================================
 *  SECTION 14: TILT SENSOR (optional MPU6050)
 * =================================================================== */

#define MPU6050_ADDR               0x68
#define TILT_THRESHOLD_DEG         40.0f
#define TILT_DURATION_MS           300

/* ===================================================================
 *  SECTION 15: ULTRASONIC SENSOR
 * =================================================================== */

#define ULTRA_READ_INTERVAL_MS     100
#define ULTRA_MEDIAN_SAMPLES       3       /* fewer samples: each read blocks the loop */
#define ULTRA_MAX_RANGE_CM         400.0f
#define ULTRA_MIN_RANGE_CM         2.0f
#define ULTRA_TIMEOUT_US           14000   /* about 240 cm round trip, covers the 200 cm guard range */

/* ===================================================================
 *  SECTION 16: GUARD BEHAVIOUR
 * =================================================================== */

#define GUARD_DETECT_MIN_CM        40.0f
#define GUARD_DETECT_MAX_CM        200.0f
#define GUARD_DETECT_STABLE_MS     1000

/* The dog stops and takes the photo when the person is closer than
 * APPROACH_MIN. Pick a distance where the camera sees the whole face and
 * body (try 120 cm, then adjust after a test photo). */
#define GUARD_APPROACH_MIN_CM      120.0f
#define GUARD_APPROACH_MAX_CM      150.0f

/* Start the guard routine by itself after power on (no laptop needed).
 * The kill button stops everything during the countdown. */
/* After you press Friend the dog sits this long before guarding again,
 * so it does not instantly challenge the same person standing in front of it. */
#define GUARD_FRIEND_SIT_MS        20000

#define GUARD_AUTO_START           true
#define GUARD_AUTO_START_DELAY_MS  10000

#define SOUND_GROWL                1
#define SOUND_BARK                 2
#define SOUND_HAPPY                3
#define SOUND_NEUTRAL              4

#define DFPLAYER_VOLUME            15
#define SOUND_COOLDOWN_MS          3000

#define GUARD_ANSWER_TIMEOUT_MS    60000
#define GUARD_FOE_PHOTO_INTERVAL   10000
#define GUARD_FOE_MAX_PHOTOS       6
#define GUARD_FOE_MAX_BARKS        10

#define CAM_PING_INTERVAL_MS       5000
#define CAM_PHOTO_TIMEOUT_MS       5000

/* ===================================================================
 *  SECTION 17: SERIAL COMMUNICATION
 * =================================================================== */

#define SERIAL_BAUD                115200
#define CAM_LINK_BAUD              115200
#define DFPLAYER_BAUD              9600
#define SERIAL_BUF_SIZE            64

/* ===================================================================
 *  SECTION 18: RELAY TIMING
 * =================================================================== */

#define RELAY_SETTLE_MS            500

/* ===================================================================
 *  SECTION 19: LEG GEOMETRY
 * =================================================================== */

/* The arrays below are indexed by physical leg number (0 to 3, which is
 * the servo channel group: 0 = channels 0 to 2, and so on). The head of
 * the dog is the end where the knees point away from, so physical leg 0
 * is the Right Back, 1 the Left Back, 2 the Right Front, 3 the Left Front. */
static const int8_t LEG_SIDE_SIGN[NUM_LEGS] = {
     1,    /* phys 0 = RB: right side */
    -1,    /* phys 1 = LB: left side */
     1,    /* phys 2 = RF: right side */
    -1     /* phys 3 = LF: left side */
};

static const float LEG_X_OFFSET[NUM_LEGS] = {
    -(BODY_LENGTH_CM / 2.0f),   /* phys 0 = RB: back */
    -(BODY_LENGTH_CM / 2.0f),   /* phys 1 = LB: back */
     (BODY_LENGTH_CM / 2.0f),   /* phys 2 = RF: front */
     (BODY_LENGTH_CM / 2.0f)    /* phys 3 = LF: front */
};

static const float LEG_Y_OFFSET[NUM_LEGS] = {
     (BODY_WIDTH_CM / 2.0f),    /* phys 0 = RB: right */
    -(BODY_WIDTH_CM / 2.0f),    /* phys 1 = LB: left */
     (BODY_WIDTH_CM / 2.0f),    /* phys 2 = RF: right */
    -(BODY_WIDTH_CM / 2.0f)     /* phys 3 = LF: left */
};

static const int8_t LEG_FB_SIGN[NUM_LEGS] = {
    -1,    /* phys 0 = RB: back */
    -1,    /* phys 1 = LB: back */
     1,    /* phys 2 = RF: front */
     1     /* phys 3 = LF: front */
};

/* ===================================================================
 *  SECTION 20: SELF TEST
 * =================================================================== */

#define IK_FK_TEST_POINTS          1000
#define IK_FK_TOLERANCE_CM         0.1f

/* ===================================================================
 *  SECTION 21: NAMES (for serial messages)
 * =================================================================== */

static const char* const LEG_NAME[NUM_LEGS]         = { "RB", "LB", "RF", "LF" };

/* Height trim for each leg in centimetres, indexed by physical leg:
 *   index 0 = RB (channels 0 to 2)    index 1 = LB (channels 3 to 5)
 *   index 2 = RF (channels 6 to 8)    index 3 = LF (channels 9 to 11)
 * Positive makes that leg longer (foot goes lower, use it for a leg that
 * does not reach the ground). Negative makes it shorter (use it for a leg
 * that is too long and lifts the body). Change in steps of 0.5. */
static const float LEG_Z_TRIM_CM[NUM_LEGS] = { 0.0f, 0.0f, 0.0f, 0.0f };

/* Hip (sideways) trim for each leg in degrees, same leg order as above:
 *   index 0 = RB    index 1 = LB    index 2 = RF    index 3 = LF
 * Added to the hip angle in every pose and gait step. In the leg maths a
 * NEGATIVE value swings the foot OUTWARD (away from the body centre line)
 * and a POSITIVE value swings it INWARD. Change in steps of 1.0 degree
 * (about 2 servo ticks).
 * Leg still leans inward when standing? Make the value more negative.
 * Leg now leans too far outward? Move it back toward 0.
 * If a leg moves the OPPOSITE way to what is described here, that
 * servo's direction (+1 or negative 1) in SERVO_CAL is the wrong sign,
 * so flip the sign of its trim as well (or fix the direction).
 * Current values: both rear legs and the left front leg splayed slightly
 * outward. Max allowed is the hip limit in SERVO_CAL (25 degrees). */
static const float LEG_HIP_TRIM_DEG[NUM_LEGS] = { -2.0f, -3.0f, 0.0f, -2.0f };
static const char* const JOINT_NAME[JOINTS_PER_LEG] = { "Hip", "Femur", "Tibia" };

/* ===================================================================
 *  SECTION 22: CONFIGURATION SANITY CHECK
 *  Validates all config settings and prints warnings for invalid values.
 * =================================================================== */

static inline bool configCheckSanity() {
    bool ok = true;
#if defined(Serial) || defined(ARDUINO)
    if (SERVO_TICK_MIN >= SERVO_TICK_MAX) {
        Serial.println("Config error: SERVO_TICK_MIN must be less than SERVO_TICK_MAX");
        ok = false;
    }
    if (FEMUR_LENGTH_CM <= 0.0f || TIBIA_LENGTH_CM <= 0.0f || HIP_OFFSET_CM <= 0.0f) {
        Serial.println("Config error: leg dimensions must be positive");
        ok = false;
    }
    if (BODY_LENGTH_CM <= 0.0f || BODY_WIDTH_CM <= 0.0f) {
        Serial.println("Config error: body dimensions must be positive");
        ok = false;
    }
    if (STAND_HEIGHT_CM <= 0.0f || STAND_HEIGHT_CM >= (FEMUR_LENGTH_CM + TIBIA_LENGTH_CM)) {
        Serial.println("Config error: STAND_HEIGHT_CM out of valid geometric range");
        ok = false;
    }
    if (BATTERY_START_VOLTAGE <= BATTERY_WARN_VOLTAGE || BATTERY_WARN_VOLTAGE <= BATTERY_CUT_VOLTAGE) {
        Serial.println("Config error: battery voltage thresholds misordered");
        ok = false;
    }
    if (GUARD_APPROACH_MIN_CM >= GUARD_APPROACH_MAX_CM) {
        Serial.println("Config error: GUARD_APPROACH_MIN_CM must be less than GUARD_APPROACH_MAX_CM");
        ok = false;
    }
    if (DFPLAYER_VOLUME > 30) {
        Serial.println("Config error: DFPLAYER_VOLUME must be 0 to 30");
        ok = false;
    }
    if (WD_BENCH_TEST_ONLY) {
        Serial.println("Config note: WD_BENCH_TEST_ONLY is active (air testing only)");
    }
    if (!LEGS_MEASURED) {
        Serial.println("Config note: LEGS_MEASURED is false (unmeasured defaults active)");
    }
    if (!ENABLE_TROT_GAIT) {
        Serial.println("Config note: Trot gait disabled (requires tilt sensor before use)");
    }
#endif
    return ok;
}