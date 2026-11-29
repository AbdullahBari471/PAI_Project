#pragma once
/*
 * WatchDogMotion.h
 * ================
 *
 * Motion engine for the WatchDog robot dog.
 * Runs on a 20 ms tick. Never blocks. Never calls delay outside setup.
 *
 * This file provides:
 *   1. Inverse kinematics (IK) and forward kinematics (FK).
 *   2. Tick based motion interpolator (smooth, speed limited).
 *   3. Pose definitions (stand, sit, lie, alert crouch).
 *   4. Trot gait (diagonal pairs, default gait when enabled).
 *   5. Crawl gait (one leg at a time, statically stable).
 *   6. IK and FK self test (1000 random points).
 *   7. Pose reachability check.
 *
 * Include order:
 *   WatchDogConfig.h
 *   WatchDogSafety.h
 *   WatchDogMotion.h
 *
 * Tested against ESP32 Arduino Core 2.0.x and 3.x.
 */

#ifndef WATCHDOG_MOTION_H
#define WATCHDOG_MOTION_H

#if __has_include(<Arduino.h>)
  #include <Arduino.h>
#endif
#include <math.h>
#include "WatchDogConfig.h"
#include "WatchDogSafety.h"

#ifndef M_PI
  #define M_PI 3.14159265358979323846f
#endif
#define DEG2RAD  0.017453293f
#define RAD2DEG  57.29577951f

/* ===================================================================
 *  SUPPORT TRIANGLE GEOMETRY
 *  Checks if a point (px, py) is inside triangle (ax,ay), (bx,by), (cx,cy)
 *  with a minimum clearance margin.
 * =================================================================== */

static bool checkSupportTriangle(float px, float py,
                                 float ax, float ay,
                                 float bx, float by,
                                 float cx, float cy,
                                 float margin)
{
    /* Ensure counter clockwise vertex order */
    float cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    if (cross < 0.0f) {
        float tx = bx; float ty = by;
        bx = cx; by = cy;
        cx = tx; cy = ty;
    }

    /* Edge AB */
    float dxAB = bx - ax;
    float dyAB = by - ay;
    float lenAB = sqrtf(dxAB * dxAB + dyAB * dyAB);
    if (lenAB < 0.001f) return false;
    float distAB = (dxAB * (py - ay) - dyAB * (px - ax)) / lenAB;
    if (distAB < margin) return false;

    /* Edge BC */
    float dxBC = cx - bx;
    float dyBC = cy - by;
    float lenBC = sqrtf(dxBC * dxBC + dyBC * dyBC);
    if (lenBC < 0.001f) return false;
    float distBC = (dxBC * (py - by) - dyBC * (px - bx)) / lenBC;
    if (distBC < margin) return false;

    /* Edge CA */
    float dxCA = ax - cx;
    float dyCA = ay - cy;
    float lenCA = sqrtf(dxCA * dxCA + dyCA * dyCA);
    if (lenCA < 0.001f) return false;
    float distCA = (dxCA * (py - cy) - dyCA * (px - cx)) / lenCA;
    if (distCA < margin) return false;

    return true;
}

/* ===================================================================
 *  INVERSE KINEMATICS
 * =================================================================== */

static bool motionIK(float x, float y, float z,
                     float &hipDeg, float &femurDeg, float &kneeDeg,
                     const char* &errMsg)
{
    float L_h = HIP_OFFSET_CM;
    float L_f = FEMUR_LENGTH_CM;
    float L_t = TIBIA_LENGTH_CM;

    x = X_AXIS_SIGN * x;   /* knees point toward the tail */

    float dyz2 = y * y + z * z;
    float dyz  = sqrtf(dyz2);

    if (dyz < 0.01f) {
        errMsg = "foot is on the hip axis";
        return false;
    }
    if (dyz2 <= L_h * L_h) {
        errMsg = "foot is inside hip offset";
        return false;
    }

    float D = sqrtf(dyz2 - L_h * L_h);
    float hipRad = atan2f(z, y) - atan2f(D, L_h);
    hipDeg = hipRad * RAD2DEG;

    float d = sqrtf(x * x + D * D);

    if (d > (L_f + L_t - 0.01f)) {
        errMsg = "foot is out of reach";
        return false;
    }
    if (d < fabsf(L_f - L_t) + 0.01f) {
        errMsg = "foot is inside minimum reach";
        return false;
    }

    float cosKnee = (d * d - L_f * L_f - L_t * L_t) / (2.0f * L_f * L_t);
    if (cosKnee < -1.0f) cosKnee = -1.0f;
    if (cosKnee >  1.0f) cosKnee =  1.0f;
    float kneeRad = acosf(cosKnee);
    kneeDeg = kneeRad * RAD2DEG;

    float alpha = atan2f(x, D);
    float beta  = atan2f(L_t * sinf(kneeRad), L_f + L_t * cosf(kneeRad));
    float femurRad = alpha + beta;
    femurDeg = femurRad * RAD2DEG;

    if (isnan(hipDeg) || isnan(femurDeg) || isnan(kneeDeg)) {
        errMsg = "IK produced NaN";
        return false;
    }
    if (isinf(hipDeg) || isinf(femurDeg) || isinf(kneeDeg)) {
        errMsg = "IK produced infinity";
        return false;
    }

    errMsg = "";
    return true;
}

/* IK for a specific leg: same as motionIK plus the per leg hip trim from
 * WatchDogConfig.h (LEG_HIP_TRIM_DEG). Use this for everything that drives
 * the real servos. */
static bool motionIKLeg(int leg, float x, float y, float z,
                        float &hipDeg, float &femurDeg, float &kneeDeg,
                        const char* &errMsg)
{
    if (!motionIK(x, y, z, hipDeg, femurDeg, kneeDeg, errMsg)) return false;
    if (leg >= 0 && leg < NUM_LEGS) hipDeg += LEG_HIP_TRIM_DEG[leg];
    return true;
}

/* ===================================================================
 *  FORWARD KINEMATICS
 * =================================================================== */

static void motionFK(float hipDeg, float femurDeg, float kneeDeg,
                     float &x, float &y, float &z)
{
    float L_h = HIP_OFFSET_CM;
    float L_f = FEMUR_LENGTH_CM;
    float L_t = TIBIA_LENGTH_CM;

    float hr = hipDeg   * DEG2RAD;
    float fr = femurDeg * DEG2RAD;
    float kr = kneeDeg  * DEG2RAD;

    float fx_plane = L_f * sinf(fr) + L_t * sinf(fr - kr);
    float fd_plane = L_f * cosf(fr) + L_t * cosf(fr - kr);

    x = X_AXIS_SIGN * fx_plane;
    y = L_h * cosf(hr) - fd_plane * sinf(hr);
    z = L_h * sinf(hr) + fd_plane * cosf(hr);
}

/* ===================================================================
 *  IK AND FK SELF TEST
 * =================================================================== */

static int motionSelfTest() {
    Serial.println("Running IK and FK self test (1000 points)...");
    int failures = 0;
    uint32_t seed = (uint32_t)micros();

    for (int i = 0; i < IK_FK_TEST_POINTS; i++) {
        seed = seed * 1664525u + 1013904223u;
        float h = -25.0f + (float)(seed % 5000) / 100.0f;
        seed = seed * 1664525u + 1013904223u;
        float f = -30.0f + (float)(seed % 9000) / 100.0f;
        seed = seed * 1664525u + 1013904223u;
        float k =  10.0f + (float)(seed % 11000) / 100.0f;

        float px, py, pz;
        motionFK(h, f, k, px, py, pz);

        float h2, f2, k2;
        const char* err;
        if (!motionIK(px, py, pz, h2, f2, k2, err)) {
            failures++;
            continue;
        }

        float qx, qy, qz;
        motionFK(h2, f2, k2, qx, qy, qz);

        float dx = qx - px;
        float dy = qy - py;
        float dz = qz - pz;
        float dist = sqrtf(dx * dx + dy * dy + dz * dz);
        if (dist > IK_FK_TOLERANCE_CM) {
            failures++;
        }
    }

    if (failures == 0) {
        Serial.println("Self test PASSED. All 1000 points within 0.1 cm.");
    } else {
        Serial.print("Self test: ");
        Serial.print(failures);
        Serial.println(" failures out of 1000.");
    }
    return failures;
}

/* ===================================================================
 *  MOTION ENGINE STATE
 * =================================================================== */

enum MotionMode {
    MM_IDLE,           /* Servos off, no motion */
    MM_HOLDING,        /* Servos powered, holding a pose */
    MM_TRANSITIONING,  /* Moving between poses */
    MM_WALKING,        /* Running a gait */
    MM_SOFT_STOPPING   /* Lowering to lie pose for a soft fault */
};

enum PoseType {
    POSE_NONE,
    POSE_STAND,
    POSE_SIT,
    POSE_LIE,
    POSE_ALERT,
    POSE_CUSTOM,
    POSE_LEAN          /* growl stance, leaning forward */
};

enum GaitType {
    GAIT_NONE,
    GAIT_TROT,
    GAIT_CRAWL
};

enum WalkDir {
    WALK_FORWARD,
    WALK_BACKWARD,
    WALK_LEFT,
    WALK_RIGHT,
    WALK_TURN_LEFT,
    WALK_TURN_RIGHT
};

static struct MotionState {
    MotionMode mode;
    PoseType   currentPose;
    PoseType   targetPose;
    GaitType   gaitType;
    WalkDir    walkDir;

    float    currentDeg[NUM_SERVOS];
    float    targetDeg[NUM_SERVOS];
    bool     servoOn[NUM_SERVOS];

    float    footX[NUM_LEGS];
    float    footY[NUM_LEGS];
    float    footZ[NUM_LEGS];

    uint32_t gaitStartMs;
    uint32_t gaitCycleStartMs;
    int      gaitCycleCount;
    int      gaitMaxCycles;
    float    gaitPhase;

    uint32_t transStartMs;
    uint32_t lastTickMs;

    int      staggerLeg;
    uint32_t staggerMs;
    bool     staggerDone;

    /* Consecutive refusal counter for joint limit clamping */
    int      consecutiveRefusals;

    /* Crawl stability check tracking */
    uint32_t crawlFailStartMs;
    float    crawlShiftFactor;

    /* Staged pose transitions (rear legs first, then front legs) */
    bool     legMove[NUM_LEGS];   /* legs allowed to move right now */
    int      stage;
    int      stageCount;
    uint32_t stageStartMs;        /* start of current stage, for speed ramp */
    uint32_t stagePauseUntilMs;   /* settle pause between stages */
    float    stepLimit;           /* deg per tick for the current transition */
} mst;

/* ===================================================================
 *  POSE TARGET GENERATOR
 * =================================================================== */

static void motionGetPoseTargets(PoseType pose, float fx[NUM_LEGS],
                                 float fy[NUM_LEGS], float fz[NUM_LEGS])
{
    for (int i = 0; i < NUM_LEGS; i++) {
        fx[i] = STAND_X_OFFSET_CM;
        fy[i] = STAND_Y_OFFSET_CM;
        fz[i] = STAND_HEIGHT_CM;
    }

    switch (pose) {
        case POSE_STAND:
            fx[LEG_LB] = STAND_REAR_X_OFFSET_CM;
            fx[LEG_RB] = STAND_REAR_X_OFFSET_CM;
            break;

        case POSE_SIT:
            fx[LEG_LF] = STAND_X_OFFSET_CM;
            fy[LEG_LF] = STAND_Y_OFFSET_CM;
            fz[LEG_LF] = SIT_FRONT_HEIGHT_CM;

            fx[LEG_RF] = STAND_X_OFFSET_CM;
            fy[LEG_RF] = STAND_Y_OFFSET_CM;
            fz[LEG_RF] = SIT_FRONT_HEIGHT_CM;

            fx[LEG_LB] = SIT_REAR_X_OFFSET_CM;
            fy[LEG_LB] = STAND_Y_OFFSET_CM;
            fz[LEG_LB] = SIT_REAR_HEIGHT_CM;

            fx[LEG_RB] = SIT_REAR_X_OFFSET_CM;
            fy[LEG_RB] = STAND_Y_OFFSET_CM;
            fz[LEG_RB] = SIT_REAR_HEIGHT_CM;
            break;

        case POSE_LIE:
            for (int i = 0; i < NUM_LEGS; i++) {
                fx[i] = LIE_X_OFFSET_CM;
                fy[i] = STAND_Y_OFFSET_CM;
                fz[i] = LIE_HEIGHT_CM;
            }
            break;

        case POSE_ALERT:
        case POSE_LEAN:
            /* Growl stance: front legs bent and low, rear legs higher */
            fx[LEG_LF] = ALERT_FRONT_X_OFFSET_CM;
            fz[LEG_LF] = ALERT_FRONT_HEIGHT_CM;
            fx[LEG_RF] = ALERT_FRONT_X_OFFSET_CM;
            fz[LEG_RF] = ALERT_FRONT_HEIGHT_CM;
            fx[LEG_LB] = ALERT_REAR_X_OFFSET_CM;
            fz[LEG_LB] = ALERT_REAR_HEIGHT_CM;
            fx[LEG_RB] = ALERT_REAR_X_OFFSET_CM;
            fz[LEG_RB] = ALERT_REAR_HEIGHT_CM;
            break;

        default:
            break;
    }
}

/* ===================================================================
 *  POSE REACHABILITY CHECK
 * =================================================================== */

static bool motionCheckPoseReachable(PoseType pose, bool verbose) {
    float fx[NUM_LEGS], fy[NUM_LEGS], fz[NUM_LEGS];
    motionGetPoseTargets(pose, fx, fy, fz);

    const char* poseNames[] = { "none", "stand", "sit", "lie", "alert", "custom", "lean" };
    const char* pname = (pose <= POSE_LEAN) ? poseNames[pose] : "unknown";

    bool ok = true;
    for (int leg = 0; leg < NUM_LEGS; leg++) {
        float h, f, k;
        const char* err;
        if (!motionIKLeg(leg, fx[leg], fy[leg], fz[leg] + LEG_Z_TRIM_CM[leg], h, f, k, err)) {
            if (verbose) {
                Serial.print("  ");
                Serial.print(pname);
                Serial.print(" FAIL on ");
                Serial.print(LEG_NAME[leg]);
                Serial.print(": ");
                Serial.println(err);
            }
            ok = false;
            continue;
        }

        int idx = leg * JOINTS_PER_LEG;
        if (h < SERVO_CAL[idx + JOINT_HIP].minAngleDeg ||
            h > SERVO_CAL[idx + JOINT_HIP].maxAngleDeg) {
            ok = false;
        }
        if (f < SERVO_CAL[idx + JOINT_FEMUR].minAngleDeg ||
            f > SERVO_CAL[idx + JOINT_FEMUR].maxAngleDeg) {
            ok = false;
        }
        if (k < SERVO_CAL[idx + JOINT_TIBIA].minAngleDeg ||
            k > SERVO_CAL[idx + JOINT_TIBIA].maxAngleDeg) {
            ok = false;
        }

        uint16_t tick;
        if (!safetyAngleToTick(idx + JOINT_HIP, h, tick) ||
            !safetyAngleToTick(idx + JOINT_FEMUR, f, tick) ||
            !safetyAngleToTick(idx + JOINT_TIBIA, k, tick)) {
            ok = false;
        }
    }
    return ok;
}

static bool motionCheckAllPoses() {
    Serial.println("Checking pose reachability...");
    bool allOk = true;
    PoseType poses[] = { POSE_STAND, POSE_SIT, POSE_LIE, POSE_ALERT, POSE_LEAN };
    const char* names[] = { "stand", "sit", "lie", "alert", "lean" };
    for (int i = 0; i < 5; i++) {
        bool ok = motionCheckPoseReachable(poses[i], true);
        Serial.print("  ");
        Serial.print(names[i]);
        Serial.println(ok ? ": OK" : ": FAIL");
        if (!ok) allOk = false;
    }
    return allOk;
}

/* ===================================================================
 *  MOTION ENGINE INIT
 * =================================================================== */

static void motionInit() {
    mst.mode = MM_IDLE;
    mst.currentPose = POSE_NONE;
    mst.targetPose = POSE_NONE;
    mst.gaitType = GAIT_NONE;
    mst.lastTickMs = millis();
    mst.staggerDone = false;
    mst.staggerLeg = 0;
    mst.gaitCycleCount = 0;
    mst.consecutiveRefusals = 0;
    mst.crawlFailStartMs = 0;
    mst.crawlShiftFactor = 1.0f;
    mst.stage = 0;
    mst.stageCount = 1;
    mst.stageStartMs = millis();
    mst.stagePauseUntilMs = 0;
    mst.stepLimit = POSE_MAX_STEP_DEG_PER_TICK;
    for (int i = 0; i < NUM_LEGS; i++) mst.legMove[i] = true;

    for (int i = 0; i < NUM_SERVOS; i++) {
        mst.currentDeg[i] = 0.0f;
        mst.targetDeg[i] = 0.0f;
        mst.servoOn[i] = false;
    }
    for (int i = 0; i < NUM_LEGS; i++) {
        mst.footX[i] = STAND_X_OFFSET_CM;
        mst.footY[i] = STAND_Y_OFFSET_CM;
        mst.footZ[i] = STAND_HEIGHT_CM;
    }
}

/* ===================================================================
 *  CONVERT FOOT TARGETS TO JOINT ANGLES
 *  Refuses target if limits exceeded instead of hiding errors.
 * =================================================================== */

static bool motionFeetToAngles() {
    float candDeg[NUM_SERVOS];
    bool valid = true;

    for (int leg = 0; leg < NUM_LEGS; leg++) {
        float h, f, k;
        const char* err;
        if (!motionIKLeg(leg, mst.footX[leg], mst.footY[leg], mst.footZ[leg] + LEG_Z_TRIM_CM[leg], h, f, k, err)) {
            Serial.print("IK fail ");
            Serial.print(LEG_NAME[leg]);
            Serial.print(": ");
            Serial.println(err);
            valid = false;
            break;
        }

        int idx = leg * JOINTS_PER_LEG;

        /* Check limits without silent clamping */
        if (h < SERVO_CAL[idx + JOINT_HIP].minAngleDeg || h > SERVO_CAL[idx + JOINT_HIP].maxAngleDeg) {
            Serial.print("Limit violation on ");
            Serial.print(LEG_NAME[leg]);
            Serial.println(" Hip angle");
            valid = false;
            break;
        }
        if (f < SERVO_CAL[idx + JOINT_FEMUR].minAngleDeg || f > SERVO_CAL[idx + JOINT_FEMUR].maxAngleDeg) {
            Serial.print("Limit violation on ");
            Serial.print(LEG_NAME[leg]);
            Serial.println(" Femur angle");
            valid = false;
            break;
        }
        if (k < SERVO_CAL[idx + JOINT_TIBIA].minAngleDeg || k > SERVO_CAL[idx + JOINT_TIBIA].maxAngleDeg) {
            Serial.print("Limit violation on ");
            Serial.print(LEG_NAME[leg]);
            Serial.println(" Tibia angle");
            valid = false;
            break;
        }

        uint16_t t0, t1, t2;
        if (!safetyAngleToTick(idx + JOINT_HIP, h, t0) ||
            !safetyAngleToTick(idx + JOINT_FEMUR, f, t1) ||
            !safetyAngleToTick(idx + JOINT_TIBIA, k, t2)) {
            Serial.print("Tick violation on ");
            Serial.println(LEG_NAME[leg]);
            valid = false;
            break;
        }

        candDeg[idx + JOINT_HIP]   = h;
        candDeg[idx + JOINT_FEMUR] = f;
        candDeg[idx + JOINT_TIBIA] = k;
    }

    if (!valid) {
        mst.consecutiveRefusals++;
        Serial.print("Target refused. Consecutive refusals: ");
        Serial.println(mst.consecutiveRefusals);
        if (mst.consecutiveRefusals >= 5) {
            safetySoftFault("consecutive joint limit violations");
        }
        return false;
    }

    mst.consecutiveRefusals = 0;
    for (int i = 0; i < NUM_SERVOS; i++) {
        mst.targetDeg[i] = candDeg[i];
    }
    return true;
}

/* ===================================================================
 *  MOTION TICK: INTERPOLATE AND WRITE
 * =================================================================== */

/*
 * sync = false: every joint moves at up to MAX_STEP_DEG_PER_TICK on its own
 *               (used for gaits and holding).
 * sync = true : the joint with the longest way to go sets the speed
 *               (mst.stepLimit) and every other joint is scaled down so all
 *               moving joints arrive together. The speed ramps up smoothly
 *               at the start (POSE_RAMP_MS) and slows down near the end, so
 *               there is no sudden jerk.
 * Joints of legs with mst.legMove[leg] == false are left where they are.
 */
static bool motionInterpolateTick(bool sync = false) {
    bool allArrived = true;
    uint32_t now = millis();

    float scale = 1.0f;
    if (sync) {
        float maxDiff = 0.0f;
        for (int i = 0; i < NUM_SERVOS; i++) {
            if (!mst.servoOn[i]) continue;
            if (!mst.legMove[i / JOINTS_PER_LEG]) continue;
            float d = fabsf(mst.targetDeg[i] - mst.currentDeg[i]);
            if (d > maxDiff) maxDiff = d;
        }

        float limit = mst.stepLimit;

        /* ease in */
        uint32_t since = now - mst.stageStartMs;
        if (since < (uint32_t)POSE_RAMP_MS) {
            limit *= 0.25f + 0.75f * ((float)since / (float)POSE_RAMP_MS);
        }
        /* ease out */
        float slowLimit = maxDiff * 0.10f;
        if (slowLimit < 0.15f) slowLimit = 0.15f;
        if (limit > slowLimit) limit = slowLimit;

        if (maxDiff > limit) {
            scale = limit / maxDiff;
        }
    }

    for (int i = 0; i < NUM_SERVOS; i++) {
        if (!mst.servoOn[i]) continue;
        if (!mst.legMove[i / JOINTS_PER_LEG]) continue;

        float diff = mst.targetDeg[i] - mst.currentDeg[i];

        if (fabsf(diff) <= POSE_THRESHOLD_DEG) {
            mst.currentDeg[i] = mst.targetDeg[i];
        } else {
            allArrived = false;
            if (sync) {
                diff *= scale;
            } else {
                if (diff > MAX_STEP_DEG_PER_TICK)  diff = MAX_STEP_DEG_PER_TICK;
                if (diff < -MAX_STEP_DEG_PER_TICK) diff = -MAX_STEP_DEG_PER_TICK;
            }
            mst.currentDeg[i] += diff;
        }

        uint16_t tick;
        if (safetyAngleToTick(i, mst.currentDeg[i], tick)) {
            pcaSetPulse(SERVO_CHANNEL[i], tick);
        }
    }
    return allArrived;
}

/* ===================================================================
 *  STAGGERED POWER UP (smooth ramp, no snap)
 * =================================================================== */

static bool motionStaggerTick() {
    if (mst.staggerDone) return true;

    uint32_t now = millis();
    int leg = mst.staggerLeg;

    if (leg >= NUM_LEGS) {
        mst.staggerDone = true;
        return true;
    }

    int idx = leg * JOINTS_PER_LEG;

    /* If this leg is not yet powered, start from the lie pose angles.
     * The dog rests belly down, so the legs are physically close to lie
     * when power arrives. Starting at 0 degrees (legs straight) would
     * snap them out violently. */
    if (!mst.servoOn[idx]) {
        float lx[NUM_LEGS], ly[NUM_LEGS], lz[NUM_LEGS];
        motionGetPoseTargets(POSE_LIE, lx, ly, lz);
        float lh = 0.0f, lf = 0.0f, lk = 0.0f;
        const char* lerr;
        if (!motionIKLeg(leg, lx[leg], ly[leg], lz[leg] + LEG_Z_TRIM_CM[leg], lh, lf, lk, lerr)) {
            lh = 0.0f; lf = 0.0f; lk = 0.0f;
        }
        float startDeg[JOINTS_PER_LEG] = { lh, lf, lk };
        for (int j = 0; j < JOINTS_PER_LEG; j++) {
            int si = idx + j;
            mst.currentDeg[si] = startDeg[j];
            uint16_t tick;
            if (safetyAngleToTick(si, mst.currentDeg[si], tick)) {
                pcaSetPulse(SERVO_CHANNEL[si], tick);
            }
            mst.servoOn[si] = true;
        }
        mst.staggerMs = now;
        Serial.print("Energized ");
        Serial.println(LEG_NAME[leg]);
    }

    /* Powered legs simply HOLD their lie angles here. They are NOT moved
     * toward the target until every leg is powered, so the dog never rises
     * one leg at a time and tips over. */

    /* Advance to next leg after delay */
    if (now - mst.staggerMs >= STAGGER_DELAY_MS) {
        mst.staggerLeg++;
        mst.staggerMs = now;
        feedLoopWDT();
        if (mst.staggerLeg >= NUM_LEGS) {
            mst.staggerDone = true;
            return true;
        }
    }
    return false;
}

/* ===================================================================
 *  RELEASE ALL SERVOS
 * =================================================================== */

static void motionReleaseAll() {
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (mst.servoOn[i]) {
            pcaSetOff(SERVO_CHANNEL[i]);
            mst.servoOn[i] = false;
        }
    }
    mst.mode = MM_IDLE;
    mst.gaitType = GAIT_NONE;
    mst.currentPose = POSE_NONE;
    for (int i = 0; i < NUM_LEGS; i++) mst.legMove[i] = true;
    mst.stage = 0;
    mst.stageCount = 1;
}

/* ===================================================================
 *  SET POSE (non blocking)
 * =================================================================== */

/*
 * If power to the servos was cut since the motion engine last looked
 * (kill button, fault, disarm), its remembered positions are stale.
 * Forget them so the next pose starts cleanly from the lie pose.
 */
static uint32_t motionSeenStopCount = 0;

static void motionSyncWithSafety() {
    uint32_t c = safetyStopCount();
    if (c != motionSeenStopCount) {
        motionSeenStopCount = c;
        if (mst.mode != MM_IDLE) {
            motionReleaseAll();
        }
    }
}

static bool motionSetPose(PoseType pose) {
    motionSyncWithSafety();
    if (pose != POSE_NONE && pose != POSE_LIE) {
        if (WD_BENCH_TEST_ONLY) {
            Serial.println("Refused: WD_BENCH_TEST_ONLY is true in WatchDogConfig.h.");
            return false;
        }
        if (!LEGS_MEASURED) {
            Serial.println("Refused: LEGS_MEASURED is false. Measure leg lengths first.");
            return false;
        }
        for (int i = 0; i < NUM_SERVOS; i++) {
            if (!SERVO_CAL[i].calibrated) {
                Serial.print("Refused: servo ");
                Serial.print(i);
                Serial.println(" is not calibrated.");
                return false;
            }
        }
    }

    float fx[NUM_LEGS], fy[NUM_LEGS], fz[NUM_LEGS];
    motionGetPoseTargets(pose, fx, fy, fz);

    for (int i = 0; i < NUM_LEGS; i++) {
        mst.footX[i] = fx[i];
        mst.footY[i] = fy[i];
        mst.footZ[i] = fz[i];
    }

    if (!motionFeetToAngles()) {
        Serial.println("Pose is not reachable.");
        return false;
    }

    mst.targetPose = pose;
    mst.transStartMs = millis();
    mst.stageStartMs = mst.transStartMs;
    mst.stagePauseUntilMs = 0;
    mst.stepLimit = (pose == POSE_STAND) ? POSE_RISE_STEP_DEG_PER_TICK
                                         : POSE_MAX_STEP_DEG_PER_TICK;

    /* Two step moves. Only from a resting pose (not while already walking or
     * mid transition).
     *   STAND from LIE or power up : rear legs first, then front legs.
     *   STAND from SIT             : front legs first, then rear legs.
     *   SIT                        : rear legs first, then front legs.
     *   ALERT                      : front legs first, then rear legs. */
    bool resting = (mst.mode == MM_IDLE || mst.mode == MM_HOLDING);
    bool staged = false;
    bool frontFirst = false;
    if (resting) {
        if (STAND_STAGED_RISE && pose == POSE_STAND) {
            if (mst.currentPose == POSE_SIT) {
                staged = true;
                frontFirst = true;
            } else if (mst.currentPose == POSE_NONE || mst.currentPose == POSE_LIE) {
                staged = true;
            }
        } else if (SIT_STAGED && pose == POSE_SIT) {
            staged = true;
        } else if (ALERT_STAGED && pose == POSE_ALERT) {
            staged = true;
            frontFirst = true;
        }
    }
    mst.stage = 0;
    if (staged) {
        mst.stageCount = 2;
        for (int i = 0; i < NUM_LEGS; i++) mst.legMove[i] = false;
        if (frontFirst) {
            mst.legMove[LEG_LF] = true;
            mst.legMove[LEG_RF] = true;
        } else {
            mst.legMove[LEG_LB] = true;
            mst.legMove[LEG_RB] = true;
        }
    } else {
        mst.stageCount = 1;
        for (int i = 0; i < NUM_LEGS; i++) mst.legMove[i] = true;
    }

    if (mst.mode == MM_IDLE) {
        mst.staggerLeg = 0;
        mst.staggerDone = false;
        mst.mode = MM_TRANSITIONING;
    } else {
        mst.mode = MM_TRANSITIONING;
    }

    return true;
}

/* ===================================================================
 *  SET SINGLE LEG POSITION (bench test only)
 * =================================================================== */

static bool motionSetLeg(uint8_t leg, float x, float y, float z) {
    if (leg >= NUM_LEGS) return false;

    float h, f, k;
    const char* err;
    if (!motionIKLeg(leg, x, y, z, h, f, k, err)) {
        Serial.print("IK fail: ");
        Serial.println(err);
        return false;
    }

    int idx = leg * JOINTS_PER_LEG;

    if (h < SERVO_CAL[idx + JOINT_HIP].minAngleDeg || h > SERVO_CAL[idx + JOINT_HIP].maxAngleDeg ||
        f < SERVO_CAL[idx + JOINT_FEMUR].minAngleDeg || f > SERVO_CAL[idx + JOINT_FEMUR].maxAngleDeg ||
        k < SERVO_CAL[idx + JOINT_TIBIA].minAngleDeg || k > SERVO_CAL[idx + JOINT_TIBIA].maxAngleDeg) {
        Serial.println("Refused: joint angle outside safe limits.");
        return false;
    }

    uint16_t t0, t1, t2;
    if (!safetyAngleToTick(idx + JOINT_HIP, h, t0) ||
        !safetyAngleToTick(idx + JOINT_FEMUR, f, t1) ||
        !safetyAngleToTick(idx + JOINT_TIBIA, k, t2)) {
        Serial.println("Refused: tick value outside safe range.");
        return false;
    }

    mst.footX[leg] = x;
    mst.footY[leg] = y;
    mst.footZ[leg] = z;
    mst.targetDeg[idx + JOINT_HIP]   = h;
    mst.targetDeg[idx + JOINT_FEMUR] = f;
    mst.targetDeg[idx + JOINT_TIBIA] = k;

    return true;
}

/* ===================================================================
 *  TROT GAIT ENGINE
 * =================================================================== */

static void motionTrotTick(float phase, float stepLen, float stepH) {
    int pairA[2] = { LEG_RF, LEG_LB };
    int pairB[2] = { LEG_LF, LEG_RB };

    float sway = TROT_BODY_SWAY_CM;

    float dirMul = 1.0f;
    if (mst.walkDir == WALK_BACKWARD)   dirMul = -1.0f;

    /* Turning on the spot with the hips: +1 is a left turn, negative 1 is a
     * right turn (TURN_HIP_DIRECTION can flip it). The feet do not step
     * forward, they swing sideways instead, see the end of this function. */
    float turnSign = 0.0f;
    if (mst.walkDir == WALK_TURN_LEFT  || mst.walkDir == WALK_LEFT)  turnSign =  1.0f * TURN_HIP_DIRECTION;
    if (mst.walkDir == WALK_TURN_RIGHT || mst.walkDir == WALK_RIGHT) turnSign = -1.0f * TURN_HIP_DIRECTION;
    bool turning = (turnSign != 0.0f);
    if (turning) stepLen = 0.0f;

    float halfStep = stepLen / 2.0f;

    if (phase < 0.5f) {
        float t = phase / 0.5f;
        float swingX = (-halfStep + stepLen * t) * dirMul;
        float swingZ = stepH * sinf(t * M_PI);
        float stanceX = (halfStep - stepLen * t) * dirMul;

        for (int i = 0; i < 2; i++) {
            int sLeg = pairA[i];
            mst.footX[sLeg] = STAND_X_OFFSET_CM + swingX;
            mst.footY[sLeg] = STAND_Y_OFFSET_CM;
            mst.footZ[sLeg] = STAND_HEIGHT_CM - swingZ;

            int gLeg = pairB[i];
            mst.footX[gLeg] = STAND_X_OFFSET_CM + stanceX;
            mst.footY[gLeg] = STAND_Y_OFFSET_CM;
            mst.footZ[gLeg] = STAND_HEIGHT_CM;
        }

        if (sway > 0.01f) {
            float swayAmount = sway * sinf(t * M_PI);
            mst.footY[LEG_LF] += swayAmount;
            mst.footY[LEG_LB] += swayAmount;
            mst.footY[LEG_RF] -= swayAmount;
            mst.footY[LEG_RB] -= swayAmount;
        }
    } else {
        float t = (phase - 0.5f) / 0.5f;
        float swingX = (-halfStep + stepLen * t) * dirMul;
        float swingZ = stepH * sinf(t * M_PI);
        float stanceX = (halfStep - stepLen * t) * dirMul;

        for (int i = 0; i < 2; i++) {
            int sLeg = pairB[i];
            mst.footX[sLeg] = STAND_X_OFFSET_CM + swingX;
            mst.footY[sLeg] = STAND_Y_OFFSET_CM;
            mst.footZ[sLeg] = STAND_HEIGHT_CM - swingZ;

            int gLeg = pairA[i];
            mst.footX[gLeg] = STAND_X_OFFSET_CM + stanceX;
            mst.footY[gLeg] = STAND_Y_OFFSET_CM;
            mst.footZ[gLeg] = STAND_HEIGHT_CM;
        }

        if (sway > 0.01f) {
            float swayAmount = sway * sinf(t * M_PI);
            mst.footY[LEG_RF] += swayAmount;
            mst.footY[LEG_RB] += swayAmount;
            mst.footY[LEG_LF] -= swayAmount;
            mst.footY[LEG_LB] -= swayAmount;
        }
    }

    if (turning) {
        /* Hip turn. A foot on the ground slides sideways (hip swings) in the
         * direction that turns the body, the lifted foot swings back the other
         * way. Front and rear feet, and left and right feet, move opposite ways
         * (the sign c below), so the body rotates instead of shifting.
         * c is positive when the foot moves OUTWARD during its ground stroke. */
        const float A = TURN_HIP_STROKE_CM;
        bool firstHalf = (phase < 0.5f);
        float t = firstHalf ? (phase / 0.5f) : ((phase - 0.5f) / 0.5f);
        for (int i = 0; i < NUM_LEGS; i++) {
            bool swinging = firstHalf ? (i == LEG_RF || i == LEG_LB)
                                      : (i == LEG_LF || i == LEG_RB);
            float c = (float)LEG_FB_SIGN[i] * (float)LEG_SIDE_SIGN[i] * turnSign;
            float d = swinging ? (A - 2.0f * A * t) : (-A + 2.0f * A * t);
            mst.footY[i] += c * d;
        }
    }
}

/* ===================================================================
 *  REWRITTEN CRAWL GAIT ENGINE (statically stable, verified triangle)
 *  Sequence: RF, LB, LF, RB.
 *  Before each lift: shifts body over the three foot support triangle.
 *  Verifies stability margin before lifting.
 *  Guarantees continuous foot paths with no position jumps.
 * =================================================================== */

static void motionCrawlTick(float phase, float stepLen, float stepH) {
    /* Four equal phases, one leg swings per phase */
    static const int legOrder[4] = { LEG_RF, LEG_LB, LEG_LF, LEG_RB };
    static const int swingPhaseOfLeg[NUM_LEGS] = { 2, 0, 1, 3 };

    int phaseIdx = (int)(phase * 4.0f);
    if (phaseIdx > 3) phaseIdx = 3;
    float tau = (phase * 4.0f) - (float)phaseIdx;

    /* Target shifts in body frame for each phase */
    static const float targetShiftX[4] = {
        -CRAWL_BODY_SHIFT_X_CM,  /* Phase 0 (RF swings): shift rear */
         CRAWL_BODY_SHIFT_X_CM,  /* Phase 1 (LB swings): shift front */
        -CRAWL_BODY_SHIFT_X_CM,  /* Phase 2 (LF swings): shift rear */
         CRAWL_BODY_SHIFT_X_CM   /* Phase 3 (RB swings): shift front */
    };

    static const float targetShiftY[4] = {
        -CRAWL_BODY_SHIFT_Y_CM,  /* Phase 0 (RF swings): shift left */
         CRAWL_BODY_SHIFT_Y_CM,  /* Phase 1 (LB swings): shift right */
         CRAWL_BODY_SHIFT_Y_CM,  /* Phase 2 (LF swings): shift right */
        -CRAWL_BODY_SHIFT_Y_CM   /* Phase 3 (RB swings): shift left */
    };

    int prevIdx = (phaseIdx + 3) % 4;
    float prevSX = targetShiftX[prevIdx] * mst.crawlShiftFactor;
    float prevSY = targetShiftY[prevIdx] * mst.crawlShiftFactor;
    float tgtSX  = targetShiftX[phaseIdx] * mst.crawlShiftFactor;
    float tgtSY  = targetShiftY[phaseIdx] * mst.crawlShiftFactor;

    /* Subphase 1: shift body (tau in 0 to 0.30) */
    const float tau_shift = 0.30f;
    float curShiftX, curShiftY;

    if (tau <= tau_shift) {
        float s = 0.5f * (1.0f - cosf((tau / tau_shift) * M_PI));
        curShiftX = prevSX + (tgtSX - prevSX) * s;
        curShiftY = prevSY + (tgtSY - prevSY) * s;
    } else {
        curShiftX = tgtSX;
        curShiftY = tgtSY;
    }

    /* Compute foot stroke displacements per leg */
    float strokeX[NUM_LEGS];
    float strokeY[NUM_LEGS];
    for (int i = 0; i < NUM_LEGS; i++) {
        switch (mst.walkDir) {
            case WALK_FORWARD:
                strokeX[i] =  stepLen;
                strokeY[i] =  0.0f;
                break;
            case WALK_BACKWARD:
                strokeX[i] = -stepLen;
                strokeY[i] =  0.0f;
                break;
            case WALK_TURN_LEFT:
            case WALK_LEFT:
            case WALK_TURN_RIGHT:
            case WALK_RIGHT: {
                /* Turn on the spot with the hips, same idea as the trot turn.
                 * Each foot slides sideways on the ground. c is positive when
                 * the foot slides OUTWARD during its ground stroke, and it has
                 * opposite signs for front and rear and for left and right
                 * feet, so the body rotates. The stance foot moves against the
                 * stroke direction, hence the minus sign. */
                bool leftTurn = (mst.walkDir == WALK_TURN_LEFT || mst.walkDir == WALK_LEFT);
                float ts = (leftTurn ? 1.0f : -1.0f) * (float)TURN_HIP_DIRECTION;
                float c = (float)LEG_FB_SIGN[i] * (float)LEG_SIDE_SIGN[i] * ts;
                strokeX[i] = 0.0f;
                strokeY[i] = -c * 2.0f * TURN_HIP_STROKE_CM;
                break;
            }
            default:
                strokeX[i] = 0.0f;
                strokeY[i] = 0.0f;
                break;
        }
    }

    /* Support triangle stability verification before lift */
    int swLeg = legOrder[phaseIdx];
    int stLegs[3];
    int stCount = 0;
    for (int i = 0; i < NUM_LEGS; i++) {
        if (i != swLeg) {
            stLegs[stCount++] = i;
        }
    }

    /* Stance feet positions in body coordinate frame */
    float bx[3], by[3];
    for (int k = 0; k < 3; k++) {
        int leg = stLegs[k];
        int relP = (phaseIdx - swingPhaseOfLeg[leg] + 4) % 4;
        float u_st = 0.5f - (float)(relP - 1) / 3.0f - (tau / 3.0f);
        float lx = STAND_X_OFFSET_CM + u_st * strokeX[leg] - curShiftX;
        float ly = STAND_Y_OFFSET_CM + u_st * strokeY[leg] - curShiftY * LEG_SIDE_SIGN[leg];
        bx[k] = LEG_X_OFFSET[leg] + lx;
        by[k] = LEG_Y_OFFSET[leg] + LEG_SIDE_SIGN[leg] * ly;
    }

    bool stable = checkSupportTriangle(0.0f, 0.0f, bx[0], by[0], bx[1], by[1], bx[2], by[2], CRAWL_STABILITY_MARGIN_CM);

    uint32_t now = millis();
    if (!stable) {
        if (mst.crawlFailStartMs == 0) {
            mst.crawlFailStartMs = now;
        } else if (now - mst.crawlFailStartMs > CRAWL_STABILITY_TIMEOUT_MS) {
            safetySoftFault("crawl stability margin check failed");
            return;
        }
        mst.crawlShiftFactor = 1.15f;
    } else {
        mst.crawlFailStartMs = 0;
        mst.crawlShiftFactor = 1.0f;
    }

    /* Update foot targets for all 4 legs */
    for (int i = 0; i < NUM_LEGS; i++) {
        int relPhase = (phaseIdx - swingPhaseOfLeg[i] + 4) % 4;

        if (relPhase == 0) {
            /* Swing leg */
            if (tau <= tau_shift || !stable) {
                /* Stay on ground during shift or if stability check pending */
                mst.footX[i] = STAND_X_OFFSET_CM - 0.5f * strokeX[i] - curShiftX;
                mst.footY[i] = STAND_Y_OFFSET_CM - 0.5f * strokeY[i] - curShiftY * LEG_SIDE_SIGN[i];
                mst.footZ[i] = STAND_HEIGHT_CM;
            } else {
                /* Continuous swing trajectory */
                float t_sw = (tau - tau_shift) / (1.0f - tau_shift);
                float u = -0.5f + t_sw;
                float z_lift = stepH * sinf(t_sw * M_PI);
                mst.footX[i] = STAND_X_OFFSET_CM + u * strokeX[i] - curShiftX;
                mst.footY[i] = STAND_Y_OFFSET_CM + u * strokeY[i] - curShiftY * LEG_SIDE_SIGN[i];
                mst.footZ[i] = STAND_HEIGHT_CM - z_lift;
            }
        } else {
            /* Stance leg: moves backward smoothly over 3 stance phases */
            float u = 0.5f - (float)(relPhase - 1) / 3.0f - (tau / 3.0f);
            mst.footX[i] = STAND_X_OFFSET_CM + u * strokeX[i] - curShiftX;
            mst.footY[i] = STAND_Y_OFFSET_CM + u * strokeY[i] - curShiftY * LEG_SIDE_SIGN[i];
            mst.footZ[i] = STAND_HEIGHT_CM;
        }
    }
}

/* ===================================================================
 *  START WALK
 * =================================================================== */

static bool motionStartWalk(WalkDir dir, GaitType gait, int maxCycles) {
    motionSyncWithSafety();
    if (WD_BENCH_TEST_ONLY) {
        Serial.println("Refused: WD_BENCH_TEST_ONLY is true in WatchDogConfig.h.");
        return false;
    }
    if (!LEGS_MEASURED) {
        Serial.println("Refused: LEGS_MEASURED is false. Measure leg lengths first.");
        return false;
    }
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (!SERVO_CAL[i].calibrated) {
            Serial.print("Refused: servo ");
            Serial.print(i);
            Serial.println(" is not calibrated.");
            return false;
        }
    }

    if (gait == GAIT_TROT) {
        if (!ENABLE_TROT_GAIT) {
            Serial.println("Refused: Trot gait is disabled in WatchDogConfig.h. Trot requires a tilt sensor.");
            return false;
        }
        if (maxCycles > TROT_MAX_CYCLES) maxCycles = TROT_MAX_CYCLES;
    } else if (gait == GAIT_CRAWL) {
        if (!ENABLE_CRAWL_GAIT) {
            Serial.println("Refused: Crawl gait is disabled in WatchDogConfig.h.");
            return false;
        }
        if (maxCycles > CRAWL_MAX_CYCLES) maxCycles = CRAWL_MAX_CYCLES;
    }

    if (mst.mode != MM_HOLDING || mst.currentPose != POSE_STAND) {
        Serial.println("The dog must be standing first. Type stand.");
        return false;
    }

    mst.walkDir = dir;
    mst.gaitType = gait;
    mst.gaitMaxCycles = maxCycles;
    mst.gaitCycleCount = 0;
    mst.gaitStartMs = millis();
    mst.gaitCycleStartMs = millis();
    mst.gaitPhase = 0.0f;
    mst.mode = MM_WALKING;

    const char* dirNames[] = { "forward", "backward", "left", "right", "turn left", "turn right" };
    const char* gaitNames[] = { "none", "trot", "crawl" };
    Serial.print("Walking ");
    Serial.print(dirNames[dir]);
    Serial.print(" (");
    Serial.print(gaitNames[gait]);
    Serial.print("), max ");
    Serial.print(maxCycles);
    Serial.println(" cycles.");

    return true;
}

static void motionStopWalk() {
    if (mst.mode == MM_WALKING) {
        mst.gaitMaxCycles = mst.gaitCycleCount + 1;
        Serial.println("Stopping after this cycle.");
    }
}

/* ===================================================================
 *  MAIN MOTION TICK
 * =================================================================== */

static void motionTick() {
    uint32_t now = millis();
    if (now - mst.lastTickMs < MOTION_TICK_MS) return;
    mst.lastTickMs = now;

    if (safetyIsSoftFault() && mst.mode != MM_SOFT_STOPPING) {
        float fx[NUM_LEGS], fy[NUM_LEGS], fz[NUM_LEGS];
        motionGetPoseTargets(POSE_LIE, fx, fy, fz);
        for (int i = 0; i < NUM_LEGS; i++) {
            mst.footX[i] = fx[i];
            mst.footY[i] = fy[i];
            mst.footZ[i] = fz[i];
        }
        motionFeetToAngles();
        for (int i = 0; i < NUM_LEGS; i++) mst.legMove[i] = true;
        mst.mode = MM_SOFT_STOPPING;
        mst.transStartMs = now;
    }

    switch (mst.mode) {
        case MM_IDLE:
            return;

        case MM_TRANSITIONING: {
            if (!mst.staggerDone) {
                if (!motionStaggerTick()) return;
                Serial.println("All legs powered.");
                mst.stageStartMs = now;
                mst.transStartMs = now;
            }

            /* settle pause between the rear stage and the front stage */
            if (now < mst.stagePauseUntilMs) break;

            bool arrived = motionInterpolateTick(true);
            if (now - mst.transStartMs > POSE_TIMEOUT_MS) {
                Serial.println("Pose transition timed out. Releasing.");
                motionReleaseAll();
                safetySoftFault("pose transition timeout");
                return;
            }
            if (arrived) {
                if (mst.stage + 1 < mst.stageCount) {
                    /* next stage: let every leg move (the first pair is already
                     * at target so only the second pair actually moves) */
                    mst.stage++;
                    for (int i = 0; i < NUM_LEGS; i++) mst.legMove[i] = true;
                    mst.stageStartMs = now;
                    mst.transStartMs = now;

                    bool secondMoves = false;
                    for (int i = 0; i < NUM_SERVOS; i++) {
                        if (mst.servoOn[i] &&
                            fabsf(mst.targetDeg[i] - mst.currentDeg[i]) > POSE_THRESHOLD_DEG) {
                            secondMoves = true;
                        }
                    }
                    mst.stagePauseUntilMs = secondMoves ? (now + POSE_STAGE_PAUSE_MS) : 0;
                    if (secondMoves) Serial.println("First pair of legs done. Second pair next.");
                    break;
                }
                mst.mode = MM_HOLDING;
                mst.currentPose = mst.targetPose;
                const char* pnames[] = { "none", "standing", "sitting", "lying", "alert crouch", "custom", "leaning forward" };
                Serial.println(pnames[mst.currentPose]);
                safetyReportActivity();
            }
            break;
        }

        case MM_HOLDING:
            motionInterpolateTick();
            break;

        case MM_WALKING: {
            if (now - mst.gaitStartMs > WALK_MAX_DURATION_MS) {
                Serial.println("Walk time limit reached.");
                motionStopWalk();
            }

            uint32_t cycleMs = (mst.gaitType == GAIT_TROT) ?
                               TROT_CYCLE_TIME_MS : CRAWL_CYCLE_TIME_MS;
            uint32_t elapsed = now - mst.gaitCycleStartMs;
            mst.gaitPhase = (float)elapsed / (float)cycleMs;

            if (mst.gaitPhase >= 1.0f) {
                mst.gaitCycleCount++;
                mst.gaitCycleStartMs = now;
                mst.gaitPhase = 0.0f;

                if (mst.gaitCycleCount >= mst.gaitMaxCycles) {
                    Serial.print("Walk done (");
                    Serial.print(mst.gaitCycleCount);
                    Serial.println(" cycles). Returning to stand.");
                    motionSetPose(POSE_STAND);
                    safetyReportActivity();
                    return;
                }
            }

            if (mst.gaitType == GAIT_TROT) {
                motionTrotTick(mst.gaitPhase, TROT_STEP_LENGTH_CM, TROT_STEP_HEIGHT_CM);
            } else {
                motionCrawlTick(mst.gaitPhase, CRAWL_STEP_LENGTH_CM, CRAWL_STEP_HEIGHT_CM);
            }

            /* Soft start: blend from the stand pose into the gait over
             * GAIT_RAMP_MS so the first tick does not jump. */
            {
                uint32_t sinceStart = now - mst.gaitStartMs;
                if (sinceStart < GAIT_RAMP_MS) {
                    float r = (float)sinceStart / (float)GAIT_RAMP_MS;
                    r = r * r * (3.0f - 2.0f * r);
                    for (int i = 0; i < NUM_LEGS; i++) {
                        mst.footX[i] = STAND_X_OFFSET_CM + r * (mst.footX[i] - STAND_X_OFFSET_CM);
                        mst.footY[i] = STAND_Y_OFFSET_CM + r * (mst.footY[i] - STAND_Y_OFFSET_CM);
                        mst.footZ[i] = STAND_HEIGHT_CM   + r * (mst.footZ[i] - STAND_HEIGHT_CM);
                    }
                }
            }

            if (!motionFeetToAngles()) {
                Serial.println("Kinematics check failed during walk. Stopping.");
                motionSetPose(POSE_STAND);
                return;
            }

            motionInterpolateTick();
            safetyReportActivity();
            break;
        }

        case MM_SOFT_STOPPING: {
            bool arrived = motionInterpolateTick();
            if (now - mst.transStartMs > POSE_TIMEOUT_MS || arrived) {
                motionReleaseAll();
                safetyFinishSoftFault();
            }
            break;
        }
    }
}

static bool motionIsIdle()        { return mst.mode == MM_IDLE; }
static bool motionIsHolding()     { return mst.mode == MM_HOLDING; }
static bool motionIsTransiting()  { return mst.mode == MM_TRANSITIONING; }
static bool motionIsWalking()     { return mst.mode == MM_WALKING; }
static bool motionIsBusy()        { return mst.mode != MM_IDLE && mst.mode != MM_HOLDING; }
static MotionMode motionGetMode() { return mst.mode; }
static PoseType motionGetPose()   { return mst.currentPose; }

#endif /* WATCHDOG_MOTION_H */
