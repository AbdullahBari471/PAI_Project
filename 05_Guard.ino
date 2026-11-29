/*
 * 05_Guard.ino
 * ============
 *
 * Stage 5: Autonomous Guard Patrol System for WatchDog.
 *
 * PURPOSE:
 *   Autonomous sentry and perimeter security state machine integrating:
 *   HY SRF05 ultrasonic distance sensing with median filtering.
 *   DFPlayer Mini audio playback (Growl, Bark, Happy chime, Neutral alert).
 *   ESP32 CAM UART communication with web auth (Friend, Foe, False alarm).
 *   Guard state machine:
 *     IDLE_STAND, DETECT, APPROACH, CHALLENGE, WAIT_ANSWER,
 *     FRIEND, FOE, FALSE_ALARM.
 *
 * CAMERA PROTOCOL:
 *   Main to camera: shoot, ping
 *   Camera to main: ready, photo ok N, photo fail, answer friend, answer foe, answer false, pong
 *
 * SENSING AND WIRING:
 *   Ultrasonic: TRIG = GPIO25, ECHO = GPIO33 (Divider to 3.3V)
 *   DFPlayer Mini: Serial2 on RX = GPIO16, TX = GPIO17
 *   ESP32 CAM: Serial1 on RX = GPIO18, TX = GPIO19 (115200 baud)
 */

#include <Arduino.h>
#include <Wire.h>

#if __has_include("WatchDogConfig.h")
  #include "WatchDogConfig.h"
  #include "WatchDogSafety.h"
  #include "WatchDogMotion.h"
#elif __has_include("../WatchDogConfig.h")
  #include "../WatchDogConfig.h"
  #include "../WatchDogSafety.h"
  #include "../WatchDogMotion.h"
#else
  #error "Cannot find WatchDogConfig.h"
#endif

HardwareSerial dfSerial(2);   /* UART2 for DFPlayer Mini */
HardwareSerial camSerial(1);  /* UART1 for ESP32 CAM */

enum GuardState {
    GUARD_IDLE_STAND,
    GUARD_DETECT,
    GUARD_APPROACH,
    GUARD_CHALLENGE,
    GUARD_WAIT_ANSWER,
    GUARD_FRIEND,
    GUARD_FOE,
    GUARD_FALSE_ALARM
};

static GuardState gState = GUARD_IDLE_STAND;
static unsigned long stateEntryMs   = 0;
static unsigned long lastDistanceMs = 0;
static unsigned long lastSoundMs    = 0;
static unsigned long lastPingMs     = 0;
static unsigned long lastPongMs     = 0;
static unsigned long shootSendMs    = 0;

static float currentDistanceCm = 999.0f;
static bool  camOnline         = false;
static int   photoRetryCount   = 0;
static int   foeBarkCount      = 0;
static bool  autoStartDone     = false;
static unsigned long bootMs    = 0;

/* Only command the legs when the safety system is armed. */
static void guardPose(PoseType p) {
    if (safetyIsArmed()) motionSetPose(p);
}

static char cmdBuf[SERIAL_BUF_SIZE];
static int  cmdBufIdx = 0;

static void setGuardState(GuardState next);
static float readUltrasonicMedianCm();
static void playSound(int track);
static void sendCameraPing();
static void sendCameraShoot();
static void printHelp();
static void showStatus();

void setup() {
    Serial.begin(SERIAL_BAUD);
    unsigned long startWait = millis();
    while (!Serial && (millis() - startWait < 1500));

    Serial.println();
    Serial.println(F("=================================================="));
    Serial.println(F("       WatchDog Robot Dog Stage 5 Guard           "));
    Serial.println(F("=================================================="));

    pinMode(PIN_ULTRA_TRIG, OUTPUT);
    digitalWrite(PIN_ULTRA_TRIG, LOW);
    pinMode(PIN_ULTRA_ECHO, INPUT);

    dfSerial.begin(DFPLAYER_BAUD, SERIAL_8N1, PIN_DFPLAYER_RX, PIN_DFPLAYER_TX);
    camSerial.begin(CAM_LINK_BAUD, SERIAL_8N1, PIN_CAM_RX, PIN_CAM_TX);
    camSerial.setTimeout(50);   /* a half received line must not stall the motion loop */

    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(400000);

    if (!safetyInit()) {
        Serial.println(F("Safety check failed at startup. Inspect messages above."));
    }

    /* Set DFPlayer volume */
    uint8_t volPacket[10] = { 0x7E, 0xFF, 0x06, 0x06, 0x00, 0x00, (uint8_t)DFPLAYER_VOLUME, 0x00, 0x00, 0xEF };
    uint16_t vsum = 0;
    for (int i = 1; i < 7; i++) vsum += volPacket[i];
    uint16_t vchk = -vsum;
    volPacket[7] = (uint8_t)(vchk >> 8);
    volPacket[8] = (uint8_t)(vchk & 0xFF);
    dfSerial.write(volPacket, 10);

    motionInit();
    setGuardState(GUARD_IDLE_STAND);
    lastPongMs = millis();
    bootMs = millis();
    if (GUARD_AUTO_START) {
        Serial.print(F("[GUARD] Auto start in "));
        Serial.print(GUARD_AUTO_START_DELAY_MS / 1000);
        Serial.println(F(" seconds. Press the kill button or type x to stop."));
    }
    printHelp();
}

void loop() {
    /* 1. Safety Monitoring and Motion Tick */
    bool safe = safetyTick();
    if (safe) {
        motionTick();
    } else {
        if (safetyIsSoftFault() && !motionIsIdle()) {
            motionTick();
        }
    }

    unsigned long now = millis();

    /* Start by itself after power on, so no laptop is needed.
     * Only from a clean READY state: an abnormal restart (brownout, crash)
     * stays locked until someone types go. */
    if (GUARD_AUTO_START && !autoStartDone && now - bootMs >= GUARD_AUTO_START_DELAY_MS) {
        autoStartDone = true;
        if (safetyIsReady()) {
            if (safetyArm()) {
                Serial.println(F("[GUARD] Auto start: armed and standing."));
                setGuardState(GUARD_IDLE_STAND);
            } else {
                Serial.println(F("[GUARD] Auto start refused. Fix the message above, then type go."));
            }
        }
    }

    /* 2. Periodic Ultrasonic Reading */
    /* Skipped while a gait cycle runs: the sensor read blocks for tens of
     * milliseconds and would starve the 20 ms motion tick. Distance is
     * checked between crawl bursts instead. */
    if (!motionIsWalking() && now - lastDistanceMs >= ULTRA_READ_INTERVAL_MS) {
        lastDistanceMs = now;
        currentDistanceCm = readUltrasonicMedianCm();
    }

    /* 3. Camera Ping Keepalive */
    if (now - lastPingMs >= CAM_PING_INTERVAL_MS) {
        lastPingMs = now;
        sendCameraPing();
    }

    if (camOnline && (now - lastPongMs > CAM_PING_INTERVAL_MS * 3)) {
        camOnline = false;
        Serial.println(F("Notice: Camera pongs stopped. Continuing patrol without camera."));
    }

    /* 4. Process UART Data from ESP32 CAM */
    while (camSerial.available()) {
        String camMsg = camSerial.readStringUntil('\n');
        camMsg.trim();
        if (camMsg.length() == 0) continue;

        Serial.print(F("[CAM] "));
        Serial.println(camMsg);

        if (camMsg.equalsIgnoreCase("pong")) {
            lastPongMs = now;
            if (!camOnline) {
                camOnline = true;
                Serial.println(F("Camera link active and verified."));
            }
        } else if (camMsg.equalsIgnoreCase("ready")) {
            camOnline = true;
            lastPongMs = now;
            Serial.println(F("Camera reported ready."));
        } else if (camMsg.startsWith("photo ok")) {
            if (gState == GUARD_CHALLENGE) {
                photoRetryCount = 0;
                setGuardState(GUARD_WAIT_ANSWER);
            }
        } else if (camMsg.equalsIgnoreCase("photo fail")) {
            if (gState == GUARD_CHALLENGE) {
                if (photoRetryCount < 2) {
                    photoRetryCount++;
                    Serial.println(F("Photo capture failed on camera. Retrying shoot..."));
                    sendCameraShoot();
                } else {
                    Serial.println(F("Photo capture failed after retries. Not assuming foe."));
                    playSound(SOUND_NEUTRAL);
                    photoRetryCount = 0;
                    setGuardState(GUARD_IDLE_STAND);
                }
            }
        } else if (camMsg.equalsIgnoreCase("answer friend")) {
            setGuardState(GUARD_FRIEND);
        } else if (camMsg.equalsIgnoreCase("answer foe")) {
            setGuardState(GUARD_FOE);
        } else if (camMsg.equalsIgnoreCase("answer false")) {
            setGuardState(GUARD_FALSE_ALARM);
        }
    }

    /* 5. Guard State Machine Logic */
    switch (gState) {
        case GUARD_IDLE_STAND:
            if (currentDistanceCm < GUARD_DETECT_MAX_CM) {
                /* The idle timer lies the dog down to protect the servos.
                 * Wake it when something shows up, but only after that
                 * specific timeout, never after a fall or other fault. */
                if (!safetyIsArmed() && safetyIsReleased() &&
                    strncmp(sfFaultMsg, "idle timeout", 12) == 0) {
                    if (safetyClearStop() && safetyArm()) {
                        guardPose(POSE_STAND);
                    } else {
                        break;
                    }
                }
                setGuardState(GUARD_DETECT);
            }
            break;

        case GUARD_DETECT:
            if (now - stateEntryMs >= GUARD_DETECT_STABLE_MS) {
                if (currentDistanceCm < GUARD_DETECT_MAX_CM) {
                    if (currentDistanceCm > GUARD_APPROACH_MIN_CM) {
                        setGuardState(GUARD_APPROACH);
                    } else {
                        setGuardState(GUARD_CHALLENGE);
                    }
                } else {
                    setGuardState(GUARD_IDLE_STAND);
                }
            }
            break;

        case GUARD_APPROACH:
            if (!safetyIsArmed() || safetyIsSoftFault() || safetyIsHardFault()) {
                setGuardState(GUARD_IDLE_STAND);
                break;
            }

            if (!motionIsWalking()) {
                if (currentDistanceCm <= GUARD_APPROACH_MIN_CM) {
                    setGuardState(GUARD_CHALLENGE);
                } else if (currentDistanceCm > GUARD_DETECT_MAX_CM) {
                    setGuardState(GUARD_IDLE_STAND);
                } else {
                    /* Walk in small 1 cycle crawl bursts between distance checks */
                    if (!motionIsHolding()) {
                        /* Still standing up or settling: wait, do not spam refusals */
                    } else if (!WD_BENCH_TEST_ONLY && LEGS_MEASURED) {
                        motionStartWalk(WALK_FORWARD, GAIT_TROT, 8);
                    } else {
                        setGuardState(GUARD_CHALLENGE);
                    }
                }
            }
            break;

        case GUARD_CHALLENGE:
            /* Check photo timeout */
            if (now - shootSendMs > CAM_PHOTO_TIMEOUT_MS) {
                if (photoRetryCount < 2) {
                    photoRetryCount++;
                    Serial.println(F("Camera photo response timed out. Retrying shoot..."));
                    sendCameraShoot();
                } else {
                    Serial.println(F("Camera timed out after retries. Not assuming foe."));
                    playSound(SOUND_NEUTRAL);
                    photoRetryCount = 0;
                    setGuardState(GUARD_IDLE_STAND);
                }
            }
            break;

        case GUARD_WAIT_ANSWER:
            if (now - stateEntryMs > GUARD_ANSWER_TIMEOUT_MS) {
                Serial.println(F("Answer timeout expired without web response. Returning to idle."));
                playSound(SOUND_NEUTRAL);
                setGuardState(GUARD_IDLE_STAND);
            }
            break;

        case GUARD_FRIEND:
            if (now - stateEntryMs > GUARD_FRIEND_SIT_MS) {
                setGuardState(GUARD_IDLE_STAND);
            }
            break;

        case GUARD_FOE:
            if (now - lastSoundMs > SOUND_COOLDOWN_MS) {
                if (foeBarkCount >= GUARD_FOE_MAX_BARKS) {
                    Serial.println(F("[GUARD] Bark limit reached. Returning to idle."));
                    setGuardState(GUARD_IDLE_STAND);
                } else {
                    foeBarkCount++;
                    /* Alternate bark and growl while leaning forward */
                    playSound((foeBarkCount % 2 == 1) ? SOUND_BARK : SOUND_GROWL);
                }
            }
            break;

        case GUARD_FALSE_ALARM:
            if (now - stateEntryMs > 2000) {
                setGuardState(GUARD_IDLE_STAND);
            }
            break;
    }

    /* 6. Serial User Commands */
    while (Serial.available()) {
        char c = (char)Serial.read();

        if ((c == 'x' || c == 'X') && cmdBufIdx == 0) {
            safetyEmergencyStop("Instant x typed");
            motionReleaseAll();
            continue;
        }

        if (c == '\r' || c == '\n') {
            if (cmdBufIdx > 0) {
                cmdBuf[cmdBufIdx] = '\0';
                char line[SERIAL_BUF_SIZE];
                strncpy(line, cmdBuf, sizeof(line));
                line[sizeof(line) - 1] = '\0';
                cmdBufIdx = 0;

                char* token = strtok(line, " \t");
                if (token != NULL) {
                    for (char* p = token; *p; ++p) *p = tolower(*p);

                    if (strcmp(token, "help") == 0 || strcmp(token, "?") == 0) {
                        printHelp();
                    } else if (strcmp(token, "go") == 0) {
                        if (safetyClearStop()) {
                            safetyArm();
                        }
                        setGuardState(GUARD_IDLE_STAND);
                    } else if (strcmp(token, "friend") == 0) {
                        setGuardState(GUARD_FRIEND);
                    } else if (strcmp(token, "foe") == 0) {
                        setGuardState(GUARD_FOE);
                    } else if (strcmp(token, "false") == 0) {
                        setGuardState(GUARD_FALSE_ALARM);
                    } else if (strcmp(token, "shoot") == 0) {
                        sendCameraShoot();
                    } else if (strcmp(token, "ping") == 0) {
                        sendCameraPing();
                    } else if (strcmp(token, "status") == 0) {
                        showStatus();
                    } else {
                        Serial.println(F("Unknown command. Type help."));
                    }
                }
            }
        } else if (cmdBufIdx < (SERIAL_BUF_SIZE - 1)) {
            cmdBuf[cmdBufIdx++] = c;
        }
    }
}

static void setGuardState(GuardState next) {
    gState = next;
    stateEntryMs = millis();
    safetyReportActivity();

    switch (gState) {
        case GUARD_IDLE_STAND:
            Serial.println(F("[GUARD] State: IDLE_STAND (Scanning distance)"));
            guardPose(POSE_STAND);
            break;

        case GUARD_DETECT:
            Serial.printf("[GUARD] State: DETECT (Target at %.1f cm)\n", currentDistanceCm);
            break;

        case GUARD_APPROACH:
            Serial.println(F("[GUARD] State: APPROACH (Crawl approach toward target)"));
            break;

        case GUARD_CHALLENGE:
            Serial.println(F("[GUARD] State: CHALLENGE (Warning sound and camera shoot)"));
            guardPose(POSE_STAND);
            photoRetryCount = 0;
            sendCameraShoot();
            break;

        case GUARD_WAIT_ANSWER:
            Serial.println(F("[GUARD] State: WAIT_ANSWER (Awaiting web response)"));
            break;

        case GUARD_FRIEND:
            Serial.println(F("[GUARD] State: FRIEND (Authorized owner recognized)"));
            guardPose(POSE_SIT);
            playSound(SOUND_HAPPY);
            break;

        case GUARD_FOE:
            Serial.println(F("[GUARD] State: FOE (Intruder alert active)"));
            foeBarkCount = 0;
            guardPose(POSE_LEAN);       /* lean forward in a growl stance */
            playSound(SOUND_GROWL);
            break;

        case GUARD_FALSE_ALARM:
            Serial.println(F("[GUARD] State: FALSE_ALARM (Returning to idle)"));
            guardPose(POSE_STAND);
            break;
    }
}

static float readUltrasonicMedianCm() {
    float samples[ULTRA_MEDIAN_SAMPLES];
    int validCount = 0;

    for (int i = 0; i < ULTRA_MEDIAN_SAMPLES; i++) {
        digitalWrite(PIN_ULTRA_TRIG, LOW);
        delayMicroseconds(2);
        digitalWrite(PIN_ULTRA_TRIG, HIGH);
        delayMicroseconds(10);
        digitalWrite(PIN_ULTRA_TRIG, LOW);

        unsigned long pulseUs = pulseIn(PIN_ULTRA_ECHO, HIGH, ULTRA_TIMEOUT_US);
        feedLoopWDT();

        if (pulseUs > 0) {
            float dist = (float)pulseUs * 0.0343f / 2.0f;
            if (dist >= ULTRA_MIN_RANGE_CM && dist <= ULTRA_MAX_RANGE_CM) {
                samples[validCount++] = dist;
            }
        }
        delayMicroseconds(500);
    }

    if (validCount == 0) return ULTRA_MAX_RANGE_CM;

    /* Simple insertion sort for median */
    for (int i = 1; i < validCount; i++) {
        float key = samples[i];
        int j = i - 1;
        while (j >= 0 && samples[j] > key) {
            samples[j + 1] = samples[j];
            j--;
        }
        samples[j + 1] = key;
    }

    return samples[validCount / 2];
}

static void playSound(int track) {
    unsigned long now = millis();
    if (now - lastSoundMs < SOUND_COOLDOWN_MS) return;
    lastSoundMs = now;

    uint8_t packet[10] = { 0x7E, 0xFF, 0x06, 0x03, 0x00, 0x00, (uint8_t)track, 0x00, 0x00, 0xEF };
    uint16_t sum = 0;
    for (int i = 1; i < 7; i++) sum += packet[i];
    uint16_t chk = -sum;
    packet[7] = (uint8_t)(chk >> 8);
    packet[8] = (uint8_t)(chk & 0xFF);
    dfSerial.write(packet, 10);
}

static void sendCameraPing() {
    camSerial.println(F("ping"));
}

static void sendCameraShoot() {
    shootSendMs = millis();
    camSerial.println(F("shoot"));
}

static void showStatus() {
    const char* gNames[] = {
        "IDLE_STAND", "DETECT", "APPROACH", "CHALLENGE",
        "WAIT_ANSWER", "FRIEND", "FOE", "FALSE_ALARM"
    };

    Serial.println();
    Serial.printf("Guard State: %s | Distance: %.1f cm | Camera Online: %s | Safety State: %d\n",
                  gNames[gState], currentDistanceCm,
                  camOnline ? "YES" : "NO", (int)safetyGetState());
}

static void printHelp() {
    Serial.println();
    Serial.println(F("=== WatchDog Stage 5 Guard Commands ==="));
    Serial.println(F("  friend   : Authenticate as authorized owner"));
    Serial.println(F("  foe      : Flag intruder alert"));
    Serial.println(F("  false    : Flag false alarm"));
    Serial.println(F("  shoot    : Trigger camera shoot"));
    Serial.println(F("  ping     : Ping ESP32 CAM"));
    Serial.println(F("  status   : Display guard state and distance readings"));
    Serial.println(F("  go       : Rearm safety system"));
    Serial.println(F("  x        : Instant EMERGENCY STOP"));
    Serial.println(F("======================================="));
}
