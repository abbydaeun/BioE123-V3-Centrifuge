/*
 * Centrifuge Control System — Closed-Loop PID Edition
 * -----------------------------------------------------
 * Hall effect sensor (2 magnets) feeds back actual RPM.
 * A PID controller adjusts PWM during HOLD to match target.
 * Ramp phases still use open-loop PWM for smooth acceleration.
 *
 * Serial commands:
 *   rpm <0-2500>  — set target RPM
 *   time <s>      — set run duration (0 = unlimited)
 *   start         — begin ramp-up
 *   stop          — ramp down and stop
 *   status        — print current state
 *   cal           — run PWM sweep to help verify MAX_RPM
 *
 * Wiring:
 *   Motor driver PWM input  → PIN 5
 *   CANCEL button           → PIN 3  (other leg to GND)
 *   Hall effect sensor OUT  → PIN 7  (other legs to 5V and GND)
 *   Motor driver GND        → Arduino GND
 *   LCD SDA                 → A2
 *   LCD SCL                 → A3
 *   LCD VCC                 → 5V
 *   LCD GND                 → GND
 */

 #include <Wire.h>
 #include <LiquidCrystal_I2C.h>
 
 // LCD
 LiquidCrystal_I2C lcd(0x27, 16, 4);
 
 // Pin s
 const uint8_t MOTOR_PWM_PIN = 5;
 const uint8_t CANCEL_BUTTON = 3;
 const uint8_t HALL_PIN      = 7;
 
 // Motor parameters
 const int          MAX_RPM         = 2000;
 const int          MIN_PWM         = 30;
 const int          MAX_RUN_SECONDS = 600;
 
 // Hall sensor
 const uint8_t       MAGNETS_PER_REV = 2;
 const unsigned long RPM_SAMPLE_MS   = 500;
 
 // Ramp values
 const unsigned long RAMP_UP_MS   = 5000;
 const unsigned long RAMP_DOWN_MS = 5000;
 
 // PID gains
 const float Kp = 0.05;
 const float Ki = 0.001;
 const float Kd = 0.0;
 
 // PID states
 float pidIntegral  = 0.0;
 int   pidLastError = 0;
 float pidOutput    = 0.0;
 
 // State machine
 enum State { IDLE, RAMP_UP, HOLD, RAMP_DOWN, CALIBRATE };
 State state = IDLE;
 
 int           targetRPM    = 0;
 unsigned long durationMs   = 0;
 unsigned long rampStartMs  = 0;
 unsigned long holdStartMs  = 0;
 int           rampStartPWM = 0;
 int           currentPWM   = 0;
 
 // Hall sesnor states
 volatile unsigned long pulseCount = 0;
 unsigned long          lastRpmMs  = 0;
 int                    actualRPM  = 0;
 
 // ISRs
 void hallISR() { pulseCount++; }
 
 volatile bool cancelPressed = false;
 void cancelISR() {
   static unsigned long last = 0;
   unsigned long now = millis();
   if (now - last > 200) { cancelPressed = true; last = now; }
 }
 
 // RPM calculation
 bool updateActualRPM(unsigned long now) {
   if (now - lastRpmMs < RPM_SAMPLE_MS) return false;
 
   noInterrupts();
   unsigned long pulses = pulseCount;
   pulseCount = 0;
   interrupts();
 
   unsigned long intervalMs = now - lastRpmMs;
   lastRpmMs = now;
 
   actualRPM = (int)((pulses * 60000UL) / ((unsigned long)MAGNETS_PER_REV * intervalMs));
   if (state == IDLE && actualRPM < 10) actualRPM = 0;
   return true;
 }
 
 // PID controller
 void runPID(int target, int actual) {
   int error     = target - actual;
   pidIntegral  += error;
   int derivative = error - pidLastError;
   pidLastError   = error;
 
   float maxIntegral = (Ki > 0) ? (200.0 / Ki) : 50000.0;
   if (pidIntegral >  maxIntegral) pidIntegral =  maxIntegral;
   if (pidIntegral < -maxIntegral) pidIntegral = -maxIntegral;
 
   float output = Kp * error + Ki * pidIntegral + Kd * derivative;
 
   pidOutput  = constrain(pidOutput + output, MIN_PWM, 255);
   currentPWM = (int)pidOutput;
 }
 
 void resetPID() {
   pidIntegral  = 0.0;
   pidLastError = 0;
   pidOutput    = (float)currentPWM;
 }
 
 // Helper Functions
 int rpmToPWM(int rpm) {
   if (rpm <= 0) return 0;
   return map(rpm, 0, MAX_RPM, MIN_PWM, 255);
 }
 
 const __FlashStringHelper* stateName() {
   switch (state) {
     case RAMP_UP:   return F("RAMP UP");
     case HOLD:      return F("HOLD");
     case RAMP_DOWN: return F("RAMP DOWN");
     case CALIBRATE: return F("CALIBRATE");
     default:        return F("IDLE");
   }
 }
 
 //  LCD update
 // Writes all 4 rows on a 16-char wide display.
 //
 // Row 0:  centred state label, e.g. "       HOLD         "
 // Row 1:  "TAR: 1500 RPM       "
 // Row 2:  "CUR:  583 RPM       "
 // Row 3:  "Time Rem:  2:30     "  (or "Time Rem: --:--" when unlimited/idle)
 
 void updateLCD(unsigned long now) {
   // ── Row 0: state, centred on 20 chars ──
   {
     // Convert FlashString to a regular char buffer
     char stateStr[12];
     const __FlashStringHelper* fsn = stateName();
     strncpy_P(stateStr, (const char*)fsn, sizeof(stateStr) - 1);
     stateStr[sizeof(stateStr) - 1] = '\0';
 
     int len    = strlen(stateStr);
     int lpad   = (20 - len) / 2;
     int rpad   = 20 - len - lpad;
 
     char row0[21];
     memset(row0, ' ', 20);
     row0[20] = '\0';
     memcpy(row0 + lpad, stateStr, len);
     // Pad right with spaces (already filled by memset)
     (void)rpad;
 
     lcd.setCursor(0, 0);
     lcd.print(row0);
   }
 
   // ── Row 1: target RPM ──
   {
     char row1[21];
     snprintf(row1, sizeof(row1), "TAR: %-5d RPM       ", targetRPM);
     row1[20] = '\0';
     lcd.setCursor(0, 1);
     lcd.print(row1);
   }
 
   // ── Row 2: actual RPM ──
   {
     char row2[21];
     snprintf(row2, sizeof(row2), "CUR: %-5d RPM       ", actualRPM);
     row2[20] = '\0';
     lcd.setCursor(0, 2);
     lcd.print(row2);
   }
 
   // ── Row 3: time remaining ──
   {
     char row3[21];
 
     bool showTimer = (state == HOLD || state == RAMP_DOWN) && durationMs > 0;
 
     if (showTimer) {
       unsigned long elapsed  = (state == HOLD) ? (now - holdStartMs) : durationMs;
       long          remMs    = (long)durationMs - (long)(now - holdStartMs);
       if (remMs < 0) remMs = 0;
       unsigned int  remSec   = (unsigned int)(remMs / 1000UL);
       unsigned int  mins     = remSec / 60;
       unsigned int  secs     = remSec % 60;
       snprintf(row3, sizeof(row3), "Time Rem: %2u:%02u      ", mins, secs);
     } else if (durationMs == 0 && state != IDLE) {
       snprintf(row3, sizeof(row3), "Time Rem: Unlimited ");
     } else {
       snprintf(row3, sizeof(row3), "Time Rem:  --:--    ");
     }
     row3[20] = '\0';
     lcd.setCursor(0, 3);
     lcd.print(row3);
   }
 }
 
 void startMotor() {
   if (targetRPM <= 0) {
     Serial.println(F("⚠ Set a target RPM first (e.g. \"rpm 1500\")"));
     return;
   }
   state       = RAMP_UP;
   rampStartMs = millis();
   holdStartMs = 0;
   Serial.print(F("▶ Ramping up to "));
   Serial.print(targetRPM);
   Serial.print(F(" RPM"));
   if (durationMs > 0) {
     Serial.print(F(" for ")); Serial.print(durationMs / 1000); Serial.print(F(" s"));
   }
   Serial.println();
 }
 
 void stopMotor() {
   if (state == IDLE) { Serial.println(F("⚠ Already stopped.")); return; }
   rampStartMs  = millis();
   rampStartPWM = currentPWM;
   state        = RAMP_DOWN;
   Serial.println(F("▼ Ramping down..."));
 }
 
 void printStatus() {
   Serial.println(F("─── Status ───────────────────────────────"));
   Serial.print(F("  State      : ")); Serial.println(stateName());
   Serial.print(F("  Target RPM : ")); Serial.println(targetRPM);
   Serial.print(F("  Actual RPM : ")); Serial.println(actualRPM);
   Serial.print(F("  PWM        : "));
   Serial.print(currentPWM);
   Serial.print(F(" / 255 ("));
   Serial.print((int)(currentPWM / 2.55));
   Serial.println(F("%)"));
   Serial.print(F("  Duration   : "));
   if (durationMs == 0) Serial.println(F("unlimited"));
   else { Serial.print(durationMs / 1000); Serial.println(F(" s")); }
   if (state == HOLD && durationMs > 0) {
     Serial.print(F("  Remaining  : "));
     Serial.print((durationMs - (millis() - holdStartMs)) / 1000);
     Serial.println(F(" s"));
   }
   Serial.println(F("──────────────────────────────────────────"));
 }
 
 // Calibration
 const int           CAL_STEP_PWM = 15;
 const unsigned long CAL_HOLD_MS  = 2000;
 
 int           calPWM    = 0;
 unsigned long calStepMs = 0;
 
 void startCalibration() {
   if (state != IDLE) {
     Serial.println(F("⚠ Stop motor before calibrating."));
     return;
   }
   calPWM    = MIN_PWM;
   calStepMs = millis();
   state     = CALIBRATE;
   analogWrite(MOTOR_PWM_PIN, calPWM);
   Serial.println(F("─── Calibration Sweep ────────────────────"));
   Serial.println(F("  PWM  → Actual RPM"));
 }
 
 void runCalibration(unsigned long now) {
   if (now - calStepMs < CAL_HOLD_MS) return;
 
   Serial.print(F("  "));
   Serial.print(calPWM);
   Serial.print(F("   → "));
   Serial.println(actualRPM);
 
   calPWM += CAL_STEP_PWM;
 
   if (calPWM > 255) {
     analogWrite(MOTOR_PWM_PIN, 0);
     currentPWM = 0;
     state      = IDLE;
     Serial.println(F("─── Calibration complete ─────────────────"));
     Serial.println(F("Update MAX_RPM to match the RPM at PWM=255,"));
     Serial.println(F("then re-flash if needed."));
     return;
   }
 
   analogWrite(MOTOR_PWM_PIN, calPWM);
   calStepMs = now;
 }
 
 void setup() {
   Serial.begin(9600);
   while (!Serial);
 
   // LCD init
   lcd.init();
   lcd.backlight();
   lcd.clear();
   lcd.setCursor(0, 0);
   lcd.print(F("  Centrifuge Ctrl   "));
   lcd.setCursor(0, 1);
   lcd.print(F("   Initialising...  "));
 
   pinMode(MOTOR_PWM_PIN, OUTPUT);
   analogWrite(MOTOR_PWM_PIN, 0);
 
   pinMode(CANCEL_BUTTON, INPUT_PULLUP);
   attachInterrupt(digitalPinToInterrupt(CANCEL_BUTTON), cancelISR, FALLING);
 
   pinMode(HALL_PIN, INPUT_PULLUP);
   attachInterrupt(digitalPinToInterrupt(HALL_PIN), hallISR, FALLING);
 
   lastRpmMs = millis();
 
   delay(1500);   // brief splash
   lcd.clear();
 
   Serial.println(F("=== Centrifuge Controller (Closed-Loop PID) ==="));
   Serial.println(F("Commands: rpm <0-2500> | time <s> | start | stop | status | cal"));
 }
 
 void loop() {
 
   // Update RPM
   unsigned long now = millis();
   bool newSample = updateActualRPM(now);
 
   // Serial commands
   if (Serial.available()) {
     String line = Serial.readStringUntil('\n');
     line.trim();
     line.toLowerCase();
 
     if (line.startsWith(F("rpm"))) {
       String rpmStr = line.substring(3);
       rpmStr.trim();
       int v = rpmStr.toInt();
       if (v < 0 || v > MAX_RPM) { Serial.print(F("⚠ RPM must be 0–")); Serial.println(MAX_RPM); }
       else { targetRPM = v; Serial.print(F("✔ Target RPM: ")); Serial.println(targetRPM); }
 
     } else if (line.startsWith(F("time"))) {
       String timeStr = line.substring(4);
       timeStr.trim();
       int secs = timeStr.toInt();
       if (secs < 0 || secs > MAX_RUN_SECONDS) { Serial.print(F("⚠ Time must be 0–")); Serial.println(MAX_RUN_SECONDS); }
       else {
         durationMs = secs * 1000UL;
         Serial.print(F("✔ Duration: "));
         if (durationMs == 0) Serial.println(F("unlimited"));
         else { Serial.print(secs); Serial.println(F(" s")); }
       }
 
     } else if (line == F("start")) {
       if (state != IDLE) Serial.println(F("⚠ Already running. Send \"stop\" first."));
       else startMotor();
 
     } else if (line == F("stop")) {
       stopMotor();
 
     } else if (line == F("status")) {
       printStatus();
 
     } else if (line == F("cal")) {
       startCalibration();
 
     } else if (line.length() > 0) {
       Serial.println(F("⚠ Unknown command. Use: rpm | time | start | stop | status | cal"));
     }
   }
 
   // State machine
   now = millis();
   unsigned long elapsed  = now - rampStartMs;
   int           targetPWM = rpmToPWM(targetRPM);
 
   switch (state) {
 
     case RAMP_UP:
       if (elapsed >= RAMP_UP_MS) {
         currentPWM  = targetPWM;
         holdStartMs = now;
         state       = HOLD;
         resetPID();
         Serial.println(F("─ Target speed reached — PID holding."));
       } else {
         currentPWM = map(elapsed, 0, RAMP_UP_MS, MIN_PWM, targetPWM);
       }
       analogWrite(MOTOR_PWM_PIN, currentPWM);
       break;
 
     case HOLD:
       if (newSample) {
         runPID(targetRPM, actualRPM);
         analogWrite(MOTOR_PWM_PIN, currentPWM);
       }
       if (durationMs > 0 && (now - holdStartMs) >= durationMs) {
         Serial.println(F("⏱ Duration elapsed — ramping down."));
         rampStartMs  = now;
         rampStartPWM = currentPWM;
         state        = RAMP_DOWN;
       }
       break;
 
     case RAMP_DOWN:
       if (elapsed >= RAMP_DOWN_MS) {
         currentPWM = 0;
         analogWrite(MOTOR_PWM_PIN, 0);
         state = IDLE;
         Serial.println(F("■ Motor stopped."));
       } else {
         currentPWM = map(elapsed, 0, RAMP_DOWN_MS, rampStartPWM, 0);
         analogWrite(MOTOR_PWM_PIN, currentPWM);
       }
       break;
 
     case CALIBRATE:
       runCalibration(now);
       break;
 
     case IDLE:
     default:
       analogWrite(MOTOR_PWM_PIN, 0);
       break;
   }
 
   // Autoprint/update Serial & LCD
   static unsigned long lastPrint = 0;
   if (now - lastPrint >= 1000 && state != CALIBRATE) {
     lastPrint = now;
 
     // Serial output (unchanged)
     Serial.print(F("["));
     Serial.print(stateName());
     Serial.print(F("]  Target: "));
     Serial.print(targetRPM);
     Serial.print(F(" RPM  Actual: "));
     Serial.print(actualRPM);
     Serial.print(F(" RPM  PWM: "));
     Serial.print(currentPWM);
     if (state == HOLD) {
       Serial.print(F("  Error: "));
       Serial.print(targetRPM - actualRPM);
       Serial.print(F(" RPM"));
     }
     if (state == HOLD && durationMs > 0) {
       Serial.print(F("  Remaining: "));
       Serial.print((durationMs - (now - holdStartMs)) / 1000);
       Serial.print(F("s"));
     }
     Serial.println();
 
     // LCD update
     updateLCD(now);
   }
 }