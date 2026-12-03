// =====================================================================
// ESP32 LEAD SCREWS — GROUND STATION  (Z ONLY)
//   WiFi + OTA (ElegantOTA) + web console with live data + Z routine + "move Z" function
//
//   Core 0 : WiFi, web server, OTA, LED, speed measuring
//   Core 1 : motors (makes the step pulses). This way WiFi does NOT
//            add jitter (small timing errors) to the steps.
//
//   The routines do NOT start by themselves when you turn on the board.
//   You start one with its button on the web page (http://IP/).
//   Emergency stop: STOP button on the page, or send 'x' by Serial.
//
//   Manual jog: on the page, every motor has two buttons: "Closer" and "Away".
//   The motor moves ONLY while you HOLD the button. It starts slowly and speeds
//   up (ramp), so it never jumps. "Closer" stops by itself at the limit switch.
//
//   TWO THINGS THE PLATFORM CAN DO (both only in Z, the platform never tilts):
//
//   A) Z ROUTINE (button "Z up / down routine"):
//      1) Look at the 3 limit switches: which motors are already at home?
//      2) Send ONLY the motors that are NOT at home to their switches.
//      3) When all 3 switches are pressed, position = 0.
//      4) All 3 motors move away from home (down to the "Down" height) and the swing starts.
//      5) At the end: return home and check for lost steps.
//
//   B) MOVE Z (type a distance in cm and press "Up" or "Down"):
//      The platform moves exactly that distance in Z from where it is now. It does NOT go
//      home first and it does NOT come back. It needs home to be known (press "HOME only"
//      once after every reset) and the 3 nuts at the same position.
//
//   Rule: "down" = AWAY from home (DIR LOW), "up" = TOWARD home (DIR HIGH).
//
//   Z in PLATFORM mm: "Down Z mm", "Swing Z mm" and "Move Z" on the page are millimeters (or cm)
//   of the PLATFORM going up/down, NOT millimeters of the nut on the screw. The code uses the
//   arm geometry (ARM_LENGTH_MM, HOME_OFFSET_MM) to calculate how far the nuts must move.
//
//   Reset: the "Reset ESP32" button is always on the page (software reset, like the EN button).
//
//   ALSO ON THE PAGE:
//   - "Available now": how far the platform can still go UP and DOWN from where it is (so Move Z never goes too far).
//   - Z routine cycle time and frequency (estimate from the settings + the last real cycle).
//   - Limit switch connection test: a switch is OK after the page has seen it FREE and PRESSED once.
//   - Speeds: nut speed (mm/s), pulse frequency (Hz) and platform vertical speed.
//   Sketch folder name: ground_station
// =====================================================================


#include <WiFi.h>          // basic WiFi functions
#include <WiFiMulti.h>     // lets the board try more than one WiFi network
#include <WebServer.h>     // small web server (to show the web page)
#include <ElegantOTA.h>    // update the code over WiFi (open /update in the browser)
#include <stdarg.h>        // needed for functions with "..." (like printf)
#include <math.h>          // math functions (lroundf, fabsf)

// ===== Known WiFi networks =====
// WIFI_1_NAME, WIFI_1_PASSWORD, WIFI_2_NAME and WIFI_2_PASSWORD live in secrets.h (next to this
// file, NOT in git). Copy secrets.example.h to secrets.h and write your networks there.
#include "secrets.h"

WiFiMulti wifiList;       // object that keeps the list of networks and connects to one
WebServer webServer(80);  // web server on port 80 (the normal web port)

// ===== Pins =====
const int MOTOR_COUNT = 3;                                   // how many motors we have
const char* AXIS_NAMES[MOTOR_COUNT] = {"X", "Y", "Z"};       // name of each driver slot on the shield
const int STEP_PINS[MOTOR_COUNT]  = {26, 25, 33};            // pin that gives the step pulses
const int DIR_PINS[MOTOR_COUNT]   = {13, 32, 4};             // pin that sets the direction (NEW pins: X=13, Y=32, Z=4; the old 18, 19, 21 stopped working)
const int LIMIT_PINS[MOTOR_COUNT] = {27, 14, 22};            // pin of each limit switch
const int LED_PIN = 2;                                       // the LED that is on the board

// ===== Mechanics =====
const int   FULL_STEPS_PER_TURN = 200;                       // the motor needs 200 steps for 1 turn
const int   MICROSTEPS          = 1;                         // 1 = no microstepping
const float MM_PER_TURN         = 8.0;                       // the nut moves 8 mm in 1 turn
// how many steps we need to move 1 mm
const float STEPS_PER_MM   = (FULL_STEPS_PER_TURN * MICROSTEPS) / MM_PER_TURN;
const float MAX_TRAVEL_MM  = 260.0;                          // useful travel (software limit). With the 530 mm arm: 260 mm keeps the same maximum arm angle as before (410 mm with the 710 mm arm)
const float HOMING_MAX_MM  = 410.0;                          // max distance we look for the switch in homing

// ===== Platform geometry (the arm goes from the nut up to the platform) =====
const float ARM_LENGTH_MM      = 530.0;                      // length of the arm = hypotenuse of the triangle: 53 cm (it was 71 cm)
const float HOME_OFFSET_MM     = 84.0;                       // EFFECTIVE horizontal distance from the nut to the platform joint, with the nut at home. CALIBRATED: nut +26 cm = platform 53 -> 41 cm (12 cm drop). The measured 18.5 cm was too big (the arms join the platform at a radius, not at its center)
const float PLATFORM_HEIGHT_AT_HOME_MM = 530.0;              // platform height above the floor with the nuts at home: measured 53 cm (only used to SHOW the height on the page)
const float TRAVEL_SAFETY_MM   = 5.0;                        // the routine never plans a nut position closer than this to the end of the travel
const float SWING_HOME_MARGIN_MM = 10.0;                     // the top of the swing must stay at least this far (platform mm) below the home height

// ===== Screw directions (3 screws, radial, 120 degrees apart) =====
// Only used to SHOW the platform position on the page (nutsToPlatform).
// Seen from above: +X = direction of motor X, +Y = 90 degrees counter-clockwise from +X.
const float MOTOR_DIR_X[MOTOR_COUNT] = {1.0f, -0.5f, -0.5f};         // cos of the screw angle (0, 120, 240 degrees)
const float MOTOR_DIR_Y[MOTOR_COUNT] = {0.0f, 0.8660254f, -0.8660254f};   // sin of the screw angle

// ===== Move Z (type a distance on the page) =====
const float Z_MOVE_MIN_MM        = 1.0;                      // the smallest move we accept: 1 mm of PLATFORM Z (0.1 cm)
const float Z_ALIGN_TOLERANCE_MM = 0.5;                      // the 3 nuts must be within this distance of each other (level platform)

const int TOWARD_HOME   = HIGH;                              // direction pin level: go to the motor / limit switch
const int AWAY_FROM_HOME = LOW;                              // direction pin level: go away from the motor

// ===== Routine settings (you can change them from the web page) =====
volatile float         downDistanceMM = 100.0;               // first move down: 10 cm of PLATFORM Z from the home height (the maximum with 260 mm of nut travel is ~11.5 cm)
volatile float         swingMM        = 50.0;                // swing: 5 cm of PLATFORM Z (it must be <= Down - 10 mm)
volatile int           cycleCount     = 5;                   // 1 cycle = up + down
volatile unsigned long swingStepTimeUS = 1500;               // microseconds per step in the swing
volatile unsigned long moveStepTimeUS  = 1500;               // microseconds per step in the first move down and the return

const unsigned long PAUSE_BETWEEN_MOVES_MS = 0;              // pause between moves (0 = no pause)

// ===== Fixed speeds =====
const unsigned long START_STEP_TIME_US  = 4000;              // slow start of every ramp
const unsigned long HOMING_STEP_TIME_US = 2500;              // homing speed (slower: it hits the switch)
const unsigned long CHECK_STEP_TIME_US  = 3000;              // last slow move for the check
const int           PULSE_HIGH_US       = 3;                 // how long the step pin stays HIGH

// ===== Manual jog (hold a button on the page and the motor moves) =====
const unsigned long JOG_STEP_TIME_US = 2000;                 // final speed of a jog: 2000 us per step (= 20 mm/s). Bigger number = slower
const float         JOG_RAMP_MM      = 10.0;                 // the speed-up takes this distance: it starts slow (4000 us) and reaches full speed
const unsigned long JOG_TIMEOUT_MS   = 400;                  // if the page does not say "keep moving" for this time, the motor stops

// ===== Automatic speed-up (ramp) =====
const float RAMP_FRACTION = 0.30;                            // the ramp is 30% of the move...
const float RAMP_MIN_MM   = 5.0;                             // ...but never shorter than 5 mm
const float RAMP_MAX_MM   = 30.0;                            // ...and never longer than 30 mm

// ===== Safety / check =====
const float RELEASE_MM          = 8.0;                       // after leaving home, every switch must be free within this distance
const float CHECK_MARGIN_MM     = 10.0;                      // we stop 10 mm before home, then do the check
const float CHECK_WINDOW_MM     = 25.0;                      // max distance we look for the switch in the check
const float LOST_STEPS_TOLERANCE_MM = 2.0;                   // error bigger than this = lost steps

// ===== LED (the blue LED on the board, GPIO 2) =====
// Not connected to WiFi -> the LED BLINKS.   Connected to WiFi -> the LED stays ON (solid).
const unsigned long LED_BLINK_MS = 300;                      // blink speed when there is NO WiFi: 300 ms on, 300 ms off

// =====================================================================
// SHARED STATE (core 1 writes, core 0 reads)
// "volatile" = the value can change at any moment (from the other core),
// so the board must always read it again from memory.
// =====================================================================
// The phases of the routine
enum Phase { PH_IDLE = 0, PH_HOMING, PH_MOVE_DOWN, PH_UP, PH_DOWN, PH_RETURN, PH_CHECK, PH_DONE, PH_ERROR, PH_JOG, PH_MOVE_Z };

volatile int      phase        = PH_IDLE;                    // phase we are in now
volatile bool     homeIsKnown  = false;                      // true after a good homing
volatile int      currentCycle = 0;                          // cycle number now
volatile int      totalCycles  = 0;                          // how many cycles in this routine

volatile long     motorPosSteps[MOTOR_COUNT];                // position of each motor from home (in steps)
volatile long     signedSteps[MOTOR_COUNT];                  // + going away / - going to home, never reset
volatile uint32_t totalPulses[MOTOR_COUNT];                  // all pulses sent by each motor
volatile int      motorDir[MOTOR_COUNT];                     // last direction of each motor
volatile bool     motorIsMoving[MOTOR_COUNT];                // true while the motor gets pulses
volatile unsigned long commandedStepTimeUS = 0, realStepTimeUS = 0;  // step time we asked for / step time we got

// Commands that come from the web page or from Serial
volatile bool startRequested = false, homeRequested = false, stopRequested = false;
// Move Z (the page sends a distance; core 1 does the move)
volatile bool  zMoveRequested  = false;                      // true = the page asked for a Z move
volatile float zMoveRequestMM  = 0;                          // distance of PLATFORM Z in mm (+ = up, - = down)

// Manual jog (core 0 writes these when the page sends a jog message, core 1 reads them)
volatile int           jogRequest[MOTOR_COUNT]   = {0, 0, 0};   // what the page asks for each motor: +1 = away, -1 = closer, 0 = stop
volatile unsigned long jogLastPingMs[MOTOR_COUNT] = {0, 0, 0};  // time of the last "keep moving" message from the page

long plannedPosSteps = 0;                                    // position we planned (all motors together)
volatile float lastCycleRealS = 0;                           // real time of the last swing cycle in seconds (0 = none yet)
// Limit switch connection test (core 0 watches the 3 switches all the time)
volatile bool swSeenPressed[MOTOR_COUNT] = {false, false, false};   // this switch was seen PRESSED (stable for 10 ms)
volatile bool swSeenFree[MOTOR_COUNT]    = {false, false, false};   // this switch was seen FREE (stable for 10 ms)
const bool ALL_MOTORS[MOTOR_COUNT] = {true, true, true};     // list used to move all 3 motors at once

// Speeds (core 0 calculates them)
float motorSpeed[MOTOR_COUNT]     = {0, 0, 0};               // nut speed in mm/s (+ going away)
float motorPulseRate[MOTOR_COUNT] = {0, 0, 0};               // pulses per second
float platformVel[3] = {0, 0, 0};                           // platform speed x, y, z in mm/s (z: + going up)
bool  platformVelValid = false;                              // true when the speeds above can be trusted

// =====================================================================
// EVENT LOG (ring buffer: old lines are replaced by new ones; safe for both cores)
// =====================================================================
const int LOG_LINES = 50, LOG_LINE_SIZE = 160;               // keep 50 lines, max 160 characters each
char     logLines[LOG_LINES][LOG_LINE_SIZE];                 // the text of the lines
uint32_t logLineNumber[LOG_LINES];                           // the number of each line
volatile uint32_t logCounter = 0;                            // number of the last line written
portMUX_TYPE logLock = portMUX_INITIALIZER_UNLOCKED;         // "lock" so both cores do not write at the same time

// Write one line to Serial and to the web log (works like printf)
void logMessage(const char* format, ...) {
  char text[LOG_LINE_SIZE - 16];                             // the message (16 characters are kept for the time)
  va_list args;                                              // list of the extra values
  va_start(args, format);                                    // start reading the extra values
  vsnprintf(text, sizeof(text), format, args);               // build the text safely
  va_end(args);                                              // stop reading the extra values

  char line[LOG_LINE_SIZE];                                  // the final line: time + message
  unsigned long ms = millis();                               // time since power on, in ms
  snprintf(line, sizeof(line), "%lu.%lus %s", ms / 1000, (ms % 1000) / 100, text);  // example: "12.3s message"
  Serial.println(line);                                      // show it in the Serial Monitor

  portENTER_CRITICAL(&logLock);                              // lock: only this core can write now
  logCounter++;                                              // this is a new line number
  int slot = logCounter % LOG_LINES;                         // place in the ring buffer (old lines are overwritten)
  strncpy(logLines[slot], line, LOG_LINE_SIZE - 1);          // save the text
  logLines[slot][LOG_LINE_SIZE - 1] = 0;                     // make sure the text ends
  logLineNumber[slot] = logCounter;                          // save the line number
  portEXIT_CRITICAL(&logLock);                               // unlock
}

// =====================================================================
// SEGMENTS: every move leaves one row "expected vs done"
// =====================================================================
struct Segment {
  uint32_t id;                  // number of the segment
  char     name[18];            // name, for example "UP c3"
  float    expectedMM;          // distance we wanted for the NUT (-1 = not used: homing / check)
  float    expectedZMM;         // distance the PLATFORM should move in Z (-1 = not used)
  long     plannedSteps;        // steps we planned
  long     sentSteps;           // steps we really sent
  float    expectedTimeS;       // time we expected (-1 = not used)
  float    realTimeS;           // time it really took
  unsigned long maxLateUS;      // biggest delay in one step (jitter)
  bool     done;                // true = it finished well
};

const int MAX_SEGMENTS = 16;                                 // we keep the last 16 segments
Segment segments[MAX_SEGMENTS];                              // the saved segments
volatile uint32_t segmentCount = 0;                          // how many segments we closed so far
portMUX_TYPE segmentLock = portMUX_INITIALIZER_UNLOCKED;     // lock for the segments list

// The segment that is running now
volatile bool segmentOpen = false;                           // true while a segment is running
char          segmentName[18] = "";                          // its name
volatile float segmentExpectedMM = -1;                       // nut distance we want
volatile float segmentExpectedZMM = -1;                      // platform distance we expect
volatile long  segmentPlannedSteps = 0;                      // steps we plan
volatile long  segmentDoneSteps = 0;                         // steps done until now
float          segmentExpectedTimeS = -1;                    // time we expect
unsigned long  segmentStartMs = 0;                           // time when it started
volatile unsigned long segmentMaxLateUS = 0;                 // biggest delay until now

// Start a new segment
void startSegment(const char* name, float expectedMM, long plannedSteps, float expectedTimeS, float expectedZMM) {
  strncpy(segmentName, name, sizeof(segmentName) - 1);       // copy the name
  segmentName[sizeof(segmentName) - 1] = 0;                  // make sure the name ends
  segmentExpectedMM = expectedMM;                            // save the wanted nut distance
  segmentExpectedZMM = expectedZMM;                          // save the expected platform distance
  segmentPlannedSteps = plannedSteps;                        // save the planned steps
  segmentDoneSteps = 0;                                      // no steps done yet
  segmentExpectedTimeS = expectedTimeS;                      // save the expected time
  segmentMaxLateUS = 0;                                      // no delay yet
  segmentStartMs = millis();                                 // remember the start time
  segmentOpen = true;                                        // the segment is now running
}

// Close the running segment and save it in the list
void endSegment(bool finishedWell) {
  if (!segmentOpen) return;                                  // nothing to close
  segmentOpen = false;                                       // the segment is not running now
  for (int motor = 0; motor < MOTOR_COUNT; motor++) motorIsMoving[motor] = false;  // no motor is moving

  Segment seg;                                               // build the finished row
  seg.name[0] = 0;                                           // start with an empty name
  strncpy(seg.name, segmentName, sizeof(seg.name) - 1);      // copy the name
  seg.name[sizeof(seg.name) - 1] = 0;                        // make sure the name ends
  seg.expectedMM    = segmentExpectedMM;                     // wanted nut distance
  seg.expectedZMM   = segmentExpectedZMM;                    // expected platform distance
  seg.plannedSteps  = segmentPlannedSteps;                   // planned steps
  seg.sentSteps     = segmentDoneSteps;                      // steps really sent
  seg.expectedTimeS = segmentExpectedTimeS;                  // expected time
  seg.realTimeS     = (millis() - segmentStartMs) / 1000.0;  // real time in seconds
  seg.maxLateUS     = segmentMaxLateUS;                      // biggest delay
  seg.done          = finishedWell;                          // did it finish well?

  portENTER_CRITICAL(&segmentLock);                          // lock the list
  seg.id = segmentCount + 1;                                 // new segment number
  segments[segmentCount % MAX_SEGMENTS] = seg;               // save it (old ones are overwritten)
  segmentCount = segmentCount + 1;                           // one more segment
  portEXIT_CRITICAL(&segmentLock);                           // unlock

  if (seg.expectedMM >= 0)                                   // normal move: show expected vs done
    logMessage("SEG %lu %s: nut %.1f mm -> platform %.1f mm | sent %.1f mm (%ld steps) | %.1f s (exp %.1f) | jitter %lu us%s",
           (unsigned long)seg.id, seg.name, seg.expectedMM, seg.expectedZMM, seg.sentSteps / STEPS_PER_MM, seg.sentSteps,
           seg.realTimeS, seg.expectedTimeS, seg.maxLateUS, finishedWell ? "" : " | NOT FINISHED");
  else                                                       // homing or check: no expected distance
    logMessage("SEG %lu %s: %ld steps (%.1f mm) in %.1f s%s",
           (unsigned long)seg.id, seg.name, seg.sentSteps, seg.sentSteps / STEPS_PER_MM,
           seg.realTimeS, finishedWell ? "" : " | NOT FINISHED");
}

// =====================================================================
// ERROR / STOP
// =====================================================================
// Stop everything and stay here forever (you must restart the board)
void fail(const char* format, ...) {
  char text[120];                                            // the error message
  va_list args;                                              // list of the extra values
  va_start(args, format);                                    // start reading the extra values
  vsnprintf(text, sizeof(text), format, args);               // build the text safely
  va_end(args);                                              // stop reading the extra values

  for (int motor = 0; motor < MOTOR_COUNT; motor++) {        // for every motor...
    digitalWrite(STEP_PINS[motor], LOW);                     // ...stop the step pulses
    motorIsMoving[motor] = false;                            // ...and mark it as stopped
  }
  endSegment(false);                                         // close the segment as "not finished"
  phase = PH_ERROR;                                          // go to the error phase
  logMessage("*** ERROR: %s ***", text);                     // tell what happened
  logMessage("Motors stopped. Use 'Reset ESP32' on the page.");  // tell what to do
  while (true) delay(100);                                   // wait here forever
}

// Look for a stop request (from the web page or from Serial)
void checkStop() {
  if (stopRequested) { stopRequested = false; fail("Emergency stop (web)"); }   // STOP button pressed
  while (Serial.available()) {                               // while there are letters from Serial...
    char c = Serial.read();                                  // ...read one letter
    if (c == 'x' || c == 'X') fail("Emergency stop (Serial)");  // 'x' = emergency stop
  }
}

// =====================================================================
// LIMIT SWITCHES
// =====================================================================
// Is the switch of this motor pressed? (LOW = pressed because of the pull-up)
bool isLimitPressed(int motor) {
  if (digitalRead(LIMIT_PINS[motor]) == LOW) {               // it looks pressed...
    delay(5);                                                // ...wait 5 ms (to ignore bounce / noise)
    return digitalRead(LIMIT_PINS[motor]) == LOW;            // ...and check again
  }
  return false;                                              // not pressed
}

// Which switch is pressed first? Returns the motor number, or -1 if none
int firstPressedLimit() {
  for (int motor = 0; motor < MOTOR_COUNT; motor++) if (isLimitPressed(motor)) return motor;
  return -1;
}

// =====================================================================
// SPEED PROFILE (slow start - fast - slow end)
// "Step time" = microseconds between two steps. Bigger number = slower.
// =====================================================================
// Step time while speeding up. stepNumber = steps done in the ramp
unsigned long rampStepTime(long stepNumber, long rampSteps, unsigned long fastestTimeUS) {
  if (fastestTimeUS >= START_STEP_TIME_US || stepNumber >= rampSteps) return fastestTimeUS;  // no ramp needed
  return START_STEP_TIME_US -                                // start slow...
         ((START_STEP_TIME_US - fastestTimeUS) * (unsigned long)stepNumber / rampSteps);  // ...and get faster step by step
}

// Step time for the whole move: use the slower of "start ramp" and "end ramp"
unsigned long profileStepTime(long stepNumber, long totalSteps, long rampSteps, unsigned long fastestTimeUS) {
  unsigned long startTime = rampStepTime(stepNumber, rampSteps, fastestTimeUS);               // ramp at the start
  unsigned long endTime   = rampStepTime(totalSteps - stepNumber, rampSteps, fastestTimeUS);  // ramp at the end
  return (startTime > endTime) ? startTime : endTime;        // the bigger time (slower) wins
}

// How long (in mm) the ramp is for a move of this length
float calcRampDistanceMM(float distanceMM) {
  float ramp = distanceMM * RAMP_FRACTION;                   // 30% of the move
  if (ramp < RAMP_MIN_MM) ramp = RAMP_MIN_MM;                // not shorter than the minimum
  if (ramp > RAMP_MAX_MM) ramp = RAMP_MAX_MM;                // not longer than the maximum
  if (ramp * 2 > distanceMM) ramp = distanceMM / 2;          // two ramps must fit in the move
  return ramp;
}

// Calculate the total steps and the ramp steps for a move
void planMove(float distanceMM, long &totalSteps, long &rampSteps) {
  totalSteps = lroundf(distanceMM * STEPS_PER_MM);                         // mm -> steps
  rampSteps  = lroundf(calcRampDistanceMM(distanceMM) * STEPS_PER_MM);     // ramp mm -> steps
  if (rampSteps * 2 > totalSteps) rampSteps = totalSteps / 2;              // two ramps must fit
}

// How many seconds a move will take (we add all the step times)
float moveTimeS(float distanceMM, unsigned long fastestTimeUS) {
  long totalSteps, rampSteps;                                // the plan
  planMove(distanceMM, totalSteps, rampSteps);               // fill the plan
  float us = 0;                                              // total time in microseconds
  for (long k = 0; k < totalSteps; k++) us += profileStepTime(k, totalSteps, rampSteps, fastestTimeUS);  // add each step
  return us / 1e6;                                           // microseconds -> seconds
}

// =====================================================================
// PLATFORM GEOMETRY (how the nut position changes the platform height)
// The arm is a rigid bar from the nut up to the platform. Think of a right triangle:
//   hypotenuse     = the arm (ARM_LENGTH_MM, it never changes)
//   horizontal leg = HOME_OFFSET_MM + nut position (it gets longer when the nut moves away from home)
//   vertical leg   = height of the platform above the nut line
// Pythagoras: height = sqrt(arm^2 - horizontal^2).
// When the nut moves away the platform goes DOWN, but NOT in a straight proportion:
// near home the platform moves little per mm of nut, far from home it moves more.
// =====================================================================
// Height of the platform above the nut line, when the nut is nutMM from home
float armHeightMM(float nutMM) {
  float horizontal = HOME_OFFSET_MM + nutMM;                 // horizontal leg of the triangle
  float squared = ARM_LENGTH_MM * ARM_LENGTH_MM - horizontal * horizontal;   // arm^2 - horizontal^2
  return squared > 0 ? sqrtf(squared) : 0;                   // vertical leg (never negative)
}

// How many mm the platform is BELOW its home height when the nuts are at nutMM
float platformDropMM(float nutMM) { return armHeightMM(0) - armHeightMM(nutMM); }

// The opposite: where must the nuts be so the platform is dropMM below its home height?
float nutForDropMM(float dropMM) {
  float height = armHeightMM(0) - dropMM;                    // vertical leg we want
  if (height < 0) height = 0;                                // the platform cannot go below the nut line
  return sqrtf(ARM_LENGTH_MM * ARM_LENGTH_MM - height * height) - HOME_OFFSET_MM;   // horizontal leg minus the home offset
}

// Mm of platform per mm of nut at this position (the "ratio"; it is NOT constant)
float platformRatio(float nutMM) {
  float height = armHeightMM(nutMM);                         // vertical leg
  return height > 1 ? (HOME_OFFSET_MM + nutMM) / height : 99;   // slope of the triangle
}

// =====================================================================
// PLATFORM POSITION (only to SHOW it on the page)
// The 3 screws are radial, 120 degrees apart, and the platform stays level (it only goes up and down).
// Each arm is a rigid bar (ARM_LENGTH_MM) from its nut to the platform, so from the 3 nut positions
// we can calculate where the platform is (Pythagoras in 3D).
// =====================================================================

// Forward: the 3 nut positions (mm from home) -> platform x, y (mm from the center) and height above the nut line.
// It only makes sense if the platform is level. Returns false if the numbers do not make a valid position.
bool nutsToPlatform(const float nut[MOTOR_COUNT], float &x, float &y, float &heightMM) {
  float nutX[MOTOR_COUNT], nutY[MOTOR_COUNT];                // each nut as a point on the floor plan
  for (int motor = 0; motor < MOTOR_COUNT; motor++) {
    float reach = HOME_OFFSET_MM + nut[motor];               // distance from the center to the nut
    nutX[motor] = reach * MOTOR_DIR_X[motor];
    nutY[motor] = reach * MOTOR_DIR_Y[motor];
  }
  // The platform point is at the same distance (the arm) from the 3 nuts. Subtract the equation of
  // nut 0 from the other two and we get two straight-line equations: a11*x + a12*y = b1, a21*x + a22*y = b2
  float a11 = 2 * (nutX[1] - nutX[0]), a12 = 2 * (nutY[1] - nutY[0]);
  float a21 = 2 * (nutX[2] - nutX[0]), a22 = 2 * (nutY[2] - nutY[0]);
  float b1 = nutX[1] * nutX[1] + nutY[1] * nutY[1] - nutX[0] * nutX[0] - nutY[0] * nutY[0];
  float b2 = nutX[2] * nutX[2] + nutY[2] * nutY[2] - nutX[0] * nutX[0] - nutY[0] * nutY[0];
  float det = a11 * a22 - a12 * a21;
  if (fabsf(det) < 1.0f) return false;                       // the 3 nuts are in a line: no answer
  x = (b1 * a22 - a12 * b2) / det;
  y = (a11 * b2 - a21 * b1) / det;
  float dx = x - nutX[0], dy = y - nutY[0];
  float heightSquared = ARM_LENGTH_MM * ARM_LENGTH_MM - dx * dx - dy * dy;   // vertical leg, squared
  if (heightSquared < 0) return false;
  heightMM = sqrtf(heightSquared);
  return true;
}

// Average nut position of the 3 motors, in mm from home
float averageNutMM() {
  return (motorPosSteps[0] + motorPosSteps[1] + motorPosSteps[2]) / (float)MOTOR_COUNT / STEPS_PER_MM;
}

// Check that the Down height is possible (the nuts must not pass the end of the travel).
// If not, "why" has the reason.
bool downIsValid(float downMM, char* why, size_t size) {
  float furthestNutMM = MAX_TRAVEL_MM - TRAVEL_SAFETY_MM;    // the furthest nut position we allow
  float maxDownMM = platformDropMM(furthestNutMM);           // so this is the lowest the platform can go
  if (downMM > maxDownMM) {
    snprintf(why, size, "Down %.0f mm is too much: the nuts would pass %.0f mm. Maximum Down = %.0f mm of platform Z.", downMM, furthestNutMM, maxDownMM);
    return false;
  }
  return true;
}

// Check the Z routine settings (Down and Swing are PLATFORM mm). Returns true if they are OK.
bool settingsAreValid(char* why, size_t size) {
  float downMM = downDistanceMM, swing = swingMM;            // copy them (they are volatile)
  if (!downIsValid(downMM, why, size)) return false;
  float maxSwing = downMM - SWING_HOME_MARGIN_MM;            // the top of the swing must stay below home
  if (maxSwing < 0) maxSwing = 0;
  if (swing > maxSwing) {
    snprintf(why, size, "Swing %.0f mm is too big for Down %.0f mm: the top of the swing would reach home. Use Swing <= %.0f mm.", swing, downMM, maxSwing);
    return false;
  }
  return true;
}

// How far the platform can still go UP and DOWN from where it is now (PLATFORM mm). false = home is not known.
// Same limits that Move Z uses: up stops CHECK_MARGIN_MM before home, down stops TRAVEL_SAFETY_MM before the end of the travel.
bool zRangeMM(float &maxUpMM, float &maxDownMM) {
  maxUpMM = 0; maxDownMM = 0;
  if (!homeIsKnown) return false;
  float nowDropMM = platformDropMM(averageNutMM());                          // how far below the home height the platform is now
  maxUpMM   = nowDropMM - platformDropMM(CHECK_MARGIN_MM);                   // up: the nuts stop CHECK_MARGIN_MM before home
  maxDownMM = platformDropMM(MAX_TRAVEL_MM - TRAVEL_SAFETY_MM) - nowDropMM;  // down: the nuts stop before the end of the travel
  if (maxUpMM < 0) maxUpMM = 0;
  if (maxDownMM < 0) maxDownMM = 0;
  return true;
}

// Estimated time of one Z routine cycle (up + down) with the current settings, in seconds. -1 = settings not valid.
float swingCycleEstimateS() {
  char why[160];
  if (!settingsAreValid(why, sizeof(why))) return -1;
  float downMM = downDistanceMM, amplitudeMM = swingMM;                      // copy them (they are volatile)
  float bottomNutMM = nutForDropMM(downMM);                                  // nut position at the bottom of the swing
  float topNutMM    = nutForDropMM(downMM - amplitudeMM);                    // nut position at the top of the swing
  return 2 * moveTimeS(bottomNutMM - topNutMM, swingStepTimeUS) + 2 * PAUSE_BETWEEN_MOVES_MS / 1000.0;
}

// Core 0 calls this all the time: it remembers if every switch was seen FREE and seen PRESSED.
// A switch needs both to pass the connection test (a cut wire looks like a free switch and is never seen PRESSED).
void updateSwitchTest() {
  static uint8_t sameCount[MOTOR_COUNT] = {0, 0, 0};         // how many reads in a row gave the same level
  static int     lastLevel[MOTOR_COUNT] = {0, 0, 0};         // level of the last read
  for (int motor = 0; motor < MOTOR_COUNT; motor++) {
    int level = digitalRead(LIMIT_PINS[motor]);
    if (level == lastLevel[motor]) { if (sameCount[motor] < 255) sameCount[motor]++; }
    else { lastLevel[motor] = level; sameCount[motor] = 0; }
    if (sameCount[motor] == 5) {                             // stable for ~10 ms: not noise
      if (level == LOW) swSeenPressed[motor] = true; else swSeenFree[motor] = true;
    }
  }
}

// =====================================================================
// ONE STEP (with live data)
// =====================================================================
// Set the direction of one motor
void setDirection(int motor, int direction) {
  motorDir[motor] = direction;                               // remember it (for the web page)
  digitalWrite(DIR_PINS[motor], direction);                  // set the direction pin
}

// Give one step pulse to all motors marked "true" in the list
void sendStep(const bool active[MOTOR_COUNT], unsigned long stepTimeUS) {
  unsigned long startUS = micros();                          // time when this step starts
  for (int motor = 0; motor < MOTOR_COUNT; motor++) if (active[motor]) digitalWrite(STEP_PINS[motor], HIGH);  // pulse ON
  delayMicroseconds(PULSE_HIGH_US);                          // keep it ON for a very short time
  for (int motor = 0; motor < MOTOR_COUNT; motor++) if (active[motor]) digitalWrite(STEP_PINS[motor], LOW);   // pulse OFF
  delayMicroseconds(stepTimeUS - PULSE_HIGH_US);             // wait the rest of the step time

  // Live data (for the web page)
  for (int motor = 0; motor < MOTOR_COUNT; motor++) {
    motorIsMoving[motor] = active[motor];                    // mark if this motor moved
    if (!active[motor]) continue;                            // not moving: go to the next motor
    int sign = (motorDir[motor] == AWAY_FROM_HOME) ? 1 : -1; // +1 going away, -1 going to home
    totalPulses[motor] = totalPulses[motor] + 1;             // count one more pulse
    signedSteps[motor] = signedSteps[motor] + sign;          // add or subtract one step
    motorPosSteps[motor] = motorPosSteps[motor] + sign;      // update the position
  }
  unsigned long realUS = micros() - startUS;                 // how long this step really took
  commandedStepTimeUS = stepTimeUS;                          // save the time we asked for
  realStepTimeUS = realUS;                                   // save the real time
  if (realUS > stepTimeUS && (realUS - stepTimeUS) > segmentMaxLateUS) segmentMaxLateUS = realUS - stepTimeUS;  // save the biggest delay
}

// =====================================================================
// Go toward home: every motor stops at ITS switch (or when it reaches maxMM)
// =====================================================================
void goTowardHome(float maxMM, unsigned long stepTimeUS, bool useRamp, long stepsDone[MOTOR_COUNT], bool atLimit[MOTOR_COUNT]) {
  long maxSteps  = lroundf(maxMM * STEPS_PER_MM);            // max steps we are allowed to do
  long rampSteps = useRamp ? lroundf(RAMP_MAX_MM * STEPS_PER_MM) : 0;  // ramp steps (0 = no ramp)
  bool active[MOTOR_COUNT];                                  // which motors still move

  for (int motor = 0; motor < MOTOR_COUNT; motor++) {
    stepsDone[motor] = 0;                                    // no steps yet
    atLimit[motor]   = isLimitPressed(motor);                // maybe it is already on the switch
    active[motor]    = !atLimit[motor];                      // if it is on the switch, it does not move
    if (atLimit[motor]) motorPosSteps[motor] = 0;            // on the switch = position 0
    setDirection(motor, TOWARD_HOME);                        // direction: toward home
  }
  delay(5);                                                  // let the driver read the direction

  long stepNumber = 0;                                       // steps done by the group
  while (true) {
    bool anyMoving = false;                                  // does any motor still need to move?
    for (int motor = 0; motor < MOTOR_COUNT; motor++) {
      if (!active[motor]) continue;                          // this motor is finished: skip it
      if (isLimitPressed(motor)) {                           // the switch is pressed
        active[motor] = false;                               // stop this motor
        atLimit[motor] = true;                               // remember it found the switch
        motorPosSteps[motor] = 0;                            // position = 0
        logMessage("Motor %s: switch pressed (%ld steps), waiting for the others", AXIS_NAMES[motor], stepsDone[motor]);
        continue;
      }
      if (stepsDone[motor] >= maxSteps) {                    // it did the max distance...
        active[motor] = false;                               // ...stop this motor
        logMessage("Motor %s: max distance reached without touching the switch", AXIS_NAMES[motor]);
        continue;
      }
      anyMoving = true;                                      // this motor still needs to move
    }
    if (!anyMoving) break;                                   // all motors are finished: leave the loop

    sendStep(active, rampStepTime(stepNumber, rampSteps, stepTimeUS));  // one step for the active motors
    for (int motor = 0; motor < MOTOR_COUNT; motor++) if (active[motor]) stepsDone[motor]++;  // count the steps
    stepNumber++;                                            // one more step for the group
    segmentDoneSteps = stepNumber;                           // update the live data
    checkStop();                                             // look for a stop request
  }
}

// =====================================================================
// 1) HOMING (find the zero position)
//    Step A: look at every switch: which motors are already at home?
//    Step B: send ONLY the motors that are not at home to their switches
//    Step C: when all 3 switches are pressed, the position is 0
// =====================================================================
void doHoming() {
  phase = PH_HOMING;                                         // we are in the homing phase
  homeIsKnown = false;                                       // we do not know home until this finishes well

  // Step A: read the 3 switches and tell which motors are already at home
  int motorsAtHome = 0;                                      // how many motors are already on their switch
  char states[48] = "";                                      // text like "X=PRESSED Y=free Z=PRESSED"
  int statesLength = 0;                                      // how many characters we wrote in "states"
  for (int motor = 0; motor < MOTOR_COUNT; motor++) {
    bool atHome = isLimitPressed(motor);                     // pressed switch = this motor is at home
    if (atHome) motorsAtHome++;                              // count it
    logMessage("Motor %s: %s", AXIS_NAMES[motor], atHome ? "already at home (switch pressed)" : "NOT at home (switch free)");
    statesLength += snprintf(states + statesLength, sizeof(states) - statesLength, "%s=%s ", AXIS_NAMES[motor], atHome ? "PRESSED" : "free");
  }
  logMessage("PRE-CHECK switches: %s", states);              // one line with the 3 switches

  if (motorsAtHome == MOTOR_COUNT) {                         // Step B (nothing to do): all motors are at home
    logMessage("HOMING: all %d motors are already at home. No homing move needed.", MOTOR_COUNT);
    for (int motor = 0; motor < MOTOR_COUNT; motor++) motorPosSteps[motor] = 0;   // on the switch = position 0
  } else {                                                   // Step B: some motors must go to home
    logMessage("HOMING: %d motor(s) go to their switches, %d already at home...", MOTOR_COUNT - motorsAtHome, motorsAtHome);
    long stepsDone[MOTOR_COUNT];                             // steps done by each motor
    bool atLimit[MOTOR_COUNT];                               // did each motor find its switch?
    startSegment("HOMING", -1, 0, -1, -1);                       // open a segment for this move
    goTowardHome(HOMING_MAX_MM, HOMING_STEP_TIME_US, true, stepsDone, atLimit);  // only the motors NOT at home move
    endSegment(true);                                        // close the segment
    for (int motor = 0; motor < MOTOR_COUNT; motor++) {
      if (!atLimit[motor])                                   // this motor did not find its switch
        fail("Motor %s did not find its switch in %.0f mm (switch/cable problem, motor has no torque or is stuck)",
              AXIS_NAMES[motor], HOMING_MAX_MM);
    }
  }
  plannedPosSteps = 0;                                       // Step C: we are at home: position 0
  homeIsKnown = true;                                        // now we know where home is
  logMessage("HOME OK: all 3 switches pressed. Position = 0 mm.");
}

// =====================================================================
// Move the 3 motors together
// =====================================================================
void moveTogether(const char* name, float distanceMM, int direction, unsigned long fastestTimeUS) {
  long totalSteps, rampSteps;                                // the plan
  planMove(distanceMM, totalSteps, rampSteps);               // fill the plan

  // Where will we finish? (steps from home)
  long target = plannedPosSteps + (direction == AWAY_FROM_HOME ? totalSteps : -totalSteps);
  if (target < 0 || target > lroundf(MAX_TRAVEL_MM * STEPS_PER_MM))  // outside the allowed travel?
    fail("Move outside the useful travel (target %.1f mm, range 0-%.0f mm)",
          target / STEPS_PER_MM, MAX_TRAVEL_MM);

  long releaseSteps = lroundf(RELEASE_MM * STEPS_PER_MM);    // steps we give the switches to become free
  bool leavingHome  = (plannedPosSteps <= releaseSteps && direction == AWAY_FROM_HOME);   // true = we start on (or very near) the switches and go away
  long releasedAtStep[MOTOR_COUNT];                          // step number where each switch became free (-1 = still pressed)
  for (int motor = 0; motor < MOTOR_COUNT; motor++) releasedAtStep[motor] = -1;
  if (leavingHome) logMessage("Leaving home: all %d motors move away from their switches...", MOTOR_COUNT);

  // How much the PLATFORM should move in Z for this nut move (Pythagoras)
  float expectedZMM = fabsf(platformDropMM(target / STEPS_PER_MM) - platformDropMM(plannedPosSteps / STEPS_PER_MM));
  startSegment(name, distanceMM, totalSteps, moveTimeS(distanceMM, fastestTimeUS), expectedZMM);  // open a segment
  for (int motor = 0; motor < MOTOR_COUNT; motor++) setDirection(motor, direction);  // same direction for all
  delay(5);                                                  // let the drivers read the direction

  for (long k = 0; k < totalSteps; k++) {                    // do every step
    sendStep(ALL_MOTORS, profileStepTime(k, totalSteps, rampSteps, fastestTimeUS));  // one step for all motors
    segmentDoneSteps = k + 1;                                // update the live data
    checkStop();                                             // look for a stop request

    if (leavingHome && k < releaseSteps) {                   // we are still leaving the switches
      for (int motor = 0; motor < MOTOR_COUNT; motor++)      // quick look at each switch (no delay, so the steps stay on time)
        if (releasedAtStep[motor] < 0 && digitalRead(LIMIT_PINS[motor]) == HIGH) releasedAtStep[motor] = k + 1;  // free now: save the step
      continue;                                              // do not use the slow check in this window
    }
    if (leavingHome && k == releaseSteps) {                  // the window ended: every switch must be free now
      int stuck = -1;                                        // first motor whose switch is still pressed
      for (int motor = 0; motor < MOTOR_COUNT; motor++) {
        if (isLimitPressed(motor)) {                         // still pressed
          logMessage("Motor %s: switch STILL PRESSED after %.1f mm", AXIS_NAMES[motor], RELEASE_MM);
          if (stuck < 0) stuck = motor;
        } else {                                             // free
          if (releasedAtStep[motor] < 0) releasedAtStep[motor] = k + 1;   // it became free at the last moment
          logMessage("Motor %s: switch released after %.1f mm", AXIS_NAMES[motor], releasedAtStep[motor] / STEPS_PER_MM);
        }
      }
      if (stuck >= 0)                                        // at least one switch did not release: stop
        fail("Motor %s: the switch was NOT released after %.0f mm (motor does not turn or switch is shorted)",
              AXIS_NAMES[stuck], RELEASE_MM);
      continue;                                              // all good: keep moving away
    }
    int pressed = firstPressedLimit();                       // is any switch pressed?
    if (pressed >= 0)                                        // yes: this is NOT normal
      fail("Motor %s: switch pressed by surprise at %.1f mm from home (lost steps or noise)",
            AXIS_NAMES[pressed], (plannedPosSteps + (direction == AWAY_FROM_HOME ? k : -k)) / STEPS_PER_MM);
  }
  plannedPosSteps = target;                                  // we arrived: save the new position
  endSegment(true);                                          // close the segment
}

// Move the 3 motors so the PLATFORM ends dropMM below its home height.
// The nut distance is calculated with the arm geometry.
void moveToDrop(const char* name, float dropMM, unsigned long fastestTimeUS) {
  float targetNutMM = nutForDropMM(dropMM);                  // where the nuts must be
  float nowNutMM = plannedPosSteps / STEPS_PER_MM;           // where the nuts are now
  float distanceMM = fabsf(targetNutMM - nowNutMM);          // how far the nuts must move
  if (distanceMM < 0.1) return;                              // already there
  moveTogether(name, distanceMM, targetNutMM > nowNutMM ? AWAY_FROM_HOME : TOWARD_HOME, fastestTimeUS);
}

// =====================================================================
// 3) SWING (up and down many times)
// =====================================================================
void swingZ(float downMM, float amplitudeMM, int cycles, unsigned long stepTimeUS) {
  float bottomNutMM = nutForDropMM(downMM);                  // nut position at the bottom of the swing
  float topNutMM    = nutForDropMM(downMM - amplitudeMM);    // nut position at the top of the swing
  // Estimated time of one cycle (up + down + pauses)
  float cycleTimeS = 2 * moveTimeS(bottomNutMM - topNutMM, stepTimeUS) + 2 * PAUSE_BETWEEN_MOVES_MS / 1000.0;
  logMessage("SWING: platform %.0f mm up/down (nut %.1f <-> %.1f mm) | cycle ~%.1f s | %d cycles", amplitudeMM, bottomNutMM, topNutMM, cycleTimeS, cycles);

  char name[18];                                             // name of each segment
  totalCycles = cycles;                                      // save the total for the web page
  for (int cycle = 1; cycle <= cycles; cycle++) {
    currentCycle = cycle;                                    // save the cycle number
    unsigned long cycleStartMs = millis();                   // start time of this cycle (to measure the real frequency)
    phase = PH_UP;                                           // phase: going up
    snprintf(name, sizeof(name), "UP c%d", cycle);           // name, for example "UP c3"
    moveToDrop(name, downMM - amplitudeMM, stepTimeUS);      // platform up: it ends (down - swing) below home
    delay(PAUSE_BETWEEN_MOVES_MS);                           // optional pause

    phase = PH_DOWN;                                         // phase: going down
    snprintf(name, sizeof(name), "DOWN c%d", cycle);         // name, for example "DOWN c3"
    moveToDrop(name, downMM, stepTimeUS);                    // platform down again: back to the "down" height
    delay(PAUSE_BETWEEN_MOVES_MS);                           // optional pause
    lastCycleRealS = (millis() - cycleStartMs) / 1000.0;     // real time of this cycle (up + down)
  }
}

// =====================================================================
// 4) RETURN + CHECK
// =====================================================================
void returnAndCheck(unsigned long stepTimeUS) {
  phase = PH_RETURN;                                         // phase: returning
  logMessage("RETURN to home...");
  float distanceMM = plannedPosSteps / STEPS_PER_MM - CHECK_MARGIN_MM;  // go home, but stop 10 mm before it
  if (distanceMM > 0.5) moveTogether("RETURN", distanceMM, TOWARD_HOME, stepTimeUS);  // do the fast return

  phase = PH_CHECK;                                          // phase: checking
  long stepsDone[MOTOR_COUNT];                               // steps done by each motor
  bool atLimit[MOTOR_COUNT];                                 // did each motor find its switch?
  startSegment("CHECK", -1, 0, -1, -1);                          // open a segment
  goTowardHome(CHECK_WINDOW_MM, CHECK_STEP_TIME_US, false, stepsDone, atLimit);  // slow move to the switches
  endSegment(true);                                          // close the segment

  long expectedSteps = lroundf(CHECK_MARGIN_MM * STEPS_PER_MM);  // steps we expect (the 10 mm margin)
  bool allGood = true;                                       // stays true if no motor lost steps
  for (int motor = 0; motor < MOTOR_COUNT; motor++) {
    if (!atLimit[motor])                                     // the switch was not found
      fail("Motor %s did not find the switch during the check (lost more than %.0f mm)",
            AXIS_NAMES[motor], CHECK_WINDOW_MM - CHECK_MARGIN_MM);
    float errorMM = (stepsDone[motor] - expectedSteps) / STEPS_PER_MM;  // difference between real and expected
    logMessage("Motor %s: error %+.2f mm", AXIS_NAMES[motor], errorMM);
    if (fabsf(errorMM) > LOST_STEPS_TOLERANCE_MM) allGood = false;      // error too big
  }
  plannedPosSteps = 0;                                       // we are at home again
  if (allGood) logMessage("CHECK OK: no noticeable lost steps.");
  else         logMessage("WARNING: steps were lost. Lower the speed or raise Vref.");
}

// =====================================================================
// 5) MOVE THE PLATFORM IN Z BY A DISTANCE YOU CHOOSE (from the web page)
//    You type a distance in cm and press "Up" or "Down". The 3 nuts move together (same speed,
//    with a ramp at the start and at the end), so the platform goes exactly that many PLATFORM mm
//    up or down from where it is now. The nut distance comes from the arm geometry (Pythagoras).
//    - It does NOT go home first and it does NOT come back: the platform stays where you leave it.
//    - It needs home to be known (the motors have no encoder) and the 3 nuts at the same position.
//    - Up stops at least CHECK_MARGIN_MM before the switches; down stops before the end of the travel.
//    - The speed is the "us/step moves" setting of the page.
// =====================================================================
// Is this Z move possible from where the nuts are now? moveMM = PLATFORM mm (+ = up, - = down).
// If not, "why" has the reason (it starts with "NOT moved").
bool zMoveIsValid(float moveMM, char* why, size_t size) {
  if (!(fabsf(moveMM) >= Z_MOVE_MIN_MM)) {                   // too small (also catches "not a number")
    snprintf(why, size, "NOT moved. The distance is too small: the minimum is %.1f cm.", Z_MOVE_MIN_MM / 10.0f);
    return false;
  }
  if (!homeIsKnown) {
    snprintf(why, size, "NOT moved. Home is not known (there is no encoder): press HOME only first.");
    return false;
  }
  for (int motor = 0; motor < MOTOR_COUNT; motor++) {
    if (jogRequest[motor] != 0) { snprintf(why, size, "NOT moved. A jog button is held: release it first."); return false; }
  }
  long lowSteps = motorPosSteps[0], highSteps = motorPosSteps[0];   // the 3 nuts must be at the same position
  for (int motor = 1; motor < MOTOR_COUNT; motor++) {
    long position = motorPosSteps[motor];
    if (position < lowSteps) lowSteps = position;
    if (position > highSteps) highSteps = position;
  }
  if ((highSteps - lowSteps) > lroundf(Z_ALIGN_TOLERANCE_MM * STEPS_PER_MM)) {
    snprintf(why, size, "NOT moved. The 3 nuts are not at the same position (X %.1f, Y %.1f, Z %.1f mm): press HOME only first.",
             motorPosSteps[0] / STEPS_PER_MM, motorPosSteps[1] / STEPS_PER_MM, motorPosSteps[2] / STEPS_PER_MM);
    return false;
  }

  float nowDropMM    = platformDropMM(averageNutMM());                          // how far below the home height the platform is now
  float maxUpMM      = nowDropMM - platformDropMM(CHECK_MARGIN_MM);             // up: the nuts stop CHECK_MARGIN_MM before home
  float maxDownMM    = platformDropMM(MAX_TRAVEL_MM - TRAVEL_SAFETY_MM) - nowDropMM;   // down: the nuts stop before the end of the travel
  if (maxUpMM < 0) maxUpMM = 0;
  if (maxDownMM < 0) maxDownMM = 0;
  if (moveMM > maxUpMM) {
    snprintf(why, size, "NOT moved. Up %.1f cm is too much: the nuts must stay at least %.0f mm from home. From here the maximum up is %.1f cm.",
             moveMM / 10.0f, CHECK_MARGIN_MM, maxUpMM / 10.0f);
    return false;
  }
  if (-moveMM > maxDownMM) {
    snprintf(why, size, "NOT moved. Down %.1f cm is too much: the nuts would pass %.0f mm. From here the maximum down is %.1f cm.",
             -moveMM / 10.0f, MAX_TRAVEL_MM - TRAVEL_SAFETY_MM, maxDownMM / 10.0f);
    return false;
  }
  return true;
}

// Move the platform in Z by moveMM (PLATFORM mm: + = up, - = down). Runs on core 1.
void zMoveRoutine(float moveMM) {
  char why[200];
  if (!zMoveIsValid(moveMM, why, sizeof(why))) { logMessage("%s", why); return; }   // check again: things may have changed since the page asked

  plannedPosSteps = lroundf(averageNutMM() * STEPS_PER_MM);  // where the nuts are now (jog and earlier moves do not leave it up to date)
  float startNutMM   = plannedPosSteps / STEPS_PER_MM;
  float targetDropMM = platformDropMM(startNutMM) - moveMM;  // up = less drop, down = more drop
  unsigned long moveTimeUS = moveStepTimeUS;                 // copy (it is volatile)
  logMessage("Z MOVE: platform %.1f cm %s | nuts %.1f -> %.1f mm | %lu us/step",
             fabsf(moveMM) / 10.0f, moveMM > 0 ? "UP" : "DOWN", startNutMM, nutForDropMM(targetDropMM), moveTimeUS);

  phase = PH_MOVE_Z;
  moveToDrop(moveMM > 0 ? "Z UP" : "Z DOWN", targetDropMM, moveTimeUS);   // the 3 nuts together, with ramp
  phase = PH_DONE;
  logMessage("Z MOVE finished: nuts at %.1f mm | platform %.1f mm below the home height.",
             plannedPosSteps / STEPS_PER_MM, platformDropMM(plannedPosSteps / STEPS_PER_MM));
}


// =====================================================================
// MANUAL JOG (core 1)
// You HOLD a button on the web page and the motor moves. Rules:
//   - It starts slowly and speeds up (ramp), so the motor never "jumps".
//   - It stops when you release the button.
//   - The page repeats "keep moving" many times per second. If these messages
//     stop for JOG_TIMEOUT_MS (page closed, WiFi lost), the motor stops by itself.
//   - "Closer" (toward home) also stops when its limit switch is pressed.
//   - "Away" also stops at the end of the useful travel (only when home is known).
//   - You can hold buttons of different motors at the same time. Each motor has its own ramp.
// =====================================================================
// Is any jog button held now? (the page asked for a movement)
bool anyJogRequest() {
  for (int motor = 0; motor < MOTOR_COUNT; motor++) if (jogRequest[motor] != 0) return true;
  return false;
}

// Runs while at least one jog button is held. It ends when all motors are stopped and no button is held.
void runJog() {
  const long rampSteps   = lroundf(JOG_RAMP_MM * STEPS_PER_MM);    // steps of the speed-up
  const long maxPosSteps = lroundf(MAX_TRAVEL_MM * STEPS_PER_MM);  // end of the useful travel, in steps
  int           moving[MOTOR_COUNT]     = {0, 0, 0};   // what each motor does now: +1 away, -1 closer, 0 stopped
  int           blockedDir[MOTOR_COUNT] = {0, 0, 0};   // direction that is blocked until you release the button
  long          jogSteps[MOTOR_COUNT]   = {0, 0, 0};   // steps since the motor started (the ramp uses this)
  unsigned long nextStepUS[MOTOR_COUNT] = {0, 0, 0};   // time when the next step is due
  unsigned long lastStepUS[MOTOR_COUNT] = {0, 0, 0};   // time of the last step (to measure the real step time)

  // Stop one motor and write one log line
  auto stopMotor = [&](int motor, const char* reason) {
    moving[motor] = 0;                                       // the motor does not move now
    motorIsMoving[motor] = false;                            // tell the web page
    logMessage("JOG Motor %s stopped (%s): %ld steps = %.1f mm", AXIS_NAMES[motor], reason, jogSteps[motor], jogSteps[motor] / STEPS_PER_MM);
  };

  phase = PH_JOG;                                            // the page shows "JOG" and blocks the other buttons
  while (true) {
    unsigned long nowMs = millis();                          // time now in ms
    if (stopRequested) {                                     // STOP button (or OTA update)
      stopRequested = false;
      for (int motor = 0; motor < MOTOR_COUNT; motor++) jogRequest[motor] = 0;   // cancel every jog
    }

    bool anyMoving = false, anyRequest = false;
    for (int motor = 0; motor < MOTOR_COUNT; motor++) {
      int wanted = jogRequest[motor];                        // what the page wants for this motor
      bool timedOut = false;                                 // true if the page stopped sending messages
      if (wanted != 0 && (long)(nowMs - jogLastPingMs[motor]) > (long)JOG_TIMEOUT_MS) {   // no "keep moving" for too long
        jogRequest[motor] = 0; wanted = 0; timedOut = true;  // safety: cancel this jog
      }
      if (wanted == 0) blockedDir[motor] = 0;                // button released: the block is over
      else if (wanted == blockedDir[motor]) wanted = 0;      // this direction is blocked: ignore it quietly while the button is held

      if (wanted != moving[motor]) {                         // the motor must change what it does
        if (moving[motor] != 0) stopMotor(motor, timedOut ? "no signal from the page" : "button released");   // stop it first
        if (wanted != 0) {                                   // start the motor
          if (wanted < 0 && isLimitPressed(motor)) {         // closer, but it is already on its switch
            motorPosSteps[motor] = 0;                        // on the switch = position 0
            blockedDir[motor] = wanted;                      // block this direction until the button is released
            logMessage("JOG Motor %s: already at its limit switch, it cannot go closer", AXIS_NAMES[motor]);
          } else if (wanted > 0 && homeIsKnown && motorPosSteps[motor] >= maxPosSteps) {   // away, but it is at the end of the travel
            blockedDir[motor] = wanted;
            logMessage("JOG Motor %s: end of the useful travel (%.0f mm), it cannot go further", AXIS_NAMES[motor], MAX_TRAVEL_MM);
          } else {                                           // all good: start with the slow ramp
            setDirection(motor, wanted > 0 ? AWAY_FROM_HOME : TOWARD_HOME);   // set the direction pin
            moving[motor] = wanted;                          // the motor is moving now
            jogSteps[motor] = 0;                             // the ramp starts from zero
            lastStepUS[motor] = 0;                           // no last step yet
            nextStepUS[motor] = micros() + 500;              // first step after 0.5 ms (time for the driver to read the direction)
            logMessage("JOG Motor %s: %s (speeds up over %.0f mm)%s", AXIS_NAMES[motor], wanted > 0 ? "AWAY" : "CLOSER", JOG_RAMP_MM,
                       homeIsKnown ? "" : " | home unknown: no travel limit");
          }
        }
      }
      if (moving[motor] != 0) anyMoving = true;              // this motor is moving
      if (jogRequest[motor] != 0) anyRequest = true;         // this button is still held
    }
    if (!anyMoving && !anyRequest) break;                    // nothing to do: leave the jog

    unsigned long nowUS = micros();                          // time now in us
    for (int motor = 0; motor < MOTOR_COUNT; motor++) {
      if (moving[motor] == 0) continue;                      // stopped motor: skip it
      if ((long)(nowUS - nextStepUS[motor]) < 0) continue;   // it is not time for the next step yet
      if (moving[motor] < 0 && digitalRead(LIMIT_PINS[motor]) == LOW && isLimitPressed(motor)) {   // closer: the switch is pressed
        motorPosSteps[motor] = 0;                            // on the switch = position 0
        blockedDir[motor] = -1;                              // block "closer" until the button is released
        stopMotor(motor, "limit switch pressed");
        continue;
      }
      if (moving[motor] > 0 && homeIsKnown && motorPosSteps[motor] >= maxPosSteps) {   // away: end of the travel
        blockedDir[motor] = 1;                               // block "away" until the button is released
        stopMotor(motor, "end of the useful travel");
        continue;
      }
      digitalWrite(STEP_PINS[motor], HIGH);                  // one step pulse ON
      delayMicroseconds(PULSE_HIGH_US);                      // keep it ON for a very short time
      digitalWrite(STEP_PINS[motor], LOW);                   // pulse OFF

      motorIsMoving[motor] = true;                           // live data for the web page
      totalPulses[motor] = totalPulses[motor] + 1;           // count one more pulse
      signedSteps[motor] = signedSteps[motor] + moving[motor];       // + going away / - going closer
      motorPosSteps[motor] = motorPosSteps[motor] + moving[motor];   // update the position
      jogSteps[motor]++;                                     // one more step in this jog

      unsigned long period = rampStepTime(jogSteps[motor], rampSteps, JOG_STEP_TIME_US);   // time to the next step (slow first, then faster)
      commandedStepTimeUS = period;                          // for the web page
      if (lastStepUS[motor] != 0) realStepTimeUS = nowUS - lastStepUS[motor];   // for the web page
      lastStepUS[motor] = nowUS;
      nextStepUS[motor] = nextStepUS[motor] + period;        // plan the next step
      if ((long)(nowUS - nextStepUS[motor]) > (long)period) nextStepUS[motor] = nowUS + period;   // we were very late: do not "catch up" with fast steps
    }
  }
  phase = PH_IDLE;                                           // the jog is finished
}

// =====================================================================
// ROUTINES (they start from the web page)
// =====================================================================
// Only go to home
void homeRoutine() {
  doHoming();                                                // find home
  phase = PH_DONE;                                           // finished
  logMessage("Home ready.");
}

// Full routine: check/go home -> platform down -> swing -> return -> check
// Down and Swing are PLATFORM mm (the nut distance is calculated from the geometry).
void fullRoutine() {
  // Check the settings one more time (the page already checks them when you press Start)
  char why[160];
  if (!settingsAreValid(why, sizeof(why))) { logMessage("NOT started: %s", why); return; }

  // Copy the settings: they cannot change in the middle of the routine
  float downMM = downDistanceMM, swingAmplitudeMM = swingMM;   // both in PLATFORM mm
  int cycles = cycleCount;
  unsigned long swingTimeUS = swingStepTimeUS, moveTimeUS = moveStepTimeUS;

  currentCycle = 0;                                          // no cycle yet
  lastCycleRealS = 0;                                        // no real cycle time yet
  totalCycles = cycles;                                      // total for the web page
  logMessage("Z ROUTINE (platform mm): down %.0f | swing %.0f | %d cycles | %lu/%lu us", downMM, swingAmplitudeMM, cycles, moveTimeUS, swingTimeUS);
  logMessage("Nut positions: down = %.1f mm | top of the swing = %.1f mm", nutForDropMM(downMM), nutForDropMM(downMM - swingAmplitudeMM));

  doHoming();                                                // 1) check the switches, send only the motors that are not at home
  phase = PH_MOVE_DOWN;                                      // 2) all 3 motors at home: first move down (platform goes down)
  moveToDrop("MOVE DOWN", downMM, moveTimeUS);
  swingZ(downMM, swingAmplitudeMM, cycles, swingTimeUS);     // 3) swing up and down
  returnAndCheck(moveTimeUS);                                // 4) return and check

  currentCycle = 0;                                          // reset the cycle number
  phase = PH_DONE;                                           // finished
  logMessage("Z ROUTINE finished.");
}

// =====================================================================
// LED (core 0)  — WiFi status:  NO WiFi = blinking  |  WiFi connected = solid ON
// =====================================================================
unsigned long ledTimer = 0;                                  // time of the last LED change
volatile bool ledIsOn = false;                               // true while the LED is on (the page shows it too)

void updateLed() {
  if (WiFi.status() == WL_CONNECTED) {                       // connected to a WiFi network
    if (!ledIsOn) { ledIsOn = true; digitalWrite(LED_PIN, HIGH); }   // solid ON
    return;
  }
  unsigned long now = millis();                              // NOT connected: blink
  if (now - ledTimer >= LED_BLINK_MS) {
    ledTimer = now;                                          // remember the time
    ledIsOn = !ledIsOn;                                      // change the LED state
    digitalWrite(LED_PIN, ledIsOn ? HIGH : LOW);
  }
}

// =====================================================================
// SPEEDS (core 0, every 100 ms)
// =====================================================================
void measureSpeeds() {
  static unsigned long lastTime = 0;                         // time of the last measure ("static" = keeps its value)
  static long     lastSignedSteps[MOTOR_COUNT];              // signed steps at the last measure
  static uint32_t lastPulses[MOTOR_COUNT];                   // pulses at the last measure
  unsigned long now = millis();                              // time now
  if (lastTime == 0) {                                       // first time: only save the start values
    lastTime = now;
    for (int motor = 0; motor < MOTOR_COUNT; motor++) { lastSignedSteps[motor] = signedSteps[motor]; lastPulses[motor] = totalPulses[motor]; }
    return;
  }
  if (now - lastTime < 100) return;                          // measure only every 100 ms
  float seconds = (now - lastTime) / 1000.0;                 // time since the last measure, in seconds
  lastTime = now;                                            // remember this time

  float sum = 0;                                             // sum of the 3 motor speeds
  for (int motor = 0; motor < MOTOR_COUNT; motor++) {
    long steps = signedSteps[motor];                         // steps now
    uint32_t pulses = totalPulses[motor];                    // pulses now
    float speed = (steps - lastSignedSteps[motor]) / STEPS_PER_MM / seconds;  // mm per second
    float rate  = (pulses - lastPulses[motor]) / seconds;    // pulses per second
    motorSpeed[motor]     = 0.4 * speed + 0.6 * motorSpeed[motor];      // smooth the value (less jumping)
    motorPulseRate[motor] = 0.4 * rate  + 0.6 * motorPulseRate[motor];  // smooth the value
    lastSignedSteps[motor] = steps;                          // save for the next time
    lastPulses[motor] = pulses;                              // save for the next time
    sum += motorSpeed[motor];                                // add to the sum
  }
  // Platform speed x, y, z: we calculate the platform position from the 3 nuts (a level platform is assumed)
  // and we divide the change by the time.
  float nutNow[MOTOR_COUNT];
  for (int motor = 0; motor < MOTOR_COUNT; motor++) nutNow[motor] = motorPosSteps[motor] / STEPS_PER_MM;
  static float lastPlatform[3] = {0, 0, 0};                  // platform position at the last measure
  static bool  lastPlatformOk = false;
  float platformNow[3];
  bool  platformOk = nutsToPlatform(nutNow, platformNow[0], platformNow[1], platformNow[2]);
  if (platformOk && lastPlatformOk) {
    for (int axis = 0; axis < 3; axis++) platformVel[axis] = 0.4 * ((platformNow[axis] - lastPlatform[axis]) / seconds) + 0.6 * platformVel[axis];   // smooth
    platformVelValid = true;
  } else {
    platformVelValid = false;
  }
  lastPlatformOk = platformOk;
  for (int axis = 0; axis < 3; axis++) lastPlatform[axis] = platformNow[axis];
  (void)sum;
}

// =====================================================================
// WEB PAGE (Ground Station style)
// This is a normal web page saved inside the program (PROGMEM = flash memory).
// The ESP32 sends it to your browser when you open http://IP/
// Tip: the comments below are also sent to the browser. You can delete
// them if you want the page to load a little faster.
// =====================================================================
const char WEB_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ESP32 - Platform Panel - UAV Accurate Oscilating Platform Landing</title>
<style>
/* ---------- COLORS (change them here) ---------- */
:root{--bg:#050d1a;--panel:#0a1a2f;--border:#12406b;--cyan:#38d6ff;--green:#2ee59d;--blue:#3b4cb8;--red:#d62f3f;--text:#cfe8ff;--muted:#6f8fb0;--amber:#ffb020}
/* all boxes: padding and border are inside the width */
*{box-sizing:border-box}
/* the page uses the full window height */
html,body{height:100%}
/* page: dark background, small monospace font, column layout, no scroll */
body{margin:0;background:var(--bg);color:var(--text);font-family:Consolas,"Courier New",monospace;font-size:12px;display:flex;flex-direction:column;overflow:hidden}
/* top bar */
header{flex:none;margin:8px 8px 0;padding:6px 14px;border:1px solid var(--border);border-radius:8px;background:var(--panel);display:flex;flex-wrap:wrap;align-items:center;gap:10px}
/* main title */
h1{margin:0;font-size:17px;color:var(--green);letter-spacing:1px}
/* main area: two columns */
main{flex:1;min-height:0;display:grid;grid-template-columns:1.2fr 1fr;gap:8px;margin:8px}
/* one column: boxes one under the other */
.col{display:flex;flex-direction:column;gap:8px;min-width:0;min-height:0;overflow-y:auto}
/* the small boxes keep their size; if the window is too short the column scrolls (only the big boxes can shrink) */
.col>fieldset{flex-shrink:0}
.col>fieldset.fill{flex-shrink:1}
/* a box with a title (fieldset) */
fieldset{margin:0;border:1px solid var(--border);border-radius:6px;background:var(--panel);padding:2px 10px 8px;min-width:0;min-height:0}
/* a box that grows to fill the free space */
fieldset.fill{display:flex;flex-direction:column;overflow:hidden;flex:1}
/* a box that grows a bit more than the others */
fieldset.bigger{flex:1.3;min-height:230px}
/* the title of a box */
legend{color:var(--cyan);font-weight:bold;padding:0 6px}
/* buttons */
.btn{background:var(--blue);color:#fff;border:0;padding:5px 11px;border-radius:4px;cursor:pointer;font-family:inherit;font-size:12px}
/* button gets brighter when the mouse is over it */
.btn:hover{filter:brightness(1.2)}
/* red button (STOP) */
.btn.red{background:var(--red)}
/* amber button (RESET) */
.btn.amber{background:#a86b00}
/* a disabled button (the jog buttons while a routine runs) */
.btn:disabled{opacity:.4;cursor:not-allowed;filter:none}
/* jog button: no scroll gestures and no text selection, so a long touch works as "hold" */
.jogBtn{touch-action:none;user-select:none;-webkit-user-select:none;min-width:92px;padding:7px 12px}
/* a jog button that is held right now */
.btn.held{filter:brightness(1.5);outline:1px solid var(--cyan)}
/* text colors: ok = green, bad = red, warn = amber, muted = gray, cyan = light blue */
.ok{color:var(--green)}.bad{color:#ff5a5a}.warn{color:var(--amber)}.muted{color:var(--muted)}.cyan{color:var(--cyan)}
/* tables */
table{border-collapse:collapse;width:100%}
/* table cells: small space, line under each row, text to the right */
td,th{padding:2px 6px;border-bottom:1px solid #12304f;text-align:right;white-space:nowrap}
/* table header: cyan, stays on top when you scroll */
th{color:var(--cyan);font-weight:normal;position:sticky;top:0;background:var(--panel)}
/* first column: text to the left */
td:first-child,th:first-child{text-align:left}
/* a box with its own scroll bar */
.scroll{overflow:auto;flex:1;min-height:0}
/* LED circle (gray when off) */
.led{display:inline-block;width:12px;height:12px;border-radius:50%;background:#33415a;vertical-align:middle}
/* LED on = yellow with glow */
.led.on{background:#ffd23f;box-shadow:0 0 8px #ffd23f}
/* small status square */
.square{display:inline-block;width:12px;height:12px;border-radius:2px;background:var(--green)}
/* square colors */
.square.warn{background:var(--amber)}.square.red{background:var(--red)}.square.muted{background:#33415a}
/* progress bar background */
.bar{height:8px;background:#0c2440;border-radius:4px;overflow:hidden;margin:3px 0}
/* progress bar color and start width */
.bar>div{height:100%;background:var(--green);width:0%}
/* one line with text on the left and on the right */
.row{display:flex;justify-content:space-between;align-items:center;gap:8px;padding:2px 0}
/* small help text */
.hint{color:var(--muted);margin-top:4px;font-size:11px;line-height:1.3}
/* black text box (log and terminal) */
pre{margin:0;background:#030912;color:var(--green);padding:6px 8px;overflow:auto;white-space:pre-wrap;word-break:break-word;font-size:11px;flex:1;min-height:40px}
/* one chart line: name + chart + button */
.chartRow{display:flex;align-items:stretch;gap:8px;margin:3px 0;flex:1;min-height:30px}
/* an expanded chart is 3 times taller */
.chartRow.big{flex:3}
/* axis name */
.chartRow b{width:54px;align-self:center}
/* Expand button in the middle */
.chartRow button{align-self:center}
/* the box where the chart is drawn */
.chartBox{position:relative;flex:1;min-width:0;background:#030912;border:1px solid #12304f;border-radius:3px}
/* the drawing area fills the box */
.chartBox canvas{position:absolute;left:0;top:0;width:100%;height:100%}
/* number input boxes */
input{background:#030912;color:var(--green);border:1px solid var(--border);border-radius:3px;padding:2px 5px;font-family:inherit;font-size:12px;width:76px}
/* drop-down list (circle direction) */
select{background:#030912;color:var(--green);border:1px solid var(--border);border-radius:3px;padding:2px 5px;font-family:inherit;font-size:12px}
/* labels next to the inputs */
label{display:inline-block;margin:2px 8px 2px 0}
/* pop-up window (hidden at the start) */
#modal{display:none;position:fixed;top:60px;left:6%;width:min(640px,90%);background:#07162a;border:1px solid var(--cyan);border-radius:6px;box-shadow:0 8px 30px #000;z-index:9}
/* pop-up title bar */
#modal .head{display:flex;justify-content:space-between;padding:8px 12px;background:#0d2b4d;color:#cfe8ff}
/* pop-up text area */
#modal pre{height:260px;flex:none}
/* pop-up tab buttons */
.tabs{padding:6px 10px;display:flex;gap:6px;flex-wrap:wrap}
/* small screens (phone): one column and the page can scroll */
@media(max-width:1000px),(max-height:620px){
 body{overflow:auto;height:auto;display:block}
 main{grid-template-columns:1fr;display:flex;flex-direction:column}
 fieldset.fill{overflow:visible}.scroll{max-height:260px}pre{height:200px;flex:none}.chartRow{min-height:80px}
}
/* compact rows (Z box): everything on a few wrapped lines */
.zrow{display:flex;flex-wrap:wrap;align-items:center;gap:4px 10px;margin:5px 0}
.zrow label{display:inline-flex;align-items:center;gap:4px;margin:0}
.zrow input{width:58px}
/* the answer of the ESP32 */
#message{line-height:1.3}
/* small button */
.btn.sm{padding:3px 8px;font-size:11px;white-space:nowrap}
/* manual jog: one cell per motor, side by side (they wrap on a phone) */
.jogGrid{display:grid;grid-template-columns:repeat(auto-fit,minmax(172px,1fr));gap:4px 8px;margin-top:4px}
.jogCell{display:flex;flex-wrap:wrap;align-items:center;gap:4px}
.jogCell b{width:14px}
.jogCell .jogBtn{min-width:0;padding:6px 9px}
.jogInfo{flex-basis:100%;font-size:11px}
fieldset.fill{min-height:110px}
</style></head><body>
<!-- ---------- TOP BAR ---------- -->
<header>
 <h1>ESP32 PANEL &middot; UAV ACCURATE LANDING IN OSCILLATING PLATFORMS </h1>
 <span id="statusText" class="ok">[CONNECTING]</span>      <!-- connection and health text -->
 <span style="flex:1"></span>                               <!-- empty space that pushes the buttons to the right -->
 <button class="btn" onclick="sendCommand('home')">&#8962; HOME only</button>          <!-- only go to home -->
 <button class="btn red" onclick="sendCommand('stop')">&#9632; STOP</button>           <!-- emergency stop -->
 <button class="btn amber" onclick="sendCommand('restart')">&#8635; Reset ESP32</button>   <!-- software reset of the ESP32 (always visible) -->
</header>
<main>
<!-- ---------- LEFT COLUMN ---------- -->
<div class="col">
 <!-- status of the routine (one compact box) -->
 <fieldset><legend>Status</legend>
  <div class="row"><span>PHASE: <b id="phaseText" class="cyan">-</b> <span id="cycleText" class="muted"></span></span><span>Segment: <b id="segName">-</b> <span id="segInfo" class="muted"></span></span><span>HOME: <b id="homeText">-</b></span></div>
  <div class="bar"><div id="progressBar"></div></div>   <!-- progress of the segment -->
  <div class="row"><span>Step time cmd / real: <b id="stepTimes">-</b></span><span>Max jitter: <b id="lateMax">-</b></span></div>
 </fieldset>
 <!-- Z axis: routine, settings and "move the platform" in 3 compact lines (pass the mouse over a name to see what it means) -->
 <fieldset><legend>Z axis &middot; routine and move</legend>
  <div class="zrow">
   <button class="btn routineBtn" onclick="sendCommand('start')">&#9654; Z routine</button>
   <label title="Z routine: how far the PLATFORM goes down from the home height before the swing (mm).">Down mm <input id="inDown"></label>
   <label title="Z routine: platform mm up and down.">Swing mm <input id="inSwing"></label>
   <label title="Z routine: number of cycles (1 cycle = up + down).">Cycles <input id="inCycles"></label>
   <label title="Speed of the swing: microseconds per step. Smaller = faster (800 is the minimum).">&micro;s routine <input id="inSwingTime"></label>
   <label title="Speed of the first move down, the return and the Move Z buttons: microseconds per step.">&micro;s moves <input id="inMoveTime"></label>
   <button class="btn" onclick="applySettings()">Apply</button>
  </div>
  <div class="zrow" style="padding-top:5px;border-top:1px solid #12304f" title="The platform moves exactly that far in Z from where it is now. It needs HOME known and the 3 nuts at the same position.">
   <b>Move Z:</b>
   <label title="How far the PLATFORM moves in Z, in cm (decimals are OK: 2.5).">cm <input id="inZMove" type="number" value="10" min="0.1" step="0.5"></label>
   <button class="btn routineBtn" onclick="zMove(1)">&#9650; Up</button>
   <button class="btn routineBtn" onclick="zMove(-1)">&#9660; Down</button>
   <span title="How far the platform can still go from where it is now. Move Z refuses anything bigger.">Available: &#9650; <b id="zUpText" class="cyan">-</b> | &#9660; <b id="zDownText" class="cyan">-</b></span>
  </div>
  <div class="zrow">
   <span>Cycle est: <b id="cycleEstText" class="cyan">-</b></span><span>Last real: <b id="cycleRealText" class="cyan">-</b></span>
   <span id="message" class="muted"></span>
  </div>
 </fieldset>
 <!-- manual jog + limit switch test in ONE box: hold a button and the motor moves -->
 <fieldset><legend>Manual jog &middot; limit switches</legend>
  <div class="jogGrid">
   <div class="jogCell"><b>X</b><button class="btn jogBtn" data-motor="0" data-dir="-1">&#9664; Closer</button><button class="btn jogBtn" data-motor="0" data-dir="1">Away &#9654;</button><div id="jogInfo0" class="jogInfo muted">-</div></div>
   <div class="jogCell"><b>Y</b><button class="btn jogBtn" data-motor="1" data-dir="-1">&#9664; Closer</button><button class="btn jogBtn" data-motor="1" data-dir="1">Away &#9654;</button><div id="jogInfo1" class="jogInfo muted">-</div></div>
   <div class="jogCell"><b>Z</b><button class="btn jogBtn" data-motor="2" data-dir="-1">&#9664; Closer</button><button class="btn jogBtn" data-motor="2" data-dir="1">Away &#9654;</button><div id="jogInfo2" class="jogInfo muted">-</div></div>
  </div>
  <div class="row" style="margin-top:4px"><span class="hint" style="margin:0">Hold a button to move. Switch test: a switch is OK after it was seen free and pressed once (press each one by hand; a cut wire never shows pressed).</span><button class="btn sm" onclick="sendCommand('swtest')">Restart test</button></div>
 </fieldset>
 <!-- log text -->
 <fieldset class="fill"><legend>Console</legend><pre id="logBox"></pre></fieldset>
</div>
<!-- ---------- RIGHT COLUMN ---------- -->
<div class="col">
 <!-- WiFi and board info -->
 <fieldset><legend>Master Node Telecom</legend>
  <div class="row"><span>LINK: <b id="linkText" class="ok">-</b></span><span>IP: <b id="ipText">-</b> | Ping: <b id="pingText">-</b></span></div>
  <div class="row"><span>Network: <b id="ssidText">-</b> (<span id="rssiText">-</span> dBm)</span><span>Uptime: <b id="uptimeText">-</b></span></div>
  <div class="row"><span>Heap: <b id="heapText">-</b></span><span>Chip temp: <b id="tempText">-</b></span><span>LED: <span id="ledDot" class="led"></span></span></div>
 </fieldset>
 <!-- one line per motor -->
 <fieldset><legend>Sub-Nodes Health Matrix</legend><div id="healthList"></div></fieldset>
 <!-- speeds table -->
 <fieldset><legend>Speeds and pulses</legend>
  <div class="scroll" style="flex:none"><table id="speedTable"></table></div>
 </fieldset>
 <!-- 3 charts -->
 <fieldset class="fill"><legend>Trajectory Tracking (nut positions and platform height)</legend>
  <div class="chartRow"><b>Axis X</b><div class="chartBox"><canvas id="chart0"></canvas></div><button class="btn" onclick="toggleBig(0)">Expand</button></div>
  <div class="chartRow"><b>Axis Y</b><div class="chartBox"><canvas id="chart1"></canvas></div><button class="btn" onclick="toggleBig(1)">Expand</button></div>
  <div class="chartRow"><b>Axis Z</b><div class="chartBox"><canvas id="chart2"></canvas></div><button class="btn" onclick="toggleBig(2)">Expand</button></div>
  <div class="chartRow"><b>Plat. Z</b><div class="chartBox"><canvas id="chart3"></canvas></div><button class="btn" onclick="toggleBig(3)">Expand</button></div>
 </fieldset>
</div>
</main>
<!-- ---------- POP-UP WINDOW (Inspect Data) ---------- -->
<div id="modal">
 <div class="head"><span id="modalTitle">Interactive Packet Terminal</span><button class="btn red" onclick="closeModal()">X</button></div>
 <div class="tabs">
  <button class="btn" onclick="switchTab('motor')">[ motor ]</button>
  <button class="btn" onclick="switchTab('pulses')">[ pulses ]</button>
  <button class="btn" onclick="switchTab('switch')">[ switch ]</button>
  <button class="btn" onclick="switchTab('system')">[ system ]</button>
 </div>
 <pre id="modalText"></pre>
</div>
<script>
// Short helper: find an element on the page by its id
const byId = id => document.getElementById(id);
// Phase names. The number from the ESP32 is the position in this list
const PHASES = ['IDLE','HOMING','MOVE DOWN','UP','DOWN','RETURN','CHECK','DONE','ERROR','JOG','Z MOVE'];
// lastLogNumber = number of the last log line we already show
// failCount     = how many times in a row the ESP32 did not answer
// settingsLoaded= true after we filled the settings boxes once
// lastData      = the last data package from the ESP32
// latency       = how many ms the last answer took
// motorIndex    = motor shown in the pop-up window
// currentTab    = tab shown in the pop-up window
let lastPhase = 0, lastLogNumber = 0, failCount = 0, settingsLoaded = false, lastData = null, latency = 0, motorIndex = 0, currentTab = 'motor';
// posHistory = last positions of each motor (for the charts)
const posHistory = [[],[],[],[]], MAX_HISTORY = 200;
// Format a number with n decimals (shows "-" if it is not a number)
const fmt = (value, decimals) => (value === null || value === undefined || isNaN(value)) ? '-' : Number(value).toFixed(decimals);

// Show the answer of the ESP32 under the settings: red = it did not start / not allowed, amber = a warning, green = ok
function showMessage(text) {
  const box = byId('message');
  box.textContent = text;
  box.className = /^(NOT started|NOT moved|Busy|Jog not|You cannot|Unknown)/.test(text) ? 'bad' : (/NOT valid/.test(text) ? 'warn' : 'ok');
}
// Send a command to the ESP32 (start, home, stop, restart)
async function sendCommand(command) {
  if (command === 'stop') stopAllJogs();                                // STOP also cancels every jog button
  // Ask "are you sure?" before starting the routine
  if (command.startsWith('start') && !confirm('Check the power switch and that nothing is in the way. Start?')) return;
  if (command === 'restart' && !confirm('Reset the ESP32? The motors stop and the position is lost (there is no encoder): press HOME again after the reset.')) return;
  try { const answer = await fetch('/cmd?c=' + command); showMessage(await answer.text()); if (command === 'restart') settingsLoaded = false; } catch (e) {}   // after a reset the settings boxes are filled again
}
// Send the new settings to the ESP32
async function applySettings() {
  const query = 'down=' + byId('inDown').value + '&swing=' + byId('inSwing').value + '&cycles=' + byId('inCycles').value + '&swingtime=' + byId('inSwingTime').value + '&movetime=' + byId('inMoveTime').value;
  try { const answer = await fetch('/settings?' + query); showMessage(await answer.text()); settingsLoaded = false; } catch (e) {}
}
// Move the platform in Z. sign: +1 = up, -1 = down. The distance comes from the box (cm); the ESP32 gets platform mm
async function zMove(sign) {
  const cm = parseFloat(byId('inZMove').value);
  if (isNaN(cm) || cm <= 0) { showMessage('NOT moved. Type a distance in cm (bigger than 0).'); return; }
  try { const answer = await fetch('/zmove?d=' + (sign * cm * 10).toFixed(1)); showMessage(await answer.text()); } catch (e) {}
}
// ---------- MANUAL JOG (hold a button to move one motor) ----------
// jogHeld = for each motor whose button is held: the button and the timer that keeps sending "keep moving"
const jogHeld = {};
// Send a jog message to the ESP32. dir: 1 = away, -1 = closer, 0 = stop
async function sendJog(motor, dir) {
  try {
    const answer = await (await fetch('/jog?m=' + motor + '&d=' + dir, { cache: 'no-store' })).text();
    if (answer !== 'OK') showMessage(answer);          // show only problems, not every "OK"
  } catch (e) {}
}
// A jog button was pressed: move now, and repeat "keep moving" every 120 ms while it is held
function jogDown(event) {
  const button = event.currentTarget, motor = button.dataset.motor, dir = button.dataset.dir;
  event.preventDefault();
  if (button.disabled || jogHeld[motor]) return;                        // not allowed now, or this motor already has a button held
  button.setPointerCapture(event.pointerId);                            // we get the release even if the mouse or finger leaves the button
  button.classList.add('held');
  sendJog(motor, dir);
  jogHeld[motor] = { button: button, timer: setInterval(() => sendJog(motor, dir), 120) };
}
// A jog button was released: stop the motor now
function jogUp(event) {
  const button = event.currentTarget, motor = button.dataset.motor, held = jogHeld[motor];
  if (!held || held.button !== button) return;                          // this button was not the one that is held
  clearInterval(held.timer); delete jogHeld[motor];
  button.classList.remove('held');
  sendJog(motor, 0);
  setTimeout(() => { if (!jogHeld[motor]) sendJog(motor, 0); }, 150);   // send "stop" a second time, in case the first one arrived before a late "keep moving"
}
// Stop every jog (STOP button, window hidden, or the buttons were disabled)
function stopAllJogs() {
  for (const motor in jogHeld) {
    clearInterval(jogHeld[motor].timer); jogHeld[motor].button.classList.remove('held'); delete jogHeld[motor];
    sendJog(motor, 0);
  }
}
// Make one chart bigger or smaller
function toggleBig(index) {
  byId('chart' + index).closest('.chartRow').classList.toggle('big');
  setTimeout(() => { for (let k = 0; k < 4; k++) drawChart(k); }, 0);   // draw again after the size changed
}
// Draw the chart of one motor
function drawChart(index) {
  const canvas = byId('chart' + index), g = canvas.getContext('2d'), w = canvas.width = canvas.clientWidth, h = canvas.height = canvas.clientHeight;
  g.clearRect(0, 0, w, h);                                              // clean the chart
  const values = posHistory[index].filter(v => v !== null);             // only real numbers
  let min = values.length ? Math.min(...values) : -1, max = values.length ? Math.max(...values) : 1;  // lowest and highest value
  if (max - min < 1) { max += 0.5; min -= 0.5; }                        // do not let the range be too small
  g.strokeStyle = '#12304f'; g.setLineDash([3, 4]);                     // gray dashed lines
  for (let k = 1; k < 4; k++) { const y = h * k / 4; g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke(); }  // 3 grid lines
  g.setLineDash([]); g.strokeStyle = '#2ee59d'; g.lineWidth = 2; g.beginPath();  // green solid line for the data
  let penDown = false;                                                  // false = next point starts a new line
  posHistory[index].forEach((value, k) => {
    if (value === null) { penDown = false; return; }                    // no data: break the line
    const x = w * k / (MAX_HISTORY - 1), y = h - 6 - (h - 12) * (value - min) / (max - min);  // point position on the screen
    if (!penDown) { g.moveTo(x, y); penDown = true; } else g.lineTo(x, y);
  });
  g.stroke();                                                           // draw the line
  g.fillStyle = '#6f8fb0'; g.font = '10px Consolas,monospace';          // text style
  g.fillText('Max: ' + max.toFixed(1) + ' mm', 4, 11); g.fillText('Min: ' + min.toFixed(1) + ' mm', 4, h - 3);  // max and min labels
}
// Put the new data from the ESP32 on the page
function updatePage(info) {
  lastData = info;                                                      // save it for other functions
  const isError = info.phase === 8;                                     // phase 8 = ERROR
  byId('statusText').className = isError ? 'bad' : 'ok';
  byId('statusText').textContent = '[' + (isError ? 'FAULT' : 'ONLINE') + '] | Health: [' + (isError ? 'STOPPED' : 'HEALTHY') + '] (' + latency + 'ms)';
  byId('phaseText').textContent = PHASES[info.phase] || '?';
  byId('phaseText').className = isError ? 'bad' : (info.phase === 0 || info.phase === 7 ? 'ok' : 'warn');
  byId('cycleText').textContent = info.cycleTotal > 0 && info.cycle > 0 ? ('Cycle ' + info.cycle + '/' + info.cycleTotal) : '';
  byId('homeText').textContent = info.home ? 'OK' : 'no home'; byId('homeText').className = info.home ? 'ok' : 'warn';
  const seg = info.seg;                                                 // the segment that is running
  byId('segName').textContent = seg.name || '-';
  byId('segInfo').textContent = seg.planned > 0 ? (Math.round(100 * Math.min(1, seg.done / seg.planned)) + ' %') : (seg.open ? (seg.done + ' steps') : '');
  byId('progressBar').style.width = (seg.planned > 0 ? Math.min(100, 100 * seg.done / seg.planned) : 0) + '%';
  byId('stepTimes').textContent = info.cmdTime + ' / ' + info.realTime + ' µs';
  byId('lateMax').textContent = seg.late + ' µs';
  byId('ipText').textContent = info.ip || '-'; byId('pingText').textContent = latency + ' ms';
  byId('linkText').textContent = info.ssid ? '[ESP ACTIVE / HEALTHY]' : '[NO WIFI]';
  byId('ssidText').textContent = info.ssid || '-'; byId('rssiText').textContent = info.rssi;
  byId('uptimeText').textContent = info.uptime + ' s'; byId('heapText').textContent = info.heap + ' B'; byId('tempText').textContent = fmt(info.temp, 1) + ' °C (approx)';
  byId('ledDot').className = 'led' + (info.led ? ' on' : '');
  // Move Z: how far the platform can still go from where it is now
  byId('zUpText').textContent = info.zRange ? fmt(info.zUp / 10, 1) + ' cm' : 'HOME first';
  byId('zDownText').textContent = info.zRange ? fmt(info.zDown / 10, 1) + ' cm' : 'HOME first';
  // Z routine: cycle time and frequency (estimate from the settings, and the last real cycle)
  byId('cycleEstText').textContent = info.cycleEst > 0 ? (fmt(info.cycleEst, 1) + ' s = ' + fmt(1 / info.cycleEst, 3) + ' Hz') : 'settings not valid';
  byId('cycleRealText').textContent = info.cycleReal > 0 ? (fmt(info.cycleReal, 1) + ' s = ' + fmt(1 / info.cycleReal, 3) + ' Hz') : '-';
  let health = '', table = '<tr><th>Axis</th><th>Pos mm</th><th>Nut speed mm/s</th><th>pulses/s (Hz)</th><th>total pulses</th><th>dir</th><th>limit</th></tr>';
  info.motors.forEach((motor, i) => {
    const state = motor.moving ? 'MOVING' : (motor.limit ? 'AT LIMIT' : 'IDLE');           // text for the motor state
    const colorClass = motor.moving ? '' : (motor.limit ? 'warn' : 'muted');                // color for the square
    health += '<div class="row"><span>&bull; Motor ' + motor.axis + ' (driver ' + (i + 1) + ')</span><span class="' + (motor.moving ? 'ok' : (motor.limit ? 'warn' : 'muted')) + '">[' + state + ']</span><button class="btn" onclick="openModal(' + i + ')">Inspect Data</button><span class="square ' + colorClass + '"></span></div>';
    table += '<tr><td>' + motor.axis + '</td><td>' + (fmt(motor.pos, 2) + (info.home ? '' : '*')) + '</td><td>' + fmt(motor.speed, 2) + '</td><td>' + fmt(motor.rate, 0) + '</td><td>' + motor.pulses + '</td><td>' + (motor.dir > 0 ? 'AWAY' : 'HOME') + '</td><td>' + (motor.limit ? '<span class=warn>PRESSED</span>' : 'free') + '</td></tr>';
    posHistory[i].push(motor.pos); if (posHistory[i].length > MAX_HISTORY) posHistory[i].shift(); drawChart(i);   // save the position and draw the chart
  });
  // 4th chart: platform height (calculated from the 3 nut positions)
  posHistory[3].push(info.fk ? info.zAbs : null); if (posHistory[3].length > MAX_HISTORY) posHistory[3].shift(); drawChart(3);
  // Manual jog box: the buttons work only when no routine is running. Also show position and switch of each motor.
  const jogAllowed = (info.phase === 0 || info.phase === 7 || info.phase === 9);   // IDLE, DONE or JOG
  if (!jogAllowed) stopAllJogs();                                       // a routine started or an error happened: release every button
  document.querySelectorAll('.jogBtn').forEach(button => { button.disabled = !jogAllowed; });
  const startAllowed = (info.phase === 0 || info.phase === 7);          // IDLE or DONE: a routine can start
  document.querySelectorAll('.routineBtn').forEach(button => { button.disabled = !startAllowed; });
  info.motors.forEach((motor, i) => {
    let test;                                                           // result of the connection test (seen free AND pressed)
    if (motor.swP && motor.swF) test = '<span class="ok" title="Seen free and pressed: connection OK">&#10003; OK</span>';
    else if (motor.swF) test = '<span class="warn" title="Seen free, never pressed. A cut wire looks like a free switch: press it by hand once.">press it</span>';
    else if (motor.swP) test = '<span class="warn" title="Pressed so far. Release it once to finish. If it never releases: wire shorted to GND or switch stuck.">release it</span>';
    else test = '<span class="muted">reading...</span>';
    byId('jogInfo' + i).innerHTML = fmt(motor.pos, 1) + (info.home ? '' : '*') + ' mm | ' + (motor.limit ? '<span class="warn">PRESSED</span>' : 'free') + ' | ' + test;
  });
  table += '<tr><td colspan="7" class="cyan" style="text-align:left;padding-top:8px">Platform (calculated from the 3 nuts, level platform)</td></tr>';
  const fkText = (value, unit) => info.fk ? '<b>' + fmt(value, 2) + ' ' + unit + '</b>' : '<span class="muted">- (no valid position)</span>';
  table += '<tr><td>vz</td><td colspan="6" style="text-align:left">' + fkText(info.vz, 'mm/s') + ' <span class="muted">(+ up)</span></td></tr>';
  table += '<tr><td>z</td><td colspan="6" style="text-align:left">' + (info.fk ? '<b>' + fmt(info.zAbs, 0) + ' mm</b> <span class="muted">(' + fmt(info.zDrop, 0) + ' mm below the home height' + (info.home ? '' : ' | no home: not reliable') + ')</span>' : '<span class="muted">-</span>') + '</td></tr>';
  byId('healthList').innerHTML = health; byId('speedTable').innerHTML = table;
  // Fill the settings boxes only the first time (so we do not erase what you type)
  if (!settingsLoaded) { settingsLoaded = true; const c = info.settings; byId('inDown').value = c.down; byId('inSwing').value = c.swing; byId('inCycles').value = c.cycles; byId('inSwingTime').value = c.swingTime; byId('inMoveTime').value = c.moveTime; }
  if (byId('modal').style.display === 'block') fillModal();             // update the pop-up if it is open
}
// Load only the NEW log lines from the ESP32
async function loadLog() {
  const text = await (await fetch('/log?n=' + lastLogNumber, { cache: 'no-store' })).text();
  if (!text) return;
  const lines = text.split('\n'); let newText = '';
  const newest = parseInt(lines[0].slice(1));                           // first line is "#number"
  if (newest < lastLogNumber) { byId('logBox').textContent = ''; lastLogNumber = 0; return; }   // the ESP32 restarted: clean the log
  for (let k = 1; k < lines.length; k++) {
    if (!lines[k]) continue;
    const tab = lines[k].indexOf('\t');                                 // number and text are separated by a tab
    const number = parseInt(lines[k].slice(0, tab));
    if (number > lastLogNumber) { lastLogNumber = number; newText += lines[k].slice(tab + 1) + '\n'; }
  }
  if (newText) { const box = byId('logBox'); box.textContent += newText; if (box.textContent.length > 20000) box.textContent = box.textContent.slice(-12000); box.scrollTop = box.scrollHeight; }
}
// Open the pop-up for one motor
function openModal(index) { motorIndex = index; byId('modal').style.display = 'block'; byId('modalText').textContent = '>>> Motor ' + lastData.motors[index].axis + '\n'; byId('modalTitle').textContent = 'Interactive Packet Terminal - Motor ' + lastData.motors[index].axis; }
// Close the pop-up
function closeModal() { byId('modal').style.display = 'none'; }
// Change the tab of the pop-up
function switchTab(name) { currentTab = name; byId('modalText').textContent += '>>> SWITCHED TO PACKET TAB: [' + name + ']\n'; }
// Add one new line to the pop-up with the data of the chosen tab
function fillModal() {
  const motor = lastData.motors[motorIndex]; let out;
  if (currentTab === 'motor') out = { pos_mm: motor.pos, steps_in_segment: lastData.seg.done, dir: motor.dir > 0 ? 'AWAY' : 'HOME', moving: motor.moving };
  else if (currentTab === 'pulses') out = { total_pulses: motor.pulses, pulses_per_s: motor.rate, cmd_step_us: lastData.cmdTime, real_step_us: lastData.realTime, max_jitter_us: lastData.seg.late };
  else if (currentTab === 'switch') out = { limit: motor.limit ? 'PRESSED' : 'free' };
  else out = { phase: PHASES[lastData.phase], rssi: lastData.rssi, heap: lastData.heap, temp: lastData.temp, uptime_s: lastData.uptime };
  const time = new Date().toTimeString().slice(0, 8);
  const box = byId('modalText'); box.textContent += '[' + time + '] [' + currentTab + ']: ' + JSON.stringify(out) + '\n';
  if (box.textContent.length > 12000) box.textContent = box.textContent.slice(-8000); box.scrollTop = box.scrollHeight;
}
// Main loop: ask the ESP32 for data every 300 ms
async function tick() {
  const startTime = performance.now();                                  // to measure the answer time
  try {
    const info = await (await fetch('/data', { cache: 'no-store' })).json();
    latency = Math.round(performance.now() - startTime); failCount = 0; updatePage(info);
    await loadLog();
  } catch (e) { failCount++; if (failCount >= 3) { byId('statusText').className = 'bad'; byId('statusText').textContent = '[OFFLINE]'; } }   // 3 fails in a row = offline
  setTimeout(tick, 300);                                                // do it again in 300 ms
}
// Connect every jog button to the press and release functions
document.querySelectorAll('.jogBtn').forEach(button => {
  button.addEventListener('pointerdown', jogDown);                      // pressed (mouse or finger)
  button.addEventListener('pointerup', jogUp);                          // released
  button.addEventListener('pointercancel', jogUp);                      // the browser cancelled the touch
  button.addEventListener('lostpointercapture', jogUp);                 // we lost the pointer for any reason
  button.addEventListener('contextmenu', e => e.preventDefault());      // no menu on a long touch
});
window.addEventListener('blur', stopAllJogs);                           // you left the window: stop the motors
document.addEventListener('visibilitychange', () => { if (document.hidden) stopAllJogs(); });   // the tab was hidden: stop the motors
// Draw the charts again when the window size changes
window.addEventListener('resize', () => { for (let i = 0; i < 4; i++) drawChart(i); });
tick();                                                                 // start the loop
</script></body></html>
)rawliteral";

// =====================================================================
// WEB SERVER
// Each function below answers one address of the web page
// =====================================================================
// Answer "/data": send the live data of the board as JSON text
void sendData() {
  static char buffer[4000];                                  // memory where we build the text ("static" = kept between calls)
  int n = 0;                                                 // how many characters we wrote
  String ssid = WiFi.SSID();                                 // WiFi network name
  String ip   = WiFi.localIP().toString();                   // board IP address
  bool connected = (WiFi.status() == WL_CONNECTED);          // is WiFi connected?

  // Platform position from the 3 nuts (x, y in mm from the center, height above the nut line)
  float nutNow[MOTOR_COUNT];
  for (int motor = 0; motor < MOTOR_COUNT; motor++) nutNow[motor] = motorPosSteps[motor] / STEPS_PER_MM;
  float platformX = 0, platformY = 0, platformHeight = 0;
  bool  platformOk = nutsToPlatform(nutNow, platformX, platformY, platformHeight);
  float zDrop = platformOk ? armHeightMM(0) - platformHeight : 0;                                       // below the home height
  float zAbs  = platformOk ? PLATFORM_HEIGHT_AT_HOME_MM - zDrop : 0;                                     // above the floor

  float zUpMM = 0, zDownMM = 0;                              // how far the platform can still go up / down
  bool  zRangeOk = zRangeMM(zUpMM, zDownMM);
  float cycleEst = swingCycleEstimateS();                    // estimated Z routine cycle time (-1 = settings not valid)

  // First part: general data
  n += snprintf(buffer + n, sizeof(buffer) - n,
    "{\"phase\":%d,\"home\":%d,\"cycle\":%d,\"cycleTotal\":%d,\"stepsPerMm\":%.3f,"
    "\"seg\":{\"name\":\"%.17s\",\"expected\":%.2f,\"planned\":%ld,\"done\":%ld,\"open\":%d,\"late\":%lu},"
    "\"segCount\":%lu,\"cmdTime\":%lu,\"realTime\":%lu,\"led\":%d,\"uptime\":%lu,"
    "\"ssid\":\"%s\",\"rssi\":%d,\"ip\":\"%s\",\"heap\":%u,\"temp\":%.1f,"
    "\"fk\":%d,\"px\":%.1f,\"py\":%.1f,\"vx\":%.2f,\"vy\":%.2f,\"vz\":%.2f,\"zDrop\":%.1f,\"zAbs\":%.1f,\"cycleEst\":%.2f,\"cycleReal\":%.2f,\"zUp\":%.1f,\"zDown\":%.1f,\"zRange\":%d,\"motors\":[",
    (int)phase, homeIsKnown ? 1 : 0, (int)currentCycle, (int)totalCycles, STEPS_PER_MM,
    segmentName, (float)segmentExpectedMM, (long)segmentPlannedSteps, (long)segmentDoneSteps, segmentOpen ? 1 : 0, (unsigned long)segmentMaxLateUS,
    (unsigned long)segmentCount, (unsigned long)commandedStepTimeUS, (unsigned long)realStepTimeUS, ledIsOn ? 1 : 0, millis() / 1000,
    connected ? ssid.c_str() : "", connected ? WiFi.RSSI() : 0, connected ? ip.c_str() : "",
    (unsigned)ESP.getFreeHeap(), (float)temperatureRead(),
    platformOk ? 1 : 0, platformX, platformY, platformVelValid ? platformVel[0] : 0.0f, platformVelValid ? platformVel[1] : 0.0f, platformVelValid ? platformVel[2] : 0.0f, zDrop, zAbs, cycleEst, (float)lastCycleRealS, zUpMM, zDownMM, zRangeOk ? 1 : 0);

  // Second part: one block of data for each motor
  for (int motor = 0; motor < MOTOR_COUNT; motor++) {
    n += snprintf(buffer + n, sizeof(buffer) - n,
      "%s{\"axis\":\"%s\",\"pos\":%.2f,\"pulses\":%lu,\"speed\":%.2f,\"rate\":%.0f,\"dir\":%d,\"limit\":%d,\"moving\":%d,\"swP\":%d,\"swF\":%d}",
      motor ? "," : "", AXIS_NAMES[motor], motorPosSteps[motor] / STEPS_PER_MM, (unsigned long)totalPulses[motor], motorSpeed[motor], motorPulseRate[motor],
      motorDir[motor] == AWAY_FROM_HOME ? 1 : -1, digitalRead(LIMIT_PINS[motor]) == LOW ? 1 : 0, motorIsMoving[motor] ? 1 : 0, swSeenPressed[motor] ? 1 : 0, swSeenFree[motor] ? 1 : 0);
  }
  // Last part: the routine settings
  n += snprintf(buffer + n, sizeof(buffer) - n,
    "],\"settings\":{\"down\":%.0f,\"swing\":%.0f,\"cycles\":%d,\"swingTime\":%lu,\"moveTime\":%lu}}",
    (float)downDistanceMM, (float)swingMM, (int)cycleCount, (unsigned long)swingStepTimeUS, (unsigned long)moveStepTimeUS);
  webServer.send(200, "application/json", buffer);           // send the text to the browser
}

// Answer "/segments": send the table of segments as JSON text
void sendSegments() {
  Segment copy[MAX_SEGMENTS];                                // a copy, so the motor core can keep working
  uint32_t total;                                            // how many segments exist
  portENTER_CRITICAL(&segmentLock);                          // lock
  total = segmentCount;                                      // read the count
  memcpy(copy, segments, sizeof(copy));                      // copy the list
  portEXIT_CRITICAL(&segmentLock);                           // unlock

  String out;                                                // the text we will send
  out.reserve(3200);                                         // reserve memory for it
  out += "{\"count\":" + String((unsigned long)total) + ",\"list\":[";
  uint32_t firstId = (total > MAX_SEGMENTS) ? total - MAX_SEGMENTS + 1 : 1;   // oldest segment we still have
  char row[260];                                             // text of one row
  bool isFirst = true;                                       // the first row has no comma before it
  for (uint32_t id = firstId; id <= total; id++) {
    const Segment &seg = copy[(id - 1) % MAX_SEGMENTS];      // the segment with this id
    snprintf(row, sizeof(row),
      "%s{\"id\":%lu,\"name\":\"%s\",\"expected\":%.2f,\"expZ\":%.2f,\"planned\":%ld,\"sent\":%ld,\"expTime\":%.2f,\"realTime\":%.2f,\"late\":%lu,\"finished\":%d}",
      isFirst ? "" : ",", (unsigned long)seg.id, seg.name, seg.expectedMM, seg.expectedZMM, seg.plannedSteps, seg.sentSteps,
      seg.expectedTimeS, seg.realTimeS, seg.maxLateUS, seg.done ? 1 : 0);
    out += row;                                              // add the row
    isFirst = false;
  }
  out += "]}";                                               // close the JSON
  webServer.send(200, "application/json", out);              // send it
}

// Answer "/log": send only the NEW log lines (the page tells us the last number it has)
void sendLog() {
  static char copyLines[LOG_LINES][LOG_LINE_SIZE];           // copy of the log lines
  static uint32_t copyNumbers[LOG_LINES];                    // copy of the line numbers
  uint32_t latest;                                           // number of the newest line
  uint32_t lastSeen = webServer.hasArg("n") ? strtoul(webServer.arg("n").c_str(), NULL, 10) : 0;  // last number the page has

  portENTER_CRITICAL(&logLock);                              // lock
  latest = logCounter;                                       // read the newest number
  memcpy(copyLines, logLines, sizeof(copyLines));            // copy the text
  memcpy(copyNumbers, logLineNumber, sizeof(copyNumbers));   // copy the numbers
  portEXIT_CRITICAL(&logLock);                               // unlock

  String out;                                                // the text we will send
  out.reserve(1200);                                         // reserve memory for it
  out += "#" + String((unsigned long)latest) + "\n";         // first line: "#newest number"
  uint32_t start = lastSeen + 1;                             // we start after the last line the page has
  if (latest > LOG_LINES && start < latest - LOG_LINES + 1) start = latest - LOG_LINES + 1;  // do not go before the oldest saved line
  for (uint32_t number = start; number <= latest; number++) {
    int slot = number % LOG_LINES;                           // place of this line in the ring buffer
    if (copyNumbers[slot] != number) continue;               // this line was overwritten: skip it
    out += String((unsigned long)number) + "\t" + copyLines[slot] + "\n";   // "number TAB text"
  }
  webServer.send(200, "text/plain", out);                    // send it
}

// Answer "/cmd": the buttons of the page (start, home, stop, restart)
void handleCommand() {
  String command = webServer.arg("c");                       // the command name
  bool isFree = (phase == PH_IDLE || phase == PH_DONE) && !zMoveRequested;   // true = no routine is running
  if (command == "start") {                                  // the Z routine
    if (!isFree) { webServer.send(200, "text/plain", "Busy: a routine is running."); return; }
    char why[240];                                           // reason, if the settings are not valid
    if (!settingsAreValid(why, sizeof(why))) { webServer.send(200, "text/plain", String("NOT started. ") + why); return; }
    startRequested = true;                                   // the motor core will see this and start
    webServer.send(200, "text/plain", "Z routine requested.");
  } else if (command == "home") {
    if (!isFree) { webServer.send(200, "text/plain", "Busy: a routine is running."); return; }
    homeRequested = true;                                    // the motor core will see this and go home
    webServer.send(200, "text/plain", "HOME requested.");
  } else if (command == "stop") {
    stopRequested = true;                                    // the motor code checks this after every step
    for (int motor = 0; motor < MOTOR_COUNT; motor++) jogRequest[motor] = 0;   // also cancel every jog
    webServer.send(200, "text/plain", "STOP sent.");
  } else if (command == "restart") {
    stopRequested = true;                                    // first stop the motors (core 1 sees this after the next step)
    for (int motor = 0; motor < MOTOR_COUNT; motor++) jogRequest[motor] = 0;   // cancel every jog
    logMessage("RESET requested from the page: motors stopped, restarting the ESP32...");
    webServer.send(200, "text/plain", "Resetting the ESP32...");
    delay(400);                                              // time for the motors to stop and for the answer to leave the board
    ESP.restart();                                           // software reset (same result as pressing the EN button)
  } else if (command == "swtest") {
    for (int motor = 0; motor < MOTOR_COUNT; motor++) { swSeenPressed[motor] = false; swSeenFree[motor] = false; }   // forget what we saw
    webServer.send(200, "text/plain", "Switch test restarted: press each limit switch by hand (and release it).");
  } else {
    webServer.send(400, "text/plain", "Unknown command.");
  }
}

// Answer "/zmove": move the platform in Z. d = distance in PLATFORM mm (+ = up, - = down)
void handleZMove() {
  if (!webServer.hasArg("d")) { webServer.send(400, "text/plain", "Missing d."); return; }
  float moveMM = webServer.arg("d").toFloat();               // the distance the page typed (already in mm)
  bool isFree = (phase == PH_IDLE || phase == PH_DONE) && !startRequested && !homeRequested && !zMoveRequested;
  if (!isFree) { webServer.send(200, "text/plain", "Busy: a routine is running."); return; }
  char why[240];                                             // reason, if the move is not possible
  if (!zMoveIsValid(moveMM, why, sizeof(why))) { webServer.send(200, "text/plain", why); return; }
  zMoveRequestMM = moveMM;                                   // the motor core will see this and move
  zMoveRequested = true;
  char answer[100];
  snprintf(answer, sizeof(answer), "Z move requested: %.1f cm %s.", fabsf(moveMM) / 10.0f, moveMM > 0 ? "UP" : "DOWN");
  webServer.send(200, "text/plain", answer);
}

// Keep a number between a minimum and a maximum (float and long versions)
static float clampFloat(float value, float low, float high) { return value < low ? low : (value > high ? high : value); }
static long  clampLong(long value, long low, long high)     { return value < low ? low : (value > high ? high : value); }

// Answer "/settings": save the new routine settings
void handleSettings() {
  if (!(phase == PH_IDLE || phase == PH_DONE)) { webServer.send(200, "text/plain", "You cannot change settings during a routine."); return; }
  if (webServer.hasArg("down"))      downDistanceMM  = clampFloat(webServer.arg("down").toFloat(), 0, 400);            // 0 to 400 mm
  if (webServer.hasArg("swing"))     swingMM         = clampFloat(webServer.arg("swing").toFloat(), 5, 200);           // 5 to 200 mm
  if (webServer.hasArg("cycles"))    cycleCount      = clampLong(webServer.arg("cycles").toInt(), 1, 100);             // 1 to 100 cycles
  if (webServer.hasArg("swingtime")) swingStepTimeUS = clampLong(webServer.arg("swingtime").toInt(), 800, 6000);       // 800 to 6000 us
  if (webServer.hasArg("movetime"))  moveStepTimeUS  = clampLong(webServer.arg("movetime").toInt(), 800, 6000);        // 800 to 6000 us
  char why[160];                                             // reason, if the Z routine settings are not valid
  bool zValid = settingsAreValid(why, sizeof(why));
  char answer[260];                                          // the answer for the page
  if (zValid) snprintf(answer, sizeof(answer), "Applied. Z routine: down %.0f mm, swing %.0f mm (platform), %d cycles.", (float)downDistanceMM, (float)swingMM, (int)cycleCount);
  else        snprintf(answer, sizeof(answer), "Applied. Z routine NOT valid: %s", why);
  webServer.send(200, "text/plain", answer);
}

// Answer "/jog": the hold-to-move buttons (m = motor number 0-2, d = +1 away, -1 closer, 0 stop)
void handleJog() {
  if (!webServer.hasArg("m") || !webServer.hasArg("d")) { webServer.send(400, "text/plain", "Missing m or d."); return; }
  int motor = webServer.arg("m").toInt();                    // which motor
  int direction = webServer.arg("d").toInt();                // +1 away, -1 closer, 0 stop
  if (motor < 0 || motor >= MOTOR_COUNT || direction < -1 || direction > 1) { webServer.send(400, "text/plain", "Bad motor or direction."); return; }
  if (direction == 0) {                                      // stop is always allowed
    jogRequest[motor] = 0;
    webServer.send(200, "text/plain", "OK");
    return;
  }
  bool canJog = (phase == PH_IDLE || phase == PH_DONE || phase == PH_JOG) && !startRequested && !homeRequested && !zMoveRequested;   // not during a routine
  if (!canJog) {
    jogRequest[motor] = 0;
    webServer.send(200, "text/plain", "Jog not allowed: a routine is running or the board has an error.");
    return;
  }
  jogLastPingMs[motor] = millis();                           // "I am still here": the motor keeps moving
  jogRequest[motor] = direction;                             // the motor core will see this and move
  webServer.send(200, "text/plain", "OK");
}

// Runs when an OTA update starts
void onOtaStart() {
  stopRequested = true;                                      // if the motors are moving, stop them
  logMessage("OTA started: motors stopped.");
}

// The task that runs on core 0 (WiFi, web, LED, speeds)
void webTask(void*) {
  bool wasConnected = false;                                 // WiFi state in the last loop
  for (;;) {                                                 // repeat forever
    wifiList.run();                                          // keep WiFi connected (tries the known networks)
    bool connected = (WiFi.status() == WL_CONNECTED);        // are we connected now?
    if (connected && !wasConnected) {                        // we just connected
      logMessage("Connected to %s | IP %s", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());
    }
    if (!connected && wasConnected) logMessage("WiFi lost, reconnecting...");   // we just lost WiFi
    wasConnected = connected;                                // remember for the next loop

    webServer.handleClient();                                // answer the browser
    ElegantOTA.loop();                                       // handle OTA updates
    updateLed();                                             // blink the LED
    measureSpeeds();                                         // calculate the speeds
    updateSwitchTest();                                      // watch the limit switches (connection test)
    vTaskDelay(pdMS_TO_TICKS(2));                            // wait 2 ms (lets other tasks run)
  }
}

// =====================================================================
// SETUP / LOOP (core 1: motors)
// =====================================================================
// setup() runs one time when the board starts
void setup() {
  Serial.begin(115200);                                      // start the Serial Monitor (speed 115200)
  for (int motor = 0; motor < MOTOR_COUNT; motor++) {
    pinMode(STEP_PINS[motor], OUTPUT);                       // step pin is an output
    pinMode(DIR_PINS[motor], OUTPUT);                        // direction pin is an output
    pinMode(LIMIT_PINS[motor], INPUT_PULLUP);                // switch pin is an input with an internal pull-up
    digitalWrite(STEP_PINS[motor], LOW);                     // no pulse at the start
    motorDir[motor] = TOWARD_HOME;                           // start direction (for the web page)
    motorIsMoving[motor] = false;                            // not moving
    motorPosSteps[motor] = 0; signedSteps[motor] = 0; totalPulses[motor] = 0;  // all counters start at 0
  }
  pinMode(LED_PIN, OUTPUT);                                  // LED pin is an output
  digitalWrite(LED_PIN, LOW);                                // LED off

  WiFi.mode(WIFI_STA);                                       // the board is a WiFi client (not an access point)
  delay(500);                                                // wait a little
  logMessage("MAC: %s", WiFi.macAddress().c_str());          // show the MAC address
  wifiList.addAP(WIFI_1_NAME, WIFI_1_PASSWORD);              // add network 1 to the list
  wifiList.addAP(WIFI_2_NAME, WIFI_2_PASSWORD);              // add network 2 to the list

  webServer.on("/",         []() { webServer.send_P(200, "text/html", WEB_PAGE); });  // main page
  webServer.on("/data",     sendData);                       // live data
  webServer.on("/segments", sendSegments);                   // segments table
  webServer.on("/log",      sendLog);                        // log lines
  webServer.on("/cmd",      handleCommand);                  // buttons
  webServer.on("/settings", handleSettings);                 // settings
  webServer.on("/jog",      handleJog);                      // hold-to-move buttons
  webServer.on("/zmove",    handleZMove);                    // move the platform in Z by a distance
  ElegantOTA.begin(&webServer);                              // add the OTA page (/update)
  ElegantOTA.onStart(onOtaStart);                            // stop the motors when OTA starts
  webServer.begin();                                         // start the web server

  // Start the web task on core 0 (the motors stay on core 1, where setup/loop run)
  xTaskCreatePinnedToCore(webTask, "web", 10240, NULL, 1, NULL, 0);
  logMessage("Ready. Open the ESP32 page: press HOME only, then use the Z routine or Move platform in Z.");
}

// loop() runs again and again on core 1: it waits for commands and runs the routines
void loop() {
  if (homeRequested) {                                       // the HOME button was pressed
    homeRequested = false;                                   // clear the request
    stopRequested = false;                                   // clear old stop requests
    homeRoutine();                                           // go to home
  } else if (startRequested) {                               // the START button was pressed
    startRequested = false;                                  // clear the request
    stopRequested = false;                                   // clear old stop requests
    fullRoutine();                                           // Z routine
  } else if (zMoveRequested) {                               // "Up" or "Down" of Move platform in Z was pressed
    zMoveRequested = false;                                  // clear the request
    stopRequested = false;                                   // clear old stop requests
    zMoveRoutine(zMoveRequestMM);                            // move the platform in Z
  } else if (anyJogRequest()) {                              // a jog button is held on the page
    runJog();                                                // move the motors while the button is held
  } else {                                                   // nothing to do
    stopRequested = false;                                   // with no movement, a stop does nothing
    delay(10);                                               // wait a little
  }
}