/*
  FSM Motor Controller
  v7.3 - added linear actuator.  
        uncomment line 469 to add push to open back. 

        if issues arise or needs for changes. Please describe problem/change to: https://claude.ai/new

  States:
    IDLE            - waiting for Go button
    CALIBRATING     - auto-calibration sequence
    DWELL_CLOSED    - waiting (hall/pot trigger) before opening
    MOVING_OUT      - actuating to open/goal position
    DWELL_OPEN      - LED on, waiting before auto-close
    MOVING_IN       - actuating to closed/start position
    PAUSED          - all motion stopped, resumes on button press
    CYCLE_COMPLETE  - finished all cycles
    ERROR           - block/stall detected
*/

// ============================================================
//  PIN DEFINITIONS
// ============================================================
const int IN_A      = 4;
const int IN_B      = 2;
const int PWM_PIN   = 9;
const int EN_PIN    = 6;
const int CS_PIN    = A10;

const int smartFinger  = 30;
const int btnCalibrate = 22;
const int btnGo        = 23;   // also PAUSE when running
const int btnLED       = 24;
const int btnInOut     = 25;
const int btnHall      = 26;

const int potS  = A8;
const int hallS = A9;
//PARAMETERS
const int red   = 10;
const int green = 7;
const int blue  = 3;

// ============================================================
//  TUNABLE PARAMETERS
// ============================================================
int cycleGoal    = 10;
long dwellTime_ms = 5000;
long ledOnTime   = 1500;   // how long each LED colour stays on

const int MOTOR_SPEED      = 230;
const int CAL_SPEED        = 180;
const int DEAD_BAND        = 10;  // wider = exits cleanly near target; tune up if still hunting
const int SAMPLE_COUNT     = 5;
const float ALPHA          = 0.1f;   // EMA filter

const int HALL_LIMIT = 25;  
const int POT_LIMIT  = 4;  // tune this — delta from baseline to trigger

// Block / stall detection
const int HARD_CURRENT_LIMIT  = 800;
const int STALL_CURRENT_LIMIT = 250;
const int STALL_CONFIRM_TIME  = 250;
const int CURRENT_AVG_SAMPLES = 5;

// ============================================================
//  GLOBAL STATE
// ============================================================
enum State {
  IDLE,
  CALIBRATING,
  DWELL_CLOSED,
  MOVING_OUT,
  DWELL_OPEN,
  MOVING_IN,
  PAUSED,
  CYCLE_COMPLETE,
  ERROR_STATE
};

State currentState  = IDLE;
State resumeState   = IDLE;   // where to go after un-pause

int  cycleCounter   = 0;
int  blockCounter   = 0;
bool calibrated     = false;
bool OUT            = false;

int potMin = 0;
int potMax = 0;
int startPos = 0;   // potMin + 30 (tunable)
int goalPos  = 0;   // potMax - 30 (tunable)
int lastSafePosition = 0;
bool manualMove = false; 
int manualStartPos = 0;
int manualGoalPos  = 0;
// ============================================================
//  BUTTON DEBOUNCE HELPER
// ============================================================
struct Button {
  int  pin;
  bool lastState;
  unsigned long lastDebounce;
  const unsigned long DEBOUNCE_MS = 50;

  void begin(int p) {
    pin = p;
    lastState = HIGH;
    lastDebounce = 0;
    pinMode(p, INPUT_PULLUP);
  }

  // Returns true on falling edge (press)
  bool pressed() {
    bool reading = digitalRead(pin);
    if (reading == LOW && lastState == HIGH) {
      if (millis() - lastDebounce > DEBOUNCE_MS) {
        lastDebounce = millis();
        lastState = reading;
        return true;
      }
    }
    lastState = reading;
    return false;
  }
};

Button goBtn, calBtn, ledBtn, inOutBtn, hallBtn;

// ============================================================
//  NON-BLOCKING LED SEQUENCER
// ============================================================
struct LEDSequencer {
  // Sequence: R, G, B, WHITE, OFF  (each ledOnTime ms)
  int  step;
  unsigned long stepStart;
  bool active;

  void start() {
    step = 0;
    stepStart = millis();
    active = true;
    applyStep();
  }

void applyStep() {
    analogWrite(red, 0); analogWrite(green, 0); analogWrite(blue, 0);
    switch (step) {
        case 0: analogWrite(red, 25);                              // Red
            break;
        case 1: analogWrite(red, 11); analogWrite(blue, 87);     // blue
            break;
        case 2: analogWrite(red, 7); analogWrite(green, 26); analogWrite(blue, 4);  // Green
            break;
        case 3: analogWrite(red, 26); analogWrite(green, 26); analogWrite(blue, 22); // White
            break;
        case 4: break; // off
    }
}

  // Call every loop(). Returns true when sequence finishes.
  bool update() {
    if (!active) return false;
    if (millis() - stepStart >= (unsigned long)ledOnTime) {
      step++;
      stepStart = millis();
      if (step > 4) {
        active = false;
        allOff();
        return true;   // done
      }
      applyStep();
    }
    return false;
  }

  void allOff() {
    digitalWrite(red, LOW); digitalWrite(green, LOW); digitalWrite(blue, LOW);
  }

  void stop() {
    active = false;
    allOff();
  }
} ledSeq;

// ============================================================
//  POT FILTER
// ============================================================
static bool   potFilterInit = false;
static float  potFiltered   = 0;

int readStablePot() {
  long total = 0;
  for (int i = 0; i < SAMPLE_COUNT; i++) {
    total += analogRead(potS);
    delay(1);   // tiny hardware settle — acceptable, <5 ms total
  }
  float raw = total / (float)SAMPLE_COUNT;
  if (!potFilterInit) { potFiltered = raw; potFilterInit = true; }
  else potFiltered = potFiltered * (1.0f - ALPHA) + raw * ALPHA;
  return (int)potFiltered;
}

float readCurrent_mA() {
  int raw = analogRead(CS_PIN);
  float volts = raw * (5.0f / 1023.0f);
  return (volts / 0.140f) * 1000.0f;
}

// ============================================================
//  MOTOR HELPERS
// ============================================================
void motorStop() {
  analogWrite(PWM_PIN, 0);
  delayMicroseconds(200);
  digitalWrite(IN_A, HIGH);
  digitalWrite(IN_B, HIGH);
}

void motorMove(int dir, int speed) {
  analogWrite(PWM_PIN, 0);
  delayMicroseconds(200);
  if (dir > 0)      { digitalWrite(IN_A, HIGH); digitalWrite(IN_B, LOW);  }
  else if (dir < 0) { digitalWrite(IN_A, LOW);  digitalWrite(IN_B, HIGH); }
  else              { digitalWrite(IN_A, LOW);  digitalWrite(IN_B, LOW);  }
  delayMicroseconds(200);
  analogWrite(PWM_PIN, speed);
}

void motorForward(int speed) { motorMove(+1, speed); }
void motorReverse(int speed) { motorMove(-1, speed); }

// ============================================================
//  NON-BLOCKING MOVE ENGINE
//  Call update() every loop iteration.
//  Returns: 0=running, 1=reached target, -1=blocked/error
// ============================================================
struct MoveEngine {
  int  target, dir;
  bool active;

  // Ramp & stall config
  const int PWM_MIN         = MOTOR_SPEED / 10;
  const int PWM_MAX         = MOTOR_SPEED;
  const int RAMP_MS         = 500;
  const int SLOW_STEPS      = 100;
  const unsigned long TIMEOUT = 4000;

  // Stall tracking
  float  currentBuffer[CURRENT_AVG_SAMPLES];
  int    currentIndex;
  bool   stallSuspected;
  unsigned long stallTimer;
  unsigned long t0, rampStart, lastCurrentSample;
  int    lastPot;

  // ---- Pot settle (non-blocking) ----
  const int SETTLE_BAND       = 3;
  const unsigned long SETTLE_WINDOW_MS = 200;
  bool  settling;
  unsigned long settleStart;
  int   settleLastPot;

  void begin(int _target, int _dir) {
    target = _target;
    dir    = _dir;
    active = true;
    t0     = millis();
    rampStart = millis();
    lastCurrentSample = 0;
    stallSuspected = false;
    stallTimer = 0;
    currentIndex = 0;
    for (int i = 0; i < CURRENT_AVG_SAMPLES; i++) currentBuffer[i] = 0;
    lastPot = readStablePot();
    lastSafePosition = lastPot;
    settling     = false;   
    settleStart  = 0;       
    settleLastPot = 0;      
  }

  void pause() {
    motorStop();
    active = false;
  }

  void resume() {
    active    = true;
    t0        = millis();
    rampStart = millis();
    stallSuspected = false;
    settling  = false;   // <-- reset settle state on resume
    settleStart = 0;
  }

  int update() {
    if (!active) return 0;

    int currentPot = constrain(readStablePot(), potMin, potMax);
    int diff = target - currentPot;

    // ---- If we're in settle mode, motor is already stopped ----
    if (settling) {
      int delta = abs(currentPot - settleLastPot);
      settleLastPot = currentPot;

      if (delta > SETTLE_BAND) {
        // Pot still drifting — reset the window
        settleStart = millis();
      }

    if (millis() - settleStart >= SETTLE_WINDOW_MS) {
        active = false;
        lastSafePosition = currentPot;   // <-- store it here
        OUT = (analogRead(potS) >= (startPos + goalPos) / 2);
       // Serial.print("Settled at pot="); Serial.println(currentPot);
        return 1;
    }

      // Still settling — check timeout hasn't blown
      if (millis() - t0 > TIMEOUT) {
      //  Serial.println("Settle TIMEOUT");
        blockCounter++;
        active = false;
        return -1;
      }

      return 0;   // still waiting
    }

    // ---- Normal motion ----

    // --- PWM with soft ramp ---
    int pwmValue;
    unsigned long elapsed = millis() - rampStart;
    if (elapsed <= (unsigned long)RAMP_MS) {
      pwmValue = PWM_MIN + (PWM_MAX - PWM_MIN) * elapsed / RAMP_MS;
    } else if (abs(diff) <= SLOW_STEPS) {
      float t = (float)abs(diff) / SLOW_STEPS;
      pwmValue = PWM_MIN + (PWM_MAX - PWM_MIN) * (t * t);
    } else {
      pwmValue = PWM_MAX;
    }

    motorMove(dir, pwmValue);

    // --- Current sampling ---
    static float current_mA = 0;
    if (millis() - lastCurrentSample >= 10) {
      current_mA = readCurrent_mA();
      lastCurrentSample = millis();
    }

    float potV       = (currentPot * 5.0) / 1023;
    float currentHall = analogRead(hallS);
    float hallV      = (currentHall * 5.0) / 1023;

    Serial.print("potS: "); Serial.print(currentPot);
    Serial.print(" | PotV: "); Serial.print(potV);
    Serial.print(" | hallS: "); Serial.print(currentHall);
    Serial.print(" | hallV: "); Serial.print(hallV);
    Serial.print(" | Current_mA: "); Serial.println(current_mA, 1);

    // --- Reached target? → enter settle mode instead of returning 1 immediately ---
    if ((dir < 0 && currentPot >= target - DEAD_BAND) ||
        (dir > 0 && currentPot <= target + DEAD_BAND)) {
      motorStop();
      settling      = true;
      settleStart   = millis();
      settleLastPot = currentPot;
      //Serial.println("In deadband — waiting for pot to settle...");
      return 0;   // not done yet, settle mode will finish it
    }

    // --- Timeout ---
    if (millis() - t0 > TIMEOUT) {
      Serial.println("moveToTarget TIMEOUT");
      blockCounter++;
      motorStop();
      active = false;
      return -1;
    }

    // --- Stall detection --- (unchanged)
    currentBuffer[currentIndex] = current_mA;
    currentIndex = (currentIndex + 1) % CURRENT_AVG_SAMPLES;
    float avgCurrent = 0;
    for (int i = 0; i < CURRENT_AVG_SAMPLES; i++) avgCurrent += currentBuffer[i];
    avgCurrent /= CURRENT_AVG_SAMPLES;

    int potDelta = currentPot - lastPot;
    lastPot = currentPot;

    if (avgCurrent > HARD_CURRENT_LIMIT) {
      Serial.println("HARD OVERCURRENT");
      blockCounter++;
      motorStop();
      active = false;
      return -1;
    }

    if (abs(potDelta) < 1 && avgCurrent > STALL_CURRENT_LIMIT) {
      if (!stallSuspected) { stallSuspected = true; stallTimer = millis(); }
      if (millis() - stallTimer > STALL_CONFIRM_TIME) {
        Serial.println("STALL DETECTED");
        blockCounter++;
        motorStop();
        active = false;
        return -1;
      }
    } else {
      stallSuspected = false;
    }

    return 0;
  }
} mover;

// ============================================================
//  NON-BLOCKING DWELL (Hall + Pot trigger)
// ============================================================
struct DwellEngine {
  unsigned long duration;
  unsigned long t0, lastSample;
  int hallBaseline; 
  float potBaseline;
  bool active;

  // Drift tracking
  const float POT_DRIFT_ALPHA = 0.01f;  // slow EMA — tracks idle drift
  float potDriftEMA;

  void begin(unsigned long dur) {
    duration = dur;
    t0 = millis();
    lastSample = 0;
    active = true;
    delay(300);
    hallBaseline = analogRead(hallS);
    potBaseline  = lastSafePosition;
    potDriftEMA  = lastSafePosition;   // seed EMA at settled position
  }

  int update() {
    if (!active) return 0;

    if (millis() - lastSample >= 20) {
      lastSample = millis();
      float hallNow = analogRead(hallS);
      float potNow  = readStablePot();
      float hd = abs(hallNow - hallBaseline);

      // How far is pot from the slowly-tracked drift baseline?
      float pd = abs(potNow - potDriftEMA);

      // Update drift EMA only if no big jump — freezes on real push
      if (pd < POT_LIMIT) {
        potDriftEMA = potDriftEMA * (1.0f - POT_DRIFT_ALPHA) + potNow * POT_DRIFT_ALPHA;
      }

      float potV  = (potNow  * 5.0) / 1023.0;
      float hallV = (hallNow * 5.0) / 1023.0;
      float hdV   = (hd      * 5.0) / 1023.0;

      Serial.print("potS: ");      Serial.print(potNow);
      Serial.print(" | PotV: ");   Serial.print(potV);
     // Serial.print(" | driftEMA: ");Serial.print(potDriftEMA);
      Serial.print(" | potd: ");     Serial.print(pd);
      Serial.print(" | hallS: ");  Serial.print(hallNow);
      Serial.print(" | hallV: ");  Serial.print(hallV);
      Serial.print(" | hallDeltaV: "); Serial.println(hdV);

      if (hd >= HALL_LIMIT || pd >= POT_LIMIT) {
        active = false;
        Serial.println("Dwell triggered early.");
        return 1;
      }
      
    }

    if (millis() - t0 >= duration) {
      active = false;
      Serial.println("Dwell complete.");
      return 2;
    }

    return 0;
  }

  void pause() { active = false; }
  void resume() {
    unsigned long elapsed = millis() - t0;
    if (elapsed < duration) duration -= elapsed;
    else duration = 0;
    begin(duration);
  }
} dwell;

// ============================================================
//  POT SETTLE WAIT  (non-blocking style, called after hardstops)
//  Keeps sampling until the pot reading drifts less than
//  SETTLE_BAND counts for SETTLE_WINDOW_MS in a row.
//  Gives up after SETTLE_TIMEOUT_MS and uses whatever it has.
//  Returns the settled ADC value.
// ============================================================
int waitPotSettle() {
  const int     SETTLE_BAND       = 3;     // ADC counts — tighten if needed
  const unsigned long SETTLE_WINDOW_MS  = 500;  // must be stable this long
  const unsigned long SETTLE_TIMEOUT_MS = 2000; // give up after this

  unsigned long tStart    = millis();
  unsigned long stableStart = 0;
  int lastReading = analogRead(potS);

 // Serial.println("Waiting for pot to settle...");

  while (millis() - tStart < SETTLE_TIMEOUT_MS) {
    delay(10);   // 10 ms between samples is fine here — motor is stopped
    int reading = analogRead(potS);
    int delta   = abs(reading - lastReading);
    lastReading = reading;

   // Serial.print("  settle potS="); Serial.print(reading);
    //Serial.print(" delta="); Serial.println(delta);

    if (delta <= SETTLE_BAND) {
      if (stableStart == 0) stableStart = millis();
      if (millis() - stableStart >= SETTLE_WINDOW_MS) {
       // Serial.print("Pot settled at "); Serial.println(reading);
        return reading;
      }
    } else {
      stableStart = 0;   // movement detected — reset window
    }
  }

 // Serial.print("Pot settle TIMEOUT — using last reading: ");
 // Serial.println(lastReading);
  return lastReading;
}

// ============================================================
//  CALIBRATION  (uses blocking delays only during cal — motor
//  is running fast, no user interaction needed)
// ============================================================
bool performCalibration() {
  Serial.println("Calibrating...");
  const int STABLE_THRESH = 5;
  const int STABLE_TIME   = 20;
  const unsigned long TIMEOUT = 7000;
  const int CURRENT_LIMIT_mA = 200;

  potFilterInit = false;
  potFiltered   = 0;
  potMin = 0;              // <-- add
  potMax = 0;    

  int prevPot;
  unsigned long stableStart, moveStart;

  // --- OUTWARD ---
  prevPot = readStablePot();
  stableStart = 0;
  moveStart = millis();
  motorReverse(CAL_SPEED);
  delay(500);

  while (millis() - moveStart < TIMEOUT) {
    delay(2);
    int curPot  = readStablePot();
    float cur_mA = readCurrent_mA();
    int delta = abs(curPot - prevPot);
    prevPot = curPot;
    
    Serial.print("potS: "); Serial.print(curPot);
    Serial.print(" | Current_mA: "); Serial.println(cur_mA, 1);
    
    if ( cur_mA >= CURRENT_LIMIT_mA) {
      motorStop();
      potMax = waitPotSettle();
      Serial.print("potMax (hardstop) = "); Serial.println(potMax);
      break;
      
    }
  
    if (delta <= STABLE_THRESH) {
      if (!stableStart) stableStart = millis();
      if (millis() - stableStart >= STABLE_TIME) {
        motorStop();
        potMax = waitPotSettle();
        Serial.print("potMax (stable)   = "); Serial.println(potMax);
        break;
      }
      
    } else stableStart = 0;
  
  }

  motorStop();
  if (millis() - moveStart >= TIMEOUT) return false;

  // --- INWARD ---
  // The inward hardstop has a clutch that disengages BEFORE the mechanism
  // fully stops. Fire on current spike alone (no stability requirement) at
  // a lower threshold so we bail before the clutch is reached.
  // Tune INWARD_CURRENT_LIMIT down toward idle running current until the
  // clutch stops engaging. Serial prints show live mA so you can dial it in.
  const int INWARD_CURRENT_LIMIT = 200; // mA — tune me (lower = earlier stop)

  prevPot = readStablePot();
  stableStart = 0;
  moveStart = millis();
  motorForward(CAL_SPEED);
  delay(500);

  while (millis() - moveStart < TIMEOUT) {
    delay(2);
    int curPot   = readStablePot();
    float cur_mA = readCurrent_mA();
    int delta    = abs(curPot - prevPot);
    prevPot = curPot;

    Serial.print("potS: "); Serial.print(curPot);
    Serial.print(" | Current_mA="); Serial.println(cur_mA, 1);

    // Current-only trip: stop before clutch engages
if (cur_mA >= CURRENT_LIMIT_mA) {
    unsigned long currentStart = millis();
    bool spikeHeld = true;

    while (millis() - currentStart < 10) {
        delay(2);
        if (readCurrent_mA() < CURRENT_LIMIT_mA) {
            spikeHeld = false;
           // Serial.println("spike not held");
            break;
        }
    }

    if (spikeHeld) {
        motorStop();
        potMin = waitPotSettle();
       // Serial.print("potMin(spike held) (hardstop) = "); Serial.println(potMin);
        break; // exit outer while loop
    }
}
    /*
    // Fallback: pot went stable without a current spike
    if (delta <= STABLE_THRESH) {
      if (!stableStart) stableStart = millis();
      if (millis() - stableStart >= STABLE_TIME) {
        motorStop();
        potMin = waitPotSettle();
        Serial.print("potMin (stable)   = "); Serial.println(potMin);
        break;
      }
    } else stableStart = 0;
  */
  }

  motorStop();
  if (millis() - moveStart >= TIMEOUT) { blockCounter++; return false; }

  if (potMin > 230 || potMax < 430) {
    Serial.println("Cal out of range."); return false;
  }

  manualStartPos = potMin + 10;   // tune this
  manualGoalPos  = potMax - 20;
  startPos = potMin;  // offset from closed hardstop — tune 0-60
  goalPos  = potMax - 40;  // offset from open hardstop  — tune 0-60
  OUT = false;
  //Serial.print("Cal OK  min="); Serial.print(potMin);
  //Serial.print(" max="); Serial.println(potMax);
  return true;
}

bool Calibration() {
  for (int i = 0; i < 5; i++) {
    if (performCalibration()) { calibrated = true; return true; }
    Serial.println("Cal retry...");
    delay(2000);
  }
  return false;
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(9600);

  pinMode(IN_A, OUTPUT);
  pinMode(IN_B, OUTPUT);
  pinMode(PWM_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);

  pinMode(red,   OUTPUT);
  pinMode(green, OUTPUT);
  pinMode(blue,  OUTPUT);

  pinMode(smartFinger, OUTPUT);
  digitalWrite(smartFinger, HIGH);

  goBtn.begin(btnGo);
  calBtn.begin(btnCalibrate);
  ledBtn.begin(btnLED);
  inOutBtn.begin(btnInOut);
  hallBtn.begin(btnHall);

  Serial.println("System Ready. FSM v7.4");
}

// ============================================================
//  MAIN LOOP — FSM TICK
// ============================================================
void loop() {

  // ---- Always update LED sequencer ----
  ledSeq.update();

  // ---- Read buttons (edge-detected) ----
  bool goPressed    = goBtn.pressed();
  bool calPressed   = calBtn.pressed();
  bool ledPressed   = ledBtn.pressed();
  bool inOutPressed = inOutBtn.pressed();
  bool hallPressed  = hallBtn.pressed();

  // ---- Dedicated CAL button always works from IDLE ----
  if (calPressed && (currentState == IDLE || currentState == ERROR_STATE)) {
    Calibration();
    currentState = IDLE;
    return;
  }

// ---- Hall button: sample hall for 10s, open if delta >= 200 ----
if (hallPressed && calibrated && currentState == IDLE) {
  //Serial.println("Hall scan started (10s)...");
  int hallBaseline = analogRead(hallS);
  bool triggered   = false;
  bool triggerOpen = false;
  unsigned long tStart = millis();
  
  int potBaseline = analogRead(potS);   // <-- capture pot baseline at scan start

  while (millis() - tStart < 15000) {
    int hallNow = analogRead(hallS);
    int potNow  = analogRead(potS);
    int delta     = abs(hallNow - hallBaseline);
    int potDelta  = abs(potNow  - potBaseline);    // <-- pot delta
    float hallV = hallNow * 5.0 / 1023.0;
    float hallD = delta   * 5.0 / 1023.0;
    float potV  = potNow  * 5.0 / 1023.0;
    float potDV = potDelta * 5.0 / 1023.0;

    Serial.print("hallS: ");      Serial.print(hallNow);
    Serial.print(" | hallV: ");   Serial.print(hallV);
    Serial.print(" | hallDelta: ");Serial.print(delta);
    Serial.print(" | hallDeltaV: ");Serial.print(hallD);
    Serial.print(" | potS: ");    Serial.print(potNow);
    Serial.print(" | potDelta: "); Serial.print(potDelta);
    Serial.print(" | potDeltaV: ");Serial.println(potDV);

    if (delta >= HALL_LIMIT) {
      Serial.println("Triggered by: HALL — opening");
      delay(10);
      triggered = true;
      triggerOpen = true;
      break;
    }
    if (potDelta >= POT_LIMIT) {
      Serial.println("Triggered by: POT — closing");
      delay(10);
      triggered = true;
      triggerOpen = false;
      break;
    }
    delay(20);
  }

 if (triggered) {
    manualMove = true;
    if (triggerOpen) {
      mover.begin(goalPos, -1);
      currentState = MOVING_OUT;
    } else {
      mover.begin(manualStartPos, +1);
      currentState = MOVING_IN;
    }
  } else {
  //  Serial.println("Hall scan complete — threshold not met.");
  }
}


  // ---- LED button works any time ----
  if (ledPressed) {
    ledSeq.start();
  }

  if (inOutPressed && calibrated && currentState == IDLE) {
    manualMove = true;
    if (!OUT) {
      mover.begin(manualGoalPos, -1);   // <-- manual target
      currentState = MOVING_OUT;
    } else {
      mover.begin(manualStartPos, +1);  // <-- manual target
      currentState = MOVING_IN;
    }
  }

  // ====================================================
  //  FSM
  // ====================================================
  switch (currentState) {

    // --------------------------------------------------
    case IDLE:
      if (goPressed) {
      //  Serial.println("Go pressed — calibrating...");
        if (!Calibration()) {
        //  Serial.println("Cal failed. Staying IDLE.");
          break;
        }
        cycleCounter = 0;
        blockCounter = 0;
        currentState = DWELL_CLOSED;
        dwell.begin(dwellTime_ms);
        Serial.println("CYCLE STARTED.");
      }
      break;

    // --------------------------------------------------
    case DWELL_CLOSED: {
      // Pause button check
      if (goPressed) {
        resumeState  = DWELL_CLOSED;
        currentState = PAUSED;
        dwell.pause();
        Serial.println("PAUSED during DWELL_CLOSED.");
        break;
      }
            
              if (cycleCounter % 10 == 0 && cycleCounter > 1) {
          digitalWrite(smartFinger, LOW);
          delay(35000);
          digitalWrite(smartFinger, HIGH);
          // Non-blocking wait: just note the time; skip 9500ms wait here
          // If exact 10s timing needed, add a timer struct similar to dwell
        }
            
      int result = dwell.update();
      if (result == 1 || result == 2) {
        // Triggered or timed out — move out
        cycleCounter++;
        Serial.print("Cycle: "); Serial.print(cycleCounter);
        Serial.print(" | Block: "); Serial.println(blockCounter);




        if (blockCounter >= 3) {
          currentState = CYCLE_COMPLETE;
          break;
        }

        mover.begin(goalPos, -1);
        currentState = MOVING_OUT;
      }
      break;
    }

    // --------------------------------------------------
    case MOVING_OUT: {
      if (goPressed) {
        resumeState  = MOVING_OUT;
        currentState = PAUSED;
        mover.pause();
        Serial.println("PAUSED during MOVING_OUT.");
        break;
      }

      int result = mover.update();
      if (result == 1) {
        if(manualMove){
          manualMove = false;
          currentState = IDLE;
          break;
        }
        // Reached goal — start open dwell with LEDs
        ledSeq.start();
        dwell.begin(dwellTime_ms);
        currentState = DWELL_OPEN;
      } else if (result == -1) {
        // Error — try to recover to safe position
        Serial.println("Move-out error. Recovering...");
        delay(2000);
        mover.begin(lastSafePosition, +1);
        currentState = MOVING_IN;
      }
      break;
    }

    // --------------------------------------------------
    case DWELL_OPEN: {
      if (goPressed) {
        resumeState  = DWELL_OPEN;
        currentState = PAUSED;
        dwell.pause();
        ledSeq.stop();
        Serial.println("PAUSED during DWELL_OPEN.");
        break;
      }

      ledSeq.update();   // keep LEDs ticking
      int result = dwell.update();

      if (result == 1) {
        // Triggered — close immediately
        ledSeq.stop();

        mover.begin(startPos, +1);
        currentState = MOVING_IN;

      } else if (result == 2) {
        // Dwell finished without trigger
        ledSeq.stop();


        if (OUT) {
          // Auto-close
          mover.begin(startPos, +1);
          currentState = MOVING_IN;
        } else {
          // Was already closed somehow
          currentState = DWELL_CLOSED;
          dwell.begin(dwellTime_ms);
        }
      }
      break;
    }

    // --------------------------------------------------
    case MOVING_IN: {
      if (goPressed) {
        resumeState  = MOVING_IN;
        currentState = PAUSED;
        mover.pause();
        Serial.println("PAUSED during MOVING_IN.");
        break;
      }

      int result = mover.update();
      if (result == 1) {
        if(manualMove){
          manualMove = false;
          currentState = IDLE;
          break;
        }
        // Closed successfully
        if (cycleCounter >= cycleGoal) {
          currentState = CYCLE_COMPLETE;
        } else {
          currentState = DWELL_CLOSED;
          dwell.begin(dwellTime_ms);
        }
      } else if (result == -1) {
        Serial.println("Move-in error. Recovering...");
        delay(2000);
        mover.begin(lastSafePosition, -1);
        // Retry once then go to error
        currentState = ERROR_STATE;
      }
      break;
    }

    // --------------------------------------------------
    case PAUSED:
      Serial.println("(paused — press Go to resume, Cal to re-calibrate)");
      delay(200);   // slow the serial spam — fine since we're paused

      if (goPressed) {
        Serial.println("RESUMING...");
        currentState = resumeState;

        // Re-arm whichever engine was active
        if (resumeState == MOVING_OUT || resumeState == MOVING_IN) {
          mover.resume();
        } else if (resumeState == DWELL_CLOSED || resumeState == DWELL_OPEN) {
          dwell.resume();
          if (resumeState == DWELL_OPEN) ledSeq.start();
        }
      }

      // Allow a fresh calibration + restart from pause
      if (calPressed) {
        if (Calibration()) {
          currentState = DWELL_CLOSED;
          dwell.begin(dwellTime_ms);
          Serial.println("Re-calibrated. Resuming cycle.");
        }
      }
      break;

    // --------------------------------------------------
    case CYCLE_COMPLETE:
      motorStop();
      Serial.print("Cycles: "); Serial.print(cycleCounter);
      Serial.print(" | Blocks:"); Serial.println(blockCounter);
      delay(5000);
      currentState = IDLE;
      break;

    // --------------------------------------------------
    case ERROR_STATE:
      motorStop();
      Serial.println("ERROR STATE. Press Cal or Go to reset.");
      if (goPressed || calPressed) {
        cycleCounter = 0;
        blockCounter = 0;
        calibrated   = false;
        currentState = IDLE;
      }
      break;
  }
}
