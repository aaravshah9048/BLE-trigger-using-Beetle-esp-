// ═══════════════════════════════════════════════════════════
//   Beetle (ESP32) Trigger — ported to Trigger_seeed state-machine logic
//   (precise 3s boot hold, debounced buttons, sleep quick-peek battery check)
// ═══════════════════════════════════════════════════════════

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#define FW_VERSION "1"

// ── Pins (UNCHANGED — same as original Beetle code) ───────
const int TRIGGER_LATCH = 4;   // D4 — trigger/touch sensor input (was PB1)
const int PWR_BUTTON    = 5;   // D5 — power button (was PB0)
const int BAT_ADC       = 0;   // A0 — battery ADC input
const int BT_LED        = 23;  // Blue onboard LED — BLE status
const int LED_RED       = 22;  // RG LED red channel
const int LED_GREEN     = 21;  // RG LED green channel

// --- Common Anode Constants (RG LED only) ---
const int LED_ON  = LOW;
const int LED_OFF = HIGH;

// --- Blue BLE LED polarity (active-HIGH, NOT common anode) ---
const int BLUE_ON  = HIGH;
const int BLUE_OFF = LOW;

// --- Blue LED PWM (brightness control via ESP32 LEDC) ---
const int BLUE_LED_PWM_FREQ    = 5000;   // PWM frequency in Hz
const int BLUE_LED_PWM_RES     = 8;      // Resolution in bits (0-255 duty range)

// Brightness levels (0-255). Tune these to taste.
const uint8_t BLUE_BRIGHT_CONNECTED = 20;  // Solid — full brightness
const uint8_t BLUE_BRIGHT_BLINK     = 20;  // Blinking (advertising) — dimmer

// ── Timing (ported from Trigger_seeed) ─────────────────────
#define HOLD_BOOT_MS           3000    // PWR_BUTTON must be held this long to wake AND to shut down
#define DEBOUNCE_MS            10      // Button debounce window in ms
#define BATTERY_SHOW_MS        10000   // How long RG LED shows battery color after a runtime short press
#define BLE_BLINK_INTERVAL     500     // Blue LED toggle interval when advertising (not connected)
#define SLEEP_PEEK_MS          500    // How long RG LED shows battery color for a short press while asleep
#define BATTERY_CHECK_INTERVAL 10000   // How often battery ADC is re-sampled (ms)
#define LOG_INTERVAL           1000    // How often status is printed to Serial (ms)
#define CONN_TIMEOUT_MS        900000  // Sleep if no BLE connection for this long (15 min)
#define PB1_TIMEOUT_MS         900000  // Sleep if trigger has not changed state for this long (15 min)

// ── Battery thresholds (3-tier) ─────────────────────────────
#define BATTERY_HIGH_THRESHOLD  70   // >=70%            => green
#define BATTERY_MID_THRESHOLD   30   // 30–69%           => yellow
                                     // <30%             => red

// ── Trigger payloads (raw bytes sent over BLE NOTIFY) ───────
static const uint8_t PB1_MSG_OFF[] = { 0x30, 0x0A };  // Sent when trigger is released (not sensed)
static const uint8_t PB1_MSG_ON[]  = { 0x31, 0x0A };  // Sent when trigger is pressed (sensed)
#define PB1_MSG_LEN 2

// ── BLE objects ───────────────────────────────────────────
BLEServer*         pServer          = NULL;
BLECharacteristic* pTxCharacteristic = NULL;

// ── State machine ─────────────────────────────────────────
enum SystemState {
  STATE_BOOT_BATTERY,   // Just booted — showing battery+BLE LEDs for BATTERY_SHOW_MS
  STATE_RUNNING,        // Normal operation — BLE advertising or connected, buttons active
  STATE_GOING_TO_SLEEP  // Transition state — triggers deep sleep on next loop iteration
};
SystemState sysState = STATE_BOOT_BATTERY;

// ── Runtime state ─────────────────────────────────────────
bool          isConnected            = false;
uint8_t       currentBattery         = 0;
uint8_t       lastPb1BleState        = 255;
uint8_t       currentPb1State        = 0;
unsigned long batteryShowStart       = 0;
unsigned long lastBatCheck           = 0;
unsigned long lastBlinkToggle        = 0;
unsigned long lastLogTime            = 0;
unsigned long lastConnectionActivity = 0;
unsigned long lastPb1ActivityTime    = 0;
bool          blinkState             = false;

// ── PWR_BUTTON tracker (short press / long-press-hold) ─────
struct ButtonTracker {
  bool          lastRaw          = HIGH;  // Raw pin read from last loop iteration
  bool          debounced        = HIGH;  // Stable debounced state
  unsigned long lastDebounceTime = 0;     // Timestamp of last raw state change (for debounce)
  unsigned long pressStartTime   = 0;     // Timestamp when current press began
  bool          longPressFired   = false; // True once the long-press threshold has already fired for this hold
  bool          pressedEvent     = false; // Short-press (release-before-threshold) event flag, cleared each call
  bool          longPressEvent   = false; // Long-press-threshold-reached event flag, cleared each call
};
ButtonTracker pwrBtn;

// ── Trigger (TRIGGER_LATCH) debounce ───────────────────────
bool          pb1LastRaw      = HIGH;
bool          pb1Debounced    = HIGH;
unsigned long pb1DebounceTime = 0;

// ═══════════════════════════════════════════════
//  LED helpers
// ═══════════════════════════════════════════════

// Sets blue LED brightness directly, 0 (off) - 255 (full brightness).
// Handles active-HIGH polarity internally (duty is inverted for active-LOW parts,
// but this LED is active-HIGH so duty maps straight through).
void setBlueLEDBrightness(uint8_t duty) {
  ledcWrite(BT_LED, duty);
}

// Back-compat on/off helper — now drives full brightness or off via PWM.
void setBlueLED(bool on) {
  setBlueLEDBrightness(on ? BLUE_BRIGHT_CONNECTED : 0);
}

void rgOff() { digitalWrite(LED_RED, LED_OFF); digitalWrite(LED_GREEN, LED_OFF); }

void rgSet(bool r, bool g) {
  digitalWrite(LED_RED,   r ? LED_ON : LED_OFF);
  digitalWrite(LED_GREEN, g ? LED_ON : LED_OFF);
}

// Displays battery level as a color on the RG LED (3-tier):
//   >=70% → Green, 30–69% → Yellow (Red+Green), <30% → Red
void showBatteryColor(uint8_t pct) {
  if (pct >= BATTERY_HIGH_THRESHOLD)      rgSet(false, true);   // Green
  else if (pct >= BATTERY_MID_THRESHOLD)  rgSet(true,  true);   // Yellow
  else                                    rgSet(true,  false);  // Red
}

// ═══════════════════════════════════════════════
//  Battery ADC (Beetle's own voltage-divider formula)
// ═══════════════════════════════════════════════

uint8_t readBatteryPercent() {
  int rawADC = analogRead(BAT_ADC);
  float vbat = (rawADC / 4095.0) * 3.3 * 2.0;             // Beetle's own divider ratio
  float pct  = (vbat - 3.3f) / (4.2f - 3.3f) * 100.0f;    // Map to 0–100%
  return (uint8_t)constrain(pct, 0.0f, 100.0f);
}

void printStatus() {
  Serial.print("[" FW_VERSION "] Bat="); Serial.print(currentBattery);
  Serial.print("% BLE="); Serial.print(isConnected ? "CONNECTED" : "DISCONNECTED");
  Serial.print(" State="); Serial.println(sysState);
}

// ═══════════════════════════════════════════════
//  PWR_BUTTON tracker: short-press vs. continuous long-press-hold
// ═══════════════════════════════════════════════

// Debounces PWR_BUTTON and detects two independent events (cleared at the start of every call):
//   pressedEvent   — fires once, on release, if the button was released BEFORE HOLD_BOOT_MS elapsed
//   longPressEvent — fires once, WHILE STILL HELD, the instant HOLD_BOOT_MS of continuous hold is reached
void updateButton(ButtonTracker &btn, int pin) {
  btn.pressedEvent = btn.longPressEvent = false;

  bool raw = digitalRead(pin);
  if (raw != btn.lastRaw) btn.lastDebounceTime = millis();
  btn.lastRaw = raw;
  if ((millis() - btn.lastDebounceTime) < DEBOUNCE_MS) return;  // still bouncing

  bool wasLow = (btn.debounced == LOW);
  btn.debounced = raw;
  bool isLow = (raw == LOW);

  if (!wasLow && isLow) {
    // Falling edge — press started
    btn.pressStartTime = millis();
    btn.longPressFired = false;
  } else if (wasLow && isLow) {
    // Still held — check for long-press threshold
    if (!btn.longPressFired && (millis() - btn.pressStartTime) >= HOLD_BOOT_MS) {
      btn.longPressFired = true;
      btn.longPressEvent = true;
    }
  } else if (wasLow && !isLow) {
    // Rising edge — released
    if (!btn.longPressFired) btn.pressedEvent = true;  // released early → short press
  }
}

// Debounces TRIGGER_LATCH — trigger sensor input.
void updatePB1() {
  bool raw = digitalRead(TRIGGER_LATCH);
  if (raw != pb1LastRaw) pb1DebounceTime = millis();
  pb1LastRaw = raw;
  if ((millis() - pb1DebounceTime) >= DEBOUNCE_MS) pb1Debounced = raw;
}

// ═══════════════════════════════════════════════
//  Deep Sleep
// ═══════════════════════════════════════════════

// Shuts down all outputs and enters ESP32 deep sleep. Only PWR_BUTTON
// (active-low) will wake (reset) the device — TRIGGER_LATCH is NOT a
// wake source, so pulling the trigger while asleep has no effect.
void enterDeepSleep() {
  rgOff(); setBlueLED(false);

  if (pServer != NULL) pServer->getAdvertising()->stop();
  BLEDevice::deinit(true);
  delay(100);

  esp_sleep_enable_ext1_wakeup((1ULL << PWR_BUTTON), ESP_EXT1_WAKEUP_ANY_LOW);
  esp_deep_sleep_start();
}

// ═══════════════════════════════════════════════
//  BLE callbacks
// ═══════════════════════════════════════════════

class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server) {
    isConnected = true;
    lastPb1BleState = 255;
    lastConnectionActivity = millis();
    const uint8_t* msg = (currentPb1State == 1) ? PB1_MSG_ON : PB1_MSG_OFF;
    pTxCharacteristic->setValue((uint8_t*)msg, PB1_MSG_LEN);
    Serial.println("[BLE] Device connected.");
  }
  void onDisconnect(BLEServer* server) {
    isConnected = false;
    lastConnectionActivity = millis();
    lastPb1BleState = 255;
    BLEDevice::startAdvertising();
    Serial.println("[BLE] Device disconnected — advertising restarted.");
  }
};

// ═══════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}
  Serial.println("[BOOT] Firmware " FW_VERSION);

  pinMode(TRIGGER_LATCH, INPUT_PULLUP);
  pinMode(PWR_BUTTON,    INPUT_PULLUP);
  pinMode(LED_RED,       OUTPUT);
  pinMode(LED_GREEN,     OUTPUT);

  // Blue LED runs on PWM (LEDC) instead of a plain digital pin, for brightness control.
  // Arduino-ESP32 core 3.x uses the new pin-based LEDC API (no channel argument).
  ledcAttach(BT_LED, BLUE_LED_PWM_FREQ, BLUE_LED_PWM_RES);

  setBlueLED(false); rgOff();

  // ── Wake Gate ──────────────────────────────────────
  // Every reset (power-on OR deep-sleep wake) lands here. PWR_BUTTON state is
  // read immediately, so the hold timer below is an exact HOLD_BOOT_MS window.
  //
  // Blue LED stays OFF for the entire duration of this gate: it must not
  // light up (blink or otherwise) until the hold has fully completed and
  // the system has transitioned into STATE_RUNNING territory.
  if (digitalRead(PWR_BUTTON) == HIGH && digitalRead(TRIGGER_LATCH) == HIGH) {
    // Reset wasn't caused by a qualifying wake source — go back to sleep.
    enterDeepSleep();
  }

  bool bootedByButton = false;
  unsigned long holdStart = millis();

  // Trigger pull wakes immediately and boots straight through (no hold required).
  if (digitalRead(TRIGGER_LATCH) == LOW) {
    bootedByButton = true;
  } else {
    while (digitalRead(PWR_BUTTON) == LOW) {
      if ((millis() - holdStart) >= HOLD_BOOT_MS) { bootedByButton = true; break; }
      delay(5);  // Tight poll, no LED activity, no other artificial delay
    }
  }

  if (!bootedByButton) {
    // Released before the full hold — this was a short press of PWR_BUTTON
    // while asleep (a wake caused by TRIGGER_LATCH always falls into the
    // bootedByButton==true branch above, so this path is PWR_BUTTON-only).
    // Peek at battery: show its color on the RG LED for SLEEP_PEEK_MS,
    // then go straight back to sleep — no BLE/full boot.
    unsigned long heldFor = millis() - holdStart;
    Serial.print("[BOOT] PWR_BUTTON released early after ");
    Serial.print(heldFor);
    Serial.println("ms — battery peek, then back to sleep.");

    uint8_t pct = readBatteryPercent();
    showBatteryColor(pct);
    delay(SLEEP_PEEK_MS);
    rgOff();

    enterDeepSleep();
  }

  // Held the full hold time (or woken by trigger) — proceed to boot.
  Serial.println("[BOOT] Booting.");

  currentBattery = readBatteryPercent();

  // ── BLE Init ──────────────────────────────────────
  BLEDevice::init("Trigger2");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService("00000001-0000-1000-8000-00805f9b34fb");
  pTxCharacteristic = pService->createCharacteristic(
      "00000002-0000-1000-8000-00805f9b34fb",
      BLECharacteristic::PROPERTY_NOTIFY);
  pTxCharacteristic->addDescriptor(new BLE2902());
  pTxCharacteristic->setValue((uint8_t*)PB1_MSG_OFF, PB1_MSG_LEN);
  pService->start();
  pServer->getAdvertising()->start();

  Serial.println("[BOOT] Trigger OFF : 30-0A");
  Serial.println("[BOOT] Trigger ON  : 31-0A");

  // Initialize all timestamps to now
  batteryShowStart       = millis();
  lastConnectionActivity = millis();
  lastPb1ActivityTime    = millis();
  lastBatCheck           = millis();
  lastLogTime            = millis();
  sysState               = STATE_BOOT_BATTERY;
  pwrBtn                 = ButtonTracker();
}

// ═══════════════════════════════════════════════
//  LOOP
// ═══════════════════════════════════════════════
void loop() {
  unsigned long now = millis();

  // ── Inputs ────────────────────────────────────────
  updateButton(pwrBtn, PWR_BUTTON);  // Short-press / long-press-hold events
  updatePB1();                       // Debounce trigger input

  // ── Trigger → BLE notify ──────────────────────────
  currentPb1State = (pb1Debounced == LOW) ? 1 : 0;

  if (currentPb1State != lastPb1BleState) {
    lastPb1BleState     = currentPb1State;
    lastPb1ActivityTime = now;

    const uint8_t* triggerMsg = (currentPb1State == 1) ? PB1_MSG_ON : PB1_MSG_OFF;
    pTxCharacteristic->setValue((uint8_t*)triggerMsg, PB1_MSG_LEN);
    if (isConnected) {
      pTxCharacteristic->notify();
    }
    Serial.print("[TRIGGER] Sent: ");
    Serial.println(currentPb1State == 1 ? "31-0A" : "30-0A");
  }

  // ── Timeout / sleep ───────────────────────────────
  if (isConnected) lastConnectionActivity = now;

  if (!isConnected && (now - lastConnectionActivity > CONN_TIMEOUT_MS)) {
    Serial.println("[TIMEOUT] No connection for 15 min.");
    sysState = STATE_GOING_TO_SLEEP;
  }
  if (now - lastPb1ActivityTime > PB1_TIMEOUT_MS) {
    Serial.println("[TIMEOUT] Trigger idle 15 min.");
    sysState = STATE_GOING_TO_SLEEP;
  }

  // ── Battery ───────────────────────────────────────
  if (now - lastBatCheck > BATTERY_CHECK_INTERVAL) {
    lastBatCheck   = now;
    currentBattery = readBatteryPercent();
  }

  if (now - lastLogTime > LOG_INTERVAL) {
    lastLogTime = now;
    printStatus();
  }

  // ── RG LED (battery status) ────────────────────────
  // Shown during the initial post-boot window, or for BATTERY_SHOW_MS after a runtime short press.
  bool showRG = (sysState == STATE_BOOT_BATTERY)
             || (sysState == STATE_RUNNING && (now - batteryShowStart < BATTERY_SHOW_MS));
  if (showRG) showBatteryColor(currentBattery);
  else        rgOff();

  // ── Blue LED (BLE status) ──────────────────────────
  // Only active once we've reached this point in loop() — i.e. strictly
  // after the boot hold has completed — satisfying the "off during hold"
  // requirement by construction (loop() only runs post-boot).
  if (isConnected) {
    setBlueLEDBrightness(BLUE_BRIGHT_CONNECTED);   // Solid blue = connected
  } else {
    if (now - lastBlinkToggle >= BLE_BLINK_INTERVAL) {
      lastBlinkToggle = now;
      blinkState = !blinkState;
      setBlueLEDBrightness(blinkState ? BLUE_BRIGHT_BLINK : 0);  // Blinking blue = advertising
    }
  }

  // ── State machine ─────────────────────────────────
  switch (sysState) {
    case STATE_BOOT_BATTERY:
      // Transition to RUNNING once the initial battery display window elapses.
      if (now - batteryShowStart >= BATTERY_SHOW_MS) sysState = STATE_RUNNING;
      if (pwrBtn.longPressEvent) sysState = STATE_GOING_TO_SLEEP;  // hold shortcuts straight to sleep
      break;

    case STATE_RUNNING:
      // Short press: re-show battery status for BATTERY_SHOW_MS.
      if (pwrBtn.pressedEvent) {
        currentBattery   = readBatteryPercent();
        batteryShowStart = now;
        Serial.println("[PWR] Short press — battery check (LED only).");
      }
      // Long press (full hold): graceful shutdown.
      if (pwrBtn.longPressEvent) {
        Serial.println("[PWR] Long press — shutting down.");
        sysState = STATE_GOING_TO_SLEEP;
      }
      break;

    case STATE_GOING_TO_SLEEP:
      Serial.println("[SLEEP] Entering deep sleep.");
      setBlueLED(false);        // Blue LED off first
      rgSet(true, false);       // Red indicator — sleep is about to happen
      delay(1000);
      rgOff();
      enterDeepSleep();  // Disconnects BLE, kills LEDs, then deep sleep
      break;
  }

  delay(10);
}