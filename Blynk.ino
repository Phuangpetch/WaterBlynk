/* Fill-in information from Blynk Device Info here */
#define BLYNK_TEMPLATE_ID "TMPL6Qtgi-l1V"
#define BLYNK_TEMPLATE_NAME "Project"
#define BLYNK_AUTH_TOKEN "iVd6oG2B-f5_ewmgMbq2aw8wEHTGOaFg"

/* Comment this out to disable prints and save space */
#define BLYNK_PRINT Serial

#include <ESP8266WiFi.h>
#include <BlynkSimpleEsp8266.h>

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <NewPing.h>

// ================= WiFi =================
char ssid[] = "internet";
char pass[] = "123456789";

// ================= LCD =================
// Keep exactly this style (no Wire.begin() added)
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ================= Ultrasonic (NewPing) =================
#define TRIGGER_PIN  D5
#define ECHO_PIN     D6
#define MAX_DISTANCE 200
NewPing sonar(TRIGGER_PIN, ECHO_PIN, MAX_DISTANCE);

// ================= IO =================
static const uint8_t PIN_MODE  = D3; // INPUT_PULLUP, LOW=AUTO, HIGH=MANUAL
static const uint8_t PIN_SW    = D4; // INPUT_PULLUP, LOW=request ON (manual)
static const uint8_t PIN_FLOAT = D0; // INPUT, ACTIVE HIGH (HIGH=FULL cut-off)

// Pump1 + Pump2
static const uint8_t PIN_PUMP1 = D7; // OUTPUT, Active HIGH
static const uint8_t PIN_PUMP2 = D8; // OUTPUT, Active HIGH (GPIO15, must be LOW at boot)

// ================= Ultrasonic mapping =================
static const float FULL_DISTANCE_CM  = 3.0f;
static const float EMPTY_DISTANCE_CM = 14.0f;

// ================= Timing =================
static const uint32_t ULTRA_PERIOD_MS = 200;
static const uint32_t LCD_PAGE_MS     = 1000;
static const uint32_t DEBUG_PERIOD_MS = 1000;

// Failover rule
static const uint32_t PUMP1_CHECK_MS = 30000UL;   // 30 seconds
static const int      LEVEL_INCREASE_MIN_PCT = 1; // at least +1% considered "increased"

// ================= State =================
static uint32_t tUltra = 0;
static uint32_t tLcd   = 0;
static uint32_t tDbg   = 0;
static uint32_t bootMs = 0;

static bool ultraValid = false;
static float lastDistanceCm = 0.0f;
static int lastLevelPct = 0;

static bool modeAuto = false;
static bool modeManual = true;

static bool swRequest = false;     // D4 LOW
static bool floatFull = false;     // D0 HIGH

// Active pump selection
// 1 = Pump1 (D7), 2 = Pump2 (D8)
static uint8_t activePump = 1;

// Pump outputs
static bool pump1On = false;
static bool pump2On = false;

// Pump1 "no increase" watchdog
static bool     pump1WatchArmed = false;
static uint32_t pump1StartMs = 0;
static int      pump1StartLevelPct = 0;

// ================= Blynk =================
// V0 = percent 0..100
// V1 = float (1=FULL, 0=NOT FULL)
// V2 = pump remote request (1=REQUEST ON, 0=NO REQUEST) independent from switches
BlynkTimer timer;
static volatile uint8_t v2RemoteReq = 0;

BLYNK_WRITE(V2) {
  v2RemoteReq = (uint8_t)param.asInt();
}

// ================= Helpers =================
static float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static int distanceToPercent(float distanceCm) {
  float denom = (EMPTY_DISTANCE_CM - FULL_DISTANCE_CM);
  if (denom <= 0.0001f) return 0;

  float pct = ((EMPTY_DISTANCE_CM - distanceCm) / denom) * 100.0f;
  pct = clampFloat(pct, 0.0f, 100.0f);
  return (int)(pct + 0.5f);
}

static inline void pumpApplyBoth(bool p1On, bool p2On) {
  pump1On = p1On;
  pump2On = p2On;
  digitalWrite(PIN_PUMP1, p1On ? HIGH : LOW);
  digitalWrite(PIN_PUMP2, p2On ? HIGH : LOW);
}

static inline void pumpAllOffReset() {
  pumpApplyBoth(false, false);
  activePump = 1;
  pump1WatchArmed = false;
  pump1StartMs = 0;
  pump1StartLevelPct = 0;
}

// ================= LCD Helpers =================
static void lcdClearRow(uint8_t row) {
  lcd.setCursor(0, row);
  lcd.print("                ");
}

static String crop16(const String& s) {
  if (s.length() <= 16) return s;
  return s.substring(0, 16);
}

static void lcdCenterRow(uint8_t row, const String& text) {
  String t = crop16(text);
  int pad = (16 - (int)t.length()) / 2;
  if (pad < 0) pad = 0;

  lcdClearRow(row);
  lcd.setCursor((uint8_t)pad, row);
  lcd.print(t);
}

static void lcdLabelValueCenter(const String& label, const String& value) {
  lcdCenterRow(0, label);
  lcdCenterRow(1, value);
}

// ================= Serial Dashboard =================
static const uint8_t BOX_W = 52;

static void printRepeat(char c, uint8_t n) {
  for (uint8_t i = 0; i < n; i++) Serial.print(c);
}

static void printBoxTop() {
  Serial.print('+');
  printRepeat('-', BOX_W - 2);
  Serial.println('+');
}

static void printBoxBottom() {
  Serial.print('+');
  printRepeat('-', BOX_W - 2);
  Serial.println('+');
}

static void printCenteredLine(const String &text) {
  String t = text;
  uint8_t innerW = BOX_W - 2;

  if (t.length() > innerW) t = t.substring(0, innerW);

  int spaces = (int)innerW - (int)t.length();
  int left = spaces / 2;
  int right = spaces - left;

  Serial.print('|');
  printRepeat(' ', (uint8_t)left);
  Serial.print(t);
  printRepeat(' ', (uint8_t)right);
  Serial.println('|');
}

static String boolToHighLow(bool v) {
  return v ? "HIGH" : "LOW";
}

// ================= Blynk push =================
static void blynkPush() {
  Blynk.virtualWrite(V0, ultraValid ? lastLevelPct : -1);
  Blynk.virtualWrite(V1, floatFull ? 1 : 0);
}

// ================= LCD: WiFi waiting screen =================
static void lcdShowWifiWait() {
  lcdCenterRow(0, "SSID: internet");
  lcdCenterRow(1, "PASS: 123456789");
}

// ================= LCD Pages (after connected) =================
static uint8_t page = 0;
static const uint8_t PAGE_COUNT = 11;

static String onOff(bool v) {
  return v ? "ON" : "OFF";
}
static String autoManual(bool autoMode) {
  return autoMode ? "AUTO" : "MANUAL";
}

static String uptimeText() {
  uint32_t up = (millis() - bootMs) / 1000UL;
  uint32_t hh = up / 3600UL;
  uint32_t mm = (up % 3600UL) / 60UL;
  uint32_t ss = up % 60UL;

  String s;
  if (hh < 10) s += "0";
  s += String(hh);
  s += ":";
  if (mm < 10) s += "0";
  s += String(mm);
  s += ":";
  if (ss < 10) s += "0";
  s += String(ss);
  return s;
}

static void renderPage(uint8_t p) {
  switch (p) {
    case 0: {
        lcdLabelValueCenter("SYSTEM STATUS", "READY");
      } break;

    case 1: {
        lcdLabelValueCenter("MODE", autoManual(modeAuto));
      } break;

    case 2: {
        String v = ultraValid ? (String(lastLevelPct) + " %") : "INVALID";
        lcdLabelValueCenter("WATER LEVEL", v);
      } break;

    case 3: {
        String v = ultraValid ? (String(lastDistanceCm, 1) + " CM") : "INVALID";
        lcdLabelValueCenter("DISTANCE", v);
      } break;

    case 4: {
        lcdLabelValueCenter("FLOAT SWITCH", floatFull ? "FULL" : "NOT FULL");
      } break;

    case 5: {
        // Show which pump is active and ON/OFF
        String v = String("P") + String(activePump) + " " +
                   String((activePump == 1) ? onOff(pump1On) : onOff(pump2On));
        lcdLabelValueCenter("ACTIVE PUMP", v);
      } break;

    case 6: {
        lcdLabelValueCenter("PUMP1 OUTPUT", onOff(pump1On));
      } break;

    case 7: {
        lcdLabelValueCenter("PUMP2 OUTPUT", onOff(pump2On));
      } break;

    case 8: {
        lcdLabelValueCenter("MANUAL SWITCH", swRequest ? "ACTIVE" : "INACTIVE");
      } break;

    case 9: {
        lcdLabelValueCenter("BLYNK V2 REQ", onOff(v2RemoteReq != 0));
      } break;

    case 10: {
        lcdLabelValueCenter("UPTIME", uptimeText());
      } break;

    default: {
        lcdLabelValueCenter("PAGE ERROR", "RESET...");
      } break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(30);

  pinMode(PIN_MODE, INPUT_PULLUP);
  pinMode(PIN_SW, INPUT_PULLUP);
  pinMode(PIN_FLOAT, INPUT);

  pinMode(PIN_PUMP1, OUTPUT);
  pinMode(PIN_PUMP2, OUTPUT);

  // Ensure both pumps OFF immediately (and keep D8 LOW at boot runtime)
  pumpApplyBoth(false, false);

  // LCD (keep style)
  lcd.begin();
  lcd.backlight();

  // While connecting, show SSID/PASS (CENTER)
  lcdShowWifiWait();

  // Blynk connect (blocks until connected)
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);

  timer.setInterval(1000L, blynkPush);

  bootMs = millis();
  tUltra = bootMs;
  tLcd   = bootMs;
  tDbg   = bootMs;

  page = 0;
  lcd.clear();
  renderPage(page);
}

void loop() {
  Blynk.run();
  timer.run();

  uint32_t now = millis();

  // -------- Read inputs --------
  bool rawModeHigh  = (digitalRead(PIN_MODE) == HIGH);
  bool rawSwHigh    = (digitalRead(PIN_SW) == HIGH);
  bool rawFloatHigh = (digitalRead(PIN_FLOAT) == HIGH);

  modeManual = rawModeHigh;
  modeAuto   = !modeManual;
  swRequest  = !rawSwHigh;
  floatFull  = rawFloatHigh;

  // -------- Ultrasonic --------
  if ((uint32_t)(now - tUltra) >= ULTRA_PERIOD_MS) {
    tUltra = now;

    unsigned int d = sonar.ping_cm();
    if (d == 0) {
      ultraValid = false;
    } else {
      ultraValid = true;
      float distanceCm = (float)d;
      distanceCm = clampFloat(distanceCm, FULL_DISTANCE_CM, EMPTY_DISTANCE_CM);
      lastDistanceCm = distanceCm;
      lastLevelPct = distanceToPercent(distanceCm);
    }
  }

  // -------- Pump request logic (same as your original) --------
  bool shouldPumpOn = false;

  if (floatFull) {
    shouldPumpOn = false; // Safety: FULL => OFF always
  } else {
    bool reqAuto   = modeAuto;                    // AUTO => request ON
    bool reqManual = (modeManual && swRequest);   // MANUAL + switch => request ON
    bool reqV2     = (v2RemoteReq != 0);          // Blynk V2 => request ON
    shouldPumpOn = (reqAuto || reqManual || reqV2);
  }

  // -------- Apply pump selection + failover --------
  if (!shouldPumpOn || floatFull) {
    // Any OFF condition resets everything
    if (pump1On || pump2On) {
      pumpAllOffReset();
    } else {
      // Still reset logic even if already off (keeps deterministic)
      activePump = 1;
      pump1WatchArmed = false;
    }
  } else {
    // shouldPumpOn == true and not FULL
    if (activePump == 1) {
      // Ensure only pump1 ON
      if (!pump1On || pump2On) pumpApplyBoth(true, false);

      // Arm watchdog only when ultrasonic valid
      if (ultraValid) {
        if (!pump1WatchArmed) {
          pump1WatchArmed = true;
          pump1StartMs = now;
          pump1StartLevelPct = lastLevelPct;
        } else {
          // After 30s, check if water increased (based on ultrasonic percent)
          if ((uint32_t)(now - pump1StartMs) >= PUMP1_CHECK_MS) {
            int delta = lastLevelPct - pump1StartLevelPct;

            if (delta >= LEVEL_INCREASE_MIN_PCT) {
              // Water increased => keep Pump1, restart 30s window from current level
              pump1StartMs = now;
              pump1StartLevelPct = lastLevelPct;
            } else {
              // No increase => switch to Pump2
              activePump = 2;
              pumpApplyBoth(false, true);
            }
          }
        }
      }
    } else {
      // activePump == 2
      // Ensure only pump2 ON
      if (pump1On || !pump2On) pumpApplyBoth(false, true);
    }
  }

  // -------- LCD pages rotate (1 sec) --------
  if ((uint32_t)(now - tLcd) >= LCD_PAGE_MS) {
    tLcd = now;
    page++;
    if (page >= PAGE_COUNT) page = 0;
    renderPage(page);
  }

  // -------- Serial debug (1 sec) --------
  if ((uint32_t)(now - tDbg) >= DEBUG_PERIOD_MS) {
    tDbg = now;

    printBoxTop();
    printCenteredLine("WATER LEVEL + PUMP1/PUMP2 + BLYNK + SWITCH (ESP8266)");
    printCenteredLine(" ");

    if (ultraValid) {
      printCenteredLine("DISTANCE : " + String(lastDistanceCm, 1) + " CM");
      printCenteredLine("LEVEL : " + String(lastLevelPct) + " %");
    } else {
      printCenteredLine("DISTANCE : INVALID");
      printCenteredLine("LEVEL : INVALID");
    }

    printCenteredLine(" ");
    printCenteredLine(String("MODE : ") + (modeAuto ? "AUTO" : "MANUAL"));
    printCenteredLine("FLOAT : " + String(floatFull ? "FULL" : "NOT FULL"));
    printCenteredLine("SWITCH REQUEST : " + String(swRequest ? "ON" : "OFF"));
    printCenteredLine("BLYNK V2 REQUEST : " + String(v2RemoteReq ? "ON" : "OFF"));

    printCenteredLine("ACTIVE PUMP : " + String(activePump == 1 ? "PUMP1" : "PUMP2"));
    printCenteredLine("PUMP1 OUTPUT : " + String(boolToHighLow(pump1On)));
    printCenteredLine("PUMP2 OUTPUT : " + String(boolToHighLow(pump2On)));

    if (pump1WatchArmed) {
      uint32_t sec = (now - pump1StartMs) / 1000UL;
      printCenteredLine("PUMP1 TIMER : " + String(sec) + " S");
      printCenteredLine("LEVEL START : " + String(pump1StartLevelPct) + " %");
    } else {
      printCenteredLine("PUMP1 TIMER : -");
      printCenteredLine("LEVEL START : -");
    }

    printBoxBottom();
    Serial.println();
  }

  yield();
}
