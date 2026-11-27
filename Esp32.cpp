// ESP32 - Receiver: RF Remote Mode + WiFi Lane-Follow Mode, switched by GPIO 39
//
// GPIO 39 driven by the Raspberry Pi 5:
//   LOW  (0) = Remote control mode  -> drives from the RW-630 joystick packets
//   HIGH (1) = WiFi mode            -> drives from L,R commands sent by the Pi's
//                                      lane-follow algorithm over a TCP socket
//
// The ESP32 hosts its own WiFi Access Point - the Pi connects directly to it,
// no external router needed.
//
// Obstacle avoidance (blocks forward only), the failsafe stop, and the LED
// indicator all apply in BOTH modes.

#include <RCSwitch.h>
#include <WiFi.h>
#include <ESPmDNS.h>

RCSwitch mySwitch = RCSwitch();

#define RX_PIN   27
#define MODE_PIN 39   // Pi GPIO -> here. LOW = remote, HIGH = WiFi/lane-follow

// Motor driver (XY-160D)
#define ENA 17
#define IN1 16
#define IN2 23
#define ENB 4
#define IN3 18
#define IN4 19

// LEDs (via TB6612 PWMA/PWMB) - capped at 128 (50% duty) to protect the LEDs
#define LED1 13
#define LED2 14
const int LED_MAX_DUTY = 128;

// Ultrasonic sensor (HC-SR04)
#define TRIG_PIN 25
#define ECHO_PIN 26
const float OBSTACLE_DIST       = 15.0; // cm - enter obstacle-blocked state below this
const float OBSTACLE_CLEAR_DIST = 20.0; // cm - must read above this to clear (hysteresis)

// ---- WiFi settings - joins the same hotspot the Pi is on ----
const char* WIFI_SSID     = "YOUR_HOTSPOT_SSID";
const char* WIFI_PASSWORD = "YOUR_HOTSPOT_PASSWORD";
WiFiServer wifiServer(5000);
WiFiClient wifiClient;

const int DEADZONE                    = 15;   // out of 63 range for steer/throttle
const unsigned long FAILSAFE_MS       = 500;   // no valid RF packet for this long = signal lost
const unsigned long WIFI_FAILSAFE_MS  = 500;   // no valid WiFi command for this long = signal lost
const unsigned long HOLD_TIME_CRUISE  = 2000;  // ms both buttons held to toggle cruise
const unsigned long TAP_MAX_TIME      = 600;   // ms - press+release faster than this = a "tap"
const unsigned long OBSTACLE_BLINK_MS = 200;   // blink interval when obstacle detected

bool wifiMode = false;       // current mode, read from MODE_PIN each loop
bool prevWifiMode = false;   // to detect mode transitions

// ---- RF / remote control state ----
unsigned long lastPacketTime = 0;
bool cruiseActive = false;
bool bothHeldTriggered = false;
unsigned long bothHeldStart = 0;
bool prevSteerBtn = false, prevThrotBtn = false;
unsigned long steerBtnDownTime = 0, throtBtnDownTime = 0;
int lastSteerOffset = 0;
int lastThrotOffset = 0;
int lastSpeedCap = 200;

// ---- WiFi / lane-follow state ----
int lastWifiLeft = 0;
int lastWifiRight = 0;
unsigned long lastWifiCmdTime = 0;

// ---- Obstacle state ----
bool obstacleClose = false;
bool obstacleBlinkState = false;
unsigned long lastObstacleBlink = 0;

// ---- Breathing LED state ----
int breathBrightness = 0;
int breathDir = 1;
unsigned long lastBreathUpdate = 0;
const unsigned long BREATH_STEP_MS = 15;

void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(LED1, OUTPUT); pinMode(LED2, OUTPUT);
  pinMode(MODE_PIN, INPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  stopMotors();

  mySwitch.enableReceive(RX_PIN);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi hotspot");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected. IP address: ");
  Serial.println(WiFi.localIP());

  if (MDNS.begin("robot")) {
    Serial.println("mDNS ready - reachable at robot.local");
  } else {
    Serial.println("mDNS failed to start - use the IP address above instead");
  }

  wifiServer.begin();

  Serial.println("Receiver ready.");
}

void loop() {
  wifiMode = digitalRead(MODE_PIN);

  if (wifiMode != prevWifiMode) {
    // Mode just changed - stop immediately so no stale command drives the robot
    stopMotors();
    cruiseActive = false;
    Serial.print("Mode switched to: ");
    Serial.println(wifiMode ? "WiFi / Lane-Follow" : "RF Remote");
    prevWifiMode = wifiMode;
  }

  if (wifiMode) {
    handleWiFiInput();
  } else {
    handleRFInput();
  }

  // ---- Distance check (always active, both modes) ----
  float distance = readDistanceCM();
  bool wasClose = obstacleClose;
  if (distance > 0) {
    if (!obstacleClose && distance < OBSTACLE_DIST) obstacleClose = true;
    else if (obstacleClose && distance > OBSTACLE_CLEAR_DIST) obstacleClose = false;
  }
  if (obstacleClose && !wasClose) {
    lastObstacleBlink = millis();
    obstacleBlinkState = true;
  }

  // ---- Compute drive output for whichever mode is active ----
  bool signalOk;
  int leftSpeed, rightSpeed;

  if (wifiMode) {
    signalOk = (millis() - lastWifiCmdTime <= WIFI_FAILSAFE_MS);
    leftSpeed  = constrain(lastWifiLeft, -255, 255);
    rightSpeed = constrain(lastWifiRight, -255, 255);
  } else {
    signalOk = (millis() - lastPacketTime <= FAILSAFE_MS);
    int throttleValue = cruiseActive ? lastSpeedCap : map(abs(lastThrotOffset), 0, 63, 0, lastSpeedCap) * (lastThrotOffset < 0 ? -1 : 1);
    int steerValue     = map(abs(lastSteerOffset), 0, 63, 0, lastSpeedCap) * (lastSteerOffset < 0 ? -1 : 1);
    leftSpeed  = constrain(throttleValue - steerValue, -lastSpeedCap, lastSpeedCap);
    rightSpeed = constrain(throttleValue + steerValue, -lastSpeedCap, lastSpeedCap);
  }

  if (!signalOk) {
    stopMotors();
    cruiseActive = false;
    updateBreathingLED();
    return;
  }

  // Obstacle blocks FORWARD only - clamp each wheel individually
  if (obstacleClose) {
    leftSpeed  = min(leftSpeed, 0);
    rightSpeed = min(rightSpeed, 0);
  }

  driveMotor(ENA, IN1, IN2, leftSpeed);
  driveMotor(ENB, IN3, IN4, rightSpeed);

  if (obstacleClose) {
    blinkObstacleLED();
  } else {
    setLEDsSolid();
  }
}

// ==================== RF / REMOTE MODE ====================

void handleRFInput() {
  if (mySwitch.available()) {
    uint32_t value = mySwitch.getReceivedValue();

    if (value != 0) {
      uint8_t steerX   = (value >> 25) & 0x7F;
      uint8_t throtY   = (value >> 18) & 0x7F;
      uint8_t speed    = (value >> 10) & 0xFF;
      uint8_t flags    = (value >> 8) & 0x03;
      uint8_t checksum = value & 0xFF;

      uint8_t expected = (steerX + throtY + speed + flags) & 0xFF;

      if (checksum == expected) {
        lastPacketTime = millis();
        bool steerBtn = flags & 0x01;
        bool throtBtn = (flags >> 1) & 0x01;

        handleButtons(steerBtn, throtBtn);

        int steerOffset = (int)steerX - 64;
        int throtOffset = (int)throtY - 64;
        if (abs(steerOffset) < DEADZONE) steerOffset = 0;
        if (abs(throtOffset) < DEADZONE) throtOffset = 0;

        if (cruiseActive && throtOffset != 0) {
          cruiseActive = false;
          Serial.println("Cruise cancelled - throttle moved");
        }

        lastSteerOffset = steerOffset;
        lastThrotOffset = throtOffset;
        lastSpeedCap = speed;
      } else {
        Serial.println("Checksum mismatch - packet dropped");
      }
    }
    mySwitch.resetAvailable();
  }
}

void handleButtons(bool steerBtn, bool throtBtn) {
  if (steerBtn && !prevSteerBtn) steerBtnDownTime = millis();
  if (!steerBtn && prevSteerBtn) {
    if (millis() - steerBtnDownTime < TAP_MAX_TIME) triggerEmergencyStop();
  }
  if (throtBtn && !prevThrotBtn) throtBtnDownTime = millis();
  if (!throtBtn && prevThrotBtn) {
    if (millis() - throtBtnDownTime < TAP_MAX_TIME) triggerEmergencyStop();
  }
  prevSteerBtn = steerBtn;
  prevThrotBtn = throtBtn;

  if (steerBtn && throtBtn) {
    if (bothHeldStart == 0) bothHeldStart = millis();
    if (!bothHeldTriggered && millis() - bothHeldStart >= HOLD_TIME_CRUISE) {
      cruiseActive = !cruiseActive;
      bothHeldTriggered = true;
      Serial.print("Cruise control: ");
      Serial.println(cruiseActive ? "ON" : "OFF");
    }
  } else {
    bothHeldStart = 0;
    bothHeldTriggered = false;
  }
}

void triggerEmergencyStop() {
  Serial.println("EMERGENCY STOP");
  cruiseActive = false;
  lastSteerOffset = 0;
  lastThrotOffset = 0;
}

// ==================== WIFI / LANE-FOLLOW MODE ====================
// Pi connects to the ESP32's AP (192.168.4.1, port 5000) and sends lines like:
//   "120,120\n"   -> left=120, right=120 (drive forward)
//   "-80,80\n"    -> pivot turn
//   "0,0\n"       -> stop
// Send a fresh command at least every ~300ms to stay under the failsafe timeout.

void handleWiFiInput() {
  if (!wifiClient || !wifiClient.connected()) {
    wifiClient = wifiServer.available();
  }

  if (wifiClient && wifiClient.connected() && wifiClient.available()) {
    String line = wifiClient.readStringUntil('\n');
    line.trim();

    int commaIdx = line.indexOf(',');
    if (commaIdx > 0) {
      int l = line.substring(0, commaIdx).toInt();
      int r = line.substring(commaIdx + 1).toInt();
      lastWifiLeft = constrain(l, -255, 255);
      lastWifiRight = constrain(r, -255, 255);
      lastWifiCmdTime = millis();
    }
  }
}

// ==================== SHARED: MOTORS, SENSOR, LEDS ====================

void driveMotor(int enaPin, int in1Pin, int in2Pin, int speed) {
  if (speed > 0) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
  } else if (speed < 0) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
  } else {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
  }
  analogWrite(enaPin, abs(speed));
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

float readDistanceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 6000); // ~1m max range, keeps loop fast
  if (duration == 0) return -1;

  return (duration * 0.0343) / 2.0;
}

void setLEDsSolid() {
  analogWrite(LED1, LED_MAX_DUTY);
  analogWrite(LED2, LED_MAX_DUTY);
}

void blinkObstacleLED() {
  if (millis() - lastObstacleBlink >= OBSTACLE_BLINK_MS) {
    lastObstacleBlink = millis();
    obstacleBlinkState = !obstacleBlinkState;
    analogWrite(LED1, obstacleBlinkState ? LED_MAX_DUTY : 0);
    analogWrite(LED2, obstacleBlinkState ? LED_MAX_DUTY : 0);
  }
}

void updateBreathingLED() {
  if (millis() - lastBreathUpdate >= BREATH_STEP_MS) {
    lastBreathUpdate = millis();
    breathBrightness += breathDir * 4;
    if (breathBrightness >= LED_MAX_DUTY) { breathBrightness = LED_MAX_DUTY; breathDir = -1; }
    if (breathBrightness <= 0)            { breathBrightness = 0;            breathDir = 1;  }
    analogWrite(LED1, breathBrightness);
    analogWrite(LED2, breathBrightness);
  }
}