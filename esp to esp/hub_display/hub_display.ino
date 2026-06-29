/*
 * ======================================================
 *  ESP32 #4 — Hub Display Node
 *  OLED (SSD1306 128x64) + Passive Buzzer + 3 Buttons
 * ======================================================
 *
 * Receives sensor data from 3 ESP32 nodes via UDP broadcast,
 * displays data on an OLED screen, and triggers a buzzer
 * when alert thresholds are exceeded.
 *
 * Screens:
 *   0 — Dashboard (all sensors overview)
 *   1 — Ultrasonic detail (distance + bar + alert)
 *   2 — Temp & Humidity detail (temp, humidity + alert)
 *   3 — Sound detail (level + bar + alert)
 *
 * Buttons:
 *   BTN1 (GPIO 12) — Cycle next screen
 *   BTN2 (GPIO 14) — Toggle buzzer alarm for current sensor
 *   BTN3 (GPIO 27) — Toggle servo on ESP32 #3
 *
 * Wiring:
 *   OLED SDA     → GPIO 21
 *   OLED SCL     → GPIO 22
 *   OLED VCC     → 3.3V
 *   OLED GND     → GND
 *   Buzzer +     → GPIO 25
 *   Buzzer -     → GND
 *   Button 1     → GPIO 12 to GND (INPUT_PULLUP)
 *   Button 2     → GPIO 14 to GND (INPUT_PULLUP)
 *   Button 3     → GPIO 27 to GND (INPUT_PULLUP)
 *
 * Required Libraries (install via Arduino Library Manager):
 *   - Adafruit GFX Library
 *   - Adafruit SSD1306
 */

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

// ========== CONFIGURATION ==========
// WiFi credentials — CHANGE THESE to match your network
const char *WIFI_SSID = "jadepanget";
const char *WIFI_PASSWORD = "nigagiga";

// UDP settings
const int UDP_PORT = 4210;
const IPAddress BROADCAST_IP(255, 255, 255, 255); // For sending servo commands

// OLED display settings
const int SCREEN_WIDTH = 128;
const int SCREEN_HEIGHT = 64;
const int OLED_RESET = -1;  // No reset pin
const int OLED_ADDR = 0x3C; // Common I2C address for SSD1306

// Buzzer pin
const int BUZZER_PIN = 25;

// Button pins (wired to GND, using internal pull-up)
const int BTN_NEXT_PIN = 12;  // Cycle next screen
const int BTN_ALARM_PIN = 14; // Toggle alarm for current sensor
const int BTN_SERVO_PIN = 27; // Toggle servo on ESP32 #3

// Buzzer settings handled natively by tone()

// Alert thresholds
const float ULTRASONIC_ALERT_CM = 10.0; // Alert if distance < this (near)
const float TEMP_ALERT_HIGH_C = 30.0;   // Alert if temp > 30
const float TEMP_ALERT_LOW_C = -20.0;   // Alert if temp < -20
const int SOUND_ALERT_LEVEL = 800;      // Alert if sound level > this (loud)

// Timeout — if no data for this long, show "--"
const unsigned long SENSOR_TIMEOUT_MS = 5000;

// Debounce timing
const unsigned long DEBOUNCE_MS = 200;

// Display refresh rate
const unsigned long DISPLAY_REFRESH_MS = 250;
// ====================================

// OLED display object
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ========== BITMAP ICONS (16x16) ==========
const unsigned char epd_bitmap_thermometer [] PROGMEM = {
	0x01, 0x80, 0x01, 0x80, 0x02, 0x40, 0x02, 0x40, 0x02, 0x40, 0x02, 0x40, 0x02, 0xc0, 0x02, 0xc0, 
	0x02, 0xc0, 0x07, 0xe0, 0x07, 0xe0, 0x0f, 0xf0, 0x0f, 0xf0, 0x07, 0xe0, 0x03, 0xc0, 0x00, 0x00
};
const unsigned char epd_bitmap_drop [] PROGMEM = {
	0x01, 0x80, 0x01, 0x80, 0x03, 0xc0, 0x03, 0xc0, 0x07, 0xe0, 0x0f, 0xf0, 0x0f, 0xf0, 0x1f, 0xf8, 
	0x1f, 0xf8, 0x3f, 0xfc, 0x3f, 0xfc, 0x3f, 0xfc, 0x1f, 0xf8, 0x0f, 0xf0, 0x07, 0xe0, 0x00, 0x00
};
const unsigned char epd_bitmap_radar [] PROGMEM = {
	0x01, 0x80, 0x03, 0xc0, 0x06, 0x60, 0x0c, 0x30, 0x18, 0x18, 0x31, 0x8c, 0x23, 0xc4, 0x46, 0x62, 
	0x4c, 0x32, 0x48, 0x12, 0x40, 0x02, 0x41, 0x82, 0x43, 0xc2, 0x47, 0xe2, 0x47, 0xe2, 0x00, 0x00
};
const unsigned char epd_bitmap_speaker [] PROGMEM = {
	0x00, 0x00, 0x00, 0x80, 0x01, 0xc0, 0x03, 0xe0, 0x1f, 0xf0, 0x1f, 0xf8, 0x1f, 0xfc, 0x1f, 0xfc, 
	0x1f, 0xfc, 0x1f, 0xf8, 0x1f, 0xf0, 0x03, 0xe0, 0x01, 0xc0, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00
};
const unsigned char epd_bitmap_gear [] PROGMEM = {
	0x03, 0xc0, 0x03, 0xc0, 0x1f, 0xf8, 0x3f, 0xfc, 0x78, 0x1e, 0x70, 0x0e, 0xf3, 0xcf, 0xe7, 0xe7, 
	0xe7, 0xe7, 0xf3, 0xcf, 0x70, 0x0e, 0x78, 0x1e, 0x3f, 0xfc, 0x1f, 0xf8, 0x03, 0xc0, 0x03, 0xc0
};
const unsigned char epd_bitmap_bell [] PROGMEM = {
	0x03, 0xc0, 0x07, 0xe0, 0x07, 0xe0, 0x0f, 0xf0, 0x0f, 0xf0, 0x0f, 0xf0, 0x1f, 0xf8, 0x1f, 0xf8, 
	0x1f, 0xf8, 0x3f, 0xfc, 0x3f, 0xfc, 0x7f, 0xfe, 0xff, 0xff, 0x00, 0x00, 0x03, 0xc0, 0x01, 0x80
};
const unsigned char epd_bitmap_next [] PROGMEM = {
	0x00, 0x00, 0x11, 0x00, 0x19, 0x80, 0x1c, 0xc0, 0x1e, 0xe0, 0x1f, 0xf0, 0x1f, 0xf8, 0x1f, 0xfc, 
	0x1f, 0xf8, 0x1f, 0xf0, 0x1e, 0xe0, 0x1c, 0xc0, 0x19, 0x80, 0x11, 0x00, 0x00, 0x00, 0x00, 0x00
};

// WiFi UDP
WiFiUDP udp;

// ========== SENSOR DATA ==========
// Ultrasonic
float ultraDistance = -1.0;
unsigned long ultraLastRx = 0;

// Temperature & Humidity
float temperature = NAN;
float humidity = NAN;
unsigned long tempLastRx = 0;

// Sound
int soundLevel = -1;
unsigned long soundLastRx = 0;

// Servo (remote, on ESP32 #3)
int currentServoMode = 0; // 0=Stop, 1=Fwd, 2=Rev, 3=Tick

// ========== UI STATE ==========
int currentScreen = 0; // 0=Dashboard, 1=Ultrasonic, 2=Temp, 3=Sound, 4=Servo
const int TOTAL_SCREENS = 5;

// ========== BUTTON STATE ==========
bool lastBtnNext = HIGH;
bool lastBtnAlarm = HIGH;
bool lastBtnServo = HIGH;
unsigned long lastBtnNextTime = 0;
unsigned long lastBtnAlarmTime = 0;
unsigned long lastBtnServoTime = 0;

// ========== BUZZER STATE ==========
bool buzzerActive = false;
bool testAlarmPlaying = false;
int currentNote = 0;
unsigned long noteStartTime = 0;

// "1 1 pause 1 3" Melody pattern
const int aceMelody[] = {800, 0, 800, 0, 800, 0, 1200, 0};
const int aceDurations[] = {150, 50, 150, 300, 150, 50, 450, 800};
const int melodyLength = 8;

// ========== TIMING ==========
unsigned long lastDisplayUpdate = 0;
unsigned long lastServoTxTime = 0;

// ========== UDP BUFFER ==========
char packetBuffer[128];

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("=====================================");
  Serial.println(" ESP32 #4 — Hub Display Node");
  Serial.println("=====================================");

  // --- Initialize Buttons ---
  pinMode(BTN_NEXT_PIN, INPUT_PULLUP);
  pinMode(BTN_ALARM_PIN, INPUT_PULLUP);
  pinMode(BTN_SERVO_PIN, INPUT_PULLUP);

  // --- Initialize Buzzer ---
  pinMode(BUZZER_PIN, OUTPUT);
  noTone(BUZZER_PIN); // Start silent

  // --- Initialize OLED ---
  Wire.begin(21, 22);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("[OLED] ERROR: SSD1306 allocation failed!");
    while (true) {
      delay(1000);
    } // Halt — can't continue without display
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(20, 25);
  display.println("Connecting...");
  display.display();
  Serial.println("[OLED] Display initialized");

  // --- Connect to WiFi ---
  connectToWiFi();

  // --- Start UDP listener ---
  udp.begin(UDP_PORT);
  Serial.println("[UDP] Listening on port " + String(UDP_PORT));

  // Show initial dashboard
  display.clearDisplay();
  display.setCursor(10, 25);
  display.println("Waiting for data...");
  display.display();
}

void loop() {
  // Reconnect WiFi if lost
  if (WiFi.status() != WL_CONNECTED) {
    connectToWiFi();
  }

  // --- 1) Receive UDP packets ---
  receiveUDP();

  // --- 2) Handle button input ---
  handleButtons();

  // --- 3) Check alarm conditions and drive buzzer ---
  handleBuzzer();

  // --- 4) Update display ---
  unsigned long now = millis();
  if (now - lastDisplayUpdate >= DISPLAY_REFRESH_MS) {
    lastDisplayUpdate = now;
    updateDisplay();
  }

  // --- 5) Continuously sync Servo Mode ---
  if (now - lastServoTxTime >= 500) {
    lastServoTxTime = now;
    sendServoCommand();
  }
}

// =============================================
//  UDP RECEIVE & PARSE
// =============================================

void receiveUDP() {
  int packetSize = udp.parsePacket();
  while (packetSize > 0) {
    int len = udp.read(packetBuffer, sizeof(packetBuffer) - 1);
    if (len > 0) {
      packetBuffer[len] = '\0';
      parsePacket(String(packetBuffer));
    }
    packetSize = udp.parsePacket(); // Check for more packets
  }
}

void parsePacket(String data) {
  data.trim();
  unsigned long now = millis();

  if (data.startsWith("U:")) {
    // Ultrasonic: "U:25.3"
    ultraDistance = data.substring(2).toFloat();
    ultraLastRx = now;
    Serial.println("[RX] Ultrasonic: " + String(ultraDistance, 1) + " cm");

  } else if (data.startsWith("T:")) {
    // Temp/Humidity: "T:28.5,H:65.0"
    int commaIdx = data.indexOf(',');
    if (commaIdx > 0) {
      temperature = data.substring(2, commaIdx).toFloat();
      int hIdx = data.indexOf("H:", commaIdx);
      if (hIdx > 0) {
        humidity = data.substring(hIdx + 2).toFloat();
      }
      tempLastRx = now;
      Serial.println("[RX] Temp: " + String(temperature, 1) +
                     "°C, Hum: " + String(humidity, 1) + "%");
    }

  } else if (data.startsWith("S:")) {
    // Sound: "S:512"
    soundLevel = data.substring(2).toInt();
    soundLastRx = now;
    Serial.println("[RX] Sound: " + String(soundLevel));

  } else {
    Serial.println("[RX] Unknown packet: " + data);
  }
}

// =============================================
//  BUTTON HANDLING (with debounce)
// =============================================

void handleButtons() {
  unsigned long now = millis();

  // --- BTN NEXT (cycle screens) ---
  bool btnNext = digitalRead(BTN_NEXT_PIN);
  if (btnNext == LOW && lastBtnNext == HIGH &&
      (now - lastBtnNextTime) > DEBOUNCE_MS) {
    lastBtnNextTime = now;
    
    // If leaving the servo screen, turn off the servo
    if (currentScreen == 4 && currentServoMode != 0) {
      currentServoMode = 0;
      sendServoCommand();
    }
    
    currentScreen++;
    if (currentScreen >= TOTAL_SCREENS)
      currentScreen = 0;
    Serial.println("[BTN] Next → Screen " + String(currentScreen));
    tone(BUZZER_PIN, 800, 50); // UI feedback beep
  }
  lastBtnNext = btnNext;

  // --- BTN ALARM (test alarm tune) ---
  bool btnAlarm = digitalRead(BTN_ALARM_PIN);
  if (btnAlarm == LOW && lastBtnAlarm == HIGH &&
      (now - lastBtnAlarmTime) > DEBOUNCE_MS) {
    lastBtnAlarmTime = now;
    testAlarmPlaying = true;
    currentNote = 0; // reset sequence
    Serial.println("[ALARM] Testing Alarm Tune...");
  }
  lastBtnAlarm = btnAlarm;

  // --- BTN SERVO (cycle servo mode) ---
  bool btnServo = digitalRead(BTN_SERVO_PIN);
  if (btnServo == LOW && lastBtnServo == HIGH &&
      (now - lastBtnServoTime) > DEBOUNCE_MS) {
    lastBtnServoTime = now;
    if (currentScreen == 4) { // Only works on Servo screen
      cycleServoMode();
    } else {
      Serial.println("[BTN] Ignored: Servo button only works on Screen 4");
    }
  }
  lastBtnServo = btnServo;
}

// toggleCurrentAlarm() removed

/**
 * Cycle through the 4 servo states and send the command.
 */
void cycleServoMode() {
  currentServoMode++;
  if (currentServoMode > 3) currentServoMode = 0;
  
  tone(BUZZER_PIN, 600, 80); // UI feedback beep
  sendServoCommand();
}

/**
 * Send the current servo state as a UDP broadcast.
 */
void sendServoCommand() {
  String cmd = "CMD:SERVO_STOP";
  if (currentServoMode == 1) cmd = "CMD:SERVO_FWD";
  else if (currentServoMode == 2) cmd = "CMD:SERVO_REV";
  else if (currentServoMode == 3) cmd = "CMD:SERVO_TICK";

  udp.beginPacket(BROADCAST_IP, UDP_PORT);
  udp.print(cmd);
  udp.endPacket();
}

// =============================================
//  BUZZER HANDLING
// =============================================

void handleBuzzer() {
  unsigned long now = millis();
  bool shouldAlarm = false;

  if (testAlarmPlaying) {
    shouldAlarm = true;
  } else {
    // Alarm is automatically ON for the sensor currently being viewed.
    // Dashboard (Screen 0) never alarms.
    if (currentScreen == 1 && ultraDistance >= 0 && !isSensorTimedOut(ultraLastRx)) {
      if (ultraDistance < ULTRASONIC_ALERT_CM) shouldAlarm = true;
    }
    else if (currentScreen == 2 && !isnan(temperature) && !isSensorTimedOut(tempLastRx)) {
      if (temperature > TEMP_ALERT_HIGH_C || temperature < TEMP_ALERT_LOW_C) shouldAlarm = true;
    }
    else if (currentScreen == 3 && soundLevel >= 0 && !isSensorTimedOut(soundLastRx)) {
      if (soundLevel > SOUND_ALERT_LEVEL) shouldAlarm = true;
    }
  }

  if (shouldAlarm) {
    if (!buzzerActive) {
      buzzerActive = true;
      currentNote = 0;
      noteStartTime = now;
      if (aceMelody[0] > 0) tone(BUZZER_PIN, aceMelody[0]); else noTone(BUZZER_PIN);
    } else {
      if (now - noteStartTime >= aceDurations[currentNote]) {
        currentNote++;
        if (currentNote >= melodyLength) {
          currentNote = 0; // loop
          testAlarmPlaying = false; // Stop test tune after 1 loop
        }
        noteStartTime = now;

        if (aceMelody[currentNote] == 0) {
          noTone(BUZZER_PIN);
        } else {
          // Tiny gap for articulation if it's the same note as previous
          if (currentNote > 0 && aceMelody[currentNote] == aceMelody[currentNote - 1]) {
            noTone(BUZZER_PIN);
            delay(15);
          }
          tone(BUZZER_PIN, aceMelody[currentNote]);
        }
      }
    }
  } else {
    // No alarm condition — silence buzzer
    if (buzzerActive) {
      buzzerActive = false;
      currentNote = 0;
      noTone(BUZZER_PIN);
    }
  }
}

bool isSensorTimedOut(unsigned long lastRx) {
  return (lastRx == 0) || (millis() - lastRx > SENSOR_TIMEOUT_MS);
}

// =============================================
//  DISPLAY RENDERING
// =============================================

void updateDisplay() {
  display.clearDisplay();

  switch (currentScreen) {
  case 0:
    drawDashboard();
    break;
  case 1:
    drawUltrasonicDetail();
    break;
  case 2:
    drawTempDetail();
    break;
  case 3:
    drawSoundDetail();
    break;
  case 4:
    drawServoDetail();
    break;
  }

  display.display();
}

// ---------- Screen 0: Dashboard ----------
void drawDashboard() {
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(38, 4); // Yellow zone
  display.print("DASHBOARD");

  // Row 1: Y=16
  display.drawBitmap(0, 16, epd_bitmap_thermometer, 16, 16, SSD1306_WHITE);
  display.setCursor(20, 20);
  if (isSensorTimedOut(tempLastRx)) display.print("--");
  else { display.print(String(temperature, 1)); display.print((char)247); display.print("C"); }

  display.drawBitmap(64, 16, epd_bitmap_radar, 16, 16, SSD1306_WHITE);
  display.setCursor(84, 20);
  if (isSensorTimedOut(ultraLastRx)) display.print("--");
  else { display.print((int)ultraDistance); display.print("cm"); }

  // Row 2: Y=32
  display.drawBitmap(0, 32, epd_bitmap_drop, 16, 16, SSD1306_WHITE);
  display.setCursor(20, 36);
  if (isSensorTimedOut(tempLastRx)) display.print("--");
  else { display.print((int)humidity); display.print("%"); }

  display.drawBitmap(64, 32, epd_bitmap_speaker, 16, 16, SSD1306_WHITE);
  display.setCursor(84, 36);
  if (isSensorTimedOut(soundLastRx)) display.print("--");
  else display.print(soundLevel);

  // Row 3: Y=48
  display.drawBitmap(0, 48, epd_bitmap_gear, 16, 16, SSD1306_WHITE);
  display.setCursor(20, 52);
  if (currentServoMode == 0) display.print("STOP");
  else if (currentServoMode == 1) display.print("FWD");
  else if (currentServoMode == 2) display.print("REV");
  else display.print("TICK");

  display.drawBitmap(64, 48, epd_bitmap_bell, 16, 16, SSD1306_WHITE);
  display.setCursor(84, 52);
  display.print("OFF");

  display.drawBitmap(112, 48, epd_bitmap_next, 16, 16, SSD1306_WHITE);
}

// ---------- Screen 1: Ultrasonic Detail ----------
void drawUltrasonicDetail() {
  display.setTextSize(1);
  display.setCursor(34, 4); // Yellow zone
  display.print("ULTRASONIC");

  bool timedOut = isSensorTimedOut(ultraLastRx);
  
  display.drawBitmap(0, 16, epd_bitmap_radar, 16, 16, SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(24, 16);
  if (timedOut) display.print("--");
  else { display.print(ultraDistance, 1); display.setTextSize(1); display.print("cm"); }

  // Thick Bar Graph
  display.drawRect(0, 34, 128, 12, SSD1306_WHITE);
  if (!timedOut && ultraDistance >= 0) {
    int barW = constrain(map((int)(ultraDistance*10), 0, 2000, 0, 124), 0, 124);
    display.fillRect(2, 36, barW, 8, SSD1306_WHITE);
  }
  
  // Alert Notch
  int alertX = map((int)(ULTRASONIC_ALERT_CM*10), 0, 2000, 0, 124);
  display.drawLine(alertX+2, 32, alertX+2, 46, SSD1306_WHITE);

  // Bottom row
  display.drawBitmap(0, 48, epd_bitmap_bell, 16, 16, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(20, 52);
  display.print("ON");
  
  display.setCursor(60, 52);
  if (timedOut) display.print("NO SIGNAL");
  else if (ultraDistance < ULTRASONIC_ALERT_CM) display.print("!! CLOSE");
  else display.print("SAFE");
  
  display.drawBitmap(112, 48, epd_bitmap_next, 16, 16, SSD1306_WHITE);
}

// ---------- Screen 2: Temp & Humidity Detail ----------
void drawTempDetail() {
  display.setTextSize(1);
  display.setCursor(20, 4); // Yellow zone
  display.print("TEMP & HUMIDITY");

  bool timedOut = isSensorTimedOut(tempLastRx);
  
  display.drawBitmap(0, 16, epd_bitmap_thermometer, 16, 16, SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(20, 16);
  if (timedOut) display.print("--");
  else { display.print(temperature, 1); display.setTextSize(1); display.print((char)247); display.print("C"); }

  display.drawBitmap(76, 16, epd_bitmap_drop, 16, 16, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(96, 20);
  if (timedOut) display.print("--");
  else { display.print((int)humidity); display.print("%"); }

  // Thick Bar Graph (Temp)
  display.drawRect(0, 34, 128, 12, SSD1306_WHITE);
  if (!timedOut && !isnan(temperature)) {
    int barW = constrain(map((int)(temperature*10), 0, 500, 0, 124), 0, 124);
    display.fillRect(2, 36, barW, 8, SSD1306_WHITE);
  }
  
  // Alert Notches
  int lowX = map((int)(TEMP_ALERT_LOW_C*10), 0, 500, 0, 124);
  if (lowX > 0) display.drawLine(lowX+2, 32, lowX+2, 46, SSD1306_WHITE);
  int highX = constrain(map((int)(TEMP_ALERT_HIGH_C*10), 0, 500, 0, 124), 0, 124);
  display.drawLine(highX+2, 32, highX+2, 46, SSD1306_WHITE);

  // Bottom row
  display.drawBitmap(0, 48, epd_bitmap_bell, 16, 16, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(20, 52);
  display.print("ON");
  
  display.setCursor(60, 52);
  if (timedOut) display.print("NO SIGNAL");
  else if (temperature > TEMP_ALERT_HIGH_C) display.print("!! HOT");
  else if (temperature < TEMP_ALERT_LOW_C) display.print("!! COLD");
  else display.print("NORMAL");
  
  display.drawBitmap(112, 48, epd_bitmap_next, 16, 16, SSD1306_WHITE);
}

// ---------- Screen 3: Sound Detail ----------
void drawSoundDetail() {
  display.setTextSize(1);
  display.setCursor(31, 4); // Yellow zone
  display.print("SOUND LEVEL");

  bool timedOut = isSensorTimedOut(soundLastRx);
  
  display.drawBitmap(0, 16, epd_bitmap_speaker, 16, 16, SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(24, 16);
  if (timedOut) display.print("--");
  else display.print(soundLevel);

  // Thick Bar Graph
  display.drawRect(0, 34, 128, 12, SSD1306_WHITE);
  if (!timedOut && soundLevel >= 0) {
    int barW = constrain(map(soundLevel, 0, 4095, 0, 124), 0, 124);
    display.fillRect(2, 36, barW, 8, SSD1306_WHITE);
  }
  
  // Alert Notch
  int alertX = map(SOUND_ALERT_LEVEL, 0, 4095, 0, 124);
  display.drawLine(alertX+2, 32, alertX+2, 46, SSD1306_WHITE);

  // Bottom row
  display.drawBitmap(0, 48, epd_bitmap_bell, 16, 16, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(20, 52);
  display.print("ON");
  
  display.setCursor(60, 52);
  if (timedOut) display.print("NO SIGNAL");
  else if (soundLevel > SOUND_ALERT_LEVEL) display.print("!! LOUD");
  else display.print("QUIET");
  
  display.drawBitmap(112, 48, epd_bitmap_next, 16, 16, SSD1306_WHITE);
}

// ---------- Screen 4: Servo Detail ----------
void drawServoDetail() {
  display.setTextSize(1);
  display.setCursor(25, 4); // Yellow zone
  display.print("SERVO CONTROL");

  display.drawBitmap(0, 16, epd_bitmap_gear, 16, 16, SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(24, 16);
  display.print("SERVO");

  display.drawRect(0, 34, 128, 12, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(50, 36);
  if (currentServoMode == 0) display.print("STOP");
  else if (currentServoMode == 1) display.print("FWD");
  else if (currentServoMode == 2) display.print("REV");
  else if (currentServoMode == 3) display.print("TICK");
  
  // Instructions
  display.setTextSize(1);
  display.setCursor(0, 52);
  display.print("BTN3: Cycle Mode");
  display.drawBitmap(112, 48, epd_bitmap_next, 16, 16, SSD1306_WHITE);
}

// =============================================
//  WIFI CONNECTION
// =============================================

void connectToWiFi() {
  Serial.print("[WiFi] Connecting to ");
  Serial.print(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  // Show connecting on OLED
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(10, 20);
  display.println("Connecting to");
  display.setCursor(10, 32);
  display.println(WIFI_SSID);
  display.display();

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 40) {
    delay(500);
    Serial.print(".");
    // Animate dots on OLED
    display.setCursor(10 + (attempts % 20) * 6, 46);
    display.print(".");
    display.display();
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println();
    Serial.println("[WiFi] Connected!");
    Serial.println("[WiFi] IP Address: " + WiFi.localIP().toString());

    // Show connected on OLED briefly
    display.clearDisplay();
    display.setCursor(20, 20);
    display.println("WiFi Connected!");
    display.setCursor(20, 36);
    display.println(WiFi.localIP().toString());
    display.display();
    delay(1500);
  } else {
    Serial.println();
    Serial.println("[WiFi] Failed to connect!");

    display.clearDisplay();
    display.setCursor(10, 25);
    display.println("WiFi FAILED!");
    display.display();
    delay(2000);
  }
}
