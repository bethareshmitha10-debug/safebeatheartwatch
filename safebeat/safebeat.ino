
#define BLYNK_TEMPLATE_ID "TMPL3Dn0PE8Np"
#define BLYNK_TEMPLATE_NAME "heart rate"
#define BLYNK_AUTH_TOKEN "f-Qq7OU81_7E87E_s0B0aPjR5jYAOGBO"

#include <WiFiS3.h>
#include <BlynkSimpleWifi.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"
#include <math.h>

// ---------- WIFI ----------
char ssid[] = "reshu";
char pass[] = "resh1410";

// ---------- OLED ----------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_ADDRESS 0x3C

Adafruit_SSD1306 display(
  SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET
);

// ---------- COMPONENT PINS ----------
#define BUTTON_PIN 2
#define BUZZER_PIN 8

// ---------- SENSOR ADDRESSES ----------
#define MPU_ADDRESS 0x68

MAX30105 particleSensor;

bool oledReady = false;
bool max30102Ready = false;

// ---------- MAX30102 ----------
#define BUFFER_SIZE 100

uint32_t irBuffer[BUFFER_SIZE];
uint32_t redBuffer[BUFFER_SIZE];

int sampleCount = 0;

int32_t spo2 = 0;
int32_t heartRate = 0;

int8_t validSPO2 = 0;
int8_t validHeartRate = 0;

int bpm = 0;
int avgBPM = 0;
int spo2Value = 0;

bool heartValid = false;
bool spo2Valid = false;

int bpmHistory[5] = {0};
int bpmIndex = 0;

// ---------- MPU6050 ----------
float accX = 0;
float accY = 0;
float accZ = 0;

float acceleration = 1.0;
float angle = 0;

// ---------- FALL DETECTION ----------
bool lowGDetected = false;
bool warningActive = false;
bool alertActive = false;
bool fallLocked = false;

unsigned long lowGTime = 0;
unsigned long warningStartTime = 0;

const unsigned long FALL_TIME_LIMIT = 1500;
const unsigned long WARNING_TIME = 10000;

// ---------- TIMERS ----------
unsigned long lastMPUTime = 0;
unsigned long lastDisplayTime = 0;
unsigned long lastBlynkTime = 0;

// ---------- SETUP ----------
void setup() {

  Serial.begin(115200);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(BUZZER_PIN, LOW);

  Wire.begin();

  // OLED initialization
  oledReady = display.begin(
    SSD1306_SWITCHCAPVCC,
    OLED_ADDRESS
  );

  if (oledReady) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(20, 20);
    display.println("HEARTWATCH");
    display.setCursor(20, 35);
    display.println("Starting...");
    display.display();
  }

  // MPU6050 initialization
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x6B);   // Power management register
  Wire.write(0x00);   // Wake up MPU6050
  Wire.endTransmission();

  // Set accelerometer range to +/- 8g
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x1C);   // Accelerometer configuration
  Wire.write(0x10);   // AFS_SEL = 2 (+/- 8g)
  Wire.endTransmission();

  // MAX30102 initialization
  max30102Ready = particleSensor.begin(
    Wire,
    I2C_SPEED_FAST
  );

  if (max30102Ready) {

    particleSensor.setup(
      0x1F,  // LED brightness
      1,     // Sample average
      2,     // Red + IR mode
      100,   // Sample rate
      411,   // Pulse width
      4096   // ADC range
    );

    particleSensor.setPulseAmplitudeRed(0x1F);
    particleSensor.setPulseAmplitudeIR(0x1F);
    particleSensor.setPulseAmplitudeGreen(0);
  }

  // Blynk connection
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);

  Serial.println("HeartWatch Started");
}

// ---------- MAX30102 READING ----------
void readHeartSensor() {

  if (!max30102Ready) {
    heartValid = false;
    spo2Valid = false;
    return;
  }

  particleSensor.check();

  while (particleSensor.available()) {

    uint32_t ir = particleSensor.getIR();
    uint32_t red = particleSensor.getRed();

    irBuffer[sampleCount] = ir;
    redBuffer[sampleCount] = red;

    sampleCount++;

    particleSensor.nextSample();

    if (sampleCount >= BUFFER_SIZE) {

      sampleCount = 0;

      // Check finger presence
      if (ir > 50000) {

        maxim_heart_rate_and_oxygen_saturation(
          irBuffer,
          BUFFER_SIZE,
          redBuffer,
          &spo2,
          &validSPO2,
          &heartRate,
          &validHeartRate
        );

        if (validHeartRate &&
            heartRate >= 30 &&
            heartRate <= 220) {

          bpm = heartRate;
          heartValid = true;

          bpmHistory[bpmIndex] = bpm;
          bpmIndex = (bpmIndex + 1) % 5;

          int total = 0;
          int count = 0;

          for (int i = 0; i < 5; i++) {
            if (bpmHistory[i] > 0) {
              total += bpmHistory[i];
              count++;
            }
          }

          if (count > 0) {
            avgBPM = total / count;
          }

        } else {
          heartValid = false;
        }

        if (validSPO2 &&
            spo2 >= 70 &&
            spo2 <= 100) {

          spo2Value = spo2;
          spo2Valid = true;

        } else {
          spo2Valid = false;
        }

      } else {

        heartValid = false;
        spo2Valid = false;
      }
    }
  }
}

// ---------- MPU6050 READING ----------
void readMPU() {

  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  Wire.requestFrom(MPU_ADDRESS, 6, true);

  if (Wire.available() < 6) {
    return;
  }

  int16_t rawX =
    ((int16_t)Wire.read() << 8) | Wire.read();

  int16_t rawY =
    ((int16_t)Wire.read() << 8) | Wire.read();

  int16_t rawZ =
    ((int16_t)Wire.read() << 8) | Wire.read();

  // +/- 8g range: 4096 LSB/g
  accX = rawX / 4096.0;
  accY = rawY / 4096.0;
  accZ = rawZ / 4096.0;

  acceleration = sqrt(
    accX * accX +
    accY * accY +
    accZ * accZ
  );

  angle = atan2(
    accX,
    sqrt(accY * accY + accZ * accZ)
  ) * 180.0 / PI;
}

// ---------- FALL DETECTION ----------
void checkFall() {

  unsigned long currentTime = millis();

  if (fallLocked) {
    return;
  }

  // Step 1: Detect low acceleration
  if (!lowGDetected && acceleration < 0.5) {

    lowGDetected = true;
    lowGTime = currentTime;
  }

  // Step 2: Detect impact
  if (lowGDetected) {

    if ((currentTime - lowGTime <= FALL_TIME_LIMIT) &&
        acceleration > 2.5) {

      warningActive = true;
      warningStartTime = currentTime;

      lowGDetected = false;
      fallLocked = true;
    }

    // Cancel incomplete fall sequence
    if (currentTime - lowGTime > FALL_TIME_LIMIT) {
      lowGDetected = false;
    }
  }

  // Step 3: Wait for user response
  if (warningActive &&
      currentTime - warningStartTime >= WARNING_TIME) {

    warningActive = false;
    alertActive = true;

    Blynk.logEvent(
      "fall_detected",
      "Possible fall detected. Please check the user."
    );
  }
}

// ---------- BUTTON ----------
void checkButton() {

  static unsigned long lastPressTime = 0;

  if (digitalRead(BUTTON_PIN) == LOW) {

    if (millis() - lastPressTime > 300) {

      warningActive = false;
      alertActive = false;
      lowGDetected = false;
      fallLocked = false;

      digitalWrite(BUZZER_PIN, LOW);

      lastPressTime = millis();
    }
  }
}

// ---------- BUZZER ----------
void controlBuzzer() {

  if (warningActive || alertActive) {
    digitalWrite(BUZZER_PIN, HIGH);
  } else {
    digitalWrite(BUZZER_PIN, LOW);
  }
}

// ---------- OLED DISPLAY ----------
void updateOLED() {

  if (!oledReady) {
    return;
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(28, 0);
  display.println("HEARTWATCH");

  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  display.setCursor(0, 13);
  display.print("BPM: ");

  if (heartValid) {
    display.print(bpm);
    display.print(" AVG:");
    display.print(avgBPM);
  } else {
    display.print("NA");
  }

  display.setCursor(0, 23);
  display.print("SpO2: ");

  if (spo2Valid) {
    display.print(spo2Value);
    display.print("%");
  } else {
    display.print("NA");
  }

  display.setCursor(0, 33);
  display.print("Acc: ");
  display.print(acceleration, 2);
  display.print(" g");

  display.setCursor(0, 43);
  display.print("Angle: ");
  display.print(angle, 1);
  display.print(" deg");

  display.setCursor(0, 54);

  if (alertActive) {
    display.print("Status: EMERGENCY");
  } else if (warningActive) {
    display.print("Status: WARNING");
  } else {
    display.print("Status: NORMAL");
  }

  display.display();
}

// ---------- BLYNK UPDATE ----------
void updateBlynk() {

  // V1: BPM
  Blynk.virtualWrite(
    V1,
    heartValid ? bpm : 0
  );

  // V2: Acceleration
  Blynk.virtualWrite(V2, acceleration);

  // V3: Emergency status
  int emergencyStatus = 0;

  if (warningActive) {
    emergencyStatus = 1;
  }

  if (alertActive) {
    emergencyStatus = 2;
  }

  Blynk.virtualWrite(V3, emergencyStatus);

  // V4: SpO2
  Blynk.virtualWrite(
    V4,
    spo2Valid ? spo2Value : 0
  );

  // V5: Angle
  Blynk.virtualWrite(V5, angle);

  // V6: Sensor status
  if (heartValid && spo2Valid) {
    Blynk.virtualWrite(V6, "SENSORS OK");
  } else {
    Blynk.virtualWrite(V6, "WAITING FOR READING");
  }

  // V7: Average BPM
  Blynk.virtualWrite(
    V7,
    heartValid ? avgBPM : 0
  );
}

// ---------- SERIAL MONITOR ----------
void printSerial() {

  Serial.print("BPM: ");

  if (heartValid) {
    Serial.print(bpm);
    Serial.print(" | AVG BPM: ");
    Serial.print(avgBPM);
  } else {
    Serial.print("NA | AVG BPM: NA");
  }

  Serial.print(" | SpO2: ");

  if (spo2Valid) {
    Serial.print(spo2Value);
    Serial.print("%");
  } else {
    Serial.print("NA");
  }

  Serial.print(" | Acc: ");
  Serial.print(acceleration, 2);
  Serial.print(" g | Angle: ");
  Serial.print(angle, 1);

  Serial.print(" | Status: ");

  if (alertActive) {
    Serial.println("EMERGENCY");
  } else if (warningActive) {
    Serial.println("WARNING");
  } else {
    Serial.println("NORMAL");
  }
}

// ---------- MAIN LOOP ----------
void loop() {

  Blynk.run();

  readHeartSensor();

  if (millis() - lastMPUTime >= 100) {

    lastMPUTime = millis();

    readMPU();
    checkFall();
  }

  checkButton();
  controlBuzzer();

  if (millis() - lastDisplayTime >= 500) {

    lastDisplayTime = millis();

    updateOLED();
    printSerial();
  }

  if (millis() - lastBlynkTime >= 1000) {

    lastBlynkTime = millis();

    updateBlynk();
  }
}
