#include <Wire.h>
#include <ESP32Servo.h>
#include <MPU6050_tockn.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_HMC5883_U.h>
#include <Adafruit_SSD1306.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>

#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_bt.h>
#include <esp_bt_main.h>

/*  FORCE DISABLE WIFI + BT  */
void disableWiFiAndBT() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  esp_wifi_stop();
  esp_wifi_deinit();

  btStop();
  esp_bt_controller_disable();
  esp_bt_controller_deinit();
}

/* PINS */
#define PPM_PIN     34
#define LED_PIN     2
#define BUZZER_PIN  13

#define ESC1_PIN 25
#define ESC2_PIN 26
#define ESC3_PIN 27
#define ESC4_PIN 32 

/*  CONSTANTS */
#define ESC_MIN 1000
#define ESC_MAX 2000

#define PPM_CHANNELS 6
#define PPM_SYNC_GAP 3000

#define CH_ROLL     0
#define CH_PITCH    1
#define CH_THROTTLE 2
#define CH_YAW      3
#define CH_ARM      4

/* OBJECTS */
Servo esc[4];
MPU6050 mpu(Wire);
Adafruit_BMP280 bmp;
Adafruit_HMC5883_Unified mag(12345);
Adafruit_SSD1306 display(128, 64, &Wire, -1);
TinyGPSPlus gps;
HardwareSerial GPS(2);

/* PPM */
volatile uint16_t ppmISR[PPM_CHANNELS] = {1000,1000,1000,1000,1000,1000};
volatile uint8_t ppmIndex = 0;
volatile uint32_t lastEdge = 0;
volatile uint32_t lastPPMTime = 0;

// Safe copy for main loop
uint16_t ppm[PPM_CHANNELS] = {1000,1000,1000,1000,1000,1000};

/* STATE */
bool armed = false;
unsigned long lastOLED = 0;

/* THROTTLE */
uint16_t escThrottle[4] = {ESC_MIN, ESC_MIN, ESC_MIN, ESC_MIN};

/* PID */
float kp = 1.8;
float rollPID = 0, pitchPID = 0, yawPID = 0;

/* PPM ISR */
void IRAM_ATTR ppmISRHandler() {
  uint32_t now = micros();
  uint32_t pulse = now - lastEdge;
  lastEdge = now;

  if (pulse > PPM_SYNC_GAP) {
    ppmIndex = 0;
    lastPPMTime = millis();
  } else if (ppmIndex < PPM_CHANNELS) {
    ppmISR[ppmIndex++] = constrain(pulse, 1000, 2000);
  }
}

/* SETUP */
void setup() {
  Serial.begin(115200);
  Serial2.begin(115200);

  disableWiFiAndBT();
  setCpuFrequencyMhz(240);

  pinMode(LED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  pinMode(PPM_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PPM_PIN), ppmISRHandler, FALLING);

  esc[0].attach(ESC1_PIN);
  esc[1].attach(ESC2_PIN);
  esc[2].attach(ESC3_PIN);
  esc[3].attach(ESC4_PIN);

  for (int i = 0; i < 4; i++)
    esc[i].writeMicroseconds(ESC_MIN);

  Wire.begin(21, 22);
  Wire.setClock(400000);

  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.clearDisplay();
  display.display();

  mpu.begin();
  mpu.calcGyroOffsets(true);

  bmp.begin(0x76);
  mag.begin();

  GPS.begin(9600, SERIAL_8N1, 4, 15);
}

/* LOOP */
void loop() {

  /* -------- SAFE PPM COPY -------- */
  noInterrupts();
  for (int i = 0; i < PPM_CHANNELS; i++) ppm[i] = ppmISR[i];
  interrupts();

  /* -------- GPS -------- */
  while (GPS.available()) gps.encode(GPS.read());

  /* -------- SENSORS -------- */
  mpu.update();
  sensors_event_t magEvent;
  mag.getEvent(&magEvent);
  float heading = atan2(magEvent.magnetic.y, magEvent.magnetic.x) * 180.0 / PI;
  if (heading < 0) heading += 360;
  float altitude = bmp.readAltitude(1013.25);

  /* -------- RC -------- */
  uint16_t roll     = ppm[CH_ROLL];
  uint16_t pitch    = ppm[CH_PITCH];
  uint16_t throttle = ppm[CH_THROTTLE];
  uint16_t yaw      = ppm[CH_YAW];

  armed = ppm[CH_ARM] > 1500;
  digitalWrite(LED_PIN, armed);

  bool signalOK = (millis() - lastPPMTime) < 500;

  /* PID */
  if (signalOK && armed) {
    rollPID  = kp * mpu.getAngleX();
    pitchPID = kp * mpu.getAngleY();
    yawPID   = kp * mpu.getGyroZ();
  } else {
    rollPID = pitchPID = yawPID = 0;
  }

  /* MOTOR MIXING */
  for (int i = 0; i < 4; i++) {
    // Stable throttle: only ESC_MIN if disarmed or signal lost
    escThrottle[i] = (armed && signalOK) ? throttle : ESC_MIN;

    int32_t out = escThrottle[i];

    if (armed && signalOK) {
      if (i == 0) out += rollPID - pitchPID + yawPID;
      if (i == 1) out += -rollPID - pitchPID - yawPID;
      if (i == 2) out += -rollPID + pitchPID + yawPID;
      if (i == 3) out += rollPID + pitchPID - yawPID;
    }

    esc[i].writeMicroseconds(constrain(out, ESC_MIN, ESC_MAX));
  }

  /* TELEMETRY */
  Serial2.printf(
    "R:%d,P:%d,Y:%d,GX:%.1f,GY:%.1f,ALT:%.1f\n",
    roll, pitch, yaw,
    mpu.getGyroX(),
    mpu.getGyroY(),
    altitude
  );

  /* OLED */
  if (millis() - lastOLED > 120) {
    lastOLED = millis();
    display.clearDisplay();

    /* LEFT COLUMN */
    display.setCursor(0, 0);
    display.print("Mode: PPM");

    display.setCursor(0, 10);
    display.print("Sig: ");
    display.print(signalOK ? "OK" : "LOST");

    display.setCursor(0, 20);
    display.print("Roll: ");
    display.print(roll);

    display.setCursor(0, 30);
    display.print("Pitch: ");
    display.print(pitch);

    display.setCursor(0, 40);
    display.print("Thr: ");
    display.print(throttle);

    display.setCursor(0, 50);
    display.print("Yaw: ");
    display.print(yaw);

    /* RIGHT COLUMN */
    display.setCursor(70, 0);
    display.print("X: ");
    display.println(mpu.getAccX(), 1);

    display.setCursor(70, 10);
    display.print("Y: ");
    display.println(mpu.getAccY(), 1);

    display.setCursor(70, 20);
    display.print("GX: ");
    display.println(mpu.getGyroX(), 1);

    display.setCursor(70, 30);
    display.print("GY: ");
    display.println(mpu.getGyroY(), 1);

    display.setCursor(70, 40);
    display.print("BMP: ");
    display.println(altitude, 0);

    display.setCursor(70, 50);
    display.print("HMC: ");
    display.println(heading, 0);

    /* GPS BOTTOM */
    display.setCursor(0, 58);
    if (gps.location.isValid()) {
      display.print(gps.location.lat(), 4);
      display.print("  ");
      display.println(gps.location.lng(), 4);
    } else {
      display.print("GPS: NO FIX");
    }

    display.display();
  }
}