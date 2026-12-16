#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <esp_bt.h>

/* DISABLE WIFI + BT */
void disableWiFiBT() {
  WiFi.mode(WIFI_OFF);
  btStop();
  esp_bt_controller_disable();
}

/* LORA */
#define LORA_CS   5
#define LORA_RST  14
#define LORA_DIO0 27

/* OLED */
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

/* PPM */
#define PPM_PIN        13
#define PPM_CHANNELS   6
#define PPM_FRAME_LEN  22500
#define PPM_PULSE_LEN  300

hw_timer_t *ppmTimer = NULL;
volatile bool ppmHigh = false;
volatile uint8_t ppmIndex = 0;

/* RC DATA */
struct RCData {
  uint16_t ch[6];
};

RCData rx;
uint32_t lastPacket = 0;

/* PPM OUTPUT BUFFER (ISR READS ONLY THIS) */
volatile uint16_t ppmOut[PPM_CHANNELS];

/* PPM ISR */
void IRAM_ATTR ppmISR() {
  static uint32_t frameTime = 0;

  if (ppmHigh) {
    digitalWrite(PPM_PIN, LOW);
    ppmHigh = false;

    uint16_t gap;
    if (ppmIndex < PPM_CHANNELS) {
      gap = ppmOut[ppmIndex] - PPM_PULSE_LEN;
      frameTime += ppmOut[ppmIndex];
      ppmIndex++;
    } else {
      gap = PPM_FRAME_LEN - frameTime;
      frameTime = 0;
      ppmIndex = 0;
    }
    timerAlarmWrite(ppmTimer, gap, true);
  } else {
    digitalWrite(PPM_PIN, HIGH);
    ppmHigh = true;
    timerAlarmWrite(ppmTimer, PPM_PULSE_LEN, true);
  }
}

/* SET FAILSAFE */
void setFailsafe() {
  ppmOut[0] = 1500; // Roll center
  ppmOut[1] = 1500; // Pitch center
  ppmOut[2] = 1000; // Throttle low
  ppmOut[3] = 1500; // Yaw center
  ppmOut[4] = 1000; // Disarm
  ppmOut[5] = 1000; // AUX
}

/* SETUP */
void setup() {
  disableWiFiBT();

  pinMode(PPM_PIN, OUTPUT);
  digitalWrite(PPM_PIN, LOW);

  /* --- OLED --- */
  Wire.begin(21, 22);
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("LoRa RX READY");
  display.display();

  /* --- LoRa --- */
  SPI.begin(18, 19, 23);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  LoRa.begin(433E6);
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(250E3);
  LoRa.setCodingRate4(5);

  /* --- INIT FAILSAFE --- */
  setFailsafe();

  /* --- PPM TIMER --- */
  ppmTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(ppmTimer, &ppmISR, true);
  timerAlarmWrite(ppmTimer, 300, true);
  timerAlarmEnable(ppmTimer);
}

/* LOOP */
void loop() {

  /* ---------- RECEIVE ---------- */
  int packetSize = LoRa.parsePacket();
  if (packetSize == sizeof(RCData)) {
    LoRa.readBytes((uint8_t*)&rx, sizeof(rx));
    lastPacket = millis();
  }

  bool signalOK = (millis() - lastPacket) < 500;

  /* ---------- UPDATE PPM BUFFER ---------- */
  noInterrupts();
  if (signalOK) {
    for (int i = 0; i < PPM_CHANNELS; i++) {
      ppmOut[i] = constrain(rx.ch[i], 1000, 2000);
    }
  } else {
    setFailsafe();   // HARD LOCK SAFE VALUES
  }
  interrupts();

  /* ---------- OLED ---------- */
  static uint32_t lastOLED = 0;
  if (millis() - lastOLED > 120) {
    lastOLED = millis();
    display.clearDisplay();

    display.setCursor(0, 0);
    display.print("SIG: ");
    display.println(signalOK ? "OK" : "LOST");

    for (int i = 0; i < 6; i++) {
      display.setCursor(0, 10 + i * 9);
      display.print("CH");
      display.print(i + 1);
      display.print(": ");
      display.print(ppmOut[i]);
    }

    display.display();
  }
}
