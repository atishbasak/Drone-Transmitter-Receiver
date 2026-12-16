#include <Wire.h>
#include <SPI.h>
#include <LoRa.h>
#include <WiFi.h>
#include <esp_bt.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

/******** TFT (ST7735) ********/
#define TFT_CS   15
#define TFT_DC   2
#define TFT_RST  4

Adafruit_ST7735 display = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);

/******** LoRa ********/
#define LORA_CS   5
#define LORA_RST  14
#define LORA_DIO0 27

int chPins[4] = {33, 32, 35, 34};

int ch5Pin = 25;
int ch6Pin = 26;

struct RCData {
  uint16_t ch[6];
} tx;

unsigned long lastSend = 0;
unsigned long lastDisplay = 0;

void setup() {
  /* Forced DISABLE WIFI + BT */
  WiFi.mode(WIFI_OFF);
  btStop();
  esp_bt_controller_disable();

  SPI.begin(18, 19, 23);

  /* TFT INIT */
  display.initR(INITR_BLACKTAB);
  display.setRotation(3);
  display.fillScreen(ST77XX_BLACK);
  display.setTextSize(1);
  display.setTextColor(ST77XX_WHITE, ST77XX_BLACK);

  display.setCursor(0, 0);
  display.println("TX ACTIVE");

  /* LoRa INIT */
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  LoRa.begin(433E6);

  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(250E3);
  LoRa.setCodingRate4(5);

  analogReadResolution(12);
  for (int i = 0; i < 4; i++)
    analogSetPinAttenuation(chPins[i], ADC_11db);

  pinMode(ch5Pin, INPUT_PULLUP);
  pinMode(ch6Pin, INPUT_PULLUP);
}

void loop() {
  unsigned long now = millis();

  /* FAST TRANSMIT*/
  if (now - lastSend >= 10) {
    lastSend = now;

    for (int i = 0; i < 4; i++) {

      analogRead(chPins[i]);    
      delayMicroseconds(30);      

      int val = analogRead(chPins[i]);
      tx.ch[i] = map(val, 0, 4095, 1000, 2000);
    }

    tx.ch[4] = digitalRead(ch5Pin) ? 2000 : 1000;
    tx.ch[5] = digitalRead(ch6Pin) ? 2000 : 1000;

    LoRa.beginPacket();
    LoRa.write((uint8_t*)&tx, sizeof(tx));
    LoRa.endPacket();
  }

  /* TFT UPDATE */
  if (now - lastDisplay >= 200) {
    lastDisplay = now;

    display.setCursor(0, 12);

    for (int i = 0; i < 6; i++) {
      display.print("CH");
      display.print(i + 1);
      display.print(": ");
      display.println(tx.ch[i]);
    }
  }
}

