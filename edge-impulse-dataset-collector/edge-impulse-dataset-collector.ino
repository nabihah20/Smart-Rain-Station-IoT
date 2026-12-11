/*
 * Project: ESP32-S3 AMOLED - Edge Impulse Audio Data Collector (v3 - Native ESP_I2S + Verified ES7210)
 * Board: Waveshare ESP32-S3 Touch AMOLED 1.75
 * Purpose: Stream clean, dense 16 kHz 16-bit mono PCM audio over USB Serial
 *          to PC Python script for automatic .WAV dataset generation.
 *
 * Verified Hardware Configuration (Waveshare ESP32-S3-Touch-AMOLED-1.75):
 *   - I2C Bus: SDA = GPIO 15, SCL = GPIO 14
 *   - AXP2101 PMIC: 0x34 (powers analog codec rails ALDO1-4)
 *   - TCA9554 IO Expander: 0x20
 *   - ES7210 Audio ADC: 0x40 (Dual front MEMS microphones MIC1 + MIC2)
 *   - Native ESP_I2S STD Mode: BCLK=9, WS=45, DOUT=8, DIN=10, MCLK=42 (256*fs = 4.096MHz)
 */

#include <Arduino.h>
#include <Wire.h>
#include <ESP_I2S.h>
#include <Arduino_GFX_Library.h>

// ==========================================
// 1. PIN DEFINITIONS (Waveshare 1.75 AMOLED)
// ==========================================
#define LCD_SDIO0   4
#define LCD_SDIO1   5
#define LCD_SDIO2   6
#define LCD_SDIO3   7
#define LCD_SCLK    38
#define LCD_CS      12
#define LCD_RESET   39
#define LCD_WIDTH   466
#define LCD_HEIGHT  466

#define IIC_SDA     15
#define IIC_SCL     14

// Verified I2S & ES7210 Pinout (from Waveshare 1.75 BSP)
#define MCLKPIN     42
#define BCLKPIN     9
#define WSPIN       45
#define DOPIN       8   // ESP32 TX -> ES8311 DAC
#define DIPIN       10  // ES7210 SDOUT1 -> ESP32 RX
#define PA_EN_PIN   46

// Verified I2C Peripheral Addresses
#define ES7210_ADDR   0x40
#define TCA9554_ADDR  0x20
#define AXP2101_ADDR  0x34

// Display Bus
Arduino_DataBus *bus = new Arduino_ESP32QSPI(
  LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3
);
Arduino_CO5300 *gfx = new Arduino_CO5300(
  bus, LCD_RESET, 0, LCD_WIDTH, LCD_HEIGHT, 6, 0, 0, 0
);

// Native ESP-IDF 5.x I2S Driver (matches Waveshare official BSP)
I2SClass i2s;

// Colors (RGB565)
#define COLOR_BG      0x0000
#define COLOR_TEXT    0xFFFF
#define COLOR_CYAN    0x3DFE
#define COLOR_AMBER   0xFD20
#define COLOR_EMERALD 0x170A
#define COLOR_TRACK   0x18E3
#define COLOR_MUTED   0x8C71

// Audio Parameters
#define SAMPLE_RATE      16000
#define SAMPLES_PER_READ 256

static int16_t audioBuffer[SAMPLES_PER_READ * 2]; // 16-bit stereo from ES7210 (MIC1 + MIC2)
static int16_t monoBuffer[SAMPLES_PER_READ];      // 16-bit clean mono mix for Edge Impulse

bool streamingActive = false;
bool i2sReady = false;
unsigned long lastMeterUpdate = 0;
int32_t standbyPeak = 0;
int32_t lastMic1Peak = 0;
int32_t lastMic2Peak = 0;
int     lastMic1NonZero = 0;
int     lastMic2NonZero = 0;
bool es7210Found = false;
bool axp2101Found = false;

// ==========================================
// 2. HARDWARE POWER, I2S & ES7210 INIT
// ==========================================
bool writeI2CReg(uint8_t devAddr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(devAddr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

uint8_t readI2CReg(uint8_t devAddr, uint8_t reg) {
  Wire.beginTransmission(devAddr);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return 0xFF;
  Wire.requestFrom((uint8_t)devAddr, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

bool pingI2C(uint8_t devAddr) {
  Wire.beginTransmission(devAddr);
  return (Wire.endTransmission() == 0);
}

void initHardwarePower() {
  Wire.begin(IIC_SDA, IIC_SCL, 400000);
  delay(50);

  axp2101Found = pingI2C(AXP2101_ADDR);

  // 1. Enable AXP2101 analog power rails for audio codecs (3.3V on ALDO1-4)
  writeI2CReg(AXP2101_ADDR, 0x90, 0xFF);
  writeI2CReg(AXP2101_ADDR, 0x91, 0xFF);
  writeI2CReg(AXP2101_ADDR, 0x92, 0x1F);
  writeI2CReg(AXP2101_ADDR, 0x93, 0x1F);
  writeI2CReg(AXP2101_ADDR, 0x94, 0x1F);
  writeI2CReg(AXP2101_ADDR, 0x95, 0x1F);
  delay(30);

  // 2. Initialize TCA9554 IO Expander
  writeI2CReg(TCA9554_ADDR, 0x03, 0x00);
  writeI2CReg(TCA9554_ADDR, 0x01, 0xFF);
  delay(20);

  // 3. Keep onboard speaker amplifier muted while recording
  pinMode(PA_EN_PIN, OUTPUT);
  digitalWrite(PA_EN_PIN, LOW);

  es7210Found = pingI2C(ES7210_ADDR);
}

// Initialize native ESP_I2S STD mode FIRST so MCLK (4.096MHz on GPIO 42) is active before ES7210 init
void initI2SMic() {
  i2s.setPins(BCLKPIN, WSPIN, DOPIN, DIPIN, MCLKPIN);
  i2sReady = i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_BOTH);
  delay(50); // Allow MCLK & BCLK to stabilize before ES7210 config
}

// Exact Espressif esp_codec_dev / Waveshare ES7210 register sequence for 16kHz 16-bit I2S Normal
void initES7210() {
  // 1. Software Reset & Wake
  writeI2CReg(ES7210_ADDR, 0x00, 0xFF);
  delay(15);
  writeI2CReg(ES7210_ADDR, 0x00, 0x41);
  delay(10);

  // 2. Clock Off while configuring & State Cycles
  writeI2CReg(ES7210_ADDR, 0x01, 0x3F);
  writeI2CReg(ES7210_ADDR, 0x09, 0x30);
  writeI2CReg(ES7210_ADDR, 0x0A, 0x30);

  // 3. High Pass Filters (removes DC offset & low rumble)
  writeI2CReg(ES7210_ADDR, 0x23, 0x2A);
  writeI2CReg(ES7210_ADDR, 0x22, 0x0A);
  writeI2CReg(ES7210_ADDR, 0x20, 0x0A);
  writeI2CReg(ES7210_ADDR, 0x21, 0x2A);

  // 4. Slave Mode (ESP32 supplies MCLK=4.096MHz, BCLK, WS)
  writeI2CReg(ES7210_ADDR, 0x08, 0x00);

  // 5. Analog Power & Microphone Bias (2.87V Bias for MEMS)
  writeI2CReg(ES7210_ADDR, 0x40, 0x43);
  writeI2CReg(ES7210_ADDR, 0x41, 0x70);
  writeI2CReg(ES7210_ADDR, 0x42, 0x70);

  // 6. Clocks for 16 kHz w/ 4.096 MHz MCLK (from Espressif coeff_div table)
  writeI2CReg(ES7210_ADDR, 0x07, 0x20); // OSR = 32
  writeI2CReg(ES7210_ADDR, 0x02, 0xC1); // DLL + Doubler + ADC_DIV=1
  writeI2CReg(ES7210_ADDR, 0x04, 0x01); // LRCK_DIVH = 0x01
  writeI2CReg(ES7210_ADDR, 0x05, 0x00); // LRCK_DIVL = 0x00 (256*fs)

  // 7. SDP Interface: 16-bit Standard Philips I2S (0x60), Non-TDM SDOUT1 (0x00)
  writeI2CReg(ES7210_ADDR, 0x11, 0x60);
  writeI2CReg(ES7210_ADDR, 0x12, 0x00);

  // 8. Select & Power ON MIC1 + MIC2 (matches es7210_start & es7210_mic_select: 0x00 = power ON!)
  writeI2CReg(ES7210_ADDR, 0x47, 0x00); // MIC1 PGA Power ON
  writeI2CReg(ES7210_ADDR, 0x48, 0x00); // MIC2 PGA Power ON
  writeI2CReg(ES7210_ADDR, 0x49, 0xFF); // MIC3 Power OFF
  writeI2CReg(ES7210_ADDR, 0x4A, 0xFF); // MIC4 Power OFF
  writeI2CReg(ES7210_ADDR, 0x4B, 0x00); // MIC1/2 ADC Power ON
  writeI2CReg(ES7210_ADDR, 0x4C, 0xFF); // MIC3/4 ADC Power OFF

  // 9. Enable MIC1 & MIC2 Gain (+30 dB = 0x1A or +37.5 dB = 0x1E; use +33dB = 0x1B to prevent loud knock clipping)
  writeI2CReg(ES7210_ADDR, 0x43, 0x1B); // MIC1 Gain +33dB, PGA Enable
  writeI2CReg(ES7210_ADDR, 0x44, 0x1B); // MIC2 Gain +33dB, PGA Enable
  writeI2CReg(ES7210_ADDR, 0x45, 0x00);
  writeI2CReg(ES7210_ADDR, 0x46, 0x00);

  // 10. Un-mute ADC 1 & 2, mute unused ADC 3 & 4
  writeI2CReg(ES7210_ADDR, 0x15, 0x00);
  writeI2CReg(ES7210_ADDR, 0x14, 0x03);

  // 11. Final Power Enable & State Latch
  writeI2CReg(ES7210_ADDR, 0x06, 0x00); // Clear power down
  writeI2CReg(ES7210_ADDR, 0x01, 0x34); // Enable MIC1/2 & I2S clocks (matches es7210_mic_select)
  writeI2CReg(ES7210_ADDR, 0x40, 0x43); // Confirm analog active
  writeI2CReg(ES7210_ADDR, 0x00, 0x71);
  delay(10);
  writeI2CReg(ES7210_ADDR, 0x00, 0x41);
}

// ==========================================
// 3. UI RENDERING
// ==========================================
void drawStatusBadge(bool active) {
  uint16_t badgeColor = active ? COLOR_EMERALD : 0x4208;
  gfx->fillRoundRect(70, 175, 326, 90, 16, badgeColor);

  gfx->setTextColor(COLOR_TEXT, badgeColor);
  gfx->setTextSize(3);
  if (active) {
    gfx->setCursor(115, 195);
    gfx->print("STREAMING");
    gfx->setTextSize(2);
    gfx->setCursor(130, 230);
    gfx->print("16kHz 16-bit");
  } else {
    gfx->setCursor(140, 195);
    gfx->print("STANDBY");
    gfx->setTextSize(2);
    gfx->setCursor(120, 230);
    gfx->print("Run Python Tool");
  }
}

void renderStaticUI() {
  gfx->fillScreen(COLOR_BG);

  gfx->setTextColor(COLOR_AMBER, COLOR_BG);
  gfx->setTextSize(2);
  gfx->setCursor(85, 80);
  gfx->print("EDGE IMPULSE TINYML");

  gfx->setTextColor(COLOR_CYAN, COLOR_BG);
  gfx->setTextSize(2);
  gfx->setCursor(75, 112);
  gfx->print("AUDIO COLLECTOR v3");

  drawStatusBadge(false);

  gfx->setTextColor(COLOR_MUTED, COLOR_BG);
  gfx->setTextSize(1);
  gfx->setCursor(100, 286);
  gfx->print("LIVE MIC LEVEL:");
  gfx->fillRoundRect(100, 302, 266, 16, 6, COLOR_TRACK);

  gfx->setTextColor(COLOR_MUTED, COLOR_BG);
  gfx->setTextSize(2);
  gfx->setCursor(100, 355);
  gfx->print("Port: COM8 @ 921600");
  gfx->setCursor(85, 390);
  gfx->print(es7210Found && i2sReady ? "ESP_I2S + ES7210 OK" : "CHECK AUDIO INIT!");
}

void updateMicBar(int32_t peak) {
  int barW = map(constrain(peak, 0, 20000), 0, 20000, 0, 262);
  uint16_t barColor = (peak > 15000) ? COLOR_AMBER : (peak > 200 ? COLOR_EMERALD : COLOR_CYAN);
  gfx->fillRoundRect(102, 304, 262, 12, 4, COLOR_TRACK);
  if (barW > 0) {
    gfx->fillRoundRect(102, 304, barW, 12, 4, barColor);
  }
  char buf[16];
  snprintf(buf, sizeof(buf), "PEAK:%5ld", peak);
  gfx->setTextColor(COLOR_TEXT, COLOR_BG);
  gfx->setTextSize(1);
  gfx->fillRect(280, 284, 90, 12, COLOR_BG);
  gfx->setCursor(280, 286);
  gfx->print(buf);
}

// ==========================================
// SETUP & LOOP
// ==========================================
void setup() {
  Serial.begin(921600);

  gfx->begin();
  gfx->fillScreen(COLOR_BG);

  initHardwarePower();
  initI2SMic();
  initES7210();

  renderStaticUI();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'S') { // START STREAM (fast badge redraw only, zero DMA gaps!)
      streamingActive = true;
      drawStatusBadge(true);
      Serial.println("\n[ESP32_STREAM_START]");
    } else if (c == 'X') { // STOP STREAM
      streamingActive = false;
      drawStatusBadge(false);
      Serial.println("\n[ESP32_STREAM_STOP]");
    } else if (c == 'V') { // VERSION & HARDWARE DIAGNOSTIC
      float m1Pct = (lastMic1NonZero * 100.0f) / SAMPLES_PER_READ;
      float m2Pct = (lastMic2NonZero * 100.0f) / SAMPLES_PER_READ;
      Serial.printf("\n[FW_V3] AXP2101=%s ES7210=%s I2S=%s MIC1_PEAK=%ld(%.0f%%nz) MIC2_PEAK=%ld(%.0f%%nz)\n",
                    axp2101Found ? "OK" : "MISSING",
                    es7210Found ? "OK" : "MISSING",
                    i2sReady ? "OK" : "FAIL",
                    lastMic1Peak, m1Pct,
                    lastMic2Peak, m2Pct);
    }
  }

  size_t bytesRead = i2s.readBytes((char *)audioBuffer, sizeof(audioBuffer));

  if (bytesRead > 0) {
    int samples = bytesRead / 4; // 4 bytes per stereo frame (MIC1 + MIC2)
    int32_t batchM1 = 0;
    int32_t batchM2 = 0;
    int nz1 = 0;
    int nz2 = 0;

    for (int i = 0; i < samples; i++) {
      int16_t mic1 = audioBuffer[i * 2];
      int16_t mic2 = audioBuffer[i * 2 + 1];

      if (mic1 != 0) nz1++;
      if (mic2 != 0) nz2++;

      int32_t a1 = abs(mic1);
      int32_t a2 = abs(mic2);
      if (a1 > batchM1) batchM1 = a1;
      if (a2 > batchM2) batchM2 = a2;

      int32_t mixed = ((int32_t)mic1 + (int32_t)mic2) >> 1;
      monoBuffer[i] = (int16_t)mixed;

      if (!streamingActive) {
        int32_t a = abs(mixed);
        if (a > standbyPeak) standbyPeak = a;
      }
    }
    lastMic1Peak = batchM1;
    lastMic2Peak = batchM2;
    lastMic1NonZero = nz1;
    lastMic2NonZero = nz2;

    if (streamingActive) {
      Serial.write((const uint8_t*)monoBuffer, samples * sizeof(int16_t));
    } else {
      unsigned long now = millis();
      if (now - lastMeterUpdate >= 100) {
        lastMeterUpdate = now;
        updateMicBar(standbyPeak);
        standbyPeak = 0;
      }
    }
  }
}
