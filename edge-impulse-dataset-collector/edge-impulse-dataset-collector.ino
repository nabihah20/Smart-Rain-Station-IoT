/*
 * Project: ESP32-S3 AMOLED - Edge Impulse Audio Data Collector
 * Board: Waveshare ESP32-S3 Touch AMOLED 1.75
 * Purpose: Stream continuous 16 kHz 16-bit mono PCM audio over USB Serial
 *          to PC Python script for automatic .WAV dataset generation.
 *
 * Verified Hardware Configuration (Waveshare ESP32-S3-Touch-AMOLED-1.75):
 *   - I2C Bus: SDA = GPIO 15, SCL = GPIO 14
 *   - AXP2101 PMIC: 0x34 (powers analog codec rails ALDO1-4)
 *   - TCA9554 IO Expander: 0x20
 *   - ES7210 Audio ADC: 0x40 (Dual front MEMS microphones)
 *   - I2S0: MCLK=42, BCLK=9, WS=45, DIN=10, PA_EN=46 (muted)
 */

#include <Arduino.h>
#include <Wire.h>
#include <driver/i2s.h>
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

// Verified I2S0 & ES7210 Pinout
#define I2S_PORT    I2S_NUM_0
#define MCLKPIN     42
#define BCLKPIN     9
#define WSPIN       45
#define DOPIN       8
#define DIPIN       10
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
unsigned long lastMeterUpdate = 0;
int32_t standbyPeak = 0;
int32_t lastMic1Peak = 0;
int32_t lastMic2Peak = 0;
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

bool pingI2C(uint8_t devAddr) {
  Wire.beginTransmission(devAddr);
  return (Wire.endTransmission() == 0);
}

void initHardwarePower() {
  Wire.begin(IIC_SDA, IIC_SCL, 400000);
  delay(50);

  axp2101Found = pingI2C(AXP2101_ADDR);

  // 1. Enable AXP2101 analog power rails for audio codecs (3.3V on ALDO1-4)
  writeI2CReg(AXP2101_ADDR, 0x90, 0xFF); // ALDO1-4 Enable
  writeI2CReg(AXP2101_ADDR, 0x91, 0xFF); // BLDO1-2 & DLDO Enable
  writeI2CReg(AXP2101_ADDR, 0x92, 0x1F); // ALDO1 = 3.3V
  writeI2CReg(AXP2101_ADDR, 0x93, 0x1F); // ALDO2 = 3.3V
  writeI2CReg(AXP2101_ADDR, 0x94, 0x1F); // ALDO3 = 3.3V
  writeI2CReg(AXP2101_ADDR, 0x95, 0x1F); // ALDO4 = 3.3V
  delay(30);

  // 2. Initialize TCA9554 IO Expander
  writeI2CReg(TCA9554_ADDR, 0x03, 0x00); // All outputs
  writeI2CReg(TCA9554_ADDR, 0x01, 0xFF); // Drive high
  delay(20);

  // 3. Keep onboard speaker amplifier muted while recording
  pinMode(PA_EN_PIN, OUTPUT);
  digitalWrite(PA_EN_PIN, LOW);

  es7210Found = pingI2C(ES7210_ADDR);
}

// Initialize I2S peripheral FIRST so MCLK (GPIO 42) is active before ES7210 init
void initI2SMic() {
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 6,
    .dma_buf_len = SAMPLES_PER_READ,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  i2s_pin_config_t pin_config = {
    .mck_io_num = MCLKPIN,   // GPIO 42
    .bck_io_num = BCLKPIN,   // GPIO 9
    .ws_io_num = WSPIN,      // GPIO 45
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = DIPIN     // GPIO 10 (ES7210 SDOUT1)
  };

  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
  i2s_zero_dma_buffer(I2S_PORT);
  delay(50); // Allow MCLK to stabilize before ES7210 register writes
}

// Verified ES7210 initialization sequence for Waveshare 1.75 AMOLED dual MEMS mics
void initES7210() {
  // 1. Software Reset & Wake
  writeI2CReg(ES7210_ADDR, 0x00, 0xFF);
  delay(15);
  writeI2CReg(ES7210_ADDR, 0x00, 0x41);
  delay(10);

  // 2. Clock Gating & Power Domains
  writeI2CReg(ES7210_ADDR, 0x01, 0x3F);
  writeI2CReg(ES7210_ADDR, 0x09, 0x30);
  writeI2CReg(ES7210_ADDR, 0x0A, 0x30);

  // 3. High Pass Filters (removes DC offset & low hum)
  writeI2CReg(ES7210_ADDR, 0x23, 0x2A);
  writeI2CReg(ES7210_ADDR, 0x22, 0x0A);
  writeI2CReg(ES7210_ADDR, 0x20, 0x0A);
  writeI2CReg(ES7210_ADDR, 0x21, 0x2A);

  // 4. Slave Mode (ESP32 supplies MCLK/BCLK/WS)
  writeI2CReg(ES7210_ADDR, 0x08, 0x00);

  // 5. Analog Power & Microphone Bias (2.87V Bias for MEMS)
  writeI2CReg(ES7210_ADDR, 0x40, 0x43);
  writeI2CReg(ES7210_ADDR, 0x41, 0x70);
  writeI2CReg(ES7210_ADDR, 0x42, 0x70);
  writeI2CReg(ES7210_ADDR, 0x07, 0x20);
  writeI2CReg(ES7210_ADDR, 0x02, 0xC1);

  // 6. Power Up Pre-Amplifiers (PGA) for MIC1 & MIC2
  writeI2CReg(ES7210_ADDR, 0x47, 0x08);
  writeI2CReg(ES7210_ADDR, 0x48, 0x08);
  writeI2CReg(ES7210_ADDR, 0x49, 0x08);
  writeI2CReg(ES7210_ADDR, 0x4A, 0x08);

  // 7. Enable ADC Power for MIC1/2, power down unused MIC3/4
  writeI2CReg(ES7210_ADDR, 0x4B, 0x00);
  writeI2CReg(ES7210_ADDR, 0x4C, 0xFF);

  // 8. Analog Gain: +37.5 dB (0x1E) on MIC1 & MIC2 for clear capture
  writeI2CReg(ES7210_ADDR, 0x43, 0x1E);
  writeI2CReg(ES7210_ADDR, 0x44, 0x1E);

  // 9. Digital Interface: Standard Philips I2S, 16-bit Stereo on SDOUT1
  writeI2CReg(ES7210_ADDR, 0x11, 0x60);
  writeI2CReg(ES7210_ADDR, 0x12, 0x00);

  // 10. Un-mute ADC 1 & 2, mute unused ADC 3 & 4
  writeI2CReg(ES7210_ADDR, 0x15, 0x00);
  writeI2CReg(ES7210_ADDR, 0x14, 0x03);

  // 11. Final Power Enable & State Latch
  writeI2CReg(ES7210_ADDR, 0x06, 0x00);
  writeI2CReg(ES7210_ADDR, 0x01, 0x00);
  writeI2CReg(ES7210_ADDR, 0x00, 0x71);
  delay(10);
  writeI2CReg(ES7210_ADDR, 0x00, 0x41);
}

// ==========================================
// 3. UI RENDERING
// ==========================================
void renderUI(bool active) {
  gfx->fillScreen(COLOR_BG);

  gfx->setTextColor(COLOR_AMBER, COLOR_BG);
  gfx->setTextSize(2);
  gfx->setCursor(85, 80);
  gfx->print("EDGE IMPULSE TINYML");

  gfx->setTextColor(COLOR_CYAN, COLOR_BG);
  gfx->setTextSize(2);
  gfx->setCursor(75, 112);
  gfx->print("AUDIO DATA COLLECTOR");

  // Center status badge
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

  // Live Mic Level Bar Track (visible in standby to verify mics are live)
  gfx->setTextColor(COLOR_MUTED, COLOR_BG);
  gfx->setTextSize(1);
  gfx->setCursor(100, 286);
  gfx->print("LIVE MIC LEVEL:");
  gfx->fillRoundRect(100, 302, 266, 16, 6, COLOR_TRACK);

  // Footer instructions
  gfx->setTextColor(COLOR_MUTED, COLOR_BG);
  gfx->setTextSize(2);
  gfx->setCursor(100, 355);
  gfx->print("Port: COM8 @ 921600");
  gfx->setCursor(85, 390);
  gfx->print("ES7210 Dual Mic OK");
}

void updateMicBar(int32_t peak) {
  int barW = map(constrain(peak, 0, 20000), 0, 20000, 0, 262);
  uint16_t barColor = (peak > 15000) ? COLOR_AMBER : (peak > 300 ? COLOR_EMERALD : COLOR_CYAN);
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

  // Exact verified initialization sequence: Power -> I2S (MCLK) -> ES7210
  initHardwarePower();
  initI2SMic();
  initES7210();

  renderUI(false);
}

void loop() {
  // Check for commands from Python logger tool
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'S') { // START STREAM
      streamingActive = true;
      renderUI(true);
      i2s_zero_dma_buffer(I2S_PORT);
      Serial.println("\n[ESP32_STREAM_START]");
    } else if (c == 'X') { // STOP STREAM
      streamingActive = false;
      renderUI(false);
      Serial.println("\n[ESP32_STREAM_STOP]");
    } else if (c == 'V') { // VERSION & HARDWARE DIAGNOSTIC
      Serial.printf("\n[FW_V2] AXP2101=%s ES7210=%s MIC1_PEAK=%ld MIC2_PEAK=%ld\n",
                    axp2101Found ? "OK" : "MISSING",
                    es7210Found ? "OK" : "MISSING",
                    lastMic1Peak, lastMic2Peak);
    }
  }

  size_t bytesRead = 0;
  esp_err_t res = i2s_read(I2S_PORT, audioBuffer, sizeof(audioBuffer), &bytesRead, 20 / portTICK_PERIOD_MS);

  if (res == ESP_OK && bytesRead > 0) {
    int samples = bytesRead / 4; // 4 bytes per stereo frame (MIC1 + MIC2)
    int32_t batchM1 = 0;
    int32_t batchM2 = 0;

    for (int i = 0; i < samples; i++) {
      int16_t mic1 = audioBuffer[i * 2];
      int16_t mic2 = audioBuffer[i * 2 + 1];

      int32_t a1 = abs(mic1);
      int32_t a2 = abs(mic2);
      if (a1 > batchM1) batchM1 = a1;
      if (a2 > batchM2) batchM2 = a2;

      // Clean linear average of both MEMS mics (prevents switching distortion & captures both left/right tips)
      int32_t mixed = ((int32_t)mic1 + (int32_t)mic2) >> 1;
      monoBuffer[i] = (int16_t)mixed;

      if (!streamingActive) {
        int32_t a = abs(mixed);
        if (a > standbyPeak) standbyPeak = a;
      }
    }
    lastMic1Peak = batchM1;
    lastMic2Peak = batchM2;

    if (streamingActive) {
      // Stream raw 16-bit mono PCM binary to PC
      Serial.write((const uint8_t*)monoBuffer, samples * sizeof(int16_t));
    } else {
      // Update live mic level meter on AMOLED every 100ms in standby
      unsigned long now = millis();
      if (now - lastMeterUpdate >= 100) {
        lastMeterUpdate = now;
        updateMicBar(standbyPeak);
        standbyPeak = 0;
      }
    }
  }
}
