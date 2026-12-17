/*
 * ==============================================================================
 * ESP32-S3 Touch AMOLED 1.75 - Edge Impulse TinyML Tipping-Bucket Counter
 * ==============================================================================
 * Project: Smart Rain Station IoT (Workstream 05: Real-Time TinyML Acoustic Detection)
 * Target Hardware: Waveshare ESP32-S3 Touch AMOLED 1.75
 * AI Model: Edge Impulse MFE + 1D-CNN (250 ms peak-aligned, 3 classes: tip, knock, background)
 *
 * KEY FEATURES:
 * 1. Verified ESP_I2S STD + ES7210 (+33 dB) dual-mic capture.
 * 2. Zero-free 2-of-16 active frame packing -> 250 ms peak-aligned window (500 -> 4000 samples).
 * 3. Real-time on-device TinyML classification:
 *      - 'tip'        -> Increments tip counter & rainfall (0.20 mm/tip), flashes TIP CONFIRMED.
 *      - 'knock'      -> Rejects steel frame / table knock, increments rejected counter.
 *      - 'background' -> Ignores ambient noise / water drip background.
 * 4. Serial Monitor Controls (115200 baud):
 *      - '+' / '-' : Adjust wake trigger threshold (default 1800)
 *      - 'r'       : Reset Tip & Knock counters
 *      - 't'       : Trigger manual test inference on current buffer
 * ==============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <time.h>
#include <ESP_I2S.h>
#include <Arduino_GFX_Library.h>
#include <Smart-Rain-Tip-Detector_inferencing.h>

// ==========================================
// 0. WI-FI NTP TIMESTAMP (WITH SESSION FALLBACK)
// ==========================================
const char* WIFI_SSID       = "A25B";
const char* WIFI_PASSWORD   = "infinity";
const char* NTP_SERVER1     = "pool.ntp.org";
const char* NTP_SERVER2     = "time.google.com";
const long  GMT_OFFSET_SEC  = 28800; // UTC+8
const int   DAYLIGHT_OFFSET = 0;

String getTimestampStr() {
  struct tm timeinfo;
  if (getLocalTime(&timeinfo, 5)) {
    char buf[16];
    strftime(buf, sizeof(buf), "%H:%M:%S", &timeinfo);
    return String(buf);
  }
  unsigned long sec = millis() / 1000;
  char buf[16];
  snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu", sec / 3600, (sec % 3600) / 60, sec % 60);
  return String(buf);
}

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

#define MCLKPIN     42
#define BCLKPIN     9
#define WSPIN       45
#define DOPIN       8
#define DIPIN       10
#define PA_EN_PIN   46

#define ES7210_ADDR   0x40
#define TCA9554_ADDR  0x20
#define AXP2101_ADDR  0x34

Arduino_DataBus *bus = new Arduino_ESP32QSPI(
  LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3
);
Arduino_CO5300 *gfx = new Arduino_CO5300(
  bus, LCD_RESET, 0, LCD_WIDTH, LCD_HEIGHT, 6, 0, 0, 0
);

I2SClass i2s;

// UI Palette (RGB565)
#define COLOR_BG         0x0000
#define COLOR_WHITE      0xFFFF
#define COLOR_MUTED      0x9CD3
#define COLOR_CYAN       0x3DFE
#define COLOR_AMBER      0xFD20
#define COLOR_EMERALD    0x170A
#define COLOR_CRIMSON    0xF800
#define COLOR_TRACK      0x18E3

// ==========================================
// 2. AUDIO & TINYML BUFFERS
// ==========================================
#define SAMPLE_RATE       16000
#define SAMPLES_PER_READ  256     // 16 blocks of 16 stereo frames
#define PACKED_WIN_SIZE   500     // 250 ms @ 2,000 packed samples/sec
#define PRE_PEAK_SAMPLES  60      // 30 ms before peak
#define POST_PEAK_SAMPLES 440     // 220 ms after peak

static int16_t audioBuffer[SAMPLES_PER_READ * 2];
static int16_t monoBlock[16];
static int16_t ringBuf[PACKED_WIN_SIZE];
static int16_t packedWin[PACKED_WIN_SIZE];
static int16_t inferenceBuf[EI_CLASSIFIER_RAW_SAMPLE_COUNT]; // 4000 samples

int ringWriteIdx = 0;

// Trigger & State Machine
enum CaptureState {
  CAP_IDLE,
  CAP_PEAK_SEARCH,
  CAP_POST_PEAK
};

CaptureState capState = CAP_IDLE;
int32_t triggerThreshold = 1800; // Ambient background max ~966; tip min ~5430
int peakSearchLeft = 0;
int postSamplesLeft = 0;
int32_t localMaxAmp = 0;
int localMaxRingIdx = 0;

unsigned long lastEventMs = 0;
const unsigned long EVENT_DEBOUNCE_MS = 450;
const float TIP_CONF_THRESHOLD = 0.60f;
const int32_t TIP_MIN_PEAK = 4500;   // Real tips >= 5430; blocks weak table knocks (~3220)
const float MM_PER_TIP = 0.20f;

// Counters & Display State
uint32_t tipCount = 0;
uint32_t knockRejectedCount = 0;
char lastEventStr[40] = "LISTENING...";
uint16_t lastEventColor = COLOR_TRACK;
unsigned long bannerExpireMs = 0;
char lastTipTimeStr[16] = "--:--:--";
int32_t livePeak = 0;
unsigned long lastUiMs = 0;
unsigned long lastHeartbeatMs = 0;

// ==========================================
// 3. HARDWARE INIT (POWER, I2S, ES7210)
// ==========================================
bool writeI2CReg(uint8_t devAddr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(devAddr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

void initHardwarePower() {
  Wire.begin(IIC_SDA, IIC_SCL, 400000);
  delay(50);

  writeI2CReg(AXP2101_ADDR, 0x90, 0xFF);
  writeI2CReg(AXP2101_ADDR, 0x91, 0xFF);
  writeI2CReg(AXP2101_ADDR, 0x92, 0x1F);
  writeI2CReg(AXP2101_ADDR, 0x93, 0x1F);
  writeI2CReg(AXP2101_ADDR, 0x94, 0x1F);
  writeI2CReg(AXP2101_ADDR, 0x95, 0x1F);
  delay(30);

  writeI2CReg(TCA9554_ADDR, 0x03, 0x00);
  writeI2CReg(TCA9554_ADDR, 0x01, 0xFF);
  delay(20);

  pinMode(PA_EN_PIN, OUTPUT);
  digitalWrite(PA_EN_PIN, LOW);
}

void initI2SMic() {
  i2s.setPins(BCLKPIN, WSPIN, DOPIN, DIPIN, MCLKPIN);
  i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_BOTH);
  delay(50);
}

void initES7210() {
  writeI2CReg(ES7210_ADDR, 0x00, 0xFF); delay(15);
  writeI2CReg(ES7210_ADDR, 0x00, 0x41); delay(10);

  writeI2CReg(ES7210_ADDR, 0x01, 0x3F);
  writeI2CReg(ES7210_ADDR, 0x09, 0x30);
  writeI2CReg(ES7210_ADDR, 0x0A, 0x30);

  writeI2CReg(ES7210_ADDR, 0x23, 0x2A);
  writeI2CReg(ES7210_ADDR, 0x22, 0x0A);
  writeI2CReg(ES7210_ADDR, 0x20, 0x0A);
  writeI2CReg(ES7210_ADDR, 0x21, 0x2A);

  writeI2CReg(ES7210_ADDR, 0x08, 0x00);
  writeI2CReg(ES7210_ADDR, 0x40, 0x43);
  writeI2CReg(ES7210_ADDR, 0x41, 0x70);
  writeI2CReg(ES7210_ADDR, 0x42, 0x70);

  writeI2CReg(ES7210_ADDR, 0x07, 0x20);
  writeI2CReg(ES7210_ADDR, 0x02, 0xC1);
  writeI2CReg(ES7210_ADDR, 0x04, 0x01);
  writeI2CReg(ES7210_ADDR, 0x05, 0x00);

  writeI2CReg(ES7210_ADDR, 0x11, 0x60);
  writeI2CReg(ES7210_ADDR, 0x12, 0x00);

  writeI2CReg(ES7210_ADDR, 0x47, 0x00);
  writeI2CReg(ES7210_ADDR, 0x48, 0x00);
  writeI2CReg(ES7210_ADDR, 0x49, 0xFF);
  writeI2CReg(ES7210_ADDR, 0x4A, 0xFF);
  writeI2CReg(ES7210_ADDR, 0x4B, 0x00);
  writeI2CReg(ES7210_ADDR, 0x4C, 0xFF);

  writeI2CReg(ES7210_ADDR, 0x43, 0x1B);
  writeI2CReg(ES7210_ADDR, 0x44, 0x1B);
  writeI2CReg(ES7210_ADDR, 0x45, 0x00);
  writeI2CReg(ES7210_ADDR, 0x46, 0x00);

  writeI2CReg(ES7210_ADDR, 0x15, 0x00);
  writeI2CReg(ES7210_ADDR, 0x14, 0x03);

  writeI2CReg(ES7210_ADDR, 0x06, 0x00);
  writeI2CReg(ES7210_ADDR, 0x01, 0x34);
  writeI2CReg(ES7210_ADDR, 0x40, 0x43);
  writeI2CReg(ES7210_ADDR, 0x00, 0x71); delay(10);
  writeI2CReg(ES7210_ADDR, 0x00, 0x41);
}

// ==========================================
// 4. AMOLED UI (DIRTY-TRACKED, ZERO FLICKER)
// ==========================================
static uint32_t prevTips = 0xFFFFFFFF;
static uint32_t prevKnocks = 0xFFFFFFFF;
static int32_t  prevThresh = -1;
static int      prevBarW = -1;

void renderStaticUI() {
  gfx->fillScreen(COLOR_BG);

  gfx->setTextColor(COLOR_CYAN, COLOR_BG);
  gfx->setTextSize(2);
  gfx->setCursor(110, 52);
  gfx->print("SMART RAIN STATION");

  gfx->setTextColor(COLOR_AMBER, COLOR_BG);
  gfx->setTextSize(2);
  gfx->setCursor(105, 80);
  gfx->print("TINYML TIP COUNTER");

  // Main Tip Card
  gfx->drawRoundRect(58, 120, 350, 145, 16, COLOR_TRACK);
  gfx->setTextColor(COLOR_MUTED, COLOR_BG);
  gfx->setTextSize(2);
  gfx->setCursor(145, 134);
  gfx->print("BUCKET TIPS");

  // Mic Level Track
  gfx->fillRoundRect(83, 336, 300, 14, 6, COLOR_TRACK);
}

void drawCounters(bool force = false) {
  if (force || tipCount != prevTips) {
    prevTips = tipCount;
    gfx->fillRect(70, 162, 326, 92, COLOR_BG);

    char numBuf[12];
    snprintf(numBuf, sizeof(numBuf), "%lu", tipCount);
    int xOff = 233 - (strlen(numBuf) * 18);
    gfx->setTextColor(COLOR_AMBER, COLOR_BG);
    gfx->setTextSize(6);
    gfx->setCursor(xOff, 166);
    gfx->print(numBuf);

    char mmBuf[24];
    snprintf(mmBuf, sizeof(mmBuf), "%.2f mm  |  Last: %s", tipCount * MM_PER_TIP, lastTipTimeStr);
    gfx->setTextColor(COLOR_EMERALD, COLOR_BG);
    gfx->setTextSize(2);
    int mmX = 233 - (strlen(mmBuf) * 6);
    gfx->setCursor(mmX, 234);
    gfx->print(mmBuf);
  }

  if (force || knockRejectedCount != prevKnocks || triggerThreshold != prevThresh) {
    prevKnocks = knockRejectedCount;
    prevThresh = triggerThreshold;
    gfx->fillRect(70, 366, 326, 26, COLOR_BG);
    char infoBuf[40];
    snprintf(infoBuf, sizeof(infoBuf), "Knocks Ignored:%lu  Trig:%ld", knockRejectedCount, triggerThreshold);
    gfx->setTextColor(COLOR_MUTED, COLOR_BG);
    gfx->setTextSize(2);
    int ix = 233 - (strlen(infoBuf) * 6);
    gfx->setCursor(ix > 20 ? ix : 20, 368);
    gfx->print(infoBuf);
  }
}

void drawStatusBanner(const char* text, uint16_t bgColor) {
  gfx->fillRoundRect(78, 282, 310, 38, 10, bgColor);
  gfx->setTextColor(COLOR_WHITE, bgColor);
  gfx->setTextSize(2);
  int tx = 233 - (strlen(text) * 6);
  gfx->setCursor(tx > 84 ? tx : 84, 293);
  gfx->print(text);
}

void updateMicBar(int32_t pk) {
  int barW = map(constrain(pk, 0, 20000), 0, 20000, 0, 296);
  if (abs(barW - prevBarW) >= 2) {
    prevBarW = barW;
    uint16_t c = (pk >= triggerThreshold) ? COLOR_AMBER : COLOR_CYAN;
    gfx->fillRoundRect(85, 338, 296, 10, 4, COLOR_TRACK);
    if (barW > 0) gfx->fillRoundRect(85, 338, barW, 10, 4, c);
  }
}

// ==========================================
// 5. EDGE IMPULSE TINYML INFERENCE
// ==========================================
static int ei_signal_get_data(size_t offset, size_t length, float *out_ptr) {
  numpy::int16_to_float(&inferenceBuf[offset], out_ptr, length);
  return 0;
}

void runTinyMLClassification(int32_t eventPeak) {
  // Linearly interpolate 500 packed samples (250ms @ 2kHz) -> 4000 samples (250ms @ 16kHz)
  for (int k = 0; k < EI_CLASSIFIER_RAW_SAMPLE_COUNT; k++) {
    float pos = (float)k * (PACKED_WIN_SIZE - 1) / (float)(EI_CLASSIFIER_RAW_SAMPLE_COUNT - 1);
    int i0 = (int)pos;
    float frac = pos - (float)i0;
    int i1 = (i0 + 1 < PACKED_WIN_SIZE) ? (i0 + 1) : (PACKED_WIN_SIZE - 1);
    float val = packedWin[i0] * (1.0f - frac) + packedWin[i1] * frac;
    inferenceBuf[k] = (int16_t)constrain((int32_t)roundf(val), -32768, 32767);
  }

  signal_t signal;
  signal.total_length = EI_CLASSIFIER_RAW_SAMPLE_COUNT;
  signal.get_data = &ei_signal_get_data;

  ei_impulse_result_t result = { 0 };
  EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
  if (err != EI_IMPULSE_OK) {
    Serial.printf("[ERR] run_classifier failed (%d)\n", err);
    return;
  }

  float pBg = 0.0f, pKnock = 0.0f, pTip = 0.0f;
  const char* bestLabel = "";
  float bestScore = 0.0f;

  for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
    const char* lbl = result.classification[ix].label;
    float val = result.classification[ix].value;
    if (strcmp(lbl, "background") == 0) pBg = val;
    else if (strcmp(lbl, "knock") == 0) pKnock = val;
    else if (strcmp(lbl, "tip") == 0)   pTip = val;

    if (val > bestScore) {
      bestScore = val;
      bestLabel = lbl;
    }
  }

  String ts = getTimestampStr();
  Serial.printf("[%s] [AI] Peak:%5ld | tip:%.2f knock:%.2f bg:%.2f (DSP:%dms NN:%dms) -> ",
                ts.c_str(), eventPeak, pTip, pKnock, pBg,
                result.timing.dsp, result.timing.classification);

  if (strcmp(bestLabel, "tip") == 0 && pTip >= TIP_CONF_THRESHOLD) {
    if (eventPeak < TIP_MIN_PEAK) {
      knockRejectedCount++;
      Serial.printf("LOW-PEAK TIP REJECTED (Peak %ld < %ld)\n", eventPeak, TIP_MIN_PEAK);

      snprintf(lastEventStr, sizeof(lastEventStr), "LOW PEAK (%ld)", eventPeak);
      drawStatusBanner(lastEventStr, COLOR_AMBER);
      bannerExpireMs = millis() + 1000;
      drawCounters(true);
    } else {
      tipCount++;
      strncpy(lastTipTimeStr, ts.c_str(), sizeof(lastTipTimeStr));
      Serial.printf("TIP #%lu CONFIRMED! (%.2f mm)\n", tipCount, tipCount * MM_PER_TIP);

      snprintf(lastEventStr, sizeof(lastEventStr), "TIP #%lu (%.0f%%)", tipCount, pTip * 100.0f);
      drawStatusBanner(lastEventStr, COLOR_EMERALD);
      bannerExpireMs = millis() + 1200;
      drawCounters(true);
    }
  }
  else if (strcmp(bestLabel, "knock") == 0) {
    knockRejectedCount++;
    Serial.println("STEEL KNOCK REJECTED!");

    snprintf(lastEventStr, sizeof(lastEventStr), "KNOCK REJECT (%.0f%%)", pKnock * 100.0f);
    drawStatusBanner(lastEventStr, COLOR_CRIMSON);
    bannerExpireMs = millis() + 1000;
    drawCounters(true);
  }
  else {
    Serial.println("BACKGROUND IGNORED");
  }

  lastEventMs = millis();
}

// ==========================================
// 6. SETUP & LOOP
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(600);

  Serial.println("\n========================================================");
  Serial.println(" ESP32-S3 AMOLED - TinyML Tipping Bucket Counter");
  Serial.printf(" Model: Smart-Rain-Tip-Detector | Frame: %d @ %d Hz\n",
                EI_CLASSIFIER_RAW_SAMPLE_COUNT, EI_CLASSIFIER_FREQUENCY);
  Serial.println(" Controls: '+' / '-' (Trigger Thresh), 'r' (Reset), 't' (Test)");
  Serial.println("========================================================");

  gfx->begin();
  renderStaticUI();
  drawCounters(true);
  drawStatusBanner("LISTENING...", COLOR_TRACK);

  initHardwarePower();
  initI2SMic();
  initES7210();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET, NTP_SERVER1, NTP_SERVER2);
}

void pushPackedSample(int16_t s) {
  ringBuf[ringWriteIdx] = s;
  ringWriteIdx = (ringWriteIdx + 1) % PACKED_WIN_SIZE;

  int32_t absVal = abs(s);
  if (absVal > livePeak) livePeak = absVal;

  unsigned long now = millis();

  if (capState == CAP_IDLE) {
    if ((now - lastEventMs >= EVENT_DEBOUNCE_MS) && (absVal >= triggerThreshold)) {
      capState = CAP_PEAK_SEARCH;
      peakSearchLeft = 30; // Search next 15ms for true impact peak
      localMaxAmp = absVal;
      localMaxRingIdx = (ringWriteIdx - 1 + PACKED_WIN_SIZE) % PACKED_WIN_SIZE;
    }
  }
  else if (capState == CAP_PEAK_SEARCH) {
    if (absVal > localMaxAmp) {
      localMaxAmp = absVal;
      localMaxRingIdx = (ringWriteIdx - 1 + PACKED_WIN_SIZE) % PACKED_WIN_SIZE;
    }
    peakSearchLeft--;
    if (peakSearchLeft <= 0) {
      int samplesAfterPeak = (ringWriteIdx - localMaxRingIdx + PACKED_WIN_SIZE) % PACKED_WIN_SIZE;
      postSamplesLeft = POST_PEAK_SAMPLES - samplesAfterPeak;
      if (postSamplesLeft <= 0) postSamplesLeft = 1;
      capState = CAP_POST_PEAK;
    }
  }
  else if (capState == CAP_POST_PEAK) {
    postSamplesLeft--;
    if (postSamplesLeft <= 0) {
      int startIdx = (localMaxRingIdx - PRE_PEAK_SAMPLES + PACKED_WIN_SIZE) % PACKED_WIN_SIZE;
      for (int i = 0; i < PACKED_WIN_SIZE; i++) {
        packedWin[i] = ringBuf[(startIdx + i) % PACKED_WIN_SIZE];
      }
      capState = CAP_IDLE;
      runTinyMLClassification(localMaxAmp);
    }
  }
}

void loop() {
  // Serial Commands
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '+' || c == '=') {
      triggerThreshold += 200;
      Serial.printf("[CONFIG] Trigger threshold: %ld\n", triggerThreshold);
      drawCounters(true);
    } else if (c == '-' || c == '_') {
      if (triggerThreshold > 400) triggerThreshold -= 200;
      Serial.printf("[CONFIG] Trigger threshold: %ld\n", triggerThreshold);
      drawCounters(true);
    } else if (c == 'r' || c == 'R') {
      tipCount = 0;
      knockRejectedCount = 0;
      strncpy(lastTipTimeStr, "--:--:--", sizeof(lastTipTimeStr));
      Serial.println("[RESET] Counters cleared to 0.");
      drawCounters(true);
    } else if (c == 't' || c == 'T') {
      for (int i = 0; i < PACKED_WIN_SIZE; i++) {
        packedWin[i] = ringBuf[(ringWriteIdx + i) % PACKED_WIN_SIZE];
      }
      runTinyMLClassification(livePeak);
    }
  }

  // Read 256 stereo frames (16 blocks of 16 frames)
  size_t bytesRead = i2s.readBytes((char *)audioBuffer, sizeof(audioBuffer));
  if (bytesRead > 0) {
    int frames = bytesRead / 4;
    for (int base = 0; base + 15 < frames; base += 16) {
      // Mix stereo -> mono for this 16-frame block
      for (int j = 0; j < 16; j++) {
        int32_t m1 = audioBuffer[(base + j) * 2];
        int32_t m2 = audioBuffer[(base + j) * 2 + 1];
        monoBlock[j] = (int16_t)((m1 + m2) >> 1);
      }
      // Auto-locate the 2 active consecutive frames in this 16-frame block (zero-free packing)
      int bestK = 0;
      int32_t bestEnergy = -1;
      for (int k = 0; k < 16; k++) {
        int32_t e = abs(monoBlock[k]) + abs(monoBlock[(k + 1) & 15]);
        if (e > bestEnergy) {
          bestEnergy = e;
          bestK = k;
        }
      }
      pushPackedSample(monoBlock[bestK]);
      pushPackedSample(monoBlock[(bestK + 1) & 15]);
    }
  }

  unsigned long now = millis();

  // Expire event banner back to LISTENING
  if (bannerExpireMs != 0 && now >= bannerExpireMs) {
    bannerExpireMs = 0;
    drawStatusBanner("LISTENING...", COLOR_TRACK);
  }

  // Update Mic Bar ~10 FPS
  if (now - lastUiMs >= 100) {
    lastUiMs = now;
    updateMicBar(livePeak);
    livePeak = 0;
  }

  // 2-second heartbeat
  if (now - lastHeartbeatMs >= 2000) {
    lastHeartbeatMs = now;
    if (capState == CAP_IDLE) {
      Serial.printf("[%s] [IDLE] Tips:%lu (%.2fmm) | Knocks Ignored:%lu | Thresh:%ld\n",
                    getTimestampStr().c_str(), tipCount, tipCount * MM_PER_TIP,
                    knockRejectedCount, triggerThreshold);
    }
  }
}
