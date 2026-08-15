/*
  ESP32-S3 ALL-IN-ONE KEY TOOL (CYFRAL ADC DMA + RW15 + RW2000 + DALLAS + TM01)
  =============================================================================
  Hardware Schematics:
  --------------------
  MCU: ESP32-S3 Dev Module

  Display (ST7735 128x160 SPI):
    SCK  -> GPIO8
    MOSI -> GPIO9
    CS   -> GPIO10
    DC   -> GPIO11
    RST  -> GPIO12
    VCC  -> 3.3V
    GND  -> GND

  Buttons (INPUT_PULLUP to 3.3V, button contacts short to GND):
    READ -> GPIO14 to GND
    MODE -> GPIO15 to GND
    BACK -> GPIO16 to GND

  RGB Status LED:
    WS2812 / NeoPixel -> GPIO48

  Dallas OneWire Interface (GPIO13):
    - Low-Voltage side of N-MOSFET (S10R4) level shifter:
        * Source -> GPIO13 & 4.7k pull-up to 3.3V
        * Gate   -> 3.3V
        * Drain  -> Key Center Contact (DATA) & 2.2k..4.7k pull-up to +5V
        * Key Outer Contact -> GND

  Cyfral ADC Reader Interface (GPIO4):
    - +5V -> 2.4k pull-up -> Key Center Contact (DATA)
    - Key DATA -> 18k resistor -> Divider Node
    - Divider Node -> 10k resistor -> GND
    - Divider Node -> 1k series protection resistor -> GPIO4 (ADC1_CH3)
    - Key Outer Contact -> GND

  Cyfral NPN Writer Interface (RW15 / RW2000 on GPIO5):
    - GPIO5 -> 2.2k -> Base of NPN (BC337 / 2N2222 / S8050)
    - Base -> 47k -> GND
    - Emitter -> GND
    - Collector -> Key Center Contact (DATA)
    - Key DATA -> 1k pull-up to external Bench PSU (+12V for RW15, +8V for RW2000)
    - PSU GND -> ESP32 GND
*/

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <OneWire.h>
#include <iButtonTag.h>

// ---------------- Pins ----------------
#define TFT_SCK         PA5
#define TFT_MOSI        PA7
#define TFT_CS          PB0
#define TFT_DC          PB1
#define TFT_RST         PB10

#define IBUTTON_PIN     PB6

#define BTN_READ        PC8
#define BTN_MODE        PC9
#define BTN_BACK        PC10

#define CYFRAL_ADC_GPIO PC0
#define WRITE_DATA_PIN  PA8
#define RGB_PIN        48
#define MUX_A0           PB12
#define MUX_A1           PB13
#define MUX_A2           PB14
#define MUX_EN           PB15
#define BOOST_EN         PC11
#define BOOST_VSEL       PC12

// ---------------- Hardware Objects ----------------
SPIClass tftSPI(TFT_MOSI, NC, TFT_SCK);
Adafruit_ST7735 tft(&tftSPI, TFT_CS, TFT_DC, TFT_RST);
iButtonTag ibutton(IBUTTON_PIN);

// ---------------- App States ----------------
enum AppMode {
  MODE_CYFRAL,
  MODE_RW15,
  MODE_RW2000,
  MODE_DALLAS_READ,
  MODE_DALLAS_CLONE,
  MODE_DALLAS_TM01
};

enum CloneStage {
  CLONE_READ_SOURCE,
  CLONE_WRITE_DEST,
  CLONE_DONE
};

struct ButtonState {
  uint8_t pin;
  bool raw;
  bool state;
  uint32_t changedAt;
};

AppMode appMode = MODE_CYFRAL;
CloneStage cloneStage = CLONE_READ_SOURCE;

ButtonState btnRead = {BTN_READ, HIGH, HIGH, 0};
ButtonState btnMode = {BTN_MODE, HIGH, HIGH, 0};
ButtonState btnBack = {BTN_BACK, HIGH, HIGH, 0};

// ---------------- Memory Buffers ----------------
struct CyfralCandidate {
  uint64_t raw36;
  uint16_t id16;
  bool measuredHigh;
};
static CyfralCandidate savedCyfralKey = {};
static bool hasSavedCyfralKey = false;

uint8_t sourceDallasRom[8] = {0};
bool sourceDallasValid = false;

portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

// ---------------- Cyfral ADC Definitions ----------------
static const uint32_t ADC_SAMPLE_RATE = 80000;
static const uint32_t CAPTURE_SAMPLES = 12000;
static uint16_t adcSamples[CAPTURE_SAMPLES];
static const uint32_t ADC_DMA_READ_BYTES = 512;
static uint8_t adcDmaBuf[ADC_DMA_READ_BYTES];
static const char* adcFailStage = "none";

static const uint16_t PULSE_MIN_US = 10;
static const uint16_t PULSE_MAX_US = 260;
static const uint16_t MAX_RUNS = 1600;

struct Run {
  uint16_t samples;
  bool level;
};
static Run runs[MAX_RUNS];

static const uint8_t MAX_CANDIDATES = 64;
static CyfralCandidate candidates[MAX_CANDIDATES];

// Таблица конвертации полубайта ID (0..F) в 8-битный код тетрад Cyfral для RW15
static const uint8_t cyfralNibbleToByte[16] = {
  0x77, 0x7B, 0x7D, 0x7E, // 0..3
  0xB7, 0xBB, 0xBD, 0xBE, // 4..7
  0xD7, 0xDB, 0xDD, 0xDE, // 8..B
  0xE7, 0xEB, 0xED, 0xEE  // C..F
};

// ---------------- Helper Functions ----------------
void setRGB(uint8_t r, uint8_t g, uint8_t b) {
  neopixelWrite(RGB_PIN, r, g, b);
}

// NPN-драйвер с открытым коллектором
inline void npnLineLow() {
  digitalWrite(WRITE_DATA_PIN, HIGH); // NPN открыт -> линия прижата к GND (~0V)
}

inline void npnLineHigh() {
  digitalWrite(WRITE_DATA_PIN, LOW);  // NPN закрыт -> подтяжка 1к выдает напряжение питания (+8V / +12V)
}

void printHexByte(uint8_t v) {
  if (v < 0x10) tft.print('0');
  tft.print(v, HEX);
}

void serialPrintRom(const uint8_t rom[8]) {
  for (int i = 0; i < 8; i++) {
    if (rom[i] < 0x10) Serial.print('0');
    Serial.print(rom[i], HEX);
  }
  Serial.println();
}

void printRom4x2(const uint8_t rom[8], int y) {
  tft.setCursor(5, y);
  for (int i = 0; i < 4; i++) { printHexByte(rom[i]); tft.print(' '); }
  tft.setCursor(5, y + 20);
  for (int i = 4; i < 8; i++) { printHexByte(rom[i]); tft.print(' '); }
}

void raw36ToFiveBytes(uint64_t raw36, uint8_t out[5]) {
  uint64_t shifted = raw36 << 4;
  out[0] = (uint8_t)(shifted >> 32);
  out[1] = (uint8_t)(shifted >> 24);
  out[2] = (uint8_t)(shifted >> 16);
  out[3] = (uint8_t)(shifted >> 8);
  out[4] = (uint8_t)(shifted);
}

const char* writableTypeName(int8_t type) {
  switch (type) {
    case IBUTTON_RW1990V1: return "RW1990 V1";
    case IBUTTON_RW1990V2: return "RW1990 V2";
    case IBUTTON_RW2004:   return "RW2004";
    case IBUTTON_TM01:     return "TM01";
    default:               return "UNKNOWN";
  }
}

bool buttonPressed(ButtonState &b) {
  bool nowRaw = digitalRead(b.pin);
  uint32_t now = millis();
  if (nowRaw != b.raw) {
    b.raw = nowRaw;
    b.changedAt = now;
  }
  if ((now - b.changedAt) > 20) {
    if (nowRaw != b.state) {
      b.state = nowRaw;
      if (b.state == LOW) return true;
    }
  }
  return false;
}

// ---------------- UI Screens ----------------
void drawCyfralHome() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 5);
  tft.print("MODE:");
  tft.setTextColor(ST77XX_ORANGE);
  tft.setCursor(5, 25);
  tft.print("CYFRAL-R");
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 52);
  if (hasSavedCyfralKey) {
    tft.print("Saved ID: 0x");
    tft.setTextColor(ST77XX_YELLOW);
    printHexByte((uint8_t)(savedCyfralKey.id16 >> 8));
    printHexByte((uint8_t)savedCyfralKey.id16);
  } else {
    tft.print("No key saved.");
  }
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 126);
  tft.print("READ = read key");
  tft.setCursor(5, 142);
  tft.print("MODE = switch");
  setRGB(0, 0, 15);
}

void drawRW15Home() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 5);
  tft.print("MODE:");
  tft.setTextColor(ST77XX_RED);
  tft.setCursor(5, 25);
  tft.print("WRITE RW15");
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 52);
  tft.print("Supply: +12V (1k pull)");
  tft.setCursor(5, 68);
  if (hasSavedCyfralKey) {
    tft.print("Target ID: 0x");
    tft.setTextColor(ST77XX_YELLOW);
    printHexByte((uint8_t)(savedCyfralKey.id16 >> 8));
    printHexByte((uint8_t)savedCyfralKey.id16);
  } else {
    tft.setTextColor(ST77XX_RED);
    tft.print("No key saved!");
  }
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 126);
  tft.print("READ = burn RW15");
  tft.setCursor(5, 142);
  tft.print("MODE = switch");
  setRGB(15, 0, 0);
}

void drawRW2000Home() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 5);
  tft.print("MODE:");
  tft.setTextColor(ST77XX_MAGENTA);
  tft.setCursor(5, 25);
  tft.print("WRITE RW2K");
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 52);
  tft.print("Supply: +8V (1k pull)");
  tft.setCursor(5, 68);
  if (hasSavedCyfralKey) {
    tft.print("Target ID: 0x");
    tft.setTextColor(ST77XX_YELLOW);
    printHexByte((uint8_t)(savedCyfralKey.id16 >> 8));
    printHexByte((uint8_t)savedCyfralKey.id16);
  } else {
    tft.setTextColor(ST77XX_RED);
    tft.print("No key saved!");
  }
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 126);
  tft.print("READ = burn RW2000");
  tft.setCursor(5, 142);
  tft.print("MODE = switch");
  setRGB(15, 0, 15);
}

void drawDallasReadHome() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 5);
  tft.print("MODE:");
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 25);
  tft.print("DALLAS-R");
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 126);
  tft.print("READ = read key");
  tft.setCursor(5, 142);
  tft.print("MODE = switch");
  setRGB(0, 15, 15);
}

void drawDallasCloneHome() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 5);
  tft.print("MODE:");
  tft.setTextColor(ST77XX_GREEN);
  tft.setCursor(5, 25);
  tft.print("CLONE AUTO");
  tft.setTextSize(1);
  if (cloneStage == CLONE_READ_SOURCE) {
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(5, 52);
    tft.print("Target: RW1990/2004");
    tft.setCursor(5, 66);
    tft.setTextColor(ST77XX_YELLOW);
    tft.print("Touch Original Key");
    tft.setTextColor(ST77XX_CYAN);
    tft.setCursor(5, 126);
    tft.print("READ = read source");
    setRGB(15, 0, 15);
  } else if (cloneStage == CLONE_WRITE_DEST) {
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(5, 48);
    tft.print("Src ROM:");
    tft.setCursor(5, 60);
    for (int i = 0; i < 8; i++) {
      if (sourceDallasRom[i] < 0x10) tft.print('0');
      tft.print(sourceDallasRom[i], HEX);
    }
    tft.setTextColor(ST77XX_GREEN);
    tft.setCursor(5, 84);
    tft.print("Touch Blank Key");
    tft.setTextColor(ST77XX_CYAN);
    tft.setCursor(5, 116);
    tft.print("READ = write now");
    tft.setCursor(5, 136);
    tft.print("BACK = cancel");
    setRGB(15, 15, 0);
  }
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 152);
  if (cloneStage == CLONE_READ_SOURCE) tft.print("MODE = switch");
}

void drawDallasTM01Home() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 5);
  tft.print("MODE:");
  tft.setTextColor(ST77XX_YELLOW);
  tft.setCursor(5, 25);
  tft.print("CLONE TM01");
  tft.setTextSize(1);
  if (cloneStage == CLONE_READ_SOURCE) {
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(5, 52);
    tft.print("Target: TM01/TM01A");
    tft.setCursor(5, 66);
    tft.setTextColor(ST77XX_YELLOW);
    tft.print("Touch Original Key");
    tft.setTextColor(ST77XX_CYAN);
    tft.setCursor(5, 126);
    tft.print("READ = read source");
    setRGB(15, 10, 0);
  } else if (cloneStage == CLONE_WRITE_DEST) {
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(5, 48);
    tft.print("Src ROM:");
    tft.setCursor(5, 60);
    for (int i = 0; i < 8; i++) {
      if (sourceDallasRom[i] < 0x10) tft.print('0');
      tft.print(sourceDallasRom[i], HEX);
    }
    tft.setTextColor(ST77XX_YELLOW);
    tft.setCursor(5, 84);
    tft.print("Touch TM01 Blank");
    tft.setTextColor(ST77XX_CYAN);
    tft.setCursor(5, 116);
    tft.print("READ = burn TM01");
    tft.setCursor(5, 136);
    tft.print("BACK = cancel");
    setRGB(15, 15, 0);
  }
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 152);
  if (cloneStage == CLONE_READ_SOURCE) tft.print("MODE = switch");
}

void drawHome() {
  if (appMode == MODE_CYFRAL) drawCyfralHome();
  else if (appMode == MODE_RW15) drawRW15Home();
  else if (appMode == MODE_RW2000) drawRW2000Home();
  else if (appMode == MODE_DALLAS_READ) drawDallasReadHome();
  else if (appMode == MODE_DALLAS_CLONE) drawDallasCloneHome();
  else if (appMode == MODE_DALLAS_TM01) drawDallasTM01Home();
}

void drawCyfralSuccess(
  const CyfralCandidate &key, uint8_t repeats, uint16_t threshold,
  uint16_t p10, uint16_t p90, uint16_t halfT, uint32_t actRate
) {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_GREEN);
  tft.setCursor(5, 2);
  tft.print("CYFRAL OK");
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 24); tft.print("ID16 : 0x");
  tft.setTextColor(ST77XX_YELLOW);
  printHexByte((uint8_t)(key.id16 >> 8));
  printHexByte((uint8_t)key.id16);

  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 36); tft.print("RAW36: ");
  uint8_t raw[5];
  raw36ToFiveBytes(key.raw36, raw);
  for (uint8_t i = 0; i < 5; i++) {
    printHexByte(raw[i]);
    if (i != 4) tft.print(' ');
  }
  tft.setCursor(5, 50); tft.print("Tresh: "); tft.print(threshold);
  tft.setCursor(5, 60); tft.print("p10  : "); tft.print(p10);
  tft.setCursor(5, 70); tft.print("p90  : "); tft.print(p90);
  tft.setCursor(5, 80); tft.print("HalfT: "); tft.print(halfT); tft.print(" us");
  tft.setCursor(5, 90); tft.print("Rate : "); tft.print(actRate);
  tft.setCursor(5, 100); tft.print("Rpts : "); tft.print(repeats);
  tft.setTextColor(ST77XX_MAGENTA);
  tft.setCursor(5, 120);
  tft.print("MODE = write menu");
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 146);
  tft.print("READ=again BACK=idle");
  setRGB(0, 25, 0);
}

void showStatusMsg(const char* title, const char* text, uint16_t color) {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(true);
  tft.setTextSize(2);
  tft.setTextColor(color);
  tft.setCursor(5, 5);
  tft.print(title);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 40);
  tft.print(text);
}

void showDallasReadResult(const uint8_t rom[8], bool crcOK) {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  tft.setTextColor(crcOK ? ST77XX_GREEN : ST77XX_RED);
  tft.setCursor(5, 5);
  tft.print(crcOK ? "DALLAS OK" : "CRC ERROR");
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 38);
  tft.print("ROM:");
  printRom4x2(rom, 53);
  tft.setCursor(5, 95);
  tft.setTextColor(crcOK ? ST77XX_GREEN : ST77XX_RED);
  tft.print(crcOK ? "CRC: OK" : "CRC: BAD");
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 110);
  tft.print("Family: 0x");
  printHexByte(rom[0]);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 144);
  tft.print("READ=again BACK=idle");
  setRGB(crcOK ? 0 : 18, crcOK ? 18 : 0, 0);
}

void showDallasWriteResult(bool ok, const uint8_t verifyRom[8]) {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  tft.setTextColor(ok ? ST77XX_GREEN : ST77XX_RED);
  tft.setCursor(5, 5);
  tft.print(ok ? "VERIFY OK" : "WRITE FAIL");
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 42);
  tft.print("READBACK:");
  printRom4x2(verifyRom, 58);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 144);
  tft.print("READ = new clone");
  setRGB(ok ? 0 : 20, ok ? 20 : 0, 0);
}

// ---------------- Cyfral ADC Core Logic ----------------
bool captureCyfralAdc(uint32_t &captured, esp_err_t &errOut) {
  captured = 0;
  errOut = ESP_OK;
  adcFailStage = "init";

  adc_unit_t unit;
  adc_channel_t channel;

  adcFailStage = "io_to_channel";
  esp_err_t err = adc_continuous_io_to_channel(CYFRAL_ADC_GPIO, &unit, &channel);
  if (err != ESP_OK) { errOut = err; return false; }
  if (unit != ADC_UNIT_1) {
    adcFailStage = "not_adc1";
    errOut = ESP_ERR_INVALID_ARG;
    return false;
  }

  adc_continuous_handle_t handle = NULL;
  adc_continuous_handle_cfg_t handleCfg = {};
  handleCfg.max_store_buf_size = 4096;
  handleCfg.conv_frame_size = ADC_DMA_READ_BYTES;

  adcFailStage = "new_handle";
  err = adc_continuous_new_handle(&handleCfg, &handle);
  if (err != ESP_OK) { errOut = err; return false; }

  adc_digi_pattern_config_t pattern = {};
  pattern.atten = ADC_ATTEN_DB_12;
  pattern.channel = channel;
  pattern.unit = ADC_UNIT_1;
  pattern.bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;

  adc_continuous_config_t digCfg = {};
  digCfg.sample_freq_hz = ADC_SAMPLE_RATE;
  digCfg.conv_mode = ADC_CONV_SINGLE_UNIT_1;
  digCfg.format = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
  digCfg.pattern_num = 1;
  digCfg.adc_pattern = &pattern;

  adcFailStage = "config";
  err = adc_continuous_config(handle, &digCfg);
  if (err != ESP_OK) { adc_continuous_deinit(handle); errOut = err; return false; }

  adcFailStage = "start";
  err = adc_continuous_start(handle);
  if (err != ESP_OK) { adc_continuous_deinit(handle); errOut = err; return false; }

  adcFailStage = "read";
  uint64_t startUs = esp_timer_get_time();
  uint64_t lastDataUs = startUs;

  while (captured < CAPTURE_SAMPLES) {
    if ((esp_timer_get_time() - startUs) > 1000000ULL) {
      adcFailStage = "capture_timeout";
      err = ESP_ERR_TIMEOUT;
      break;
    }

    uint32_t retBytes = 0;
    err = adc_continuous_read(handle, adcDmaBuf, ADC_DMA_READ_BYTES, &retBytes, 20);
    if (err == ESP_ERR_TIMEOUT) {
      if ((esp_timer_get_time() - lastDataUs) > 500000ULL) {
        adcFailStage = "read_timeout";
        break;
      }
      continue;
    }
    if (err != ESP_OK) { adcFailStage = "read_error"; break; }
    if (retBytes == 0) continue;

    lastDataUs = esp_timer_get_time();

    for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= retBytes; i += SOC_ADC_DIGI_RESULT_BYTES) {
      adc_digi_output_data_t *p = (adc_digi_output_data_t *)&adcDmaBuf[i];
      if (p->type2.channel != (uint32_t)channel) continue;
      if (captured < CAPTURE_SAMPLES) adcSamples[captured++] = (uint16_t)p->type2.data;
    }
  }

  esp_err_t stopErr = adc_continuous_stop(handle);
  esp_err_t deinitErr = adc_continuous_deinit(handle);

  if (err != ESP_OK && err != ESP_ERR_TIMEOUT) { errOut = err; return false; }
  if (stopErr != ESP_OK || deinitErr != ESP_OK) { errOut = ESP_FAIL; return false; }

  if (captured != CAPTURE_SAMPLES) {
    if (strcmp(adcFailStage, "read") == 0) {
      adcFailStage = "incomplete_capture";
    }
    errOut = ESP_ERR_TIMEOUT;
    return false;
  }

  return true;
}

uint16_t percentileFromHistogram(const uint32_t hist[256], uint32_t total, uint8_t percentile) {
  uint32_t target = ((uint64_t)total * percentile) / 100;
  uint32_t acc = 0;
  for (uint16_t i = 0; i < 256; i++) {
    acc += hist[i];
    if (acc >= target) return (uint16_t)(i << 4);
  }
  return 4095;
}

bool buildRunsAndThreshold(
  uint32_t sampleCount,
  uint16_t &threshold,
  uint16_t &p10,
  uint16_t &p90,
  uint32_t &crossings,
  uint16_t &runCount
) {
  uint32_t hist[256] = {0};
  for (uint32_t i = 0; i < sampleCount; i++) {
    uint16_t v = adcSamples[i];
    hist[v >> 4]++;
  }

  p10 = percentileFromHistogram(hist, sampleCount, 10);
  p90 = percentileFromHistogram(hist, sampleCount, 90);
  threshold = (uint16_t)(((uint32_t)p10 + p90) / 2);

  crossings = 0;
  runCount = 0;
  bool state = adcSamples[0] > threshold;
  uint32_t runSamples = 1;

  for (uint32_t i = 1; i < sampleCount; i++) {
    bool nowState = adcSamples[i] > threshold;
    if (nowState == state) {
      runSamples++;
      continue;
    }
    crossings++;
    if (runCount < MAX_RUNS) {
      runs[runCount].level = state;
      runs[runCount].samples = (runSamples > 65535UL) ? 65535 : (uint16_t)runSamples;
      runCount++;
    } else {
      return false; // Предотвращаем искажение halfT при переполнении буфера
    }
    state = nowState;
    runSamples = 1;
  }

  if (runCount < MAX_RUNS) {
    runs[runCount].level = state;
    runs[runCount].samples = (runSamples > 65535UL) ? 65535 : (uint16_t)runSamples;
    runCount++;
  } else {
    return false;
  }

  return true;
}

bool validDataNibble(uint8_t nibble, uint8_t &twoBits) {
  switch (nibble & 0x0F) {
    case 0b1110: twoBits = 0b11; return true;
    case 0b1101: twoBits = 0b10; return true;
    case 0b1011: twoBits = 0b01; return true;
    case 0b0111: twoBits = 0b00; return true;
    default: return false;
  }
}

bool decode36PulseWindow(const uint16_t pulseUs[36], uint16_t halfT, uint64_t &raw36, uint16_t &id16) {
  bool bits[36];
  for (uint8_t i = 0; i < 36; i++) {
    uint16_t d = pulseUs[i];
    if (d < PULSE_MIN_US || d > PULSE_MAX_US) return false;
    bits[i] = d > halfT;
  }
  if (bits[0] || bits[1] || bits[2] || !bits[3]) return false;
  raw36 = 0;
  for (uint8_t i = 0; i < 36; i++) raw36 = (raw36 << 1) | (bits[i] ? 1ULL : 0ULL);
  id16 = 0;
  for (uint8_t group = 0; group < 8; group++) {
    uint8_t nibble = 0;
    for (uint8_t b = 0; b < 4; b++) nibble = (uint8_t)((nibble << 1) | (bits[4 + group * 4 + b] ? 1 : 0));
    uint8_t twoBits = 0;
    if (!validDataNibble(nibble, twoBits)) return false;
    id16 = (uint16_t)((id16 << 2) | twoBits);
  }
  return true;
}

uint8_t collectCandidates(bool wantedLevel, uint16_t runCount, uint16_t halfT) {
  uint16_t pulseList[MAX_RUNS / 2];
  uint16_t pulseCount = 0;
  for (uint16_t i = 0; i < runCount; i++) {
    if (runs[i].level != wantedLevel) continue;
    uint16_t us = (uint16_t)(((uint64_t)runs[i].samples * 1000000ULL + ADC_SAMPLE_RATE / 2) / ADC_SAMPLE_RATE);
    if (pulseCount < (MAX_RUNS / 2)) pulseList[pulseCount++] = us;
  }
  uint8_t added = 0;
  if (pulseCount < 36) return 0;
  for (uint16_t start = 0; start + 36 <= pulseCount && added < MAX_CANDIDATES; start++) {
    uint16_t w[36];
    for (uint8_t i = 0; i < 36; i++) w[i] = pulseList[start + i];
    uint64_t raw36 = 0;
    uint16_t id16 = 0;
    if (decode36PulseWindow(w, halfT, raw36, id16)) {
      candidates[added].raw36 = raw36;
      candidates[added].id16 = id16;
      candidates[added].measuredHigh = wantedLevel;
      added++;
    }
  }
  return added;
}

bool findRepeatedCandidate(uint8_t count, CyfralCandidate &best, uint8_t &repeatCount) {
  repeatCount = 0;
  for (uint8_t i = 0; i < count; i++) {
    uint8_t n = 1;
    for (uint8_t j = i + 1; j < count; j++) {
      if (candidates[i].raw36 == candidates[j].raw36) n++;
    }
    if (n > repeatCount) {
      repeatCount = n;
      best = candidates[i];
    }
  }
  return repeatCount >= 2;
}

void actionReadCyfral() {
  showStatusMsg("READING...", "Capturing Cyfral ADC", ST77XX_YELLOW);
  setRGB(15, 7, 0);
  uint32_t captured = 0;
  esp_err_t adcErr = ESP_OK;
  if (!captureCyfralAdc(captured, adcErr)) {
    char errMsg[32];
    snprintf(errMsg, sizeof(errMsg), "ADC fail: %s", adcFailStage);
    showStatusMsg("ADC ERROR", errMsg, ST77XX_RED);
    setRGB(18, 0, 0);
    return;
  }
  uint16_t threshold = 0, p10 = 0, p90 = 0, runCount = 0;
  uint32_t crossings = 0;

  if (!buildRunsAndThreshold(captured, threshold, p10, p90, crossings, runCount)) {
    showStatusMsg("NOISE DETECT", "Buffer full (too noisy)", ST77XX_RED);
    setRGB(18, 0, 0);
    return;
  }

  uint16_t span = p90 - p10;
  if (span < 50) {
    showStatusMsg("NO SIGNAL", "Key not detected", ST77XX_RED);
    setRGB(18, 0, 0);
    return;
  }

  uint16_t halfT = 0;
  if (crossings > 0) {
    uint64_t captureUs = (uint64_t)captured * 1000000ULL / ADC_SAMPLE_RATE;
    halfT = (uint16_t)(captureUs / crossings);
  }
  if (halfT < 15 || halfT > 180) {
    showStatusMsg("NO SIGNAL", "No key or noisy signal", ST77XX_RED);
    setRGB(18, 0, 0);
    return;
  }

  // Проход 1: Положительная полярность (HIGH-импульсы)
  uint8_t totalHigh = collectCandidates(true, runCount, halfT);
  CyfralCandidate best = {};
  uint8_t repeats = 0;
  if (findRepeatedCandidate(totalHigh, best, repeats)) {
    savedCyfralKey = best;
    hasSavedCyfralKey = true;
    drawCyfralSuccess(best, repeats, threshold, p10, p90, halfT, ADC_SAMPLE_RATE);
    return;
  }

  // Проход 2: Инверсная полярность (LOW-импульсы)
  uint8_t totalLow = collectCandidates(false, runCount, halfT);
  if (findRepeatedCandidate(totalLow, best, repeats)) {
    savedCyfralKey = best;
    hasSavedCyfralKey = true;
    drawCyfralSuccess(best, repeats, threshold, p10, p90, halfT, ADC_SAMPLE_RATE);
    return;
  }

  showStatusMsg("NO FRAME", "Could not decode Cyfral", ST77XX_RED);
  setRGB(18, 0, 0);
}

// ---------------- RW15 Protocol Logic ----------------
uint32_t encodeCyfralToRW15(uint16_t cyfralId) {
  uint32_t payload = 0;
  for (int i = 0; i < 4; i++) {
    uint8_t nibble = (cyfralId >> (12 - i * 4)) & 0x0F;
    payload = (payload << 8) | cyfralNibbleToByte[nibble];
  }
  return payload;
}

inline void IRAM_ATTR sendRW15BitNPN(bool bitVal) {
  if (!bitVal) {
    // Логический '0': Линия HIGH 128 мкс, Линия LOW 18 мкс
    npnLineHigh();
    delayMicroseconds(128);
    npnLineLow();
    delayMicroseconds(18);
  } else {
    // Логическая '1': Линия HIGH 8 мкс, Линия LOW 138 мкс
    npnLineHigh();
    delayMicroseconds(8);
    npnLineLow();
    delayMicroseconds(138);
  }
}

void actionWriteRW15() {
  if (!hasSavedCyfralKey) {
    showStatusMsg("NO KEY", "Read Cyfral key first!", ST77XX_RED);
    setRGB(25, 0, 0);
    return;
  }

  showStatusMsg("CHECK PSU", "Connect +12V PSU", ST77XX_ORANGE);
  setRGB(15, 10, 0);
  delay(1200);

  for (int i = 3; i > 0; i--) {
    char buf[32];
    snprintf(buf, sizeof(buf), "Write in %d...", i);
    showStatusMsg("PREPARE RW15", buf, ST77XX_ORANGE);
    delay(1000);
  }

  showStatusMsg("WRITING...", "RW15 Programming (12V)", ST77XX_MAGENTA);
  setRGB(15, 0, 15);

  uint16_t preamble = 0xA581;
  uint32_t payload = encodeCyfralToRW15(savedCyfralKey.id16);

  pinMode(WRITE_DATA_PIN, OUTPUT);
  npnLineLow();
  delay(10);

  portENTER_CRITICAL(&timerMux);

  // 1. Vpp Setup Pulse (Линия HIGH на 173 мкс)
  npnLineHigh();
  delayMicroseconds(173);
  npnLineLow();
  delayMicroseconds(20);

  // 2. Отправка 16 бит преамбулы (0xA581) MSB-First
  for (int i = 15; i >= 0; i--) {
    sendRW15BitNPN((preamble >> i) & 0x01);
  }

  // 3. Отправка 32 бит кода ключа MSB-First
  for (int i = 31; i >= 0; i--) {
    sendRW15BitNPN((payload >> i) & 0x01);
  }

  // 4. Commit / Vpp Latch (Линия HIGH на 498 мкс)
  npnLineHigh();
  delayMicroseconds(498);
  npnLineLow();

  portEXIT_CRITICAL(&timerMux);

  delay(150);
  pinMode(WRITE_DATA_PIN, INPUT);

  showStatusMsg("WRITE DONE", "Verify on Cyfral reader", ST77XX_GREEN);
  setRGB(0, 25, 0);
}

// ---------------- RW2000 Protocol Logic ----------------
void actionWriteRW2000() {
  if (!hasSavedCyfralKey) {
    showStatusMsg("NO KEY", "Read Cyfral key first!", ST77XX_RED);
    setRGB(25, 0, 0);
    return;
  }

  showStatusMsg("CHECK PSU", "Connect +8V PSU", ST77XX_ORANGE);
  setRGB(15, 10, 0);
  delay(1200);

  for (int i = 3; i > 0; i--) {
    char buf[32];
    snprintf(buf, sizeof(buf), "Write in %d...", i);
    showStatusMsg("PREPARE KEY", buf, ST77XX_ORANGE);
    delay(1000);
  }

  showStatusMsg("WRITING...", "RW2000 programming", ST77XX_MAGENTA);
  setRGB(15, 0, 15);

  pinMode(WRITE_DATA_PIN, OUTPUT);
  npnLineHigh();
  delay(10);

  npnLineLow();
  delay(15);
  npnLineHigh();
  delay(1);

  portENTER_CRITICAL(&timerMux);

  for (int i = 35; i >= 0; i--) {
    bool bitVal = ((savedCyfralKey.raw36 >> i) & 0x01ULL);
    if (bitVal) {
      npnLineLow();
      delayMicroseconds(60);
      npnLineHigh();
      delayMicroseconds(20);
    } else {
      npnLineLow();
      delayMicroseconds(20);
      npnLineHigh();
      delayMicroseconds(60);
    }
  }

  npnLineHigh();
  portEXIT_CRITICAL(&timerMux);

  delay(150);
  pinMode(WRITE_DATA_PIN, INPUT);

  showStatusMsg("WRITE DONE", "Remove PSU / verify", ST77XX_GREEN);
  setRGB(0, 25, 0);
}

// ---------------- Dallas Core Logic ----------------
bool readDallasRom(uint8_t rom[8], bool &crcOK) {
  iButtonCode code;
  int8_t status = ibutton.readCode(code);
  if (status == 0) { crcOK = false; return false; }
  for (int i = 0; i < 8; i++) rom[i] = code[i];
  crcOK = (status == 1);
  return true;
}

bool writeAndVerifyDallas(const uint8_t wantedRom[8], int8_t type, uint8_t verifyRom[8]) {
  iButtonCode wanted, verify;
  for (int i = 0; i < 8; i++) { wanted[i] = wantedRom[i]; verifyRom[i] = 0xFF; }
  int8_t writeStatus = ibutton.writeCode(wanted, type, true);
  delay(120);
  int8_t readStatus = ibutton.readCode(verify);
  if (readStatus != 0) {
    for (int i = 0; i < 8; i++) verifyRom[i] = verify[i];
  }
  if (writeStatus != 1 || readStatus != 1) return false;
  for (int i = 0; i < 8; i++) {
    if (verify[i] != wanted[i]) return false;
  }
  return true;
}

void actionDallasRead() {
  uint8_t rom[8];
  bool crcOK = false;
  if (!readDallasRom(rom, crcOK)) {
    showStatusMsg("NO KEY", "No Dallas response", ST77XX_RED);
    setRGB(18, 0, 0);
    return;
  }
  showDallasReadResult(rom, crcOK);
}

void actionDallasClone() {
  if (cloneStage == CLONE_DONE) {
    cloneStage = CLONE_READ_SOURCE;
    sourceDallasValid = false;
    drawDallasCloneHome();
    return;
  }
  if (cloneStage == CLONE_READ_SOURCE) {
    uint8_t rom[8];
    bool crcOK = false;
    if (!readDallasRom(rom, crcOK)) {
      showStatusMsg("NO SOURCE", "Touch original key", ST77XX_RED);
      setRGB(18, 0, 0);
      return;
    }
    if (!crcOK) {
      showDallasReadResult(rom, false);
      return;
    }
    for (int i = 0; i < 8; i++) sourceDallasRom[i] = rom[i];
    sourceDallasValid = true;
    cloneStage = CLONE_WRITE_DEST;
    drawDallasCloneHome();
    return;
  }
  if (cloneStage == CLONE_WRITE_DEST && sourceDallasValid) {
    int8_t type = ibutton.detectWritableType();
    if (type <= IBUTTON_UNKNOWN) {
      showStatusMsg("NO BLANK", "Unknown/non-writable key", ST77XX_RED);
      setRGB(18, 0, 0);
      return;
    }
    showStatusMsg("WRITING", writableTypeName(type), ST77XX_YELLOW);
    setRGB(18, 8, 0);
    uint8_t verifyRom[8];
    bool ok = writeAndVerifyDallas(sourceDallasRom, type, verifyRom);
    showDallasWriteResult(ok, verifyRom);
    cloneStage = CLONE_DONE;
  }
}

void actionDallasCloneTM01() {
  if (cloneStage == CLONE_DONE) {
    cloneStage = CLONE_READ_SOURCE;
    sourceDallasValid = false;
    drawDallasTM01Home();
    return;
  }
  if (cloneStage == CLONE_READ_SOURCE) {
    uint8_t rom[8];
    bool crcOK = false;
    if (!readDallasRom(rom, crcOK)) {
      showStatusMsg("NO SOURCE", "Touch original key", ST77XX_RED);
      setRGB(18, 0, 0);
      return;
    }
    if (!crcOK) {
      showDallasReadResult(rom, false);
      return;
    }
    for (int i = 0; i < 8; i++) sourceDallasRom[i] = rom[i];
    sourceDallasValid = true;
    cloneStage = CLONE_WRITE_DEST;
    drawDallasTM01Home();
    return;
  }
  if (cloneStage == CLONE_WRITE_DEST && sourceDallasValid) {
    showStatusMsg("WRITING", "Burning TM01 blank", ST77XX_YELLOW);
    setRGB(18, 8, 0);
    uint8_t verifyRom[8];
    bool ok = writeAndVerifyDallas(sourceDallasRom, IBUTTON_TM01, verifyRom);
    showDallasWriteResult(ok, verifyRom);
    cloneStage = CLONE_DONE;
  }
}

// ---------------- Button Event Handler ----------------
void resetCloneState() {
  cloneStage = CLONE_READ_SOURCE;
  sourceDallasValid = false;
}

void handleButtons() {
  bool readPress = buttonPressed(btnRead);
  bool modePress = buttonPressed(btnMode);
  bool backPress = buttonPressed(btnBack);

  if (modePress) {
    if (appMode == MODE_CYFRAL) appMode = MODE_RW15;
    else if (appMode == MODE_RW15) appMode = MODE_RW2000;
    else if (appMode == MODE_RW2000) appMode = MODE_DALLAS_READ;
    else if (appMode == MODE_DALLAS_READ) appMode = MODE_DALLAS_CLONE;
    else if (appMode == MODE_DALLAS_CLONE) appMode = MODE_DALLAS_TM01;
    else if (appMode == MODE_DALLAS_TM01) appMode = MODE_CYFRAL;

    resetCloneState();
    drawHome();
    return;
  }

  if (backPress) {
    resetCloneState();
    drawHome();
    return;
  }

  if (readPress) {
    if (appMode == MODE_CYFRAL) actionReadCyfral();
    else if (appMode == MODE_RW15) actionWriteRW15();
    else if (appMode == MODE_RW2000) actionWriteRW2000();
    else if (appMode == MODE_DALLAS_READ) actionDallasRead();
    else if (appMode == MODE_DALLAS_CLONE) actionDallasClone();
    else if (appMode == MODE_DALLAS_TM01) actionDallasCloneTM01();
  }
}

// ---------------- Setup & Loop ----------------
void setup() {
  Serial.begin(115200);
  Serial.println("\nESP32-S3 ALL-IN-ONE KEY TOOL STARTED");

  pinMode(BTN_READ, INPUT_PULLUP);
  pinMode(BTN_MODE, INPUT_PULLUP);
  pinMode(BTN_BACK, INPUT_PULLUP);

  pinMode(CYFRAL_ADC_GPIO, INPUT);
  pinMode(WRITE_DATA_PIN, INPUT);

  tftSPI.begin();
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(2);
  tft.setTextWrap(false);

  drawHome();
}

void loop() {
  handleButtons();
  delay(1);
}
