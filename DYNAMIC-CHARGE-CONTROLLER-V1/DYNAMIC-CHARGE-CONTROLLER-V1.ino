/*
 * CT-CAN-CONVERTER-V2
 * Reads 3x CR3110-3000 current transformers and broadcasts RMS current
 * readings over CAN bus at 500kbps, every 100ms.
 *
 * Target MCU:  ATMEGA4808 (MegaCoreX)
 * CAN Ctrl:    MCP2515 (8MHz crystal) via SPI0 alt pins (PORTC)
 * Transceiver: TJA1050
 *
 * Library dependency:
 *   coryjfowler/MCP_CAN_lib  (install via Library Manager: "mcp_can")
 *
 * Pinout:
 *   PC0 = MOSI      PC1 = MISO      PC2 = SCK       PC3 = CS   (SPI0 alt)
 *   PA0 = UART TX   PA1 = UART RX   (USART0 default, drives TX/RX LEDs via J4)
 *   PD0 = CT1       PD6 = CT2       PD3 = CT3       (ADC inputs)
 */

#include <SPI.h>
#include <mcp_can.h>

// ============================================================
// USER CONFIGURATION
// ============================================================

// SPI / CAN
#define CAN_CS_PIN       PIN_PC3    // MCP2515 Chip Select
#define CAN_BROADCAST_ID 0x200      // Standard 11-bit broadcast ID
#define CAN_SPEED        CAN_500KBPS
#define MCP_CLOCK        MCP_8MHZ

// CT analog inputs
#define CT1_ADC_PIN      PIN_PD0
#define CT2_ADC_PIN      PIN_PD6
#define CT3_ADC_PIN      PIN_PD3

// Serial debug
#define SERIAL_BAUD      115200
#define DEBUG_PRINT      1          // Set to 0 to disable Serial prints

// Timing
#define TRANSMIT_INTERVAL_MS  100
#define MAINS_FREQ_HZ         50
#define SAMPLE_WINDOW_CYCLES  5      // 5 cycles @ 50Hz = 100ms
#define SAMPLES_PER_CYCLE     40

// CT / burden / scaling (raw physics)
#define CT_TURNS_RATIO        3000.0f
#define BURDEN_OHMS           22.0f
#define ADC_VREF_V            5.0f
#define ADC_RESOLUTION        1024.0f
#define CURRENT_SCALE_0P01A   100.0f   // Transmit in 0.01A units (10mA res)

// ---- Calibration ----
// Single gain applied to all 3 channels.
// Derived from clamp meter reading 7.5A vs measured avg 7.01A across CTs.
// Tune if needed: NEW_GAIN = CURRENT_GAIN * (actual_clamp_A / reported_A)
#define CURRENT_GAIN          1.319f

// ---- Noise floor (measured at zero current, in Amps) ----
// Subtracted in quadrature: true = sqrt(measured^2 - floor^2)
#define CT1_NOISE_FLOOR_A     0.0f
#define CT2_NOISE_FLOOR_A     0.0f
#define CT3_NOISE_FLOOR_A     0.0f

// ---- Deadband ----
// Any reading below this threshold is forced to zero.
#define CURRENT_DEADBAND_A    0.5f

// Safety / sanity limits
#define MAX_VALID_CURRENT_A   150.0f
#define MIN_VALID_SAMPLES     100

// ============================================================
// GLOBALS
// ============================================================

MCP_CAN CAN(CAN_CS_PIN);

struct CtChannel {
  uint8_t  adcPin;
  float    noiseFloorA;
  float    currentA;
  bool     valid;
};

CtChannel cts[3] = {
  { CT1_ADC_PIN, CT1_NOISE_FLOOR_A, 0.0f, false },
  { CT2_ADC_PIN, CT2_NOISE_FLOOR_A, 0.0f, false },
  { CT3_ADC_PIN, CT3_NOISE_FLOOR_A, 0.0f, false },
};

uint8_t  txCounter = 0;
uint32_t lastTxMs  = 0;

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(SERIAL_BAUD);   // USART0 on PA0/PA1

#if DEBUG_PRINT
  Serial.println(F("\n[CT-CAN-CONVERTER-V2] Booting..."));
  Serial.print(F("Gain: "));    Serial.println(CURRENT_GAIN, 4);
  Serial.print(F("Deadband: ")); Serial.print(CURRENT_DEADBAND_A, 2); Serial.println(F(" A"));
#endif

  // ADC setup: 10-bit, VDD reference
  analogReference(VDD);
  analogReadResolution(10);

  // SPI on alternate pins (PORTC): swap(1) maps to PC0/PC1/PC2
  SPI.swap(1);
  SPI.begin();

  // CAN init: retry forever
  uint8_t attempt = 0;
  while (CAN.begin(MCP_ANY, CAN_SPEED, MCP_CLOCK) != CAN_OK) {
#if DEBUG_PRINT
    Serial.print(F("CAN init FAILED, retry "));
    Serial.println(++attempt);
#endif
    delay(500);
  }

  CAN.setMode(MCP_NORMAL);

#if DEBUG_PRINT
  Serial.println(F("CAN init OK, 500kbps"));
  Serial.print(F("Broadcast ID: 0x"));
  Serial.println(CAN_BROADCAST_ID, HEX);
#endif
}

// ============================================================
// CT SAMPLING  (true RMS, two-pass, dynamic DC offset removal)
// ============================================================

void sampleAllCTs() {
  const uint16_t totalSamples     = SAMPLE_WINDOW_CYCLES * SAMPLES_PER_CYCLE;
  const uint32_t sampleIntervalUs = (1000000UL / (MAINS_FREQ_HZ * SAMPLES_PER_CYCLE));

  uint32_t sum[3] = {0, 0, 0};
  uint16_t count  = 0;

  static uint16_t rawBuf[3][SAMPLE_WINDOW_CYCLES * SAMPLES_PER_CYCLE];

  uint32_t nextSampleUs = micros();

  for (uint16_t i = 0; i < totalSamples; i++) {
    while ((int32_t)(micros() - nextSampleUs) < 0) { /* spin */ }
    nextSampleUs += sampleIntervalUs;

    rawBuf[0][i] = analogRead(cts[0].adcPin);
    rawBuf[1][i] = analogRead(cts[1].adcPin);
    rawBuf[2][i] = analogRead(cts[2].adcPin);

    sum[0] += rawBuf[0][i];
    sum[1] += rawBuf[1][i];
    sum[2] += rawBuf[2][i];
    count++;
  }

  if (count < MIN_VALID_SAMPLES) {
    for (uint8_t ch = 0; ch < 3; ch++) {
      cts[ch].valid = false;
      cts[ch].currentA = 0.0f;
    }
    return;
  }

  for (uint8_t ch = 0; ch < 3; ch++) {
    const float mean = (float)sum[ch] / (float)count;
    float sqAccum = 0.0f;

    for (uint16_t i = 0; i < count; i++) {
      const float dev = (float)rawBuf[ch][i] - mean;
      sqAccum += dev * dev;
    }

    const float rmsCounts  = sqrtf(sqAccum / (float)count);
    const float rmsVolts   = rmsCounts * (ADC_VREF_V / ADC_RESOLUTION);
    const float secondaryA = rmsVolts / BURDEN_OHMS;
    float       primaryA   = secondaryA * CT_TURNS_RATIO;

    // 1. Apply calibration gain
    primaryA *= CURRENT_GAIN;

    // 2. Subtract noise floor in quadrature
    //    true = sqrt(measured^2 - floor^2), clamped at 0
    const float floorSq = cts[ch].noiseFloorA * cts[ch].noiseFloorA;
    const float measSq  = primaryA * primaryA;
    if (measSq > floorSq) {
      primaryA = sqrtf(measSq - floorSq);
    } else {
      primaryA = 0.0f;
    }

    // 3. Deadband: force small values to zero
    if (primaryA < CURRENT_DEADBAND_A) {
      primaryA = 0.0f;
    }

    // 4. Sanity check
    if (primaryA > MAX_VALID_CURRENT_A || isnan(primaryA)) {
      cts[ch].valid    = false;
      cts[ch].currentA = 0.0f;
    } else {
      cts[ch].valid    = true;
      cts[ch].currentA = primaryA;
    }
  }
}

// ============================================================
// CAN TRANSMIT
// ============================================================

void broadcastReadings() {
  uint8_t data[8];

  for (uint8_t ch = 0; ch < 3; ch++) {
    uint16_t scaled = 0;
    if (cts[ch].valid) {
      float v = cts[ch].currentA * CURRENT_SCALE_0P01A;
      if (v < 0.0f)      v = 0.0f;
      if (v > 65535.0f)  v = 65535.0f;
      scaled = (uint16_t)(v + 0.5f);
    }
    data[ch * 2]     = (uint8_t)(scaled & 0xFF);
    data[ch * 2 + 1] = (uint8_t)((scaled >> 8) & 0xFF);
  }

  uint8_t status = 0;
  if (cts[0].valid) status |= 0x01;
  if (cts[1].valid) status |= 0x02;
  if (cts[2].valid) status |= 0x04;
  data[6] = status;
  data[7] = txCounter++;

  byte result = CAN.sendMsgBuf(CAN_BROADCAST_ID, 0 /* standard */, 8, data);

#if DEBUG_PRINT
  Serial.print(F("CT1="));
  Serial.print(cts[0].currentA, 2);
  Serial.print(F("A  CT2="));
  Serial.print(cts[1].currentA, 2);
  Serial.print(F("A  CT3="));
  Serial.print(cts[2].currentA, 2);
  Serial.print(F("A  status=0x"));
  Serial.print(status, HEX);
  Serial.print(F("  tx="));
  Serial.print((result == CAN_OK) ? F("OK") : F("FAIL"));
  Serial.print(F("  #"));
  Serial.println(txCounter);
#else
  (void)result;
#endif
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {
  uint32_t now = millis();

  if ((now - lastTxMs) >= TRANSMIT_INTERVAL_MS) {
    lastTxMs = now;
    sampleAllCTs();
    broadcastReadings();
  }
}