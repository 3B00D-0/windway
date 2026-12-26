/*
 * WindWay (Team ECO - Minia University)
 * Arduino Uno Telemetry Logger & Smart Wake Streetlight Controller (v2.1)
 *
 * Final Hardware Architecture (v2.1 - Mini 170-pt Breadboard + Attached +/- Power Rail):
 *   - Red (+) Rail  : 5V ONLY (Arduino 5V -> +4, INA219 VCC -> +5, LM393 VCC -> +2)
 *   - Blue (-) Rail : Common GND for the ENTIRE circuit (zero GND bridges needed!)
 *   R385 12V DC Motor (pump head removed; + -> 3b, - -> Blue Rail -2)
 *     -> 2200uF 25V Smoothing Capacitor (+ -> 3c, - -> 1c, 1e -> Blue Rail -1; optional 2nd cap on 3a/1a)
 *     -> INA219 High-Side Sensor (5f-8f; VIN+ <- 3d, VIN- -> 10f)
 *     -> [Test Mode: Blue 100 Ohm 1W Load (10i -> Blue Rail -10)]
 *        OR [Charge Mode: Red 4R7 USB Step-Up (IN+ <- 10g, IN- <- Blue Rail -9) -> USB Cable -> HW-357]
 *     -> Single 18650 Li-ion 3.7V 1500mAh Cell (BAT+/+ -> 17b/17c, BAT-/- -> Blue Rail -16/-17; OUT+/OUT- empty)
 *
 * Pin Connections (Arduino Uno R3):
 *   - D2      : LM393 IR Speed Sensor (DO) [Hardware Interrupt INT0] (VCC -> +2, GND -> -3)
 *   - D8      : Wake Demo Streetlight LED (D8 -> 12j, 100 Ohm 12h-14h, LED +14g/-15g, 15j -> -15)
 *   - A0      : Battery Voltage Sense (17e -> 10k Ohm -> 17f, 17j -> A0)
 *   - A4 (SDA): INA219 SDA (8j)
 *   - A5 (SCL): INA219 SCL (7j)
 *   - 5V / GND: Arduino 5V -> Red Rail (+4), Arduino GND -> Blue Rail (-4)
 *
 * Required Library (Install via Arduino IDE Library Manager):
 *   - Adafruit INA219 (by Adafruit)
 */

#include <Wire.h>
#include <Adafruit_INA219.h>

// ===================== USER CONFIGURATION =====================
// Hardware Pins
const uint8_t PIN_RPM_SENSOR  = 2;    // LM393 DO (must be D2 or D3 for hardware interrupt)
const uint8_t PIN_WAKE_LED    = 8;    // Demo streetlight LED (+ 100 Ohm resistor)
const uint8_t PIN_BATT_ADC    = A0;   // BAT+ via 10k Ohm protection resistor
const uint8_t PIN_TURBINE_ADC = A1;   // Fallback turbine sense: midpoint of 2x 100 Ohm divider (safe up to 10V!)

// Fallback A1 Sensor Calibration (used automatically if INA219 is not connected)
// Wiring: Motor+(Col 27) -> [100 Ohm] -> Midpoint(to A1) -> [100 Ohm] -> Blue Rail (-GND)
const float   A1_LOAD_OHMS     = 200.0; // Total load resistance (100 + 100 = 200 Ohm)
const float   A1_DIVIDER_RATIO = 2.0;   // Midpoint sees half the turbine voltage (2:1 divider, safe up to 10V)

// Encoder & Wake Threshold
const uint8_t ENCODER_SLOTS  = 12;   // 12-slot printed optical encoder disc (matches CAD & LM393 setup)
const float   WAKE_RPM_ON    = 40.0; // Streetlight turns ON at >= 40 RPM

// Power & Efficiency Constants
const float   BOOST_EFFICIENCY = 0.85; // 85% efficiency (~15% Step-Up converter loss)

// Battery State-of-Charge (SoC) Linear Mapping (Single 18650 Li-ion cell)
const float   BATT_V_EMPTY   = 3.30; // ~0%
const float   BATT_V_FULL    = 4.20; // ~100%
const float   BATT_V_MIN_DET = 1.00; // Below this voltage, assume battery is disconnected
const float   BATT_CAL_GAIN  = 1.000; // Fine-tune against a multimeter if needed (e.g., 1.015)

// Timing & Filtering
const unsigned long LOG_INTERVAL_MS   = 100;  // 10 Hz (10 updates/sec — fast, smooth, 100% safe for Uno)
const unsigned long ISR_DEBOUNCE_US   = 2000; // 2 ms debounce (supports up to 30,000 pulses/min)
const uint8_t       ADC_SAMPLES       = 8;    // Fast oversampling count (8 samples ~= 1.6 ms)
const uint8_t       RPM_WINDOW_BINS   = 10;   // 10 x 100ms = 1.0s sliding window for smooth RPM
const float         A1_ZERO_CUTOFF_V  = 0.08; // Suppress tiny ~0.045V breadboard rest offset to clean 0.000V
// ==============================================================

Adafruit_INA219 ina219;
bool ina219Ready = false;

// Interrupt-shared variables
volatile unsigned long pulseCount   = 0;
volatile unsigned long lastPulseUs  = 0;

unsigned long lastLogMs = 0;
unsigned long loopTick  = 0;
float cachedVcc         = 5.0;

// Sliding 1-second ring buffer for smooth RPM at 10 Hz
unsigned long rpmPulseBins[RPM_WINDOW_BINS] = {0};
unsigned long rpmDtBins[RPM_WINDOW_BINS]    = {0};
uint8_t       rpmBinIdx   = 0;
uint8_t       rpmBinsUsed = 0;

// Hardware Interrupt Service Routine for LM393 Speed Sensor
void onOpticalPulse() {
  unsigned long nowUs = micros();
  if (nowUs - lastPulseUs >= ISR_DEBOUNCE_US) {
    pulseCount++;
    lastPulseUs = nowUs;
  }
}

// Measure actual Arduino Uno Vcc (in Volts) using internal 1.1V bandgap reference.
// This prevents A0 battery voltage errors when laptop USB power is 4.7V-4.9V instead of 5.00V.
float readActualVcc() {
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  // Select AVcc as reference and internal 1.1V bandgap as MUX input (ATmega328P)
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(2); // Wait for internal bandgap Vref to settle
  // Dummy conversion (AVR datasheet best practice after switching to 1.1V bandgap)
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  // Actual conversion
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  uint16_t result = ADC;
  // Restore default ADC channel (A0 with AVcc ref) via a dummy analogRead
  analogRead(PIN_BATT_ADC);
  delayMicroseconds(200);
  if (result == 0) return 5.0;
  // Datasheet exact: Vcc = (1.1V * 1024) / ADC = 1126.4 / ADC
  return 1126.4 / (float)result;
#else
  return 5.0;
#endif
}

// Read averaged voltage on any analog pin (with dummy read to avoid mux crosstalk)
float readAnalogVoltage(uint8_t pin, float vcc) {
  analogRead(pin); // Dummy read after switching ADC channel
  delayMicroseconds(100);
  long sum = 0;
  for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(pin);
    delayMicroseconds(100);
  }
  float avgRaw = (float)sum / (float)ADC_SAMPLES;
  return (avgRaw / 1024.0) * vcc;
}

// Read averaged battery voltage on A0
float readBatteryVoltage(float vcc) {
  return readAnalogVoltage(PIN_BATT_ADC, vcc) * BATT_CAL_GAIN;
}

// Convert battery voltage (3.30V - 4.20V) to 0% - 100%
int voltageToPercent(float battV) {
  if (battV < BATT_V_MIN_DET) return -1; // Battery not connected
  float pct = ((battV - BATT_V_EMPTY) / (BATT_V_FULL - BATT_V_EMPTY)) * 100.0;
  if (pct < 0.0)   pct = 0.0;
  if (pct > 100.0) pct = 100.0;
  return (int)(pct + 0.5);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }

  pinMode(PIN_WAKE_LED, OUTPUT);
  digitalWrite(PIN_WAKE_LED, LOW);

  // LM393 modules have a push-pull or open-collector comparator output; INPUT_PULLUP is safe for both
  pinMode(PIN_RPM_SENSOR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_RPM_SENSOR), onOpticalPulse, FALLING);

  Serial.println(F("# ====================================================="));
  Serial.println(F("# WindWay v2.1 Telemetry Logger (Team ECO - Minia Univ)"));
  Serial.println(F("# Generator: R385 DC | Buffer: 2200uF | Mini-170 + Rail"));
  Serial.println(F("# Charger: Red 4R7 USB -> HW-357 (1x 18650 Cell)"));
  Serial.println(F("# ====================================================="));

  if (ina219.begin()) {
    // High-resolution mode for low-voltage, low-current wind prototype (up to 16V, 400mA)
    ina219.setCalibration_16V_400mA();
    ina219Ready = true;
    Serial.println(F("# INA219: OK (Calibration: 16V / 400mA high-precision)"));
  } else {
    ina219Ready = false;
    Serial.println(F("# INA219 not found -> Switched to Arduino A1 Fallback (2x100 Ohm = 200 Ohm divider, safe to 10V)"));
  }

  // CSV Header (ready for direct copy-paste into Excel / Google Sheets & windway-real.html)
  Serial.println(F("Time_s,RPM,Turbine_V,Turbine_mA,Raw_mW,EstNet_mW,Batt_V,Batt_Pct,WakeLED"));

  cachedVcc = readActualVcc();
  lastLogMs = millis();
}

void loop() {
  unsigned long nowMs = millis();
  unsigned long dtMs  = nowMs - lastLogMs;

  if (dtMs >= LOG_INTERVAL_MS) {
    lastLogMs = nowMs;
    loopTick++;

    // 1. Atomically snapshot and reset optical pulse counter
    noInterrupts();
    unsigned long pulses = pulseCount;
    pulseCount = 0;
    interrupts();

    // Update 1-second sliding window so RPM stays smooth even at 10 Hz updates
    rpmPulseBins[rpmBinIdx] = pulses;
    rpmDtBins[rpmBinIdx]    = dtMs;
    rpmBinIdx = (rpmBinIdx + 1) % RPM_WINDOW_BINS;
    if (rpmBinsUsed < RPM_WINDOW_BINS) rpmBinsUsed++;

    unsigned long winPulses = 0;
    unsigned long winDtMs   = 0;
    for (uint8_t i = 0; i < rpmBinsUsed; i++) {
      winPulses += rpmPulseBins[i];
      winDtMs   += rpmDtBins[i];
    }

    float revolutions = (float)winPulses / (float)ENCODER_SLOTS;
    float rpm = (winDtMs > 0) ? ((revolutions * 60000.0) / (float)winDtMs) : 0.0;

    // 2. Wake Streetlight Control (Demo LED on D8)
    bool wakeOn = (rpm >= WAKE_RPM_ON);
    digitalWrite(PIN_WAKE_LED, wakeOn ? HIGH : LOW);

    // 3. Re-measure actual Arduino Vcc once per second (saves ~2.5ms per 100ms tick)
    if (loopTick % 10 == 0) {
      cachedVcc = readActualVcc();
    }
    float vcc = cachedVcc;

    // 4. Read Turbine Electrical Output (INA219 if connected, otherwise Arduino A1 2x100 Ohm divider)
    float turbineV   = 0.0;
    float turbine_mA = 0.0;
    float raw_mW     = 0.0;
    float estNet_mW  = 0.0;

    if (ina219Ready) {
      float busV     = ina219.getBusVoltage_V();
      float shunt_mV = ina219.getShuntVoltage_mV();
      turbineV       = busV + (shunt_mV / 1000.0); // True pre-shunt voltage
      turbine_mA     = ina219.getCurrent_mA();

      // Zero out tiny rest noise, but keep real negative current (<-0.5 mA) visible
      // so reversed INA219 VIN+/VIN- wiring is immediately obvious during testing
      if (turbineV < 0.02) turbineV = 0.0;
      if (turbine_mA > -0.5 && turbine_mA < 0.08) turbine_mA = 0.0;

      // Compute raw power from V * I (more consistent at very low currents than internal register)
      raw_mW    = turbineV * (turbine_mA > 0.0 ? turbine_mA : 0.0);
      estNet_mW = raw_mW * BOOST_EFFICIENCY; // Transparently subtract ~15% boost loss
    } else {
      // Fallback: Read midpoint of 2x 100 Ohm voltage divider on A1 & compute I = V / R (Ohm's Law)
      float vMid = readAnalogVoltage(PIN_TURBINE_ADC, vcc);
      turbineV   = vMid * A1_DIVIDER_RATIO;
      if (turbineV < A1_ZERO_CUTOFF_V) turbineV = 0.0; // Clean zero at rest
      turbine_mA = (turbineV / A1_LOAD_OHMS) * 1000.0;
      raw_mW     = turbineV * turbine_mA;
      estNet_mW  = raw_mW * BOOST_EFFICIENCY;
    }

    // 5. Read 18650 Battery Voltage & Percentage on A0 (with dynamic Vcc compensation)
    float battV = readBatteryVoltage(vcc);
    int   battPct = voltageToPercent(battV);

    // 6. Output CSV Row (exact 9 columns for windway-real.html & Excel)
    Serial.print(nowMs / 1000.0, 1);
    Serial.print(',');
    Serial.print(rpm, 1);
    Serial.print(',');
    Serial.print(turbineV, 3);
    Serial.print(',');
    Serial.print(turbine_mA, 2);
    Serial.print(',');
    Serial.print(raw_mW, 2);
    Serial.print(',');
    Serial.print(estNet_mW, 2);
    Serial.print(',');
    Serial.print(battV, 2);
    Serial.print(',');
    if (battPct < 0) {
      Serial.print(F("NO_BAT"));
    } else {
      Serial.print(battPct);
    }
    Serial.print(',');
    Serial.println(wakeOn ? F("ON") : F("OFF"));
  }
}
