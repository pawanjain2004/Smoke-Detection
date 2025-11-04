// ===== Multi-Gas Calibrated Suite: CH4, H2S, CO2(MG811), NH3(MQ-137) =====
// Board: Arduino Nano (ATmega328P)
// LCD:   20x4 I2C (hd44780_I2Cexp)
// Pins:  A0=CH4, A1=H2S, A2=CO2(MG811 AOUT), A7=NH3(MQ-137 AOUT)
// I2C:   A4=SDA, A5=SCL
//
// Libraries: install "hd44780 by Bill Perry" (Library Manager)

#include <Wire.h>
#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>
#include <math.h>

// -------------------- LCD --------------------
hd44780_I2Cexp lcd;                 // auto-detect I2C address & mapping
const int LCD_COLS = 20;
const int LCD_ROWS = 4;

// -------------------- Pins -------------------
const int PIN_CH4 = A0;   // CH4 (Fermion) analog out
const int PIN_H2S = A1;   // H2S (Fermion) analog out
const int PIN_CO2 = A2;   // MG811 AOUT (CO2)
const int PIN_NH3 = A7;   // MQ-137 AOUT (NH3)  (A6/A7 are input-only)

// ------------------ ADC / Timing -------------
const float VREF = 5.0;           // Nano default analog reference
const int   ADC_MAX = 1023;
const int   SAMPLE_COUNT = 10;    // per-reading moving average
const unsigned long CAL_TIME_MS = 15000;   // total 15 s
const unsigned long CAL_AIR_MS  = 12000;   // 0–12 s ambient; 12–15 s blow

// ------------- CH4 & H2S (relative ppm) -------------
// ppm ≈ max(0, (V - baseline)) * SENS_PPM_PER_V  (tune constants below)
float CH4_SENS_PPM_PER_V = 4000.0;   // adjust to match your CH4 board
float H2S_SENS_PPM_PER_V = 1500.0;   // adjust to match your H2S board
float baseV_CH4 = 0.0, baseV_H2S = 0.0;

// ------------------ MG811 (CO2) ----------------------
// Two-point Nernst-style fit: ln(ppm) = a + b * Vout  (Vout from module)
// Anchors:
const float CO2_PPM_AMBIENT = 420.0f;    // assumed ambient
const float CO2_PPM_HIGH    = 40000.0f;  // exhaled air ~ 4% CO2
float co2_a = 0.0f, co2_b = -1.0f;       // computed at calibration
float co2V_ambient = 0.0f, co2V_high = 0.0f;

// ------------------ MQ-137 (NH3) ---------------------
// Voltage divider model: Vout = Vref * RL/(RL+Rs)  =>  Rs = RL*(Vref - Vout)/Vout
// Set RL to your module's load resistor:
const float RL_NH3 = 10000.0;  // 10k typical for MQ boards (adjust if needed)
// Rs/R0 curve: ppm = A * (Rs/R0)^B  (approximate defaults; tune with your datasheet)
float A_NH3 = 450.0f;          // curve constant
float B_NH3 = -1.5f;           // curve exponent
float R0_NH3 = 1.0f;           // learned at calibration

// ------------------ Alerts (optional) ----------------
const int CH4_ALERT_PPM = 1000;
const int H2S_ALERT_PPM = 10;
const int CO2_ALERT_PPM = 1500;
const int NH3_ALERT_PPM = 25;

// ------------------ Helpers --------------------------
float readAvgVoltage(int pin, int n) {
  long sum = 0;
  for (int i = 0; i < n; i++) { sum += analogRead(pin); delay(3); }
  return ( (sum / (float)n) / ADC_MAX ) * VREF;
}

float computeRs(float Vout, float RL) {
  if (Vout < 0.01f) Vout = 0.01f;
  if (Vout > VREF - 0.01f) Vout = VREF - 0.01f;
  return RL * (VREF - Vout) / Vout;
}

float ppmFromRsR0(float Rs, float R0, float A, float B) {
  if (R0 <= 0) return 0;
  float ratio = Rs / R0;
  if (ratio < 0.01f) ratio = 0.01f;
  return A * powf(ratio, B);
}

void printLineCleared(int row, const String& s) {
  lcd.setCursor(0, row);
  lcd.print(s);
  for (int i = s.length(); i < LCD_COLS; i++) lcd.print(' ');
}

void setup() {
  pinMode(PIN_CH4, INPUT);
  pinMode(PIN_H2S, INPUT);
  pinMode(PIN_CO2, INPUT);
  pinMode(PIN_NH3, INPUT);

  Wire.begin();
  lcd.begin(LCD_COLS, LCD_ROWS);
  lcd.backlight();
  Serial.begin(9600);
  delay(200);

  // ----- Calibration guidance -----
  lcd.clear();
  printLineCleared(0, "Cal: 0-12s ambient");
  printLineCleared(1, "12-15s: BLOW on CO2");
  printLineCleared(2, "Keep board still");
  printLineCleared(3, "...calibrating...");

  unsigned long t0 = millis();
  float accCH4=0, accH2S=0; int nAir=0;
  float accCO2=0; int nCO2=0;
  float co2Vmin= 99.0f, co2Vmax=-99.0f;
  float accRsNH3=0; int nNH3=0;

  while (millis() - t0 < CAL_TIME_MS) {
    float vCH4 = readAvgVoltage(PIN_CH4,5);
    float vH2S = readAvgVoltage(PIN_H2S,5);
    float vCO2 = readAvgVoltage(PIN_CO2,5);
    float vNH3 = readAvgVoltage(PIN_NH3,5);

    if (millis() - t0 <= CAL_AIR_MS) {
      // ambient period
      accCH4 += vCH4; accH2S += vH2S; nAir++;
      accCO2 += vCO2; nCO2++;
      accRsNH3 += computeRs(vNH3, RL_NH3); nNH3++;

      // countdown
      int secs = (CAL_AIR_MS - (millis()-t0)) / 1000;
      lcd.setCursor(0,3); lcd.print("Ambient secs: ");
      lcd.print(secs < 0 ? 0 : secs); lcd.print("  ");
    } else {
      // blow period: capture extremes (auto-detect polarity)
      if (vCO2 < co2Vmin) co2Vmin = vCO2;
      if (vCO2 > co2Vmax) co2Vmax = vCO2;
      int secs = (CAL_TIME_MS - (millis()-t0)) / 1000;
      lcd.setCursor(0,3); lcd.print("BLOW secs: ");
      lcd.print(secs < 0 ? 0 : secs); lcd.print("   ");
    }

    // spinner
    const char spin[4] = {'|','/','-','\\'};
    lcd.setCursor(LCD_COLS-1, 0); lcd.print(spin[(millis()/200)%4]);
  }

  // ---- Baselines for CH4 & H2S ----
  baseV_CH4 = (nAir>0)? (accCH4/nAir) : readAvgVoltage(PIN_CH4,10);
  baseV_H2S = (nAir>0)? (accH2S/nAir) : readAvgVoltage(PIN_H2S,10);

  // ---- NH3 R0 from clean air (~1 ppm target) ----
  float avgRsNH3 = (nNH3>0)? (accRsNH3/nNH3) : computeRs(readAvgVoltage(PIN_NH3,10), RL_NH3);
  // Solve R0 so ppm(clean air) ~= 1 ppm  =>  1 = A*(Rs/R0)^B  =>  R0 = Rs / (1/A)^(1/B)
  R0_NH3 = avgRsNH3 / powf(1.0f/A_NH3, 1.0f/B_NH3);

  // ---- CO2 two-point fit ----
  co2V_ambient = (nCO2>0)? (accCO2/nCO2) : readAvgVoltage(PIN_CO2,10);
  float dMin = fabs(co2Vmin - co2V_ambient);
  float dMax = fabs(co2Vmax - co2V_ambient);
  co2V_high = (dMax > dMin) ? co2Vmax : co2Vmin;
  if (fabs(co2V_high - co2V_ambient) < 0.03f) {
    // fallback if you didn't blow or swing was tiny
    co2V_high = co2V_ambient + 0.25f;
  }

  // Fit ln(ppm) = a + b*V using (V0,P0=ambient) and (V1,P1=high)
  float lnP0 = log(CO2_PPM_AMBIENT);
  float lnP1 = log(CO2_PPM_HIGH);
  co2_b = (lnP1 - lnP0) / (co2V_high - co2V_ambient + 1e-6f);
  co2_a = lnP0 - co2_b * co2V_ambient;

  // Bias adjust so current ambient prints ~420 ppm
  float ppm_now = expf(co2_a + co2_b * co2V_ambient);
  if (ppm_now > 1.0f) co2_a = co2_a + log(CO2_PPM_AMBIENT / ppm_now);

  // Snapshot
  lcd.clear();
  printLineCleared(0, "Calibration done");
  printLineCleared(1, "CH4 BL: " + String(baseV_CH4,2) + "V");
  printLineCleared(2, "H2S BL: " + String(baseV_H2S,2) + "V");
  printLineCleared(3, "CO2 V0:" + String(co2V_ambient,2) + " V1:" + String(co2V_high,2));
  delay(1200);
  lcd.clear();

  // Serial summary
  Serial.println(F("=== Calibration complete ==="));
  Serial.print(F("CH4 baseline V: ")); Serial.println(baseV_CH4,3);
  Serial.print(F("H2S baseline V: ")); Serial.println(baseV_H2S,3);
  Serial.print(F("CO2 V0(amb): "));    Serial.println(co2V_ambient,3);
  Serial.print(F("CO2 V1(high): "));   Serial.println(co2V_high,3);
  Serial.print(F("CO2 model lnP=a+b*V: a=")); Serial.print(co2_a,6);
  Serial.print(F(" b=")); Serial.println(co2_b,6);
  Serial.print(F("NH3 R0 (Ohm): "));   Serial.println(R0_NH3,1);
  Serial.println();
}

void loop() {
  // --------- Read all sensors ----------
  float vCH4 = readAvgVoltage(PIN_CH4, SAMPLE_COUNT);
  float vH2S = readAvgVoltage(PIN_H2S, SAMPLE_COUNT);
  float vCO2 = readAvgVoltage(PIN_CO2, SAMPLE_COUNT);
  float vNH3 = readAvgVoltage(PIN_NH3, SAMPLE_COUNT);

  // CH4 & H2S relative ppm
  int ch4_ppm = (int)max(0.0f, (vCH4 - baseV_CH4) * CH4_SENS_PPM_PER_V);
  int h2s_ppm = (int)max(0.0f, (vH2S - baseV_H2S) * H2S_SENS_PPM_PER_V);

  // CO2 ppm from fitted ln(ppm)=a+b*V  (auto-polarity)
  int co2_ppm = (int)expf(co2_a + co2_b * vCO2);
  if (co2_ppm < 0) co2_ppm = 0;

  // MQ-137 NH3 ppm via Rs/R0 model
  float RsNH3 = computeRs(vNH3, RL_NH3);
  int nh3_ppm = (int)max(0.0f, ppmFromRsR0(RsNH3, R0_NH3, A_NH3, B_NH3));

  // --------- LCD (labeled lines) ----------
  lcd.setCursor(0,0); lcd.print("CH4 - "); lcd.print(ch4_ppm); lcd.print(" ppm     ");
  lcd.setCursor(0,1); lcd.print("H2S - "); lcd.print(h2s_ppm); lcd.print(" ppm     ");
  lcd.setCursor(0,2); lcd.print("CO2 - "); lcd.print(co2_ppm); lcd.print(" ppm     ");
  lcd.setCursor(0,3); lcd.print("NH3 - "); lcd.print(nh3_ppm); lcd.print(" ppm     ");

  // --------- Serial (labeled) ----------
  Serial.print("CH4 - "); Serial.print(ch4_ppm); Serial.println(" ppm");
  Serial.print("H2S - "); Serial.print(h2s_ppm); Serial.println(" ppm");
  Serial.print("CO2 - "); Serial.print(co2_ppm); Serial.println(" ppm");
  Serial.print("NH3 - "); Serial.print(nh3_ppm); Serial.println(" ppm");
  Serial.println();

  delay(1000);
}
