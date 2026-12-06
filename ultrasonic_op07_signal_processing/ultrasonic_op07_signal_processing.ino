/*
 * ============================================================================
 * BAI TAP LON: CAM BIEN VA XU LY TIN HIEU (ME4511E)
 * He thong do khoang cach sieu am HC-SR04 + Bo loc thong thap RC (C1=100uF)
 * + Khuech dai chinh xac OP07CP (G = 1.95, nguon don 5V) + Arduino Uno R3
 * ============================================================================
 * Linh kien: 4x 10k (R1, Rin, R3, R4), 2x 100k (R5, Rf),
 *            1x 100uF (C1 - thay R2 lam LPF), 1x 10uF (C2 - loc nguon HC-SR04)
 *
 * Dau noi chan Arduino Uno R3:
 *   5V  --> Thanh +5V breadboard (OP07CP Pin 7, HC-SR04 VCC, R1, R3, C2+)
 *   GND --> Thanh GND breadboard (OP07CP Pin 4, HC-SR04 GND, C1-, R4, C2-)
 *   D9  --> TRIG (HC-SR04)
 *   D10 --> ECHO (HC-SR04)  [Do truc tiep ToF chinh xac cao ~0.2-0.3 cm]
 *   A0  --> Pin 6 OP07CP    [Dien ap DC muot sau LPF + OP07CP: 2.50 - 2.97 V]
 *
 * Lenh Serial Monitor (115200 baud):
 *   'r' : Bang so lieu chi tiet (mac dinh)
 *   'p' : Dinh dang Serial Plotter (Raw, Median, Filt, EMA)
 *   'c' : Do 30 mau hieu chuan (tinh TB, do lech chuan s, 95% CI, V_out TB)
 * ============================================================================
 */

#include <Arduino.h>

// ---------------------- 1. KHAI BAO CHAN & THONG SO ------------------------
const uint8_t PIN_TRIG    = 9;
const uint8_t PIN_ECHO    = 10;
const uint8_t PIN_ADC_OUT = A0;

const float TEMP_C          = 20.0f;                                // Nhiet do (do C)
const float SOUND_CM_US     = (331.4f + 0.6f * TEMP_C) * 0.0001f;   // 0.03434 cm/us
const unsigned long T_PERIOD_US = 60000UL; // Chu ky co dinh Ts = 60.0 ms (chuan cho LPF!)
const unsigned long TIMEOUT_US  = 25000UL; // Gioi han ~428 cm

// He so hieu chuan tuyen tinh: d_cal = (d_filt - CAL_B) / CAL_A
// Mac dinh chua bu (CAL_A = 1, CAL_B = 0). Cap nhat sau khi hoi quy 9 moc do!
const float CAL_A = 1.0000f;
const float CAL_B = 0.0000f;

// ---------------------- 2. BO LOC SO TOI THIEU SAI SO ----------------------
// Tang 1: Trung vi 5 mau (Median-5) - triet hoan toan gai nhieu dot bien (vd 200 cm)
const uint8_t MED_N = 5;
float   medBuf[MED_N];
uint8_t medIdx = 0, medCnt = 0;

// Tang 2: Trung binh truot 5 mau (MA-5) & Loc thong thap bac 1 (EMA, tau ~ 0.18 s)
const uint8_t MA_N = 5;
float   maBuf[MA_N];
uint8_t maIdx = 0, maCnt = 0;
float   maSum = 0.0f;

const float EMA_ALPHA = 0.25f;
float emaVal = 0.0f;
bool  emaInit = false;

bool plotMode = false;

// ---------------------- 3. CAC HAM XU LY TIN HIEU GON ----------------------
void resetFilters() {
  medIdx = medCnt = maIdx = maCnt = 0;
  maSum = 0.0f;
  emaInit = false;
}

float filterMedian5(float x) {
  medBuf[medIdx] = x;
  medIdx = (medIdx + 1) % MED_N;
  if (medCnt < MED_N) medCnt++;

  float tmp[MED_N];
  for (uint8_t i = 0; i < medCnt; i++) tmp[i] = medBuf[i];
  for (uint8_t i = 1; i < medCnt; i++) {
    float k = tmp[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && tmp[j] > k) { tmp[j + 1] = tmp[j]; j--; }
    tmp[j + 1] = k;
  }
  return tmp[medCnt / 2];
}

float filterMA5(float x) {
  if (maCnt < MA_N) { maBuf[maIdx] = x; maSum += x; maCnt++; }
  else { maSum -= maBuf[maIdx]; maBuf[maIdx] = x; maSum += x; }
  maIdx = (maIdx + 1) % MA_N;
  return maSum / (float)maCnt;
}

float filterEMA(float x) {
  emaVal = emaInit ? ((1.0f - EMA_ALPHA) * emaVal + EMA_ALPHA * x) : x;
  emaInit = true;
  return emaVal;
}

// Doc dien ap DC muot ngo ra OP07CP (trung binh 16 mau ADC giam nhieu luong tu)
float readOpampVolt() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 16; i++) sum += analogRead(PIN_ADC_OUT);
  return (sum / 16.0f) * (5.00f / 1024.0f);
}

// Phat 1 xung sieu am va do ToF chinh xac (us) tren chan D10
unsigned long measureEchoUs() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  return pulseIn(PIN_ECHO, HIGH, TIMEOUT_US);
}

// Che do 'c': do 30 mau tinh trung binh, do lech chuan s, 95% CI & V_out TB
void runCalibration() {
  const uint8_t N = 30;
  float vals[N], sumD = 0.0f, sumV = 0.0f;
  uint8_t ok = 0;

  Serial.println(F("\n--- DO 30 MAU HIEU CHUAN (giu yen vat can)... ---"));
  for (uint8_t i = 0; i < N; i++) {
    unsigned long t0 = micros();
    unsigned long dt = measureEchoUs();
    float vOut = readOpampVolt();
    if (dt >= 115UL && dt <= 20400UL) { // 2 cm .. 350 cm
      float d = (dt * SOUND_CM_US) * 0.5f;
      vals[ok++] = d;
      sumD += d;
      sumV += vOut;
    }
    while (micros() - t0 < T_PERIOD_US); // Giu dung Ts = 60 ms cho mach LPF
  }

  if (ok < 2) {
    Serial.println(F("[LOI] Khong thu duoc du mau! Kiem tra vat can & day D9/D10.\n"));
    return;
  }
  float meanD = sumD / ok, meanV = sumV / ok, sumSq = 0.0f;
  for (uint8_t i = 0; i < ok; i++) { float e = vals[i] - meanD; sumSq += e * e; }
  float stdS = sqrt(sumSq / (ok - 1));

  Serial.print(F("So mau hop le n      = ")); Serial.println(ok);
  Serial.print(F("Khoang cach TB d_bar = ")); Serial.print(meanD, 2); Serial.println(F(" cm"));
  Serial.print(F("Do lech chuan mau s  = ")); Serial.print(stdS, 3);  Serial.println(F(" cm"));
  Serial.print(F("Khoang tin cay 95%   = ")); Serial.print(meanD, 2);
  Serial.print(F(" +/- ")); Serial.print(2.0f * stdS, 3); Serial.println(F(" cm"));
  Serial.print(F("Dien ap OP07CP V_out = ")); Serial.print(meanV, 3);
  Serial.print(F(" V  (Ly thuyet: ")); Serial.print(2.500f + 0.004738f * meanD, 3);
  Serial.println(F(" V)\n"));
}

// ---------------------- 4. SETUP & LOOP CHINH ------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);
  resetFilters();

  Serial.println(F("\n=== HC-SR04 + BO LOC THONG THAP RC (100uF) + OP07CP (G=1.95) ==="));
  Serial.println(F("Lenh: 'r'=Bang | 'p'=Serial Plotter | 'c'=Do 30 mau hieu chuan"));
  Serial.println(F("dt(us)\tVout(V)\td_raw\td_Med5\td_MA5\td_EMA\td_cal(cm)"));
}

void loop() {
  unsigned long tStart = micros();

  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if      (cmd == 'r' || cmd == 'R') { plotMode = false; Serial.println(F("dt(us)\tVout(V)\td_raw\td_Med5\td_MA5\td_EMA\td_cal(cm)")); }
    else if (cmd == 'p' || cmd == 'P') { plotMode = true; }
    else if (cmd == 'c' || cmd == 'C') { runCalibration(); }
  }

  unsigned long dt = measureEchoUs();
  float vOut = readOpampVolt();

  if (dt >= 115UL && dt <= 20400UL) { // Hop le trong khoang 2 .. 350 cm
    float dRaw = (dt * SOUND_CM_US) * 0.5f;
    float dMed = filterMedian5(dRaw);
    float dMA  = filterMA5(dMed);
    float dEMA = filterEMA(dMed);
    float dCal = (dMA - CAL_B) / CAL_A;

    if (plotMode) {
      Serial.print(F("Raw:"));  Serial.print(dRaw, 2);
      Serial.print(F(",Med5:")); Serial.print(dMed, 2);
      Serial.print(F(",MA5:"));  Serial.print(dMA, 2);
      Serial.print(F(",EMA:"));  Serial.println(dEMA, 2);
    } else {
      Serial.print(dt);      Serial.print('\t');
      Serial.print(vOut, 3); Serial.print('\t');
      Serial.print(dRaw, 2); Serial.print('\t');
      Serial.print(dMed, 2); Serial.print('\t');
      Serial.print(dMA, 2);  Serial.print('\t');
      Serial.print(dEMA, 2); Serial.print('\t');
      Serial.println(dCal, 2);
    }
  } else if (!plotMode) {
    Serial.print(F("TIMEOUT\t")); Serial.print(vOut, 3);
    Serial.println(F("\t---\t---\t---\t---\t(Vat can ngoai tam do)"));
  }

  // Giu chu ky kich chinh xac Ts = 60.0 ms de mach loc thong thap RC cho Vout on dinh
  while (micros() - tStart < T_PERIOD_US);
}
