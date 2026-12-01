#define REMOTEXY_MODE__ESP32CORE_BLE
#include <BLEDevice.h>

#define REMOTEXY_BLUETOOTH_NAME "RemoteXY"

#include <RemoteXY.h>

#pragma pack(push, 1)
uint8_t const PROGMEM RemoteXY_CONF_PROGMEM[] =
  { 255,4,0,0,0,69,0,19,0,0,0,68,114,111,110,101,32,80,73,0,
  31,2,106,200,200,84,1,1,3,0,5,3,4,60,60,136,20,61,61,32,
  2,26,31,2,13,84,44,22,59,3,83,9,0,2,26,31,31,79,78,0,
  79,70,70,0,4,13,71,7,86,23,21,16,49,0,2,26 };

struct {
  int8_t joyDir_x;
  int8_t joyDir_y;
  uint8_t armar;
  int8_t alturaslider;
  uint8_t connect_flag;
} RemoteXY;
#pragma pack(pop)

#include <Wire.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <math.h>

const int PINOS_MOTOR[4] = {1, 2, 3, 4};
#define PINO_SDA   8
#define PINO_SCL   9
#define MPU_ADDR   0x68
#define PINO_RGB   48
#define BRILHO_RGB 30

#define MOTOR_FRENTE_ESQ   1
#define MOTOR_FRENTE_DIR   4
#define MOTOR_TRAS_ESQ     2
#define MOTOR_TRAS_DIR     3

#define FORCA_M1  84.7f
#define FORCA_M2  94.6f
#define FORCA_M3  91.8f
#define FORCA_M4  99.4f

#define LIMITE_M1 100.0f
#define LIMITE_M2 100.0f
#define LIMITE_M3 100.0f
#define LIMITE_M4 100.0f

#define HORARIO_FRENTE_ESQ  false
#define HORARIO_FRENTE_DIR  true
#define HORARIO_TRAS_ESQ    true
#define HORARIO_TRAS_DIR    false

#define TROCA_EIXOS     false
#define INVERTE_ROLL    true
#define INVERTE_PITCH   false
#define INVERTE_YAW     false

#define ACELERADOR_MAX      100.0f
#define CURVA_SLIDER        1.0f
#define VEL_SLIDER          60.0f
#define TEMPO_SUAVE         0.15f
#define COMPENSA_INCLINACAO true
#define SLIDER_ARMAR_MAX    5
#define ACELERADOR_MIN_PID  10.0f
#define ACELERADOR_I_LIGA   30.0f
#define ANGULO_MAX          15.0f
#define GIRO_MAX            90.0f
#define USA_JOYSTICK_GIRO   false
#define TRIM_FRENTE        -0.5f
#define TRIM_DIREITA        0.5f
#define RELAX_SET           40.0f
#define ZONA_MORTA          8
#define ANGULO_QUEDA        60.0f
#define VEL_DESCIDA         8.0f

float KP_ANG      = 6.0f;
float RATE_MAX    = 180.0f;

float KP_RATE_RP  = 0.15f;
float KI_RATE_RP  = 0.30f;
float KD_RATE_RP  = 0.002f;

float KP_RATE_YAW = 0.30f;
float KI_RATE_YAW = 0.20f;
float KP_RUMO     = 3.0f;

#define I_MAX       20.0f
#define MOTOR_MIN_ARMADO  5.0f
#define PID_MAX     50.0f
#define FREQ_D_HZ   40.0f

#define FREQ_LOOP   250
#define PERIODO_US  (1000000 / FREQ_LOOP)
#define ALFA        0.996f
#define ALFA_VOO    1.0f
#define FREQ_ACC_HZ 5.0f
#define TOL_ACC     0.15f
#define ACELERADOR_DECOLA 50.0f
#define PWM_FREQ    20000
#define PWM_BITS    10
const int PWM_MAX = (1 << PWM_BITS) - 1;

const float ACC_LSB  = 4096.0f;
const float GYRO_LSB = 65.5f;

const int IDX_FE = MOTOR_FRENTE_ESQ - 1;
const int IDX_FD = MOTOR_FRENTE_DIR - 1;
const int IDX_TE = MOTOR_TRAS_ESQ - 1;
const int IDX_TD = MOTOR_TRAS_DIR - 1;

float offGx = 0, offGy = 0, offGz = 0;
float trimRollS = 0, trimPitchS = 0;
float rollS = 0, pitchS = 0;

bool  armado = false;
bool  precisaDesligar = true;
bool  descidaSuave = false;
float acelerador = 0;

float iRoll = 0, iPitch = 0, iYaw = 0;
float dRollF = 0, dPitchF = 0;
float rateRollAnt = 0, ratePitchAnt = 0;
bool  saturado = false;
float rumo = 0;
float rollSetAnt = 0, pitchSetAnt = 0;
float ganhoMotor[4] = {1, 1, 1, 1};

Preferences prefs;
double somaC[4] = {0, 0, 0, 0};
double somaBase = 0;
uint32_t nAmostras = 0;
uint32_t tRelatorio = 0;

#define LOG_N    500
#define LOG_DIV  5
#define LOG_CAMPOS 23
int16_t logBuf[LOG_N][LOG_CAMPOS];
int logPos = 0;
int logQtd = 0;
int logDiv = 0;
bool fsOk = false;
bool voou = false;
uint32_t tPouso = 0;
#define LOG_MAGICO 0x44523031
float axF = 0, ayF = 0, azF = 1;
bool accIni = false;
float accRollLog = 0, accPitchLog = 0, accGLog = 1;

uint32_t tUltimo = 0;
uint32_t tPrint = 0;
int errosMPU = 0;
int estadoLed = -1;

float limita(float v, float mn, float mx) {
  if (v < mn) return mn;
  if (v > mx) return mx;
  return v;
}

float zona(int8_t v) {
  int a = v;
  if (abs(a) < ZONA_MORTA) return 0;
  float escala = 100.0f / (100 - ZONA_MORTA);
  return (a > 0) ? (a - ZONA_MORTA) * escala : (a + ZONA_MORTA) * escala;
}

void pwmInicia(int indice) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PINOS_MOTOR[indice], PWM_FREQ, PWM_BITS);
#else
  ledcSetup(indice, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PINOS_MOTOR[indice], indice);
#endif
}

void motorPotencia(int indice, float porcento) {
  porcento = limita(porcento, 0, 100);
  int duty = (int)(PWM_MAX * porcento / 100.0f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PINOS_MOTOR[indice], duty);
#else
  ledcWrite(indice, duty);
#endif
}

void motoresDesligados() {
  for (int i = 0; i < 4; i++) motorPotencia(i, 0);
}

void escreveReg(uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(valor);
  Wire.endTransmission();
}

int16_t le16() {
  uint8_t alto  = Wire.read();
  uint8_t baixo = Wire.read();
  return (int16_t)((alto << 8) | baixo);
}

bool leMPU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;
  int16_t rax = le16(), ray = le16(), raz = le16();
  le16();
  int16_t rgx = le16(), rgy = le16(), rgz = le16();
  ax = rax / ACC_LSB;  ay = ray / ACC_LSB;  az = raz / ACC_LSB;
  gx = rgx / GYRO_LSB; gy = rgy / GYRO_LSB; gz = rgz / GYRO_LSB;
  return true;
}

bool iniciaMPU() {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  escreveReg(0x6B, 0x01);
  delay(100);
  escreveReg(0x1A, 0x03);
  escreveReg(0x1B, 0x08);
  escreveReg(0x1C, 0x10);
  return true;
}

float rollAcc(float ax, float ay, float az)  { return atan2f(ay, az) * RAD_TO_DEG; }
float pitchAcc(float ax, float ay, float az) { return atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG; }

void ledCor(uint8_t r, uint8_t g, uint8_t b) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(PINO_RGB, r, g, b);
#else
  neopixelWrite(PINO_RGB, r, g, b);
#endif
}

void atualizaLed(bool conectado) {
  int novo = armado ? 2 : (conectado ? 1 : 0);
  if (novo == estadoLed) return;
  estadoLed = novo;
  if (novo == 2)      ledCor(0, 0, BRILHO_RGB);
  else if (novo == 1) ledCor(0, BRILHO_RGB, 0);
  else                ledCor(BRILHO_RGB, 0, 0);
}

bool calibra(bool aceitaMovimento) {
  const int N = 1000;
  float ax, ay, az, gx, gy, gz;
  float sGx = 0, sGy = 0, sGz = 0, sGx2 = 0, sGy2 = 0, sGz2 = 0;
  float sR = 0, sP = 0, sAz = 0;
  int ok = 0;
  for (int i = 0; i < N; i++) {
    if (leMPU(ax, ay, az, gx, gy, gz)) {
      sGx += gx; sGy += gy; sGz += gz;
      sGx2 += gx * gx; sGy2 += gy * gy; sGz2 += gz * gz;
      sR += rollAcc(ax, ay, az);
      sP += pitchAcc(ax, ay, az);
      sAz += az;
      ok++;
    }
    delay(2);
  }
  if (ok < N / 2) {
    Serial.printf("ERRO: so %d de %d leituras do MPU funcionaram. Confira SDA, SCL e solda do modulo.\n", ok, N);
    return false;
  }
  float mx = sGx / ok, my = sGy / ok, mz = sGz / ok;
  float vx = sGx2 / ok - mx * mx;
  float vy = sGy2 / ok - my * my;
  float vz = sGz2 / ok - mz * mz;
  if (!aceitaMovimento && (vx > 1.0f || vy > 1.0f || vz > 1.0f)) {
    Serial.printf("Drone mexeu durante a calibracao (%.2f %.2f %.2f). Repetindo...\n", vx, vy, vz);
    return false;
  }
  if (sAz / ok < 0.5f) {
    Serial.println("AVISO: eixo Z do MPU nao aponta para cima. Confira a montagem.");
  }
  offGx = mx; offGy = my; offGz = mz;
  trimRollS = sR / ok;
  trimPitchS = sP / ok;
  rollS = trimRollS;
  pitchS = trimPitchS;
  return true;
}

void zeraAjuste() {
  for (int i = 0; i < 4; i++) somaC[i] = 0;
  somaBase = 0;
  nAmostras = 0;
}

void salvaAjuste() {
  float n = nAmostras;
  float b = somaBase / n;
  if (b < 5.0f) return;
  float g[4];
  float gMin = 1e9f;
  for (int m = 0; m < 4; m++) {
    g[m] = ganhoMotor[m] * (1.0f + (float)(somaC[m] / n) / b);
    if (g[m] < gMin) gMin = g[m];
  }
  prefs.begin("drone", false);
  prefs.putFloat("seg", n / FREQ_LOOP);
  prefs.putFloat("base", b);
  char k[4] = "c0";
  for (int m = 0; m < 4; m++) {
    k[0] = 'c'; k[1] = '0' + m;
    prefs.putFloat(k, (float)(somaC[m] / n));
    k[0] = 'f';
    prefs.putFloat(k, gMin / g[m] * 100.0f);
  }
  prefs.end();
}

void mostraAjuste() {
  prefs.begin("drone", true);
  float seg = prefs.getFloat("seg", 0);
  float b = prefs.getFloat("base", 0);
  float c[4], f[4];
  char k[4] = "c0";
  for (int m = 0; m < 4; m++) {
    k[0] = 'c'; k[1] = '0' + m;
    c[m] = prefs.getFloat(k, 0);
    k[0] = 'f';
    f[m] = prefs.getFloat(k, 100);
  }
  prefs.end();
  Serial.println("\n===== AJUSTE DOS MOTORES (ultimo voo) =====");
  if (seg < 1.0f) {
    Serial.println("Sem dados ainda. Paire o drone por 3 s ou mais com o joystick solto e desarme pela chave.");
    Serial.println("===========================================\n");
    return;
  }
  Serial.printf("Pairagem valida: %.1f s   potencia media: %.0f%%\n", seg, b);
  Serial.printf("Correcao media do controle (%%): M1 %+.1f  M2 %+.1f  M3 %+.1f  M4 %+.1f\n", c[0], c[1], c[2], c[3]);
  Serial.println("Copie para o codigo:");
  for (int m = 0; m < 4; m++) Serial.printf("#define FORCA_M%d  %.1ff\n", m + 1, f[m]);
  Serial.println("===========================================\n");
}

int16_t q(float v, float escala) {
  return (int16_t)limita(v * escala, -32000, 32000);
}

void registra(float rollSet, float pitchSet, float yawSet, float rollMed, float pitchMed,
              float rollRate, float pitchRate, float yawRate,
              float rollOut, float pitchOut, float yawOut, const float *mv) {
  if (++logDiv < LOG_DIV) return;
  logDiv = 0;
  int16_t *r = logBuf[logPos];
  r[0]  = q(acelerador, 10);
  r[1]  = q(rollSet, 10);   r[2]  = q(rollMed, 10);   r[3]  = q(rollRate, 1);
  r[4]  = q(pitchSet, 10);  r[5]  = q(pitchMed, 10);  r[6]  = q(pitchRate, 1);
  r[7]  = q(yawSet, 1);     r[8]  = q(yawRate, 1);
  r[9]  = q(rollOut, 10);   r[10] = q(pitchOut, 10);  r[11] = q(yawOut, 10);
  r[12] = q(iRoll, 10);     r[13] = q(iPitch, 10);
  for (int m = 0; m < 4; m++) r[14 + m] = q(mv[m], 10);
  r[18] = q(accRollLog, 10); r[19] = q(accPitchLog, 10); r[20] = q(accGLog, 100);
  r[21] = RemoteXY.alturaslider; r[22] = RemoteXY.connect_flag;
  logPos = (logPos + 1) % LOG_N;
  if (logQtd < LOG_N) logQtd++;
}

void salvaLog() {
  if (!fsOk || logQtd < 25) return;
  File f = LittleFS.open("/voo.bin", "w");
  if (!f) return;
  int32_t cab[3] = {LOG_MAGICO, LOG_CAMPOS, logQtd};
  f.write((uint8_t *)cab, sizeof(cab));
  int ini = (logPos - logQtd + LOG_N) % LOG_N;
  for (int k = 0; k < logQtd; k++) f.write((uint8_t *)logBuf[(ini + k) % LOG_N], sizeof(logBuf[0]));
  f.close();
}

void mostraLog() {
  if (!fsOk || !LittleFS.exists("/voo.bin")) {
    Serial.println("Sem registro de voo gravado.");
    return;
  }
  File f = LittleFS.open("/voo.bin", "r");
  int32_t cab[3] = {0, 0, 0};
  f.read((uint8_t *)cab, sizeof(cab));
  if (cab[0] != LOG_MAGICO || cab[1] != LOG_CAMPOS) {
    f.close();
    Serial.println("O registro gravado e de uma versao antiga do firmware. Faca um voo novo para gerar outro.");
    return;
  }
  int32_t n = cab[2];
  Serial.println("\n===== INICIO DO REGISTRO DO ULTIMO VOO =====");
  Serial.println("t,acel,rollSet,roll,rollRate,pitchSet,pitch,pitchRate,yawSet,yawRate,rollOut,pitchOut,yawOut,iRoll,iPitch,M1,M2,M3,M4,accRoll,accPitch,accG,slider,con");
  int16_t r[LOG_CAMPOS];
  for (int k = 0; k < n; k++) {
    if (f.read((uint8_t *)r, sizeof(r)) != sizeof(r)) break;
    Serial.printf("%.2f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%d,%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%d,%d\n",
                  k * (float)LOG_DIV / FREQ_LOOP, r[0] / 10.0f, r[1] / 10.0f, r[2] / 10.0f, r[3],
                  r[4] / 10.0f, r[5] / 10.0f, r[6], r[7], r[8],
                  r[9] / 10.0f, r[10] / 10.0f, r[11] / 10.0f, r[12] / 10.0f, r[13] / 10.0f,
                  r[14] / 10.0f, r[15] / 10.0f, r[16] / 10.0f, r[17] / 10.0f,
                  r[18] / 10.0f, r[19] / 10.0f, r[20] / 100.0f, r[21], r[22]);
    if ((k & 31) == 31) delay(5);
  }
  f.close();
  Serial.println("===== FIM DO REGISTRO DO ULTIMO VOO =====\n");
}

void zeraPID() {
  iRoll = 0; iPitch = 0; iYaw = 0;
  rumo = 0;
  saturado = false;
  dRollF = 0; dPitchF = 0;
}

void arma() {
  armado = true;
  voou = false;
  tPouso = 0;
  zeraAjuste();
  logPos = 0; logQtd = 0; logDiv = 0;
  acelerador = 0;
  zeraPID();
}

void desarma() {
  bool estavaArmado = armado;
  armado = false;
  motoresDesligados();
  if (estavaArmado && voou) {
    if (nAmostras >= FREQ_LOOP) salvaAjuste();
    salvaLog();
  }
  voou = false;
  zeraAjuste();
  descidaSuave = false;
  acelerador = 0;
  RemoteXY.alturaslider = 0;
  zeraPID();
  motoresDesligados();
}

void setup() {
  for (int i = 0; i < 4; i++) {
    pinMode(PINOS_MOTOR[i], OUTPUT);
    digitalWrite(PINOS_MOTOR[i], LOW);
  }
  for (int i = 0; i < 4; i++) pwmInicia(i);
  motoresDesligados();

  float forca[4] = {FORCA_M1, FORCA_M2, FORCA_M3, FORCA_M4};
  float fMin = forca[0];
  for (int i = 1; i < 4; i++) if (forca[i] < fMin) fMin = forca[i];
  for (int i = 0; i < 4; i++) ganhoMotor[i] = fMin / forca[i];

  Serial.begin(115200);
  delay(2000);
  Serial.println("\n=== DRONE PI v2 ===");
  ledCor(BRILHO_RGB, BRILHO_RGB, 0);

  Wire.begin(PINO_SDA, PINO_SCL, 400000);
  if (!iniciaMPU()) {
    Serial.println("ERRO: MPU6050 nao encontrado. Motores travados.");
    while (true) {
      ledCor(BRILHO_RGB, 0, 0); delay(200);
      ledCor(0, 0, 0);          delay(200);
    }
  }

  Serial.println("Calibrando... NAO MEXA no drone");
  delay(1000);
  int tentativas = 0;
  while (!calibra(tentativas >= 5)) {
    tentativas++;
    delay(500);
  }
  Serial.printf("Trim sensor: roll=%.2f pitch=%.2f\n", trimRollS, trimPitchS);

  RemoteXY_Init();
  RemoteXY.alturaslider = 0;
  atualizaLed(false);

  fsOk = LittleFS.begin(true);
  if (!fsOk) Serial.println("AVISO: memoria de registro (LittleFS) indisponivel.");
  mostraAjuste();
  Serial.println("Digite v e Enter no monitor serial para ver o registro do ultimo voo.");
  Serial.println("Pronto. Conecte pelo app RemoteXY.");
  Serial.println("Teste de eixos: lado direito descendo = roll +, nariz subindo = pitch +, girando horario visto de cima = yaw +");
  tUltimo = micros();
}

void loop() {
  RemoteXYEngine.handler();

  uint32_t agora = micros();
  if ((uint32_t)(agora - tUltimo) < PERIODO_US) return;
  float dt = (agora - tUltimo) * 1e-6f;
  tUltimo = agora;
  if (dt > 0.02f) dt = 0.02f;

  float ax, ay, az, gx, gy, gz;
  if (!leMPU(ax, ay, az, gx, gy, gz)) {
    if (++errosMPU > 25) { desarma(); precisaDesligar = true; }
    return;
  }
  errosMPU = 0;

  gx -= offGx; gy -= offGy; gz -= offGz;

  if (!accIni) { axF = ax; ayF = ay; azF = az; accIni = true; }
  float kA = 1.0f / (1.0f + 1.0f / (2.0f * PI * FREQ_ACC_HZ * dt));
  axF += kA * (ax - axF);
  ayF += kA * (ay - ayF);
  azF += kA * (az - azF);
  float accG = sqrtf(axF * axF + ayF * ayF + azF * azF);
  float rA = rollAcc(axF, ayF, azF);
  float pA = pitchAcc(axF, ayF, azF);
  bool motoresGirando = armado && acelerador >= ACELERADOR_MIN_PID;
  float alfa = motoresGirando ? ALFA_VOO : ALFA;
  if (fabsf(accG - 1.0f) > TOL_ACC) alfa = 1.0f;
  rollS  = alfa * (rollS  + gx * dt) + (1 - alfa) * rA;
  pitchS = alfa * (pitchS + gy * dt) + (1 - alfa) * pA;

  float rS  = rollS - trimRollS;
  float pS  = pitchS - trimPitchS;
  float sR  = INVERTE_ROLL  ? -1.0f : 1.0f;
  float sP  = INVERTE_PITCH ? -1.0f : 1.0f;
  float sY  = INVERTE_YAW   ? -1.0f : 1.0f;

  float rollMed   = sR * (TROCA_EIXOS ? pS : rS);
  float pitchMed  = sP * (TROCA_EIXOS ? rS : pS);
  float rollRate  = sR * (TROCA_EIXOS ? gy : gx);
  float pitchRate = sP * (TROCA_EIXOS ? gx : gy);
  float yawRate   = sY * (-gz);
  {
    float rAs = rA - trimRollS, pAs = pA - trimPitchS;
    accRollLog  = sR * (TROCA_EIXOS ? pAs : rAs);
    accPitchLog = sP * (TROCA_EIXOS ? rAs : pAs);
    accGLog = accG;
  }

  bool conectado = RemoteXY.connect_flag;
  if (!conectado) {
    if (armado && !descidaSuave) {
      if (acelerador >= ACELERADOR_MIN_PID) descidaSuave = true;
      else desarma();
    }
    precisaDesligar = true;
  } else if (descidaSuave) {
    if (RemoteXY.armar == 0) {
      desarma();
      precisaDesligar = false;
    }
  } else {
    if (RemoteXY.armar == 0) {
      precisaDesligar = false;
      if (armado) desarma();
    } else if (!armado && !precisaDesligar && RemoteXY.alturaslider <= SLIDER_ARMAR_MAX) {
      arma();
    }
  }

  if (armado && (fabsf(rollMed) > ANGULO_QUEDA || fabsf(pitchMed) > ANGULO_QUEDA)) {
    desarma();
    precisaDesligar = true;
  }

  atualizaLed(conectado);

  if (!armado) {
    rateRollAnt = rollRate;
    ratePitchAnt = pitchRate;
    motoresDesligados();
    while (Serial.available()) {
      char ch = Serial.read();
      if (ch == 'v' || ch == 'V') mostraLog();
      if (ch == 'a' || ch == 'A') mostraAjuste();
    }
    if (millis() - tRelatorio > 30000) {
      tRelatorio = millis();
      mostraAjuste();
      Serial.println("Digite v e Enter para ver o registro do ultimo voo.");
    }
    if (millis() - tPrint > 200) {
      tPrint = millis();
      Serial.printf("roll:%6.1f  pitch:%6.1f  yawRate:%6.0f  con:%d\n", rollMed, pitchMed, yawRate, conectado);
    }
    return;
  }

  if (acelerador >= ACELERADOR_MIN_PID) {
    voou = true;
    tPouso = 0;
  } else if (voou && acelerador < 1.0f) {
    if (tPouso == 0) tPouso = millis();
    else if (millis() - tPouso > 1000) {
      motoresDesligados();
      if (nAmostras >= FREQ_LOOP) salvaAjuste();
      salvaLog();
      voou = false;
      tPouso = 0;
      tUltimo = micros();
    }
  }

  float rollSet = 0, pitchSet = 0, yawSet = 0;

  if (descidaSuave) {
    acelerador -= VEL_DESCIDA * dt;
    if (acelerador < ACELERADOR_MIN_PID) {
      desarma();
      precisaDesligar = true;
      return;
    }
  } else {
    float s = limita(RemoteXY.alturaslider, 0, 100) / 100.0f;
    float alvo = powf(s, CURVA_SLIDER) * ACELERADOR_MAX;
    float mudanca = (alvo - acelerador) * limita(dt / TEMPO_SUAVE, 0, 1);
    float passo = VEL_SLIDER * dt;
    acelerador += limita(mudanca, -passo, passo);
    acelerador = limita(acelerador, 0, ACELERADOR_MAX);

    if (USA_JOYSTICK_GIRO) yawSet = GIRO_MAX * zona(RemoteXY.joyDir_x) / 100.0f;
    float jx = USA_JOYSTICK_GIRO ? 0.0f : RemoteXY.joyDir_x / 100.0f;
    float jy = RemoteXY.joyDir_y / 100.0f;
    float mag = sqrtf(jx * jx + jy * jy);
    float zm = ZONA_MORTA / 100.0f;
    float fator = 0;
    if (mag > zm) fator = limita((mag - zm) / (1.0f - zm), 0, 1) / mag;
    rollSet  =  ANGULO_MAX * jx * fator + TRIM_DIREITA;
    pitchSet = -ANGULO_MAX * jy * fator - TRIM_FRENTE;
  }

  float rollOut = 0, pitchOut = 0, yawOut = 0;

  if (acelerador >= ACELERADOR_MIN_PID) {
    bool integra = acelerador >= ACELERADOR_I_LIGA && !saturado;
    bool cmdRP = fabsf(rollSet - rollSetAnt) / dt > RELAX_SET || fabsf(pitchSet - pitchSetAnt) / dt > RELAX_SET;
    bool cmdY  = USA_JOYSTICK_GIRO && !descidaSuave && zona(RemoteXY.joyDir_x) != 0;
    if (cmdY) {
      rumo = 0;
    } else {
      rumo += yawRate * dt;
      if (rumo > 180.0f) rumo -= 360.0f;
      if (rumo < -180.0f) rumo += 360.0f;
      yawSet = limita(-KP_RUMO * rumo, -GIRO_MAX, GIRO_MAX);
    }
    float kD = 1.0f / (1.0f + 1.0f / (2.0f * PI * FREQ_D_HZ * dt));

    float rateSetR = limita(KP_ANG * (rollSet - rollMed), -RATE_MAX, RATE_MAX);
    float eR = rateSetR - rollRate;
    if (acelerador < ACELERADOR_I_LIGA) iRoll = 0;
    else if (integra && !cmdRP) iRoll = limita(iRoll + KI_RATE_RP * eR * dt, -I_MAX, I_MAX);
    dRollF += kD * ((rollRate - rateRollAnt) / dt - dRollF);
    rollOut = KP_RATE_RP * eR + iRoll - KD_RATE_RP * dRollF;

    float rateSetP = limita(KP_ANG * (pitchSet - pitchMed), -RATE_MAX, RATE_MAX);
    float eP = rateSetP - pitchRate;
    if (acelerador < ACELERADOR_I_LIGA) iPitch = 0;
    else if (integra && !cmdRP) iPitch = limita(iPitch + KI_RATE_RP * eP * dt, -I_MAX, I_MAX);
    dPitchF += kD * ((pitchRate - ratePitchAnt) / dt - dPitchF);
    pitchOut = KP_RATE_RP * eP + iPitch - KD_RATE_RP * dPitchF;

    float eY = yawSet - yawRate;
    if (acelerador < ACELERADOR_I_LIGA) iYaw = 0;
    else if (integra && !cmdY) iYaw = limita(iYaw + KI_RATE_YAW * eY * dt, -I_MAX, I_MAX);
    yawOut = KP_RATE_YAW * eY + iYaw;

    rollOut  = limita(rollOut,  -PID_MAX, PID_MAX);
    pitchOut = limita(pitchOut, -PID_MAX, PID_MAX);
    yawOut   = limita(yawOut,   -PID_MAX * 0.7f, PID_MAX * 0.7f);
  } else {
    zeraPID();
  }
  rateRollAnt = rollRate;
  ratePitchAnt = pitchRate;
  rollSetAnt = rollSet;
  pitchSetAnt = pitchSet;

  float yFE = HORARIO_FRENTE_ESQ ? -yawOut : yawOut;
  float yFD = HORARIO_FRENTE_DIR ? -yawOut : yawOut;
  float yTE = HORARIO_TRAS_ESQ   ? -yawOut : yawOut;
  float yTD = HORARIO_TRAS_DIR   ? -yawOut : yawOut;

  float c[4];
  c[0] =  pitchOut + rollOut + yFE;
  c[1] =  pitchOut - rollOut + yFD;
  c[2] = -pitchOut + rollOut + yTE;
  c[3] = -pitchOut - rollOut + yTD;

  float cMax = c[0], cMin = c[0];
  for (int i = 1; i < 4; i++) {
    if (c[i] > cMax) cMax = c[i];
    if (c[i] < cMin) cMin = c[i];
  }
  float faixa = cMax - cMin;
  bool faixaGrande = faixa > 100.0f - MOTOR_MIN_ARMADO;
  if (faixa > 100.0f) {
    float k = 100.0f / faixa;
    for (int i = 0; i < 4; i++) c[i] *= k;
    cMax *= k; cMin *= k;
  }

  float base = acelerador;
  if (COMPENSA_INCLINACAO && acelerador >= ACELERADOR_MIN_PID) {
    float cc = cosf(rollMed * DEG_TO_RAD) * cosf(pitchMed * DEG_TO_RAD);
    base = acelerador / limita(cc, 0.8f, 1.0f);
  }
  if (acelerador >= ACELERADOR_MIN_PID && base + cMax > 100.0f) base = 100.0f - cMax;
  base = limita(base, 0, 100);

  bool pidAtivo = acelerador >= ACELERADOR_MIN_PID;
  bool pairando = !descidaSuave && !saturado && acelerador >= ACELERADOR_DECOLA &&
                  zona(RemoteXY.joyDir_x) == 0 && zona(RemoteXY.joyDir_y) == 0 &&
                  fabsf(rollMed) < 10.0f && fabsf(pitchMed) < 10.0f && fabsf(yawRate) < 30.0f;
  if (pairando) {
    int idxA[4] = {IDX_FE, IDX_FD, IDX_TE, IDX_TD};
    for (int i = 0; i < 4; i++) somaC[idxA[i]] += c[i];
    somaBase += base;
    nAmostras++;
  }
  float minimo = pidAtivo ? MOTOR_MIN_ARMADO : 0.0f;
  int idx[4] = {IDX_FE, IDX_FD, IDX_TE, IDX_TD};
  bool sat = false;
  float mv[4];
  for (int i = 0; i < 4; i++) {
    float v = base + c[i];
    const float limite[4] = {LIMITE_M1, LIMITE_M2, LIMITE_M3, LIMITE_M4};
    float alvoM = limita(v, 0.0f, 100.0f) * ganhoMotor[idx[i]];
    if (alvoM > limite[idx[i]] + 0.01f) sat = true;
    mv[idx[i]] = limita(alvoM, minimo, limite[idx[i]]);
    motorPotencia(idx[i], mv[idx[i]]);
  }
  if (faixaGrande || base + cMin < minimo) sat = true;
  saturado = pidAtivo && sat;
  registra(rollSet, pitchSet, yawSet, rollMed, pitchMed, rollRate, pitchRate, yawRate,
           rollOut, pitchOut, yawOut, mv);
}