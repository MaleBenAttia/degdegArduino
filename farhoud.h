#include <Wire.h>
#include <U8g2lib.h>
#include "MalekPid.h"

//==================================


// ========== CONFIGURATION PID ==========
const int ConstantCount = 4;
float Kp[ConstantCount] = { 0.045  , 0.055   , 0.065, 0 };
float Ki[ConstantCount] = { 0.0004, 0, 0008.0003, 0 };
float Kd[ConstantCount] = { 0.09  , 0.04  , 0.32 ,  0 };

// Vitesse
int maxspeeda = 180;
int maxspeedb = 180;
int basespeeda = 140;
int basespeedb = 140;

// ⚡ Variables GPIO précalculées
uint32_t in1_mask, in2_mask, in3_mask, in4_mask;
uint32_t motors_all_mask;

// ⚡ Variables PID
int P, I, D;
int lastError = 0;
int lastError2 = 0;
long I_accumulated = 0;
int f1=0;
// Compteur fréquence
unsigned long loopCounter = 0;
unsigned long lastFreqCheck = 0;

// ========== CONFIGURATION CAPTEURS ==========
int SensorCount = 16;

#define S0 16
#define S1 17
#define S2 27
#define S3 14
#define SIG 26

MalekPid pid(SensorCount, 7500, SIG, S0, S1, S2, S3);
#define UL0 pid.Tab1[0]
#define UL1 pid.Tab1[1]
#define UL2 pid.Tab1[2]
#define UL3 pid.Tab1[3]
#define UL4 pid.Tab1[4]
#define UL5 pid.Tab1[5]
#define UL6 pid.Tab1[6]
#define UL7 pid.Tab1[7]
#define UL8 pid.Tab1[8]
#define UL9 pid.Tab1[9]
#define UL10 pid.Tab1[10]
#define UL11 pid.Tab1[11]
#define UL12 pid.Tab1[12]
#define UL13 pid.Tab1[13]
#define UL14 pid.Tab1[14]
#define UL15 pid.Tab1[15]

#define OFF forward_brake_fast(0, 0)
#define WAKT (millis() - t)
#define AKRA_WAKT t = millis()
// ========== CONFIGURATION OLED ==========
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, 25, 33);

// ========== CONFIGURATION MPU ==========
TwoWire I2CMPU = TwoWire(1);
bool oledActif = true;
int16_t accelX, accelY, accelZ;
float gForceX, gForceY, gForceZ;
int16_t gyroX, gyroY, gyroZ;
float rotX, rotY, rotZ;
unsigned long lastTime = 0;
float angleZ = 0;
float rotZFiltered = 0;
float ang, ang1 = 0;
// ========== CONFIGURATION Les condition ==========
int x = 0, y = 0, z = 0, k = 0, f = 0;
long t = 0, t1 = 0, t2 = 0;
// ========== CONFIGURATION MOTEURS ==========
#define IN1 4
#define IN2 23
#define ENA 19
#define IN4 15
#define IN3 5
#define ENB 18

// ========== LED ==========
#define led 13
#define LED digitalRead(led)
#define LEDON digitalWrite(led, 1)
#define LEDOFF digitalWrite(led, 0)
// ========== FONCTIONS MPU (conservées) ==========
void setupMPU() {
  I2CMPU.beginTransmission(0b1101000);
  I2CMPU.write(0x6B);
  I2CMPU.write(0b00000000);
  I2CMPU.endTransmission();

  I2CMPU.beginTransmission(0b1101000);
  I2CMPU.write(0x1B);
  I2CMPU.write(0b00001000);
  I2CMPU.endTransmission();

  I2CMPU.beginTransmission(0b1101000);
  I2CMPU.write(0x1C);
  I2CMPU.write(0b00000000);
  I2CMPU.endTransmission();
}

void processAccelData() {
  gForceX = accelX / 16384.0;
  gForceY = accelY / 16384.0;
  gForceZ = accelZ / 16384.0;
}

void processGyroData() {
  rotX = gyroX / 65.5;
  rotY = gyroY / 65.5;
  rotZ = gyroZ / 65.5;
}

void recordAccelRegisters() {
  I2CMPU.beginTransmission(0b1101000);
  I2CMPU.write(0x3B);
  I2CMPU.endTransmission();
  I2CMPU.requestFrom(0b1101000, 6);
  while (I2CMPU.available() < 6)
    ;

  accelX = I2CMPU.read() << 8 | I2CMPU.read();
  accelY = I2CMPU.read() << 8 | I2CMPU.read();
  accelZ = I2CMPU.read() << 8 | I2CMPU.read();
  processAccelData();
}

void recordGyroRegisters() {
  I2CMPU.beginTransmission(0b1101000);
  I2CMPU.write(0x43);
  I2CMPU.endTransmission();
  I2CMPU.requestFrom(0b1101000, 6);
  while (I2CMPU.available() < 6)
    ;

  gyroX = I2CMPU.read() << 8 | I2CMPU.read();
  gyroY = I2CMPU.read() << 8 | I2CMPU.read();
  gyroZ = I2CMPU.read() << 8 | I2CMPU.read();
  processGyroData();
}

// ========== FONCTIONS OLED (conservées) ==========
void afficherTexte(String message, byte style) {
  u8g2.firstPage();
  do {
    switch (style) {
      case 1:
        u8g2.setFont(u8g2_font_10x20_tr);
        u8g2.drawStr(0, 35, message.c_str());
        break;
      case 2:
        u8g2.setFont(u8g2_font_helvR12_te);
        u8g2.drawStr(0, 40, message.c_str());
        break;
      case 3:
        u8g2.setFont(u8g2_font_8x13_tr);
        u8g2.drawFrame(0, 10, 128, 44);
        u8g2.drawStr(5, 35, message.c_str());
        break;
      default:
        u8g2.setFont(u8g2_font_8x13_tr);
        u8g2.drawStr(0, 32, message.c_str());
    }
  } while (u8g2.nextPage());
}

void afficherTexte1(float valeur, byte style) {
  char buffer[16];
  dtostrf(valeur, 1, 2, buffer);

  u8g2.firstPage();
  do {
    switch (style) {
      case 1:
        u8g2.setFont(u8g2_font_10x20_tr);
        u8g2.drawStr(0, 35, buffer);
        break;
      case 2:
        u8g2.setFont(u8g2_font_helvR12_te);
        u8g2.drawStr(0, 40, buffer);
        break;
      case 3:
        u8g2.setFont(u8g2_font_8x13_tr);
        u8g2.drawFrame(0, 10, 128, 44);
        u8g2.drawStr(5, 35, buffer);
        break;
      default:
        u8g2.setFont(u8g2_font_8x13_tr);
        u8g2.drawStr(0, 32, buffer);
    }
  } while (u8g2.nextPage());
}

void afficherTexte2(long valeur, byte style) {
  char buffer[16];
  dtostrf(valeur, 1, 2, buffer);

  u8g2.firstPage();
  do {
    switch (style) {
      case 1:
        u8g2.setFont(u8g2_font_10x20_tr);
        u8g2.drawStr(0, 35, buffer);
        break;
      case 2:
        u8g2.setFont(u8g2_font_helvR12_te);
        u8g2.drawStr(0, 40, buffer);
        break;
      case 3:
        u8g2.setFont(u8g2_font_8x13_tr);
        u8g2.drawFrame(0, 10, 128, 44);
        u8g2.drawStr(5, 35, buffer);
        break;
      default:
        u8g2.setFont(u8g2_font_8x13_tr);
        u8g2.drawStr(0, 32, buffer);
    }
  } while (u8g2.nextPage());
}

void eteindreOLED() {
  u8g2.setPowerSave(true);
  oledActif = false;
}

void allumerOLED() {
  u8g2.setPowerSave(false);
  oledActif = true;
}

// ✅ FONCTION AFFICHAGE AVEC MODE 3 DIGITAL
void afficherBarresCapteurs(int mode) {
  // Lecture selon le mode
  if (mode == 0) {
    pid.readRawAll();
  } else if (mode == 1) {
    pid.readCalibrated();
  } else if (mode == 3) {
    // ✅ MODE 3: Lecture digitale (0 ou 1)
    pid.readDigitalAll();
  }

  u8g2.firstPage();
  do {
    u8g2.setFont(u8g2_font_6x10_tr);

    // Titre selon mode
    if (mode == 0) u8g2.drawStr(0, 10, "Mode : Brut");
    else if (mode == 1) u8g2.drawStr(0, 10, "Mode : Calibre");
    else if (mode == 3) u8g2.drawStr(0, 10, "Mode : Digital");

    // Affichage barres
    for (uint8_t i = 0; i < SensorCount; i++) {
      uint8_t hauteurBarre;

      if (mode == 3) {
        // ✅ MODE 3: Barre pleine si noir (1), vide si blanc (0)
        hauteurBarre = pid.Tab1[i] ? 50 : 0;
      } else {
        // Modes 0 et 1: barres proportionnelles
        hauteurBarre = map(pid.Tab[i], 0, 1000, 0, 50);
      }

      u8g2.drawBox(5 + (i * 7), 64 - hauteurBarre, 5, hauteurBarre);

      // Numéro capteur
      if (i % 2 == 0) {
        u8g2.setCursor(5 + (i * 7), 63);
        u8g2.print(i);
      }
    }
  } while (u8g2.nextPage());

  delay(100);  // Délai pour lisibilité
}

// ========== GYROSCOPE (conservée) ==========
void calcANG() {
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  recordGyroRegisters();

  if (abs(rotZ) < 1) rotZ = 0;

  angleZ = (angleZ + rotZ * dt);
  angleZ = fmod(angleZ, 360.0);
  if (angleZ < 0) angleZ += 360;
}

void gyrodour(bool x, int angl) {
  switch (x) {
    case 0:
      calcANG();
      ang = angleZ;
      ang1 = 0;

      while (ang1 < angl) {
        afficherTexte1(ang1, 3);
        calcANG();
        float diff = angleZ - ang;

        if (diff < -180) {
          diff += 360;
        } else if (diff > 180) {
          diff -= 360;
        }

        ang1 = diff;
        Serial.println(ang1);
      }
      break;
    default:
      calcANG();
      ang = angleZ;
      ang1 = 0;

      while (ang1 > -angl) {
        afficherTexte1(ang1, 3);
        calcANG();
        float diff = angleZ - ang;

        if (diff < -180) {
          diff += 360;
        } else if (diff > 180) {
          diff -= 360;
        }

        ang1 = diff;
        Serial.println(ang1);
      }
      break;
  }
}

// ⚡⚡⚡ FONCTION MOTEUR ULTRA-RAPIDE
inline void forward_brake_fast(int posa, int posb) {
  uint32_t set_mask = 0;
  uint32_t clear_mask = motors_all_mask;

  if (posa != 0) {
    if (posa > 0) {
      set_mask |= in3_mask;
      clear_mask &= ~in3_mask;
    } else {
      set_mask |= in4_mask;
      clear_mask &= ~in4_mask;
      posa = -posa;
    }
    analogWrite(ENB, posa);
  } else {
    analogWrite(ENB, 0);
  }

  if (posb != 0) {
    if (posb > 0) {
      set_mask |= in2_mask;
      clear_mask &= ~in2_mask;
    } else {
      set_mask |= in1_mask;
      clear_mask &= ~in1_mask;
      posb = -posb;
    }
    analogWrite(ENA, posb);
  } else {
    analogWrite(ENA, 0);
  }

  REG_WRITE(GPIO_OUT_W1TC_REG, clear_mask);
  REG_WRITE(GPIO_OUT_W1TS_REG, set_mask);
}

void PID_balance_fixed(int constantIndex, int targetPosition) {
  int position = pid.ReadLineBlackFast();

  int error = targetPosition - position;

  D = ((error - lastError) + (lastError - lastError2)) >> 1;
  lastError2 = lastError;
  lastError = error;

  I_accumulated += error;

  if ((error > 0 && I_accumulated < 0) || (error < 0 && I_accumulated > 0)) {
    I_accumulated = I_accumulated >> 1;
  }

  I_accumulated = constrain(I_accumulated, -100000, 100000);
  I = I_accumulated / 100;

  P = error;

  int correction = (P * Kp[constantIndex]) + (I * Ki[constantIndex]) + (D * Kd[constantIndex]);

  // Pas de vitesse de base - seulement correction pour rester fixe
  int motorspeeda = correction;
  int motorspeedb = -correction;  // Sens opposé pour tourner sur place

  // Limiter les vitesses de correction
  motorspeeda = constrain(motorspeeda, -maxspeeda, maxspeeda);
  motorspeedb = constrain(motorspeedb, -maxspeedb, maxspeedb);

  forward_brake_fast(motorspeedb, motorspeeda);
  
}

// ⚡⚡⚡ PID ULTRA-OPTIMISÉ LIGNE BLANCHE
void PID_controlW_fast(int constantIndex) {
  int position = pid.ReadLineWhiteFast();

  int error = 7500 - position;

  D = ((error - lastError) + (lastError - lastError2)) >> 1;
  lastError2 = lastError;
  lastError = error;

  I_accumulated += error;

  if ((error > 0 && I_accumulated < 0) || (error < 0 && I_accumulated > 0)) {
    I_accumulated = I_accumulated >> 1;
  }

  I_accumulated = constrain(I_accumulated, -100000, 100000);
  I = I_accumulated / 100;

  P = error;

  int motorspeed = (P * Kp[constantIndex]) + (I * Ki[constantIndex]) + (D * Kd[constantIndex]);

  if (abs(error) < 500) {
    int sign = (error > 0) ? 1 : -1;
    motorspeed += sign * 10;
  }

  int motorspeeda = basespeeda + motorspeed;
  int motorspeedb = basespeedb - motorspeed;

  if (motorspeeda > maxspeeda) {
    int overflow = motorspeeda - maxspeeda;
    motorspeeda = maxspeeda;
    motorspeedb = constrain(motorspeedb + (overflow >> 1), -80, maxspeedb);
  }
  if (motorspeedb > maxspeedb) {
    int overflow = motorspeedb - maxspeedb;
    motorspeedb = maxspeedb;
    motorspeeda = constrain(motorspeeda + (overflow >> 1), -80, maxspeeda);
  }

  motorspeeda = constrain(motorspeeda, -80, maxspeeda);
  motorspeedb = constrain(motorspeedb, -80, maxspeedb);

  forward_brake_fast(motorspeedb, motorspeeda);
}

// ⚡⚡⚡ PID ULTRA-OPTIMISÉ

void PID_controlB_fast(int constantIndex) {
  int position = pid.ReadLineBlackFast();

  int error = 7500 - position;

  D = ((error - lastError) + (lastError - lastError2)) >> 1;
  lastError2 = lastError;
  lastError = error;

  I_accumulated += error;

  if ((error > 0 && I_accumulated < 0) || (error < 0 && I_accumulated > 0)) {
    I_accumulated = I_accumulated >> 1;
  }

  I_accumulated = constrain(I_accumulated, -100000, 100000);
  I = I_accumulated / 100;

  P = error;

  int motorspeed = (P * Kp[constantIndex]) + (I * Ki[constantIndex]) + (D * Kd[constantIndex]);

  if (abs(error) < 500) {
    int sign = (error > 0) ? 1 : -1;
    motorspeed += sign * 10;
  }

  int motorspeeda = basespeeda + motorspeed;
  int motorspeedb = basespeedb - motorspeed;

  if (motorspeeda > maxspeeda) {
    int overflow = motorspeeda - maxspeeda;
    motorspeeda = maxspeeda;
    motorspeedb = constrain(motorspeedb + (overflow >> 1), -80, maxspeedb);
  }
  if (motorspeedb > maxspeedb) {
    int overflow = motorspeedb - maxspeedb;
    motorspeedb = maxspeedb;
    motorspeeda = constrain(motorspeeda + (overflow >> 1), -80, maxspeeda);
  }

  motorspeeda = constrain(motorspeeda, -50, maxspeeda);
  motorspeedb = constrain(motorspeedb, -50, maxspeedb);

  forward_brake_fast(motorspeedb, motorspeeda);
}

// ⚡⚡⚡ PID ULTRA-OPTIMISÉ

void PID_controlB_fast1(int constantIndex) {
  int position = pid.ReadLineBlackFast();

  int error = 5500 - position;

  D = ((error - lastError) + (lastError - lastError2)) >> 1;
  lastError2 = lastError;
  lastError = error;

  I_accumulated += error;

  if ((error > 0 && I_accumulated < 0) || (error < 0 && I_accumulated > 0)) {
    I_accumulated = I_accumulated >> 1;
  }

  I_accumulated = constrain(I_accumulated, -100000, 100000);
  I = I_accumulated / 100;

  P = error;

  int motorspeed = (P * Kp[constantIndex]) + (I * Ki[constantIndex]) + (D * Kd[constantIndex]);

  if (abs(error) < 500) {
    int sign = (error > 0) ? 1 : -1;
    motorspeed += sign * 10;
  }

  int motorspeeda = basespeeda + motorspeed;
  int motorspeedb = basespeedb - motorspeed;

  if (motorspeeda > maxspeeda) {
    int overflow = motorspeeda - maxspeeda;
    motorspeeda = maxspeeda;
    motorspeedb = constrain(motorspeedb + (overflow >> 1), -80, maxspeedb);
  }
  if (motorspeedb > maxspeedb) {
    int overflow = motorspeedb - maxspeedb;
    motorspeedb = maxspeedb;
    motorspeeda = constrain(motorspeeda + (overflow >> 1), -80, maxspeeda);
  }

  motorspeeda = constrain(motorspeeda, -80, maxspeeda);
  motorspeedb = constrain(motorspeedb, -80, maxspeedb);

  forward_brake_fast(motorspeedb, motorspeeda);
}

void PID_controlB_fast2(int constantIndex) {
  int position = pid.ReadLineBlackFast();

  int error = 9500 - position;

  D = ((error - lastError) + (lastError - lastError2)) >> 1;
  lastError2 = lastError;
  lastError = error;

  I_accumulated += error;

  if ((error > 0 && I_accumulated < 0) || (error < 0 && I_accumulated > 0)) {
    I_accumulated = I_accumulated >> 1;
  }

  I_accumulated = constrain(I_accumulated, -100000, 100000);
  I = I_accumulated / 100;

  P = error;

  int motorspeed = (P * Kp[constantIndex]) + (I * Ki[constantIndex]) + (D * Kd[constantIndex]);

  if (abs(error) < 500) {
    int sign = (error > 0) ? 1 : -1;
    motorspeed += sign * 10;
  }

  int motorspeeda = basespeeda + motorspeed;
  int motorspeedb = basespeedb - motorspeed;

  if (motorspeeda > maxspeeda) {
    int overflow = motorspeeda - maxspeeda;
    motorspeeda = maxspeeda;
    motorspeedb = constrain(motorspeedb + (overflow >> 1), -80, maxspeedb);
  }
  if (motorspeedb > maxspeedb) {
    int overflow = motorspeedb - maxspeedb;
    motorspeedb = maxspeedb;
    motorspeeda = constrain(motorspeeda + (overflow >> 1), -80, maxspeeda);
  }

  motorspeeda = constrain(motorspeeda, -80, maxspeeda);
  motorspeedb = constrain(motorspeedb, -80, maxspeedb);

  forward_brake_fast(motorspeedb, motorspeeda);
}
#define FUZZY_GAIN 0.5



int fuzzyControl(int error) {

  int dError = error - lastError;
  lastError = error;

  int correction = 0;

  if (abs(error) > 8000) {
    correction = error * 0.5;
  }
  else if (abs(error) > 5000) {
    correction = error * 0.35;
  }
  else if (abs(error) > 2000) {
    correction = error * 0.2;
  }
  else if (abs(error) > 500) {
    correction = error * 0.1;
  }
  else {
    correction = 0;
  }

  // Effet D flou (doux)
  if (abs(dError) > 1500) {
    correction += dError * 0.05;
  }

  // Zone morte
  if (abs(error) < 300) {
    correction = 0;
  }

  correction *= FUZZY_GAIN;

  return correction;
}


void Fuzzy_balance(int targetPosition) {

  int position = pid.ReadLineBlackFast();
  int error = targetPosition - position;

  int correction = fuzzyControl(error);

  int motorspeeda =  correction;
  int motorspeedb = -correction;

  motorspeeda = constrain(motorspeeda, -maxspeeda, maxspeeda);
  motorspeedb = constrain(motorspeedb, -maxspeedb, maxspeedb);

  forward_brake_fast(motorspeedb, motorspeeda);
}


int count() {
  pid.readDigitalAll();
  int x = 0;
  for (uint8_t i = 0; i < SensorCount; i++) {
    if (pid.Tab1[i] == 1) x++;
  }
  return x;
}

int countR() {
  pid.readDigitalAllR();
  int x = 0;
  for (int i = 8; i < SensorCount; i++) {
    if (pid.Tab1[i] == 1) x++;
  }
  return x;
}

int countL() {
  pid.readDigitalAllL();
  int x = 0;
  for (int i = 0; i < 8; i++) {
    if (pid.Tab1[i] == 1) x++;
  }
  return x;
}
// ===============================
// PID constants (optimisées)
// ===============================

float Kp_mpu = 5.5;   // Réaction principale (P)
float Ki_mpu = 0.05;  // Correction lente (I)
float Kd_mpu = 4.5;   // Anticipation (D)

// PID state
float mpuError = 0;
float mpuIntegral = 0;
float mpuLastError = 0;

// Angle cible
float targetAngle = 0;

// Pour affichage et limites
unsigned long lastDisplay = 0;
bool mpuInitialized = false;

// Paramètres vitesse
int baseSpeed = 230;  // vitesse fixe choisie
int maxSpeed = 255;
int currentSpeed = 0;

// ========================================
// Initialise le PID MPU
// base : vitesse normale (ex: 230)
// max : vitesse pour corrections (ex: 255)
// angleOffset : décalage initial en degrés (+ pour droite, - pour gauche)
// ========================================
void initMPU_PID(int base, int max, float angleOffset) {
  calcANG();
  targetAngle = angleZ + angleOffset;  // ajouter l'offset initial
  mpuIntegral = 0;
  mpuLastError = 0;

  baseSpeed = constrain(base, 0, 255);
  maxSpeed = constrain(max, 0, 255);
  currentSpeed = baseSpeed;

  mpuInitialized = true;
  lastDisplay = millis();

  Serial.println("====== PID MPU INIT ======");
  Serial.print("Angle cible : ");
  Serial.println(targetAngle);
  Serial.print("Base Speed  : ");
  Serial.println(baseSpeed);
  Serial.print("Max Speed   : ");
  Serial.println(maxSpeed);
  Serial.println("==========================\n");
}

// ========================================
// Contrôle PID - À appeler dans loop()
// ========================================

void runMPU_PID() {
  if (!mpuInitialized) return;

  // Lecture angle
  calcANG();

  // Erreur (-180..180)
  mpuError = angleZ - targetAngle;
  if (mpuError > 180) mpuError -= 360;
  else if (mpuError < -180) mpuError += 360;

  // PID
  float P = Kp_mpu * mpuError;

  mpuIntegral += mpuError;
  mpuIntegral = constrain(mpuIntegral, -400, 400);
  float I = Ki_mpu * mpuIntegral;

  float derivative = mpuError - mpuLastError;
  float D = Kd_mpu * derivative;
  mpuLastError = mpuError;

  float correction = P + I + D;

  // Autoriser correction très forte
  const int maxCorrection = 180;
  correction = constrain(correction, -maxCorrection, maxCorrection);

  // Vitesse constante
  currentSpeed = baseSpeed;

  // Moteurs
  int speedRight = currentSpeed - correction;
  int speedLeft = currentSpeed + correction;

  speedRight = constrain(speedRight, 0, 255);
  speedLeft = constrain(speedLeft, 0, 255);

  forward_brake_fast(speedRight, speedLeft);

}


// ========================================
// Arrête le PID MPU
// ========================================
void stopMPU_PID() {
  forward_brake_fast(0, 0);
  mpuInitialized = false;
  currentSpeed = 0;
  Serial.println(">>> PID MPU ARRETE <<<");
}

// ========================================
// Ajuste les paramètres PID (optionnel)
// ========================================
void setMPU_PID(float kp, float ki, float kd) {
  Kp_mpu = kp;
  Ki_mpu = ki;
  Kd_mpu = kd;
}
void gyroTurnPID(float angle, int maxSpeed, float t) {

  // PID parameters
  float Kp = 2.7;     // contrôle principal
  float Ki = 0.0001;  // pas nécessaire
  float Kd = 0.03;    // anti-glissement

  float error, previousError = 0;
  float derivative;
  float output;

  float tolerance = t;

  calcANG();
  float startAngle = angleZ;

  // target normalized
  float targetAngle = startAngle + angle;
  targetAngle = fmod(targetAngle + 360.0, 360.0);

  unsigned long lastTime = millis();

  while (true) {

    calcANG();

    // compute minimal error
    error = targetAngle - angleZ;
    if (error > 180) error -= 360;
    if (error < -180) error += 360;

    if (abs(error) <= tolerance) break;

    // compute dt
    unsigned long now = millis();
    float dt = (now - lastTime) / 1000.0;
    lastTime = now;

    // derivative
    derivative = (error - previousError) / dt;
    previousError = error;

    // PID output
    output = Kp * error + Kd * derivative;

    // limit speed
    output = constrain(output, -maxSpeed, maxSpeed);

    // motors
    if (output > 0) {
      forward_brake_fast(output, -output);  // droite
    } else {
      forward_brake_fast(output, -output);  // gauche
    }
  }
}
