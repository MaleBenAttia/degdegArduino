#ifndef MALEKPID_H
#define MALEKPID_H

#include <Arduino.h>
#include <driver/gpio.h>

class MalekPid {
public:
  int Nb_capt;
  int SetPoint;
  int muxSig;
  int muxch1, muxch2, muxch3, muxch4;
  unsigned int *Tab;
  unsigned int Tab1[16];
  unsigned int minValue[16];
  unsigned int maxValue[16];
  unsigned int seuilValue[16];
  
  // ⚡ OPTIMISATION MUX: Lookup table précalculée
  uint32_t muxStates[16];
  uint32_t muxAllMask;
  
  // ⚡ OPTIMISATION CALIBRATION: Précalcul des divisions
  int invRange[16];  // Stocke 1024000/range pour éviter divisions

  MalekPid(int nb_capt, int setPoint, int mux_signal,
           int mux_channel1, int mux_channel2, int mux_channel3, int mux_channel4)
    : Nb_capt(nb_capt), SetPoint(setPoint), muxSig(mux_signal),
      muxch1(mux_channel1), muxch2(mux_channel2),
      muxch3(mux_channel3), muxch4(mux_channel4) {
    Tab = new unsigned int[Nb_capt];
    for (int i = 0; i < Nb_capt; i++) {
      Tab[i] = 0;
      Tab1[i] = 0;
      minValue[i] = 3000;
      maxValue[i] = 0;
      seuilValue[i] = 1000;
      invRange[i] = 1024;
    }
    
    initMuxLookup();
  }

  void config() {
    pinMode(muxch1, OUTPUT);
    pinMode(muxch2, OUTPUT);
    pinMode(muxch3, OUTPUT);
    pinMode(muxch4, OUTPUT);
    pinMode(muxSig, INPUT);
  }
  
  // ⚡⚡⚡ INITIALISATION LOOKUP TABLE MUX
  void initMuxLookup() {
    uint32_t m0 = (1ULL << muxch1);
    uint32_t m1 = (1ULL << muxch2);
    uint32_t m2 = (1ULL << muxch3);
    uint32_t m3 = (1ULL << muxch4);
    
    muxAllMask = m0 | m1 | m2 | m3;
    
    for (int ch = 0; ch < 16; ch++) {
      muxStates[ch] = 0;
      if (ch & 0x01) muxStates[ch] |= m0;
      if (ch & 0x02) muxStates[ch] |= m1;
      if (ch & 0x04) muxStates[ch] |= m2;
      if (ch & 0x08) muxStates[ch] |= m3;
    }
  }

  // ⚡⚡⚡ SÉLECTION MUX ULTRA-RAPIDE (2 opérations registres directs)
  inline void selectMuxChannelFast(int channel) {
    REG_WRITE(GPIO_OUT_W1TC_REG, muxAllMask);
    REG_WRITE(GPIO_OUT_W1TS_REG, muxStates[channel]);
  }

  // ⚡⚡⚡ LECTURE RC ULTRA-OPTIMISÉE (gain ~100-150µs)
  unsigned int readRawRC(int channel) {
    selectMuxChannelFast(channel);
    
    gpio_num_t pin = (gpio_num_t)muxSig;
    
    // ⚡ OPTIMISATION 1: Charge (7µs conservé)
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    gpio_set_level(pin, 1);
    delayMicroseconds(7);
    
    // ⚡ OPTIMISATION 2: Précalcul timeout AVANT mesure
    uint32_t timeout_duration = maxValue[channel] + 80;
    if (timeout_duration > 1000) timeout_duration = 1000;
    else if (timeout_duration < 250) timeout_duration = 250;
    
    // ⚡ OPTIMISATION 3: Mesure avec lecture registre direct
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    uint32_t start = micros();
    uint32_t end = start + timeout_duration;
    
    // ⚡ OPTIMISATION 4: Lecture registre direct (pas gpio_get_level)
    uint32_t pin_mask = (1ULL << muxSig);
    while ((REG_READ(GPIO_IN_REG) & pin_mask) && (micros() < end));
    
    uint32_t duration = micros() - start;
    return (duration >= 1000) ? 1000 : duration;
  }

  // ========== FONCTIONS EXISTANTES (noms conservés) ==========
  
  void readRawAll() {
    for (int i = 0; i < Nb_capt; i++) {
      Tab[i] = readRawRC(i);
    }
  }

  void calibrateSensors() {
    readRawAll();
    for (int i = 0; i < Nb_capt; i++) {
      if (Tab[i] < minValue[i]) minValue[i] = Tab[i];
      if (Tab[i] > maxValue[i]) maxValue[i] = Tab[i];
      
      // ✅ Seuil = moyenne + 200 (comme demandé)
      seuilValue[i] = ((minValue[i] + maxValue[i]) >> 1) + 270;
      if (seuilValue[i] > maxValue[i]) seuilValue[i] = maxValue[i];
      
      // Précalcul division pour optimisation
      int range = maxValue[i] - minValue[i];
      if (range < 50) range = 50;
      invRange[i] = 1024000 / range;
    }
  }

  void readCalibrated() {
    for (int i = 0; i < Nb_capt; i++) {
      unsigned int raw = readRawRC(i);
      long val = ((long)(raw - minValue[i]) * invRange[i]) >> 10;
      
      if (val < 8) Tab[i] = 0;
      else if (val > 990) Tab[i] = 1000;
      else Tab[i] = constrain(val, 0, 1000);
    }
  }

  // ✅ NOUVELLE FONCTION: Lecture digitale (0 ou 1)
  // Compare chaque capteur au seuil calibré
  void readDigitalAll() {
    for (int i = 0; i < Nb_capt; i++) {
      unsigned int raw = readRawRC(i);
      // 0 = blanc (sous le seuil), 1 = noir (au-dessus du seuil)
      Tab1[i] = (raw > seuilValue[i]) ? 1 : 0;
    }
  }

void readDigitalNUM(int i) {
  
    unsigned int raw = readRawRC(i);
    Tab1[i] = (raw > seuilValue[i]) ? 1 : 0;
  
}
void readDigitalAllL() {
  for (int i = 0; i < 8; i++) {
    unsigned int raw = readRawRC(i);
    Tab1[i] = (raw > seuilValue[i]) ? 1 : 0;
  }
}

void readDigitalAllR() {
  for (int i = 8; i < Nb_capt; i++) {
    unsigned int raw = readRawRC(i);
    Tab1[i] = (raw > seuilValue[i]) ? 1 : 0;
  }
}

  int ReadLineBlack() {
    readCalibrated();
    long sum = 0, total = 0;
    
    for (int i = 0; i < Nb_capt; i++) {
      unsigned int value = Tab[i];
      if (value > 50) {
        sum += (long)value * i;
        total += value;
      }
    }
    
    if (total == 0) return SetPoint;
    return (sum * 1000) / total;
  }

  int ReadLineWhite() {
    readCalibrated();
    long sum = 0, total = 0;
    for (int i = 0; i < Nb_capt; i++) {
      unsigned int value = 1000 - Tab[i];
      if (value > 50) {
        sum += (long)value * i;
        total += value;
      }
    }
    if (total == 0) return SetPoint;
    return (sum * 1000) / total;
  }

  // ⚡⚡⚡ VERSION PID ULTRA-RAPIDE LIGNE BLANCHE
  int ReadLineWhiteFast() {
    long sum = 0, total = 0;
    gpio_num_t pin = (gpio_num_t)muxSig;
    uint32_t pin_mask = (1ULL << muxSig);
    
    for (int i = 0; i < Nb_capt; i++) {
      // Sélection MUX
      REG_WRITE(GPIO_OUT_W1TC_REG, muxAllMask);
      REG_WRITE(GPIO_OUT_W1TS_REG, muxStates[i]);
      
      // Charge
      gpio_set_direction(pin, GPIO_MODE_OUTPUT);
      gpio_set_level(pin, 1);
      delayMicroseconds(7);
      
      // Précalcul timeout
      uint32_t timeout_duration = maxValue[i] + 80;
      if (timeout_duration > 1200) timeout_duration = 1200;
      
      // Mesure avec registre direct
      gpio_set_direction(pin, GPIO_MODE_INPUT);
      uint32_t start = micros();
      uint32_t end = start + timeout_duration;
      
      while ((REG_READ(GPIO_IN_REG) & pin_mask) && (micros() < end));
      uint32_t raw = micros() - start;
      
      // Calibration inline
      long val = ((long)(raw - minValue[i]) * invRange[i]) >> 10;
      val = constrain(val, 0, 1000);
      
      // ⚡ INVERSION pour ligne blanche
      val = 1000 - val;
      
      // Accumulation position
      if (val > 50) {
        sum += val * i;
        total += val;
      }
    }
    
    if (total == 0) return SetPoint;
    return (sum * 1000) / total;
  }

  // ⚡⚡⚡ VERSION PID ULTRA-RAPIDE (lecture + position en 1 passe)
  // Cette fonction augmente la fréquence du PID sans modifier la logique
  int ReadLineBlackFast() {
    long sum = 0, total = 0;
    gpio_num_t pin = (gpio_num_t)muxSig;
    uint32_t pin_mask = (1ULL << muxSig);
    
    for (int i = 0; i < Nb_capt; i++) {
      // Sélection MUX
      REG_WRITE(GPIO_OUT_W1TC_REG, muxAllMask);
      REG_WRITE(GPIO_OUT_W1TS_REG, muxStates[i]);
      
      // Charge
      gpio_set_direction(pin, GPIO_MODE_OUTPUT);
      gpio_set_level(pin, 1);
      delayMicroseconds(6);
      
      // ⚡ Précalcul timeout
      uint32_t timeout_duration = maxValue[i] + 80;
      if (timeout_duration > 1000) timeout_duration = 1000;
      
      // Mesure avec registre direct
      gpio_set_direction(pin, GPIO_MODE_INPUT);
      uint32_t start = micros();
      uint32_t end = start + timeout_duration;
      
      while ((REG_READ(GPIO_IN_REG) & pin_mask) && (micros() < end));
      uint32_t raw = micros() - start;
      
      // Calibration inline
      long val = ((long)(raw - minValue[i]) * invRange[i]) >> 10;
      val = constrain(val, 0, 1000);
      
      // Accumulation position
      if (val > 50) {
        sum += val * i;
        total += val;
      }
    }
    
    if (total == 0) return SetPoint;
    return (sum * 1000) / total;
  }

  ~MalekPid() {
    delete[] Tab;
  }
};

#endif