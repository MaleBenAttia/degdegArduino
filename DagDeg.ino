#include "mqtt.h"
#include "farhoud.h"
#include "dir.h"

// Déclaration des variables globales
int A, B, C, D1, E, F, G, H;

// ==========================================
// 🌟 BROCHES POUR LES CAPTEURS V2X
// ==========================================

bool enTraitement = false;

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Configuration des broches moteurs et PID
  pid.config();
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(led, INPUT);

  A = 0;
  B = 0;
  C = 0;
  D1 = 0;
  E = 0;
  F = 0;
  G = 0;
  H = 0;
  z = 0;

  // Précalcul GPIO
  in1_mask = (1ULL << IN1);
  in2_mask = (1ULL << IN2);
  in3_mask = (1ULL << IN3);
  in4_mask = (1ULL << IN4);
  motors_all_mask = in1_mask | in2_mask | in3_mask | in4_mask;

  // ✅ ORDRE CRITIQUE : I2C D'ABORD !
  I2CMPU.begin(21, 22, 400000);
  delay(100);
  setupMPU();
  delay(100);

  // Initialisation de l'écran OLED
  u8g2.begin();
  allumerOLED();
  afficherTexte("Frhoud 7adher :)", 2);

  // Petit test moteur
  //forward_brake_fast(80, 80);
  while (LED == 0)
    ;  // Attente de l'appui sur le bouton
  delay(500);

  // Séquence LED
  pinMode(led, OUTPUT);
  for (int i = 0; i < 4; i++) {
    afficherTexte1(i, 2);
    digitalWrite(led, 1);
    delay(500);
    digitalWrite(led, 0);
    delay(500);
  }

  // ==========================================================
  // 🛑 DÉBUT DE LA CALIBRATION (COMMENTÉE POUR LE TEST MQTT)
  // ==========================================================

  Serial.println("=== Calibration ===");

  for (int i = 0; i < 450; i++) {
    pid.calibrateSensors();
    delay(10);
  }

  // ✅ TEST MODE DIGITAL
  pinMode(led, INPUT);
  while (LED == 0) {
    afficherBarresCapteurs(3);
  }
  delay(1000);

  pinMode(led, INPUT);

  while (LED == 0) {
    afficherBarresCapteurs(1);
  }
  Serial.println("Calibration OK!");
  delay(1000);

  // ==========================================================
  // 🛑 FIN DE LA CALIBRATION COMMENTÉE
  // ==========================================================

  // 🛜 CONNEXION WIFI ET BROKER MQTT
  connectWiFi();
  mqttConnect();

  // Fin du setup
  afficherTexte("Test MQTT Pret", 2);
  while (LED == 0) {}  // Attente d'un dernier clic pour lancer la boucle

  eteindreOLED();
  delay(150);
  initMPU_PID(245, 255, 0.7);
  forward_brake_fast(0, 0);

  // Envoi des états initiaux au broker
  envoyer(etatActuel, TOPIC_ETAS);
  envoyer(0, TOPIC_DEMANDE);
  t = millis();
  pinMode(led, OUTPUT);
  rec_Demande = 0;
  A = 4;
  B = 7;
  C = 8;
  D1 = 9;
  E = 6;
  F = 2;
  G = 0;
  H = 0;
  z = 0;

  Serial.println("1");
}

void loop() {
  mqttLoop();
  envoyerDonnees200ms();

  // ICI TON AJOUT :
  if (etatActuel == 1 && rec_Demande == 1) {
    Serial.println("Ca");

    if (z == 0 && (A == 4 || A == 3)) {
      Serial.println("C1");
      if (A == 4) {
        Serial.println("Ca12");
        DE1A4();
      } else if (A == 3) {
        DE1A3();
      }
      z++;
    }

    if (z == 1 && (B == 7 || B == 8)) {
      if (B == 7) {
        DE4A7();
      } else if (B == 8) {
        DE3A8();
      }
      z++;
    }

    if (z == 2 && (C == 2 || C == 8 || C == 9)) {
      mqttLoop();
      if (C == 8) {
        DE7A8();

      } else if (C == 9) {
        DE8A9();

      } else if (C == 2) {
        DE7A2();
      }
      z++;
    }
    if (z == 3 && (D1 == 9 || D1 == 6 || D1 == 0)) {
      if (D1 == 9) {
        DE8A9();
        z++;
      } else if (D1 == 6) {
        DE9A6();
        z++;
      } else if (D1 == 0) {
        forward_brake_fast(-40, -40);
        delay(20);
        OFF;
        rec_Demande = 0;
        envoyer(0, TOPIC_DEMANDE);
        z = 0;
        etatActuel = 2;
      }
    }

    if (z == 4 && (E == 6 || E == 2)) {
      if (E == 6) {
        DE9A6();
      } else if (E == 2) {
        DE6A2();
      }
      z++;
    }

    if (z == 5 && (F == 2 || F == 0)) {
      if (F == 2) {
        DE6A2();
        z++;
      } else if (F == 0) {
        forward_brake_fast(-40, -40);
        delay(20);
        OFF;
        z = 0;
        etatActuel = 2;
        rec_Demande = 0;
        envoyer(0, TOPIC_DEMANDE);
      }
    }

    if (z == 6 && G == 0) {
      forward_brake_fast(-40, -40);
      delay(20);
      OFF;
      etatActuel = 2;
      z = 0;
      rec_Demande = 0;
      envoyer(0, TOPIC_DEMANDE);
    }
  }
}

void envoyerDonnees200ms() {
  unsigned long tempsActuel = millis();
  if (tempsActuel - tempsPrecedent100 >= 200) {
    tempsPrecedent100 = tempsActuel;

    // Envoi de l'ID
    envoyer(idVoiture, TOPIC_ID);

    // --- 1. ENVOI DE L'ACCÉLÉRATION TOTALE (Adapté à ta biblio farhoud.h) ---
    // Cette fonction (définie dans farhoud.h) lit le capteur et calcule gForceX, gForceY, gForceZ
    recordAccelRegisters();

    // Calcul de l'accélération totale avec tes variables globales
    float accTotal = sqrt(pow(gForceX, 2) + pow(gForceY, 2) + pow(gForceZ, 2));
    envoyer(accTotal, TOPIC_ACCEL);

    // --- 2. ENVOI DE LA BATTERIE (Mappée en % de 0 à 100) ---
    int rawBat = analogRead(BAT_PIN);
    int pourcentageBat = map(rawBat, 0, 2600, 0, 100);
    pourcentageBat = constrain(pourcentageBat, 0, 100);  // Sécurité
    envoyer(pourcentageBat, TOPIC_ENERGIE);

    // --- 3. ENVOI DE LA LUMIÈRE (Fausse donnée à cause du court-circuit) ---
    envoyer(500, TOPIC_LUMIERE);  // Fixe à 500 Lux

    // Envoi de l'état
    envoyer(etatActuel, TOPIC_ETAS);
  }
}