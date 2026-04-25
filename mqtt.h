#ifndef MQTT_CONFIG_H
#define MQTT_CONFIG_H
#include <WiFi.h>
#include <PubSubClient.h>

// ============================================
// ⚙️ CONFIGURATION WIFI / BROKER
// ============================================
const char* WIFI_SSID = "Redmi Note 14 Pro";
const char* WIFI_PASS = "dbuy3005";
const char* MQTT_SERVER = "10.41.111.2";
const int MQTT_PORT = 1883;

// ============================================
// 📝 NOUVEAUX TOPICS V2V
// ============================================
// LECTURE (Le robot écoute ces topics)
const char* TOPIC_DEMANDE = "V2V/Demande";
const char* TOPIC_A = "V2V/A";
const char* TOPIC_B = "V2V/B";
const char* TOPIC_C = "V2V/C";
const char* TOPIC_D = "V2V/D";
const char* TOPIC_E = "V2V/E";
const char* TOPIC_F = "V2V/F";
const char* TOPIC_G = "V2V/G";

// ECRITURE (Le robot publie sur ces topics)
const char* TOPIC_ETAS    = "V2V/etas";
const char* TOPIC_ID      = "V2V/ID";
const char* TOPIC_ENERGIE = "V2V/niveuax_dergie";
const char* TOPIC_LUMIERE = "V2V/lumaire";
const char* TOPIC_ACCEL   = "V2V/acselleration";

// ============================================
// 📦 VARIABLES GLOBALES DU ROBOT
// ============================================
// Variables de Réception
int rec_Demande = 0;
String vecteurPath = "";
bool nouveauVecteurRecu = false; // Flag pour dire au loop() qu'on a un nouveau chemin

// Variables d'Envoi (Etat du robot)
int  etatActuel = 1;           
String idVoiture = "999"; // Ton ID fixe
int niveauBatterie = 100;
int niveauLumiere = 0;
float acceleration = 0.0;

WiFiClient espClient;
PubSubClient mqttClient(espClient);

#define BAT_PIN 34  // Capteur de niveau de batterie
#define LDR_PIN 36  // Capteur de lumière (Photorésistance)

// ==========================================
// ⏱️ VARIABLES POUR LE CHRONOMÈTRE
// ==========================================
unsigned long tempsPrecedent100 = 0;
unsigned long tempsPrecedent1000 = 0;

// ============================================
// 📥 RÉCEPTION DES MESSAGES (CALLBACK)
// ============================================
// On dit à mqtt.h que ces variables existent dans le fichier principal
extern int A, B, C, D1, E, F, G, H; 

// ============================================
// 📥 FONCTION DE RÉCEPTION (CALLBACK)
// ============================================
void callback(char* topic, byte* payload, unsigned int length) {
  String messageTemp;
  for (int i = 0; i < length; i++) {
    messageTemp += (char)payload[i];
  }
  
  Serial.print("Message recu [");
  Serial.print(topic);
  Serial.print("] : ");
  Serial.println(messageTemp);

  // Met à jour les variables en fonction du topic reçu
  if (String(topic) == TOPIC_DEMANDE) rec_Demande = messageTemp.toInt();
  else if (String(topic) == TOPIC_A) A = messageTemp.toInt();
  else if (String(topic) == TOPIC_B) B = messageTemp.toInt();
  else if (String(topic) == TOPIC_C) C = messageTemp.toInt();
  else if (String(topic) == TOPIC_D) D1 = messageTemp.toInt(); // D1 comme tu l'as nommé !
  else if (String(topic) == TOPIC_E) E = messageTemp.toInt();
  else if (String(topic) == TOPIC_F) F = messageTemp.toInt();
  else if (String(topic) == TOPIC_G) G = messageTemp.toInt();
}

// ============================================
// 🛜 CONNEXION WIFI ET MQTT
// ============================================
void connectWiFi() {
  delay(10);
  Serial.println();
  Serial.print("Connexion à ");
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connecté ! IP: ");
  Serial.println(WiFi.localIP());
}

void mqttConnect() {
  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setCallback(callback);

  while (!mqttClient.connected()) {
    Serial.print("Connexion MQTT...");
    String clientId = "ESP32_Robot_";
    clientId += String(random(0xffff), HEX);

    if (mqttClient.connect(clientId.c_str())) {
      Serial.println(" OK!");
      // S'abonner à tous les topics que le robot doit écouter
      mqttClient.subscribe(TOPIC_DEMANDE);
      mqttClient.subscribe(TOPIC_A);
      mqttClient.subscribe(TOPIC_B);
      mqttClient.subscribe(TOPIC_C);
      mqttClient.subscribe(TOPIC_D);
      mqttClient.subscribe(TOPIC_E);
      mqttClient.subscribe(TOPIC_F);
      mqttClient.subscribe(TOPIC_G);
    } else {
      Serial.print(" Echec, rc=");
      Serial.print(mqttClient.state());
      Serial.println(" (Nouvel essai dans 5s)");
      delay(5000);
    }
  }
}

void mqttLoop() {
  if (!mqttClient.connected()) {
    mqttConnect();
  }
  mqttClient.loop();
}

// ============================================
// 📤 FONCTIONS D'ENVOI (Sur-mesure pour chaque type)
// ============================================
void envoyer(int valeur, const char* topic) {
  char payload[10];
  snprintf(payload, sizeof(payload), "%d", valeur);
  mqttClient.publish(topic, payload);
}

void envoyer(float valeur, const char* topic) {
  char payload[10];
  dtostrf(valeur, 4, 2, payload); // Convertit un float en texte avec 2 décimales
  mqttClient.publish(topic, payload);
}

void envoyer(char valeur, const char* topic) {
  char payload[2] = {valeur, '\0'};
  mqttClient.publish(topic, payload);
}

void envoyer(String valeur, const char* topic) {
  mqttClient.publish(topic, valeur.c_str());
}

// Modifie la fonction d'envoi périodique pour inclure l'ID


#endif