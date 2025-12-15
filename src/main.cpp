#include <Arduino.h> 

#include "esp_wpa2.h"  

#include <PubSubClient.h>  

#include <WiFi.h> 

#include <U8g2lib.h> 

U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, /* reset=*/ U8X8_PIN_NONE); 

 

// PINS 

const int PIN_VOLTAGE = 36;  

const int PIN_CURRENT = 39;  

// PARAMETRES DE CALIBRATION (A ajuster avec un multimètre !) 

// Facteur = (Valeur Réelle / Valeur Lue par l'ADC) 

// Ces valeurs sont des exemples, il faut calibrer une fois le montage fait. 

float VOLTAGE_SCALE = 0.1235; // Exemple : convertit lecture brute en Volts réels 

float CURRENT_SCALE = 0.0158; // Exemple : convertit lecture brute en Ampères réels 

 

// Configuration de l'échantillonnage 

const int SAMPLE_WINDOW_MS = 200; // Durée d'échantillonnage (200ms = 10 cycles 

 

 

// ================= WIFI EDUROAM ================= 

#define EAP_IDENTITY  "MAIL" 

#define EAP_USERNAME  "MAIL" 

#define EAP_PASSWORD  "MDP"  

const char* ssid = "eduroam";  

 

#define CONNECTION_TIMEOUT 20  

 

// ================= CONFIG MQTT NODE-RED ================= 

const char* mqtt_server = "IP";  

const int   mqtt_port   = 1883; 

const char* mqtt_topic  = "capteur/puissance"; 

 

WiFiClient espClient; 

PubSubClient client(espClient); 

 

// ================= FONCTIONS ================= 

 

void get_network_info(){ 

  if(WiFi.status() == WL_CONNECTED) { 

      Serial.print("[*] SSID : "); Serial.println(ssid); 

      Serial.print("[+] IP : "); Serial.println(WiFi.localIP()); 

  } 

} 

 

// Fonction pour se reconnecter au MQTT si ça coupe 

 

 void reconnect() { 

 while (!client.connected()) { 

    Serial.print("Connexion au MQTT..."); 

  // ID Aléatoire pour éviter les conflits 

    String clientId = "ESP32-" + String(random(0xffff), HEX); 

     

    if (client.connect(clientId.c_str())) { 

      Serial.println("Connecté !"); 

    } else { 

      Serial.print("Echec, rc="); 

      Serial.print(client.state()); 

      Serial.println(" nouvel essai dans 5s"); 

      delay(5000); 

    } 

  } 

} 

 

 

void setup() { 

  Serial.begin(9600); 

  delay(1000); // Petite pause de sécurité 

 

  // --- CONFIGURATION ADC (TRES IMPORTANT POUR LA PRECISION) --- 

  analogReadResolution(12);       // 0 à 4095 

  analogSetAttenuation(ADC_11db); // Lecture jusqu'à 3.3V 

  pinMode(PIN_VOLTAGE, INPUT); 

  pinMode(PIN_CURRENT, INPUT); 

 

// OLED 

  oled.begin(); 

  oled.clearBuffer(); 

  oled.setFont(u8g2_font_ncenB08_tr); 

  oled.drawStr(0, 20, "Wattmetre ESP32"); 

  oled.drawStr(0, 40, "Initialisation..."); 

  oled.sendBuffer(); 

 

  // --- CONNEXION EDUROAM --- 

  Serial.print(F("Connexion a : ")); Serial.println(ssid); 

   

  WiFi.disconnect(true);  

  WiFi.mode(WIFI_STA);    

 

  esp_wifi_sta_wpa2_ent_set_identity((uint8_t *)EAP_IDENTITY, strlen(EAP_IDENTITY)); 

  esp_wifi_sta_wpa2_ent_set_username((uint8_t *)EAP_USERNAME, strlen(EAP_USERNAME)); 

  esp_wifi_sta_wpa2_ent_set_password((uint8_t *)EAP_PASSWORD, strlen(EAP_PASSWORD)); 

  esp_wifi_sta_wpa2_ent_enable(); 

 

  WiFi.begin(ssid); 

 

  int counter = 0; 

  while(WiFi.status() != WL_CONNECTED){ 

    delay(500); 

    Serial.print("."); 

    counter++; 

    if(counter >= CONNECTION_TIMEOUT * 2){  

      Serial.println("\nEchec connexion -> Reboot"); 

      ESP.restart(); 

    } 

  } 

 

  Serial.println("\n✅ Connecté au WiFi !"); 

  get_network_info(); 

 

  // --- INIT MQTT --- 

  client.setServer(mqtt_server, mqtt_port); 

  Serial.println("Initialisation terminée."); 

 

 

} 

 

void loop() { 

  // 1. GESTION MQTT (Connexion & Maintien) 

  if (!client.connected()) { 

    reconnect(); 

  } 

  client.loop();  

 

  // 2. INITIALISATION VARIABLES 

  double sumV2 = 0; 

  double sumI2 = 0; 

  double sumP = 0; 

  int sampleCount = 0; 

 

  unsigned long startMillis = millis(); 

 

  // 3. BOUCLE D'ACQUISITION (200ms pour couvrir plusieurs cycles 50Hz) 

  while (millis() - startMillis < SAMPLE_WINDOW_MS) { 

 

    int rawV = analogRead(PIN_VOLTAGE); 

    int rawI = analogRead(PIN_CURRENT); 

 

    // Retrait de l'offset DC (environ 2048 pour 12 bits) 

    double v_inst = (rawV - 1516);  

    double i_inst = (rawI - 1769); 

 

    // Sommes des carrés (pour RMS) et du produit (pour Active) 

    sumV2 += v_inst * v_inst; 

    sumI2 += i_inst * i_inst; 

    sumP  += v_inst * i_inst; 

 

    sampleCount++; 

  } 

 

  // 4. CALCULS PHYSIQUES 

  double meanV2 = sumV2 / sampleCount; 

  double meanI2 = sumI2 / sampleCount; 

  double meanP  = sumP  / sampleCount; 

 

  // Calcul RMS : Racine de la Moyenne des Carrés 

  double V_RMS = sqrt(meanV2) * VOLTAGE_SCALE; 

  double I_RMS = sqrt(meanI2) * CURRENT_SCALE; 

   

  // Puissance Active (P) en Watts 

  double P_Active = meanP * VOLTAGE_SCALE * CURRENT_SCALE;  

  if (P_Active < 0) P_Active = 0; // Filtre bruit à vide 

 

  // Puissance Apparente (S) en VA = V_RMS * I_RMS 

  double S_Apparent = V_RMS * I_RMS; 

 

  // Puissance Réactive (Q) en VAR 

  // Q = racine(S² - P²) 

  double term = (S_Apparent * S_Apparent) - (P_Active * P_Active); 

  double Q_Reactive = 0; 

  if (term > 0) { 

    Q_Reactive = sqrt(term); 

  } 

 

  // Facteur de puissance (Cos Phi) 

  double cosPhi = 0; 

  if (S_Apparent > 0) cosPhi = P_Active / S_Apparent; 

 

  // 5. AFFICHAGE SERIE (Pour vérifier sur PC) 

  Serial.println("--- MESURES ---"); 

  Serial.printf("V_RMS : %.2f V | I_RMS : %.2f A \n", V_RMS, I_RMS); 

  Serial.printf("P : %.2f W | S : %.2f VA | Q : %.2f VAR\n", P_Active, S_Apparent, Q_Reactive); 

 

  // --- AFFICHAGE OLED --- 

  oled.clearBuffer(); 

  oled.setFont(u8g2_font_6x10_tr); 

 

  char str1[26]; 

  char str2[26]; 

  char str3[26]; 

 

  sprintf(str1, "P: %.2f W",  P_Active); 

  sprintf(str2, "S: %.2f VA", S_Apparent); 

  sprintf(str3, "Q: %.2f VAR", Q_Reactive); 

 

  oled.drawStr(0, 15, str1); 

  oled.drawStr(0, 30, str2); 

  oled.drawStr(0, 45, str3); 

 

  oled.sendBuffer(); 

 

  delay(500); 

  // 6. CREATION DU JSON & ENVOI MQTT 

  // Structure : {"tension_rms": 230.10, "courant_rms": 1.50, "active": 300.00, ...} 

  String payload = "{"; 

  payload += "\"tension_rms\": " + String(V_RMS, 2) + ","; 

  payload += "\"courant_rms\": " + String(I_RMS, 2) + ","; 

  payload += "\"active\": " + String(P_Active, 2) + ",";     // P 

  payload += "\"apparente\": " + String(S_Apparent, 2) + ","; // S 

  payload += "\"reactive\": " + String(Q_Reactive, 2) + ",";  // Q 

  payload += "\"cosphi\": " + String(cosPhi, 2); 

  payload += "}"; 

 

  // Conversion String -> Char array nécessaire pour PubSubClient 

 char attributes[300]; 

payload.toCharArray(attributes, 300); 

 

  // Envoi 

  client.publish(mqtt_topic, attributes); 

  Serial.println(">> Données envoyées MQTT"); 

 

  // Pause d'une seconde avant la prochaine mesure 

  delay(1000);  

} 

 

 