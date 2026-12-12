#include <WiFi.h>
#include <NimBLEDevice.h>

// 1. Service Nordic UART
#define SERVICE_UUID_NORDIC    "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_UUID_NORDIC_RX    "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_UUID_NORDIC_TX    "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// 2. Service HM-10 (pour BLE Joystick)
#define SERVICE_UUID_HM10      "0000FFE0-0000-1000-8000-00805F9B34FB"
#define CHAR_UUID_HM10_RXTX    "0000FFE1-0000-1000-8000-00805F9B34FB"

// Broches L298N adaptées à l'ESP32-C3 Mini
const int ENA = 0;
const int IN1 = 1;
const int IN2 = 2;
const int IN3 = 3;
const int IN4 = 5;
const int ENB = 6;

// Paramètres PWM
const int freq = 30000;
const int pwmResolution = 8;
int vitesse = 190;

// Broches Capteur Ultrason HC-SR04
const int TRIG_PIN = 7;
const int ECHO_PIN = 10;

long duree;
int distanceCm = 100;
bool obstacleDetecte = false;
unsigned long dernierCheckUltrason = 0;

// Sécurité d'arrêt automatique en mode manuel
unsigned long dernierSignalBLE = 0;
bool pilotageBLEActif = false;

// Variables du Mode Évitement d'Obstacles Automatique
bool modeAuto = false;
int etapeAuto = 0;
unsigned long timerAuto = 0;
bool tournerADroite = true;

// Fonctions Moteurs
void mettreAJourPWM() {
  if (digitalRead(IN1) == HIGH || digitalRead(IN2) == HIGH || 
      digitalRead(IN3) == HIGH || digitalRead(IN4) == HIGH) {
    ledcWrite(ENA, vitesse);
    ledcWrite(ENB, vitesse);
  }
}

void stopMoteurs() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  ledcWrite(ENA, 0); ledcWrite(ENB, 0);
}

void avancer() {
  if (obstacleDetecte && !modeAuto) { stopMoteurs(); return; }
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  ledcWrite(ENA, vitesse); ledcWrite(ENB, vitesse);
}

void reculer() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  ledcWrite(ENA, vitesse); ledcWrite(ENB, vitesse);
}

void gauche() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  ledcWrite(ENA, vitesse); ledcWrite(ENB, vitesse);
}

void droite() {
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  ledcWrite(ENA, vitesse); ledcWrite(ENB, vitesse);
}

void executerCommande(char cmd) {
  switch (cmd) {
    case 'F': case 'f': modeAuto = false; avancer(); break;
    case 'B': case 'b': modeAuto = false; reculer(); break;
    case 'L': case 'l': modeAuto = false; gauche(); break;
    case 'R': case 'r': modeAuto = false; droite(); break;

    case 'S': case 's':
      modeAuto = false;
      stopMoteurs();
      break;

    case 'C': case 'c': case 'O': case 'o': case 'M': case 'm':
      modeAuto = !modeAuto;
      etapeAuto = 0;
      if (!modeAuto) stopMoteurs();
      break;

    case 'T': case 't': case 'A': case 'a': case '+':
      vitesse = min(255, vitesse + 25);
      mettreAJourPWM();
      break;

    case 'X': case 'x': case 'D': case 'd': case '-':
      vitesse = max(100, vitesse - 25);
      mettreAJourPWM();
      break;

    case '0': case '1': case '2': case '3': case '4':
    case '5': case '6': case '7': case '8': case '9':
      vitesse = map(cmd - '0', 0, 9, 100, 255);
      mettreAJourPWM();
      break;
  }
}

class MyCallbacks: public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *pCharacteristic, NimBLEConnInfo& connInfo) override {
    std::string rx = pCharacteristic->getValue();
    if (rx.length() == 0) return;

    char cmd = rx[0];
    if (cmd == 'F' || cmd == 'f' || cmd == 'B' || cmd == 'b' || 
        cmd == 'L' || cmd == 'l' || cmd == 'R' || cmd == 'r') {
      dernierSignalBLE = millis();
      pilotageBLEActif = true;
    } else if (cmd == 'S' || cmd == 's') {
      pilotageBLEActif = false;
    }

    executerCommande(cmd);
  }
};

class MyServerCallbacks: public NimBLEServerCallbacks {
  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
    modeAuto = false;
    stopMoteurs();
    pilotageBLEActif = false;
    NimBLEDevice::startAdvertising();
  }
};

void verifierObstacle() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Timeout augmenté à 30 ms (environ 5 mètres max)
  duree = pulseIn(ECHO_PIN, HIGH, 30000);
  
  if (duree > 0) {
    distanceCm = duree * 0.034 / 2;
    Serial.printf("Distance capteur : %d cm\n", distanceCm);
    
    int seuil = modeAuto ? 25 : 20;
    if (distanceCm < seuil) {
      if (!obstacleDetecte) {
        obstacleDetecte = true;
        if (!modeAuto && digitalRead(IN1) == LOW && digitalRead(IN2) == HIGH && digitalRead(IN3) == HIGH) {
          stopMoteurs();
        }
      }
    } else {
      obstacleDetecte = false;
    }
  } else {
    // Si duree == 0, l'ESP32 ne reçoit aucun retour sur ECHO
    Serial.println("Capteur : aucun echo recu (verifiez VCC 5V ou ECHO)");
  }
}


void gererModeAutonome() {
  if (etapeAuto == 0) {
    if (obstacleDetecte) {
      stopMoteurs();
      etapeAuto = 1;
      timerAuto = millis();
    } else {
      avancer();
    }
  } 
  else if (etapeAuto == 1) {
    reculer();
    if (millis() - timerAuto > 350) {
      etapeAuto = 2;
      timerAuto = millis();
    }
  } 
  else if (etapeAuto == 2) {
    if (tournerADroite) droite();
    else gauche();

    if (millis() - timerAuto > 450) {
      tournerADroite = !tournerADroite;
      etapeAuto = 0;
    }
  }
}

void setup() {
  Serial.begin(115200);

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  ledcAttachChannel(ENA, freq, pwmResolution, 0);
  ledcAttachChannel(ENB, freq, pwmResolution, 1);
  stopMoteurs();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  NimBLEDevice::init("Voiture_C3_BLE");
  NimBLEServer *pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  MyCallbacks *sharedCallbacks = new MyCallbacks();

  NimBLEService *pServiceHM10 = pServer->createService(SERVICE_UUID_HM10);
  NimBLECharacteristic *pCharHM10 = pServiceHM10->createCharacteristic(
    CHAR_UUID_HM10_RXTX,
    NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR | NIMBLE_PROPERTY::NOTIFY
  );
  pCharHM10->setCallbacks(sharedCallbacks);
  pServiceHM10->start();

  NimBLEService *pServiceNordic = pServer->createService(SERVICE_UUID_NORDIC);
  NimBLECharacteristic *pCharNordicRx = pServiceNordic->createCharacteristic(
    CHAR_UUID_NORDIC_RX,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
  );
  pCharNordicRx->setCallbacks(sharedCallbacks);
  pServiceNordic->createCharacteristic(CHAR_UUID_NORDIC_TX, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  pServiceNordic->start();

  NimBLEAdvertising *pAdvertising = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData advData;
  advData.setName("Voiture_C3_BLE");
  advData.setCompleteServices(NimBLEUUID(SERVICE_UUID_HM10));
  advData.setFlags(0x06);
  pAdvertising->setAdvertisementData(advData);
  pAdvertising->start();
}

void loop() {
  if (millis() - dernierCheckUltrason > 60) {
    dernierCheckUltrason = millis();
    verifierObstacle();
  }

  if (modeAuto) {
    gererModeAutonome();
  } else {
    if (pilotageBLEActif && (millis() - dernierSignalBLE > 250)) {
      stopMoteurs();
      pilotageBLEActif = false;
    }
  }
}

