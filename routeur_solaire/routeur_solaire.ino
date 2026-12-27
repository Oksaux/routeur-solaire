/*
  ⚠ Montage raccordé au 230 V : à réaliser par une personne compétente, circuit protégé
  par un différentiel 30 mA. Utilisation à vos risques. Licence AGPL-3.0, sans garantie.

  Routeur solaire — ESP32-C6 + dimmer RobotDyn 40 A + OLED SH1106 0,96" + encodeur EC11
  -------------------------------------------------------------------------------
  Lit la puissance réseau (soutirage / injection) dans Home Assistant et règle
  le dimmer pour envoyer le surplus dans le chauffe-eau.

  Arduino IDE 2.x, carte « ESP32C6 Dev Module », core ESP32 version 3.x
  Bibliothèques : U8g2 (olikraus), ArduinoJson 7 (Benoit Blanchon)
                  + OneWire et DallasTemperature si TEMP_MODE = TEMP_DS18B20

  Câblage : voir docs/dossier_routeur.html
    Z-C → GPIO11   DIM → GPIO10   TEMP → GPIO3   FAN → GPIO6   CUR → GPIO2 (direct, pont intégré au dimmer)
    OLED SDA → GPIO23  SCL → GPIO22
    Encodeur TRA → GPIO18  TRB → GPIO19  PSH → GPIO20   CON → GPIO21   BAK → GPIO1
*/

#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <Preferences.h>
#include <time.h>
#include <ArduinoOTA.h>
#include <WebServer.h>
#include <HTTPUpdateServer.h>
#include <Update.h>

#if !__has_include("secrets.h")
#error "Copie secrets.exemple.h en secrets.h et remplis tes identifiants"
#endif
#include "secrets.h"

#define FW_VERSION "2026-12-08b"

// =====================================================================
//  CONFIGURATION — à adapter
// =====================================================================

// --- Wi-Fi ---
// Identifiants, adresse et jeton : dans secrets.h (copie de secrets.exemple.h, jamais envoyé sur git)

// --- Home Assistant ---
// Jeton : HA → ton profil → onglet Sécurité → « Jetons d'accès longue durée »
// Entité : HA → Outils de développement → États → chercher le capteur de l'arrivée
const char* HA_ENTITY = "sensor.VOTRE_COMPTEUR_puissance_reseau";     // ex. compteur EcoFlow Smart Meter
// true si le capteur affiche une valeur POSITIVE quand la maison SOUTIRE au réseau
const bool  GRID_IMPORT_POSITIVE = true;
const uint32_t HA_PERIOD_MS  = 1000;    // fréquence de lecture
const uint32_t HA_TIMEOUT_MS = 15000;   // sans valeur fraîche → routage coupé
const uint32_t HA_PUSH_MS    = 5000;    // envoi de l'état du routeur vers HA (sensor.routeur_*)

// --- Batterie EcoFlow ---
// 1) Une décharge de la batterie est comptée comme du soutirage : le routeur n'envoie
//    plus jamais l'énergie de la batterie dans le ballon.
// 2) Priorité batterie sur le surplus solaire : tant que SOC < BATT_PRIO_SOC, la consigne
//    réseau devient −BATT_PRIO_W (léger export). La batterie, qui régule à 0 W, garde
//    donc le surplus ; le routeur ne prend que ce qu'elle ne peut pas absorber.
const char* HA_BATT_ENTITY = "sensor.VOTRE_BATTERIE_puissance_batterie";  // >0 charge, <0 décharge ; sans batterie : laisser tel quel
const char* HA_SOC_ENTITY  = "sensor.VOTRE_BATTERIE_soc_batterie";
const bool  BATT_CHARGE_POSITIVE = true;
const float BATT_PRIO_SOC  = 93;        // % — au-dessus, la batterie est considérée pleine
const float BATT_PRIO_W    = 60;        // W d'export toléré pendant la priorité batterie
const uint32_t BATT_TIMEOUT_MS = 60000; // valeur batterie plus vieille → ignorée

// --- Mise à jour par Wi-Fi ---
// Navigateur : http://<IP du routeur>/update  (utilisateur admin)  — ou arduino-cli en réseau
const char* OTA_HOSTNAME = "routeur-solaire";

// --- Charge ---
const float LOAD_W_NOMINAL = 1900;      // chauffe-eau : 8,2 A mesurés à 100 % → ≈ 1,9 kW réels (plaque 1,6 kW)
const float MAINS_V        = 230;

// --- Marche forcée (eau chaude garantie les jours sans soleil) — en mode AUTO ---
// Le compteur d'énergie du ballon (solaire + forcé) repart de zéro chaque jour à RAZ_ENERGIE.
// Pendant une plage active, si ce compteur est sous la cible → chauffe à 100 % jusqu'à la
// cible, ou jusqu'à ce que le thermostat du ballon coupe (plus de courant pendant 90 s).
// Dans HA : input_boolean.routeur_marche_forcee (on = 100 % immédiat)
//           input_number.routeur_energie_cible (kWh, remplace ENERGIE_CIBLE_KWH si présent)
const float ENERGIE_CIBLE_KWH = 6.0;
#define HM(h, m) ((h) * 60 + (m))
struct Plage { uint16_t debut, fin; bool active; };     // minutes depuis minuit, heure locale
const Plage PLAGES_FORCE[] = {
  { HM(2, 8),   HM(7, 8),   true  },    // heures creuses de nuit
  { HM(12, 38), HM(15, 38), false },    // heures creuses de midi (désactivée : le solaire d'abord)
};
const uint16_t RAZ_ENERGIE   = HM(7, 8);                 // fin des HC de nuit
const char*    TZ_FRANCE     = "CET-1CEST,M3.5.0,M10.5.0/3";
const uint32_t BALLON_CHAUD_MS = 90000;                  // 100 % sans courant pendant 90 s → thermostat coupé (il cycle ~1 min ON/1-2 min OFF une fois chaud)

// --- Limite de soutirage réseau pendant la marche forcée ---
// Chauffe forcée + charge de la batterie + autre appareil peuvent faire sauter le disjoncteur.
// En marche forcée, le ballon ne prend plus que ce qui reste sous LIMITE_RESEAU_W.
// Dans HA : input_number.routeur_limite_reseau (W, remplace LIMITE_RESEAU_W si présent)
const float LIMITE_RESEAU_W   = 3000;
const float LIMITE_GAIN_BAS   = 1.0;    // dépassement → on retire tout l'excès d'un coup
const float LIMITE_GAIN_HAUT  = 0.3;    // marge → on remonte doucement
const float FORCE_MIN_DETECT  = 0.3;    // sous 30 % de sortie, pas de détection « ballon chaud »

// --- Régulation (mode AUTO) ---
// À chaque nouvelle mesure : puissance routée -= GAIN × (réseau − consigne)
const float REG_GAIN = 0.5;             // 0,3 = plus doux, 0,8 = plus nerveux

// --- Sonde de température du dimmer ---
#define TEMP_NTC      1
#define TEMP_DS18B20  2
#define TEMP_MODE     TEMP_NTC          // ← changer selon la mesure au multimètre
// Si NTC : thermistance + résistance fixe sur la carte du dimmer
const float NTC_R25     = 10000;        // résistance à 25 °C
const float NTC_BETA    = 3950;
const float NTC_RFIXED  = 10000;        // résistance fixe du pont
const bool  NTC_TO_GND  = true;         // true : NTC entre TEMP et GND (la tension baisse quand ça chauffe)
const float NTC_VREF_MV = 3300;         // tension du pont = VCC du dimmer

// --- Capteur de courant du dimmer ---
const float CUR_DIVIDER  = 2.5 / 1.51;   // pont intégré au dimmer (~10k/15k) : 2,5 V capteur → 1,51 V mesuré sur CUR ; CUR câblé en direct sur GPIO2
const float CUR_MV_PER_A = 40;          // CC6920SO-50A (5 V) ≈ 40 mV/A — à affiner à la bouilloire

// --- Sécurité thermique (radiateur du triac) ---
const float TEMP_FAN_ON   = 45;         // °C ventilateur ON
const float TEMP_FAN_OFF  = 40;         // °C ventilateur OFF
const float TEMP_RESUME   = 60;         // °C reprise après coupure
// la température de coupure se règle dans le menu (défaut 70 °C)

// --- Détails matériels ---
const bool     FAN_ACTIVE_HIGH = true;
const bool     ENC_REVERSE     = false; // inverser le sens du bouton rotatif
const uint32_t HALF_PERIOD_US  = 10000; // 50 Hz
const uint32_t GATE_PULSE_US   = 200;   // largeur d'impulsion gâchette
const uint32_t DELAY_MIN_US    = 400;   // retard mini après Z-C (pleine puissance)
const uint32_t DELAY_MAX_US    = 9400;  // retard maxi (puissance mini)

// =====================================================================
//  BROCHES
// =====================================================================
#define PIN_SDA      23
#define PIN_SCL      22
#define PIN_ENC_A    18
#define PIN_ENC_B    19
#define PIN_ENC_SW   20
#define PIN_BTN_CON  21
#define PIN_BTN_BAK   1
#define PIN_ZC       11   // adapter à ton câblage
#define PIN_DIM      10   // adapter à ton câblage
#define PIN_TEMP      3
#define PIN_FAN       6
#define PIN_CUR       2

#if TEMP_MODE == TEMP_DS18B20
  #include <OneWire.h>
  #include <DallasTemperature.h>
  OneWire oneWire(PIN_TEMP);
  DallasTemperature ds(&oneWire);
#endif

U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
Preferences prefs;

// =====================================================================
//  COMMANDE DU TRIAC (interruptions)
// =====================================================================
hw_timer_t*        gateTimer   = nullptr;
volatile uint32_t  gateDelayUs = 0;      // 0 = triac jamais amorcé
volatile uint8_t   gatePhase   = 0;
volatile uint32_t  lastZcUs    = 0;
volatile uint32_t  zcCount     = 0;

void ARDUINO_ISR_ATTR onGateTimer() {
  if (gatePhase == 0) {
    digitalWrite(PIN_DIM, HIGH);
    gatePhase = 1;
    timerWrite(gateTimer, 0);
    timerAlarm(gateTimer, GATE_PULSE_US, false, 0);
  } else {
    digitalWrite(PIN_DIM, LOW);
  }
}

void ARDUINO_ISR_ATTR onZeroCross() {
  uint32_t t = micros();
  if (t - lastZcUs < 5000) return;       // anti-rebond (2 passages par période)
  lastZcUs = t;
  zcCount++;
  digitalWrite(PIN_DIM, LOW);
  uint32_t d = gateDelayUs;
  if (d == 0) return;
  gatePhase = 0;
  timerWrite(gateTimer, 0);
  timerAlarm(gateTimer, d, false, 0);
}

// Fraction de puissance (0..1) → retard d'amorçage, pour une charge résistive :
// P/Pmax = 1 − α/π + sin(2α)/(2π)
uint32_t fractionToDelay(float f) {
  if (f <= 0.005f) return 0;
  if (f >= 0.995f) return DELAY_MIN_US;
  float lo = 0, hi = PI;
  for (int i = 0; i < 24; i++) {
    float m = (lo + hi) / 2;
    float p = 1 - m / PI + sinf(2 * m) / (2 * PI);
    if (p > f) lo = m; else hi = m;
  }
  uint32_t d = (uint32_t)(lo / PI * HALF_PERIOD_US);
  return constrain(d, DELAY_MIN_US, DELAY_MAX_US);
}

// =====================================================================
//  ENCODEUR ET BOUTONS
// =====================================================================
volatile int32_t encCount = 0;
volatile uint8_t encState = 0;

void ARDUINO_ISR_ATTR onEncoder() {
  static const int8_t T[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
  uint8_t s = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  encCount += T[(encState << 2) | s];
  encState = s;
}

int readEncoderSteps() {               // crans depuis le dernier appel
  static int32_t last = 0;
  noInterrupts(); int32_t c = encCount; interrupts();
  int steps = (c - last) / 4;           // EC11 : 4 transitions par cran
  last += steps * 4;
  return ENC_REVERSE ? -steps : steps;
}

struct Button {
  uint8_t pin; bool last = true; uint32_t t = 0;
  bool pressed() {                      // vrai une fois à l'appui
    bool v = digitalRead(pin);
    if (v != last && millis() - t > 30) {
      t = millis(); last = v;
      return v == LOW;
    }
    return false;
  }
};
Button btnPush{PIN_ENC_SW}, btnCon{PIN_BTN_CON}, btnBak{PIN_BTN_BAK};

// =====================================================================
//  ÉTAT
// =====================================================================
enum Mode : uint8_t { MODE_AUTO, MODE_MANU, MODE_OFF };
const char* MODE_NAMES[] = {"AUTO", "MANUEL", "ARRÊT"};

uint8_t mode      = MODE_AUTO;
int     manuPct   = 0;          // %
int     targetW   = 0;          // consigne réseau (W) : 0 = ni injection ni soutirage
int     tempCut   = 70;         // °C

volatile float    gridW     = 0;     // >0 soutirage, <0 injection
volatile uint32_t gridT     = 0;     // millis() de la dernière valeur valide
volatile uint32_t gridSeq   = 0;     // incrémenté à chaque nouvelle valeur
volatile float    battW     = 0;     // >0 charge, <0 décharge
volatile uint32_t battT     = 0;
volatile float    battSoc   = NAN;
volatile uint32_t battSocT  = 0;
volatile bool     otaActive = false;   // mise à jour en cours → triac coupé
volatile uint32_t otaT      = 0;
uint32_t          gridSeqDone = 0;

float  routedW    = 0;          // consigne de puissance routée (mode AUTO)
float  outFrac    = 0;          // fraction appliquée au triac
float  tempC      = NAN;
bool   tempFault  = false;
bool   overheat   = false;
bool   fanOn      = false;
float  loadA      = 0;
float  loadW      = 0;          // puissance mesurée dans la résistance

// marche forcée
enum Force : uint8_t { F_NON, F_HA, F_PLAGE };
const char* FORCE_NAMES[] = {"non", "HA", "HC"};
uint8_t  forceState   = F_NON;
bool     ballonChaud  = false;      // thermostat coupé pendant la plage en cours
uint32_t noCurSince   = 0;
int      plageCourante = -1;
volatile bool     haForce   = false;    // input_boolean.routeur_marche_forcee
volatile uint32_t haForceT  = 0;
volatile float    energyTargetWh = ENERGIE_CIBLE_KWH * 1000;
volatile float    limitW    = LIMITE_RESEAU_W;     // plafond de soutirage en marche forcée
float    forceW       = 0;               // puissance accordée au ballon en marche forcée
bool     forceLimited = false;           // true quand la limite réseau bride le ballon
float    energyWh     = 0;          // énergie envoyée dans le ballon depuis RAZ_ENERGIE
uint32_t energyPeriod = 0;          // identifiant du « jour » (année*1000 + jour de l'année)
bool     energyDirty  = false;

bool timeOk() { return time(nullptr) > 1700000000; }

bool haOk() { return gridT != 0 && millis() - gridT < HA_TIMEOUT_MS; }

float battDischargeW() {               // décharge batterie actuelle (W, ≥ 0)
  if (!battT || millis() - battT > BATT_TIMEOUT_MS) return 0;
  return battW < 0 ? -battW : 0;
}
bool battPriority() {                  // batterie pas pleine → elle passe avant le ballon
  return battSocT && millis() - battSocT < BATT_TIMEOUT_MS && !isnan(battSoc) && battSoc < BATT_PRIO_SOC;
}

// =====================================================================
//  HOME ASSISTANT (tâche séparée pour ne pas bloquer l'affichage)
// =====================================================================
// Lit l'état d'une entité HA. Faux si absente, injoignable ou illisible.
bool getHA(const char* entity, JsonDocument& doc) {
  if (WiFi.status() != WL_CONNECTED) return false;
  HTTPClient http;
  http.setTimeout(1500);
  http.begin(String(HA_URL) + "/api/states/" + entity);
  http.addHeader("Authorization", String("Bearer ") + HA_TOKEN);
  int code = http.GET();
  if (code != 200) { http.end(); return false; }
  String body = http.getString();
  http.end();
  return !deserializeJson(doc, body);
}

// Lit une entité numérique (W ou kW → W)
bool readNumberFromHA(const char* entity, float& v) {
  JsonDocument doc;
  if (!getHA(entity, doc)) return false;
  const char* st = doc["state"];
  if (!st) return false;
  char* end;
  v = strtof(st, &end);
  if (end == st) return false;
  const char* unit = doc["attributes"]["unit_of_measurement"] | "";
  if (strcmp(unit, "kW") == 0) v *= 1000;
  return true;
}

bool readGridFromHA(float& w) {
  JsonDocument doc;
  if (!getHA(HA_ENTITY, doc)) return false;
  const char* st = doc["state"];
  if (!st) return false;
  char* end;
  float v = strtof(st, &end);
  if (end == st) return false;                    // "unavailable", "unknown"…
  const char* unit = doc["attributes"]["unit_of_measurement"] | "W";
  if (strcmp(unit, "kW") == 0) v *= 1000;
  w = GRID_IMPORT_POSITIVE ? v : -v;
  return true;
}

// Crée / met à jour une entité dans HA (POST /api/states). Elle disparaît au
// redémarrage de HA et réapparaît au prochain envoi.
bool pushHA(const char* entity, const String& state, const char* unit,
            const char* devClass, const char* name, const char* icon = nullptr,
            void (*extra)(JsonObject) = nullptr) {
  HTTPClient http;
  http.setTimeout(800);
  http.begin(String(HA_URL) + "/api/states/" + entity);
  http.addHeader("Authorization", String("Bearer ") + HA_TOKEN);
  http.addHeader("Content-Type", "application/json");
  JsonDocument doc;
  doc["state"] = state;
  JsonObject a = doc["attributes"].to<JsonObject>();
  a["friendly_name"] = name;
  if (unit) {
    a["unit_of_measurement"] = unit;
    a["state_class"] = (devClass && !strcmp(devClass, "energy")) ? "total_increasing" : "measurement";
  }
  if (devClass) a["device_class"] = devClass;
  if (icon)     a["icon"] = icon;
  if (extra)    extra(a);
  String body;
  serializeJson(doc, body);
  int code = http.POST(body);
  http.end();
  return code == 200 || code == 201;
}

// Réglages de marche forcée côté HA (entrées facultatives)
void readHelpersFromHA() {
  JsonDocument d;
  if (getHA("input_boolean.routeur_marche_forcee", d)) {
    const char* st = d["state"] | "off";
    haForce = strcmp(st, "on") == 0;
    haForceT = millis();
  }
  JsonDocument e;
  if (getHA("input_number.routeur_energie_cible", e)) {
    const char* st = e["state"];
    if (st) {
      char* end; float v = strtof(st, &end);
      if (end != st && v >= 0 && v <= 20) energyTargetWh = v * 1000;
    }
  }
  JsonDocument l;
  if (getHA("input_number.routeur_limite_reseau", l)) {
    const char* st = l["state"];
    if (st) {
      char* end; float v = strtof(st, &end);
      if (end != st && v >= 1000 && v <= 12000) limitW = v;
    }
  }
}

void pushStateToHA() {
  if (WiFi.status() != WL_CONNECTED) return;
  // instantané des valeurs (écrites par la boucle principale)
  float pct = outFrac * 100, w = loadW, a = loadA, t = tempC, r = routedW;
  bool fan = fanOn;
  float e = energyWh / 1000;
  uint8_t fs = forceState;
  String st = (tempFault || overheat) ? String("DÉFAUT") : String(MODE_NAMES[mode]);
  if (fs) st += String(" forcé ") + FORCE_NAMES[fs];
  if (!pushHA("sensor.routeur_sortie", String(pct, 0), "%", nullptr, "Routeur sortie", "mdi:percent")) return;
  pushHA("sensor.routeur_puissance", String(w, 0), "W", "power", "Routeur puissance mesurée");
  pushHA("sensor.routeur_consigne", String(r, 0), "W", "power", "Routeur puissance routée (consigne)");
  pushHA("sensor.routeur_courant", String(a, 2), "A", "current", "Routeur courant");
  pushHA("sensor.routeur_temperature", isnan(t) ? String("unavailable") : String(t, 1), "°C", "temperature", "Routeur température dimmer");
  pushHA("sensor.routeur_mode", st, nullptr, nullptr, "Routeur mode", "mdi:solar-power",
         [](JsonObject a) {
           a["ip"] = WiFi.localIP().toString();
           a["version"] = FW_VERSION;
           a["batterie_w"] = (float)battW;
           a["priorite_batterie"] = battPriority();
           a["limite_reseau_w"] = (float)limitW;
           a["force_w"] = forceW;
           a["force_bridee"] = forceLimited;
         });
  pushHA("binary_sensor.routeur_ventilateur", fan ? "on" : "off", nullptr, "running", "Routeur ventilateur");
  pushHA("sensor.routeur_energie_jour", String(e, 2), "kWh", "energy", "Routeur énergie ballon (depuis 7h08)");
  pushHA("binary_sensor.routeur_ballon_chaud", ballonChaud ? "on" : "off", nullptr, "heat", "Routeur ballon chaud (thermostat coupé)");
}

void haTask(void*) {
  uint32_t tPush = 0;
  for (;;) {
    uint32_t t0 = millis();
    float w;
    if (readGridFromHA(w)) {
      gridW = w;
      gridT = millis();
      gridSeq++;
    }
    float b;
    if (readNumberFromHA(HA_BATT_ENTITY, b)) {
      battW = BATT_CHARGE_POSITIVE ? b : -b;
      battT = millis();
    }
    if (millis() - tPush >= HA_PUSH_MS) {
      tPush = millis();
      readHelpersFromHA();
      float soc;
      if (readNumberFromHA(HA_SOC_ENTITY, soc)) { battSoc = soc; battSocT = millis(); }
      pushStateToHA();
    }
    uint32_t el = millis() - t0;
    vTaskDelay(pdMS_TO_TICKS(el < HA_PERIOD_MS ? HA_PERIOD_MS - el : 10));
  }
}

// =====================================================================
//  MESURES
// =====================================================================
void readTemperature() {
#if TEMP_MODE == TEMP_NTC
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(PIN_TEMP);
  float mv = sum / 16.0f;
  if (mv < 50 || mv > NTC_VREF_MV - 50) { tempFault = true; tempC = NAN; return; }
  float r = NTC_TO_GND ? NTC_RFIXED * mv / (NTC_VREF_MV - mv)
                       : NTC_RFIXED * (NTC_VREF_MV - mv) / mv;
  tempC = 1.0f / (1.0f / 298.15f + logf(r / NTC_R25) / NTC_BETA) - 273.15f;
#else
  float t = ds.getTempCByIndex(0);
  ds.requestTemperatures();             // conversion pour la prochaine lecture
  if (t == DEVICE_DISCONNECTED_C || t < -20 || t > 125) { tempFault = true; tempC = NAN; return; }
  tempC = t;
#endif
  tempFault = (tempC < -20 || tempC > 125);
}

void readCurrent() {
  // 2 périodes secteur ; la moyenne sert de zéro, donc pas d'étalonnage d'offset
  const uint32_t WINDOW_US = 40000;
  static uint16_t buf[1500];
  int n = 0;
  uint32_t t0 = micros();
  while (micros() - t0 < WINDOW_US && n < 1500) buf[n++] = analogReadMilliVolts(PIN_CUR);
  if (n < 50) return;
  float mean = 0;
  for (int i = 0; i < n; i++) mean += buf[i];
  mean /= n;
  float sq = 0;
  for (int i = 0; i < n; i++) { float d = buf[i] - mean; sq += d * d; }
  float rmsMv = sqrtf(sq / n) * CUR_DIVIDER;
  float a = rmsMv / CUR_MV_PER_A;
  // Pas de condensateur sur GPIO2 : bruit ADC/WiFi ≈ 0,18 A RMS à vide, pics isolés
  // 1) bruit non corrélé → on le retire en quadratique
  const float NOISE_A = 0.18f;
  a = sqrtf(fmaxf(0.0f, a * a - NOISE_A * NOISE_A));
  // 2) médiane des 3 dernières mesures (1/s) → élimine les pics WiFi isolés
  static float h[3] = {0, 0, 0};
  h[0] = h[1]; h[1] = h[2]; h[2] = a;
  float m = fmaxf(fminf(h[0], h[1]), fminf(fmaxf(h[0], h[1]), h[2]));
  // 3) seuil : en dessous ≈ 90 W, on affiche 0
  loadA = (m < 0.4f) ? 0 : m;
  // charge résistive : P = I² × R, avec R = U² / Pnom
  loadW = loadA * loadA * (MAINS_V * MAINS_V / LOAD_W_NOMINAL);
}

// =====================================================================
//  RÉGULATION ET SORTIES
// =====================================================================
void regulate() {
  if (gridSeq == gridSeqDone) return;
  gridSeqDone = gridSeq;
  // décharge batterie = soutirage ; priorité batterie = consigne légèrement en export
  float target = targetW - (battPriority() ? BATT_PRIO_W : 0);
  float err = gridW + battDischargeW() - target;   // >0 : on soutire trop → baisser
  routedW -= REG_GAIN * err;
  routedW = constrain(routedW, 0.0f, LOAD_W_NOMINAL);
}

// Marche forcée bridée : puissance du ballon telle que le réseau reste sous limitW
void limitForce(bool start) {
  if (start) {                            // départ : on part de la place disponible
    forceW = haOk() ? limitW - (gridW - loadW) : LOAD_W_NOMINAL;
  } else if (haOk() && gridSeq != gridSeqDone) {
    gridSeqDone = gridSeq;
    float err = gridW - limitW;           // >0 : on dépasse la limite
    forceW -= (err > 0 ? LIMITE_GAIN_BAS : LIMITE_GAIN_HAUT) * err;
  }                                       // sans mesure fraîche : on garde la dernière valeur
  forceW = constrain(forceW, 0.0f, LOAD_W_NOMINAL);
  forceLimited = forceW < LOAD_W_NOMINAL - 1;
}

// ---------------- marche forcée et compteur d'énergie ----------------
int minutesNow() {
  time_t t = time(nullptr); struct tm tm; localtime_r(&t, &tm);
  return tm.tm_hour * 60 + tm.tm_min;
}

uint32_t periodId() {                    // change chaque jour à RAZ_ENERGIE
  time_t t = time(nullptr) - (time_t)RAZ_ENERGIE * 60;
  struct tm tm; localtime_r(&t, &tm);
  return (tm.tm_year + 1900) * 1000 + tm.tm_yday;
}

int activePlage() {
  if (!timeOk()) return -1;
  int m = minutesNow();
  for (int i = 0; i < (int)(sizeof PLAGES_FORCE / sizeof PLAGES_FORCE[0]); i++) {
    const Plage& p = PLAGES_FORCE[i];
    if (!p.active) continue;
    bool in = p.debut <= p.fin ? (m >= p.debut && m < p.fin) : (m >= p.debut || m < p.fin);
    if (in) return i;
  }
  return -1;
}

void saveEnergy() {
  prefs.begin("routeur", false);
  prefs.putFloat("ewh", energyWh);
  prefs.putUInt("eper", energyPeriod);
  prefs.end();
  energyDirty = false;
}

void updateEnergy(uint32_t dtMs) {       // appelé à chaque mesure de courant
  if (loadA > 0) { energyWh += loadW * dtMs / 3.6e6f; energyDirty = true; }
  if (timeOk()) {
    uint32_t pid = periodId();
    if (pid != energyPeriod) { energyPeriod = pid; energyWh = 0; saveEnergy(); }
  }
  static uint32_t tSave = 0;             // sauvegarde toutes les 15 min (coupure de courant)
  if (energyDirty && millis() - tSave > 900000) { tSave = millis(); saveEnergy(); }
}

uint8_t computeForce() {
  if (haForce && millis() - haForceT < 60000) return F_HA;
  int p = activePlage();
  if (p != plageCourante) { plageCourante = p; ballonChaud = false; noCurSince = 0; }
  if (p < 0 || ballonChaud) return F_NON;
  if (energyWh >= energyTargetWh) return F_NON;
  return F_PLAGE;
}

void applyOutputs() {
  if (!tempFault && !isnan(tempC)) {
    if (tempC >= tempCut)     overheat = true;
    if (tempC <= TEMP_RESUME) overheat = false;
  }

  float f = 0;
  if (otaActive && millis() - otaT > 30000) otaActive = false;   // mise à jour avortée
  if (otaActive) {
    f = 0;
    routedW = 0;
  } else if (tempFault || overheat) {
    f = 0;
    routedW = 0;
  } else if (mode == MODE_AUTO) {
    uint8_t fs = computeForce();
    if (fs) {
      limitForce(forceState == F_NON);   // 1er passage en forcé → point de départ
      f = forceW / LOAD_W_NOMINAL;
      routedW = 0;                       // la régulation repartira de zéro après
      // thermostat du ballon coupé ? (sortie suffisante demandée mais plus de courant)
      if (fs == F_PLAGE && f < FORCE_MIN_DETECT) noCurSince = 0;   // bridé : pas de verdict
      else if (fs == F_PLAGE && loadA < 0.4f) {
        if (!noCurSince) noCurSince = millis();
        else if (millis() - noCurSince > BALLON_CHAUD_MS) { ballonChaud = true; fs = F_NON; f = 0; }
      } else noCurSince = 0;
    } else if (haOk()) { forceLimited = false; regulate(); f = routedW / LOAD_W_NOMINAL; }
    else               { routedW = 0; f = 0; }
    forceState = fs;
  } else if (mode == MODE_MANU) {
    f = manuPct / 100.0f;
  }
  if (mode != MODE_AUTO || tempFault || overheat) forceState = F_NON;
  if (forceState == F_NON) { forceW = 0; forceLimited = false; }   // hors marche forcée
  outFrac = f;
  gateDelayUs = fractionToDelay(f);

  // ventilateur : chaleur, défaut de sonde, ou forte puissance
  bool hot = !isnan(tempC) && tempC >= TEMP_FAN_ON;
  bool cool = isnan(tempC) || tempC <= TEMP_FAN_OFF;
  if (hot || tempFault || overheat || f > 0.5f) fanOn = true;
  else if (cool && f < 0.3f) fanOn = false;
  digitalWrite(PIN_FAN, fanOn == FAN_ACTIVE_HIGH ? HIGH : LOW);
}

// =====================================================================
//  RÉGLAGES MÉMORISÉS
// =====================================================================
void loadSettings() {
  prefs.begin("routeur", true);
  mode    = prefs.getUChar("mode", MODE_AUTO);
  manuPct = prefs.getInt("manu", 0);
  targetW = prefs.getInt("target", 0);
  tempCut = prefs.getInt("tcut", 70);
  energyWh     = prefs.getFloat("ewh", 0);
  energyPeriod = prefs.getUInt("eper", 0);
  prefs.end();
  if (mode > MODE_OFF) mode = MODE_AUTO;
}

void saveSettings() {
  prefs.begin("routeur", false);
  prefs.putUChar("mode", mode);
  prefs.putInt("manu", manuPct);
  prefs.putInt("target", targetW);
  prefs.putInt("tcut", tempCut);
  prefs.end();
}

// =====================================================================
//  INTERFACE
// =====================================================================
enum Screen { SCR_MAIN, SCR_MENU, SCR_EDIT };
Screen screen = SCR_MAIN;
const char* MENU_ITEMS[] = {"Mode", "Puissance manuelle", "Consigne réseau", "Temp. de coupure", "Infos", "Retour"};
const int MENU_N = 6;
int menuIdx = 0;
int editVal = 0;
bool infoScreen = false;
uint32_t manuDirtyT = 0;

void startEdit() {
  switch (menuIdx) {
    case 0: editVal = mode; break;
    case 1: editVal = manuPct; break;
    case 2: editVal = targetW; break;
    case 3: editVal = tempCut; break;
  }
  screen = SCR_EDIT;
}

void stepEdit(int s) {
  switch (menuIdx) {
    case 0: editVal = (editVal + s + 3 * 100) % 3; break;
    case 1: editVal = constrain(editVal + 5 * s, 0, 100); break;
    case 2: editVal = constrain(editVal + 10 * s, -300, 300); break;
    case 3: editVal = constrain(editVal + s, 50, 85); break;
  }
}

void commitEdit() {
  switch (menuIdx) {
    case 0: mode = editVal; routedW = 0; break;
    case 1: manuPct = editVal; break;
    case 2: targetW = editVal; break;
    case 3: tempCut = editVal; break;
  }
  saveSettings();
  screen = SCR_MENU;
}

void handleUI() {
  int s = readEncoderSteps();
  bool ok  = btnPush.pressed() | btnCon.pressed();
  bool bak = btnBak.pressed();

  if (infoScreen) { if (ok || bak) infoScreen = false; return; }

  switch (screen) {
    case SCR_MAIN:
      if (s && mode == MODE_MANU) {     // en manuel, le bouton règle directement la puissance
        manuPct = constrain(manuPct + 5 * s, 0, 100);
        manuDirtyT = millis();
      }
      if (ok) { screen = SCR_MENU; menuIdx = 0; }
      break;
    case SCR_MENU:
      if (s) menuIdx = constrain(menuIdx + s, 0, MENU_N - 1);
      if (bak) screen = SCR_MAIN;
      if (ok) {
        if (menuIdx == 4) infoScreen = true;
        else if (menuIdx == 5) screen = SCR_MAIN;
        else startEdit();
      }
      break;
    case SCR_EDIT:
      if (s) stepEdit(s);
      if (ok) commitEdit();
      if (bak) screen = SCR_MENU;
      break;
  }
  // sauvegarde différée du réglage manuel (évite d'user la flash)
  if (manuDirtyT && millis() - manuDirtyT > 5000) { saveSettings(); manuDirtyT = 0; }
}

void printRight(int y, const char* s) {
  u8g2.setCursor(128 - u8g2.getUTF8Width(s), y);
  u8g2.print(s);
}

void drawMain() {
  char b[32];
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.setCursor(0, 10);
  u8g2.print(MODE_NAMES[mode]);
  if (forceState) { u8g2.print(" FORCÉ "); u8g2.print(FORCE_NAMES[forceState]); }
  const char* st = WiFi.status() != WL_CONNECTED ? "WiFi --" : (haOk() ? "HA ok" : "HA --");
  printRight(10, st);
  u8g2.drawHLine(0, 13, 128);

  // puissance envoyée dans le chauffe-eau
  u8g2.setFont(u8g2_font_helvB18_tf);
  snprintf(b, sizeof b, "%d W", (int)lroundf(loadW));
  u8g2.setCursor(0, 36);
  u8g2.print(b);
  u8g2.setFont(u8g2_font_6x12_tf);
  snprintf(b, sizeof b, "%.1fkWh", energyWh / 1000);
  printRight(24, b);
  snprintf(b, sizeof b, "%d%%", (int)lroundf(outFrac * 100));
  printRight(36, b);

  // réseau
  u8g2.setCursor(0, 50);
  if (haOk()) {
    snprintf(b, sizeof b, "Réseau %+d W", (int)lroundf(gridW));
    u8g2.print(b);
  } else {
    u8g2.print("Réseau : pas de données");
  }

  // ligne d'état
  u8g2.setCursor(0, 63);
  if (tempFault)      u8g2.print("! SONDE TEMP HS");
  else if (overheat)  { snprintf(b, sizeof b, "! SURCHAUFFE %.0f°C", tempC); u8g2.print(b); }
  else {
    snprintf(b, sizeof b, "%.1f°C  %.1f A%s", tempC, loadA, fanOn ? "  ventil" : "");
    u8g2.print(b);
  }
}

void drawMenu() {
  u8g2.setFont(u8g2_font_6x12_tf);
  int first = constrain(menuIdx - 2, 0, MENU_N - 5);
  for (int i = 0; i < 5; i++) {
    int k = first + i;
    int y = 12 + i * 13;
    if (k == menuIdx) { u8g2.drawBox(0, y - 10, 128, 12); u8g2.setDrawColor(0); }
    u8g2.setCursor(3, y);
    u8g2.print(MENU_ITEMS[k]);
    u8g2.setDrawColor(1);
  }
}

void drawEdit() {
  char b[24];
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.setCursor(0, 10);
  u8g2.print(MENU_ITEMS[menuIdx]);
  u8g2.drawHLine(0, 13, 128);
  u8g2.setFont(u8g2_font_helvB18_tf);
  switch (menuIdx) {
    case 0: snprintf(b, sizeof b, "%s", MODE_NAMES[editVal]); break;
    case 1: snprintf(b, sizeof b, "%d %%", editVal); break;
    case 2: snprintf(b, sizeof b, "%+d W", editVal); break;
    case 3: snprintf(b, sizeof b, "%d°C", editVal); break;
  }
  u8g2.setCursor(0, 42);
  u8g2.print(b);
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setCursor(0, 62);
  u8g2.print("CON valider   BAK annuler");
}

void drawInfo() {
  char b[32];
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.setCursor(0, 8);  u8g2.print("IP "); u8g2.print(WiFi.localIP()); u8g2.print(" "); u8g2.print(FW_VERSION + 5);
  snprintf(b, sizeof b, "Wi-Fi %d dBm", WiFi.RSSI());
  u8g2.setCursor(0, 18); u8g2.print(b);
  snprintf(b, sizeof b, "HA il y a %lus", gridT ? (millis() - gridT) / 1000 : 0);
  u8g2.setCursor(0, 28); u8g2.print(gridT ? b : "HA jamais lu");
  snprintf(b, sizeof b, "Z-C %lu  retard %lu us", (unsigned long)zcCount, (unsigned long)gateDelayUs);
  u8g2.setCursor(0, 38); u8g2.print(b);
  snprintf(b, sizeof b, "Consigne routage %d W", (int)routedW);
  u8g2.setCursor(0, 48); u8g2.print(b);
  if (timeOk()) {
    int m = minutesNow();
    snprintf(b, sizeof b, "%02d:%02d  %.2f/%.1f kWh%s", m / 60, m % 60, energyWh / 1000,
             energyTargetWh / 1000, ballonChaud ? " CHAUD" : "");
  } else snprintf(b, sizeof b, "Heure inconnue (NTP)");
  u8g2.setCursor(0, 58); u8g2.print(b);
}

void draw() {
  u8g2.clearBuffer();
  if (infoScreen)              drawInfo();
  else if (screen == SCR_MAIN) drawMain();
  else if (screen == SCR_MENU) drawMenu();
  else                         drawEdit();
  u8g2.sendBuffer();
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_DIM, OUTPUT);  digitalWrite(PIN_DIM, LOW);
  pinMode(PIN_FAN, OUTPUT);  digitalWrite(PIN_FAN, FAN_ACTIVE_HIGH ? LOW : HIGH);
  pinMode(PIN_ZC, INPUT);
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  pinMode(PIN_BTN_CON, INPUT_PULLUP);
  pinMode(PIN_BTN_BAK, INPUT_PULLUP);
  analogSetPinAttenuation(PIN_CUR, ADC_11db);
#if TEMP_MODE == TEMP_NTC
  analogSetPinAttenuation(PIN_TEMP, ADC_11db);
#else
  ds.begin();
  ds.setWaitForConversion(false);
  ds.requestTemperatures();
#endif

  loadSettings();

  Wire.begin(PIN_SDA, PIN_SCL);
  u8g2.begin();
  u8g2.enableUTF8Print();
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.setCursor(0, 12); u8g2.print("Routeur solaire");
  u8g2.setCursor(0, 30); u8g2.print("Connexion Wi-Fi...");
  u8g2.sendBuffer();

  gateTimer = timerBegin(1000000);                 // 1 MHz → 1 tic = 1 µs
  timerAttachInterrupt(gateTimer, &onGateTimer);
  attachInterrupt(digitalPinToInterrupt(PIN_ZC), onZeroCross, RISING);
  encState = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), onEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), onEncoder, CHANGE);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  WiFi.setSleep(false);   // évite les à-coups de conso périodiques qui faussent l ADC
  configTzTime(TZ_FRANCE, "pool.ntp.org", "time.cloudflare.com");

  xTaskCreate(haTask, "ha", 8192, nullptr, 1, nullptr);
}

WebServer        httpServer(80);
HTTPUpdateServer httpUpdater;

void otaStop() { otaActive = true; otaT = millis(); gateDelayUs = 0; digitalWrite(PIN_DIM, LOW); }

void startNetworkServices() {          // une fois le Wi-Fi connecté
  if (strlen(OTA_PASS) < 8) { Serial.println("OTA_PASS trop court : mise à jour par Wi-Fi désactivée"); return; }
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() { otaStop(); });
  ArduinoOTA.onProgress([](unsigned int, unsigned int) { otaStop(); });
  ArduinoOTA.onError([](ota_error_t) { otaActive = false; });
  ArduinoOTA.begin();
  Update.onProgress([](size_t, size_t) { otaStop(); });
  httpUpdater.setup(&httpServer, "/update", "admin", OTA_PASS);
  httpServer.on("/", []() {
    char b[200];
    snprintf(b, sizeof b, "Routeur solaire %s\nreseau %.0f W  batterie %.0f W  sortie %.0f %%  %.0f W\nMise a jour : /update",
             FW_VERSION, (float)gridW, (float)battW, outFrac * 100, loadW);
    httpServer.send(200, "text/plain; charset=utf-8", b);
  });
  httpServer.begin();
}

void loop() {
  static uint32_t tSens = 0, tDisp = 0, tLog = 0;
  static bool netStarted = false;
  uint32_t now = millis();

  if (WiFi.status() == WL_CONNECTED) {
    if (!netStarted) { startNetworkServices(); netStarted = true; }
    if (strlen(OTA_PASS) >= 8) { ArduinoOTA.handle(); httpServer.handleClient(); }
  }

  handleUI();

  if (now - tSens >= 1000) {
    tSens = now;
    static uint32_t tPrev = now;
    readTemperature();
    readCurrent();
    updateEnergy(now - tPrev);
    tPrev = now;
  }

  applyOutputs();

  if (now - tDisp >= 150) { tDisp = now; draw(); }

  if (now - tLog >= 2000) {
    tLog = now;
    int m = timeOk() ? minutesNow() : -1;
    Serial.printf("batt=%.0fW soc=%.0f prio=%d ", (float)battW, (float)battSoc, battPriority());
    Serial.printf("mode=%s reseau=%.0fW ha=%d routage=%.0fW sortie=%.0f%% retard=%luus mesure=%.0fW %.2fA temp=%.1fC zc=%lu"
                  " heure=%02d:%02d E=%.3f/%.1fkWh force=%s chaud=%d\n",
                  MODE_NAMES[mode], gridW, haOk(), routedW, outFrac * 100,
                  (unsigned long)gateDelayUs, loadW, loadA, tempC, (unsigned long)zcCount,
                  m < 0 ? 99 : m / 60, m < 0 ? 99 : m % 60, energyWh / 1000, energyTargetWh / 1000,
                  FORCE_NAMES[forceState], ballonChaud);
  }
  delay(5);
}
