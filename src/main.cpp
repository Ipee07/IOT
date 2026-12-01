#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <time.h>
#include "secrets.h"

#define REED_PIN   D2
#define BUTTON_PIN D7
#define BUZZER_PIN D6
#define LED_R_PIN  D8
#define LED_G_PIN  D1
#define LED_B_PIN  D5
#define LUZ_PIN    D0

const char* ssid = WIFI_SSID;
const char* password = WIFI_PASSWORD;
const char* mqtt_server = MQTT_HOST;

const int REED_ACTIVE   = HIGH;
const int BUTTON_ACTIVE = LOW;
const bool BUZZER_ENABLED = true;

const unsigned long WIFI_TIMEOUT_MS = 10000;
const unsigned long DEBOUNCE_MS     = 50;
const unsigned long BTN_BOUNCE_MS   = 30;
const unsigned long BTN_MIN_GAP_MS  = 120;
const unsigned long MQTT_RETRY_MS   = 5000;
const unsigned long BEEP_ON_MS      = 200;
const unsigned long BEEP_OFF_MS     = 200;
const unsigned long TELEMETRY_MS    = 30000;
const time_t        TIME_VALID_FROM = 1700000000;

WiFiClient espClient;
PubSubClient client(espClient);

// IDLE = armado | ALARM = portão aberto com alarme armado
// HOME = desarmado, luz acesa | LEAVING = a sair, arma quando o portão fechar
enum State { IDLE, ALARM, LEAVING, HOME };
const char* STATE_NAMES[] = {"IDLE", "ALARM", "LEAVING", "HOME"};
State state = IDLE;
bool homeGateClosed = false;

struct Debounced {
  uint8_t pin;
  int stable;
  int lastRead;
  unsigned long lastChange;
};
Debounced reed = {REED_PIN, LOW, LOW, 0};

volatile bool          btnPending     = false;
volatile unsigned long btnLastPress   = 0;
volatile unsigned long btnLastRelease = 0;

bool gateOpen = false;
unsigned long lastGateChange = 0;
unsigned long alarmStart = 0;

bool buzzerOn = false;
unsigned long lastBeepToggle = 0;

bool wifiConnected = false;
bool wifiEverConnected = false;
unsigned long wifiReconnects = 0;
unsigned long lastTelemetry = 0;
unsigned long lastMqttAttempt = 0;

void IRAM_ATTR onButtonChange() {
  unsigned long now = millis();
  if (digitalRead(BUTTON_PIN) == BUTTON_ACTIVE) {
    if (now - btnLastRelease >= BTN_BOUNCE_MS && now - btnLastPress >= BTN_MIN_GAP_MS) {
      btnPending = true;
      btnLastPress = now;
    }
  } else {
    btnLastRelease = now;
  }
}

bool takeButtonPress() {
  noInterrupts();
  bool p = btnPending;
  btnPending = false;
  interrupts();
  return p;
}

int readDebounced(Debounced &d) {
  int r = digitalRead(d.pin);
  if (r != d.lastRead) {
    d.lastRead = r;
    d.lastChange = millis();
  }
  if (millis() - d.lastChange >= DEBOUNCE_MS) {
    d.stable = r;
  }
  return d.stable;
}

// Uma tentativa a cada 5 s em vez de um while com delay(): assim o alarme
// nunca fica parado à espera do broker.
void connectToMQTT() {
  if (!wifiConnected || state == ALARM) return;
  if (millis() - lastMqttAttempt < MQTT_RETRY_MS) return;
  lastMqttAttempt = millis();

  if (client.connect(DEVICE_NAME)) {
    Serial.println("MQTT conectado!");
  } else {
    Serial.print("MQTT falhou, rc=");
    Serial.println(client.state());
  }
}

void publish(const char* measurement, const char* fields) {
  if (!client.connected()) return;

  char topic[64];
  snprintf(topic, sizeof(topic), "portao/%s/%s", DEVICE_NAME, measurement);

  char payload[256];
  time_t now = time(nullptr);
  if (now >= TIME_VALID_FROM) {
    snprintf(payload, sizeof(payload), "{\"local\":\"%s\",%s,\"time\":%lu}",
             DEVICE_LOCAL, fields, (unsigned long)now);
  } else {
    snprintf(payload, sizeof(payload), "{\"local\":\"%s\",%s}", DEVICE_LOCAL, fields);
  }

  client.publish(topic, payload);
}

void sendGateEvent(unsigned long prevDurationMs) {
  char f[96];
  snprintf(f, sizeof(f), "\"aberto\":%d,\"duracao_s\":%.1f",
           gateOpen ? 1 : 0, prevDurationMs / 1000.0);
  publish("portao", f);
}

void sendAlarmEvent() {
  char f[96];
  snprintf(f, sizeof(f), "\"estado\":\"%s\",\"estado_num\":%d,\"luz\":%d",
           STATE_NAMES[state], (int)state, state == HOME ? 1 : 0);
  publish("alarme", f);
}

void sendButtonEvent(State stateBefore, unsigned long responseMs) {
  char f[128];
  if (stateBefore == ALARM) {
    snprintf(f, sizeof(f), "\"clique\":1,\"estado_alarme\":\"%s\",\"tempo_resposta_s\":%.1f",
             STATE_NAMES[stateBefore], responseMs / 1000.0);
  } else {
    snprintf(f, sizeof(f), "\"clique\":1,\"estado_alarme\":\"%s\"", STATE_NAMES[stateBefore]);
  }
  publish("botao", f);
}

void sendTelemetry() {
  char f[192];
  snprintf(f, sizeof(f),
           "\"aberto\":%d,\"estado_num\":%d,\"luz\":%d,\"rssi\":%d,"
           "\"uptime_s\":%lu,\"heap\":%lu,\"wifi_reconexoes\":%lu",
           gateOpen ? 1 : 0, (int)state, state == HOME ? 1 : 0, (int)WiFi.RSSI(),
           millis() / 1000, (unsigned long)ESP.getFreeHeap(), wifiReconnects);
  publish("telemetria", f);
}

void wifiUpdate() {
  bool c = (WiFi.status() == WL_CONNECTED);
  if (c && !wifiConnected) {
    Serial.print("WiFi conectado, IP ");
    Serial.println(WiFi.localIP());
    if (wifiEverConnected) wifiReconnects++;
    wifiEverConnected = true;
  } else if (!c && wifiConnected) {
    Serial.println("WiFi desligado");
  }
  wifiConnected = c;
}

void setLed(bool r, bool g, bool b) {
  digitalWrite(LED_R_PIN, r ? HIGH : LOW);
  digitalWrite(LED_G_PIN, g ? HIGH : LOW);
  digitalWrite(LED_B_PIN, b ? HIGH : LOW);
}

void setLuz(bool on) {
  digitalWrite(LUZ_PIN, on ? HIGH : LOW);
}

void buzzerStop() {
  buzzerOn = false;
  digitalWrite(BUZZER_PIN, LOW);
}

void buzzerUpdate() {
  unsigned long now = millis();
  unsigned long interval = buzzerOn ? BEEP_ON_MS : BEEP_OFF_MS;
  if (now - lastBeepToggle >= interval) {
    buzzerOn = !buzzerOn;
    digitalWrite(BUZZER_PIN, (buzzerOn && BUZZER_ENABLED) ? HIGH : LOW);
    lastBeepToggle = now;
  }
}

void enterState(State s) {
  state = s;
  setLuz(s == HOME);
  switch (s) {
    case IDLE:
      buzzerStop();
      setLed(false, true, false);
      break;
    case ALARM:
      setLed(true, false, false);
      buzzerOn = true;
      digitalWrite(BUZZER_PIN, BUZZER_ENABLED ? HIGH : LOW);
      lastBeepToggle = millis();
      alarmStart = millis();
      break;
    case HOME:
      buzzerStop();
      setLed(false, false, true);
      homeGateClosed = !gateOpen;
      break;
    case LEAVING:
      buzzerStop();
      setLed(false, false, false);
      break;
  }
  Serial.print("Estado: ");
  Serial.println(STATE_NAMES[s]);
  sendAlarmEvent();
}

void setup() {
  Serial.begin(115200);

  pinMode(REED_PIN, INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_R_PIN, OUTPUT);
  pinMode(LED_G_PIN, OUTPUT);
  pinMode(LED_B_PIN, OUTPUT);
  pinMode(LUZ_PIN, OUTPUT);
  setLuz(false);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TIMEOUT_MS) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  configTime(0, 0, "pool.ntp.org", "time.google.com");

  client.setServer(mqtt_server, MQTT_PORT);
  client.setBufferSize(512);
  client.setSocketTimeout(3);

  reed.stable = reed.lastRead = digitalRead(REED_PIN);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onButtonChange, CHANGE);

  gateOpen = (reed.stable != REED_ACTIVE);
  lastGateChange = millis();
  enterState(gateOpen ? ALARM : IDLE);
}

void loop() {
  wifiUpdate();
  if (!client.connected()) {
    connectToMQTT();
  }
  client.loop();

  bool open = (readDebounced(reed) != REED_ACTIVE);
  if (open != gateOpen) {
    unsigned long now = millis();
    unsigned long prevDuration = now - lastGateChange;
    gateOpen = open;
    lastGateChange = now;
    Serial.println(gateOpen ? "Portao aberto" : "Portao fechado");
    sendGateEvent(prevDuration);
  }

  bool pressEvent = takeButtonPress();
  State stateBeforePress = state;
  unsigned long responseMs = millis() - alarmStart;

  switch (state) {
    case IDLE:
      if (gateOpen) enterState(ALARM);
      break;
    case ALARM:
      buzzerUpdate();
      if (pressEvent) enterState(HOME);
      break;
    case HOME:
      if (!gateOpen) {
        homeGateClosed = true;
      } else if (homeGateClosed) {
        enterState(LEAVING);
      }
      break;
    case LEAVING:
      if (!gateOpen) enterState(IDLE);
      break;
  }

  if (pressEvent) {
    Serial.println("Botao: clique");
    sendButtonEvent(stateBeforePress, responseMs);
  }

  if (millis() - lastTelemetry >= TELEMETRY_MS) {
    lastTelemetry = millis();
    sendTelemetry();
  }
}
