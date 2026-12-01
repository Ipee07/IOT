#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <time.h>
#include "secrets.h"   // copiar include/secrets.h.example -> include/secrets.h

// ---------------- Pinos (números GPIO) ----------------
const uint8_t PIN_REED   = 4;   // D2 - KY-025 DO
const uint8_t PIN_BUTTON = 13;  // D7 - KY-004 S
const uint8_t PIN_BUZZER = 12;  // D6 - KY-012 S
const uint8_t PIN_LED_R  = 15;  // D8 - KY-016 R
const uint8_t PIN_LED_G  = 5;   // D1 - KY-016 G
const uint8_t PIN_LED_B  = 14;  // D5 - KY-016 B
const uint8_t PIN_LUZ    = 16;  // D0 - KY-011 (simula a luz da sala)

// ------------- Lógica dos sensores (inverter se necessário) -------------
const int REED_ACTIVE   = HIGH; // nível do DO quando o íman está perto
const int BUTTON_ACTIVE = LOW;  // nível do S quando o botão é carregado

// ---------------- Som ----------------
const bool BUZZER_ENABLED = true;  // false = modo silencioso (o resto funciona igual)

// ---------------- Temporizações ----------------
const unsigned long DEBOUNCE_MS     = 50;     // reed
const unsigned long BTN_BOUNCE_MS   = 30;     // ignora ressaltos do botão
const unsigned long BTN_MIN_GAP_MS  = 120;    // intervalo mínimo entre dois cliques
const unsigned long MQTT_RETRY_MS   = 5000;   // intervalo entre tentativas de ligação ao broker
const unsigned long BEEP_ON_MS      = 200;
const unsigned long BEEP_OFF_MS     = 200;
const unsigned long TELEMETRY_MS    = 30000;  // telemetria periódica a cada 30 s
const time_t        TIME_VALID_FROM = 1700000000; // antes disto o NTP ainda não sincronizou

// ---------------- Estados ----------------
// IDLE    = armado, portão fechado
// ALARM   = portão abriu com o alarme armado
// LEAVING = pessoa a sair: luz apagada, à espera que o portão feche para armar
// HOME    = desarmado, pessoa em casa, luz da sala acesa
enum State { IDLE, ALARM, LEAVING, HOME };
const char *STATE_NAMES[] = {"IDLE", "ALARM", "LEAVING", "HOME"};
State state = IDLE;

// Em HOME: o portão já fechou depois de a pessoa entrar?
// (a abertura seguinte do portão significa que a pessoa está a sair)
bool homeGateClosed = false;

// Debounce simples
struct Debounced {
  uint8_t pin;
  int stable;
  int lastRead;
  unsigned long lastChange;
};

Debounced reed   = {PIN_REED, LOW, LOW, 0};

// Botão por interrupção: o clique fica registado mesmo que o loop esteja
// ocupado (ex.: a ligar ao broker MQTT), por isso nunca se perde.
volatile bool          btnPending     = false;
volatile unsigned long btnLastPress   = 0;
volatile unsigned long btnLastRelease = 0;

void IRAM_ATTR onButtonChange() {
  unsigned long now = millis();
  if (digitalRead(PIN_BUTTON) == BUTTON_ACTIVE) {
    // aceita o clique se não for ressalto do soltar nem repetição muito rápida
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

// Portão: íman perto = fechado, íman longe = aberto
bool gateOpen = false;
unsigned long lastGateChange = 0;   // para calcular quanto tempo esteve no estado anterior
unsigned long alarmStart = 0;       // para calcular o tempo de resposta ao alarme

// Buzzer intermitente (não bloqueante)
bool buzzerOn = false;
unsigned long lastBeepToggle = 0;

// ---------------- WiFi / MQTT ----------------
// Cada evento é publicado em  portao/<DEVICE_NAME>/<measurement>  com um JSON.
// O Telegraf (docker) subscreve portao/+/+ e escreve no InfluxDB.
WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);

bool wifiConnected = false;
bool wifiEverConnected = false;
unsigned long wifiReconnects = 0;
unsigned long lastTelemetry = 0;
unsigned long lastMqttAttempt = 0;

// Mantém a ligação ao broker. Se cair, tenta de novo a cada MQTT_RETRY_MS.
// Não tenta ligar durante o alarme, para o buzzer não parar enquanto espera.
void mqttUpdate() {
  if (mqtt.connected()) {
    mqtt.loop();
    return;
  }
  if (!wifiConnected || state == ALARM) return;
  if (millis() - lastMqttAttempt < MQTT_RETRY_MS) return;
  lastMqttAttempt = millis();

  Serial.print("MQTT: a ligar a " MQTT_HOST "... ");
  if (mqtt.connect(DEVICE_NAME)) {
    Serial.println("ligado");
  } else {
    Serial.print("falhou, rc=");
    Serial.println(mqtt.state());
  }
}

// Publica um evento. `fields` são os campos JSON já formatados (sem chavetas).
// Sem ligação ao broker o evento é descartado (a telemetria repõe o estado).
void publish(const char *measurement, const char *fields) {
  if (!mqtt.connected()) {
    Serial.print("MQTT: sem ligacao, descartado: ");
    Serial.println(measurement);
    return;
  }

  char topic[64];
  snprintf(topic, sizeof(topic), "portao/%s/%s", DEVICE_NAME, measurement);

  // "time" só vai se o NTP já sincronizou; senão o Telegraf usa a hora de chegada
  char payload[256];
  time_t now = time(nullptr);
  if (now >= TIME_VALID_FROM) {
    snprintf(payload, sizeof(payload), "{\"local\":\"%s\",%s,\"time\":%lu}",
             DEVICE_LOCAL, fields, (unsigned long)now);
  } else {
    snprintf(payload, sizeof(payload), "{\"local\":\"%s\",%s}", DEVICE_LOCAL, fields);
  }

  if (!mqtt.publish(topic, payload)) {
    Serial.println("MQTT: erro ao publicar");
  }
}

// Evento: portão abriu/fechou. duracao_s = quanto tempo esteve no estado anterior
// (num evento aberto=0, é quanto tempo o portão esteve aberto).
void sendGateEvent(unsigned long prevDurationMs) {
  char f[96];
  snprintf(f, sizeof(f), "\"aberto\":%d,\"duracao_s\":%.1f",
           gateOpen ? 1 : 0, prevDurationMs / 1000.0);
  publish("portao", f);
}

// Evento: mudança de estado do alarme
void sendAlarmEvent() {
  char f[96];
  snprintf(f, sizeof(f), "\"estado\":\"%s\",\"estado_num\":%d,\"luz\":%d",
           STATE_NAMES[state], (int)state, state == HOME ? 1 : 0);
  publish("alarme", f);
}

// Evento: clique no botão. Se silenciou um alarme, inclui o tempo de resposta.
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

// Telemetria periódica: estado atual + saúde do dispositivo
void sendTelemetry() {
  char f[192];
  snprintf(f, sizeof(f),
           "\"aberto\":%d,\"estado_num\":%d,\"luz\":%d,\"rssi\":%d,"
           "\"uptime_s\":%lu,\"heap\":%lu,\"wifi_reconexoes\":%lu",
           gateOpen ? 1 : 0, (int)state, state == HOME ? 1 : 0, (int)WiFi.RSSI(),
           millis() / 1000, (unsigned long)ESP.getFreeHeap(), wifiReconnects);
  publish("telemetria", f);
}

// Deteta ligações/quedas do WiFi (o ESP8266 reconecta-se sozinho)
void wifiUpdate() {
  bool c = (WiFi.status() == WL_CONNECTED);
  if (c && !wifiConnected) {
    Serial.print("WiFi: ligado, IP ");
    Serial.println(WiFi.localIP());
    if (wifiEverConnected) wifiReconnects++;
    wifiEverConnected = true;
  } else if (!c && wifiConnected) {
    Serial.println("WiFi: ligacao perdida");
  }
  wifiConnected = c;
}

void setLed(bool r, bool g, bool b) {
  digitalWrite(PIN_LED_R, r ? HIGH : LOW);
  digitalWrite(PIN_LED_G, g ? HIGH : LOW);
  digitalWrite(PIN_LED_B, b ? HIGH : LOW);
}

void setLuz(bool on) {
  digitalWrite(PIN_LUZ, on ? HIGH : LOW);
}

void buzzerStop() {
  buzzerOn = false;
  digitalWrite(PIN_BUZZER, LOW);
}

void buzzerUpdate() {
  unsigned long now = millis();
  unsigned long interval = buzzerOn ? BEEP_ON_MS : BEEP_OFF_MS;
  if (now - lastBeepToggle >= interval) {
    buzzerOn = !buzzerOn;
    digitalWrite(PIN_BUZZER, (buzzerOn && BUZZER_ENABLED) ? HIGH : LOW);
    lastBeepToggle = now;
  }
}

void enterState(State s) {
  state = s;
  setLuz(s == HOME);   // a luz da sala só está acesa com o alarme desarmado
  switch (s) {
    case IDLE:
      buzzerStop();
      setLed(false, true, false);   // verde = armado, tudo OK
      Serial.println("Estado: IDLE (armado, portao fechado)");
      break;
    case ALARM:
      setLed(true, false, false);   // vermelho
      buzzerOn = true;
      digitalWrite(PIN_BUZZER, BUZZER_ENABLED ? HIGH : LOW);
      lastBeepToggle = millis();
      alarmStart = millis();
      Serial.println("Estado: ALARM (portao aberto)");
      break;
    case HOME:
      buzzerStop();
      setLed(false, false, true);   // azul = desarmado
      homeGateClosed = !gateOpen;
      Serial.println("Estado: HOME (desarmado, luz da sala acesa)");
      break;
    case LEAVING:
      buzzerStop();
      setLed(false, false, false);  // tudo desligado
      Serial.println("Estado: LEAVING (luz apagada, arma quando o portao fechar)");
      break;
  }
  sendAlarmEvent();
}

void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println();
  Serial.println("Alarme portao - arranque");
  if (!BUZZER_ENABLED) Serial.println("Buzzer: modo silencioso");

  pinMode(PIN_REED, INPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);   // o KY-004 já tem resistência no módulo
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_R, OUTPUT);
  pinMode(PIN_LED_G, OUTPUT);
  pinMode(PIN_LED_B, OUTPUT);
  pinMode(PIN_LUZ, OUTPUT);
  setLuz(false);

  // WiFi e NTP não bloqueantes: o alarme funciona mesmo sem rede
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  configTime(0, 0, "pool.ntp.org", "time.google.com");  // hora em UTC (o Grafana converte)

  // MQTT: a ligação é feita (e refeita) em mqttUpdate(), dentro do loop
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(512);   // a telemetria passa os 256 bytes por omissão
  mqtt.setSocketTimeout(3);  // não ficar 15 s parado se o broker não responder

  // Estado inicial das leituras
  reed.stable = reed.lastRead = digitalRead(PIN_REED);
  attachInterrupt(digitalPinToInterrupt(PIN_BUTTON), onButtonChange, CHANGE);

  gateOpen = (reed.stable != REED_ACTIVE);
  lastGateChange = millis();
  enterState(gateOpen ? ALARM : IDLE);
}

void loop() {
  wifiUpdate();
  mqttUpdate();

  bool magnetNear = (readDebounced(reed) == REED_ACTIVE);
  bool open       = !magnetNear;

  // Evento do portão (abriu/fechou)
  if (open != gateOpen) {
    unsigned long now = millis();
    unsigned long prevDuration = now - lastGateChange;
    gateOpen = open;
    lastGateChange = now;
    Serial.println(gateOpen ? "Portao: aberto" : "Portao: fechado");
    sendGateEvent(prevDuration);
  }

  // Clique registado pela interrupção
  bool pressEvent = takeButtonPress();
  if (pressEvent) Serial.println("Botao: clique");

  State stateBeforePress = state;
  unsigned long responseMs = millis() - alarmStart;

  switch (state) {
    case IDLE:
      if (gateOpen) enterState(ALARM);
      break;

    case ALARM:
      buzzerUpdate();
      if (pressEvent) enterState(HOME);   // desarmar -> luz da sala acende
      break;

    case HOME:
      if (!gateOpen) {
        homeGateClosed = true;            // a pessoa entrou e fechou o portão
      } else if (homeGateClosed) {
        enterState(LEAVING);              // portão voltou a abrir -> a pessoa está a sair
      }
      break;

    case LEAVING:
      if (!gateOpen) enterState(IDLE);    // portão fechado -> volta a armar
      break;
  }

  if (pressEvent) {
    sendButtonEvent(stateBeforePress, responseMs);
  }

  // Telemetria periódica
  if (millis() - lastTelemetry >= TELEMETRY_MS) {
    lastTelemetry = millis();
    sendTelemetry();
  }
}
