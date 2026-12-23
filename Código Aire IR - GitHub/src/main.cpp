/*
 * Aire Estudio - control IR de aire acondicionado (protocolo Kelon 168)
 * Placa: ESP32-C3 Super Mini
 *
 * - Pagina web de control (http://aire-estudio.local o por IP)
 * - Pulsador fisico de encendido/apagado
 * - Temporizador de apagado que corre en el ESP32
 * - Portadora IR de 38 kHz por hardware (RMT): el WiFi queda siempre conectado
 * - WiFi NO bloqueante: pulsador e IR funcionan desde el segundo cero, aunque
 *   no haya red (por ejemplo, cuando vuelve la luz y el modem aun no arranco)
 * - Si no conecta levanta un AP de rescate y sigue reintentando cada 30 s;
 *   apenas conecta, apaga el AP
 *
 * Estructura:
 *   1. Configuracion        7. Logica del aire
 *   2. Estado global        8. API HTTP
 *   3. Utilidades           9. Pagina web
 *   4. Persistencia (NVS)  10. WiFi
 *   5. Trama IR Kelon      11. Pulsador
 *   6. Transmision IR      12. setup() / loop()
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <esp_system.h>
#include <driver/rmt.h>

// ============================================================
// 1. CONFIGURACION
// ============================================================

// Valores de fabrica de la red (se cambian desde la pagina, tarjeta "WiFi")
const char* WIFI_SSID_DEFAULT = "TU_RED_WIFI";
const char* WIFI_PASS_DEFAULT = "TU_CONTRASEÑA";

// Red de rescate (modo AP)
const char* AP_SSID  = "AP-AireEstudio";
const char* AP_PASS  = "TU_CONTRASEÑA";
const char* HOSTNAME = "aire-estudio";          // http://aire-estudio.local
const uint8_t AP_CHANNEL = 1;                   // canal fijo del AP de rescate

// Pines
const uint8_t IR_LED_PIN     = 4;
const uint8_t STATUS_LED_PIN = 8;               // LED azul (activo en LOW)
const uint8_t BUTTON_PIN     = 3;               // pulsador entre GPIO 3 y GND

// Tiempos
const uint32_t WIFI_TIMEOUT_MS    = 20000;      // gracia antes de levantar el AP
const uint32_t WIFI_RETRY_MS      = 30000;      // reintento mientras esta en modo AP
const uint32_t HEARTBEAT_MS       = 15000;      // latido en el monitor serie
const uint32_t BUTTON_DEBOUNCE_MS = 40;

// Comandos de la trama (byte 15), confirmados con capturas del control original
const uint8_t CMD_POWER = 0x01;
const uint8_t CMD_TEMP  = 0x02;
const uint8_t CMD_MODE  = 0x06;
const uint8_t CMD_SWING = 0x07;
const uint8_t CMD_FAN   = 0x11;

// Timings IR en us (de sendKelon168() en ir_Kelon.cpp, validados con capturas)
const uint16_t IR_HDR_MARK   = 9000;
const uint16_t IR_HDR_SPACE  = 4600;
const uint16_t IR_BIT_MARK   = 560;
const uint16_t IR_ONE_SPACE  = 1680;
const uint16_t IR_ZERO_SPACE = 600;
const uint16_t IR_SECT_SPACE = 8000;            // espacio entre las 3 secciones

const rmt_channel_t IR_CHANNEL      = RMT_CHANNEL_0;
const uint32_t      IR_FRAME_GAP_MS = 200;      // separacion minima entre tramas
const uint8_t       IR_QUEUE_SIZE   = 64;       // un barrido de temperatura son 14 tramas

// ============================================================
// 2. ESTADO GLOBAL
// ============================================================

WebServer   server(80);
Preferences prefs;

// --- WiFi ---
// CONNECTING: intentando conectar (con tiempo de gracia, sin AP)
// ONLINE:     conectado
// OFFLINE:    no conecto a tiempo; AP de rescate activo y reintentando
enum WifiState : uint8_t { WIFI_CONNECTING, WIFI_ONLINE, WIFI_OFFLINE };
WifiState wifiState     = WIFI_CONNECTING;
uint32_t  wifiAttemptMs = 0;                    // inicio del ultimo intento
String    wifiSsid      = WIFI_SSID_DEFAULT;
String    wifiPass      = WIFI_PASS_DEFAULT;
bool      apMode        = false;                // AP de rescate activo
bool      mdnsStarted   = false;

// --- Estado ESTIMADO del aire (el IR es de una sola via: no hay lectura real) ---
struct AcState {
  bool    power = false;  // el aire alterna con cada orden de power
  uint8_t mode  = 2;      // 0 Calor, 1 Auto, 2 Frio, 3 Seco, 4 Ventilar
  uint8_t temp  = 24;     // 16..30: lo que se MUESTRA en la pagina ("Emparejar" lo corrige)
  uint8_t ref   = 24;     // temperatura que el aire vio en la ULTIMA trama (solo cambia al enviar)
  uint8_t fan   = 0;      // 0 Auto, 1 Min, 2 Baja, 3 Media, 4 Alta, 5 Max
  bool    swing = false;
} st;

// --- Temporizador de apagado ---
bool     sleepActive = false;
uint32_t sleepEndMs  = 0;                       // millis() en el que se apaga

// --- Cola de transmision IR (cada entrada es una trama de 21 bytes) ---
uint8_t      irQueue[IR_QUEUE_SIZE][21];
uint8_t      irHead = 0, irCount = 0;
rmt_item32_t irItems[180];                      // 1 header + 168 bits + 3 colas = 172 items
uint16_t     irItemCount = 0;
bool         irBusy = false;                    // true mientras el RMT transmite
bool         irSentOnce = false;
uint32_t     lastIrTxEnd = 0;

// ============================================================
// 3. UTILIDADES
// ============================================================

// LED de estado (activo en LOW): encendido = sin WiFi / modo AP
inline void statusLed(bool on) { digitalWrite(STATUS_LED_PIN, on ? LOW : HIGH); }

// Segundos que faltan para que se cumpla el temporizador
uint32_t sleepRemaining() {
  if (!sleepActive) return 0;
  int32_t d = (int32_t)(sleepEndMs - millis());
  return d > 0 ? (uint32_t)((d + 999) / 1000) : 0;
}

// Escapa un texto para meterlo dentro de un JSON
String jsonEscape(const String& in) {
  String out;
  out.reserve(in.length() + 8);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '"' || c == '\\') { out += '\\'; out += c; }
    else if (c == '\n')        out += "\\n";
    else if (c == '\r')        out += "\\r";
    else if (c == '\t')        out += "\\t";
    else if ((uint8_t)c < 0x20) {
      char b[7];
      snprintf(b, sizeof(b), "\\u%04x", (uint8_t)c);
      out += b;
    } else out += c;
  }
  return out;
}

const char* resetReasonStr() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "encendido";
    case ESP_RST_EXT:      return "reset externo";
    case ESP_RST_SW:       return "software";
    case ESP_RST_PANIC:    return "panic / crash";
    case ESP_RST_INT_WDT:  return "watchdog (interrupcion)";
    case ESP_RST_TASK_WDT: return "watchdog (tarea)";
    case ESP_RST_WDT:      return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout (falta de alimentacion)";
    case ESP_RST_SDIO:     return "SDIO";
    default:               return "desconocido";
  }
}

void printStatus() {
  unsigned long up = millis() / 1000;
  unsigned heap = (unsigned)ESP.getFreeHeap();
  if (apMode)
    Serial.printf("[%lus] AP \"%s\" | http://%s | heap %u\n",
                  up, AP_SSID, WiFi.softAPIP().toString().c_str(), heap);
  else if (WiFi.status() == WL_CONNECTED)
    Serial.printf("[%lus] WiFi OK | %s | IP %s | RSSI %d dBm | heap %u\n",
                  up, WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(), (int)WiFi.RSSI(), heap);
  else
    Serial.printf("[%lus] WiFi DESCONECTADO (status=%d) | heap %u\n",
                  up, (int)WiFi.status(), heap);
}

// ============================================================
// 4. PERSISTENCIA (NVS)
// ============================================================

// Escribir en flash frena la CPU unos milisegundos y puede cortar una trama IR en
// curso (el RMT se recarga por interrupcion). Por eso saveState() solo marca el
// estado como "sucio" y flushState() lo escribe desde loop() cuando el IR esta
// libre. Ademas junta varios cambios seguidos en una sola escritura.
bool stateDirty = false;

inline void saveState() { stateDirty = true; }

static void writeState() {
  prefs.putBool("power", st.power);
  prefs.putUChar("mode", st.mode);
  prefs.putUChar("temp", st.temp);
  prefs.putUChar("ref", st.ref);
  prefs.putUChar("fan", st.fan);
  prefs.putBool("swing", st.swing);
}

void flushState() {
  if (stateDirty && !irBusy && irCount == 0) {
    stateDirty = false;
    writeState();
  }
}

void loadState() {
  st.power = prefs.getBool("power", false);
  st.mode  = min<uint8_t>(prefs.getUChar("mode", 2), 4);
  st.temp  = constrain(prefs.getUChar("temp", 24), 16, 30);
  st.ref   = constrain(prefs.getUChar("ref", st.temp), 16, 31);
  st.fan   = min<uint8_t>(prefs.getUChar("fan", 0), 5);
  st.swing = prefs.getBool("swing", false);
}

void loadWifi() {
  wifiSsid = prefs.getString("wifi_ssid", WIFI_SSID_DEFAULT);
  wifiPass = prefs.getString("wifi_pass", WIFI_PASS_DEFAULT);
  wifiSsid.trim();
  if (wifiSsid.length() == 0) wifiSsid = WIFI_SSID_DEFAULT;
}

// ============================================================
// 5. TRAMA IR KELON (probada contra capturas)
// ============================================================
// 21 bytes en 3 secciones: [0..5] [6..13] [14..20]. Dos checksums XOR (bytes 13 y 20).

void buildFrame(uint8_t f[21], uint8_t mode, uint8_t temp, uint8_t fan,
                bool swing, uint8_t cmd, bool powerFlag) {
  // Mapeo del ventilador segun la libreria (indice = nivel 0..5, sin verificar en tu control)
  static const uint8_t FAN_BITS[6] = {0, 3, 3, 2, 1, 1};   // byte 2, bits 0-1
  static const uint8_t FAN_BIT2[6] = {0, 0, 1, 0, 1, 0};   // byte 16, bit 1

  if (fan > 5) fan = 0;                 // proteccion ante un valor corrupto en NVS
  memset(f, 0, 21);
  f[0]  = 0x83;
  f[1]  = 0x06;
  f[2]  = FAN_BITS[fan] | (powerFlag ? 0x04 : 0) | (swing ? 0x80 : 0);
  f[3]  = (mode & 0x07) | (((temp - 16) & 0x0F) << 4);
  f[6]  = 0x83;                         // reloj del control (hora), fijo
  f[7]  = 0x31;                         // reloj del control (minutos), fijo
  f[8]  = swing ? 0x40 : 0;
  f[11] = 0x80;
  f[12] = 0x16;
  f[15] = cmd;
  f[16] = FAN_BIT2[fan] ? 0x02 : 0;

  for (int i = 2;  i <= 12; i++) f[13] ^= f[i];
  for (int i = 14; i <= 19; i++) f[20] ^= f[i];
}

// ============================================================
// 6. TRANSMISION IR POR RMT
// ============================================================
// El RMT modula la portadora de 38 kHz y emite mark/space por hardware.
// El CPU solo carga el buffer y sigue atendiendo HTTP, WiFi y pulsador.

void setupIrRmt() {
  // RMT_DEFAULT_CONFIG_TX ya trae: 38 kHz, nivel de portadora HIGH, reposo LOW, sin loop.
  rmt_config_t cfg = RMT_DEFAULT_CONFIG_TX((gpio_num_t)IR_LED_PIN, IR_CHANNEL);
  cfg.clk_div = 80;                             // 80 MHz / 80 = 1 us por tick
  cfg.tx_config.carrier_en           = true;
  cfg.tx_config.carrier_duty_percent = 50;      // el default es 33
  rmt_config(&cfg);
  rmt_driver_install(IR_CHANNEL, 0, 0);
  Serial.printf("IR: RMT ch%u en GPIO%u, portadora 38 kHz por hardware\n",
                (unsigned)IR_CHANNEL, (unsigned)IR_LED_PIN);
}

// Un item RMT guarda un par mark/space (1 us por tick)
static inline void addIrPair(uint16_t& n, uint16_t mark, uint16_t space) {
  irItems[n].level0 = 1;  irItems[n].duration0 = mark;
  irItems[n].level1 = 0;  irItems[n].duration1 = space;
  n++;
}

static void addIrBytes(uint16_t& n, const uint8_t* f, int from, int to) {
  for (int i = from; i < to; i++)
    for (uint8_t b = f[i], bit = 0; bit < 8; bit++, b >>= 1)   // LSB primero
      addIrPair(n, IR_BIT_MARK, (b & 1) ? IR_ONE_SPACE : IR_ZERO_SPACE);
}

static void buildIrItems(const uint8_t f[21]) {
  uint16_t n = 0;
  addIrPair(n, IR_HDR_MARK, IR_HDR_SPACE);
  addIrBytes(n, f, 0, 6);                       // seccion 1: 48 bits
  addIrPair(n, IR_BIT_MARK, IR_SECT_SPACE);
  addIrBytes(n, f, 6, 14);                      // seccion 2: 64 bits
  addIrPair(n, IR_BIT_MARK, IR_SECT_SPACE);
  addIrBytes(n, f, 14, 21);                     // seccion 3: 56 bits
  addIrPair(n, IR_BIT_MARK, IR_SECT_SPACE);
  irItemCount = n;                              // 172 items
}

// Encola una trama con el estado actual. Todas llevan la temperatura de
// REFERENCIA (st.ref), como haria el control real.
// forceSwing: la orden de swing siempre lleva el bit de swing en 1.
void sendIR(uint8_t cmd, bool powerFlag, bool forceSwing = false) {
  if (irCount >= IR_QUEUE_SIZE) {               // cola llena: se descarta la mas vieja
    irHead = (irHead + 1) % IR_QUEUE_SIZE;
    irCount--;
  }
  buildFrame(irQueue[(irHead + irCount) % IR_QUEUE_SIZE],
             st.mode, st.ref, st.fan, forceSwing || st.swing, cmd, powerFlag);
  irCount++;
}

// No bloqueante: carga el RMT y sigue. Se llama en cada vuelta del loop().
void processIrQueue() {
  uint32_t now = millis();

  if (irBusy) {
    if (rmt_wait_tx_done(IR_CHANNEL, 0) == ESP_OK) {
      irBusy = false;
      lastIrTxEnd = now;
    }
    return;
  }
  if (irCount == 0) return;
  if (irSentOnce && (uint32_t)(now - lastIrTxEnd) < IR_FRAME_GAP_MS) return;

  const uint8_t* f = irQueue[irHead];
  buildIrItems(f);
  esp_err_t err = rmt_write_items(IR_CHANNEL, irItems, irItemCount, false);
  if (err != ESP_OK) {
    Serial.printf("[IR] Error RMT al transmitir: %d (trama descartada)\n", (int)err);
  } else {
    irBusy = true;
    irSentOnce = true;
    // Log: el comando y la temperatura salen de la propia trama (bytes 15 y 3)
    Serial.printf("IR cmd=0x%02X ref=%u: ", f[15], (unsigned)((f[3] >> 4) + 16));
    for (int i = 0; i < 21; i++) Serial.printf("%02X ", f[i]);
    Serial.println();
  }
  // La trama sale de la cola siempre: si el RMT falla no se reintenta en bucle
  irHead = (irHead + 1) % IR_QUEUE_SIZE;
  irCount--;
}

// ============================================================
// 7. LOGICA DEL AIRE
// ============================================================

// Alterna el power (lo usan la pagina y el pulsador fisico)
void togglePower() {
  st.power = !st.power;                 // estimado
  if (!st.power) sleepActive = false;   // apagado: el temporizador ya no tiene sentido
  sendIR(CMD_POWER, true);
  saveState();
}

// Fin del temporizador: apaga solo si el aire figura encendido
// (el power es un toggle: si estuviera apagado, la orden lo ENCENDERIA)
void checkSleepTimer() {
  if (!sleepActive || (int32_t)(millis() - sleepEndMs) < 0) return;
  sleepActive = false;
  if (st.power) {
    togglePower();
    Serial.println("Temporizador cumplido: aire apagado");
  }
}

// ============================================================
// 8. API HTTP
// ============================================================

void replyState() {
  bool connected = !apMode && WiFi.status() == WL_CONNECTED;
  String ip  = apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  String net = apMode ? String(AP_SSID) : (connected ? WiFi.SSID() : wifiSsid);

  String j = "{\"power\":" + String(st.power ? "true" : "false") +
             ",\"mode\":" + st.mode +
             ",\"temp\":" + st.temp +
             ",\"fan\":" + st.fan +
             ",\"swing\":" + String(st.swing ? "true" : "false") +
             ",\"timer\":" + String(sleepRemaining()) +
             ",\"ap\":" + String(apMode ? "true" : "false") +
             ",\"ip\":\"" + ip + "\"" +
             ",\"ssid\":\"" + jsonEscape(net) + "\"" +
             ",\"rssi\":" + (connected ? (int)WiFi.RSSI() : 0) +
             ",\"uptime\":" + String(millis() / 1000) + "}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

// Lee y valida el parametro "value". Si falla, ya responde el error.
bool needValue(long& v, long lo, long hi) {
  if (!server.hasArg("value")) { server.send(400, "text/plain", "falta value"); return false; }
  v = server.arg("value").toInt();
  if (v < lo || v > hi)        { server.send(400, "text/plain", "fuera de rango"); return false; }
  return true;
}

// ---- Ordenes que SE ENVIAN por IR ----

void handlePower() { togglePower(); replyState(); }

void handleMode() {
  long v; if (!needValue(v, 0, 4)) return;
  st.mode = v;
  sendIR(CMD_MODE, false);
  saveState(); replyState();
}

void handleFan() {
  long v; if (!needValue(v, 0, 5)) return;
  st.fan = v;
  sendIR(CMD_FAN, false);
  saveState(); replyState();
}

// El aire alterna: una orden prende la oscilacion, la siguiente la apaga
void handleSwing() {
  st.swing = !st.swing;
  sendIR(CMD_SWING, false, true);
  saveState(); replyState();
}

// value = grados a subir (+) o bajar (-). Una trama por grado.
void handleTempStep() {
  long v; if (!needValue(v, -14, 14)) return;
  long target = constrain((long)st.temp + v, 16L, 30L);
  int  dir = (target > st.temp) ? 1 : -1;
  for (long i = labs(target - (long)st.temp); i > 0; i--) {
    st.ref = constrain((int)st.ref + dir, 16, 31);
    sendIR(CMD_TEMP, false);            // se encola; el espaciado lo maneja processIrQueue()
  }
  st.temp = target;
  saveState(); replyState();
}

// ---- Correcciones del estimado (NO envian nada) ----

void handleSync() {
  long v; if (!needValue(v, 0, 1)) return;
  st.power = (v == 1);
  if (!st.power) sleepActive = false;
  saveState(); replyState();
}

void handleSyncTemp() {
  long v; if (!needValue(v, 16, 30)) return;
  st.temp = v;
  saveState(); replyState();
}

void handleSyncSwing() {
  long v; if (!needValue(v, 0, 1)) return;
  st.swing = (v == 1);
  saveState(); replyState();
}

// ---- Temporizador: value = minutos (0 cancela) ----

void handleTimer() {
  long v; if (!needValue(v, 0, 720)) return;
  if (v == 0) {
    sleepActive = false;
  } else if (!st.power) {
    server.send(409, "text/plain", "el aire figura apagado");
    return;
  } else {
    sleepEndMs = millis() + (uint32_t)v * 60000UL;
    sleepActive = true;
  }
  replyState();
}

// ---- WiFi: guarda nuevas credenciales y reinicia (recuperar el equipo sin recompilar) ----

void handleWifiSave() {
  if (!server.hasArg("ssid")) { server.send(400, "text/plain", "falta ssid"); return; }
  String s = server.arg("ssid"); s.trim();
  String p = server.arg("pass");

  if (s.length() == 0) { server.send(400, "text/plain", "SSID vacio"); return; }
  if (s.length() > 32) { server.send(400, "text/plain", "SSID demasiado largo"); return; }
  if (p.length() > 64) { server.send(400, "text/plain", "clave demasiado larga"); return; }
  // Valida: vacia (red abierta), 8..63 caracteres, o 64 (PSK hexadecimal)
  if (p.length() > 0 && p.length() < 8) {
    server.send(400, "text/plain", "la clave debe tener 8 caracteres o mas");
    return;
  }

  prefs.putString("wifi_ssid", s);
  prefs.putString("wifi_pass", p);
  Serial.printf("[WiFi] Nueva configuracion guardada: \"%s\". Reiniciando...\n", s.c_str());
  server.send(200, "application/json", "{\"ok\":true}");
  server.client().stop();
  delay(600);
  ESP.restart();
}

// ============================================================
// 9. PAGINA WEB
// ============================================================

const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Aire Estudio</title>
<style>
:root {
  --bg: #0b1120; --surface: #151e30; --surface2: #1c2940; --border: #293750;
  --text: #edf3ff; --muted: #91a0b8; --accent: #38bdf8; --accent-dark: #082f49;
  --green: #34d399; --red: #fb7185; --radius: 18px;
}

* { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
[hidden] { display: none !important; }

body {
  margin: 0; min-height: 100vh; min-height: 100dvh; padding: 35px 22px;
  background: radial-gradient(ellipse at 50% -15%, #1c3a59 0%, transparent 55%), var(--bg);
  color: var(--text); font-family: Inter, system-ui, -apple-system, sans-serif;
  display: flex; justify-content: center;
}

main {
  width: 100%; max-width: 950px; display: grid; gap: 18px; align-content: start;
  grid-template-columns: repeat(2, minmax(0, 1fr));
}

/* ---- Encabezado ---- */
header {
  grid-column: 1 / -1; display: flex; justify-content: space-between; align-items: center;
  padding: 0 3px 12px; margin-bottom: 4px;
}
h1 { margin: 0; font-size: 1.65rem; font-weight: 750; letter-spacing: -0.7px; }
.header-right { display: flex; align-items: center; gap: 13px; }

#conn { color: var(--muted); font-size: .85rem; font-weight: 600; }
#conn::before {
  content: ""; display: inline-block; width: 8px; height: 8px; margin-right: 7px;
  border-radius: 50%; background: var(--red);
}
#conn.ok::before { background: var(--green); box-shadow: 0 0 10px #34d39980; }

#settingsBtn {
  width: 42px; height: 42px; display: flex; align-items: center; justify-content: center;
  border: 1px solid var(--border); border-radius: 13px; background: var(--surface);
  color: var(--muted); cursor: pointer; transition: .2s;
}
#settingsBtn:hover { color: var(--accent); border-color: var(--accent); background: var(--surface2); }
#settingsBtn svg { width: 20px; height: 20px; }

/* ---- Tarjetas ---- */
.card {
  min-width: 0; padding: 23px; border: 1px solid var(--border); border-radius: var(--radius);
  background: linear-gradient(145deg, #19253a, #131d2e); box-shadow: 0 8px 25px #00000018;
}
.card:hover { border-color: #3b506e; }
.full { grid-column: 1 / -1; }

.lbl {
  margin-bottom: 17px; color: var(--muted); font-size: .76rem; font-weight: 750;
  letter-spacing: 1.2px; text-transform: uppercase;
}
.rowlbl { display: flex; justify-content: space-between; align-items: center; gap: 10px; }

/* ---- Power ---- */
#power {
  width: 100%; min-height: 75px; border: 1px solid var(--border); border-radius: 15px;
  background: var(--surface2); color: var(--text); font-size: 1.15rem; font-weight: 700;
  cursor: pointer; transition: .2s;
}
#power:hover { background: #263750; border-color: var(--accent); }
#power.on {
  background: linear-gradient(110deg, #0e7490, #0284c7); border-color: #38bdf8;
  color: #fff; box-shadow: 0 5px 20px #0284c730;
}
#power:active, button:active { transform: scale(.97); }

/* ---- Temperatura ---- */
.temp { display: flex; align-items: center; justify-content: space-between; gap: 12px; }
.temp button {
  width: 57px; height: 57px; flex-shrink: 0; border: 1px solid var(--border); border-radius: 16px;
  background: var(--surface2); color: var(--accent); font-size: 2rem; cursor: pointer; transition: .2s;
}
.temp button:hover { background: #263750; border-color: var(--accent); }
#tval {
  font-size: 4.2rem; font-weight: 750; letter-spacing: -3px; text-align: center;
  font-variant-numeric: tabular-nums;
}
#tval small { margin-left: 4px; color: var(--muted); font-size: 1.4rem; letter-spacing: 0; }
#tcard.sync { border-color: var(--accent); box-shadow: 0 0 0 2px #38bdf825; }

/* ---- Chips (modos, ventilador, swing, botones del temporizador) ---- */
.chips { display: flex; flex-wrap: wrap; gap: 9px; }
.chip {
  flex: 1 1 auto; min-height: 43px; padding: 10px 13px; border: 1px solid var(--border);
  border-radius: 12px; background: var(--surface2); color: var(--muted);
  font-size: .9rem; font-weight: 600; cursor: pointer; transition: .2s;
}
.chip:hover { border-color: var(--accent); color: var(--text); }
.chip.sel { background: var(--accent-dark); border-color: var(--accent); color: #7dd3fc; }
#swingBtn { width: 100%; min-height: 52px; font-size: .95rem; }

/* ---- Temporizador ---- */
#tmClock {
  margin: 8px 0 22px; color: var(--accent); font-size: 3rem; font-weight: 750;
  text-align: center; letter-spacing: 2px; font-variant-numeric: tabular-nums;
}

/* ---- Campos de texto ---- */
.custom { display: flex; gap: 9px; margin-top: 12px; }
.custom input {
  width: 100%; min-width: 0; padding: 12px 14px; border: 1px solid var(--border);
  border-radius: 12px; outline: none; background: #0d1728; color: var(--text); font-size: .95rem;
}
.custom input:focus { border-color: var(--accent); }
.custom input::placeholder { color: #64748b; }
.custom > input { flex: 1 1 0; }
.custom .chip { flex: 0 0 auto; }

/* ---- Informacion secundaria ---- */
.hint {
  display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 9px;
  margin-top: 16px; color: var(--muted); font-size: .78rem; line-height: 1.5;
}
.hint button, .mini {
  padding: 6px 10px; border: 1px solid var(--border); border-radius: 9px;
  background: var(--surface2); color: var(--muted); font-size: .75rem; cursor: pointer; transition: .2s;
}
.hint button:hover, .mini:hover { border-color: var(--accent); color: var(--accent); }

/* ---- Configuracion WiFi ---- */
#wifiSettings { border-color: #31506a; background: linear-gradient(145deg, #192b40, #131e30); }
.settings-title { display: flex; align-items: center; justify-content: space-between; margin-bottom: 18px; }
.settings-title .lbl { margin: 0; color: var(--accent); }
#settingsClose { border: 0; background: transparent; color: var(--muted); font-size: 1.7rem; cursor: pointer; }
#settingsClose:hover { color: var(--text); }
#wifiInfo { margin-bottom: .7rem; color: var(--muted); font-size: .85rem; line-height: 1.6; }

.custom .passbox { position: relative; flex: 1 1 0; min-width: 0; }
.custom .passbox input { padding-right: 62px; }
.eye {
  position: absolute; right: 6px; top: 50%; transform: translateY(-50%); padding: 6px 9px;
  border: 0; border-radius: 8px; background: transparent; color: var(--muted);
  font-size: .78rem; font-weight: 600; cursor: pointer;
}
.eye:hover { color: var(--accent); }
.eye:active { transform: translateY(-50%) scale(.97); }

#wSave { width: 100%; background: var(--accent-dark); border-color: var(--accent); color: #7dd3fc; }
#wSave:hover { background: #075985; color: #fff; }

/* ---- Aviso (toast) ---- */
#toast {
  position: fixed; bottom: 25px; left: 50%; transform: translateX(-50%); z-index: 10;
  max-width: calc(100% - 30px); padding: 12px 20px; border: 1px solid var(--border);
  border-radius: 12px; background: #1e293b; color: var(--text); font-size: .88rem;
  text-align: center; box-shadow: 0 8px 25px #00000050; opacity: 0; pointer-events: none;
  transition: opacity .25s;
}
#toast.show { opacity: 1; }

.disabled { opacity: .4; pointer-events: none; }

/* ---- PC: tarjetas mas compactas para ver todo sin scrollear ---- */
@media (min-width: 651px) {
  body { padding: 20px 22px; }
  main { max-width: 860px; gap: 12px; }
  header { padding-bottom: 4px; margin-bottom: 0; }
  h1 { font-size: 1.35rem; }
  .card { padding: 15px 18px; border-radius: 15px; }
  .lbl { margin-bottom: 10px; }
  #power { min-height: 50px; font-size: 1.05rem; border-radius: 13px; }
  .temp button { width: 46px; height: 46px; font-size: 1.6rem; border-radius: 13px; }
  #tval { font-size: 3rem; letter-spacing: -2px; }
  #tval small { font-size: 1.1rem; }
  .chips { gap: 7px; }
  .chip { min-height: 36px; padding: 7px 11px; font-size: .85rem; }
  #swingBtn { min-height: 40px; }
  #tmClock { font-size: 2.2rem; margin: 2px 0 12px; }
  .custom { margin-top: 8px; }
  .custom input { padding: 9px 12px; }
  .hint { margin-top: 10px; }
}

/* ---- Celular ---- */
@media (max-width: 650px) {
  body { padding: 18px 13px 30px; }
  main { grid-template-columns: 1fr; gap: 13px; }
  header { margin-bottom: 5px; padding-bottom: 10px; }
  h1 { font-size: 1.35rem; }
  .card { padding: 19px; border-radius: 16px; }
  #power { min-height: 67px; }
  #tval { font-size: 3.7rem; }
  .temp button { width: 53px; height: 53px; }
  .chip { min-height: 45px; }
  #tmClock { font-size: 2.6rem; }
  #wifiSettings .custom { flex-direction: column; }   /* SSID y clave uno debajo del otro */
}

/* ---- Pantallas muy chicas ---- */
@media (max-width: 360px) {
  body { padding: 13px 9px; }
  .card { padding: 16px; }
  .hint { font-size: .72rem; }
  .temp button { width: 47px; height: 47px; }
  #tval { font-size: 3.2rem; }
}
</style>
</head>

<body>
<main>

  <header>
    <h1>Aire &middot; Estudio</h1>
    <div class="header-right">
      <span id="conn">sin conexión</span>
      <button id="settingsBtn" type="button" aria-label="Configuración WiFi"
              aria-expanded="false" aria-controls="wifiSettings" title="Configuración WiFi">
        <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"
             stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">
          <circle cx="12" cy="12" r="3"></circle>
          <path d="M12 2v2m0 16v2M4.93 4.93l1.42 1.42m11.3 11.3 1.42 1.42M2 12h2m16 0h2M4.93 19.07l1.42-1.42m11.3-11.3 1.42-1.42"></path>
          <circle cx="12" cy="12" r="8"></circle>
        </svg>
      </button>
    </div>
  </header>

  <!-- Configuración WiFi -->
  <section class="card full" id="wifiSettings" hidden>
    <div class="settings-title">
      <div class="lbl">Configuración WiFi</div>
      <button id="settingsClose" type="button" aria-label="Cerrar ajustes">&times;</button>
    </div>

    <div class="lbl rowlbl">
      <span>Estado de la red</span>
      <span class="mini" id="wifiState">...</span>
    </div>
    <div id="wifiInfo">...</div>

    <div class="custom">
      <input id="wSsid" placeholder="Red WiFi 2.4 GHz" autocomplete="off">
      <div class="passbox">
        <input id="wPass" type="password" placeholder="Clave (8+ caracteres)" autocomplete="new-password">
        <button class="eye" id="wShow" type="button" aria-label="Mostrar clave">Ver</button>
      </div>
    </div>
    <div class="custom">
      <button class="chip" id="wSave">Guardar y reiniciar</button>
    </div>

    <div class="hint">
      Si no conecta, uní el celular a la red <b>AP-AireEstudio</b> (clave <b>LA_QUE_ELEGISTE</b>)
      y abrí <b>http://192.168.4.1</b>.
    </div>
  </section>

  <!-- Power -->
  <div class="card full">
    <button id="power">Encender / Apagar</button>
    <div class="hint">
      <span id="phint">Estado estimado: ...</span>
      <span><button id="sOn">Está ON</button> <button id="sOff">Está OFF</button></span>
    </div>
  </div>

  <!-- Temperatura -->
  <div class="card" id="tcard">
    <div class="lbl rowlbl">
      <span>Temperatura</span>
      <button class="mini" id="tsync">Emparejar</button>
    </div>
    <div class="temp" id="tctl">
      <button id="tdown">&minus;</button>
      <div id="tval">--<small>°C</small></div>
      <button id="tup">+</button>
    </div>
    <div class="hint" id="tsyncbox" hidden>
      <span>Poné el número que muestra el aire. No se envía nada.</span>
      <span><button class="mini" id="tok">Confirmar</button> <button class="mini" id="tcancel">Cancelar</button></span>
    </div>
  </div>

  <!-- Modo -->
  <div class="card">
    <div class="lbl">Modo</div>
    <div class="chips" id="modes"></div>
  </div>

  <!-- Ventilador -->
  <div class="card">
    <div class="lbl">Ventilador</div>
    <div class="chips" id="fans"></div>
  </div>

  <!-- Swing -->
  <div class="card">
    <div class="lbl">Aleta (swing)</div>
    <button class="chip" id="swingBtn">Oscilación</button>
    <div class="hint">
      <span id="shint">Estado estimado: ...</span>
      <span><button id="swOn">Oscila</button> <button id="swOff">Quieta</button></span>
    </div>
  </div>

  <!-- Temporizador -->
  <div class="card full" id="timercard">
    <div class="lbl">Temporizador de apagado</div>

    <div id="tmIdle">
      <div class="chips" id="tmPresets"></div>
      <div class="custom">
        <input id="tmMin" type="number" min="1" max="720" inputmode="numeric" placeholder="minutos (1-720)">
        <button class="chip" id="tmGo">Iniciar</button>
      </div>
    </div>

    <div id="tmRun" hidden>
      <div id="tmClock">00:00:00</div>
      <div class="chips">
        <button class="chip" id="tmPlus">+15 min</button>
        <button class="chip" id="tmCancel">Cancelar</button>
      </div>
    </div>

    <div class="hint" id="tmHint"></div>
  </div>

</main>

<div id="toast"></div>

<script>
// ---------- Datos ----------
const MODES   = [[2,'Frío'],[0,'Calor'],[3,'Seco'],[4,'Ventilar'],[1,'Auto']];
const FANS    = [[0,'Auto'],[1,'1'],[2,'2'],[3,'3'],[4,'4'],[5,'5']];
const PRESETS = [[30,'30 min'],[60,'1 h'],[120,'2 h'],[180,'3 h'],[240,'4 h'],[360,'6 h']];

// ---------- Estado de la página ----------
let S = null;                         // último estado recibido del ESP32
let tTimer = null;                    // espera para juntar toques de temperatura
let pend = 0, inflight = 0;           // grados pendientes / en vuelo (temperatura optimista)
let syncing = false, syncTemp = 24;   // modo "Emparejar"
let tEnd = 0;                         // instante (ms) en que termina el temporizador

const $   = id => document.getElementById(id);
const pad = n => String(n).padStart(2, '0');

// ---------- Utilidades de UI ----------
function toast(t) {
  const el = $('toast');
  el.textContent = t;
  el.classList.add('show');
  clearTimeout(toast.t);
  toast.t = setTimeout(() => el.classList.remove('show'), 1800);
}

function chips(id, list, onPick) {
  const box = $(id);
  box.innerHTML = '';
  list.forEach(([v, name]) => {
    const b = document.createElement('button');
    b.className = 'chip';
    b.textContent = name;
    b.dataset.v = v;
    b.onclick = () => onPick(v);
    box.appendChild(b);
  });
}

// ---------- Comunicación con el ESP32 ----------
// Solo se reintentan los GET (idempotentes). Reenviar un POST podría ejecutar
// dos veces un toggle (power/swing) o sumar dos veces un paso de temperatura.
async function api(path, method, tries) {
  const m = method || 'POST';
  if (tries === undefined) tries = (m === 'GET') ? 1 : 0;

  try {
    const r = await fetch(path, { method: m });
    if (!r.ok) throw new Error(await r.text());

    S = await r.json();
    tEnd = S.timer > 0 ? Date.now() + S.timer * 1000 : 0;
    $('conn').textContent = 'conectado';
    $('conn').className = 'ok';
    render();

  } catch (e) {
    $('conn').textContent = 'sin conexión';
    $('conn').className = '';

    if (e instanceof TypeError && tries > 0) {
      await new Promise(r => setTimeout(r, 800));
      return api(path, m, tries - 1);
    }
    if (m !== 'GET') toast('Error: ' + e.message);
  }
}

// ---------- Render ----------
function render() {
  if (!S) return;

  // Power
  $('power').textContent = S.power ? 'Apagar' : 'Encender';
  $('power').classList.toggle('on', S.power);
  $('phint').textContent = 'Estado estimado: ' + (S.power ? 'encendido' : 'apagado');

  // Temperatura (en Seco/Ventilar/Auto el control real no deja cambiarla)
  $('tval').firstChild.nodeValue = syncing ? syncTemp : S.temp + inflight + pend;
  $('tctl').classList.toggle('disabled', !syncing && S.mode !== 2 && S.mode !== 0);

  // Modo, ventilador, swing
  const mark = (id, val) =>
    document.querySelectorAll('#' + id + ' .chip')
      .forEach(c => c.classList.toggle('sel', +c.dataset.v === +val));
  mark('modes', S.mode);
  mark('fans', S.fan);

  $('swingBtn').classList.toggle('sel', S.swing);
  $('swingBtn').textContent = S.swing ? 'Oscilando (tocar para detener)' : 'Quieta (tocar para oscilar)';
  $('shint').textContent = 'Estado estimado: ' + (S.swing ? 'oscilando' : 'quieta');

  // WiFi
  const wifiOk = !S.ap && S.rssi !== 0;
  $('wifiState').textContent = S.ap ? 'MODO CONFIGURACIÓN' : (wifiOk ? 'CONECTADO' : 'SIN CONEXIÓN');
  $('wifiState').style.color = S.ap ? '#ffb74d' : (wifiOk ? 'var(--accent)' : 'var(--red)');
  $('wifiInfo').textContent = S.ap
    ? 'Red: ' + S.ssid + ' · http://' + S.ip + '/'
    : 'Red: ' + S.ssid + ' · IP ' + S.ip + (wifiOk ? ' · ' + S.rssi + ' dBm' : '');

  // Temporizador
  const run = tEnd > 0;
  $('tmIdle').hidden = run;
  $('tmRun').hidden = !run;
  $('timercard').classList.toggle('disabled', !S.power && !run);
  $('tmHint').textContent = (!S.power && !run)
    ? 'Encendé el aire para usar el temporizador'
    : run ? 'El aire se apagará solo al llegar a cero'
          : 'Al terminar la cuenta, el aire se apaga';
  tick();
}

// ---------- Temperatura ----------
function sendTemp(delta) {
  if (!S) return;

  if (syncing) {
    syncTemp = Math.max(16, Math.min(30, syncTemp + delta));
    render();
    return;
  }

  const cur = S.temp + inflight + pend;
  const nt  = Math.max(16, Math.min(30, cur + delta));
  if (nt === cur) return;

  pend += nt - cur;
  render();

  clearTimeout(tTimer);               // junta varios toques; el aire recibe un paso por grado
  tTimer = setTimeout(() => {
    tTimer = null;
    inflight = pend;
    pend = 0;
    api('/api/tempstep?value=' + inflight).finally(() => { inflight = 0; render(); });
  }, 450);
}

function endSync() {
  syncing = false;
  $('tsyncbox').hidden = true;
  $('tcard').classList.remove('sync');
  render();
}

// ---------- Temporizador ----------
function tick() {
  if (!tEnd) return;
  const s = Math.max(0, Math.round((tEnd - Date.now()) / 1000));
  $('tmClock').textContent =
    pad(Math.floor(s / 3600)) + ':' + pad(Math.floor(s % 3600 / 60)) + ':' + pad(s % 60);

  if (s === 0 && !tick.waiting) {     // al llegar a cero, pedir el estado real
    tick.waiting = true;
    setTimeout(() => { tick.waiting = false; api('/api/state', 'GET'); }, 2500);
  }
}

function startTimer(m) {
  m = Math.round(m);
  if (!(m >= 1 && m <= 720)) { toast('Ingresá entre 1 y 720 minutos'); return; }
  api('/api/timer?value=' + m);
}

// ---------- Panel WiFi ----------
// Muestra u oculta el panel (sin argumento, alterna).
function toggleWifiSettings(show) {
  const panel = $('wifiSettings');
  const visible = (show === undefined) ? panel.hidden : show;
  panel.hidden = !visible;
  $('settingsBtn').setAttribute('aria-expanded', visible ? 'true' : 'false');

  // Al abrir, precargar el nombre de la red actual (si no es el AP y el campo está vacío)
  if (visible && S && !S.ap && !$('wSsid').value) $('wSsid').value = S.ssid;
}

function toggleWifiPass() {
  const pass = $('wPass');
  const show = pass.type === 'password';
  pass.type = show ? 'text' : 'password';
  $('wShow').textContent = show ? 'Ocultar' : 'Ver';
  $('wShow').setAttribute('aria-label', show ? 'Ocultar clave' : 'Mostrar clave');
}

// ---------- Eventos ----------
// Panel WiFi
$('settingsBtn').onclick   = () => toggleWifiSettings();
$('settingsClose').onclick = () => toggleWifiSettings(false);
$('wShow').onclick         = toggleWifiPass;
document.addEventListener('keydown', e => { if (e.key === 'Escape') toggleWifiSettings(false); });

$('wSave').onclick = async () => {
  const ssid = $('wSsid').value.trim();
  const pass = $('wPass').value;
  if (!ssid) { toast('Ingresá el nombre de la red'); return; }

  try {
    const r = await fetch('/api/wifi', {
      method: 'POST',
      headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
      body: new URLSearchParams({ ssid, pass })
    });
    if (!r.ok) throw new Error(await r.text());
    toast('Guardado. Reiniciando...');
    $('conn').textContent = 'reiniciando';
    $('conn').className = '';
  } catch (e) {
    toast('Error: ' + e.message);
  }
};

// Power
$('power').onclick = () => api('/api/power');
$('sOn').onclick   = () => { api('/api/sync?value=1'); toast('Marcado como encendido'); };
$('sOff').onclick  = () => { api('/api/sync?value=0'); toast('Marcado como apagado'); };

// Temperatura
$('tup').onclick   = () => sendTemp(+1);
$('tdown').onclick = () => sendTemp(-1);
$('tsync').onclick = () => {
  if (!S) return;
  syncing = true;
  syncTemp = S.temp;
  $('tsyncbox').hidden = false;
  $('tcard').classList.add('sync');
  render();
};
$('tok').onclick = () => {
  const v = syncTemp;
  endSync();
  api('/api/synctemp?value=' + v);
  toast('Temperatura emparejada');
};
$('tcancel').onclick = endSync;

// Modo, ventilador, swing
chips('modes', MODES, v => api('/api/mode?value=' + v));
chips('fans',  FANS,  v => api('/api/fan?value=' + v));
$('swingBtn').onclick = () => api('/api/swing');
$('swOn').onclick  = () => { api('/api/syncswing?value=1'); toast('Marcado como oscilando'); };
$('swOff').onclick = () => { api('/api/syncswing?value=0'); toast('Marcado como quieta'); };

// Temporizador
chips('tmPresets', PRESETS, m => startTimer(m));
$('tmGo').onclick     = () => startTimer(parseFloat($('tmMin').value));
$('tmPlus').onclick   = () => startTimer(Math.ceil(Math.max(0, tEnd - Date.now()) / 60000) + 15);
$('tmCancel').onclick = () => api('/api/timer?value=0');

// ---------- Arranque ----------
setInterval(tick, 1000);
api('/api/state', 'GET');
setInterval(() => { if (!tTimer && !inflight) api('/api/state', 'GET'); }, 5000);
</script>
</body>
</html>
)rawliteral";

// ============================================================
// 10. WIFI (no bloqueante)
// ============================================================
// Flujo:
//   setup()      -> initWifi() lanza el primer intento y sigue (no espera).
//   manageWifi() -> se llama en cada vuelta del loop() y avanza la maquina de estados:
//     CONNECTING --conecta----------------------------> ONLINE
//     CONNECTING --pasan WIFI_TIMEOUT_MS sin conectar--> OFFLINE (AP + reintentos)
//     OFFLINE    --conecta en un reintento-------------> ONLINE (apaga el AP)
//     ONLINE     --se cae la conexion------------------> CONNECTING (nuevo tiempo de gracia)

// Ajustes de radio. El Super Mini tiene antena chica y consume mucho: a maxima
// potencia algunas unidades no autentican. 8.5 dBm es estable en estas placas.
void applyWifiTuning() {
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
}

void beginWifiAttempt() {
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  applyWifiTuning();                    // despues de begin(): en el C3 Super Mini asi es estable
  wifiAttemptMs = millis();
}

// Primer intento al arrancar: NO espera el resultado.
void initWifi() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setAutoReconnect(true);
  Serial.printf("WiFi: conectando a \"%s\" (en segundo plano)\n", wifiSsid.c_str());
  beginWifiAttempt();
  wifiState = WIFI_CONNECTING;
}

// Red de rescate para reconfigurar desde el celular. AP+STA para que el equipo
// siga intentando conectarse a la red mientras el AP esta disponible.
void startAccessPoint() {
  // Con el router ausente, el auto-reconnect barre canales sin parar y le saca la
  // radio al AP: el celular se conecta pero el trafico se corta. Se apaga mientras
  // dure el AP; los reintentos los hace manageWifi() cada WIFI_RETRY_MS.
  WiFi.setAutoReconnect(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.disconnect();                    // corta el intento de STA que seguia en curso
  apMode = WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL);
  applyWifiTuning();

  if (apMode) {
    Serial.println("WiFi: MODO CONFIGURACION (punto de acceso + reintentos)");
    Serial.printf("  1) Conectate a la red \"%s\" (clave: %s)\n", AP_SSID, AP_PASS);
    Serial.printf("  2) Abri http://%s/ en el navegador\n", WiFi.softAPIP().toString().c_str());
    Serial.println("  3) Guarda tu red y clave en la tarjeta WiFi y espera el reinicio.");
    Serial.printf("  Mientras tanto reintenta la red cada %u s.\n", (unsigned)(WIFI_RETRY_MS / 1000));
  } else {
    Serial.println("WiFi: ERROR, no se pudo iniciar el punto de acceso");
  }
}

// Se ejecuta una vez cuando se logra la conexion (desde CONNECTING u OFFLINE)
void onWifiConnected() {
  if (apMode) {                         // ya no hace falta el AP de rescate
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    applyWifiTuning();
    apMode = false;
  }
  wifiState = WIFI_ONLINE;
  WiFi.setAutoReconnect(true);          // ya conectado: que se recupere solo si se cae

  Serial.println("WiFi: CONECTADO");
  Serial.printf("  IP: %s   RSSI: %d dBm\n", WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());

  if (mdnsStarted) MDNS.end();          // reiniciar mDNS sobre la interfaz actual
  mdnsStarted = MDNS.begin(HOSTNAME);
  Serial.printf("  http://%s/", WiFi.localIP().toString().c_str());
  if (mdnsStarted) Serial.printf("   |   http://%s.local/", HOSTNAME);
  Serial.println();
}

// Se llama en cada vuelta del loop(): nunca bloquea.
void manageWifi() {
  static uint32_t lastRetry = 0, lastHeartbeat = 0;
  uint32_t now = millis();
  bool connected = (WiFi.status() == WL_CONNECTED);

  switch (wifiState) {
    case WIFI_CONNECTING:
      if (connected) {
        onWifiConnected();
      } else if (now - wifiAttemptMs >= WIFI_TIMEOUT_MS) {
        Serial.printf("WiFi: NO conecto en %u s (status=%d)\n",
                      (unsigned)(WIFI_TIMEOUT_MS / 1000), (int)WiFi.status());
        startAccessPoint();
        wifiState = WIFI_OFFLINE;
        lastRetry = now;
      }
      break;

    case WIFI_ONLINE:
      if (!connected) {
        Serial.printf("[WiFi] Conexion perdida (status=%d). Reintentando...\n", (int)WiFi.status());
        wifiState = WIFI_CONNECTING;    // el auto-reconnect trabaja; si no vuelve, se levanta el AP
        wifiAttemptMs = now;
      }
      break;

    case WIFI_OFFLINE:
      if (connected) {
        onWifiConnected();
      } else if (now - lastRetry >= WIFI_RETRY_MS && WiFi.softAPgetStationNum() == 0) {
        // No se reintenta mientras alguien usa el AP: el cambio de canal lo cortaria.
        lastRetry = now;
        Serial.println("[WiFi] Reintentando conectar a la red...");
        WiFi.disconnect();
        beginWifiAttempt();
      }
      break;
  }

  statusLed(wifiState != WIFI_ONLINE);  // encendido = sin WiFi / modo AP

  if (now - lastHeartbeat >= HEARTBEAT_MS) {   // latido: el monitor serie nunca parece "muerto"
    lastHeartbeat = now;
    printStatus();
  }
}

// ============================================================
// 11. PULSADOR FISICO
// ============================================================
// Una orden de power por pulsacion, con antirrebote.

void checkButton() {
  static bool     lastRaw = HIGH, stable = HIGH;
  static uint32_t lastChange = 0;
  bool raw = digitalRead(BUTTON_PIN);
  uint32_t now = millis();

  if (raw != lastRaw) { lastRaw = raw; lastChange = now; }
  if (now - lastChange >= BUTTON_DEBOUNCE_MS && raw != stable) {
    stable = raw;
    if (stable == LOW) {                // flanco de bajada = pulsacion
      Serial.println("Pulsador: toggle power");
      togglePower();
    }
  }
}

// ============================================================
// 12. SETUP / LOOP
// ============================================================

void setupRoutes() {
  server.on("/",          HTTP_GET, []() { server.send_P(200, "text/html", PAGE); });
  server.on("/api/state", HTTP_GET, replyState);
  server.onNotFound([]() { server.send(404, "text/plain", "no encontrado"); });

  // Ordenes que se envian por IR
  server.on("/api/power",    HTTP_POST, handlePower);
  server.on("/api/mode",     HTTP_POST, handleMode);
  server.on("/api/fan",      HTTP_POST, handleFan);
  server.on("/api/swing",    HTTP_POST, handleSwing);
  server.on("/api/tempstep", HTTP_POST, handleTempStep);

  // Correcciones del estimado (no envian nada)
  server.on("/api/sync",      HTTP_POST, handleSync);
  server.on("/api/synctemp",  HTTP_POST, handleSyncTemp);
  server.on("/api/syncswing", HTTP_POST, handleSyncSwing);

  // Temporizador y WiFi
  server.on("/api/timer", HTTP_POST, handleTimer);
  server.on("/api/wifi",  HTTP_POST, handleWifiSave);

  server.begin();
}

void setup() {
  pinMode(STATUS_LED_PIN, OUTPUT);
  statusLed(false);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Serial.begin(115200);
  delay(400);                           // el USB CDC necesita un instante
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);             // no bloquear si el monitor esta cerrado
#endif

  Serial.println();
  Serial.println("==========================================");
  Serial.println(" Aire Estudio - ESP32-C3 Super Mini");
  Serial.println("==========================================");
  Serial.printf("Chip: %s rev %d | CPU %u MHz | Flash %u MB\n",
                ESP.getChipModel(), (int)ESP.getChipRevision(),
                (unsigned)getCpuFrequencyMhz(),
                (unsigned)(ESP.getFlashChipSize() / (1024UL * 1024UL)));
  Serial.printf("Reset anterior: %s\n", resetReasonStr());
  Serial.printf("LED de estado: GPIO%u | LED IR: GPIO%u | Pulsador: GPIO%u\n",
                STATUS_LED_PIN, IR_LED_PIN, BUTTON_PIN);

  setupIrRmt();
  prefs.begin("aire", false);
  loadState();
  loadWifi();

  initWifi();                           // lanza la conexion en segundo plano (no espera)
  setupRoutes();                        // el servidor queda listo de inmediato
  Serial.println("Servidor web: puerto 80 listo");
}

void loop() {
  server.handleClient();
  manageWifi();
  checkButton();
  checkSleepTimer();
  processIrQueue();                     // transmision RMT no bloqueante
  flushState();                         // flash solo cuando el IR esta libre
  delay(1);                             // cede CPU; no afecta la respuesta del IR ni de la web
}