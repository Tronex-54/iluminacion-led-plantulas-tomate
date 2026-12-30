// Firmware de operacion del prototipo de iluminacion para plantulas de tomate (tesis de Valentina Cardenas).
// Programa dedicado y final. Hace tres cosas: regula la luz con un lazo por banda, mantiene el fotoperiodo con su
// registro CSV y sirve el panel web. El lazo y el sensor vienen de la fase I del programa de calibracion
// (proyecto calibracion), con las mismas constantes y la misma logica. No depende de la red.
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <sys/time.h>
#include <time.h>
#include <esp_sntp.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <Adafruit_AS7343.h>
#include <FastLED.h>
#include <math.h>
#include "driver/gpio.h"
#include "secrets.h"
#include "pagina.h"

// ---------- Hardware ----------
#define PIN_SDA 21
#define PIN_SCL 22
#define PIN_LED 26
#define NUM_LED 28
#define NUM_MOD 4
#define LED_MOD 7
#define TOPE_MA 1500

// ---------- Mezcla (no se cambia) ----------
const uint8_t MEZCLA_R = 255, MEZCLA_B = 145;

// ---------- Sensor ----------
const uint8_t NUM_CANALES = 13;
// Posicion de cada canal dentro de readAllChannels. Orden F1 F2 F3 F4 F5 F6 F7 F8 FZ FY FXL NIR CLR
const uint8_t indices[NUM_CANALES] = {12, 6, 7, 8, 15, 9, 13, 14, 0, 1, 2, 3, 4};
const uint8_t PAR[] = {0, 1, 2, 3, 4, 5, 6, 8, 9, 10};   // F1 a F7, FZ, FY, FXL (pico entre 400 y 700 nm)
const uint8_t NUM_PAR = sizeof(PAR);
const uint8_t I_F4 = 3, I_F5 = 4, I_FY = 9;               // canales verdes. La mezcla no emite verde
const uint16_t FONDO_ESCALA = 18000;                      // (ATIME+1)*(ASTEP+1)
const uint8_t N_MUESTRAS = 3;
const float VERDE_TOL = 0.10f;                            // 10 % mas de verde que la referencia es un cuadro corrupto
const float MIN_PAR_VERDE = 100;                          // bajo esta senal no se juzga el verde
const float G_REF = 0.1280f;                              // proporcion de verde de la mezcla (calibracion, fase G)

// ---------- Conversion a PPFD (calibracion 2026-10-22, entregas/calibracion/datos/corrida4_2026-10-22_s3_faseH/const.csv) ----------
// PPFD = A2 S^2 + A1 S + A0, con S la suma de los 10 canales PAR en cuentas a 512X
const double PPFD_A2 = -6.07002e-07, PPFD_A1 = 0.0331758, PPFD_A0 = 0.129968;

// ---------- Lazo (fase I de la calibracion) ----------
const float BANDA = 0.03f, BANDA_INT = 0.01f, UMBRAL_GRUESO = 0.05f;
const uint8_t PASO_GRUESO = 5, PASO_FINO = 1;
const uint32_t PERIODO_MS = 1000;
const uint8_t BRILLO_ARRANQUE = 100;
const uint8_t REF_MIN = 20, REF_MAX = 120, REF_DEFECTO = 100;

// ---------- Fotoperiodo y registro ----------
const uint8_t HORA_ENCENDIDO = 6, HORAS_LUZ = 18;        // luz de 06:00 a 24:00
const bool USAR_FOTOPERIODO = true;               // false deja la luz siempre encendida (solo para pruebas)
const uint32_t EPOCH_MIN = 1700000000UL;
const uint8_t DIAS_MAX = 15;
const uint32_t LIBRE_MIN = 16384;                         // bytes libres que se mantienen en LittleFS
const char* CABECERA = "sesion,dia,hora,ppfd_umol_m2_s,brillo,setpoint,estado,fuente_hora";
const char* FUENTES[] = {"ninguna", "guardada", "navegador", "NTP"};

// ---------- Orden fisico de los modulos ----------
// Modulo fisico de cada bloque de la cadena (fase A del 2026-10-22)
const uint8_t mapa[NUM_MOD] = {1, 4, 3, 2};

static_assert(sizeof(AP_PASS) > 8, "AP_PASS necesita 8 caracteres o mas");

Adafruit_AS7343 as7343;
CRGB leds[NUM_LED];
WebServer server(80);
Preferences prefs;
uint16_t datos[18];

// Estado del lazo y de la luz
uint8_t refPPFD = REF_DEFECTO;
uint8_t brillo = BRILLO_ARRANQUE;          // brillo que fija el lazo
uint8_t brilloAplicado = 0;                // lo que esta en los LED (0 en la oscuridad)
bool corrigiendo = false, fotoAct = false;
uint8_t rechazos = 0;                      // ciclos seguidos con lecturas rechazadas por el filtro de verde
// Estado del sensor
uint8_t fallosSensor = 3;                  // arranca en 3 para que el primer ciclo conecte el sensor
bool sensorOk = false, satFlag = false;
uint16_t canales[NUM_CANALES];
float senal = 0, ppfd = 0;
// Prueba manual (solo para ver colores y modulos). Vive en RAM, un reinicio vuelve a automatico
// y pasado MANUAL_MAX_MS sin ordenes tambien vuelve, para no dejar un color de prueba sobre las plantas
const uint32_t MANUAL_MAX_MS = 30UL * 60 * 1000;
const uint8_t COLORES[4][3] = {{MEZCLA_R, 0, MEZCLA_B}, {255, 0, 0}, {0, 255, 0}, {0, 0, 255}};
bool manual = false, encendida = true;
uint8_t colorSel = 0, alcance = 0, indice = 1, brilloMan = 100;
uint32_t ultManual = 0;
// Hora
volatile uint8_t fuenteHora = 0;           // 0 ninguna, 1 guardada en flash (aproximada), 2 navegador, 3 NTP
// Sesion del registro. La abre el boton "Nueva sesion" de la pagina. Un corte de luz no la cambia
uint16_t sesion = 1;
volatile bool pedirSesion = false;

// ---------- Hora y fotoperiodo ----------
bool horaValida() { return time(nullptr) > EPOCH_MIN; }

void ponerHora(uint32_t t, uint8_t fuente) {
  timeval tv = {(time_t)t, 0};
  settimeofday(&tv, nullptr);
  fuenteHora = fuente;
}

// Segundo del dia en hora de Bogota. Sin hora valida cuenta desde el arranque, que se toma como las 06:00
uint32_t segundoDelDia() {
  if (!horaValida()) return (HORA_ENCENDIDO * 3600UL + millis() / 1000) % 86400;
  time_t t = time(nullptr);
  tm l;
  localtime_r(&t, &l);
  return l.tm_hour * 3600UL + l.tm_min * 60 + l.tm_sec;
}

bool enFotoperiodo() { return !USAR_FOTOPERIODO || (segundoDelDia() + 86400 - HORA_ENCENDIDO * 3600UL) % 86400 < HORAS_LUZ * 3600UL; }

// Guarda la hora cada 10 min para que un reinicio no deje el registro sin fecha. Solo si es confiable (navegador o NTP)
void guardarHora() {
  static uint32_t ultimo = 0;
  if (millis() - ultimo < 600000UL) return;
  ultimo = millis();
  if (horaValida() && fuenteHora >= 2) prefs.putUInt("t", time(nullptr));
}

// ---------- Sensor ----------
bool iniciarSensor() {
  Wire.end();
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(50000);
  Wire.setTimeOut(100);
  if (!as7343.begin()) return false;
  if (as7343.getPartID() != AS7343_CHIP_ID) return false;
  as7343.setGain(AS7343_GAIN_512X);
  as7343.setATIME(29);
  as7343.setASTEP(599);
  as7343.enableLED(false);
  return true;
}

bool saturado() {
  if (as7343.isAnalogSaturated() || as7343.isDigitalSaturated()) return true;
  for (uint8_t i = 0; i < NUM_CANALES; i++) if (datos[indices[i]] >= FONDO_ESCALA) return true;
  return false;
}

// Un bus fallido devuelve 65535 en todos los canales
bool lecturaCorrupta() {
  for (uint8_t i = 0; i < NUM_CANALES; i++) if (datos[indices[i]] != 65535) return false;
  return true;
}

float mediana(const float* v, uint8_t n) {
  float t[N_MUESTRAS];
  for (uint8_t i = 0; i < n; i++) t[i] = v[i];
  for (uint8_t i = 1; i < n; i++) {
    float x = t[i];
    int8_t j = i - 1;
    while (j >= 0 && t[j] > x) {
      t[j + 1] = t[j];
      j--;
    }
    t[j + 1] = x;
  }
  return n % 2 ? t[n / 2] : 0.5f * (t[n / 2 - 1] + t[n / 2]);
}

struct Muestra {
  float c[NUM_CANALES];   // mediana de cada canal
  float par;              // suma PAR (mediana)
  uint8_t sat, causa;     // causa del fallo. 1 bus caido, 2 cuadro corrupto, 3 verde de mas (luz ajena)
  bool fallo;
};

// N lecturas buenas. Antes de cada una se reenvia el cuadro de los LED. Se descartan las del bus caido y, si gEsp > 0,
// las que traen verde de mas (cuadro corrupto). A diferencia de la calibracion, un fallo del bus no bloquea el programa:
// devuelve fallo y el ciclo siguiente reintenta
void muestrear(Muestra& m, float gEsp) {
  static float v[N_MUESTRAS][NUM_CANALES], p[N_MUESTRAS];
  m.sat = m.causa = 0;
  m.fallo = false;
  uint8_t k = 0, rech = 0;
  while (k < N_MUESTRAS) {
    FastLED.show();
    if (!as7343.readAllChannels(datos) || as7343.getPartID() != AS7343_CHIP_ID) {
      m.fallo = true;
      m.causa = 1;
      break;
    }
    if (lecturaCorrupta()) {
      if (++rech > 3 * N_MUESTRAS) { m.fallo = true; m.causa = 2; break; }
      continue;
    }
    float par = 0;
    for (uint8_t i = 0; i < NUM_CANALES; i++) v[k][i] = datos[indices[i]];
    for (uint8_t j = 0; j < NUM_PAR; j++) par += v[k][PAR[j]];
    float g = par > 0 ? (v[k][I_F4] + v[k][I_F5] + v[k][I_FY]) / par : 0;
    if (gEsp > 0 && par > MIN_PAR_VERDE && g > gEsp * (1 + VERDE_TOL)) {
      if (++rech > 3 * N_MUESTRAS) { m.fallo = true; m.causa = 3; break; }
      continue;
    }
    if (saturado()) m.sat++;
    p[k] = par;
    k++;
  }
  if (m.fallo) return;
  float col[N_MUESTRAS];
  for (uint8_t i = 0; i < NUM_CANALES; i++) {
    for (uint8_t q = 0; q < k; q++) col[q] = v[q][i];
    m.c[i] = mediana(col, k);
  }
  m.par = mediana(p, k);
}

// ---------- Luz ----------
uint8_t bloqueDe(uint8_t modulo) {
  for (uint8_t k = 0; k < NUM_MOD; k++) if (mapa[k] == modulo) return k;
  return 0;
}

// Aplica a los LED el estado actual. En automatico, mezcla en todos al brillo del lazo, y apagado fuera del fotoperiodo
void aplicarLuz() {
  fill_solid(leds, NUM_LED, CRGB::Black);
  if (manual) {
    const uint8_t* c = COLORES[colorSel];
    uint8_t desde = 0, hasta = NUM_LED - 1;
    if (alcance == 1) {
      desde = bloqueDe(indice) * LED_MOD;      // "Modulo n" de la pagina es el modulo fisico n
      hasta = desde + LED_MOD - 1;
    } else if (alcance == 2) {
      desde = hasta = indice - 1;
    }
    for (uint8_t i = desde; i <= hasta && i < NUM_LED; i++) leds[i] = CRGB(c[0], c[1], c[2]);
    brilloAplicado = encendida ? brilloMan : 0;
  } else {
    fill_solid(leds, NUM_LED, CRGB(MEZCLA_R, 0, MEZCLA_B));
    brilloAplicado = fotoAct ? brillo : 0;
  }
  FastLED.setBrightness(brilloAplicado);
  FastLED.show();
}

// ---------- Registro CSV ----------
// Un archivo por sesion y dia (/sSSS_dAAAAMMDD.csv). Al llenarse se borra el mas antiguo. Sin hora valida va a /sSSS_d00000000.csv.
// Los archivos de antes de las sesiones (/dAAAAMMDD.csv) no se listan, ni se descargan ni se podan
void nombreDia(char* out) {
  if (!horaValida()) {
    snprintf(out, 24, "/s%03u_d00000000.csv", sesion);
    return;
  }
  time_t t = time(nullptr);
  tm l;
  localtime_r(&t, &l);
  snprintf(out, 24, "/s%03u_d%04d%02d%02d.csv", sesion, l.tm_year + 1900, l.tm_mon + 1, l.tm_mday);
}

// Dias desde 1970 en hora de Bogota
uint32_t diaHoy() { return (uint32_t)((time(nullptr) - 5 * 3600) / 86400); }

// Nombres de los archivos del registro, ordenados por sesion y luego del dia mas antiguo al mas nuevo
uint8_t listar(char nombres[][24], uint8_t max) {
  uint8_t n = 0;
  File raiz = LittleFS.open("/");
  for (File f = raiz.openNextFile(); f && n < max; f = raiz.openNextFile()) {
    const char* nom = f.name();
    if (nom[0] == '/') nom++;
    if (nom[0] != 's' || strlen(nom) != 18) continue;
    snprintf(nombres[n++], 24, "/%s", nom);
  }
  for (uint8_t i = 1; i < n; i++)
    for (uint8_t j = i; j > 0 && strcmp(nombres[j - 1], nombres[j]) > 0; j--) {
      char t[24];
      strcpy(t, nombres[j]);
      strcpy(nombres[j], nombres[j - 1]);
      strcpy(nombres[j - 1], t);
    }
  return n;
}

// Mantiene el maximo de dias y el espacio libre. El archivo de hoy ya existe y cuenta. Nunca lo borra
void podar(const char* hoy) {
  char nom[DIAS_MAX + 6][24];
  for (uint8_t vuelta = 0; vuelta < DIAS_MAX + 5; vuelta++) {
    uint8_t n = listar(nom, DIAS_MAX + 6);
    size_t libre = LittleFS.totalBytes() - LittleFS.usedBytes();
    if (n == 0 || strcmp(nom[0], hoy) == 0) return;
    if (n <= DIAS_MAX && libre >= LIBRE_MIN) return;
    LittleFS.remove(nom[0]);
    Serial.printf("# Registro lleno. Se borro %s\n", nom[0]);
  }
}

const char* estadoTexto() {
  if (manual) return "manual";
  if (!sensorOk) return "sensor";
  return corrigiendo ? "corrige" : "banda";
}

// Agrega una fila a la sesion actual. Con estado nullptr usa el estado del lazo
void escribirFila(const char* estado) {
  char ruta[24], hora[24], pp[12] = "";
  char dia[8] = "";   // dia del ensayo. 0 es el primer dia con registro de la sesion. Vacio sin hora valida
  nombreDia(ruta);
  if (horaValida()) {
    time_t t = time(nullptr);
    tm l;
    localtime_r(&t, &l);
    snprintf(hora, sizeof(hora), "%02d:%02d", l.tm_hour, l.tm_min);
    uint32_t hoy = diaHoy();
    uint32_t d0 = prefs.getUInt("d0", 0);
    if (d0 == 0 || d0 > hoy) {
      d0 = hoy;
      prefs.putUInt("d0", d0);
    }
    snprintf(dia, sizeof(dia), "%lu", (unsigned long)(hoy - d0));
  } else {
    uint32_t s = millis() / 1000;
    snprintf(hora, sizeof(hora), "sin_hora+%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60));
  }
  if (sensorOk) snprintf(pp, sizeof(pp), "%.1f", ppfd);
  File f = LittleFS.open(ruta, FILE_APPEND);
  if (!f) {
    Serial.println("# No se pudo abrir el registro");
    return;
  }
  podar(ruta);
  if (f.size() == 0) f.println(CABECERA);
  f.printf("%u,%s,%s,%s,%u,%u,%s,%s\n", sesion, dia, hora, pp, brilloAplicado, refPPFD, estado ? estado : estadoTexto(), FUENTES[fuenteHora]);
  f.close();
}

// Una fila por minuto durante el fotoperiodo
void registro() {
  static uint32_t ultima = 0;
  if (!fotoAct || millis() - ultima < 60000UL) return;
  ultima = millis();
  escribirFila(nullptr);
}

// ---------- Ciclo del lazo (1 s) ----------
void cicloLazo() {
  static uint32_t ult = 0;
  uint32_t ahora = millis();
  if (ult && ahora - ult < PERIODO_MS) return;
  ult = ahora;

  bool foto = enFotoperiodo();
  if (foto != fotoAct) {
    fotoAct = foto;
    aplicarLuz();
    Serial.printf("# Fotoperiodo %s\n", foto ? "LUZ" : "OSCURIDAD");
  }

  if (fallosSensor >= 3) {
    static uint32_t intento = 0;
    sensorOk = false;
    if (intento && ahora - intento < 3000) return;
    intento = ahora;
    if (!iniciarSensor()) return;
    fallosSensor = 0;
    Serial.println("# AS7343 conectado");
  }

  Muestra m;
  muestrear(m, (fotoAct && !manual) ? G_REF : 0);
  if (m.fallo) {
    const char* motivo[] = {"", "bus", "cuadro corrupto", "verde de mas"};
    if (m.causa == 3) {
      // El filtro rechazo las lecturas (luz ajena). El sensor esta sano, no se reinicia. El lazo mantiene el brillo
      if (++rechazos == 10) {
        sensorOk = false;
        Serial.printf("# Sensor sin lectura, causa %s\n", motivo[m.causa]);
      }
    } else if (++fallosSensor >= 3) {
      Serial.printf("# Sensor sin lectura, causa %s\n", motivo[m.causa]);
    }
    return;
  }
  fallosSensor = 0;
  rechazos = 0;
  sensorOk = true;
  satFlag = m.sat > 0;
  senal = m.par;
  ppfd = max(0.0, PPFD_A2 * m.par * m.par + PPFD_A1 * m.par + PPFD_A0);
  for (uint8_t i = 0; i < NUM_CANALES; i++) canales[i] = (uint16_t)constrain(m.c[i], 0.0f, 65535.0f);

  if (manual || !fotoAct) return;   // lazo en pausa en prueba manual y en la oscuridad

  // Lazo por banda. Mismo codigo que el tramo() de la fase I
  float ref = refPPFD, e = ref - (float)ppfd;
  bool enBanda = fabsf(e) <= BANDA * ref;
  if (!enBanda) corrigiendo = true;
  else if (fabsf(e) <= BANDA_INT * ref) corrigiendo = false;
  uint8_t antes = brillo;
  if (corrigiendo) {
    uint8_t paso = fabsf(e) > UMBRAL_GRUESO * ref ? PASO_GRUESO : PASO_FINO;
    brillo = constrain((int)brillo + (e > 0 ? paso : -paso), 0, 255);
    brilloAplicado = brillo;
    FastLED.setBrightness(brillo);
    FastLED.show();
  }
  Serial.printf("LAZO,%.1f,OP,%.0f,%.2f,%.2f,%u,%u,%u,%u,%u\n", ahora / 1000.0f, ref, (float)ppfd, e, enBanda, corrigiendo, antes, brillo,
                m.sat ? 1 : 0);
}

// Tareas que no dependen del sensor. Vuelve a automatico tras 30 min de prueba manual
TaskHandle_t tareaWebH = nullptr;
void tareasLentas() {
  guardarHora();
  // La pagina pide la sesion nueva y aqui se abre, para que solo esta tarea escriba en LittleFS. No se borra nada
  if (pedirSesion) {
    pedirSesion = false;
    sesion++;
    prefs.putUShort("ses", sesion);
    prefs.putUInt("d0", 0);
    escribirFila("sesion nueva");
    Serial.printf("# Sesion %u\n", sesion);
  }
  static uint32_t diag = 0;
  if (millis() - diag >= 600000UL) {   // cada 10 min, para vigilar memoria
    diag = millis();
    Serial.printf("# MEM heap libre %u B, minimo %u B, pila web libre %u B\n", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
                  tareaWebH ? (unsigned)uxTaskGetStackHighWaterMark(tareaWebH) : 0u);
  }
  if (manual && MANUAL_MAX_MS && millis() - ultManual > MANUAL_MAX_MS) {
    manual = false;
    encendida = true;
    aplicarLuz();
  }
}

void ciclo() {
  cicloLazo();
  registro();
  tareasLentas();
}

// ---------- Web ----------
bool autorizado() {
  if (server.authenticate(WEB_USER, WEB_PASS)) return true;
  server.requestAuthentication();
  return false;
}

// Las ordenes exigen una cabecera propia. Una pagina ajena no puede enviarla sin permiso del navegador
bool ordenValida() {
  if (!autorizado()) return false;
  if (!server.hasHeader("X-Req")) {
    server.send(403, "text/plain", "x");
    return false;
  }
  return true;
}

void rutaPagina() {
  if (!autorizado()) return;
  server.sendHeader("Cache-Control", "no-store");   // sin cache, para que un firmware nuevo traiga su pagina
  server.send_P(200, "text/html", PAGINA);
}

void rutaEstado() {
  if (!autorizado()) return;
  char p[16] = "null";
  if (sensorOk) snprintf(p, sizeof(p), "%.1f", ppfd);
  uint32_t d0 = prefs.getUInt("d0", 0);
  long dd = (horaValida() && d0) ? (long)diaHoy() - (long)d0 : -1;
  char buf[440];
  int n = snprintf(buf, sizeof(buf),
                   "{\"c\":%.1f,\"p\":%s,\"b\":%u,\"u\":%u,\"r\":%u,\"s\":%u,\"m\":%u,\"e\":%u,\"k\":%u,\"a\":%u,\"i\":%u,\"g\":512,\"x\":%u,\"f\":%u,"
                   "\"n\":%u,\"d0\":%lu,\"dd\":%ld,\"h\":[",
                   senal, p, brilloAplicado, brilloMan, refPPFD, sensorOk ? 0 : 1, manual, encendida, colorSel, alcance, indice, satFlag, fotoAct,
                   sesion, (unsigned long)d0, dd);
  for (uint8_t i = 0; i < NUM_CANALES; i++) n += snprintf(buf + n, sizeof(buf) - n, "%s%u", i ? "," : "", sensorOk ? canales[i] : 0);
  snprintf(buf + n, sizeof(buf) - n, "]}");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

// m=0 vuelve a automatico. m=1 aplica la prueba manual completa. Los rangos se recortan aqui, no en el navegador
void rutaManual() {
  if (!ordenValida()) return;
  if (server.arg("m") == "0") {
    manual = false;
    encendida = true;
  } else if (server.arg("m") == "1") {
    manual = true;
    encendida = server.arg("e") != "0";
    colorSel = constrain(server.arg("k").toInt(), 0, 3);
    alcance = constrain(server.arg("a").toInt(), 0, 2);
    indice = constrain(server.arg("i").toInt(), 1, alcance == 1 ? 4 : 28);
    brilloMan = constrain(server.arg("b").toInt(), 0, 255);
    ultManual = millis();
  } else {
    server.send(400, "text/plain", "m");
    return;
  }
  aplicarLuz();
  server.send(204);
}

void rutaRef() {
  if (!ordenValida()) return;
  if (!server.hasArg("v")) {
    server.send(400, "text/plain", "v");
    return;
  }
  uint8_t v = constrain(server.arg("v").toInt(), REF_MIN, REF_MAX);
  if (v != refPPFD) {
    refPPFD = v;
    prefs.putUChar("ref", v);
  }
  server.send(204);
}

// La pagina manda la hora del navegador. Se ignora si ya hay hora por NTP
void rutaHora() {
  if (!ordenValida()) return;
  uint32_t t = strtoul(server.arg("t").c_str(), nullptr, 10);
  if (t < EPOCH_MIN || t > 4102444800UL) {
    server.send(400, "text/plain", "t");
    return;
  }
  if (fuenteHora < 3) ponerHora(t, 2);
  server.send(204);
}

// La sesion se abre en tareasLentas
void rutaSesion() {
  if (!ordenValida()) return;
  pedirSesion = true;
  server.send(204);
}

// Descarga en un solo CSV, del dia mas antiguo al mas nuevo. Solo la sesion actual, o todas con ?todo=1
void rutaDatos() {
  if (!autorizado()) return;
  bool todo = server.arg("todo") == "1";
  char nom[DIAS_MAX + 6][24], pre[8], cd[64];
  uint8_t n = listar(nom, DIAS_MAX + 6);
  snprintf(pre, sizeof(pre), "/s%03u_", sesion);
  if (todo) strcpy(cd, "attachment; filename=\"registro_luz_todo.csv\"");
  else snprintf(cd, sizeof(cd), "attachment; filename=\"registro_luz_s%03u.csv\"", sesion);
  server.sendHeader("Content-Disposition", cd);
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  server.sendContent(CABECERA);
  server.sendContent("\n");
  static char buf[1024];
  for (uint8_t i = 0; i < n; i++) {
    if (!todo && strncmp(nom[i], pre, strlen(pre))) continue;
    File f = LittleFS.open(nom[i], "r");
    if (!f) continue;
    f.readStringUntil('\n');   // cada archivo repite la cabecera
    while (f.available()) {
      size_t r = f.read((uint8_t*)buf, sizeof(buf));
      server.sendContent(buf, r);
    }
    f.close();
  }
  server.sendContent("");
}

// El servidor atiende en su propia tarea (nucleo 0, junto al Wi-Fi). Un navegador lento no puede frenar el lazo
void tareaWeb(void*) {
  for (;;) {
    server.handleClient();
    vTaskDelay(2);
  }
}

void iniciarWeb() {
  uint32_t t = prefs.getUInt("t", 0);
  if (t > EPOCH_MIN) ponerHora(t, 1);
  WiFi.persistent(false);
  WiFi.setHostname("cultivo");
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setAutoReconnect(true);
  if (strlen(WIFI_SSID)) WiFi.begin(WIFI_SSID, WIFI_PASS);
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t) { Serial.printf("# Router IP %s\n", WiFi.localIP().toString().c_str()); },
               ARDUINO_EVENT_WIFI_STA_GOT_IP);
  // Motivo si el router falla. 201 no encuentra la red (nombre mal escrito o solo 5 GHz), 15 o 202 clave incorrecta
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t i) { Serial.printf("# Router sin conexion, motivo %u\n", i.wifi_sta_disconnected.reason); },
               ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  MDNS.begin("cultivo");
  sntp_set_time_sync_notification_cb([](timeval*) { fuenteHora = 3; });
  configTime(-5 * 3600, 0, "pool.ntp.org");   // Bogota, UTC-5 sin horario de verano. configTime fija la zona, no usar setenv antes
  const char* cab[] = {"X-Req"};
  server.collectHeaders(cab, 1);
  server.on("/", HTTP_GET, rutaPagina);
  server.on("/api/estado", HTTP_GET, rutaEstado);
  server.on("/datos.csv", HTTP_GET, rutaDatos);
  server.on("/api/ref", HTTP_POST, rutaRef);
  server.on("/api/manual", HTTP_POST, rutaManual);
  server.on("/api/hora", HTTP_POST, rutaHora);
  server.on("/api/sesion", HTTP_POST, rutaSesion);
  server.begin();
  xTaskCreatePinnedToCore(tareaWeb, "web", 8192, nullptr, 1, &tareaWebH, 0);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  const char* rr[] = {"desconocido", "encendido", "externo", "software", "panic", "wdt interrupciones", "wdt tarea", "wdt", "sueno", "BROWNOUT", "sdio"};
  uint8_t causaReset = esp_reset_reason();
  Serial.printf("# Ultimo reinicio %s\n", causaReset < 11 ? rr[causaReset] : "otro");
  FastLED.addLeds<WS2812B, PIN_LED, GRB>(leds, NUM_LED);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, TOPE_MA);
  FastLED.setDither(0);
  FastLED.clear(true);
  gpio_set_drive_capability((gpio_num_t)PIN_LED, GPIO_DRIVE_CAP_3);

  prefs.begin("cultivo", false);
  refPPFD = constrain(prefs.getUChar("ref", REF_DEFECTO), REF_MIN, REF_MAX);
  // Primer arranque con sesiones. Empieza la sesion 1 con el dia del ensayo en 0
  if (!prefs.isKey("ses")) {
    prefs.putUShort("ses", 1);
    prefs.putUInt("d0", 0);
  }
  sesion = prefs.getUShort("ses", 1);
  if (!LittleFS.begin(true)) Serial.println("# LittleFS no inicio");
  // Fila mas larga posible y capacidad. Un dia de luz son 18 h x 60 filas
  const char* peor = "999,15,23:59,100.0,255,120,corrige,navegador\n";
  size_t fila = strlen(peor), total = LittleFS.totalBytes();
  Serial.printf("# CSV. Fila de hasta %u B, dia completo %u B, LittleFS %u B (libres %u), %u dias caben con holgura\n", (unsigned)fila,
                (unsigned)(fila * HORAS_LUZ * 60), (unsigned)total, (unsigned)(total - LittleFS.usedBytes()),
                (unsigned)((total - LIBRE_MIN) / (fila * HORAS_LUZ * 60)));

  iniciarWeb();
  fotoAct = enFotoperiodo();
  aplicarLuz();
  // Marca el arranque en el registro, con la causa del reinicio, para ver los cortes sin cambiar de sesion
  char est[40];
  snprintf(est, sizeof(est), "arranque %s", causaReset < 11 ? rr[causaReset] : "otro");
  escribirFila(est);
  Serial.printf("# Sesion %u\n", sesion);
  Serial.printf("# Lazo. Setpoint %u, banda +-%.0f %%, para a +-%.0f %%, paso %u o %u, ciclo %lu ms\n", refPPFD, BANDA * 100, BANDA_INT * 100,
                PASO_GRUESO, PASO_FINO, (unsigned long)PERIODO_MS);
  Serial.println("# COLS_LAZO,t_s,tramo,setpoint,ppfd,error,en_banda,corrigiendo,brillo_antes,brillo_despues,saturado");
  Serial.printf("# Panel en %s o cultivo.local. Red propia %s. Fotoperiodo %s\n", WiFi.softAPIP().toString().c_str(), AP_SSID,
                fotoAct ? "LUZ" : "OSCURIDAD");
  if (!strcmp(WEB_PASS, "cambiar-esta-clave") || !strcmp(AP_PASS, "cambiar-esta-clave"))
    Serial.println("# AVISO. Cambia las claves de include/secrets.h");
  esp_task_wdt_init(15, true);   // si el bucle se cuelga mas de 15 s, la placa se reinicia
  esp_task_wdt_add(nullptr);
}

void loop() {
  esp_task_wdt_reset();
  ciclo();
  delay(2);
}
