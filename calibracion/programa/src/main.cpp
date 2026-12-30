// Programa de calibracion del sensor AS7343 contra el luxometro UNI-T UT383 (tesis de Valentina Cardenas, objetivo
// especifico 1). Es un programa aparte del firmware de operacion (Luz). Se corre por fases desde un menu y cada
// resultado queda guardado en la memoria de la ESP32, asi que si algo falla solo se repite esa fase o ese punto.
//   A. Revision inicial. Sensor, cadena de LED, modulos y LED central.
//   C. Linea base del sensor tapado en todas las ganancias.
//   D. Calentamiento con la mezcla a brillo de trabajo hasta cumplir el criterio de estabilidad.
//   E. Luxometro con la mezcla. Cero, uniformidad, repetibilidad, reposicionamiento y centrado.
//   El luxometro va siempre en su calza, con la ventanita a la altura del sensor y de la hoja.
//   F. Curvas. Mezcla, rojo solo y azul solo en 8 niveles, subiendo y bajando, hasta 3 repeticiones.
//   G. Validacion. Mezcla en 4 brillos que no entran al ajuste y lectura de control final.
//   H. Ajustes, validacion, criterios, presupuesto de incertidumbre y constantes para Luz.
//   I. Prueba del lazo con las constantes de H.
//   L. Lectura continua del sensor.
// Todo sale por serie en filas CSV con prefijo. El monitor guarda la sesion con el filtro log2file (platformio.ini).
// Lecturas en float y sumas de los ajustes en double.
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_AS7343.h>
#include <FastLED.h>
#include <math.h>
#include "driver/gpio.h"

#define PIN_SDA 21
#define PIN_SCL 22
#define PIN_LED 26
#define NUM_LED 28
#define NUM_MOD 4
#define LED_MOD 7
#define TOPE_MA 1500

// ---------- Constantes de la calibracion. Cada una en un solo lugar ----------
// Mezcla de trabajo. No se cambia sin aprobacion de Juan y Valentina
const uint8_t MEZCLA_R = 255, MEZCLA_B = 145;
const uint8_t BRILLO_TRABAJO = 200;             // cerca del brillo que da el setpoint de 100 umol
// Factores lux por umol m-2 s-1. Salen de analisis_calibracion.py (espectros gaussianos con la longitud de onda
// dominante de la hoja de datos y tablas CIE oficiales). El central es el valor principal y los extremos la banda
const float K_ROJO = 37.73f, K_ROJO_MIN = 28.26f, K_ROJO_MAX = 47.88f;
const float K_AZUL = 17.80f, K_AZUL_MIN = 13.28f, K_AZUL_MAX = 22.17f;
// Geometria
const float DIST_HOJA_MM = 30.0f;               // cara de los LED a la hoja mas alta
const float SENS_DIST_PCT_MM = 5.75f;           // cambio de la lectura por mm a 30 mm (modelo de 7 emisores)
const float TOL_DIST_MM = 0.5f;                 // tolerancia de la colocacion del luxometro
// Luxometro UT383, exactitud +-(4 % + 8 digitos) con resolucion de 1 lux
const float LUX_EXACT_PCT = 4.0f, LUX_DIGITOS = 8.0f;

// Sensor
const uint8_t NUM_CANALES = 13;
const char* nombres[NUM_CANALES] = {"F1","F2","F3","F4","F5","F6","F7","F8","FZ","FY","FXL","NIR","CLR"};
const uint8_t indices[NUM_CANALES] = {12, 6, 7, 8, 15, 9, 13, 14, 0, 1, 2, 3, 4};   // posicion en readAllChannels
const uint8_t PAR[] = {0, 1, 2, 3, 4, 5, 6, 8, 9, 10};   // F1 a F7, FZ, FY, FXL (pico entre 400 y 700 nm)
const uint8_t NUM_PAR = sizeof(PAR);
const uint8_t I_F4 = 3, I_F5 = 4, I_FY = 9;     // canales verdes. La mezcla no emite verde
const uint16_t FONDO_ESCALA = 18000;            // (ATIME+1)*(ASTEP+1)
const uint8_t G_MIN = AS7343_GAIN_8X, G_MAX = AS7343_GAIN_2048X;
const uint8_t GANANCIA_FIJA = AS7343_GAIN_512X;
const uint8_t N_MUESTRAS = 20;
const uint8_t MAX_MUESTRAS = 40;

// Criterios dentro de las fases
const float ESTAB_PASO_PCT = 0.3f;              // un paso esta estable si cambia menos de esto en 10 s
const uint8_t PASO_MIN_S = 15, PASO_MAX_S = 90;
const float ANTES_DESPUES_PCT = 1.0f;           // sensor antes y despues de leer el luxometro
const float VERDE_TOL = 0.10f;                  // una lectura con 10 % mas de verde que la referencia es un cuadro corrupto
const float MIN_PAR_VERDE = 100;                // bajo esta senal no se juzga el verde
const float MAX_VERDE_FRAC = 0.25f;             // con mas de 25 % de lecturas corruptas se rechaza el punto
const uint16_t CAL_MIN_S = 600, CAL_MAX_S = 1800;
const float CAL_TOL_PCT = 0.5f;                 // tres lecturas a 1 min con maximo menos minimo bajo 0,5 %
// Criterios de exito (fase H)
const float CR_R2 = 0.99f, CR_RES_PCT = 3.0f, CR_VAL_PCT = 5.0f, CR_CV_PCT = 2.0f, CR_SUMA_PCT = 3.0f, CR_CTRL_PCT = 2.0f;

// Niveles de la fase F (brillo global de la mezcla y del rojo). El azul solo va al PWM que el azul tiene en la mezcla
const uint8_t NIV[8] = {30, 60, 90, 120, 150, 180, 210, 240};
const uint8_t NUM_NIV = 8;
const uint8_t VISITAS = 2 * NUM_NIV - 1;        // sube 0 a 7 y baja 6 a 0
const uint8_t PUNTOS_REP = VISITAS * 3;          // mezcla, rojo y azul en cada visita
const uint8_t REPS_MAX = 3;
const uint16_t NF = REPS_MAX * PUNTOS_REP;
const uint8_t VAL[4] = {45, 105, 165, 225};      // fase G, no entran al ajuste
const char* NOMBRE_CFG[3] = {"MEZCLA", "ROJO", "AZUL"};

// Lazo de banda muerta
// Corrige fuera de +-3 % y para dentro de +-1 %. Paso de 5 si el error pasa de 5 % y de 1 cerca del setpoint
// (un paso de 1 cambia el PPFD cerca de 1 %, uno de 5 cerca de 5 %, asi el paso grueso no cruza la banda)
const float BANDA = 0.03f, BANDA_INT = 0.01f, UMBRAL_GRUESO = 0.05f;
const uint8_t PASO_GRUESO = 5, PASO_FINO = 1;
const uint32_t PERIODO_MS = 1000;
const uint8_t BRILLO_ARRANQUE = 100;

Adafruit_AS7343 as7343;
CRGB leds[NUM_LED];
Preferences prefs;
uint16_t datos[18];
float base[AS7343_GAIN_2048X + 1][NUM_CANALES];
bool hayBase = false, sensorListo = false, ledsEnPausa = false, calentado = false;
uint8_t ganancia = GANANCIA_FIJA;
float gEsperado = 0;                             // proporcion de verde esperada, 0 sin control

// Estado guardado
uint8_t mapa[NUM_MOD] = {1, 4, 3, 2};            // modulo fisico de cada bloque de la cadena (fase A del 2026-10-22)
uint8_t centro = 6;                               // indice del LED central dentro de un modulo (fase A del 2026-10-22)
float luxCero = NAN;
float gRef[3] = {0, 0, 0};
uint8_t moduloRef = 1;
bool hayE = false;
float cvRepet = NAN, cvRepos = NAN, rotMax = NAN;
struct DRes { uint16_t tEst, tTot; float deriva; uint8_t cumple; } dres = {0, 0, 0, 0};
struct Geo { float z, lux0, f; } geoF = {NAN, 0, 1}, geoG = {NAN, 0, 1};
struct Punto { float S, dS, amb, lux, g; uint32_t ms; uint8_t est, verde, estado; };   // estado 0 sin medir, 1 ok, 2 saltado
Punto ptsF[NF], ptsG[4], ctrl[2];
uint8_t repsF = REPS_MAX;
struct Cal { float a, b, c; uint8_t modelo, forma, ok; } cal = {0, 0, 0, 0, 0, 0};   // PPFD = c S^2 + a S + b

float factor(uint8_t g) { return 0.5f * (1 << g); }

// ---------- Sensor ----------
void conectar() {
  bool avisado = false;
  while (true) {
    Wire.end();
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(50000);
    Wire.setTimeOut(100);
    if (as7343.begin()) break;
    if (!avisado && !sensorListo) {
      Serial.printf("# AS7343 NO detectado. SDA=%d SCL=%d\n", digitalRead(PIN_SDA), digitalRead(PIN_SCL));
      avisado = true;
    }
    delay(300);
  }
  as7343.setGain((as7343_gain_t)ganancia);
  as7343.setATIME(29);
  as7343.setASTEP(599);
  as7343.enableLED(false);
  if (!sensorListo) Serial.println("# AS7343 DETECTADO");
  sensorListo = true;
}

void ponerGanancia(uint8_t g) {
  ganancia = g;
  as7343.setGain((as7343_gain_t)g);
}

// El bus puede morir y readAllChannels seguir devolviendo true. Se confirma con el registro de identificacion
void leerSeguro() {
  while (!as7343.readAllChannels(datos) || as7343.getPartID() != AS7343_CHIP_ID) conectar();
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
  float t[MAX_MUESTRAS];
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
  float c[NUM_CANALES];   // mediana de cada canal menos la linea base
  float par, desv, g;     // suma PAR (mediana), dispersion robusta y proporcion de verde
  uint8_t n, sat, rech, verde;
  bool fallo;
};

// n lecturas buenas. Antes de cada una se reenvia el cuadro de los LED. Se descartan las del bus caido y las que traen
// verde de mas (cuadro corrupto). Con restarBase=false no resta la linea base
void muestrear(uint8_t n, Muestra& m, bool restarBase = true) {
  static float v[MAX_MUESTRAS][NUM_CANALES], p[MAX_MUESTRAS], gg[MAX_MUESTRAS];
  m.sat = m.rech = m.verde = 0;
  m.fallo = false;
  uint8_t k = 0;
  while (k < n) {
    if (ledsEnPausa) FastLED.show(0);
    else FastLED.show();
    leerSeguro();
    if (lecturaCorrupta()) {
      if (++m.rech + m.verde > 3 * n) { m.fallo = true; break; }
      continue;
    }
    float par = 0;
    for (uint8_t i = 0; i < NUM_CANALES; i++) v[k][i] = datos[indices[i]] - (restarBase ? base[ganancia][i] : 0.0f);
    for (uint8_t j = 0; j < NUM_PAR; j++) par += v[k][PAR[j]];
    float g = par > 0 ? (v[k][I_F4] + v[k][I_F5] + v[k][I_FY]) / par : 0;
    if (gEsperado > 0 && par > MIN_PAR_VERDE && g > gEsperado * (1 + VERDE_TOL)) {
      if (++m.verde + m.rech > 3 * n) { m.fallo = true; break; }
      continue;
    }
    if (saturado()) m.sat++;
    p[k] = par;
    gg[k] = g;
    k++;
  }
  m.n = k;
  if (k == 0) {
    for (uint8_t i = 0; i < NUM_CANALES; i++) m.c[i] = 0;
    m.par = m.desv = m.g = 0;
    return;
  }
  float col[MAX_MUESTRAS];
  for (uint8_t i = 0; i < NUM_CANALES; i++) {
    for (uint8_t q = 0; q < k; q++) col[q] = v[q][i];
    m.c[i] = mediana(col, k);
  }
  m.par = mediana(p, k);
  m.g = mediana(gg, k);
  for (uint8_t q = 0; q < k; q++) col[q] = fabsf(p[q] - m.par);
  m.desv = 1.4826f * mediana(col, k);
}

bool corrupta(const Muestra& m, uint8_t n) { return m.fallo || m.verde > MAX_VERDE_FRAC * n; }

// Ambiente con los LED apagados un momento, a la misma ganancia
void medirAmbiente(Muestra& amb) {
  float gs = gEsperado;
  gEsperado = 0;
  ledsEnPausa = true;
  FastLED.show(0);
  delay(300);
  muestrear(10, amb);
  ledsEnPausa = false;
  FastLED.show();
  gEsperado = gs;
}

// ---------- Entrada por serie ----------
String leerLinea() {
  while (Serial.available()) Serial.read();
  String s;
  while (true) {
    if (!Serial.available()) {
      delay(10);
      continue;
    }
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      delay(50);
      while (Serial.available()) Serial.read();
      s.trim();
      return s;
    }
    s += c;
  }
}

void instruccion(const char* titulo, const char* texto) {
  Serial.println();
  Serial.println("==================================================");
  Serial.println(titulo);
  Serial.println(texto);
  Serial.println("--> Cuando este listo, pulsa Enter.");
  leerLinea();
}

bool esNumero(const String& s) { return s.length() && (isDigit(s[0]) || s[0] == '-' || s[0] == '.'); }

float pedirNumero(const char* mensaje, const char* unidad) {
  while (true) {
    Serial.println(mensaje);
    Serial.println("--> Escribe solo el numero y pulsa Enter.");
    String s = leerLinea();
    s.replace(',', '.');
    if (esNumero(s)) {
      float v = s.toFloat();
      Serial.printf("Recibido %g %s.\n", v, unidad);
      return v;
    }
    Serial.println("No recibi un numero. Intentalo otra vez.");
  }
}

// Lectura del luxometro. Q devuelve NAN para salir de la fase
float pedirLux() {
  while (true) {
    Serial.println("--> Escribe el numero del luxometro y pulsa Enter (Q sale de la fase).");
    String s = leerLinea();
    s.replace(',', '.');
    if (s == "q" || s == "Q") return NAN;
    if (esNumero(s)) {
      float v = s.toFloat();
      Serial.printf("Recibido %g lux.\n", v);
      return v;
    }
    Serial.println("No recibi un numero. Intentalo otra vez.");
  }
}

// Enter es si. Devuelve false con N
bool confirmar(const char* pregunta) {
  Serial.println(pregunta);
  Serial.println("--> Enter si, N no.");
  String s = leerLinea();
  return !(s == "n" || s == "N");
}

// ---------- LED ----------
void encender(uint8_t r, uint8_t b, uint8_t brillo) {
  fill_solid(leds, NUM_LED, CRGB(r, 0, b));
  FastLED.setBrightness(brillo);
  FastLED.show();
}

void apagar() { FastLED.clear(true); }

// Entre fases la mezcla queda encendida si ya se calento, para no perder el calentamiento
void reposo() {
  if (calentado) encender(MEZCLA_R, MEZCLA_B, BRILLO_TRABAJO);
  else apagar();
}

uint8_t brilloReal(uint8_t brillo) { return calculate_max_brightness_for_power_mW(leds, NUM_LED, brillo, 5 * TOPE_MA); }

uint8_t bloqueDe(uint8_t modulo) {
  for (uint8_t k = 0; k < NUM_MOD; k++) if (mapa[k] == modulo) return k;
  return 0;
}

// Color de cada configuracion de la fase F. El azul solo va al PWM que tiene el azul en la mezcla a ese brillo
void colorCfg(uint8_t cfg, uint8_t nivel, uint8_t& r, uint8_t& b, uint8_t& brillo) {
  if (cfg == 0) { r = MEZCLA_R; b = MEZCLA_B; brillo = nivel; }
  else if (cfg == 1) { r = 255; b = 0; brillo = nivel; }
  else { r = 0; b = 255; brillo = scale8(MEZCLA_B, nivel); }
}

// ---------- Memoria ----------
void guardarPuntos() {
  prefs.putBytes("ptsF", ptsF, sizeof(ptsF));
  prefs.putBytes("ptsG", ptsG, sizeof(ptsG));
  prefs.putBytes("ctrl", ctrl, sizeof(ctrl));
}

template <typename T> void leerBlob(const char* clave, T& v) {
  if (prefs.getBytesLength(clave) == sizeof(v)) prefs.getBytes(clave, &v, sizeof(v));
}

void cargar() {
  prefs.begin("calib3", false);
  hayBase = prefs.getBytesLength("base") == sizeof(base);
  if (hayBase) prefs.getBytes("base", base, sizeof(base));
  leerBlob("mapa", mapa);
  centro = prefs.getUChar("centro", centro);
  luxCero = prefs.getFloat("luxcero", NAN);
  leerBlob("gref", gRef);
  moduloRef = prefs.getUChar("modref", 1);
  hayE = prefs.getBool("hayE", false);
  float er[3] = {NAN, NAN, NAN};
  leerBlob("eres", er);
  cvRepet = er[0]; cvRepos = er[1]; rotMax = er[2];
  leerBlob("dres", dres);
  leerBlob("geoF", geoF);
  leerBlob("geoG", geoG);
  repsF = prefs.getUChar("reps", REPS_MAX);
  memset(ptsF, 0, sizeof(ptsF));
  memset(ptsG, 0, sizeof(ptsG));
  memset(ctrl, 0, sizeof(ctrl));
  leerBlob("ptsF", ptsF);
  leerBlob("ptsG", ptsG);
  leerBlob("ctrl", ctrl);
  leerBlob("cal", cal);
}

bool exigir(bool cond, const char* msg) {
  if (!cond) Serial.println(msg);
  return cond;
}

// ---------- Medicion de un punto ----------
// Espera hasta que la senal cambie menos de ESTAB_PASO_PCT en 10 s (minimo PASO_MIN_S, maximo PASO_MAX_S)
uint8_t estabilizar(bool& estable) {
  float h[PASO_MAX_S + 5];
  uint8_t n = 0;
  uint32_t t0 = millis();
  while (true) {
    uint32_t tc = millis();
    Muestra m;
    muestrear(3, m);
    if (n < sizeof(h) / sizeof(h[0])) h[n++] = m.par;
    uint32_t s = (tc - t0) / 1000;
    if (n >= 11 && s >= PASO_MIN_S) {
      float a = (h[n - 11] + h[n - 10] + h[n - 9]) / 3, b = (h[n - 3] + h[n - 2] + h[n - 1]) / 3;
      if (fabsf(b - a) <= max(ESTAB_PASO_PCT / 100 * fabsf(b), 2.0f)) {
        estable = true;
        return s;
      }
    }
    if (s >= PASO_MAX_S) {
      estable = false;
      return s;
    }
    while (millis() - tc < 1000) delay(5);
  }
}

void encabezadoDato() {
  Serial.print("COLS_DATO,fase,k,rep,dir,nivel,config,R,B,brillo,brillo_real,ms,est_s,estable,S_antes,S_despues,S_amb,S,"
               "dS_pct,lect_verde,g,lux,estado");
  for (uint8_t i = 0; i < NUM_CANALES; i++) Serial.printf(",%s", nombres[i]);
  Serial.println();
}

// Mide un punto. El sensor mide antes y despues de la lectura del luxometro y luego el ambiente.
// Devuelve 1 aceptado, 0 saltado y -1 si se sale de la fase
int8_t medirPunto(const char* fase, uint16_t k, uint8_t rep, uint8_t dir, uint8_t nivel, uint8_t cfg, uint8_t r, uint8_t b,
                  uint8_t brillo, float gEsp, Punto& out) {
  while (true) {
    encender(r, b, brillo);
    gEsperado = gEsp;
    Serial.println("Esperando a que la luz se estabilice (15 a 90 s). No muevas nada.");
    bool estable;
    uint8_t est = estabilizar(estable);
    Muestra a, d, amb;
    muestrear(N_MUESTRAS, a);
    uint32_t t = millis();
    Serial.println("Ahora lee la pantalla del luxometro.");
    float lux = pedirLux();
    if (isnan(lux)) {
      gEsperado = 0;
      return -1;
    }
    muestrear(N_MUESTRAS, d);
    medirAmbiente(amb);
    float sm = 0.5f * (a.par + d.par);
    float S = sm - amb.par;
    float dS = sm > 0 ? 100.0f * (d.par - a.par) / sm : 0;
    const char* estado = "OK";
    if (corrupta(a, N_MUESTRAS) || corrupta(d, N_MUESTRAS)) estado = "CORRUPTO";
    else if (a.sat || d.sat) estado = "SATURADO";
    else if (fabsf(dS) > ANTES_DESPUES_PCT) estado = "DERIVA";
    float g = 0.5f * (a.g + d.g);
    Serial.printf("DATO,%s,%u,%u,%u,%u,%s,%u,%u,%u,%u,%lu,%u,%u,%.2f,%.2f,%.2f,%.2f,%.3f,%u,%.4f,%.0f,%s", fase, k, rep + 1, dir,
                  nivel, NOMBRE_CFG[cfg], r, b, brillo, brilloReal(brillo), (unsigned long)t, est, estable, a.par, d.par,
                  amb.par, S, dS, a.verde + d.verde, g, lux, estado);
    for (uint8_t i = 0; i < NUM_CANALES; i++) Serial.printf(",%.2f", 0.5f * (a.c[i] + d.c[i]) - amb.c[i]);
    Serial.println();
    if (!strcmp(estado, "OK")) {
      out = {S, dS, amb.par, lux, g, t, est, (uint8_t)(a.verde + d.verde), 1};
      gEsperado = 0;
      return 1;
    }
    Serial.printf("# Punto rechazado (%s). Enter lo repite, S lo salta, Q sale de la fase.\n", estado);
    String s = leerLinea();
    if (s == "s" || s == "S") {
      out.estado = 2;
      gEsperado = 0;
      return 0;
    }
    if (s == "q" || s == "Q") {
      gEsperado = 0;
      return -1;
    }
  }
}

// Lux con el sensor justo antes y despues, para normalizar por cambios de la emision. Devuelve NAN si se sale
float luxConSensor(float& S) {
  Muestra a, d;
  muestrear(10, a);
  float lux = pedirLux();
  if (isnan(lux)) return NAN;
  muestrear(10, d);
  S = 0.5f * (a.par + d.par);
  return lux;
}

// Pide la luz de fondo. El luxometro esta en su calza, con la ventanita a la altura de la hoja, y no se corrige
bool pedirGeo(Geo& g) {
  Serial.printf("El luxometro va en su calza bajo M%u.\n", moduloRef);
  g.z = DIST_HOJA_MM;
  ledsEnPausa = true;
  FastLED.show(0);
  delay(1500);
  g.lux0 = pedirNumero("Luz de fondo. Los LED estan apagados. Lee el luxometro.", "lux");
  ledsEnPausa = false;
  FastLED.show();
  g.f = 1.0f;
  Serial.printf("GEO,%.2f,%.2f,%.0f,%.5f\n", g.z, 0.0f, g.lux0, g.f);
  return true;
}

// Toma la proporcion de verde de referencia de una configuracion con la confirmacion visual de Juan
bool referenciaColor(uint8_t cfg, uint8_t nivel) {
  uint8_t r, b, br;
  colorCfg(cfg, nivel, r, b, br);
  while (true) {
    encender(r, b, br);
    delay(3000);
    char msg[120];
    snprintf(msg, sizeof(msg), "Mira los 28 LED. Todos se ven del mismo color (%s), sin ninguno distinto?", NOMBRE_CFG[cfg]);
    if (confirmar(msg)) break;
    Serial.println("Reenviando el cuadro. Si vuelve a pasar, revisa la cadena antes de seguir.");
  }
  gEsperado = 0;
  Muestra m;
  muestrear(N_MUESTRAS, m);
  gRef[cfg] = m.g;
  prefs.putBytes("gref", gRef, sizeof(gRef));
  Serial.printf("GREF,%s,%u,%.4f,%.1f\n", NOMBRE_CFG[cfg], br, m.g, m.par);
  return true;
}

// ---------- Ajustes ----------
// forma 0 y = a x + b, 1 y = a x, 2 y = c x^2 + a x + b
struct Ajuste { uint16_t n; double a, b, c, r2, rmse, resMax, resRms, tB; };

double tCrit(int df) { return df > 0 ? 1.96 + 2.4 / df : 99; }   // t de Student al 95 % (aproximacion)

Ajuste ajustar(const float* x, const float* y, uint16_t n, uint8_t forma) {
  Ajuste r = {n, 0, 0, 0, 0, 0, 0, 0, 0};
  if (n < (forma == 2 ? 4 : 2)) return r;
  double sx = 0, sy = 0, sxx = 0, sxy = 0, sx3 = 0, sx4 = 0, sx2y = 0;
  for (uint16_t i = 0; i < n; i++) {
    double xi = x[i], yi = y[i];
    sx += xi; sy += yi; sxx += xi * xi; sxy += xi * yi;
    sx3 += xi * xi * xi; sx4 += xi * xi * xi * xi; sx2y += xi * xi * yi;
  }
  if (forma == 0) {
    double den = n * sxx - sx * sx;
    if (den == 0) return r;
    r.a = (n * sxy - sx * sy) / den;
    r.b = (sy - r.a * sx) / n;
  } else if (forma == 1) {
    if (sxx == 0) return r;
    r.a = sxy / sxx;
  } else {
    // Ecuaciones normales [n sx sxx; sx sxx sx3; sxx sx3 sx4] [b a c] = [sy sxy sx2y], por Gauss
    double M[3][4] = {{(double)n, sx, sxx, sy}, {sx, sxx, sx3, sxy}, {sxx, sx3, sx4, sx2y}};
    for (int i = 0; i < 3; i++) {
      int p = i;
      for (int j = i + 1; j < 3; j++) if (fabs(M[j][i]) > fabs(M[p][i])) p = j;
      for (int k = 0; k < 4; k++) { double t = M[i][k]; M[i][k] = M[p][k]; M[p][k] = t; }
      if (M[i][i] == 0) return r;
      for (int j = 0; j < 3; j++) {
        if (j == i) continue;
        double f = M[j][i] / M[i][i];
        for (int k = 0; k < 4; k++) M[j][k] -= f * M[i][k];
      }
    }
    r.b = M[0][3] / M[0][0];
    r.a = M[1][3] / M[1][1];
    r.c = M[2][3] / M[2][2];
  }
  double my = sy / n, ssr = 0, sst = 0, sr2 = 0;
  for (uint16_t i = 0; i < n; i++) {
    double yh = r.c * x[i] * (double)x[i] + r.a * x[i] + r.b;
    double e = y[i] - yh;
    ssr += e * e;
    sst += (y[i] - my) * (y[i] - my);
    double rp = y[i] != 0 ? 100.0 * e / y[i] : 0;
    sr2 += rp * rp;
    if (fabs(rp) > r.resMax) r.resMax = fabs(rp);
  }
  r.r2 = sst > 0 ? 1 - ssr / sst : 0;
  r.rmse = sqrt(ssr / n);
  r.resRms = sqrt(sr2 / n);
  if (forma == 0 && n > 2) {
    double s2 = ssr / (n - 2), sxxc = sxx - sx * sx / n;
    double seB = sqrt(s2 * (1.0 / n + (sx / n) * (sx / n) / sxxc));
    r.tB = seB > 0 ? r.b / seB : 0;
  }
  return r;
}

const char* NOMBRE_FORMA[3] = {"lineal", "origen", "cuadratico"};

void imprimirAjuste(const char* dominio, uint8_t forma, const Ajuste& r) {
  Serial.printf("AJUSTE,%s,%s,%u,%.6g,%.6g,%.6g,%.6f,%.4g,%.2f,%.2f,%.2f,%s\n", dominio, NOMBRE_FORMA[forma], r.n, r.a, r.b,
                r.c, r.r2, r.rmse, r.resMax, r.resRms, r.tB,
                forma == 0 ? (fabs(r.tB) > tCrit(r.n - 2) ? "si" : "no") : "-");
}

void imprimirCriterio(const char* nombre, float valor, const char* comp, float umbral, bool cumple) {
  Serial.printf("CRITERIO,%s,%.4g,%s,%.4g,%s\n", nombre, valor, comp, umbral, cumple ? "cumple" : "NO cumple");
}

// Indice de un punto de la fase F
uint16_t idxF(uint8_t rep, uint8_t dir, uint8_t lvl, uint8_t cfg) {
  uint8_t visita = dir == 0 ? lvl : (VISITAS - 1 - lvl);
  return rep * PUNTOS_REP + visita * 3 + cfg;
}

void desdeIdx(uint16_t k, uint8_t& rep, uint8_t& dir, uint8_t& lvl, uint8_t& cfg) {
  rep = k / PUNTOS_REP;
  uint8_t resto = k % PUNTOS_REP, visita = resto / 3;
  cfg = resto % 3;
  if (visita < NUM_NIV) { dir = 0; lvl = visita; }
  else { dir = 1; lvl = VISITAS - 1 - visita; }
}

float luxCorr(const Punto& p, const Geo& g) { return (p.lux - g.lux0) * g.f; }

// ---------- Fases ----------
// A. Sensor, cadena de LED, modulos y LED central
void faseA() {
  apagar();
  instruccion("FASE A. REVISION INICIAL (unos 3 minutos)",
              "1. Revisa el sensor y la cadena de LED.\n"
              "2. Primero se enciende cada LED en orden, uno por uno.\n"
              "3. Luego te preguntare que modulo se enciende y cual es el LED del centro.");
  Serial.printf("ID,part_id,0x%02X,esperado,0x%02X,revision,0x%02X\n", as7343.getPartID(), AS7343_CHIP_ID, as7343.getRevisionID());
  for (uint8_t i = 0; i < NUM_LED; i++) {
    FastLED.clear();
    leds[i] = CRGB(60, 60, 60);
    FastLED.setBrightness(255);
    FastLED.show();
    delay(250);
  }
  apagar();
  bool usado[NUM_MOD + 1] = {false};
  for (uint8_t k = 0; k < NUM_MOD; k++) {
    FastLED.clear();
    for (uint8_t i = 0; i < LED_MOD; i++) leds[k * LED_MOD + i] = CRGB(MEZCLA_R, 0, MEZCLA_B);
    FastLED.setBrightness(60);
    FastLED.show();
    uint8_t m = 0;
    while (m < 1 || m > NUM_MOD || usado[m]) {
      char msg[80];
      snprintf(msg, sizeof(msg), "Bloque %u de la cadena encendido. Que modulo es (1 a 4)?", k + 1);
      m = (uint8_t)pedirNumero(msg, "");
      if (m >= 1 && m <= NUM_MOD && usado[m]) Serial.println("Ese modulo ya lo asignaste.");
    }
    usado[m] = true;
    mapa[k] = m;
    Serial.printf("MAPA,%u,M%u\n", k + 1, m);
  }
  prefs.putBytes("mapa", mapa, sizeof(mapa));
  Serial.printf("# Orden de la cadena M%u, M%u, M%u, M%u\n", mapa[0], mapa[1], mapa[2], mapa[3]);
  uint8_t b1 = bloqueDe(1);
  for (uint8_t i = 0; i < LED_MOD; i++) {
    FastLED.clear();
    leds[b1 * LED_MOD + i] = CRGB(255, 255, 255);
    FastLED.setBrightness(60);
    FastLED.show();
    if (confirmar("En M1 hay un solo LED encendido. Es el del centro?")) {
      centro = i;
      break;
    }
  }
  prefs.putUChar("centro", centro);
  Serial.printf("CENTRO,%u\n", centro);
  encender(MEZCLA_R, MEZCLA_B, 100);
  delay(500);
  Muestra m;
  muestrear(10, m);
  Serial.printf("# Mezcla a brillo 100. Suma PAR %.0f cuentas, %u lecturas descartadas por el bus\n", m.par, m.rech);
  reposo();
}

// C. Linea base con el sensor tapado en todas las ganancias
void faseC() {
  apagar();
  calentado = false;
  instruccion("FASE C. LINEA BASE (unos 2 minutos)",
              "1. Cuarto oscuro y LED apagados.\n"
              "2. Tapa la ventanita del sensor con algo opaco, bien pegado.\n"
              "3. No lo muevas mientras mide.");
  Serial.print("COLS_BASE,ganancia");
  for (uint8_t i = 0; i < NUM_CANALES; i++) Serial.printf(",%s", nombres[i]);
  Serial.println();
  float gs = gEsperado;
  gEsperado = 0;
  for (uint8_t g = G_MIN; g <= G_MAX; g++) {
    ponerGanancia(g);
    Muestra m;
    muestrear(N_MUESTRAS, m, false);
    for (uint8_t i = 0; i < NUM_CANALES; i++) base[g][i] = m.c[i];
    Serial.printf("BASE,%.1f", factor(g));
    for (uint8_t i = 0; i < NUM_CANALES; i++) Serial.printf(",%.1f", m.c[i]);
    Serial.println();
  }
  gEsperado = gs;
  ponerGanancia(GANANCIA_FIJA);
  prefs.putBytes("base", base, sizeof(base));
  hayBase = true;
  Serial.println("Linea base guardada. Destapa el sensor.");
}

// D. Calentamiento. Lectura cada 10 s. Estable cuando tres lecturas a 1 min tienen maximo menos minimo bajo CAL_TOL_PCT
void faseD() {
  if (!exigir(hayBase, "Falta la linea base. Corre la fase C.")) return;
  instruccion("FASE D. CALENTAMIENTO (10 a 30 minutos, automatica)",
              "1. Sensor destapado en su posicion. No toques el panel.\n"
              "2. La mezcla queda a brillo de trabajo. El programa avisa cuando la luz este estable.\n"
              "3. Enter detiene la fase.");
  encender(MEZCLA_R, MEZCLA_B, BRILLO_TRABAJO);
  gEsperado = 0;
  const uint16_t NMAX = CAL_MAX_S / 10 + 1;
  static float s[CAL_MAX_S / 10 + 1];
  uint16_t n = 0, tEst = 0;
  bool cumple = false;
  uint32_t t0 = millis();
  Serial.println("COLS_CAL,t_s,S,rango_3min_pct");
  while (Serial.available()) Serial.read();
  while (n < NMAX) {
    uint32_t tc = millis();
    Muestra m;
    muestrear(10, m);
    s[n] = m.par;
    uint16_t t = (tc - t0) / 1000;
    float rango = NAN;
    if (n >= 12) {
      float a = s[n], b = s[n - 6], c = s[n - 12];
      float mx = max(a, max(b, c)), mn = min(a, min(b, c));
      rango = 100.0f * (mx - mn) / ((a + b + c) / 3);
      if (rango < CAL_TOL_PCT && tEst == 0) tEst = t;
      if (rango >= CAL_TOL_PCT) tEst = 0;
    }
    Serial.printf("CAL,%u,%.1f,%.3f\n", t, m.par, rango);
    n++;
    if (t >= CAL_MIN_S && !isnan(rango) && rango < CAL_TOL_PCT) {
      cumple = true;
      break;
    }
    if (Serial.available()) break;
    while (millis() - tc < 10000) delay(20);
  }
  while (Serial.available()) Serial.read();
  dres.tTot = (millis() - t0) / 1000;
  dres.tEst = tEst;
  dres.deriva = s[0] > 0 ? 100.0f * (s[n - 1] - s[0]) / s[0] : 0;
  dres.cumple = cumple;
  prefs.putBytes("dres", &dres, sizeof(dres));
  Serial.printf("CAL_FIN,%u,%u,%s,%.2f\n", dres.tEst, dres.tTot, cumple ? "si" : "no", dres.deriva);
  if (!cumple) {
    calentado = false;
    Serial.println("# No se cumplio el criterio. Repite la fase D antes de medir.");
    reposo();
    return;
  }
  calentado = true;
  Serial.printf("# Luz estable desde el segundo %u. Deriva total %.2f %%.\n", dres.tEst, dres.deriva);
  referenciaColor(0, BRILLO_TRABAJO);
  reposo();
}

// E. Luxometro con la mezcla caliente. Uniformidad, repetibilidad, reposicionamiento y centrado
void faseE() {
  if (!exigir(calentado, "Corre primero la fase D (calentamiento).")) return;
  instruccion("FASE E. LUXOMETRO CON LA MEZCLA (unos 10 minutos)",
              "1. El luxometro va siempre en su calza, con la ventanita a la altura del sensor.\n"
              "2. Primero lo llevas bajo M1, M2, M3 y M4. Luego queda bajo el modulo de referencia.\n"
              "3. En cada lectura espera unos 5 s a que la pantalla se quede quieta.");
  luxCero = pedirNumero("Cero. Tapa por completo la ventanita del luxometro y lee la pantalla.", "lux");
  prefs.putFloat("luxcero", luxCero);
  Serial.printf("LUXCERO,%.0f\n", luxCero);
  instruccion("UNIFORMIDAD", "Destapa el luxometro y ponlo en su calza bajo M1.");
  encender(MEZCLA_R, MEZCLA_B, BRILLO_TRABAJO);
  gEsperado = gRef[0];
  ledsEnPausa = true;
  FastLED.show(0);
  delay(1500);
  float lux0 = pedirNumero("Luz de fondo. Los LED estan apagados. Lee el luxometro.", "lux");
  ledsEnPausa = false;
  FastLED.show();
  delay(2000);
  Serial.println("COLS_UNIF,modulo,lux,S,lux_norm");
  float lu[NUM_MOD], Sref = 0, prom = 0;
  for (uint8_t k = 0; k < NUM_MOD; k++) {
    Serial.printf("Pon el luxometro bajo M%u.\n", k + 1);
    float S, lux = luxConSensor(S);
    if (isnan(lux)) { reposo(); return; }
    if (k == 0) Sref = S;
    lu[k] = (lux - lux0) * Sref / S;
    prom += lu[k] / NUM_MOD;
    Serial.printf("UNIF,M%u,%.0f,%.1f,%.1f\n", k + 1, lux, S, lu[k]);
  }
  uint8_t ref = 0;
  for (uint8_t k = 1; k < NUM_MOD; k++) if (fabsf(lu[k] - prom) < fabsf(lu[ref] - prom)) ref = k;
  moduloRef = ref + 1;
  for (uint8_t k = 0; k < NUM_MOD; k++)
    Serial.printf("UNIF_RES,M%u,%.4f,%.2f\n", k + 1, lu[k] / lu[ref], 100 * (lu[k] - prom) / prom);
  Serial.printf("REF,M%u,%.1f\n", moduloRef, prom);
  // Repetibilidad, reposicionamiento y centrado bajo el modulo de referencia
  const char* titulos[3] = {"REPET", "REPOS", "ROT"};
  const uint8_t veces[3] = {10, 5, 4};
  float res[3];
  for (uint8_t f = 0; f < 3; f++) {
    if (f == 0) Serial.printf("Deja el luxometro fijo bajo M%u. Te pedire 10 lecturas seguidas sin moverlo.\n", moduloRef);
    if (f == 1) Serial.println("Ahora 5 veces. Antes de cada lectura saca el luxometro del soporte y vuelve a ponerlo.");
    if (f == 2) Serial.println("Ahora 4 veces. Antes de cada lectura gira el luxometro 90 grados sobre su eje, sin moverlo de sitio.");
    Serial.printf("COLS_%s,i,lux,S,lux_norm\n", titulos[f]);
    float v[10], sum = 0, S0 = 0;
    for (uint8_t i = 0; i < veces[f]; i++) {
      if (f > 0) instruccion(f == 1 ? "REPOSICIONAMIENTO" : "CENTRADO", f == 1 ? "Saca y vuelve a poner el luxometro." : "Gira el luxometro 90 grados.");
      float S, lux = luxConSensor(S);
      if (isnan(lux)) { reposo(); return; }
      if (i == 0) S0 = S;
      v[i] = (lux - lux0) * S0 / S;
      sum += v[i];
      Serial.printf("%s,%u,%.0f,%.1f,%.1f\n", titulos[f], i + 1, lux, S, v[i]);
    }
    float mu = sum / veces[f], ss = 0, dmax = 0;
    for (uint8_t i = 0; i < veces[f]; i++) {
      ss += (v[i] - mu) * (v[i] - mu);
      dmax = max(dmax, fabsf(v[i] - mu));
    }
    res[f] = f < 2 ? 100 * sqrtf(ss / (veces[f] - 1)) / mu : 100 * dmax / mu;
    Serial.printf("%s_RES,%u,%.1f,%.3f\n", titulos[f], veces[f], mu, res[f]);
  }
  cvRepet = res[0]; cvRepos = res[1]; rotMax = res[2];
  hayE = true;
  prefs.putUChar("modref", moduloRef);
  prefs.putBool("hayE", true);
  prefs.putBytes("eres", res, sizeof(res));
  Serial.printf("# Referencia M%u. Repetibilidad CV %.2f %%, reposicionamiento CV %.2f %%, centrado %.2f %%\n", moduloRef, cvRepet,
                cvRepos, rotMax);
  reposo();
}

uint16_t contarF(uint8_t est) {
  uint16_t n = 0;
  for (uint16_t k = 0; k < repsF * PUNTOS_REP; k++) if (ptsF[k].estado == est) n++;
  return n;
}

void medirF(uint16_t k) {
  uint8_t rep, dir, lvl, cfg, r, b, br;
  desdeIdx(k, rep, dir, lvl, cfg);
  colorCfg(cfg, NIV[lvl], r, b, br);
  Serial.println();
  Serial.printf("PUNTO %u de %u. Repeticion %u, %s, nivel %u, %s a brillo %u.\n", k + 1, repsF * PUNTOS_REP, rep + 1,
                dir ? "bajando" : "subiendo", NIV[lvl], NOMBRE_CFG[cfg], br);
}

// F. Curvas. En cada nivel se miden la mezcla, el rojo solo y el azul solo
void faseF() {
  if (!exigir(hayBase, "Falta la linea base. Corre la fase C.")) return;
  if (!exigir(calentado, "Corre primero la fase D (calentamiento).")) return;
  uint16_t total = repsF * PUNTOS_REP, hechos = contarF(1) + contarF(2);
  char msg[200];
  snprintf(msg, sizeof(msg),
           "FASE F. CURVAS (unos 30 minutos por repeticion)\nHay %u de %u puntos medidos o saltados.\n"
           "Enter continua, 0 empieza de cero, o escribe el numero de un punto para repetir solo ese.", hechos, total);
  Serial.println();
  Serial.println("==================================================");
  Serial.println(msg);
  String s = leerLinea();
  int solo = -1;
  if (s == "0" || ctrl[0].estado != 1) {
    if (s != "0") Serial.println("No hay lectura de control inicial. Se empieza de cero.");
    uint8_t rr = 0;
    while (rr < 1 || rr > REPS_MAX) rr = (uint8_t)pedirNumero("Cuantas repeticiones (1 a 3)? Recomendado 3.", "");
    repsF = rr;
    prefs.putUChar("reps", repsF);
    memset(ptsF, 0, sizeof(ptsF));
    memset(ctrl, 0, sizeof(ctrl));
    instruccion("PREPARACION",
                "1. Luxometro fijo bajo el modulo de referencia. NO lo muevas hasta terminar la fase G.\n"
                "2. Nada de manos ni sombras. Tapa la pantalla del computador si alumbra el luxometro.");
    pedirGeo(geoF);
    prefs.putBytes("geoF", &geoF, sizeof(geoF));
    referenciaColor(1, NIV[3]);
    referenciaColor(2, NIV[3]);
    encabezadoDato();
    Serial.println("Lectura de control inicial con la mezcla a brillo de trabajo.");
    if (medirPunto("CTRL", 0, 0, 0, BRILLO_TRABAJO, 0, MEZCLA_R, MEZCLA_B, BRILLO_TRABAJO, gRef[0], ctrl[0]) < 0) {
      reposo();
      return;
    }
    guardarPuntos();
    total = repsF * PUNTOS_REP;
  } else if (s.length()) {
    solo = s.toInt() - 1;
    if (solo < 0 || solo >= total) {
      Serial.println("Numero de punto fuera de rango.");
      return;
    }
  }
  encabezadoDato();
  for (uint16_t k = 0; k < total; k++) {
    if (solo >= 0 && k != solo) continue;
    if (solo < 0 && ptsF[k].estado != 0) continue;
    uint8_t rep, dir, lvl, cfg, r, b, br;
    desdeIdx(k, rep, dir, lvl, cfg);
    colorCfg(cfg, NIV[lvl], r, b, br);
    medirF(k);
    int8_t res = medirPunto("F", k + 1, rep, dir, NIV[lvl], cfg, r, b, br, gRef[cfg], ptsF[k]);
    if (res < 0) break;
    guardarPuntos();
  }
  Serial.printf("# Fase F. %u de %u puntos aceptados, %u saltados.\n", contarF(1), total, contarF(2));
  reposo();
}

// G. Validacion con la mezcla en brillos que no entran al ajuste, y control final
void faseG() {
  if (!exigir(calentado, "Corre primero la fase D (calentamiento).")) return;
  if (!exigir(contarF(1) > 0, "Faltan puntos de la fase F.")) return;
  instruccion("FASE G. VALIDACION (unos 5 minutos)",
              "Mezcla en 4 brillos que no entran al ajuste y una lectura de control al final.");
  if (confirmar("El luxometro sigue en la misma posicion y distancia que en la fase F?")) geoG = geoF;
  else pedirGeo(geoG);
  prefs.putBytes("geoG", &geoG, sizeof(geoG));
  bool rehacer = false;
  for (uint8_t i = 0; i < 4; i++) if (ptsG[i].estado) rehacer = true;
  if (rehacer && !confirmar("Ya hay puntos de validacion. Enter los conserva y mide solo los que faltan. N los mide todos de nuevo."))
    memset(ptsG, 0, sizeof(ptsG));
  encabezadoDato();
  for (uint8_t i = 0; i < 4; i++) {
    if (ptsG[i].estado) continue;
    Serial.printf("\nVALIDACION %u de 4. Mezcla a brillo %u.\n", i + 1, VAL[i]);
    if (medirPunto("G", i + 1, 0, 0, VAL[i], 0, MEZCLA_R, MEZCLA_B, VAL[i], gRef[0], ptsG[i]) < 0) {
      guardarPuntos();
      reposo();
      return;
    }
    guardarPuntos();
  }
  Serial.println("\nLectura de control final con la mezcla a brillo de trabajo.");
  medirPunto("CTRL", 1, 0, 0, BRILLO_TRABAJO, 0, MEZCLA_R, MEZCLA_B, BRILLO_TRABAJO, gRef[0], ctrl[1]);
  guardarPuntos();
  reposo();
}

// H. Todos los calculos con los puntos guardados
void faseH() {
  static float x1[NF], y1[NF], x2[NF], y2[NF], xr[NF], yr[NF], xb[NF], yb[NF], xm[NF], ym[NF];
  uint16_t nr = 0, nb = 0, nm = 0, nt = 0;
  uint16_t total = repsF * PUNTOS_REP;
  Serial.printf("CONST_ENTRADA,K_ROJO,%.4f,K_AZUL,%.4f,z0,%.3f,f_geo_F,%.5f,lux0_F,%.0f,f_geo_G,%.5f,lux0_G,%.0f,reps,%u\n", K_ROJO,
                K_AZUL, 0.0f, geoF.f, geoF.lux0, geoG.f, geoG.lux0, repsF);
  for (uint16_t k = 0; k < total; k++) {
    if (ptsF[k].estado != 1) continue;
    uint8_t rep, dir, lvl, cfg;
    desdeIdx(k, rep, dir, lvl, cfg);
    float L = luxCorr(ptsF[k], geoF);
    if (cfg == 0) { xm[nm] = ptsF[k].S; ym[nm++] = L; }
    if (cfg == 1) { xr[nr] = ptsF[k].S; yr[nr++] = L; }
    if (cfg == 2) { xb[nb] = ptsF[k].S; yb[nb++] = L; }
  }
  Serial.println("COLS_AJUSTE,dominio,forma,n,a,b,c,R2,RMSE,res_max_pct,res_rms_pct,t_intercepto,intercepto_significativo");
  Ajuste ar = ajustar(xr, yr, nr, 0), ab = ajustar(xb, yb, nb, 0);
  imprimirAjuste("LUX_ROJO", 0, ar);
  imprimirAjuste("LUX_ROJO", 1, ajustar(xr, yr, nr, 1));
  imprimirAjuste("LUX_AZUL", 0, ab);
  imprimirAjuste("LUX_AZUL", 1, ajustar(xb, yb, nb, 1));
  imprimirAjuste("LUX_MEZCLA", 0, ajustar(xm, ym, nm, 0));
  imprimirAjuste("LUX_MEZCLA", 1, ajustar(xm, ym, nm, 1));
  // Ternas de cada visita. Fraccion de lux del rojo, PPFD de referencia y suma de colores
  static float frx[NF], fry[NF];
  float sumaMax = 0;
  Serial.println("COLS_SUMA,rep,dir,nivel,lux_mezcla,lux_rojo_mas_azul,dif_lux_pct,S_mezcla,S_rojo_mas_azul,dif_S_pct,f_rojo,PPFD_mezcla,PPFD_colores");
  for (uint8_t rep = 0; rep < repsF; rep++) {
    for (uint8_t v = 0; v < VISITAS; v++) {
      uint16_t k = rep * PUNTOS_REP + v * 3;
      if (ptsF[k].estado != 1 || ptsF[k + 1].estado != 1 || ptsF[k + 2].estado != 1) continue;
      uint8_t r_, dir, lvl, c_;
      desdeIdx(k, r_, dir, lvl, c_);
      float Lm = luxCorr(ptsF[k], geoF), Lr = luxCorr(ptsF[k + 1], geoF), Lb = luxCorr(ptsF[k + 2], geoF);
      float Sm = ptsF[k].S, Ss = ptsF[k + 1].S + ptsF[k + 2].S;
      float fr = Lr / (Lr + Lb);
      float Pm = Lm * (fr / K_ROJO + (1 - fr) / K_AZUL), Pc = Lr / K_ROJO + Lb / K_AZUL;
      float dL = 100 * (Lm - (Lr + Lb)) / (Lr + Lb), dS = 100 * (Sm - Ss) / Ss;
      sumaMax = max(sumaMax, fabsf(dL));
      Serial.printf("SUMA,%u,%u,%u,%.1f,%.1f,%.2f,%.1f,%.1f,%.2f,%.4f,%.3f,%.3f\n", rep + 1, dir, NIV[lvl], Lm, Lr + Lb, dL, Sm, Ss, dS,
                    fr, Pm, Pc);
      x1[nt] = Sm; y1[nt] = Pm; x2[nt] = Ss; y2[nt] = Pc;
      frx[nt] = NIV[lvl]; fry[nt] = fr;
      nt++;
    }
  }
  if (nt < 3) {
    Serial.println("Faltan puntos completos de la fase F (mezcla, rojo y azul en al menos 3 visitas).");
    return;
  }
  Ajuste afr = ajustar(frx, fry, nt, 0);
  Serial.printf("FRACCION_ROJO,pendiente,%.6g,intercepto,%.6g,R2,%.4f\n", afr.a, afr.b, afr.r2);
  // Modelo 1, mezcla medida. Modelo 2, suma de los colores
  const char* dom[2] = {"PPFD_MEZCLA", "PPFD_COLORES"};
  Ajuste mod[2][3];
  for (uint8_t f = 0; f < 3; f++) {
    mod[0][f] = ajustar(x1, y1, nt, f);
    mod[1][f] = ajustar(x2, y2, nt, f);
    imprimirAjuste(dom[0], f, mod[0][f]);
    imprimirAjuste(dom[1], f, mod[1][f]);
  }
  // Validacion de los dos modelos en sus tres formas
  double eMax[2][3] = {{0, 0, 0}, {0, 0, 0}}, eRms[2][3] = {{0, 0, 0}, {0, 0, 0}};
  uint8_t nv = 0;
  Serial.println("COLS_VALID,brillo,S,lux,f_rojo,PPFD_ref,modelo,forma,PPFD_pred,err_pct");
  for (uint8_t i = 0; i < 4; i++) {
    if (ptsG[i].estado != 1) continue;
    float Lm = luxCorr(ptsG[i], geoG), fr = afr.a * VAL[i] + afr.b;
    float Pref = Lm * (fr / K_ROJO + (1 - fr) / K_AZUL);
    for (uint8_t m = 0; m < 2; m++)
      for (uint8_t f = 0; f < 3; f++) {
        double S = ptsG[i].S, pred = mod[m][f].c * S * S + mod[m][f].a * S + mod[m][f].b, e = 100 * (pred - Pref) / Pref;
        eMax[m][f] = max(eMax[m][f], fabs(e));
        eRms[m][f] += e * e;
        Serial.printf("VALID,%u,%.1f,%.0f,%.4f,%.3f,%s,%s,%.3f,%.2f\n", VAL[i], ptsG[i].S, Lm, fr, Pref, dom[m], NOMBRE_FORMA[f], pred, e);
      }
    nv++;
  }
  for (uint8_t m = 0; m < 2; m++)
    for (uint8_t f = 0; f < 3; f++) {
      eRms[m][f] = nv ? sqrt(eRms[m][f] / nv) : NAN;
      Serial.printf("VALID_RES,%s,%s,%u,%.2f,%.2f\n", dom[m], NOMBRE_FORMA[f], nv, eMax[m][f], eRms[m][f]);
    }
  // Se elige el modelo y la forma con menor error de validacion. Sin validacion, la mezcla medida con la recta
  // (con intercepto solo si es significativo)
  uint8_t elegido = 0, forma[2];
  forma[0] = forma[1] = fabs(mod[0][0].tB) > tCrit(nt - 2) ? 0 : 1;
  if (nv) {
    double mejor = 1e30;
    for (uint8_t m = 0; m < 2; m++)
      for (uint8_t f = 0; f < 3; f++)
        if (eRms[m][f] < mejor) { mejor = eRms[m][f]; elegido = m; forma[m] = f; }
  }
  const Ajuste& ae = mod[elegido][forma[elegido]];
  cal = {(float)ae.a, (float)ae.b, (float)ae.c, (uint8_t)(elegido + 1), forma[elegido], 1};
  prefs.putBytes("cal", &cal, sizeof(cal));
  // Repetibilidad entre repeticiones e histeresis (lux por cuenta)
  float cvMax = 0, histMax = 0;
  Serial.println("COLS_REPIT,config,dir,nivel,n,cv_pct");
  Serial.println("COLS_HIST,config,nivel,dif_bajando_subiendo_pct");
  for (uint8_t cfg = 0; cfg < 3; cfg++) {
    for (uint8_t lvl = 0; lvl < NUM_NIV; lvl++) {
      float mDir[2] = {0, 0};
      uint8_t nDir[2] = {0, 0};
      for (uint8_t dir = 0; dir < 2; dir++) {
        if (dir == 1 && lvl == NUM_NIV - 1) continue;
        float v[REPS_MAX];
        uint8_t n = 0;
        for (uint8_t rep = 0; rep < repsF; rep++) {
          const Punto& p = ptsF[idxF(rep, dir, lvl, cfg)];
          if (p.estado == 1 && p.S > 0) v[n++] = luxCorr(p, geoF) / p.S;
        }
        float mu = 0;
        for (uint8_t i = 0; i < n; i++) mu += v[i] / n;
        mDir[dir] = mu;
        nDir[dir] = n;
        if (n >= 2) {
          float ss = 0;
          for (uint8_t i = 0; i < n; i++) ss += (v[i] - mu) * (v[i] - mu);
          float cv = 100 * sqrtf(ss / (n - 1)) / mu;
          cvMax = max(cvMax, cv);
          Serial.printf("REPIT,%s,%u,%u,%u,%.3f\n", NOMBRE_CFG[cfg], dir, NIV[lvl], n, cv);
        }
      }
      if (nDir[0] && nDir[1]) {
        float h = 100 * (mDir[1] - mDir[0]) / mDir[0];
        histMax = max(histMax, fabsf(h));
        Serial.printf("HIST,%s,%u,%.3f\n", NOMBRE_CFG[cfg], NIV[lvl], h);
      }
    }
  }
  // Control de la geometria
  float ctrlDif = NAN;
  if (ctrl[0].estado == 1 && ctrl[1].estado == 1)
    ctrlDif = 100 * ((luxCorr(ctrl[1], geoG) / ctrl[1].S) / (luxCorr(ctrl[0], geoF) / ctrl[0].S) - 1);
  Serial.printf("CONTROL,%.1f,%.0f,%.1f,%.0f,%.3f\n", ctrl[0].S, ctrl[0].lux, ctrl[1].S, ctrl[1].lux, ctrlDif);
  // Presupuesto de incertidumbre (incertidumbres tipicas relativas en %)
  float Lw = ctrl[0].estado == 1 ? luxCorr(ctrl[0], geoF) : ym[nm ? nm - 1 : 0];
  float frw = afr.a * BRILLO_TRABAJO + afr.b;
  float Pc = frw / K_ROJO + (1 - frw) / K_AZUL, Pmin = frw / K_ROJO_MAX + (1 - frw) / K_AZUL_MAX,
        Pmax = frw / K_ROJO_MIN + (1 - frw) / K_AZUL_MIN;
  float uLux = (LUX_EXACT_PCT + 100 * LUX_DIGITOS / Lw) / sqrtf(3);
  float uK = 100 * (Pmax - Pmin) / (2 * Pc) / sqrtf(3);
  float uDist = SENS_DIST_PCT_MM * TOL_DIST_MM / sqrtf(3);
  float uRep = isnan(cvRepet) ? 0 : cvRepet, uPos = isnan(cvRepos) ? 0 : cvRepos, uAj = ae.resRms;
  float uc = sqrtf(uLux * uLux + uK * uK + uDist * uDist + uRep * uRep + uPos * uPos + uAj * uAj), U = 2 * uc;
  Serial.println("COLS_INCERT,componente,u_pct");
  Serial.printf("INCERT,luxometro,%.2f\nINCERT,factores_k,%.2f\nINCERT,distancia,%.2f\nINCERT,repetibilidad,%.2f\n", uLux, uK, uDist, uRep);
  Serial.printf("INCERT,reposicionamiento,%.2f\nINCERT,ajuste,%.2f\nINCERT,combinada,%.2f\nINCERT,expandida_k2,%.2f\n", uPos, uAj, uc, U);
  Serial.printf("BANDA_K,PPFD_min_pct,%.1f,PPFD_max_pct,%.1f\n", 100 * (Pmin / Pc - 1), 100 * (Pmax / Pc - 1));
  Serial.printf("# Con el setpoint de 100 umol, el PPFD real queda entre %.0f y %.0f (U = %.1f %%, k = 2). Los factores k solos dan de %.0f a %.0f.\n",
                100 - U, 100 + U, U, 100 * Pmin / Pc, 100 * Pmax / Pc);
  // Criterios
  Serial.println("COLS_CRITERIO,criterio,valor,comparacion,umbral,resultado");
  imprimirCriterio("R2_rojo", ar.r2, ">=", CR_R2, ar.r2 >= CR_R2);
  imprimirCriterio("residuo_max_rojo_pct", ar.resMax, "<", CR_RES_PCT, ar.resMax < CR_RES_PCT);
  imprimirCriterio("R2_azul", ab.r2, ">=", CR_R2, ab.r2 >= CR_R2);
  imprimirCriterio("residuo_max_azul_pct", ab.resMax, "<", CR_RES_PCT, ab.resMax < CR_RES_PCT);
  imprimirCriterio("validacion_err_max_pct", eMax[elegido][forma[elegido]], "<", CR_VAL_PCT, nv && eMax[elegido][forma[elegido]] < CR_VAL_PCT);
  imprimirCriterio("repetibilidad_cv_max_pct", cvMax, "<", CR_CV_PCT, cvMax < CR_CV_PCT);
  imprimirCriterio("suma_colores_max_pct", sumaMax, "<", CR_SUMA_PCT, sumaMax < CR_SUMA_PCT);
  imprimirCriterio("calentamiento", dres.cumple, "=", 1, dres.cumple);
  imprimirCriterio("puntos_aceptados_corruptos", 0, "=", 0, true);
  imprimirCriterio("control_geometria_pct", ctrlDif, "<", CR_CTRL_PCT, !isnan(ctrlDif) && fabsf(ctrlDif) < CR_CTRL_PCT);
  Serial.printf("HISTERESIS_MAX,%.3f\n", histMax);
  Serial.printf("CONST,PPFD_A,%.6g,PPFD_B,%.6g,PPFD_C,%.6g,modelo,%s,forma,%s,senal,suma10_PAR_neta_512X\n", cal.a, cal.b, cal.c,
                dom[elegido], NOMBRE_FORMA[forma[elegido]]);
  Serial.printf("# Constantes para Luz. PPFD = %.6g S^2 + %.6g S + %.6g (%s, %s).\n", cal.c, cal.a, cal.b, dom[elegido],
                NOMBRE_FORMA[forma[elegido]]);
}

// Un tramo del lazo. Devuelve false si se pulso Enter. Imprime las metricas del tramo al terminar
bool tramo(const char* nombre, float ref, float refAnt, uint32_t segundos, uint8_t& brillo, uint32_t t0) {
  static bool corrigiendo = false;
  float tt[100], pp[100];
  uint8_t n = 0;
  uint32_t fin = millis() + segundos * 1000UL;
  bool sigue = true;
  while ((int32_t)(millis() - fin) < 0) {
    uint32_t tc = millis();
    Muestra m;
    muestrear(3, m);
    float pf = cal.c * m.par * m.par + cal.a * m.par + cal.b, e = ref - pf;
    bool enBanda = fabsf(e) <= BANDA * ref;
    if (!enBanda) corrigiendo = true;
    else if (fabsf(e) <= BANDA_INT * ref) corrigiendo = false;
    uint8_t antes = brillo;
    if (corrigiendo) {
      uint8_t paso = fabsf(e) > UMBRAL_GRUESO * ref ? PASO_GRUESO : PASO_FINO;
      brillo = constrain((int)brillo + (e > 0 ? paso : -paso), 0, 255);
      FastLED.setBrightness(brillo);
      FastLED.show();
    }
    float t = (tc - t0) / 1000.0f;
    if (n < 100) { tt[n] = t; pp[n] = pf; n++; }
    Serial.printf("LAZO,%.1f,%s,%.0f,%.2f,%.2f,%u,%u,%u,%u,%u\n", t, nombre, ref, pf, e, enBanda, corrigiendo, antes, brillo, m.sat ? 1 : 0);
    if (Serial.available()) {
      while (Serial.available()) Serial.read();
      sigue = false;
      break;
    }
    while (millis() - tc < PERIODO_MS) delay(5);
  }
  if (n) {
    int16_t ultFuera = -1;
    float sumE = 0, desvMax = 0, sobre = 0;
    uint8_t nE = 0;
    for (uint8_t i = 0; i < n; i++) {
      if (fabsf(ref - pp[i]) > BANDA * ref) ultFuera = i;
      if (tt[i] >= tt[n - 1] - 30) { sumE += (ref - pp[i]) / ref * 100; nE++; }
      desvMax = max(desvMax, fabsf(pp[i] - ref) / ref * 100);
      if (refAnt > 0 && refAnt != ref) sobre = max(sobre, (ref > refAnt ? pp[i] - ref : ref - pp[i]) / fabsf(ref - refAnt) * 100);
    }
    float estab = ultFuera + 1 < n ? tt[ultFuera + 1] - tt[0] : NAN;
    Serial.printf("LAZO_MET,%s,%.0f,%.0f,%.1f,%.1f,%.2f,%.1f,%.2f\n", nombre, ref, refAnt, tt[n - 1] - tt[0] + 1, estab, nE ? sumE / nE : NAN,
                  refAnt > 0 && refAnt != ref ? sobre : NAN, desvMax);
  }
  return sigue;
}

// I. Prueba del lazo. Tres cambios de 60 a 100 y una perturbacion por software (un modulo a la mitad)
void faseI() {
  if (!exigir(cal.ok, "Faltan las constantes. Corre la fase H.")) return;
  // El lazo corrige la deriva de los LED por si mismo, asi que el calentamiento es recomendado pero no obligatorio
  if (!calentado) Serial.println("# Aviso. No se hizo la fase D en esta sesion. Se sigue igual.");
  char msg[300];
  snprintf(msg, sizeof(msg),
           "El lazo corrige fuera de +-3 %% y para dentro de +-1 %%, con pasos de 5 lejos del setpoint y de 1 cerca, cada segundo.\n"
           "1. Sensor en su posicion. El luxometro ya no hace falta.\n"
           "2. Tres cambios de 60 a 100 umol y luego M%u baja a la mitad durante 30 s.\n"
           "3. No toques nada. Enter detiene la prueba.", moduloRef);
  instruccion("FASE I. PRUEBA DEL LAZO (unos 10 minutos)", msg);
  Serial.printf("# Constantes PPFD = %.6g S^2 + %.6g S + %.6g\n", cal.c, cal.a, cal.b);
  Serial.printf("LAZO_CONF,banda,%.3f,banda_int,%.3f,umbral_grueso,%.3f,paso_grueso,%u,paso_fino,%u,periodo_ms,%lu\n", BANDA, BANDA_INT,
                UMBRAL_GRUESO, PASO_GRUESO, PASO_FINO, (unsigned long)PERIODO_MS);
  Serial.println("COLS_LAZO,t_s,tramo,setpoint,ppfd,error,en_banda,corrigiendo,brillo_antes,brillo_despues,saturado");
  Serial.println("COLS_LAZO_MET,tramo,setpoint,setpoint_anterior,duracion_s,establecimiento_s,error_estacionario_pct,sobreimpulso_pct,desviacion_max_pct");
  gEsperado = gRef[0];
  uint8_t brillo = BRILLO_ARRANQUE;
  encender(MEZCLA_R, MEZCLA_B, brillo);
  uint32_t t0 = millis();
  bool sigue = tramo("INICIO_60", 60, 0, 60, brillo, t0);
  for (uint8_t r = 1; sigue && r <= 3; r++) {
    char n100[12], n60[12];
    snprintf(n100, sizeof(n100), "R%u_100", r);
    snprintf(n60, sizeof(n60), "R%u_60", r);
    sigue = tramo(n100, 100, 60, 90, brillo, t0);
    if (sigue && r < 3) sigue = tramo(n60, 60, 100, 60, brillo, t0);
  }
  if (sigue) {
    uint8_t b0 = bloqueDe(moduloRef) * LED_MOD;
    for (uint8_t i = 0; i < LED_MOD; i++) leds[b0 + i] = CRGB(MEZCLA_R / 2, 0, MEZCLA_B / 2);
    FastLED.show();
    Serial.printf("# PERTURBACION. M%u a la mitad.\n", moduloRef);
    sigue = tramo("PERTURBACION", 100, 100, 30, brillo, t0);
    fill_solid(leds, NUM_LED, CRGB(MEZCLA_R, 0, MEZCLA_B));
    FastLED.show();
    Serial.printf("# M%u restablecido.\n", moduloRef);
    if (sigue) tramo("RECUPERACION", 100, 100, 60, brillo, t0);
  }
  gEsperado = 0;
  reposo();
  Serial.println("Prueba del lazo terminada.");
}

// L. Lectura continua sin restar nada. Termina con Enter
void faseL() {
  Serial.printf("Lectura continua del sensor a %.0fX. Enter vuelve al menu.\n", factor(ganancia));
  Serial.print("COLS_LEER,t_s");
  for (uint8_t i = 0; i < NUM_CANALES; i++) Serial.printf(",%s", nombres[i]);
  Serial.println(",suma_PAR,saturado");
  while (Serial.available()) Serial.read();
  uint32_t t0 = millis();
  while (!Serial.available()) {
    uint32_t tc = millis();
    FastLED.show();
    leerSeguro();
    if (lecturaCorrupta()) continue;
    float par = 0;
    for (uint8_t j = 0; j < NUM_PAR; j++) par += datos[indices[PAR[j]]];
    Serial.printf("LEER,%.1f", (tc - t0) / 1000.0f);
    for (uint8_t i = 0; i < NUM_CANALES; i++) Serial.printf(",%u", datos[indices[i]]);
    Serial.printf(",%.0f,%u\n", par, saturado() ? 1 : 0);
    while (millis() - tc < 500) delay(5);
  }
  while (Serial.available()) Serial.read();
}

void menu() {
  uint16_t total = repsF * PUNTOS_REP;
  uint8_t nG = 0;
  for (uint8_t i = 0; i < 4; i++) if (ptsG[i].estado == 1) nG++;
  Serial.println();
  Serial.println("==================================================");
  Serial.println("MENU. Escribe la letra de la fase y pulsa Enter. Orden recomendado A, C, D, E, F, G, H, I.");
  Serial.printf("A  Revision inicial (cadena M%u, M%u, M%u, M%u, LED central %u)\n", mapa[0], mapa[1], mapa[2], mapa[3], centro);
  Serial.printf("C  Linea base, sensor tapado (%s)\n", hayBase ? "guardada" : "sin hacer");
  Serial.printf("D  Calentamiento (%s)\n", calentado ? "hecho en esta sesion" : "pendiente en esta sesion");
  if (hayE) Serial.printf("E  Luxometro con la mezcla (referencia M%u)\n", moduloRef);
  else Serial.println("E  Luxometro con la mezcla (sin hacer)");
  Serial.printf("F  Curvas (%u de %u puntos)\n", contarF(1), total);
  Serial.printf("G  Validacion (%u de 4, control final %s)\n", nG, ctrl[1].estado == 1 ? "si" : "no");
  Serial.printf("H  Ajustes y constantes (%s)\n", cal.ok ? "calculadas" : "sin calcular");
  Serial.println("I  Prueba del lazo");
  Serial.println("L  Lectura continua del sensor");
  String s = leerLinea();
  s.toUpperCase();
  if (s.length() != 1) {
    Serial.println("Escribe solo una letra.");
    return;
  }
  switch (s[0]) {
    case 'A': faseA(); break;
    case 'C': faseC(); break;
    case 'D': faseD(); break;
    case 'E': faseE(); break;
    case 'F': faseF(); break;
    case 'G': faseG(); break;
    case 'H': faseH(); break;
    case 'I': faseI(); break;
    case 'L': faseL(); break;
    default: Serial.println("Letra no valida.");
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  FastLED.addLeds<WS2812B, PIN_LED, GRB>(leds, NUM_LED);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, TOPE_MA);
  FastLED.setDither(0);
  FastLED.clear(true);
  gpio_set_drive_capability((gpio_num_t)PIN_LED, GPIO_DRIVE_CAP_3);
  cargar();
  conectar();
  Serial.println("# CALIBRACION AS7343 v3");
  Serial.printf("# NUM_LED=%u TOPE_MA=%u MEZCLA_R=%u MEZCLA_B=%u BRILLO_TRABAJO=%u ATIME=29 ASTEP=599 GANANCIA=%.0fX\n", NUM_LED, TOPE_MA,
                MEZCLA_R, MEZCLA_B, BRILLO_TRABAJO, factor(GANANCIA_FIJA));
  Serial.printf("# K_ROJO=%.2f (%.2f a %.2f) K_AZUL=%.2f (%.2f a %.2f)\n", K_ROJO, K_ROJO_MIN, K_ROJO_MAX, K_AZUL, K_AZUL_MIN,
                K_AZUL_MAX);
}

void loop() { menu(); }
