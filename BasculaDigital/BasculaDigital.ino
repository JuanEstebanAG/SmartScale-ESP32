/**
 * =================================================================================
 *   PROYECTO: BÁSCULA DIGITAL DE PRECISIÓN PROFESIONAL CON ESP32-S3 Y HX711
 *   AUTOR: Juan Esteban Artunduaga (Bioingeniería UdeA)
 *   FECHA: Mayo 2026
 *   PLATAFORMA: ESP32-S3 (Espressif Systems)
 *   DESCRIPCIÓN:
 *   Firmware industrial y robusto para instrumentación y adquisición de peso. 
 *   Implementa filtrado digital avanzado (Trimmed Mean + EMA Adaptativo), máquina 
 *   de estados finitos (FSM) no bloqueante, calibración semiautomática almacenada 
 *   en almacenamiento no volátil (NVS - Preferences), gestión inteligente de 
 *   energía (Light Sleep), visualización premium mediante pantalla OLED SSD1306 
 *   (128x32 I2C) con remapeo de pines a nivel de hardware, y servidor WiFi
 *   bajo demanda con interfaz web profesional para consulta remota de peso
 *   en tiempo real desde cualquier dispositivo móvil o PC.
 * =================================================================================
 */

// --- Inclusión de Librerías Estables ---
#include <Arduino.h>
#include <Wire.h>                 // Gestión nativa del bus I2C (optimizada para ESP32-S3)
#include <Adafruit_GFX.h>         // Librería gráfica base de Adafruit
#include <Adafruit_SSD1306.h>     // Controlador específico para pantallas OLED SSD1306
#include <HX711.h>                // Controlador estable para el ADC de 24 bits HX711
#include <Preferences.h>          // Gestión de Memoria No Volátil (NVS) nativa del ESP32-S3
#include <WiFi.h>                 // Stack WiFi nativo del ESP32-S3 (802.11 b/g/n)
#include <WebServer.h>            // Servidor HTTP embebido para API REST y página web

// =================================================================================
// 1. CONFIGURACIÓN DE HARDWARE Y PINES (GPIO MATRIX DE ESP32-S3)
// =================================================================================

// --- Pines I2C para OLED (Configurables mediante la GPIO Matrix del ESP32-S3) ---
#define PIN_SDA             8     // GPIO 8 -> SDA del bus I2C
#define PIN_SCL             9     // GPIO 9 -> SCL del bus I2C

// --- Pines HX711 (Adquisición Analógica de la Celda de Carga) ---
#define PIN_HX711_DOUT      4     // GPIO 4 -> DOUT (Datos Seriales del ADC de 24 bits)
#define PIN_HX711_SCK       5     // GPIO 5 -> PD_SCK (Reloj de Datos / Power-Down)

// --- Pines de Interfaz de Usuario y Sensores ---
#define PIN_BOTON_TARA      12    // GPIO 12 -> Pulsador físico para TARA y Calibración
#define PIN_BATTERY_SENSE   1     // GPIO 1 -> Pin Analógico (ADC1_CH0) para monitorear Li-Po (opcional)

// =================================================================================
// 2. CONSTANTES DE DISEÑO Y PARÁMETROS DSP
// =================================================================================

// --- OLED Display Parameters ---
#define OLED_SCREEN_WIDTH   128   // Ancho de la pantalla OLED en píxeles
#define OLED_SCREEN_HEIGHT  32    // Alto de la pantalla OLED en píxeles
#define OLED_RESET          -1    // Pin de reset compartido (no utilizado)
#define OLED_I2C_ADDRESS    0x3C  // Dirección I2C estándar para pantallas SSD1306 de 0.91"

// --- Parámetros de Filtrado Digital (DSP) ---
#define WINDOW_SIZE         10    // Tamaño de la ventana para el filtro de descarte de outliers
#define TRIM_SIZE           2     // Cantidad de extremos a descartar en cada lado (Trimmed Mean)
                                  // Se descartan los 2 mayores y los 2 menores. Muestras efectivas = 6.

// --- Coeficientes del Filtro Promedio Móvil Exponencial (EMA) Adaptativo ---
#define EMA_ALPHA_SLOW      0.15f // Coeficiente lento para máxima estabilidad y filtrado de ruido de alta frecuencia
#define EMA_ALPHA_FAST      0.85f // Coeficiente rápido para respuesta instantánea ante cambios bruscos de carga
#define THRESHOLD_FAST      5.0f  // Umbral de delta de peso (en gramos) para conmutar a EMA rápido

// --- Parámetros de Detección de Estabilidad ---
#define STABILITY_WINDOW    8     // Ventana de muestras para evaluar estabilidad
#define STABILITY_THRESHOLD 0.15f // Desviación máxima permitida (en gramos) para declarar peso estable
#define STABILITY_TIMEOUT   10000 // Tiempo límite (ms) para esperar estabilidad en calibración

// --- Parámetros de Calibración ---
#define DEFAULT_CALIB_MASS  10.0f // Peso patrón: celular del usuario (178 gramos exactos)
#define PREF_NAMESPACE      "scale_cfg" // Nombre del espacio en la memoria NVS flash

// --- Tiempos y Debounce ---
#define DEBOUNCE_DELAY_MS   50    // Tiempo de debounce de software para el botón físico de tara
#define LONG_PRESS_MS       3000  // Tiempo requerido (ms) para ingresar al modo de calibración
#define SLEEP_TIMEOUT_MS    60000 // Tiempo de inactividad (ms) antes de ingresar a Light Sleep (1 minuto)

// --- Parámetros del Servidor WiFi bajo demanda ---
// Nota de seguridad: El protocolo WPA2 del AP encripta toda la comunicación inalámbrica.
// Para un dispositivo IoT en red local sin acceso a internet, HTTP sobre WPA2-AP ofrece
// un nivel de seguridad equivalente a HTTPS sin la complejidad de certificados auto-firmados.
#define WIFI_LONG_PRESS_MS  6000            // Tiempo (ms) de presión para activar WiFi (6 segundos)
#define WIFI_TIMEOUT_MS     180000          // Tiempo de auto-apagado WiFi por inactividad (3 minutos)
#define WIFI_AP_SSID        "CAMBIAR"   // Nombre SSID de la red WiFi del AP
#define WIFI_AP_PASSWORD    ""  // Contraseña WPA2 (mínimo 8 caracteres requerido)

// =================================================================================
// 3. ESTRUCTURAS DE DATOS Y ESTADOS DEL SISTEMA
// =================================================================================

// --- Máquina de Estados Finitos (FSM) ---
enum ScaleState {
  STATE_BOOT,               // Inicialización y autodiagnóstico del hardware
  STATE_NORMAL,             // Modo de pesaje activo y filtrado en tiempo real
  STATE_CALIB_INIT,         // Inicio de calibración, instrucciones de limpieza de plataforma
  STATE_CALIB_ZERO,         // Medición del offset del cero eléctrico
  STATE_CALIB_WAIT_MASS,    // Esperando la colocación del peso patrón de 178g
  STATE_CALIB_SPAN,         // Adquisición del span analógico y cálculo del factor de escala
  STATE_WIFI_ACTIVE,        // Servidor WiFi/HTTP activo para consulta remota de peso
  STATE_ERROR               // Estado de falla del hardware o inestabilidad persistente
};

// --- Estructura para el Filtrado Digital ---
struct FilterBuffer {
  float readings[WINDOW_SIZE];
  int index;
  float currentFilteredValue;
};

// =================================================================================
// 4. DECLARACIÓN DE INSTANCIAS Y VARIABLES GLOBALES
// =================================================================================

// --- Instancias de Hardware ---
Adafruit_SSD1306 display(OLED_SCREEN_WIDTH, OLED_SCREEN_HEIGHT, &Wire, OLED_RESET);
HX711 loadCell;
Preferences prefs;

// --- Instancia del Servidor WiFi bajo demanda ---
// El servidor se crea pero NO se inicia hasta que el usuario lo active
// explícitamente con una pulsación de 6 segundos. Consumo WiFi OFF = 0 mA extra.
WebServer wifiServer(80);

// --- Instancias de Filtro ---
FilterBuffer filterBuf;

// --- Variables de Estado y Control de Tiempos ---
ScaleState currentState = STATE_BOOT;
float currentWeight = 0.0f;
float lastStableWeight = 0.0f;
bool isSystemCalibrated = false;
bool isWeightStable = false;

// --- Variables de Calibración guardadas en NVS ---
long rawZeroOffset = 0;
float scaleCalibrationFactor = 1.0f;

// --- Pipeline de Datos ADC: Lectura centralizada y compartida entre loop() y FSM ---
// Problema arquitectural original: loop() y la FSM de calibración competían por la misma
// muestra del HX711. loadCell.read() consume el dato, dejando la FSM sin acceso.
// Solución: una única variable global que publica el último dato leído.
long     lastRawValue    = 0;     // Ultima lectura cruda del ADC de 24 bits
bool     newRawAvailable = false; // Bandera: true = dato nuevo listo para consumir

// --- Variables de Control del Servidor WiFi ---
unsigned long wifiStartTime    = 0;     // Momento de activación del WiFi
unsigned long wifiLastActivity = 0;     // Última petición HTTP recibida (para auto-apagado)
bool          wifiIsActive     = false; // Flag de control: true = transceptor WiFi encendido

// --- Timers de Software (No bloqueantes) ---
unsigned long lastActivityTime = 0;
unsigned long buttonPressStartTime = 0;
bool buttonWasPressed = false;
bool isBlinking = false;
unsigned long lastBlinkTime = 0;

// =================================================================================
// 5. PÁGINA WEB PROFESIONAL EMBEBIDA EN MEMORIA FLASH (PROGMEM)
// =================================================================================
// La interfaz web completa se almacena en la memoria Flash del ESP32-S3 (no en RAM).
// Diseño: Glassmorphism oscuro premium con actualización de peso en tiempo real vía
// Fetch API cada 500ms. Compatible con cualquier navegador moderno (Chrome, Safari, Firefox).
// No requiere acceso a internet — todos los recursos son inline (CSS, JS, SVG).

const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Bascula Digital Pro | ESP32-S3</title>
<style>
:root{
  --bg:#0b0f1a;
  --card:rgba(17,24,39,.88);
  --accent:#00d4ff;
  --glow:rgba(0,212,255,.25);
  --ok:#34d399;
  --warn:#fbbf24;
  --err:#f87171;
  --t1:#f1f5f9;
  --t2:#94a3b8;
  --brd:rgba(255,255,255,.07)
}
*{margin:0;padding:0;box-sizing:border-box}
body{
  font-family:'Segoe UI',system-ui,-apple-system,sans-serif;
  background:var(--bg);
  color:var(--t1);
  min-height:100vh;
  min-height:100dvh;
  display:flex;
  align-items:center;
  justify-content:center;
  overflow:hidden
}
body::before{
  content:'';
  position:fixed;
  inset:0;
  background:
    radial-gradient(ellipse at 25% 30%,rgba(0,212,255,.08),transparent 60%),
    radial-gradient(ellipse at 75% 70%,rgba(139,92,246,.06),transparent 55%);
  animation:aurora 25s ease-in-out infinite alternate;
  z-index:0
}
@keyframes aurora{
  0%{opacity:.6;transform:scale(1) rotate(0deg)}
  100%{opacity:1;transform:scale(1.08) rotate(1deg)}
}
.wrap{
  position:relative;
  z-index:1;
  width:92%;
  max-width:420px
}
.hdr{
  text-align:center;
  margin-bottom:22px
}
.hdr svg{
  width:52px;
  height:52px;
  margin-bottom:10px;
  filter:drop-shadow(0 0 12px var(--glow))
}
.hdr h1{
  font-size:1.35rem;
  font-weight:700;
  background:linear-gradient(135deg,var(--accent),#a78bfa);
  -webkit-background-clip:text;
  -webkit-text-fill-color:transparent;
  background-clip:text
}
.hdr small{
  color:var(--t2);
  font-size:.72rem;
  display:block;
  margin-top:4px
}
.card{
  background:var(--card);
  border:1px solid var(--brd);
  border-radius:22px;
  padding:30px 22px 26px;
  backdrop-filter:blur(24px);
  -webkit-backdrop-filter:blur(24px);
  box-shadow:
    0 8px 40px rgba(0,0,0,.5),
    0 0 80px rgba(0,212,255,.04),
    inset 0 1px rgba(255,255,255,.05);
  margin-bottom:14px
}
.wt{
  text-align:center;
  padding:6px 0 20px
}
.wv{
  font-size:4rem;
  font-weight:800;
  letter-spacing:-2px;
  transition:color .4s ease,text-shadow .4s ease;
  font-variant-numeric:tabular-nums;
  line-height:1
}
.wv.ok{
  color:var(--accent);
  text-shadow:0 0 35px var(--glow),0 0 70px rgba(0,212,255,.12)
}
.wv.mv{color:var(--t1);text-shadow:none}
.wu{
  font-size:1.15rem;
  color:var(--t2);
  font-weight:400;
  margin-left:3px;
  vertical-align:baseline
}
.badges{
  display:flex;
  justify-content:center;
  gap:10px;
  flex-wrap:wrap
}
.bg{
  display:inline-flex;
  align-items:center;
  gap:6px;
  padding:6px 14px;
  border-radius:18px;
  font-size:.7rem;
  font-weight:600;
  letter-spacing:.5px;
  text-transform:uppercase;
  transition:all .3s
}
.bg-ok{background:rgba(52,211,153,.1);color:var(--ok);border:1px solid rgba(52,211,153,.22)}
.bg-w{background:rgba(251,191,36,.1);color:var(--warn);border:1px solid rgba(251,191,36,.22)}
.bg-a{background:rgba(0,212,255,.1);color:var(--accent);border:1px solid rgba(0,212,255,.22)}
.bg-e{background:rgba(248,113,113,.1);color:var(--err);border:1px solid rgba(248,113,113,.22)}
.dt{
  width:8px;
  height:8px;
  border-radius:50%;
  flex-shrink:0;
  transition:background .3s
}
.dt-p{animation:pulse 1.4s ease-in-out infinite}
@keyframes pulse{
  0%,100%{opacity:1;transform:scale(1)}
  50%{opacity:.3;transform:scale(.65)}
}
.btn{
  width:100%;
  padding:14px;
  border:1px solid rgba(0,212,255,.25);
  border-radius:16px;
  font-size:.9rem;
  font-weight:700;
  letter-spacing:.8px;
  text-transform:uppercase;
  cursor:pointer;
  background:linear-gradient(135deg,rgba(0,212,255,.12),rgba(139,92,246,.08));
  color:var(--accent);
  transition:all .25s;
  position:relative;
  overflow:hidden;
  -webkit-tap-highlight-color:transparent
}
.btn:hover{
  background:linear-gradient(135deg,rgba(0,212,255,.25),rgba(139,92,246,.16));
  box-shadow:0 4px 28px var(--glow);
  transform:translateY(-1px)
}
.btn:active{
  transform:translateY(0) scale(.98);
  box-shadow:none
}
.btn.ok{
  border-color:var(--ok);
  color:var(--ok);
  background:rgba(52,211,153,.12)
}
.sep{
  height:1px;
  background:linear-gradient(90deg,transparent,var(--brd),transparent);
  margin:18px 0
}
.ft{
  text-align:center;
  margin-top:16px;
  font-size:.68rem;
  color:var(--t2);
  display:flex;
  align-items:center;
  justify-content:center;
  gap:7px
}
.cd{
  width:7px;
  height:7px;
  border-radius:50%;
  background:var(--ok);
  box-shadow:0 0 6px var(--ok);
  animation:pulse 2s ease infinite
}
.cd.off{background:var(--err);box-shadow:0 0 6px var(--err);animation:none}
</style>
</head>
<body>
<div class="wrap">
  <div class="hdr">
    <svg viewBox="0 0 52 52" fill="none">
      <circle cx="26" cy="26" r="24" stroke="#00d4ff" stroke-width="1" opacity=".12" fill="rgba(0,212,255,.03)"/>
      <circle cx="26" cy="26" r="17" stroke="#00d4ff" stroke-width=".6" opacity=".08"/>
      <path d="M14 34 A14 14 0 0 1 38 34" stroke="#00d4ff" stroke-width="2.5" stroke-linecap="round" fill="none"/>
      <path d="M18 32 A10 10 0 0 1 34 32" stroke="#a78bfa" stroke-width="1.5" stroke-linecap="round" fill="none" opacity=".5"/>
      <line x1="26" y1="30" x2="33" y2="20" stroke="#00d4ff" stroke-width="2.2" stroke-linecap="round"/>
      <circle cx="26" cy="30" r="2.8" fill="#00d4ff"/>
      <circle cx="26" cy="30" r="1.2" fill="#0b0f1a"/>
    </svg>
    <h1>Bascula Digital Pro</h1>
    <small>ESP32-S3 &#8226; HX711 ADC 24-bit &#8226; Tiempo Real</small>
  </div>

  <div class="card">
    <div class="wt">
      <span class="wv mv" id="w">0.0</span><span class="wu">g</span>
    </div>
    <div class="sep"></div>
    <div class="badges">
      <span class="bg bg-w" id="bs">
        <span class="dt dt-p" id="ds" style="background:var(--warn)"></span>
        <span id="ts">---</span>
      </span>
      <span class="bg bg-e" id="bc">
        <span class="dt dt-p" id="dc" style="background:var(--err)"></span>
        <span id="tc">---</span>
      </span>
    </div>
  </div>

  <button class="btn" id="bt" onclick="T()">&#9878; Tara Remota</button>

  <div class="ft">
    <span class="cd" id="cdi"></span>
    <span id="ct">Conectando...</span>
  </div>
</div>

<script>
var w=document.getElementById('w'),
    bs=document.getElementById('bs'),
    ds=document.getElementById('ds'),
    ts=document.getElementById('ts'),
    bc=document.getElementById('bc'),
    dc=document.getElementById('dc'),
    tc=document.getElementById('tc'),
    cdi=document.getElementById('cdi'),
    ct=document.getElementById('ct'),
    ec=0;

function F(){
  fetch('/api/peso').then(function(r){return r.json()}).then(function(d){
    w.textContent=d.peso_g.toFixed(1);
    w.className='wv '+(d.estable?'ok':'mv');
    if(d.estable){
      bs.className='bg bg-ok';
      ds.className='dt';
      ds.style.background='var(--ok)';
      ts.textContent='ESTABLE';
    }else{
      bs.className='bg bg-w';
      ds.className='dt dt-p';
      ds.style.background='var(--warn)';
      ts.textContent='MIDIENDO';
    }
    if(d.calibrado){
      bc.className='bg bg-a';
      dc.className='dt';
      dc.style.background='var(--accent)';
      tc.textContent='CALIBRADO';
    }else{
      bc.className='bg bg-e';
      dc.className='dt dt-p';
      dc.style.background='var(--err)';
      tc.textContent='SIN CALIBRAR';
    }
    cdi.className='cd';
    ct.textContent='En linea \u00B7 Tiempo real';
    ec=0;
  }).catch(function(){
    ec++;
    if(ec>3){cdi.className='cd off';ct.textContent='Sin conexion';}
  });
}

function T(){
  var b=document.getElementById('bt');
  fetch('/api/tara',{method:'POST'}).then(function(r){return r.json()}).then(function(d){
    if(d.ok){
      b.textContent='\u2713 Tara Aplicada';
      b.className='btn ok';
      setTimeout(function(){b.textContent='\u2696 Tara Remota';b.className='btn';},1800);
    }
  }).catch(function(){});
}

setInterval(F,500);
F();
</script>
</body>
</html>
)rawliteral";

// =================================================================================
// 5. PROTOTIPOS DE FUNCIONES
// =================================================================================
void initI2C();
void initOLED();
void initHX711();
void initGPIO();
void loadCalibrationFromNVS();
void saveCalibrationToNVS();
void updateDSPFilter(float newRawReading);
float getTrimmedMeanValue();
void checkStability(float newFilteredValue);
void handleStateMachine();
void processButtonInput();
void updateOLEDDisplay();
void enterLightSleep();
float readBatteryPercentage();
void drawHeader(const char* title);
void drawBatteryNoSense();

// --- Prototipos del Servidor WiFi bajo demanda ---
void startWiFiServer();
void stopWiFiServer();
void handleRoot();
void handleGetWeight();
void handleRemoteTara();

// =================================================================================
// 6. SETUP DEL SISTEMA
// =================================================================================
void setup() {
  // Inicialización del canal serial para telemetría y debugging
  Serial.begin(115200);
  delay(500); // Retardo de seguridad para estabilización del LDO interno del ESP32-S3
  Serial.println(F("\n=================================================="));
  Serial.println(F(" INICIALIZANDO BÁSCULA DIGITAL PROFESIONAL ESP32-S3"));
  Serial.println(F("=================================================="));

  // Inicialización modular de periféricos
  initGPIO();
  initI2C();
  initOLED();
  initHX711();

  // Carga de parámetros desde el Almacenamiento No Volátil (NVS)
  loadCalibrationFromNVS();

  // Inicialización de búfer del filtro analógico
  filterBuf.index = 0;
  for (int i = 0; i < WINDOW_SIZE; i++) {
    filterBuf.readings[i] = 0.0f;
  }
  filterBuf.currentFilteredValue = 0.0f;

  // Asegurar que el WiFi esté completamente apagado en el arranque para
  // conservar batería. El transceptor de radio solo se activa bajo demanda.
  WiFi.mode(WIFI_OFF);
  wifiIsActive = false;

  // Esperar a que el sensor esté listo con un timeout robusto de 1500 ms.
  // Esto es sumamente importante porque tras energizarse, el convertidor Delta-Sigma del HX711
  // requiere hasta 400ms para completar su primer ciclo de filtrado analógico y estabilizar
  // su referencia de tensión interna.
  Serial.println(F("[INFO] Esperando estabilidad del ADC HX711 (máx. 1500ms)..."));
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 10);
  display.print(F("CONECTANDO SENSOR..."));
  display.display();

  unsigned long startWait = millis();
  bool sensorReady = false;
  while (millis() - startWait < 1500) {
    if (loadCell.is_ready()) {
      sensorReady = true;
      break;
    }
    delay(20); // Retardo no agresivo para ceder control del bus y evitar disparo del watchdog
  }

  if (sensorReady) {
    Serial.println(F("[INFO] Sensor HX711 detectado y listo. Realizando Auto-Tara en arranque..."));
    display.clearDisplay();
    display.setCursor(0, 10);
    display.print(F("AUTO-TARA..."));
    display.display();
    
    // Auto-tara adquiriendo 16 muestras rápidas
    loadCell.tare(16);
    rawZeroOffset = loadCell.get_offset();
    Serial.printf("[NVS] Nuevo offset de auto-tara: %ld\n", rawZeroOffset);
    currentState = STATE_NORMAL;
  } else {
    Serial.println(F("[ERROR] Sensor HX711 no responde tras 1500ms. Verifique conexiones físicas."));
    currentState = STATE_ERROR;
  }

  lastActivityTime = millis();
}

// =================================================================================
// 7. BUCLE PRINCIPAL (LOGICA NO BLOQUEANTE)
// =================================================================================
void loop() {
  static unsigned long lastSuccessfulReadTime = millis();

  // =========================================================================
  // 1. ADQUISICIÓN CENTRALIZADA DEL ADC HX711
  // Un único punto de lectura. El dato crudo se publica en lastRawValue para
  // que TANTO el pipeline DSP normal COMO la FSM de calibración lo consuman
  // sin competir por el mismo dato del conversor delta-sigma.
  // =========================================================================
  newRawAvailable = false; // Limpiar bandera al inicio de cada ciclo

  if (loadCell.is_ready()) {
    // Lectura cruda del ADC de 24 bits — este es el ÚNICO punto de lectura
    lastRawValue = loadCell.read();
    newRawAvailable = true;
    lastSuccessfulReadTime = millis();

    // En modo NORMAL o WIFI_ACTIVE: convertir a gramos y alimentar el pipeline DSP
    // En modos de CALIBRACIÓN: la FSM consumirá lastRawValue directamente
    if (currentState == STATE_NORMAL || currentState == STATE_WIFI_ACTIVE) {
      // Fórmula física: Peso(g) = (RAW - Offset) / ScaleFactor
      float calculatedGrams = ((float)(lastRawValue - rawZeroOffset)) / scaleCalibrationFactor;
      updateDSPFilter(calculatedGrams);
      currentWeight = filterBuf.currentFilteredValue;
      checkStability(currentWeight);
    }
  } else {
    // Watchdog: pasar a ERROR solo si no llegan datos en 2000ms
    if (currentState == STATE_ERROR) {
      lastSuccessfulReadTime = millis();
    } else if (millis() - lastSuccessfulReadTime > 2000) {
      currentState = STATE_ERROR;
    }
  }

  // 2. Procesamiento de entradas (Botón TARA / Calibración / WiFi)
  processButtonInput();

  // 3. Ejecución de la Máquina de Estados Finitos
  handleStateMachine();

  // 4. Renderizado dinámico de la interfaz OLED
  updateOLEDDisplay();

  // 5. Atención de peticiones HTTP cuando el servidor WiFi está activo
  // handleClient() es no-bloqueante: procesa una petición pendiente por ciclo.
  if (wifiIsActive) {
    wifiServer.handleClient();
  }

  // 6. Monitorización de inactividad para bajo consumo
  // Solo permite Light Sleep en modo NORMAL (no durante WiFi, calibración, o error)
  if (currentState == STATE_NORMAL) {
    // Si el peso cambia significativamente o el botón está presionado, refrescar temporizador
    if (abs(currentWeight - lastStableWeight) > 0.5f || buttonWasPressed) {
      lastActivityTime = millis();
      if (isWeightStable) {
        lastStableWeight = currentWeight;
      }
    }

    // Evaluación del tiempo de inactividad para suspender el ESP32-S3
    if (millis() - lastActivityTime > SLEEP_TIMEOUT_MS) {
      enterLightSleep();
    }
  }

  // Pequeño retardo de sistema para ceder el paso a la FSM y evitar el watchdog timer
  delay(10);
}

// =================================================================================
// 8. IMPLEMENTACIÓN DE FUNCIONES DE INICIALIZACIÓN
// =================================================================================

/**
 * Inicializa el puerto I2C definiendo explícitamente los pines SDA y SCL.
 * Esto es crítico en el ESP32-S3 debido a que cuenta con una GPIO Matrix flexible
 * que permite remapear interfaces de hardware a casi cualquier pin físico, a
 * diferencia de la arquitectura estática de Arduino AVR (ATmega328P).
 */
void initI2C() {
  Serial.printf("[HARDWARE] Configurando I2C en SDA: GPIO %d | SCL: GPIO %d\n", PIN_SDA, PIN_SCL);
  
  // Inicialización explícita pasando los pines físicos deseados
  // Nota técnica: En el ESP32-S3 esto mapea la señal I2C externa a través del multiplexor interno
  bool success = Wire.begin(PIN_SDA, PIN_SCL, 400000); // Frecuencia de reloj a 400 kHz (Fast Mode)
  
  if (!success) {
    Serial.println(F("[FATAL] Fallo al inicializar el bus I2C."));
    while (1);
  }
}

/**
 * Inicializa la pantalla OLED SSD1306 a través del bus I2C personalizado.
 */
void initOLED() {
  Serial.println(F("[HARDWARE] Inicializando pantalla OLED SSD1306 de 0.91\"..."));
  
  // Inicialización del display pasándole el voltaje adecuado y la dirección de memoria
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS)) {
    Serial.println(F("[FATAL] La pantalla OLED SSD1306 no responde. Revise conexiones."));
    currentState = STATE_ERROR;
    return;
  }
  
  // Limpieza inicial de buffer y configuración de texto
  display.clearDisplay();
  display.setTextWrap(false);
  display.display();
}

/**
 * Configura el ADC HX711 y la comunicación síncrona por pulsos.
 */
void initHX711() {
  Serial.println(F("[HARDWARE] Configurando ADC de 24-bits HX711..."));
  
  // Inicialización de la librería pasándole los pines definidos
  loadCell.begin(PIN_HX711_DOUT, PIN_HX711_SCK);
  
  // Configuración de ganancia interna del canal A a 128 (máxima sensibilidad)
  // Nota técnica: Esto ocurre de manera automática tras la primera lectura analógica.
  loadCell.set_gain(128);
}

/**
 * Configura los GPIO del ESP32-S3 incluyendo resistencias internas.
 */
void initGPIO() {
  Serial.println(F("[HARDWARE] Configurando entradas digitales..."));
  
  // Configuración del botón de Tara con resistencia de Pull-Up interna activa.
  // El pulsador físico debe conectar el pin GPIO12 a GND al activarse.
  pinMode(PIN_BOTON_TARA, INPUT_PULLUP);
  
  // Configuración opcional del ADC de sensado de batería
  pinMode(PIN_BATTERY_SENSE, INPUT);
}

// =================================================================================
// 9. PROCESAMIENTO ANALÓGICO Y FILTRADO DIGITAL (DSP)
// =================================================================================

/**
 * Filtro de Procesamiento Digital de Señales (DSP) en dos etapas:
 * 1. Trimmed Mean (Eliminación de Outliers y ruido impulsivo de alta amplitud).
 * 2. EMA Adaptativo (Suavizado de la señal con conmutación dinámica de constante de tiempo).
 */
void updateDSPFilter(float newRawReading) {
  // Almacenar la nueva muestra en el búfer circular
  filterBuf.readings[filterBuf.index] = newRawReading;
  filterBuf.index = (filterBuf.index + 1) % WINDOW_SIZE;

  // Etapa 1: Trimmed Mean (Media Recortada)
  float sorted[WINDOW_SIZE];
  memcpy(sorted, filterBuf.readings, sizeof(filterBuf.readings));

  // Ordenamiento burbuja (Bubble Sort) para estructurar los datos por magnitud
  for (int i = 0; i < WINDOW_SIZE - 1; i++) {
    for (int j = 0; j < WINDOW_SIZE - i - 1; j++) {
      if (sorted[j] > sorted[j + 1]) {
        float temp = sorted[j];
        sorted[j] = sorted[j + 1];
        sorted[j + 1] = temp;
      }
    }
  }

  // Promediar descartando las TRIM_SIZE muestras más bajas y más altas
  float sum = 0;
  int count = 0;
  for (int i = TRIM_SIZE; i < WINDOW_SIZE - TRIM_SIZE; i++) {
    sum += sorted[i];
    count++;
  }
  float trimmedMean = sum / (float)count;

  // Etapa 2: EMA Adaptativo (Exponential Moving Average)
  // Evaluar si existe un cambio brusco de peso para acelerar la respuesta del sistema
  float delta = abs(trimmedMean - filterBuf.currentFilteredValue);
  float currentAlpha = (delta > THRESHOLD_FAST) ? EMA_ALPHA_FAST : EMA_ALPHA_SLOW;

  // Ecuación recurrente en diferencias del filtro paso bajo digital de primer orden:
  // Y[n] = alpha * X[n] + (1 - alpha) * Y[n-1]
  filterBuf.currentFilteredValue = (currentAlpha * trimmedMean) + ((1.0f - currentAlpha) * filterBuf.currentFilteredValue);
}

/**
 * Evalúa la estabilidad mecánica y eléctrica del sistema calculando la desviación
 * máxima en una ventana de tiempo móvil de muestras filtradas.
 */
void checkStability(float newFilteredValue) {
  static float stabilityBuffer[STABILITY_WINDOW];
  static int stabilityIndex = 0;
  static bool bufferFilled = false;

  stabilityBuffer[stabilityIndex] = newFilteredValue;
  stabilityIndex = (stabilityIndex + 1) % STABILITY_WINDOW;
  if (stabilityIndex == 0) bufferFilled = true;

  if (!bufferFilled) {
    isWeightStable = false;
    return;
  }

  // Encontrar el valor máximo y mínimo en la ventana actual
  float maxVal = stabilityBuffer[0];
  float minVal = stabilityBuffer[0];
  for (int i = 1; i < STABILITY_WINDOW; i++) {
    if (stabilityBuffer[i] > maxVal) maxVal = stabilityBuffer[i];
    if (stabilityBuffer[i] < minVal) minVal = stabilityBuffer[i];
  }

  // El peso es estable si la amplitud de fluctuación pico a pico es menor al umbral
  isWeightStable = (maxVal - minVal) <= STABILITY_THRESHOLD;
}

// =================================================================================
// 10. MÁQUINA DE ESTADOS FINITOS (FSM) Y CALIBRACIÓN
// =================================================================================
void handleStateMachine() {
  static unsigned long calibrationStartTime = 0;
  static float rawCalibSum = 0.0f;
  static int calibSampleCount = 0;

  switch (currentState) {
    case STATE_BOOT:
      // Espera de estabilidad básica en arranque
      if (loadCell.is_ready()) {
        currentState = STATE_NORMAL;
      }
      break;

    case STATE_NORMAL:
      // Operación normal de lectura y filtrado.
      break;

    case STATE_CALIB_INIT:
      // Esperando interacción del usuario para calibrar el cero.
      break;

    case STATE_CALIB_ZERO: {
      // -----------------------------------------------------------------------
      // Medición del cero analógico.
      // Consume la lectura centralizada lastRawValue publicada por loop().
      // No llama a loadCell.read() directamente para evitar el conflicto de
      // consumo de datos con el pipeline principal del bucle.
      // -----------------------------------------------------------------------
      if (calibSampleCount == 0) {
        Serial.println(F("[CALIB] Iniciando adquisición de Cero Eléctrico..."));
        rawCalibSum = 0;
        calibrationStartTime = millis();
      }

      // Solo procesar si loop() publicó un dato nuevo en este ciclo
      if (!newRawAvailable) break;

      long rawSample = lastRawValue; // Consumir el dato del pipeline centralizado

      // Ventana de estabilidad en espacio RAW (cuentas ADC)
      static long rawStabilityBuf[8];
      static int  rawStabIdx    = 0;
      static bool rawStabFilled = false;

      rawStabilityBuf[rawStabIdx] = rawSample;
      rawStabIdx = (rawStabIdx + 1) % 8;
      if (rawStabIdx == 0) rawStabFilled = true;

      bool rawStable = false;
      if (rawStabFilled) {
        long rMin = rawStabilityBuf[0], rMax = rawStabilityBuf[0];
        for (int i = 1; i < 8; i++) {
          if (rawStabilityBuf[i] < rMin) rMin = rawStabilityBuf[i];
          if (rawStabilityBuf[i] > rMax) rMax = rawStabilityBuf[i];
        }
        // Umbral: 3000 cuentas ADC ≈ ruido aceptable sin carga en cualquier celda
        rawStable = ((rMax - rMin) < 3000L);
      }

      if (rawStable) {
        rawCalibSum += (float)rawSample;
        calibSampleCount++;
        Serial.printf("[CALIB_ZERO] Muestra %d/32 | Raw: %ld\n", calibSampleCount, rawSample);

        if (calibSampleCount >= 32) {
          rawZeroOffset = (long)(rawCalibSum / 32.0f);
          loadCell.set_offset(rawZeroOffset);
          Serial.printf("[CALIB] Cero establecido: %ld\n", rawZeroOffset);

          calibSampleCount = 0;
          rawCalibSum      = 0;
          rawStabFilled    = false;
          rawStabIdx       = 0;

          currentState    = STATE_CALIB_WAIT_MASS;
          lastActivityTime = millis();
        }
      } else {
        if (millis() - calibrationStartTime > STABILITY_TIMEOUT) {
          Serial.println(F("[ERROR] Timeout estabilidad ZERO — verifique vibraciones."));
          currentState  = STATE_ERROR;
          calibSampleCount = 0;
          rawStabFilled = false;
          rawStabIdx    = 0;
        }
      }
      break;
    }

    case STATE_CALIB_WAIT_MASS:
      // El sistema está esperando a que el usuario coloque la masa patrón
      // y confirme con una pulsación corta del botón TARA.
      break;

    case STATE_CALIB_SPAN: {
      // -----------------------------------------------------------------------
      // Calibración del Factor de Escala (Span analógico).
      // Consume lastRawValue del pipeline centralizado — igual que CALIB_ZERO.
      // -----------------------------------------------------------------------
      if (calibSampleCount == 0) {
        Serial.println(F("[CALIB] Adquiriendo factor de escala (Span)..."));
        rawCalibSum = 0;
        calibrationStartTime = millis();
      }

      if (!newRawAvailable) break;

      long rawSample = lastRawValue;

      static long rawSpanBuf[8];
      static int  rawSpanIdx    = 0;
      static bool rawSpanFilled = false;

      rawSpanBuf[rawSpanIdx] = rawSample;
      rawSpanIdx = (rawSpanIdx + 1) % 8;
      if (rawSpanIdx == 0) rawSpanFilled = true;

      bool spanStable = false;
      if (rawSpanFilled) {
        long rMin = rawSpanBuf[0], rMax = rawSpanBuf[0];
        for (int i = 1; i < 8; i++) {
          if (rawSpanBuf[i] < rMin) rMin = rawSpanBuf[i];
          if (rawSpanBuf[i] > rMax) rMax = rawSpanBuf[i];
        }
        spanStable = ((rMax - rMin) < 3000L);
      }

      if (spanStable) {
        rawCalibSum += (float)rawSample;
        calibSampleCount++;
        Serial.printf("[CALIB_SPAN] Muestra %d/32 | Raw: %ld\n", calibSampleCount, rawSample);

        if (calibSampleCount >= 32) {
          float rawAverage = rawCalibSum / 32.0f;
          float rawDelta   = rawAverage - (float)rawZeroOffset;

          if (abs(rawDelta) > 5000.0f) {
            // Factor = ΔRaw / Masa_patron(g)  →  unidades: cuentas_ADC / gramo
            scaleCalibrationFactor = rawDelta / DEFAULT_CALIB_MASS;
            isSystemCalibrated     = true;
            saveCalibrationToNVS();
            Serial.printf("[CALIB] Factor de Escala: %.4f cuentas/g (masa patron: %.1fg)\n",
                          scaleCalibrationFactor, DEFAULT_CALIB_MASS);

            calibSampleCount = 0;
            rawCalibSum      = 0;
            rawSpanFilled    = false;
            rawSpanIdx       = 0;

            currentState    = STATE_NORMAL;
            lastActivityTime = millis();
          } else {
            Serial.println(F("[ERROR] Masa insuficiente para generar cambio en el ADC."));
            Serial.printf("[DEBUG] rawDelta=%.2f offset=%ld\n", rawDelta, rawZeroOffset);
            currentState     = STATE_ERROR;
            calibSampleCount = 0;
            rawSpanFilled    = false;
            rawSpanIdx       = 0;
          }
        }
      } else {
        if (millis() - calibrationStartTime > STABILITY_TIMEOUT) {
          Serial.println(F("[ERROR] Timeout estabilidad SPAN — estabilice la masa."));
          currentState     = STATE_ERROR;
          calibSampleCount = 0;
          rawSpanFilled    = false;
          rawSpanIdx       = 0;
        }
      }
      break;
    }

    case STATE_WIFI_ACTIVE: {
      // -----------------------------------------------------------------------
      // SERVIDOR WIFI ACTIVO — Temporizador de auto-apagado por inactividad.
      // El peso se sigue leyendo y filtrando normalmente (loop() alimenta el DSP).
      // Si no se recibe ninguna petición HTTP en WIFI_TIMEOUT_MS, el transceptor
      // de radio se apaga automáticamente para conservar la batería Li-Po.
      // -----------------------------------------------------------------------
      if (millis() - wifiLastActivity > WIFI_TIMEOUT_MS) {
        Serial.println(F("[WIFI] Timeout de inactividad alcanzado. Auto-apagando WiFi..."));
        stopWiFiServer();
      }
      break;
    }

    case STATE_ERROR:
      // Reintento automático de conexión con el HX711 tras 5 segundos en error
      static unsigned long errorTime = 0;
      if (errorTime == 0) errorTime = millis();
      if (millis() - errorTime > 5000) {
        errorTime = 0;
        if (loadCell.is_ready()) {
          currentState = STATE_NORMAL;
        }
      }
      break;
  }
}

// =================================================================================
// 11. ENTRADAS FÍSICAS (DEBOUNCE Y DETECCIÓN MULTI-NIVEL)
// =================================================================================
/**
 * Procesamiento de pulsaciones del botón con detección de duración al soltar:
 *   - Pulsación corta  (< 3s): TARA instantánea / Avance en calibración / Apagar WiFi
 *   - Pulsación media  (3-6s): Entrar en modo de calibración semiautomática
 *   - Pulsación larga  (> 6s): Activar/desactivar servidor WiFi bajo demanda
 *
 * Nota de diseño: La acción se ejecuta AL SOLTAR el botón (no durante la pulsación)
 * para evitar conflictos entre el modo calibración (3s) y WiFi (6s). Durante la
 * presión prolongada, la pantalla OLED muestra retroalimentación visual en tiempo
 * real indicando qué acción se ejecutará al soltar.
 */
void processButtonInput() {
  int buttonState = digitalRead(PIN_BOTON_TARA);
  static int lastButtonState = HIGH;
  static unsigned long lastDebounceTime = 0;

  // Filtro de ruido eléctrico (Debounce por Software)
  if (buttonState != lastButtonState) {
    lastDebounceTime = millis();
  }

  if ((millis() - lastDebounceTime) > DEBOUNCE_DELAY_MS) {
    // Si el botón está presionado físicamente (conexión a GND activa)
    if (buttonState == LOW) {
      if (!buttonWasPressed) {
        buttonWasPressed = true;
        buttonPressStartTime = millis();
        Serial.println(F("[INPUT] Boton presionado."));
      }
      // Mientras se mantiene presionado: NO ejecutar acción.
      // La pantalla OLED muestra feedback visual de la duración.
      // La acción se determina al soltar (ver rama else).
    } else {
      // =========================================================================
      // LIBERACIÓN DEL BOTÓN — Determinar acción según duración de la pulsación
      // =========================================================================
      if (buttonWasPressed) {
        buttonWasPressed = false;
        unsigned long pressDuration = millis() - buttonPressStartTime;

        // --- PULSACIÓN LARGA (≥ 6s): Activar/Desactivar Servidor WiFi ---
        if (pressDuration >= WIFI_LONG_PRESS_MS) {
          if (currentState == STATE_NORMAL) {
            // Activar servidor WiFi bajo demanda
            Serial.println(F("[INPUT] Pulsacion 6s detectada. Activando Servidor WiFi..."));
            startWiFiServer();
          } else if (currentState == STATE_WIFI_ACTIVE) {
            // Desactivar WiFi manualmente
            Serial.println(F("[INPUT] Pulsacion 6s en WiFi. Desactivando servidor..."));
            stopWiFiServer();
          }

        // --- PULSACIÓN MEDIA (3-6s): Modo Calibración ---
        } else if (pressDuration >= LONG_PRESS_MS) {
          if (currentState == STATE_NORMAL) {
            currentState = STATE_CALIB_INIT;
            Serial.println(F("[INPUT] Pulsacion 3s detectada. Entrando en Modo Calibracion."));
          }

        // --- PULSACIÓN CORTA (< 3s): TARA / Avance de calibración / Otros ---
        } else {
          if (currentState == STATE_NORMAL) {
            // -----------------------------------------------------------
            // TARA INSTANTÁNEA — Sin lecturas bloqueantes del ADC
            // nuevo_offset = offset + (peso_actual × factor_escala)
            // → siguiente lectura: Peso = (RAW - nuevo_offset) / factor = 0.0g
            // La pantalla actualiza en el siguiente frame (~10ms).
            // -----------------------------------------------------------
            Serial.println(F("[ACCION] TARA instantanea ejecutada."));
            rawZeroOffset += (long)(currentWeight * scaleCalibrationFactor);
            loadCell.set_offset(rawZeroOffset);
            // Reiniciar filtro EMA para evitar transitorio post-tara
            filterBuf.currentFilteredValue = 0.0f;
            for (int i = 0; i < WINDOW_SIZE; i++) filterBuf.readings[i] = 0.0f;
            filterBuf.index = 0;
            currentWeight = 0.0f;
            saveCalibrationToNVS();
            Serial.printf("[TARA] Nuevo offset: %ld\n", rawZeroOffset);

          } else if (currentState == STATE_CALIB_INIT) {
            currentState = STATE_CALIB_ZERO;

          } else if (currentState == STATE_CALIB_WAIT_MASS) {
            currentState = STATE_CALIB_SPAN;

          } else if (currentState == STATE_ERROR) {
            currentState = STATE_BOOT;

          } else if (currentState == STATE_WIFI_ACTIVE) {
            // Pulsación corta durante WiFi: apagar y volver a normal
            Serial.println(F("[INPUT] Pulsacion corta en WiFi. Desactivando..."));
            stopWiFiServer();
          }
        }

        // Refrescar temporizador de actividad con cualquier interacción
        lastActivityTime = millis();
      }
    }
  }
  lastButtonState = buttonState;
}

// =================================================================================
// 12. GESTIÓN DE PANTALLA OLED Y DISEÑO PREMIUM
// =================================================================================
/**
 * Dibuja el ícono de batería "sin monitoreo" (cuerpo + terminal + X diagonal).
 * Posición fija en la esquina superior derecha de la pantalla OLED 128x32.
 * Se usa cuando no existe hardware de sensado de voltaje de batería conectado.
 *
 * Layout del ícono (12x7 píxeles):
 *   ┌──────────┐▐  ← terminal (2x3 px)
 *   │    X     │   ← cuerpo con cruz (10x7 px)
 *   └──────────┘
 */
void drawBatteryNoSense() {
  // Posición: esquina superior derecha, coordenadas (114, 0)
  const int BX = 114; // x inicio del cuerpo
  const int BY = 1;   // y inicio

  // Cuerpo de la batería (rectángulo exterior de 12×7 px)
  display.drawRect(BX, BY, 12, 7, SSD1306_WHITE);

  // Terminal positivo (polete), 2px de ancho × 3px de alto, centrado a la derecha
  display.fillRect(BX + 12, BY + 2, 2, 3, SSD1306_WHITE);

  // Cruz diagonal (sin sensor): dos líneas cruzadas dentro del cuerpo
  // Línea \  de esquina superior-izquierda a inferior-derecha
  display.drawLine(BX + 2, BY + 1, BX + 9, BY + 5, SSD1306_WHITE);
  // Línea /  de esquina inferior-izquierda a superior-derecha
  display.drawLine(BX + 2, BY + 5, BX + 9, BY + 1, SSD1306_WHITE);
}

void updateOLEDDisplay() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Temporizador de parpadeo para textos intermitentes
  if (millis() - lastBlinkTime > 400) {
    isBlinking = !isBlinking;
    lastBlinkTime = millis();
  }

  // =========================================================================
  // RETROALIMENTACIÓN VISUAL DE PRESIÓN PROLONGADA DEL BOTÓN
  // Cuando el usuario mantiene presionado el botón en modo NORMAL o WIFI,
  // se superpone un indicador en la parte inferior de la pantalla mostrando
  // qué acción se ejecutará al soltar según la duración actual.
  // =========================================================================
  bool showHoldOverlay = false;
  unsigned long holdDuration = 0;
  if (buttonWasPressed && (currentState == STATE_NORMAL || currentState == STATE_WIFI_ACTIVE)) {
    holdDuration = millis() - buttonPressStartTime;
    showHoldOverlay = (holdDuration >= 1000); // Mostrar después de 1 segundo
  }

  switch (currentState) {
    case STATE_BOOT:
      drawHeader("SISTEMA BOOT");
      display.setCursor(10, 16);
      display.print("AUTODIAGNOSTICO...");
      break;

    case STATE_NORMAL: {
      // -----------------------------------------------------------------------
      // FILA SUPERIOR (y=0, altura 8px): CAL | [●] estabilidad | ícono batería
      // Layout:  [0..26]  [28..63]             [114..127]
      //           CAL/      ● STABLE             Bat-X
      //           NO CAL
      // -----------------------------------------------------------------------
      display.setTextSize(1);

      // Indicador de calibración — izquierda
      display.setCursor(0, 0);
      display.print(isSystemCalibrated ? "CAL" : "NOCAL");

      // Indicador de estabilidad — centro-izquierda
      // Punto relleno (●) cuando estable, círculo vacío (○) cuando inestable
      // Posición fija: x=37 para no superponerse con el ícono de batería
      if (isWeightStable) {
        display.fillCircle(37, 3, 3, SSD1306_WHITE);   // círculo sólido = STABLE
        display.setCursor(43, 0);
        display.print("ESTABLE");
      } else {
        display.drawCircle(37, 3, 3, SSD1306_WHITE);   // círculo vacío = inestable
        display.setCursor(43, 0);
        display.print("       "); // Espacio limpio, sin texto
      }

      // Ícono de batería sin sensado — extremo derecho
      drawBatteryNoSense();

      // -----------------------------------------------------------------------
      // FILA INFERIOR (y=12..31): Peso en formato grande (textSize 2 = 16px alto)
      // -----------------------------------------------------------------------
      if (showHoldOverlay) {
        // --- Overlay de retroalimentación visual de botón presionado ---
        display.setTextSize(1);
        display.setCursor(0, 14);
        if (holdDuration >= WIFI_LONG_PRESS_MS) {
          display.print("SOLTAR > WIFI");
          // Barra de progreso completa (llena)
          display.fillRect(0, 26, 128, 5, SSD1306_WHITE);
        } else if (holdDuration >= LONG_PRESS_MS) {
          display.print("SOLTAR > CALIBRAR");
          // Barra de progreso: muestra avance hacia 6s
          int progress = map(holdDuration, LONG_PRESS_MS, WIFI_LONG_PRESS_MS, 0, 128);
          progress = constrain(progress, 0, 128);
          display.drawRect(0, 26, 128, 5, SSD1306_WHITE);
          display.fillRect(1, 27, progress, 3, SSD1306_WHITE);
        } else {
          display.print("MANTENGA...");
          // Barra de progreso: avance hacia 3s
          int progress = map(holdDuration, 0, LONG_PRESS_MS, 0, 128);
          progress = constrain(progress, 0, 128);
          display.drawRect(0, 26, 128, 5, SSD1306_WHITE);
          display.fillRect(1, 27, progress, 3, SSD1306_WHITE);
        }
      } else {
        // --- Peso normal ---
        display.setTextSize(2);
        display.setCursor(0, 14);
        if (abs(currentWeight) < 0.05f) {
          display.print("   0.0 g");
        } else {
          display.printf("%6.1f g", currentWeight);
        }
      }
      break;
    }

    case STATE_WIFI_ACTIVE: {
      // -----------------------------------------------------------------------
      // PANTALLA DE SERVIDOR WIFI ACTIVO
      // Fila 0: "WIFI ON" + cuenta regresiva del auto-apagado
      // Fila 1: Línea horizontal separadora
      // Fila 2: SSID de la red WiFi
      // Fila 3: Dirección IP para conectarse desde el navegador
      // -----------------------------------------------------------------------
      display.setTextSize(1);
      display.setCursor(0, 0);
      display.print("WIFI ON");

      // Cuenta regresiva del auto-apagado (esquina superior derecha)
      unsigned long elapsed = millis() - wifiLastActivity;
      unsigned long remaining = 0;
      if (elapsed < WIFI_TIMEOUT_MS) {
        remaining = WIFI_TIMEOUT_MS - elapsed;
      }
      int mins = remaining / 60000;
      int secs = (remaining % 60000) / 1000;
      char timeStr[8];
      snprintf(timeStr, sizeof(timeStr), "%d:%02d", mins, secs);
      // Alinear a la derecha: calcular posición x
      int timeWidth = strlen(timeStr) * 6; // 6px por caracter en textSize 1
      display.setCursor(128 - timeWidth, 0);
      display.print(timeStr);

      // Línea separadora decorativa
      display.drawFastHLine(0, 9, 128, SSD1306_WHITE);

      // SSID de la red
      display.setCursor(0, 12);
      display.print(WIFI_AP_SSID);

      // Dirección IP del servidor
      display.setCursor(0, 23);
      if (showHoldOverlay && holdDuration >= WIFI_LONG_PRESS_MS) {
        // Si el usuario mantiene presionado 6s en WiFi, mostrar "SOLTAR > APAGAR"
        if (isBlinking) display.print("SOLTAR > APAGAR");
      } else {
        display.print(WiFi.softAPIP().toString().c_str());
      }

      // Indicador visual de peso en miniatura (esquina inferior derecha)
      char miniWeight[10];
      snprintf(miniWeight, sizeof(miniWeight), "%.1fg", currentWeight);
      int mwWidth = strlen(miniWeight) * 6;
      display.setCursor(128 - mwWidth, 23);
      display.print(miniWeight);
      break;
    }

    case STATE_CALIB_INIT:
      drawHeader("CALIB: CERO");
      display.setTextSize(1);
      display.setCursor(0, 14);
      display.print("1. Limpie plataforma");
      display.setCursor(0, 24);
      if (isBlinking) {
        display.print("> PULSE TARA p/INICIAR");
      }
      break;

    case STATE_CALIB_ZERO:
      drawHeader("CALIBRANDO");
      display.setTextSize(1);
      display.setCursor(0, 14);
      display.print("Midiendo Cero...");
      // Barra de progreso animada
      display.drawRect(0, 24, 128, 7, SSD1306_WHITE);
      display.fillRect(2, 26, (int)((millis() % 3200) / 25), 3, SSD1306_WHITE);
      break;

    case STATE_CALIB_WAIT_MASS:
      drawHeader("CALIB: SPAN");
      display.setTextSize(1);
      display.setCursor(0, 14);
      display.print("2. Coloque 178g");
      display.setCursor(0, 24);
      if (isBlinking) {
        display.print("> PULSE TARA p/MEDIR");
      }
      break;

    case STATE_CALIB_SPAN:
      drawHeader("CALIBRANDO");
      display.setTextSize(1);
      display.setCursor(0, 14);
      display.print("Midiendo Masa...");
      display.drawRect(0, 24, 128, 7, SSD1306_WHITE);
      display.fillRect(2, 26, (int)((millis() % 3200) / 25), 3, SSD1306_WHITE);
      break;

    case STATE_ERROR:
      display.setTextSize(1);
      display.setCursor(0, 0);
      display.print("!! FALLA HARDWARE !!");
      // Ícono de batería tachada también en pantalla de error
      drawBatteryNoSense();
      display.setCursor(0, 12);
      if (isBlinking) {
        display.print("Revise HX711/celda");
      }
      display.setCursor(0, 24);
      display.print("Reconectando...");
      break;
  }

  // Volcar búfer RAM al panel OLED físico
  display.display();
}

/**
 * Dibuja un encabezado estético consistente para las interfaces secundarias.
 */
void drawHeader(const char* title) {
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(title);
  display.drawFastHLine(0, 9, 128, SSD1306_WHITE);
}

// =================================================================================
// 13. SISTEMA DE ALMACENAMIENTO NO VOLÁTIL (NVS FLASH PREFERENCES)
// =================================================================================

/**
 * Carga de parámetros desde el subsistema Preferences (Flash no volátil).
 */
void loadCalibrationFromNVS() {
  Serial.println(F("[NVS] Cargando parametros de calibracion..."));
  
  // Abrir espacio de nombres en modo lectura
  prefs.begin(PREF_NAMESPACE, true);
  
  // Carga con valores de respaldo (fallback) por defecto
  rawZeroOffset = prefs.getLong("offset", 0);
  scaleCalibrationFactor = prefs.getFloat("scale", 1.0f);
  isSystemCalibrated = prefs.getBool("calib_flag", false);
  
  prefs.end();
  
  Serial.printf("[NVS] Calibracion Cargada. Offset: %ld | Scale Factor: %.4f | Estado: %s\n", 
                rawZeroOffset, scaleCalibrationFactor, isSystemCalibrated ? "SI" : "NO");
  
  // Aplicar parámetros recuperados directamente al driver HX711
  loadCell.set_offset(rawZeroOffset);
  loadCell.set_scale(scaleCalibrationFactor);
}

/**
 * Salva los coeficientes calculados de calibración física en la memoria flash.
 */
void saveCalibrationToNVS() {
  Serial.println(F("[NVS] Guardando parametros en flash no volatil..."));
  
  // Abrir espacio de nombres en modo escritura
  prefs.begin(PREF_NAMESPACE, false);
  
  prefs.putLong("offset", rawZeroOffset);
  prefs.putFloat("scale", scaleCalibrationFactor);
  prefs.putBool("calib_flag", isSystemCalibrated);
  
  prefs.end();
  Serial.println(F("[NVS] Guardado exitoso de parámetros de instrumentación."));
}

// =================================================================================
// 14. ESTRATEGIAS DE BAJO CONSUMO (LOW POWER MANAGER)
// =================================================================================

/**
 * Pone el microcontrolador y sus periféricos en modo de bajo consumo (Light Sleep).
 * Se despierta instantáneamente cuando se detecta un flanco descendente (pulsación)
 * en el botón de Tara.
 *
 * Precaución: Si el servidor WiFi está activo, se desconecta automáticamente antes
 * de entrar en suspensión para evitar corrupción del stack TCP/IP.
 */
void enterLightSleep() {
  Serial.println(F("[POWER] Entrando en modo de bajo consumo (Light Sleep)..."));

  // 0. Si el WiFi está activo, desactivarlo antes de dormir
  if (wifiIsActive) {
    Serial.println(F("[POWER] Apagando WiFi antes de suspender..."));
    stopWiFiServer();
  }
  
  // 1. Apagar pantalla OLED para conservar batería
  // Comando SSD1306_DISPLAYOFF apaga internamente la bomba de carga y la matriz activa
  display.ssd1306_command(SSD1306_DISPLAYOFF);
  
  // 2. Apagar sensor ADC HX711
  // Al mantener la línea PD_SCK en nivel alto por más de 60us, el sensor corta la corriente de 
  // excitación de la celda de carga de 4 hilos entrando en standby (<1 uA)
  digitalWrite(PIN_HX711_SCK, HIGH);
  delayMicroseconds(80);

  // 3. Configurar la fuente de despertar (Wakeup Source)
  // Despertar a través del botón de Tara (GPIO12) cuando se detecte lógica baja (0)
  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_BOTON_TARA, 0);

  // 4. Detener reloj y suspender núcleos del ESP32-S3
  // El consumo total de la placa desciende de ~120mA a ~1.2mA reteniendo el estado de la RAM
  esp_light_sleep_start();

  // --- EL SISTEMA QUEDA EN SUSPENSO AQUÍ ---
  // --- EL PROCESADOR SE REANUDA EXACTAMENTE EN ESTE PUNTO AL PRESIONAR EL BOTÓN ---

  // 5. Procedimiento de re-despertar (Wake-up Sequence)
  Serial.println(F("[POWER] Sistema despierto. Energizando perifericos..."));

  // Encender y re-inicializar el sensor analógico HX711
  // Llevar SCK a bajo reactiva los circuitos de amplificación interna y conversión delta-sigma
  digitalWrite(PIN_HX711_SCK, LOW);
  delay(10); // Retardo de estabilización eléctrica del sensor

  // Re-encender pantalla OLED SSD1306
  display.ssd1306_command(SSD1306_DISPLAYON);
  
  // Actualizar timers
  lastActivityTime = millis();
  buttonWasPressed = false; // Prevenir falsos disparos de tara inmediata
}

// =================================================================================
// 15. ALGORITMO DE LECTURA DE BATERÍA POR ADQUISICIÓN ANALÓGICA
// =================================================================================

/**
 * Lee el voltaje analógico del divisor resistivo conectado al GPIO 1.
 * Si no está conectado físicamente, entrega un nivel simulado basado en el
 * tiempo de funcionamiento para evitar errores visuales en la interfaz.
 */
float readBatteryPercentage() {
  // Configuración de divisor de voltaje externo profesional (ej: R1=100k, R2=100k)
  // Conexión: V_bateria --- R1 --- GPIO1 --- R2 --- GND
  // Este divisor reduce el voltaje de LiPo (máx. 4.2V) a 2.1V (rango seguro de entrada del ADC)
  
  int rawADC = analogReadMilliVolts(PIN_BATTERY_SENSE); // Lee el valor real en mV directamente con calibración de fábrica
  
  // Si el valor analógico detectado está en el rango esperado para hardware conectado
  if (rawADC > 500) { 
    // Multiplicar por 2 debido al factor divisor resistivo 1:1 (R1 = R2)
    float vBatt = (float)rawADC * 2.0f / 1000.0f; // Conversión a voltajes (V)
    
    // Mapeo lineal del rango de descarga normal de Li-Po (3.2V vacío - 4.2V cargado al 100%)
    float pct = ((vBatt - 3.2f) / (4.2f - 3.2f)) * 100.0f;
    return constrain(pct, 0.0f, 100.0f);
  }
  
  // --- Simulación elegante en ausencia de hardware de sensado conectado ---
  // Reduce 1% de batería por cada 5 minutos de funcionamiento activo continuo.
  unsigned long activeMinutes = millis() / 60000;
  float simulatedPct = 100.0f - ((float)activeMinutes / 5.0f);
  return constrain(simulatedPct, 15.0f, 100.0f);
}

// =================================================================================
// 16. SERVIDOR WiFi BAJO DEMANDA (ON-DEMAND HTTP SERVER)
// =================================================================================
// Arquitectura de red: El ESP32-S3 opera como Access Point (AP) WiFi independiente.
// Crea su propia red local inalámbrica WPA2 a la que cualquier dispositivo puede
// conectarse sin necesidad de un enrutador externo o acceso a internet.
//
// Consumo de energía:
//   - WiFi OFF (modo normal):  ~0 mA extra (transceptor de radio completamente apagado)
//   - WiFi ON  (AP activo):   ~120-170 mA extra (amplificador de potencia RF activo)
//   - Auto-apagado:            3 minutos sin actividad → WiFi.mode(WIFI_OFF)
//
// Seguridad:
//   El protocolo WPA2-PSK del AP encripta toda la comunicación inalámbrica con
//   cifrado AES-CCMP. Para un dispositivo IoT en red local sin acceso a internet,
//   HTTP sobre WPA2 proporciona seguridad equivalente a HTTPS sin la complejidad
//   de gestionar certificados SSL/TLS auto-firmados en un microcontrolador.
//
// Endpoints REST API:
//   GET  /          → Página web profesional con dashboard en tiempo real
//   GET  /api/peso  → JSON: {"peso_g": 182.3, "estable": true, "calibrado": true}
//   POST /api/tara  → Ejecuta TARA remota, retorna JSON: {"ok": true}
// =================================================================================

/**
 * Activa el transceptor de radio WiFi del ESP32-S3, configura el Access Point
 * seguro WPA2, y levanta el servidor HTTP con todos los endpoints REST.
 * Esta función es llamada ÚNICAMENTE cuando el usuario presiona el botón
 * durante 6 segundos, garantizando consumo cero de radio en uso normal.
 */
void startWiFiServer() {
  if (wifiIsActive) {
    Serial.println(F("[WIFI] El servidor ya está activo. Ignorando solicitud duplicada."));
    return;
  }

  Serial.println(F("[WIFI] ============================================"));
  Serial.println(F("[WIFI] Encendiendo transceptor de radio WiFi..."));
  Serial.println(F("[WIFI] ============================================"));

  // 1. Configurar modo Access Point (red WiFi propia, sin router externo)
  WiFi.mode(WIFI_AP);
  
  // 2. Levantar el AP con SSID y contraseña WPA2
  // Canal 1, sin ocultar SSID, máximo 4 clientes simultáneos
  WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, 1, 0, 4);

  // Breve retardo para estabilización del stack TCP/IP y DHCP server interno
  delay(200);

  Serial.printf("[WIFI] AP activo. SSID: %s\n", WIFI_AP_SSID);
  Serial.printf("[WIFI] IP del servidor: %s\n", WiFi.softAPIP().toString().c_str());
  Serial.printf("[WIFI] Contraseña WPA2: %s\n", WIFI_AP_PASSWORD);

  // 3. Registrar endpoints del servidor HTTP
  wifiServer.on("/",          HTTP_GET,  handleRoot);        // Página web principal
  wifiServer.on("/api/peso",  HTTP_GET,  handleGetWeight);   // API JSON de peso
  wifiServer.on("/api/tara",  HTTP_POST, handleRemoteTara);  // TARA remota vía POST

  // 4. Iniciar el servidor HTTP en el puerto 80
  wifiServer.begin();

  // 5. Actualizar estado global
  wifiIsActive     = true;
  wifiStartTime    = millis();
  wifiLastActivity = millis();
  currentState     = STATE_WIFI_ACTIVE;
  lastActivityTime = millis(); // Prevenir que el temporizador de sleep se dispare

  Serial.println(F("[WIFI] Servidor HTTP iniciado en puerto 80. Esperando conexiones..."));
  Serial.printf("[WIFI] Auto-apagado en %d minutos de inactividad.\n", WIFI_TIMEOUT_MS / 60000);
}

/**
 * Apaga completamente el servidor HTTP y el transceptor de radio WiFi.
 * Libera los recursos de red y retorna al modo de pesaje normal de bajo consumo.
 * El consumo eléctrico del módulo WiFi baja de ~170mA a 0mA.
 */
void stopWiFiServer() {
  if (!wifiIsActive) return;

  Serial.println(F("[WIFI] Deteniendo servidor HTTP..."));

  // 1. Detener el servidor HTTP y liberar sockets
  wifiServer.stop();

  // 2. Desconectar todos los clientes WiFi conectados al AP
  WiFi.softAPdisconnect(true);

  // 3. Apagar completamente el hardware del transceptor de radio
  // WiFi.mode(WIFI_OFF) desenergiza el amplificador de potencia RF,
  // el sintetizador de frecuencia, y el procesador de banda base WiFi.
  WiFi.mode(WIFI_OFF);

  // 4. Actualizar estado global
  wifiIsActive = false;
  currentState = STATE_NORMAL;
  lastActivityTime = millis(); // Resetear temporizador de inactividad

  Serial.println(F("[WIFI] Radio WiFi apagada. Retornando a modo ultra-bajo consumo."));
}

/**
 * Handler HTTP: Sirve la página web principal desde PROGMEM.
 * La página completa se transmite en una sola respuesta HTTP con
 * Content-Type text/html. Todo el CSS, JS y SVG están inline para
 * funcionar sin acceso a internet.
 */
void handleRoot() {
  Serial.println(F("[HTTP] GET / -> Sirviendo pagina web principal"));
  wifiLastActivity = millis(); // Refrescar temporizador de auto-apagado
  wifiServer.send(200, "text/html", HTML_PAGE);
}

/**
 * Handler HTTP: Endpoint REST que retorna los datos de peso en formato JSON.
 * Llamado por el JavaScript de la página web cada 500ms para actualización
 * en tiempo real sin recargar la página (Fetch API polling).
 *
 * Respuesta JSON:
 *   {
 *     "peso_g": 182.3,    // Peso actual filtrado en gramos
 *     "estable": true,     // true si el peso está estabilizado
 *     "calibrado": true    // true si la báscula ha sido calibrada
 *   }
 *
 * Headers CORS incluidos para permitir peticiones desde cualquier origen
 * (necesario si se accede desde una app móvil o frontend externo).
 */
void handleGetWeight() {
  wifiLastActivity = millis(); // Refrescar temporizador de auto-apagado

  // Construcción del JSON de respuesta con snprintf (seguro contra buffer overflow)
  char jsonBuf[128];
  snprintf(jsonBuf, sizeof(jsonBuf),
           "{\"peso_g\":%.2f,\"estable\":%s,\"calibrado\":%s}",
           currentWeight,
           isWeightStable ? "true" : "false",
           isSystemCalibrated ? "true" : "false");

  // Enviar respuesta con headers CORS permisivos
  wifiServer.sendHeader("Access-Control-Allow-Origin", "*");
  wifiServer.send(200, "application/json", jsonBuf);
}

/**
 * Handler HTTP: Ejecuta una TARA remota desde la interfaz web.
 * Aplica la misma lógica algebraica que el botón físico: ajusta el offset
 * del ADC para que la lectura actual sea 0.0g y reinicia los filtros DSP.
 *
 * Método: POST (semántica RESTful — operación que modifica estado)
 * Respuesta JSON: {"ok": true}
 */
void handleRemoteTara() {
  Serial.println(F("[HTTP] POST /api/tara -> Ejecutando TARA remota"));
  wifiLastActivity = millis(); // Refrescar temporizador de auto-apagado

  // Misma lógica algebraica que la TARA del botón físico:
  // nuevo_offset = offset_actual + (peso_actual × factor_escala)
  rawZeroOffset += (long)(currentWeight * scaleCalibrationFactor);
  loadCell.set_offset(rawZeroOffset);

  // Reiniciar pipeline DSP (filtro EMA + buffer circular)
  filterBuf.currentFilteredValue = 0.0f;
  for (int i = 0; i < WINDOW_SIZE; i++) filterBuf.readings[i] = 0.0f;
  filterBuf.index = 0;
  currentWeight = 0.0f;

  // Guardar nuevo offset en memoria no volátil
  saveCalibrationToNVS();
  Serial.printf("[TARA-WEB] Nuevo offset: %ld\n", rawZeroOffset);

  // Respuesta JSON confirmando la operación
  wifiServer.sendHeader("Access-Control-Allow-Origin", "*");
  wifiServer.send(200, "application/json", "{\"ok\":true}");
}
