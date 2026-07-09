/*
 * =================================================================
 * GUANTE TRADUCTOR 
 * - Calibración en flash (NVS): Calibras UNA SOLA VEZ.
 * - Fusión de Sensores: 5 Flexores + Inclinación de Muñeca (MPU6050).
 * - Algoritmo Z-Score optimizado contra el "Efecto Agujero Negro".
 * - Permite deletrear palabras complejas sin errores.
 * =================================================================
 */

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>

const char* ssid     = "Guante_Señas";
const char* password = "123456789_v";
WebServer   server(80);
Preferences prefs;

const int MPU_addr   = 0x68;

const int pinPulgar  = 34;
const int pinIndice  = 36;
const int pinMedio   = 35;
const int pinAnular  = 33;
const int pinMenique = 39;

// ══════════════════════════════════════════════════════════
//  MODELO MATEMÁTICO DE CARACTERÍSTICAS (5 Flex + 3 Accel = 8)
// ══════════════════════════════════════════════════════════
const int MAX_LETRAS   = 30;
const int NUM_MUESTRAS = 40; 
const int CARACTERISTICAS = 8; // 0-4: Flexores | 5-7: Acelerómetro X,Y,Z

struct ModeloLetra {
  char  letra[4];
  float media[CARACTERISTICAS];
  float sigma[CARACTERISTICAS];
  bool  activo;
};

ModeloLetra modelo[MAX_LETRAS];
int totalLetras = 0;

// ── UMBRALES DE DETECCIÓN MULTI-SENSOR ─────────────────────
const float MARGEN_MINIMO  = 0.05f;   // Umbral anti-confusión optimizado para 8 ejes
const float UMBRAL_RECHAZO = 6.0f;    // Tolerancia dinámica del Z-Score total

// ══════════════════════════════════════════════════════════
//  MODOS DEL SISTEMA
// ══════════════════════════════════════════════════════════
enum Modo { CALIBRACION, DETECCION };
Modo modoActual = CALIBRACION;

String textoCompleto         = "";
String ultimaLetraDetectada  = "Ninguna";
String letraActual           = "Ninguna";
unsigned long tiempoUltimoCambio = 0;

int   bufferMuestras[NUM_MUESTRAS][CARACTERISTICAS];
int   muestrasTomadas    = 0;
bool  calibrandoAhora    = false;
char  letraEnCalibracion[4] = "";
String mensajeProgreso   = "Selecciona una letra para comenzar";
unsigned long tiempoInicioCalib = 0;

// ══════════════════════════════════════════════════════════
//  FLASH: PERSISTENCIA EN MEMORIA NVS
// ══════════════════════════════════════════════════════════
void guardarEnFlash() {
  prefs.begin("guante", false);
  prefs.putInt("total", totalLetras);
  for (int i = 0; i < totalLetras; i++) {
    String base = "m" + String(i);
    prefs.putString((base + "l").c_str(), modelo[i].letra);
    prefs.putBool((base + "a").c_str(), modelo[i].activo);
    for (int s = 0; s < CARACTERISTICAS; s++) {
      prefs.putFloat((base + "me" + s).c_str(), modelo[i].media[s]);
      prefs.putFloat((base + "si" + s).c_str(), modelo[i].sigma[s]);
    }
  }
  prefs.end();
  Serial.println("✅ Calibración completa guardada en Flash (8 Ejes).");
}

bool cargarDeFlash() {
  prefs.begin("guante", true);
  int total = prefs.getInt("total", 0);
  if (total == 0) { prefs.end(); return false; }
  totalLetras = total;
  for (int i = 0; i < totalLetras; i++) {
    String base = "m" + String(i);
    String l = prefs.getString((base + "l").c_str(), "");
    strncpy(modelo[i].letra, l.c_str(), 3);
    modelo[i].activo = prefs.getBool((base + "a").c_str(), false);
    for (int s = 0; s < CARACTERISTICAS; s++) {
      modelo[i].media[s] = prefs.getFloat((base + "me" + s).c_str(), 0);
      modelo[i].sigma[s] = prefs.getFloat((base + "si" + s).c_str(), (s < 5 ? 80.0f : 400.0f));
    }
  }
  prefs.end();
  Serial.printf("✅ Memoria Flash cargada con éxito: %d letras configuradas.\n", totalLetras);
  return true;
}

void borrarFlash() {
  prefs.begin("guante", false);
  prefs.clear();
  prefs.end();
  Serial.println("🗑 Memoria NVS Limpia.");
}

// ══════════════════════════════════════════════════════════
//  FUSIÓN DE LEER SENSORES (5 ANALÓGICOS + 3 I2C DEL MPU6050)
// ══════════════════════════════════════════════════════════
void leerSensores(int* vals) {
  long suma[CARACTERISTICAS] = {0,0,0,0,0,0,0,0};
  
  for (int i = 0; i < 5; i++) {
    // Lectura de Flexores (0 a 4)
    suma[0] += analogRead(pinPulgar);
    suma[1] += analogRead(pinIndice);
    suma[2] += analogRead(pinMedio);
    suma[3] += analogRead(pinAnular);
    suma[4] += analogRead(pinMenique);
    
    // Lectura del Acelerómetro del MPU6050 (Ejes X, Y, Z de orientación)
    Wire.beginTransmission(MPU_addr);
    Wire.write(0x3B); 
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_addr, 6, true);
    
    int16_t acX = Wire.read() << 8 | Wire.read();
    int16_t acY = Wire.read() << 8 | Wire.read();
    int16_t acZ = Wire.read() << 8 | Wire.read();
    
    suma[5] += acX;
    suma[6] += acY;
    suma[7] += acZ;
    
    delay(4);
  }
  
  // Guardar promedios para filtrar el ruido eléctrico
  for (int i = 0; i < CARACTERISTICAS; i++) {
    vals[i] = suma[i] / 5;
  }
}

// ══════════════════════════════════════════════════════════
//  CALCULAR MODELO CON CONTROL DE VARIANZA DIFERENCIADO
// ══════════════════════════════════════════════════════════
void calcularModelo(int idx) {
  ModeloLetra& m = modelo[idx];
  
  // Calcular Medias
  for (int s = 0; s < CARACTERISTICAS; s++) {
    float suma = 0;
    for (int n = 0; n < NUM_MUESTRAS; n++) suma += bufferMuestras[n][s];
    m.media[s] = suma / NUM_MUESTRAS;
  }
  
  // Calcular Desviaciones Estándar (Sigma) con acotación anti-bloqueos
  for (int s = 0; s < CARACTERISTICAS; s++) {
    float sumaCuad = 0;
    for (int n = 0; n < NUM_MUESTRAS; n++) {
      float diff = bufferMuestras[n][s] - m.media[s];
      sumaCuad += diff * diff;
    }
    float sigmaCalculado = sqrt(sumaCuad / NUM_MUESTRAS);
    
    // Acotación inteligente según la escala natural de cada sensor
    if (s < 5) {
      m.sigma[s] = constrain(sigmaCalculado, 40.0f, 120.0f);  // Flexores (Rango 0-4095)
    } else {
      m.sigma[s] = constrain(sigmaCalculado, 250.0f, 850.0f); // MPU6050 (Rango -16384 a 16384)
    }
  }
  m.activo = true;
}

// ══════════════════════════════════════════════════════════
//  DETECCIÓN MULTIDIMENSIONAL
// ══════════════════════════════════════════════════════════
String detectarLetra(int* vals) {
  if (totalLetras == 0) return "Sin calibrar";

  float mejor = 999999, segundo = 999999;
  String mejorLetra = "Ninguna";

  for (int i = 0; i < totalLetras; i++) {
    if (!modelo[i].activo) continue;
    
    float puntaje = 0;
    for (int s = 0; s < CARACTERISTICAS; s++) {
      float diff = abs(vals[s] - modelo[i].media[s]);
      puntaje += diff / modelo[i].sigma[s];
    }
    puntaje /= (float)CARACTERISTICAS; // Promediar la distancia estadística entre los 8 sensores

    if (puntaje < mejor) {
      segundo = mejor;
      mejor   = puntaje;
      mejorLetra = String(modelo[i].letra);
    } else if (puntaje < segundo) {
      segundo = puntaje;
    }
  }

  if (mejor > UMBRAL_RECHAZO) return "Ninguna";
  if (totalLetras > 1 && (segundo - mejor) < MARGEN_MINIMO) return "Ninguna";

  return mejorLetra;
}

// ══════════════════════════════════════════════════════════
//  INTERFAZ VISUAL MAQUETADA Y COMPLETAMENTE CENTRADA
// ══════════════════════════════════════════════════════════
String generarEstadoCalib() {
  String s = "<div class='letras'>";
  String letras = "ABCDEFGHIJKLMNOPQRSTUVWXYZ";
  for (int i = 0; i < (int)letras.length(); i++) {
    char c = letras[i];
    bool ok = false;
    for (int j = 0; j < totalLetras; j++) {
      if (modelo[j].letra[0] == c && modelo[j].activo) { ok = true; break; }
    }
    s += "<span class='"; s += ok ? "ok" : "pend"; s += "'>"; s += c; s += "</span>";
  }
  s += "</div>";
  return s;
}

String paginaHTML() {
  bool esCalib = (modoActual == CALIBRACION);
  String h = "<!DOCTYPE html><html lang='es'><head><meta charset='UTF-8'>";
  h += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  h += "<title>Guante</title><style>";
  h += "*{box-sizing:border-box;margin:0;padding:0}";
  h += "body{font-family:'Segoe UI',Arial,sans-serif;background:linear-gradient(135deg,#1a1a2e,#0f3460);min-height:100vh;display:flex;align-items:center;justify-content:center;padding:20px}";
  h += ".wrap{width:100%;max-width:500px;background:rgba(255,255,255,.07);border:1px solid rgba(255,255,255,.15);border-radius:24px;padding:28px 20px;color:#fff}";
  h += "h1{font-size:22px;font-weight:800;text-align:center;color:#e0e0ff;margin-bottom:6px;letter-spacing:1px}";
  h += ".badge{display:block;text-align:center;padding:6px 12px;border-radius:20px;font-size:11px;font-weight:700;letter-spacing:1px;margin:0 auto 18px auto;width:fit-content}";
  h += ".calib{background:#f59e0b22;color:#fbbf24;border:1px solid #f59e0b55}";
  h += ".detect{background:#22c55e22;color:#4ade80;border:1px solid #22c55e55}";
  h += ".card{background:rgba(255,255,255,.08);border-radius:16px;padding:20px;margin:14px 0;border:1px solid rgba(255,255,255,.1);text-align:center}"; 
  h += ".lbl{font-size:11px;color:#8888cc;letter-spacing:2px;text-transform:uppercase;margin-bottom:10px;text-align:center}";
  h += ".big{font-size:95px;font-weight:900;color:#7c83fd;line-height:1;text-align:center;margin:10px 0}";
  h += ".word{font-size:34px;font-weight:800;color:#4ade80;letter-spacing:3px;text-align:center;min-height:44px;word-break:break-all;display:flex;align-items:center;justify-content:center}";
  h += ".letras{display:flex;flex-wrap:wrap;gap:6px;justify-content:center;margin-top:6px}";
  h += ".ok{background:#22c55e33;color:#4ade80;border:1px solid #22c55e55;padding:5px 8px;border-radius:8px;font-weight:700;font-size:14px}";
  h += ".pend{background:#ffffff11;color:#555577;border:1px solid #33335555;padding:5px 8px;border-radius:8px;font-weight:700;font-size:14px}";
  h += "input[type=text]{width:100%;max-width:200px;padding:12px;border-radius:10px;border:1px solid #7c83fd88;background:#ffffff11;color:#fff;font-size:18px;text-align:center;font-weight:700;letter-spacing:2px;margin:0 auto 12px auto;display:block}"; 
  h += ".btn{display:block;width:100%;padding:13px;font-size:14px;border-radius:12px;cursor:pointer;font-weight:700;border:none;margin-top:8px;letter-spacing:1px;text-align:center}";
  h += ".b-cap{background:linear-gradient(90deg,#7c83fd,#5b63e8);color:#fff}";
  h += ".b-ok{background:linear-gradient(90deg,#22c55e,#16a34a);color:#fff}";
  h += ".b-del{background:linear-gradient(90deg,#ef4444,#dc2626);color:#fff}";
  h += ".b-sec{background:rgba(255,255,255,.08);color:#aaaacc;border:1px solid #33335555!important}";
  h += ".prog{font-size:13px;color:#fbbf24;text-align:center;margin-top:10px;min-height:20px;font-weight:500}";
  h += ".flash-ok{font-size:11px;color:#4ade80;text-align:center;margin:8px 0}";
  h += "</style>";

  if (esCalib) {
    h += "<script>setInterval(function(){fetch('/estado').then(r=>r.json()).then(d=>{";
    h += "document.getElementById('prog').innerText=d.msg;";
    h += "document.getElementById('letDiv').innerHTML=d.letras;";
    h += "});},800);</script>";
  } else {
    h += "<script>setInterval(function(){fetch('/datos').then(r=>r.json()).then(d=>{";
    h += "var el=document.getElementById('letra');el.innerText=d.letra;";
    h += "el.style.color=d.letra==='Ninguna'?'#444569':'#7c83fd';";
    h += "document.getElementById('texto').innerText=d.texto||'...';";
    h += "});},500);</script>";
  }

  h += "</head><body><div class='wrap'>";
  h += "<h1>GUANTE TRADUCTOR</h1>";

  if (esCalib) {
    h += "<div class='badge calib'>MODO CALIBRACIÓN</div>";
    h += "<div class='card'><div class='lbl'>Letras calibradas</div>";
    h += "<div id='letDiv'>" + generarEstadoCalib() + "</div></div>";
    h += "<div class='card'><div class='lbl'>Calibrar letra</div>";
    h += "<form action='/calibrar' method='POST'>";
    h += "<input type='text' name='letra' maxlength='2' placeholder='EJ: A' required>";
    h += "<button class='btn b-cap' type='submit'>CAPTURAR SEÑA</button></form>";
    h += "<div class='prog' id='prog'>" + mensajeProgreso + "</div></div>";
    if (totalLetras > 0) {
      h += "<div class='flash-ok'>Tienes " + String(totalLetras) + " letras guardadas en flash</div>";
    }
    h += "<form action='/listo' method='POST'><button class='btn b-ok'>TERMINAR Y DETECTAR</button></form>";
    h += "<form action='/reset' method='POST'><button class='btn b-sec'>Borrar calibración</button></form>";
  } else {
    h += "<div class='badge detect'>DETECCIÓN — " + String(totalLetras) + " letras</div>";
    h += "<div class='card'><div class='lbl'>Letra detectada</div>";
    h += "<div class='big' id='letra'>" + letraActual + "</div></div>";
    h += "<div class='card'><div class='lbl'>Palabra formada</div>";
    h += "<div class='word' id='texto'>" + (textoCompleto == "" ? "..." : textoCompleto) + "</div></div>";
    h += "<form action='/borrar' method='POST'><button class='btn b-del'>BORRAR PALABRA</button></form>";
    h += "<form action='/recalibrar' method='POST'><button class='btn b-sec'>Volver a calibrar</button></form>";
  }

  h += "</div></body></html>";
  return h;
}

// ══════════════════════════════════════════════════════════
//  SETUP
// ══════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);

  for (int i = 0; i < MAX_LETRAS; i++) modelo[i].activo = false;

  // Encendido físico del bus I2C y el MPU6050
  Wire.begin(21, 22);
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x6B); // Registro de energía
  Wire.write(0);    // Despertar MPU
  Wire.endTransmission(true);

  if (cargarDeFlash()) {
    modoActual = DETECCION;
    Serial.println("Arrancando directo en modo Detección.");
  } else {
    modoActual = CALIBRACION;
    Serial.println("Sin calibración guardada. Entrando a modo Calibración.");
  }

  WiFi.softAP(ssid, password);
  Serial.print("Red: ");  Serial.println(ssid);
  Serial.print("IP:  ");  Serial.println(WiFi.softAPIP());

  server.on("/", []() { server.send(200, "text/html", paginaHTML()); });

  server.on("/calibrar", HTTP_POST, []() {
    String letra = server.arg("letra");
    letra.trim(); letra.toUpperCase();
    if (letra.length() > 0) {
      memset(bufferMuestras, 0, sizeof(bufferMuestras)); // Limpieza total preventiva del búfer de datos
      strncpy(letraEnCalibracion, letra.c_str(), 3);
      muestrasTomadas   = 0;
      calibrandoAhora   = true;
      tiempoInicioCalib = millis();
      mensajeProgreso   = "Tomando muestras de '" + letra + "'... mantén la seña inmóvil";
    }
    server.sendHeader("Location", "/"); server.send(303);
  });

  server.on("/estado", []() {
    String letrasHTML = generarEstadoCalib();
    letrasHTML.replace("\"", "'");
    String json = "{\"msg\":\"" + mensajeProgreso + "\",\"letras\":\"" + letrasHTML + "\"}";
    server.send(200, "application/json", json);
  });

  server.on("/datos", []() {
    String json = "{\"letra\":\"" + letraActual + "\",\"texto\":\"" + textoCompleto + "\"}";
    server.send(200, "application/json", json);
  });

  server.on("/listo", HTTP_POST, []() {
    if (totalLetras > 0) {
      guardarEnFlash();
      modoActual = DETECCION;
    }
    server.sendHeader("Location", "/"); server.send(303);
  });

  server.on("/borrar", HTTP_POST, []() {
    textoCompleto = "";
    server.sendHeader("Location", "/"); server.send(303);
  });

  server.on("/recalibrar", HTTP_POST, []() {
    modoActual = CALIBRACION;
    server.sendHeader("Location", "/"); server.send(303);
  });

  server.on("/reset", HTTP_POST, []() {
    for (int i = 0; i < MAX_LETRAS; i++) modelo[i].activo = false;
    totalLetras = 0;
    calibrandoAhora = false;
    textoCompleto   = "";
    mensajeProgreso = "Calibración borrada. Empieza de nuevo.";
    borrarFlash();
    server.sendHeader("Location", "/"); server.send(303);
  });

  server.begin();
}

// ══════════════════════════════════════════════════════════
//  LOOP PRINCIPAL
// ══════════════════════════════════════════════════════════
void loop() {
  server.handleClient();

  int vals[CARACTERISTICAS];
  leerSensores(vals);

  // ── MODO CALIBRACIÓN ─────────────────────────────────
  if (modoActual == CALIBRACION) {
    if (calibrandoAhora) {
      unsigned long tiempoEsperado = (unsigned long)(muestrasTomadas * 120 + 500);
      if (millis() - tiempoInicioCalib >= tiempoEsperado) {
        if (muestrasTomadas < NUM_MUESTRAS) {
          for (int i = 0; i < CARACTERISTICAS; i++) bufferMuestras[muestrasTomadas][i] = vals[i];
          muestrasTomadas++;
          mensajeProgreso = "Muestra " + String(muestrasTomadas) + "/" + String(NUM_MUESTRAS) + " de '" + String(letraEnCalibracion) + "'...";
        } else {
          int idx = -1;
          for (int i = 0; i < totalLetras; i++) {
            if (strcmp(modelo[i].letra, letraEnCalibracion) == 0) { idx = i; break; }
          }
          if (idx == -1) { idx = totalLetras; totalLetras++; }
          strncpy(modelo[idx].letra, letraEnCalibracion, 3);
          calcularModelo(idx);
          mensajeProgreso = "Letra '" + String(letraEnCalibracion) + "' lista. Calibra la siguiente.";
          Serial.println("✅ Seña '" + String(letraEnCalibracion) + "' guardada con éxito.");
          calibrandoAhora = false;
        }
      }
    }
    delay(50);
    return;
  }

  // ── MODO DETECCIÓN ────────────────────────────────────
  letraActual = detectarLetra(vals);

  // Telemetría de depuración por Monitor Serie
  for (int i = 0; i < 5; i++) { Serial.print(vals[i]); Serial.print("\t"); }
  Serial.print("|| MPU: "); Serial.print(vals[5]); Serial.print(","); Serial.print(vals[6]); Serial.print(","); Serial.print(vals[7]);
  Serial.print(" → "); Serial.println(letraActual);
000000000000<Z
  if (letraActual != "Ninguna") {7
    if (letraActual != ultimaLetraDetectada) {
      ultimaLetraDetectada = letraActual;
      tiempoUltimoCambio   = millis();
    } else if (millis() - tiempoUltimoCambio > 1500) {
      if (textoCompleto == "" ||
          textoCompleto.substring(textoCompleto.length() - 1) != letraActual) {
        textoCompleto += letraActual;
      }
      tiempoUltimoCambio = millis();
    }
  } else {
    ultimaLetraDetectada = "Ninguna";
  }

  delay(100);
}

