# ParkSense-32
Parqueadero
node_modules/
.env

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <HTTPClient.h>

// ======================================================
// CONFIGURACION DE RED WIFI Y SERVIDOR WEB
// ======================================================

const char* WIFI_SSID     = "MALDONADO - GoNet";         // Nombre de tu red WiFi (2.4 GHz)
const char* WIFI_PASSWORD = "CJPM@2026";       // Clave de tu red WiFi

// IP del computador donde corre el servidor Node.js (averiguar con ipconfig)
const char* SERVER_IP   = "192.168.3.7";
const int   SERVER_PORT = 3000;

// Cada cuanto se envian y consultan los datos con la web (800 ms para respuesta agil)
const unsigned long INTERVALO_ENVIO_MS = 800;

// Si el envio falla (sin WiFi o servidor apagado), espera esto antes de reintentar.
// Asi las barreras no se quedan trabadas esperando a la red.
const unsigned long ESPERA_TRAS_FALLO_MS = 8000;

// Cada cuanto intenta reconectar el WiFi si se pierde
const unsigned long REINTENTO_WIFI_MS = 10000;

unsigned long ultimoEnvio = 0;
unsigned long esperaEnvioMs = INTERVALO_ENVIO_MS;
unsigned long ultimoIntentoWiFi = 0;

// ======================================================
// CONFIGURACION DE LA PANTALLA LCD
// ======================================================

// Direccion I2C habitual: 0x27
// Si la pantalla no funciona, prueba cambiando 0x27 por 0x3F
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Pines I2C predeterminados del ESP32
const int PIN_SDA = 21;
const int PIN_SCL = 22;

// ======================================================
// CONFIGURACION DEL PARQUEADERO
// ======================================================

const int CANTIDAD_PLAZAS = 4;

// Pines TRIG de los cuatro sensores HC-SR04
const int pinesTrig[CANTIDAD_PLAZAS] = {
  13,  // Plaza 1
  13,  // Plaza 2 (CAMBIO: comparte el TRIG de la plaza 1 y libera D14)
  13,  // Plaza 3 (CAMBIO: comparte el TRIG de la plaza 1 y libera D27)
  13   // Plaza 4 (CAMBIO: comparte el TRIG de la plaza 1 y libera D26)
};

// Pines ECHO de los cuatro sensores HC-SR04
const int pinesEcho[CANTIDAD_PLAZAS] = {
  34,  // Plaza 1
  35,  // Plaza 2
  32,  // Plaza 3
  33   // Plaza 4
};

// Pines de los cuatro LED verdes
const int pinesLedVerde[CANTIDAD_PLAZAS] = {
  4,   // Plaza 1
  16,  // Plaza 2
  17,  // Plaza 3
  18   // Plaza 4
};

// Pines de los cuatro LED rojos
const int pinesLedRojo[CANTIDAD_PLAZAS] = {
  19,  // Plaza 1
  23,  // Plaza 2
  25,  // Plaza 3
  5    // Plaza 4
};

// Guarda las distancias medidas
float distancias[CANTIDAD_PLAZAS];

// Guarda el estado de cada plaza
// true = ocupada
// false = libre
bool plazasOcupadas[CANTIDAD_PLAZAS];

// Distancia utilizada para detectar un vehiculo.
// Debes ajustar este valor despues de probar la maqueta.
const float DISTANCIA_OCUPADA_CM = 12.0;

// Distancia minima aceptada
const float DISTANCIA_MINIMA_CM = 2.0;

// Tiempo maximo de espera del eco
const unsigned long TIEMPO_MAXIMO_ECO = 30000;

// ======================================================
// CONFIGURACION DE LAS BARRERAS (ENTRADA Y SALIDA)
// ======================================================

// Ponlo en false mientras los sensores de entrada y salida
// no esten conectados (sin conectar, pueden dar lecturas falsas)
const bool BARRERAS_ACTIVAS = true;

// Los dos sensores de las barreras comparten el mismo pin TRIG
const int PIN_TRIG_BARRERAS = 2;
const int PIN_ECHO_ENTRADA = 36;   // VP (solo entrada)
const int PIN_ECHO_SALIDA = 39;    // VN (solo entrada)

// Pines de senal de los servos
const int PIN_SERVO_ENTRADA = 15;
const int PIN_SERVO_SALIDA = 12;   // Pin delicado al arrancar: si no sube
                                   // el codigo, desconecta este cable un momento

// Angulos del servo
const int ANGULO_CERRADA = 0;
const int ANGULO_ABIERTA = 90;

// Distancia para detectar un vehiculo frente a la barrera
const float DISTANCIA_BARRERA_CM = 10.0;

// Detecciones seguidas necesarias para abrir (evita falsas lecturas)
const int DETECCIONES_PARA_ABRIR = 2;

// La barrera se cierra cuando el sensor lleva este tiempo sin detectar
// ningun vehiculo. NO depende de que el carro se estacione.
// Si cierra demasiado rapido, sube este valor. Si tarda, bajalo.
const unsigned long TIEMPO_CIERRE_MS = 1500;

Servo servoEntrada;
Servo servoSalida;

bool entradaAbierta = false;
bool salidaAbierta = false;

bool modoManualEntrada = false;
bool modoManualSalida = false;

bool vehiculoVistoEntrada = false;
bool vehiculoVistoSalida = false;

unsigned long tiempoAperturaEntrada = 0;
unsigned long tiempoAperturaSalida = 0;

// Si se abre desde el Kiosco pero nunca pasa un carro, se cierra tras este tiempo
const unsigned long TIEMPO_MAX_ESPERA_MS = 10000;

int deteccionesEntrada = 0;
int deteccionesSalida = 0;

unsigned long ultimoVehiculoEntrada = 0;
unsigned long ultimoVehiculoSalida = 0;

// Para avisar una sola vez cuando se rechaza un ingreso
bool rechazoMostrado = false;

float distanciaEntrada = -1;
float distanciaSalida = -1;

// ------------------------------------------------------
// SENSOR INFRARROJO Y BUZZER (ALERTA DE CONTRAMANO)
// ------------------------------------------------------
// El infrarrojo va en el lado de afuera de la barrera de salida.
// Si detecta algo mientras la salida NO esta en uso, alguien intenta
// entrar por la salida y suena el buzzer.

const int PIN_IR_SALIDA = 14;   // OUT del modulo infrarrojo
const int PIN_BUZZER = 27;      // Senal del buzzer

// El modulo FC-51 da LOW cuando detecta un objeto.
// Si el tuyo da HIGH al detectar, cambia esta linea a HIGH.
const int NIVEL_IR_DETECTA = LOW;

// Si tu buzzer suena con HIGH, deja estas dos como estan.
// Si suena todo el tiempo sin alerta (modulo de nivel bajo), intercambialas.
const int NIVEL_BUZZER_ON = HIGH;
const int NIVEL_BUZZER_OFF = LOW;

// Despues de que sale un vehiculo, se ignora el infrarrojo este tiempo
// para que el carro que sale no active la alarma
const unsigned long GRACIA_SALIDA_MS = 3000;

// Lecturas seguidas del infrarrojo para activar la alarma (evita falsas alarmas)
const int DETECCIONES_IR_PARA_ALARMA = 3;

// La alarma suena como minimo este tiempo y mientras el infrarrojo lo siga viendo
const unsigned long ALARMA_MIN_MS = 3000;

// Velocidad de los pitidos (encendido y apagado)
const unsigned long PERIODO_PITIDO_MS = 250;

volatile bool alarmaActiva = false;
int deteccionesIR = 0;
unsigned long inicioAlarma = 0;

// ------------------------------------------------------
// MOVIMIENTO SUAVE DE LOS SERVOS
// ------------------------------------------------------
// Cada servo gira 1 grado cada PAUSA_PASO_MS milisegundos.
// Mas pausa = mas lento y menos pico de corriente.
// 20 ms = unos 2 segundos para recorrer 90 grados.
// Si todavia se reinicia, prueba con 30 o 40.
const int PAUSA_PASO_MS = 20;

// Angulo al que debe llegar cada servo (lo cambian las barreras)
volatile int objetivoEntrada = ANGULO_CERRADA;
volatile int objetivoSalida = ANGULO_CERRADA;

// Angulo en el que esta cada servo en este momento
int actualEntrada = ANGULO_CERRADA;
int actualSalida = ANGULO_CERRADA;

// Tarea que mueve los servos poco a poco, sin detener el programa principal
void tareaServos(void* parametro) {

  for (;;) {

    if (actualEntrada < objetivoEntrada) {
      actualEntrada++;
      servoEntrada.write(actualEntrada);
    } else if (actualEntrada > objetivoEntrada) {
      actualEntrada--;
      servoEntrada.write(actualEntrada);
    }

    if (actualSalida < objetivoSalida) {
      actualSalida++;
      servoSalida.write(actualSalida);
    } else if (actualSalida > objetivoSalida) {
      actualSalida--;
      servoSalida.write(actualSalida);
    }

    // Pitidos del buzzer mientras la alarma este activa
    if (alarmaActiva) {
      bool encendido = ((millis() / PERIODO_PITIDO_MS) % 2) == 0;
      digitalWrite(PIN_BUZZER, encendido ? NIVEL_BUZZER_ON : NIVEL_BUZZER_OFF);
    } else {
      digitalWrite(PIN_BUZZER, NIVEL_BUZZER_OFF);
    }

    vTaskDelay(PAUSA_PASO_MS / portTICK_PERIOD_MS);
  }
}

// ======================================================
// FUNCIONES DE WIFI
// ======================================================

// Se usa una sola vez al iniciar (espera hasta 10 segundos)
void iniciarWiFi() {

  Serial.println();
  Serial.print("Conectando a la red WiFi: ");
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int intentos = 0;
  while (WiFi.status() != WL_CONNECTED && intentos < 20) {
    delay(500);
    Serial.print(".");
    intentos++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n[WiFi] Conectado.");
    Serial.print("[WiFi] IP de la ESP32: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\n[WiFi] Sin conexion. El sistema sigue funcionando sin la web.");
  }
}

// Reintenta conectar sin detener el programa
void revisarWiFi() {

  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  if (millis() - ultimoIntentoWiFi >= REINTENTO_WIFI_MS) {
    ultimoIntentoWiFi = millis();
    Serial.println("[WiFi] Sin conexion. Reintentando...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

// ======================================================
// ENVIAR EL ESTADO A LA WEB (HTTP POST)
// ======================================================

bool enviarEstadoWeb() {

  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }

  HTTPClient http;
  String url = "http://" + String(SERVER_IP) + ":" + String(SERVER_PORT) + "/api/estado";

  // Tiempos cortos para que un servidor apagado no trabe las barreras
  http.setConnectTimeout(1000);
  http.setTimeout(1000);
  http.begin(url);
  http.addHeader("Content-Type", "application/json");

  // JSON: {"plazas":[{"id":1,"distancia":142.3,"ocupada":false}, ...],"barreras":{"entrada":"cerrada","salida":"cerrada"}}
  String json = "{\"plazas\":[";

  for (int i = 0; i < CANTIDAD_PLAZAS; i++) {

    json += "{\"id\":" + String(i + 1) + ",";

    if (distancias[i] < 0) {
      json += "\"distancia\":-1,";
    } else {
      json += "\"distancia\":" + String(distancias[i], 1) + ",";
    }

    json += "\"ocupada\":" + String(plazasOcupadas[i] ? "true" : "false");
    json += "}";

    if (i < CANTIDAD_PLAZAS - 1) {
      json += ",";
    }
  }

  json += "],\"barreras\":{\"entrada\":\"";
  json += (entradaAbierta ? "abierta" : "cerrada");
  json += "\",\"salida\":\"";
  json += (salidaAbierta ? "abierta" : "cerrada");
  json += "\"}}";

  int codigo = http.POST(json);
  String respuesta = "";
  if (codigo == 200 || codigo == 201) {
    respuesta = http.getString();
  }
  http.end();

  if (codigo == 200 || codigo == 201) {
    // Procesar comandos recibidos desde el Kiosco o Panel Admin
    // Formato esperado: ..."comandos":{"entrada":"abrir_auto","salida":"ninguno"}
    if (respuesta.indexOf("\"entrada\":\"abrir_auto\"") >= 0) {
      objetivoEntrada = ANGULO_ABIERTA;
      entradaAbierta = true;
      modoManualEntrada = false;
      vehiculoVistoEntrada = false;
      tiempoAperturaEntrada = millis();
      ultimoVehiculoEntrada = millis();
      Serial.println("[WEB] Kiosco ordeno ABRIR barrera de ENTRADA (cierra al pasar vehiculo)");
    } else if (respuesta.indexOf("\"entrada\":\"abrir\"") >= 0) {
      objetivoEntrada = ANGULO_ABIERTA;
      entradaAbierta = true;
      modoManualEntrada = true;
      Serial.println("[WEB] Admin ordeno SUBIR barrera de ENTRADA");
    } else if (respuesta.indexOf("\"entrada\":\"cerrar\"") >= 0) {
      objetivoEntrada = ANGULO_CERRADA;
      entradaAbierta = false;
      modoManualEntrada = false;
      vehiculoVistoEntrada = false;
      Serial.println("[WEB] Admin ordeno BAJAR barrera de ENTRADA");
    }

    if (respuesta.indexOf("\"salida\":\"abrir_auto\"") >= 0) {
      objetivoSalida = ANGULO_ABIERTA;
      salidaAbierta = true;
      modoManualSalida = false;
      vehiculoVistoSalida = false;
      tiempoAperturaSalida = millis();
      ultimoVehiculoSalida = millis();
      Serial.println("[WEB] Kiosco ordeno ABRIR barrera de SALIDA (cierra al pasar vehiculo)");
    } else if (respuesta.indexOf("\"salida\":\"abrir\"") >= 0) {
      objetivoSalida = ANGULO_ABIERTA;
      salidaAbierta = true;
      modoManualSalida = true;
      Serial.println("[WEB] Admin ordeno SUBIR barrera de SALIDA");
    } else if (respuesta.indexOf("\"salida\":\"cerrar\"") >= 0) {
      objetivoSalida = ANGULO_CERRADA;
      salidaAbierta = false;
      modoManualSalida = false;
      vehiculoVistoSalida = false;
      Serial.println("[WEB] Admin ordeno BAJAR barrera de SALIDA");
    }

    return true;
  }

  Serial.print("[HTTP] No se pudo enviar. Codigo: ");
  Serial.println(codigo);
  return false;
}

// ======================================================
// FUNCION PARA MEDIR LA DISTANCIA
// ======================================================

float medirDistancia(int pinTrig, int pinEcho) {

  // Asegura que TRIG comience apagado
  digitalWrite(pinTrig, LOW);
  delayMicroseconds(2);

  // Envia un pulso de 10 microsegundos
  digitalWrite(pinTrig, HIGH);
  delayMicroseconds(10);
  digitalWrite(pinTrig, LOW);

  // Mide cuanto tiempo permanece activa la señal ECHO
  unsigned long duracion = pulseIn(
    pinEcho,
    HIGH,
    TIEMPO_MAXIMO_ECO
  );

  // Si no se recibe eco, devuelve -1
  if (duracion == 0) {
    return -1;
  }

  // Conversion del tiempo a distancia en centimetros
  float distancia = duracion * 0.0343 / 2.0;

  return distancia;
}

// ======================================================
// FUNCION PARA OBTENER UNA MEDICION MAS ESTABLE
// ======================================================

float obtenerDistanciaPromedio(int pinTrig, int pinEcho) {

  const int CANTIDAD_LECTURAS = 3;

  float suma = 0;
  int lecturasValidas = 0;

  for (int lectura = 0; lectura < CANTIDAD_LECTURAS; lectura++) {

    float distancia = medirDistancia(pinTrig, pinEcho);

    if (distancia >= DISTANCIA_MINIMA_CM) {
      suma = suma + distancia;
      lecturasValidas++;
    }

    // Pequeña pausa para evitar interferencias
    delay(60);
  }

  if (lecturasValidas == 0) {
    return -1;
  }

  return suma / lecturasValidas;
}

// ======================================================
// FUNCION PARA DETERMINAR SI UNA PLAZA ESTA OCUPADA
// ======================================================

bool detectarVehiculo(float distancia) {

  // Si no hubo una medicion valida,
  // se considera que la plaza esta libre
  if (distancia < 0) {
    return false;
  }

  if (
    distancia >= DISTANCIA_MINIMA_CM &&
    distancia <= DISTANCIA_OCUPADA_CM
  ) {
    return true;
  }

  return false;
}

// ======================================================
// CONTAR PLAZAS LIBRES
// ======================================================

int contarLibres() {

  int libres = 0;

  for (int plaza = 0; plaza < CANTIDAD_PLAZAS; plaza++) {
    if (plazasOcupadas[plaza] == false) {
      libres++;
    }
  }

  return libres;
}

// ======================================================
// CONTROL DE LED DE UNA PLAZA
// ======================================================

void actualizarLeds(int numeroPlaza, bool ocupada) {

  if (ocupada == true) {

    // Ocupada: rojo encendido y verde apagado
    digitalWrite(pinesLedVerde[numeroPlaza], LOW);
    digitalWrite(pinesLedRojo[numeroPlaza], HIGH);

  } else {

    // Libre: verde encendido y rojo apagado
    digitalWrite(pinesLedVerde[numeroPlaza], HIGH);
    digitalWrite(pinesLedRojo[numeroPlaza], LOW);
  }
}

// ======================================================
// BARRERA DE ENTRADA
// ======================================================

bool detectarVehiculoBarrera(float distancia) {

  if (
    distancia >= DISTANCIA_MINIMA_CM &&
    distancia <= DISTANCIA_BARRERA_CM
  ) {
    return true;
  }

  return false;
}

void gestionarEntrada() {

  distanciaEntrada = medirDistancia(
    PIN_TRIG_BARRERAS,
    PIN_ECHO_ENTRADA
  );

  bool hayVehiculo = detectarVehiculoBarrera(distanciaEntrada);

  // Si fue abierta manualmente desde el panel Admin, no se cierra sola por sensor
  if (entradaAbierta == true && modoManualEntrada == true) {
    return;
  }

  if (entradaAbierta == true) {
    // Abierta tras registro en Kiosco: el sensor vigila el paso del vehiculo para cerrarla
    if (hayVehiculo == true) {
      vehiculoVistoEntrada = true;
      ultimoVehiculoEntrada = millis();
    } else {
      bool pasoCompleto = vehiculoVistoEntrada && (millis() - ultimoVehiculoEntrada >= TIEMPO_CIERRE_MS);
      bool tiempoAgotadoSinVehiculo = !vehiculoVistoEntrada && (millis() - tiempoAperturaEntrada >= TIEMPO_MAX_ESPERA_MS);

      if (pasoCompleto || tiempoAgotadoSinVehiculo) {
        objetivoEntrada = ANGULO_CERRADA;
        entradaAbierta = false;
        vehiculoVistoEntrada = false;
        deteccionesEntrada = 0;
        Serial.println("ENTRADA: vehiculo paso / sin vehiculo - barrera CERRADA");
      }
    }
  }
}

// ======================================================
// BARRERA DE SALIDA
// ======================================================

void gestionarSalida() {

  distanciaSalida = medirDistancia(
    PIN_TRIG_BARRERAS,
    PIN_ECHO_SALIDA
  );

  bool hayVehiculo = detectarVehiculoBarrera(distanciaSalida);

  // Si fue abierta manualmente desde el panel Admin, no se cierra sola por sensor
  if (salidaAbierta == true && modoManualSalida == true) {
    return;
  }

  if (salidaAbierta == true) {
    // Abierta tras registro de salida en Kiosco: el sensor vigila el paso para cerrarla
    if (hayVehiculo == true) {
      vehiculoVistoSalida = true;
      ultimoVehiculoSalida = millis();
    } else {
      bool pasoCompleto = vehiculoVistoSalida && (millis() - ultimoVehiculoSalida >= TIEMPO_CIERRE_MS);
      bool tiempoAgotadoSinVehiculo = !vehiculoVistoSalida && (millis() - tiempoAperturaSalida >= TIEMPO_MAX_ESPERA_MS);

      if (pasoCompleto || tiempoAgotadoSinVehiculo) {
        objetivoSalida = ANGULO_CERRADA;
        salidaAbierta = false;
        vehiculoVistoSalida = false;
        deteccionesSalida = 0;
        Serial.println("SALIDA: vehiculo paso / sin vehiculo - barrera CERRADA");
      }
    }
  }
}

// ======================================================
// ALERTA DE CONTRAMANO (INFRARROJO + BUZZER)
// ======================================================

void gestionarContramano() {

  bool irDetecta = (digitalRead(PIN_IR_SALIDA) == NIVEL_IR_DETECTA);

  // La salida esta en uso si la barrera esta abierta o se uso hace poco:
  // en ese caso es un vehiculo que sale, no una alerta
  bool salidaEnUso = salidaAbierta ||
                     (millis() - ultimoVehiculoSalida < GRACIA_SALIDA_MS);

  if (alarmaActiva == false) {

    if (irDetecta == true && salidaEnUso == false) {
      deteccionesIR++;
    } else {
      deteccionesIR = 0;
    }

    if (deteccionesIR >= DETECCIONES_IR_PARA_ALARMA) {
      alarmaActiva = true;
      inicioAlarma = millis();
      Serial.println("ALERTA: vehiculo entrando por la SALIDA - buzzer ACTIVADO");
    }

  } else {

    // Mientras el infrarrojo siga viendo el vehiculo, la alarma continua
    if (irDetecta == true) {
      inicioAlarma = millis();
    }

    if (millis() - inicioAlarma >= ALARMA_MIN_MS) {
      alarmaActiva = false;
      deteccionesIR = 0;
      Serial.println("ALERTA terminada - buzzer apagado");
    }
  }
}

void gestionarBarreras() {

  if (BARRERAS_ACTIVAS == false) {
    return;
  }

  gestionarEntrada();

  // Pausa para que el eco de un sensor no afecte al otro
  delay(30);

  gestionarSalida();

  gestionarContramano();
}

// ======================================================
// MOSTRAR RESULTADOS EN LA PANTALLA LCD
// ======================================================

void actualizarPantalla(
  int plazasLibres,
  int plazasOcupadasCantidad
) {

  lcd.setCursor(0, 0);
  lcd.print("Libres: ");
  lcd.print(plazasLibres);
  lcd.print(" de 4  ");

  lcd.setCursor(0, 1);
  lcd.print("Ocupadas: ");
  lcd.print(plazasOcupadasCantidad);
  lcd.print("   ");
}

// ======================================================
// MOSTRAR INFORMACION EN EL MONITOR SERIAL
// ======================================================

void mostrarMonitorSerial(
  int plazasLibres,
  int plazasOcupadasCantidad
) {

  Serial.println();
  Serial.println("================================");
  Serial.println(" ESTADO ACTUAL DEL PARQUEADERO");
  Serial.println("================================");

  for (int plaza = 0; plaza < CANTIDAD_PLAZAS; plaza++) {

    Serial.print("Plaza ");
    Serial.print(plaza + 1);
    Serial.print(": ");

    if (distancias[plaza] < 0) {
      Serial.print("sin lectura");
    } else {
      Serial.print(distancias[plaza], 1);
      Serial.print(" cm");
    }

    Serial.print(" - ");

    if (plazasOcupadas[plaza] == true) {
      Serial.println("OCUPADA");
    } else {
      Serial.println("LIBRE");
    }
  }

  Serial.println("--------------------------------");
  Serial.print("Plazas libres: ");
  Serial.println(plazasLibres);

  Serial.print("Plazas ocupadas: ");
  Serial.println(plazasOcupadasCantidad);

  if (BARRERAS_ACTIVAS == true) {

    Serial.println("--------------------------------");

    Serial.print("Entrada: ");
    if (distanciaEntrada < 0) {
      Serial.print("sin lectura");
    } else {
      Serial.print(distanciaEntrada, 1);
      Serial.print(" cm");
    }
    Serial.print(" - barrera ");
    Serial.println(entradaAbierta ? "ABIERTA" : "CERRADA");

    Serial.print("Salida: ");
    if (distanciaSalida < 0) {
      Serial.print("sin lectura");
    } else {
      Serial.print(distanciaSalida, 1);
      Serial.print(" cm");
    }
    Serial.print(" - barrera ");
    Serial.println(salidaAbierta ? "ABIERTA" : "CERRADA");
  }
}

// ======================================================
// CONFIGURACION INICIAL
// ======================================================

void setup() {

  Serial.begin(115200);

  // Configurar I2C
  Wire.begin(PIN_SDA, PIN_SCL);

  // Iniciar pantalla LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("PARQUEADERO");
  lcd.setCursor(0, 1);
  lcd.print("INTELIGENTE");

  // Configurar sensores y LED
  for (int plaza = 0; plaza < CANTIDAD_PLAZAS; plaza++) {

    pinMode(pinesTrig[plaza], OUTPUT);
    pinMode(pinesEcho[plaza], INPUT);

    pinMode(pinesLedVerde[plaza], OUTPUT);
    pinMode(pinesLedRojo[plaza], OUTPUT);

    digitalWrite(pinesTrig[plaza], LOW);
    digitalWrite(pinesLedVerde[plaza], LOW);
    digitalWrite(pinesLedRojo[plaza], LOW);

    plazasOcupadas[plaza] = false;
    distancias[plaza] = -1;
  }

  // Configurar sensores de las barreras
  pinMode(PIN_TRIG_BARRERAS, OUTPUT);
  pinMode(PIN_ECHO_ENTRADA, INPUT);
  pinMode(PIN_ECHO_SALIDA, INPUT);
  digitalWrite(PIN_TRIG_BARRERAS, LOW);

  // Sensor infrarrojo y buzzer (alerta de contramano)
  pinMode(PIN_IR_SALIDA, INPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, NIVEL_BUZZER_OFF);

  // Configurar servos (barreras cerradas al iniciar)
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);

  servoEntrada.setPeriodHertz(50);
  servoSalida.setPeriodHertz(50);

  servoEntrada.attach(PIN_SERVO_ENTRADA, 500, 2400);
  servoSalida.attach(PIN_SERVO_SALIDA, 500, 2400);

  servoEntrada.write(ANGULO_CERRADA);
  servoSalida.write(ANGULO_CERRADA);

  // Inicia la tarea que mueve los servos poco a poco
  xTaskCreate(tareaServos, "servos", 3072, NULL, 1, NULL);

  // Conectar a la red WiFi (se intenta unos segundos al iniciar)
  iniciarWiFi();

  delay(2000);
  lcd.clear();

  Serial.println("Sistema de parqueadero iniciado.");
}

// ======================================================
// PROGRAMA PRINCIPAL
// ======================================================

void loop() {

  int cantidadOcupadas = 0;

  // Leer las cuatro plazas
  for (int plaza = 0; plaza < CANTIDAD_PLAZAS; plaza++) {

    // Revisa las barreras entre una plaza y otra para que respondan rapido
    gestionarBarreras();

    distancias[plaza] = obtenerDistanciaPromedio(
      pinesTrig[plaza],
      pinesEcho[plaza]
    );

    plazasOcupadas[plaza] = detectarVehiculo(
      distancias[plaza]
    );

    actualizarLeds(
      plaza,
      plazasOcupadas[plaza]
    );

    if (plazasOcupadas[plaza] == true) {
      cantidadOcupadas++;
    }
  }

  int cantidadLibres = CANTIDAD_PLAZAS - cantidadOcupadas;

  actualizarPantalla(
    cantidadLibres,
    cantidadOcupadas
  );

  mostrarMonitorSerial(
    cantidadLibres,
    cantidadOcupadas
  );

  gestionarBarreras();

  // Reconecta el WiFi si se perdio (sin bloquear el programa)
  revisarWiFi();

  // Envia el estado a la web cada 2 segundos
  if (millis() - ultimoEnvio >= esperaEnvioMs) {

    ultimoEnvio = millis();

    if (enviarEstadoWeb() == true) {
      esperaEnvioMs = INTERVALO_ENVIO_MS;
    } else {
      esperaEnvioMs = ESPERA_TRAS_FALLO_MS;
    }
  }

  delay(300);
}

import java.util.Scanner;

public class ProyectoIntegradorParqueadero {

    // Posición 0..3 -> A1, A2, B1, B2
    static final String[] NOMBRES_ESPACIOS = { "A1", "A2", "B1", "B2" };

    public static void main(String[] args) {
        Scanner sc = new Scanner(System.in);

        int seleccion;
        int espaciosTotales = 4;
        int libres;
        int ocupados = 0;
        int[][] mapa = new int[2][2]; // 0 = libre, 1 = ocupado
        String[] placas = new String[4];
        String[] tipoMovimiento = new String[20];
        String[] historialPlaca = new String[20];
        String[] historialEspacio = new String[20];
        int contadorHistorial = 0;

        // Inicializar los espacios como libres y las placas vacías
        for (int i = 0; i < 2; i++) {
            for (int j = 0; j < 2; j++) {
                mapa[i][j] = 0;
            }
        }
        for (int i = 0; i < 4; i++) {
            placas[i] = "";
        }

        seleccion = 0;
        while (seleccion != 8) {
            mostrarMenu();
            try {
                seleccion = Integer.parseInt(sc.nextLine().trim());
            } catch (NumberFormatException e) {
                seleccion = -1; // cae en la opción incorrecta
            }

            switch (seleccion) {

                case 1: {
                    libres = 0;
                    ocupados = 0;
                    for (int filas = 0; filas < 2; filas++) {
                        for (int columnas = 0; columnas < 2; columnas++) {
                            if (mapa[filas][columnas] == 0) {
                                libres++;
                            } else {
                                ocupados++;
                            }
                        }
                    }
                    System.out.println("                 DISPONIBILIDAD DEL PARQUEADERO");
                    System.out.println("Cantidad total de espacios: " + espaciosTotales);
                    System.out.println("Espacios libres: " + libres);
                    System.out.println("Espacios ocupados: " + ocupados);
                    break;
                }

                case 2: {
                    String espacioEncontrado = buscarEspacioLibre(mapa);
                    if (!espacioEncontrado.equals("LLENO")) {
                        System.out.println("                   REGISTRO DE INGRESO");
                        System.out.println("Hay espacios disponibles.");
                        System.out.println("Primer espacio disponible recomendado: " + espacioEncontrado);
                        System.out.println("Ingrese la placa del vehiculo:");
                        String placa = sc.nextLine();

                        boolean placaExiste = false;
                        for (int contador = 0; contador < 4; contador++) {
                            if (placas[contador].equals(placa)) {
                                placaExiste = true;
                            }
                        }

                        if (placaExiste) {
                            System.out.println("              VEHICULO YA REGISTRADO");
                            System.out.println("La placa " + placa + " ya se encuentra en el parqueadero.");
                            System.out.println("No es posible registrar nuevamente el vehiculo.");
                        } else {
                            System.out.println("                 SELECCION DE ESPACIO");
                            System.out.println("Espacios disponibles para seleccion:");
                            System.out.println("A1 - A2");
                            System.out.println("B1 - B2");

                            boolean espacioValido = false;
                            String espacioSeleccionado;
                            int posicionPlaca;
                            do {
                                System.out.println("Ingrese el identificador del espacio libre:");
                                espacioSeleccionado = sc.nextLine().trim();
                                posicionPlaca = obtenerPosicion(espacioSeleccionado);

                                if (posicionPlaca == -1) {
                                    System.out.println("Espacio incorrecto. Ingrese A1, A2, B1 o B2.");
                                } else if (mapa[posicionPlaca / 2][posicionPlaca % 2] == 1) {
                                    System.out.println("Ese espacio esta ocupado. Elija otro.");
                                } else {
                                    espacioValido = true;
                                }
                            } while (!espacioValido);

                            int filas = posicionPlaca / 2;
                            int columnas = posicionPlaca % 2;
                            mapa[filas][columnas] = 1;
                            placas[posicionPlaca] = placa;

                            System.out.println("              INGRESO REGISTRADO CORRECTAMENTE");
                            System.out.println("Placa: " + placa);
                            System.out.println("Espacio ocupado: " + espacioSeleccionado);

                            ocupados++;
                            if (contadorHistorial < 20) {
                                tipoMovimiento[contadorHistorial] = "INGRESO";
                                historialPlaca[contadorHistorial] = placa;
                                historialEspacio[contadorHistorial] = espacioSeleccionado;
                                contadorHistorial++;
                            } else {
                                System.out.println(
                                        "Aviso: el historial esta lleno; el ingreso no se guardo en el historial.");
                            }
                        }
                    } else {
                        System.out.println("                     PARQUEADERO LLENO");
                        System.out.println("No existen espacios disponibles en este momento.");
                        System.out.println("No se puede registrar el ingreso del vehiculo.");
                    }
                    break;
                }

                case 3: {
                    System.out.println("                   REGISTRO DE SALIDA");
                    String espacioSeleccionado;
                    int posicionPlaca;
                    do {
                        System.out.println("Ingrese el espacio que desea salirse:");
                        System.out.println("A1 - A2");
                        System.out.println("B1 - B2");
                        espacioSeleccionado = sc.nextLine().trim();
                        posicionPlaca = obtenerPosicion(espacioSeleccionado);
                        if (posicionPlaca == -1) {
                            System.out.println("Espacio incorrecto. Intente nuevamente.");
                        }
                    } while (posicionPlaca == -1);

                    int filas = posicionPlaca / 2;
                    int columnas = posicionPlaca % 2;

                    if (mapa[filas][columnas] == 1) {
                        System.out.println("              SALIDA REGISTRADA CORRECTAMENTE");
                        System.out.println("Placa del vehiculo: " + placas[posicionPlaca]);
                        System.out.println("Espacio liberado: " + espacioSeleccionado);

                        // Guardar movimiento antes de borrar la placa
                        if (contadorHistorial < 20) {
                            tipoMovimiento[contadorHistorial] = "SALIDA";
                            historialPlaca[contadorHistorial] = placas[posicionPlaca];
                            historialEspacio[contadorHistorial] = espacioSeleccionado;
                            contadorHistorial++;
                        } else {
                            System.out
                                    .println("Aviso: el historial esta lleno; la salida no se guardo en el historial.");
                        }

                        mapa[filas][columnas] = 0;
                        placas[posicionPlaca] = "";
                        ocupados--;
                        System.out.println("El espacio " + espacioSeleccionado + " ahora esta disponible.");
                    } else {
                        System.out.println("                    ESPACIO LIBRE");
                        System.out.println("El espacio " + espacioSeleccionado + " ya se encuentra libre.");
                        System.out.println("No existe un vehiculo para registrar su salida.");
                    }
                    break;
                }

                case 4: {
                    System.out.println("              CONSULTAR ESPACIO ESPECIFICO");
                    System.out.println("Posiciones del parqueadero:");
                    System.out.println("A1   A2");
                    System.out.println("B1   B2");
                    System.out.println("Ingrese el espacio que desea consultar:");
                    String espacioSeleccionado = sc.nextLine().trim();
                    int posicionPlaca = obtenerPosicion(espacioSeleccionado);

                    if (posicionPlaca != -1) {
                        int filas = posicionPlaca / 2;
                        int columnas = posicionPlaca % 2;
                        System.out.println("Espacio consultado: " + espacioSeleccionado);
                        if (mapa[filas][columnas] == 0) {
                            System.out.println("Estado: LIBRE (0)");
                        } else {
                            System.out.println("Estado: OCUPADO (1)");
                            System.out.println("Placa registrada: " + placas[posicionPlaca]);
                        }
                    } else {
                        System.out.println("              ESPACIO NO VALIDO");
                        System.out.println("El espacio ingresado no existe.");
                        System.out.println("Ingrese A1, A2, B1 o B2.");
                    }
                    break;
                }

                case 5:
                    mostrarMapa(mapa);
                    break;

                case 6: {
                    ocupados = 0;
                    for (int filas = 0; filas < 2; filas++) {
                        for (int columnas = 0; columnas < 2; columnas++) {
                            if (mapa[filas][columnas] == 1) {
                                ocupados++;
                            }
                        }
                    }
                    double porcentajeOcupacion = calcularPorcentaje(ocupados, espaciosTotales);
                    System.out.println("                 PORCENTAJE DE OCUPACION");
                    System.out.println("Espacios ocupados: " + ocupados + " de " + espaciosTotales);
                    System.out.println("Porcentaje de ocupacion: " + porcentajeOcupacion + "%");
                    break;
                }

                case 7:
                    System.out.println("                  HISTORIAL DE MOVIMIENTOS");
                    if (contadorHistorial == 0) {
                        System.out.println("No existen movimientos registrados.");
                    } else {
                        for (int contador = 0; contador < contadorHistorial; contador++) {
                            System.out.println("Movimiento #" + (contador + 1));
                            System.out.println("Tipo: " + tipoMovimiento[contador]);
                            System.out.println("Placa: " + historialPlaca[contador]);
                            System.out.println("Espacio: " + historialEspacio[contador]);
                        }
                    }
                    break;

                case 8:
                    System.out.println("                 CERRANDO SISTEMA");
                    System.out.println("Gracias por utilizar el Sistema de Parqueadero La Piazza.");
                    System.out.println("Programa finalizado correctamente.");
                    break;

                default:
                    System.out.println("Opcion incorrecta.");
                    System.out.println("Seleccione una opcion valida del 1 al 8.");
                    break;
            }
        }
        sc.close();
    }

    // ---------- SubProceso MostrarMenu ----------
    static void mostrarMenu() {
        System.out.println("                  SISTEMA DE PARQUEADERO: LA PIAZZA");
        System.out.println("1. Ver disponibilidad del parqueadero.");
        System.out.println("2. Registrar ingreso de vehiculo.");
        System.out.println("3. Registrar salida de vehiculo.");
        System.out.println("4. Consultar un espacio especifico.");
        System.out.println("5. Visualizar mapa del parqueadero.");
        System.out.println("6. Ver porcentaje de ocupacion.");
        System.out.println("7. Consultar historial de movimientos.");
        System.out.println("8. Salir del sistema.");
        System.out.println("                 Seleccione una opcion del 1 al 8:");
    }

    // ---------- Funcion BuscarEspacioLibre ----------
    static String buscarEspacioLibre(int[][] mapa) {
        for (int filas = 0; filas < 2; filas++) {
            for (int columnas = 0; columnas < 2; columnas++) {
                if (mapa[filas][columnas] == 0) {
                    return NOMBRES_ESPACIOS[filas * 2 + columnas];
                }
            }
        }
        return "LLENO";
    }

    // ---------- SubProceso MostrarMapa ----------
    static void mostrarMapa(int[][] mapa) {
        System.out.println("               MAPA DEL PARQUEADERO");
        System.out.println("0 = LIBRE");
        System.out.println("1 = OCUPADO");
        System.out.println();
        System.out.println("Posiciones:");
        System.out.println("A1   A2");
        System.out.println("B1   B2");
        System.out.println();
        System.out.println("Estados:");
        for (int filas = 0; filas < 2; filas++) {
            for (int columnas = 0; columnas < 2; columnas++) {
                System.out.print(mapa[filas][columnas] + "    ");
            }
            System.out.println();
        }
    }

    // ---------- Funcion CalcularPorcentaje ----------
    static double calcularPorcentaje(int ocupados, int espaciosTotales) {
        return ((double) ocupados / espaciosTotales) * 100;
    }

    // ---------- Auxiliar: identificador -> posición (0..3) o -1 si no existe
    // ----------
    static int obtenerPosicion(String espacio) {
        for (int i = 0; i < NOMBRES_ESPACIOS.length; i++) {
            if (NOMBRES_ESPACIOS[i].equals(espacio)) {
                return i;
            }
        }
        return -1;
    }
}

SubProceso MostrarMenu
	Escribir "                  SISTEMA DE PARQUEADERO: LA PIAZZA"
	Escribir "1. Ver disponibilidad del parqueadero."
	Escribir "2. Registrar ingreso de vehiculo."
	Escribir "3. Registrar salida de vehiculo."
	Escribir "4. Consultar un espacio especifico."
	Escribir "5. Visualizar mapa del parqueadero."
	Escribir "6. Ver porcentaje de ocupacion."
	Escribir "7. Consultar historial de movimientos."
	Escribir "8. Salir del sistema."
	Escribir "                 Seleccione una opcion del 1 al 8:"
FinSubProceso

Algoritmo ProyectoIntegradorParqueadero
	Definir seleccion Como Entero
	Definir espaciosTotales Como Entero
	Definir libres, ocupados Como Entero
	Definir filas, columnas Como Entero
	Definir contador Como Entero
	Definir mapa Como Entero
	Definir posicionPlaca Como Entero
	Definir placa, placas Como Cadena
	Definir espacioEncontrado Como Cadena
	Definir espacioSeleccionado Como Cadena
	Definir placaExiste Como Logico
	Definir porcentajeOcupacion Como Real
	Definir ingresoCorrecto Como Logico
	Definir tipoMovimiento, historialPlaca, historialEspacio Como Cadena
	Definir contadorHistorial Como Entero
	Definir espacioValido Como Logico
	
	Dimension tipoMovimiento[20]
	Dimension historialPlaca[20]
	Dimension historialEspacio[20]
	Dimension placas[4]
	Dimension mapa[2,2]
	
	// Inicializar los espacios como libres
	mapa[1,1] <- 0
	mapa[1,2] <- 0
	mapa[2,1] <- 0
	mapa[2,2] <- 0
	
	// Inicializar las placas
	placas[1] <- ""
	placas[2] <- ""
	placas[3] <- ""
	placas[4] <- ""
	
	contadorHistorial <- 0
	libres <- 4
	ocupados <- 0
	espaciosTotales <- 4
	seleccion <- 0
	Mientras seleccion <> 8 Hacer
		MostrarMenu
		Leer seleccion
		Segun seleccion Hacer
			
			1:
				libres <- 0
				ocupados <- 0
				Para filas <- 1 Hasta 2 Hacer
					Para columnas <- 1 Hasta 2 Hacer
						Si mapa[filas,columnas] == 0 Entonces
							libres <- libres + 1
						SiNo
							ocupados <- ocupados + 1
						FinSi
					FinPara
				FinPara
				Escribir "                 DISPONIBILIDAD DEL PARQUEADERO"
				Escribir "Cantidad total de espacios: ", espaciosTotales
				Escribir "Espacios libres: ", libres
				Escribir "Espacios ocupados: ", ocupados
				
			2:
				espacioEncontrado <- BuscarEspacioLibre(mapa)
				Si espacioEncontrado <> "LLENO" Entonces
					Escribir "                   REGISTRO DE INGRESO"
					Escribir "Hay espacios disponibles."
					Escribir "Primer espacio disponible recomendado: ", espacioEncontrado
					Escribir "Ingrese la placa del vehiculo:"
					Leer placa
					placaExiste <- Falso
					Para contador <- 1 Hasta 4 Hacer
						Si placas[contador] == placa Entonces
							placaExiste <- Verdadero
						FinSi
					FinPara
					Si placaExiste == Verdadero Entonces
						Escribir "              VEHICULO YA REGISTRADO"
						Escribir "La placa ", placa, " ya se encuentra en el parqueadero."
						Escribir "No es posible registrar nuevamente el vehiculo."
					SiNo
						Escribir "                 SELECCION DE ESPACIO"
						Escribir "Espacios disponibles para seleccion:"
						Escribir "A1 - A2"
						Escribir "B1 - B2"
						espacioValido <- Falso
						Repetir
							Escribir "Ingrese el identificador del espacio libre:"
							Leer espacioSeleccionado
							Si espacioSeleccionado == "A1" Entonces
								filas <- 1
								columnas <- 1
								posicionPlaca <- 1
							SiNo
								Si espacioSeleccionado == "A2" Entonces
									filas <- 1
									columnas <- 2
									posicionPlaca <- 2
								SiNo
									Si espacioSeleccionado == "B1" Entonces
										filas <- 2
										columnas <- 1
										posicionPlaca <- 3
									SiNo
										Si espacioSeleccionado == "B2" Entonces
											filas <- 2
											columnas <- 2
											posicionPlaca <- 4
										SiNo
											filas <- 0
											columnas <- 0
										FinSi
									FinSi
								FinSi
							FinSi
							Si filas == 0 Entonces
								Escribir "Espacio incorrecto. Ingrese A1, A2, B1 o B2."
							SiNo
								Si mapa[filas,columnas] == 1 Entonces
									Escribir "Ese espacio esta ocupado. Elija otro."
								SiNo
									espacioValido <- Verdadero
								FinSi
							FinSi
						Hasta Que espacioValido == Verdadero
						ingresoCorrecto <- Falso
						mapa[filas,columnas] <- 1
						placas[posicionPlaca] <- placa
						ingresoCorrecto <- Verdadero
						Escribir "              INGRESO REGISTRADO CORRECTAMENTE"
						Escribir "Placa: ", placa
						Escribir "Espacio ocupado: ", espacioSeleccionado
						Si ingresoCorrecto == Verdadero Entonces
							ocupados <- ocupados + 1
							Si contadorHistorial < 20 Entonces
								contadorHistorial <- contadorHistorial + 1
								tipoMovimiento[contadorHistorial] <- "INGRESO"
								historialPlaca[contadorHistorial] <- placa
								historialEspacio[contadorHistorial] <- espacioSeleccionado
							SiNo
								Escribir "Aviso: el historial esta lleno; el ingreso no se guardo en el historial."
							FinSi
						FinSi
						
					FinSi
				SiNo
					Escribir "                     PARQUEADERO LLENO"
					Escribir "No existen espacios disponibles en este momento."
					Escribir "No se puede registrar el ingreso del vehiculo."
				FinSi
				
			3:
				Escribir "                   REGISTRO DE SALIDA"
				Repetir
					Escribir "Ingrese el espacio que desea salirse:"
					Escribir "A1 - A2"
					Escribir "B1 - B2"
					Leer espacioSeleccionado
					Si espacioSeleccionado <> "A1" Y espacioSeleccionado <> "A2" Y espacioSeleccionado <> "B1" Y espacioSeleccionado <> "B2" Entonces
						Escribir "Espacio incorrecto. Intente nuevamente."
					FinSi
				Hasta Que espacioSeleccionado = "A1" O espacioSeleccionado = "A2" O espacioSeleccionado = "B1" O espacioSeleccionado = "B2"
				Si espacioSeleccionado == "A1" Entonces
					filas <- 1
					columnas <- 1
					posicionPlaca <- 1
				FinSi
				Si espacioSeleccionado == "A2" Entonces
					filas <- 1
					columnas <- 2
					posicionPlaca <- 2
				FinSi
				Si espacioSeleccionado == "B1" Entonces
					filas <- 2
					columnas <- 1
					posicionPlaca <- 3
				FinSi
				Si espacioSeleccionado == "B2" Entonces
					filas <- 2
					columnas <- 2
					posicionPlaca <- 4
				FinSi
				Si mapa[filas,columnas] == 1 Entonces
					Escribir "              SALIDA REGISTRADA CORRECTAMENTE"
					Escribir "Placa del vehiculo: ", placas[posicionPlaca]
					Escribir "Espacio liberado: ", espacioSeleccionado
					// Guardar movimiento antes de borrar la placa
					Si contadorHistorial < 20 Entonces
						contadorHistorial <- contadorHistorial + 1
						tipoMovimiento[contadorHistorial] <- "SALIDA"
						historialPlaca[contadorHistorial] <- placas[posicionPlaca]
						historialEspacio[contadorHistorial] <- espacioSeleccionado
					SiNo
						Escribir "Aviso: el historial esta lleno; la salida no se guardo en el historial."
					FinSi
					mapa[filas,columnas] <- 0
					placas[posicionPlaca] <- ""
					ocupados <- ocupados - 1
					Escribir "El espacio ", espacioSeleccionado, " ahora esta disponible."
				SiNo
					Escribir "                    ESPACIO LIBRE"
					Escribir "El espacio ", espacioSeleccionado, " ya se encuentra libre."
					Escribir "No existe un vehiculo para registrar su salida."
				FinSi
				
			4:
				Escribir "              CONSULTAR ESPACIO ESPECIFICO"
				Escribir "Posiciones del parqueadero:"
				Escribir "A1   A2"
				Escribir "B1   B2"
				Escribir "Ingrese el espacio que desea consultar:"
				Leer espacioSeleccionado
				espacioValido <- Verdadero
				Si espacioSeleccionado == "A1" Entonces
					filas <- 1
					columnas <- 1
					posicionPlaca <- 1
				SiNo
					Si espacioSeleccionado == "A2" Entonces
						filas <- 1
						columnas <- 2
						posicionPlaca <- 2
					SiNo
						Si espacioSeleccionado == "B1" Entonces
							filas <- 2
							columnas <- 1
							posicionPlaca <- 3
						SiNo
							Si espacioSeleccionado == "B2" Entonces
								filas <- 2
								columnas <- 2
								posicionPlaca <- 4
							SiNo
								espacioValido <- Falso
							FinSi
						FinSi
					FinSi
				FinSi
				Si espacioValido == Verdadero Entonces
					Escribir "Espacio consultado: ", espacioSeleccionado
					Si mapa[filas,columnas] == 0 Entonces
						Escribir "Estado: LIBRE (0)"
					SiNo
						Escribir "Estado: OCUPADO (1)"
						Escribir "Placa registrada: ", placas[posicionPlaca]
					FinSi
				SiNo
					Escribir "              ESPACIO NO VALIDO"
					Escribir "El espacio ingresado no existe."
					Escribir "Ingrese A1, A2, B1 o B2."
				FinSi				
			5:
				MostrarMapa(mapa)
				
			6:
				ocupados <- 0
				
				Para filas <- 1 Hasta 2 Hacer
					Para columnas <- 1 Hasta 2 Hacer
						
						Si mapa[filas,columnas] == 1 Entonces
							ocupados <- ocupados + 1
						FinSi
						
					FinPara
				FinPara
				
				porcentajeOcupacion <- CalcularPorcentaje(ocupados, espaciosTotales)
				
				Escribir "                 PORCENTAJE DE OCUPACION"
				Escribir "Espacios ocupados: ", ocupados, " de ", espaciosTotales
				Escribir "Porcentaje de ocupacion: ", porcentajeOcupacion, "%"
				
			7:
				Escribir "                  HISTORIAL DE MOVIMIENTOS"
				Si contadorHistorial == 0 Entonces
					Escribir "No existen movimientos registrados."
				SiNo
					Para contador <- 1 Hasta contadorHistorial Hacer
						Escribir "Movimiento #", contador
						Escribir "Tipo: ", tipoMovimiento[contador]
						Escribir "Placa: ", historialPlaca[contador]
						Escribir "Espacio: ", historialEspacio[contador]
					FinPara
				FinSi
				
			8:
				Escribir "                 CERRANDO SISTEMA"
				Escribir "Gracias por utilizar el Sistema de Parqueadero La Piazza."
				Escribir "Programa finalizado correctamente."
				
			De Otro Modo:
				Escribir "Opcion incorrecta."
				Escribir "Seleccione una opcion valida del 1 al 8."
				
		FinSegun
	FinMientras
FinAlgoritmo


// 2. Registrar ingreso de vehiculo.
Funcion espacioEncontrado <- BuscarEspacioLibre(mapa)
	Definir filas, columnas Como Entero
	Definir encontrado Como Logico
	filas <- 1
	columnas <- 1
	encontrado <- Falso
	espacioEncontrado <- "LLENO"
	Mientras encontrado == Falso Y filas <= 2 Hacer
		Si mapa[filas,columnas] == 0 Entonces
			encontrado <- Verdadero
		SiNo
			Si columnas < 2 Entonces
				columnas <- columnas + 1
			SiNo
				columnas <- 1
				filas <- filas + 1
			FinSi
		FinSi
	FinMientras
	Si encontrado == Verdadero Entonces
		Si filas == 1 Y columnas == 1 Entonces
			espacioEncontrado <- "A1"
		FinSi
		Si filas == 1 Y columnas == 2 Entonces
			espacioEncontrado <- "A2"
		FinSi
		Si filas == 2 Y columnas == 1 Entonces
			espacioEncontrado <- "B1"
		FinSi
		Si filas == 2 Y columnas == 2 Entonces
			espacioEncontrado <- "B2"
		FinSi
	FinSi
FinFuncion

// 5. Visualizar mapa del parqueadero.
SubProceso MostrarMapa(mapa)
	Definir filas, columnas Como Entero
	Escribir "               MAPA DEL PARQUEADERO"
	Escribir "0 = LIBRE"
	Escribir "1 = OCUPADO"
	Escribir ""
	Escribir "Posiciones:"
	Escribir "A1   A2"
	Escribir "B1   B2"
	Escribir ""
	Escribir "Estados:"
	Para filas <- 1 Hasta 2 Hacer
		Para columnas <- 1 Hasta 2 Hacer
			Escribir Sin Saltar mapa[filas,columnas], "    "
		FinPara
		Escribir ""
	FinPara
FinSubProceso
// 6. Calcular porcentaje de ocupacion.
Funcion porcentaje <- CalcularPorcentaje(ocupados, espaciosTotales)
	porcentaje <- (ocupados / espaciosTotales) * 100
FinFuncion
# ParkSense 32

Sistema de estacionamiento inteligente basado en ESP32.

## Estructura del Proyecto

```text
ParkSense-32/
├── Electronica/
│   └── esp32_smart_parking.ino   # Firmware ESP32 (sensores HC-SR04, IR, servos SG90, LCD I2C y WiFi)
├── Java/
│   └── ParkSense32.java          # Implementación algorítmica orientada a objetos en Java
├── PSeInt/
│   └── pseudocodigo.psc          # Modelado inicial y pseudocódigo en PSeInt
├── data/
│   ├── config.json               # Configuración del sistema
│   └── datos.json                # Persistencia de estado de plazas y movimientos
├── public/
│   ├── assets/
│   │   └── images/               # Fotografías del prototipo, componentes, diseño y equipo
│   ├── index.html                # Interfaz web (Modo Público, Kiosco y Panel Admin)
│   ├── app.js                    # Lógica del frontend y comunicación con la API
│   ├── styles.css                # Estilos principales del sistema
│   ├── public-redesign.css       # Estilos de la vista pública
│   ├── suspension.html           # Vista de suspensión/mantenimiento
│   └── logo.svg                  # Ícono vectorial de la aplicación
├── server.js                     # Servidor backend Node.js / Express y API REST
├── package.json                  # Dependencias y scripts de Node.js
├── config.json                   # Configuración local del servidor
└── datos.json                    # Registro local de datos
```

## Integrantes

- **Líder:** Pablo

{
  "usuario": "cristhian",
  "password": "admin123",
  "pinKiosco": "1234"
}

{
  "usuario": "cristhian",
  "password": "admin123",
  "pinKiosco": "1234"
}

{
  "espacios": [
    {
      "id": 1,
      "codigo": "A1",
      "ocupada": false,
      "estado": "disponible",
      "vehiculo": null,
      "distanciaHardware": 25.4
    },
    {
      "id": 2,
      "codigo": "A2",
      "ocupada": false,
      "estado": "disponible",
      "vehiculo": null,
      "distanciaHardware": 8.1
    },
    {
      "id": 3,
      "codigo": "B1",
      "ocupada": false,
      "estado": "disponible",
      "vehiculo": null,
      "distanciaHardware": -1
    },
    {
      "id": 4,
      "codigo": "B2",
      "ocupada": false,
      "estado": "disponible",
      "vehiculo": null,
      "distanciaHardware": 291.7
    }
  ],
  "movimientos": [
    {
      "id": "MOV-0128",
      "tipo": "ADMIN_LIBERAR",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "27/11/2026, 03:49:07",
      "timestamp": 1795769347632,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0127",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "27/11/2026, 01:04:13",
      "timestamp": 1795759453887,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0126",
      "tipo": "ADMIN_LIBERAR",
      "placa": "SIN-PLACA",
      "espacio": "A2",
      "espacioId": 2,
      "fechaHora": "26/11/2026, 10:26:28",
      "timestamp": 1795706788542,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: 09673724"
    },
    {
      "id": "MOV-0125",
      "tipo": "ADMIN_LIBERAR",
      "placa": "SENSOR-HW",
      "espacio": "A2",
      "espacioId": 2,
      "fechaHora": "26/11/2026, 10:26:18",
      "timestamp": 1795706778683,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0124",
      "tipo": "ADMIN_LIBERAR",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 23:53:44",
      "timestamp": 1795668824402,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0123",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 13:17:05",
      "timestamp": 1795630625612,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0122",
      "movimientoEntradaId": "MOV-0121",
      "tipo": "SALIDA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "horaIngreso": "25/11/2026, 13:03:03",
      "fechaHora": "25/11/2026, 13:03:38",
      "timestamp": 1795629818119,
      "tiempoEstanciaMinutos": 1,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Salida confirmada por autoservicio. Tiempo de estancia: 1 min."
    },
    {
      "id": "MOV-0121",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 13:03:03",
      "timestamp": 1795629784012,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0120",
      "tipo": "ADMIN_LIBERAR",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 11:58:30",
      "timestamp": 1795625910587,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0119",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 11:26:32",
      "timestamp": 1795623992521,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0118",
      "tipo": "ADMIN_LIBERAR",
      "placa": "ABC-4321",
      "espacio": "B2",
      "espacioId": 4,
      "fechaHora": "25/11/2026, 08:10:39",
      "timestamp": 1795612239748,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0117",
      "tipo": "ADMIN_LIBERAR",
      "placa": "ABC-1232",
      "espacio": "B1",
      "espacioId": 3,
      "fechaHora": "25/11/2026, 08:10:36",
      "timestamp": 1795612236293,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0116",
      "tipo": "ADMIN_LIBERAR",
      "placa": "ABC-1433",
      "espacio": "A2",
      "espacioId": 2,
      "fechaHora": "25/11/2026, 08:10:19",
      "timestamp": 1795612219088,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0115",
      "movimientoEntradaId": "MOV-0111",
      "tipo": "SALIDA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "horaIngreso": "25/11/2026, 08:06:21",
      "fechaHora": "25/11/2026, 08:09:49",
      "timestamp": 1795612189290,
      "tiempoEstanciaMinutos": 3,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Salida confirmada por autoservicio. Tiempo de estancia: 3 min."
    },
    {
      "id": "MOV-0114",
      "tipo": "ENTRADA",
      "placa": "ABC-4321",
      "espacio": "B2",
      "espacioId": 4,
      "fechaHora": "25/11/2026, 08:09:37",
      "timestamp": 1795612177265,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0113",
      "tipo": "ENTRADA",
      "placa": "ABC-1433",
      "espacio": "A2",
      "espacioId": 2,
      "fechaHora": "25/11/2026, 08:09:19",
      "timestamp": 1795612159270,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0112",
      "tipo": "ENTRADA",
      "placa": "ABC-1232",
      "espacio": "B1",
      "espacioId": 3,
      "fechaHora": "25/11/2026, 08:08:55",
      "timestamp": 1795612135904,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0111",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 08:06:21",
      "timestamp": 1795611981968,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0110",
      "tipo": "ENTRADA",
      "placa": "ABC-2134",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 02:46:56",
      "timestamp": 1795592816709,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0109",
      "movimientoEntradaId": "MOV-0108",
      "tipo": "SALIDA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "horaIngreso": "25/11/2026, 02:46:20",
      "fechaHora": "25/11/2026, 02:46:35",
      "timestamp": 1795592795415,
      "tiempoEstanciaMinutos": 1,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Salida confirmada por autoservicio. Tiempo de estancia: 1 min."
    },
    {
      "id": "MOV-0108",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 02:46:20",
      "timestamp": 1795592780613,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0107",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 02:45:53",
      "timestamp": 1795592753009,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0106",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 02:43:37",
      "timestamp": 1795592617585,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0105",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 02:31:56",
      "timestamp": 1795591916498,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0104",
      "tipo": "ADMIN_LIBERAR",
      "placa": "DEF-0003",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 20:54:11",
      "timestamp": 1795571651508,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0103",
      "tipo": "ADMIN_LIBERAR",
      "placa": "DEF-0004",
      "espacio": "E4",
      "espacioId": 4,
      "fechaHora": "24/11/2026, 20:54:08",
      "timestamp": 1795571648543,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0102",
      "movimientoEntradaId": "MOV-0101",
      "tipo": "SALIDA",
      "placa": "TEST-9999",
      "espacio": "E1",
      "espacioId": 1,
      "horaIngreso": "24/11/2026, 20:24:21",
      "fechaHora": "24/11/2026, 20:24:21",
      "timestamp": 1795569861366,
      "tiempoEstanciaMinutos": 1,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Salida confirmada por autoservicio. Tiempo de estancia: 1 min."
    },
    {
      "id": "MOV-0101",
      "tipo": "ENTRADA",
      "placa": "TEST-9999",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 20:24:21",
      "timestamp": 1795569861358,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "1795550510569",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 15:01:50",
      "timestamp": 1795550510440,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795550511324",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 15:01:50",
      "timestamp": 1795550510440,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795541526887",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E4",
      "espacioId": 4,
      "fechaHora": "24/11/2026, 12:32:06",
      "timestamp": 1795541526725,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795541527163",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 12:32:06",
      "timestamp": 1795541526725,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795541523350",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 12:32:02",
      "timestamp": 1795541522517,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502577997",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:42:57",
      "timestamp": 1795502577453,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502216670",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:36:55",
      "timestamp": 1795502215986,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502204371",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:36:44",
      "timestamp": 1795502204086,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502097545",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:34:57",
      "timestamp": 1795502097214,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502079704",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:34:38",
      "timestamp": 1795502078894,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502068190",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:34:28",
      "timestamp": 1795502068083,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502062854",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:34:22",
      "timestamp": 1795502062678,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502055144",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:34:14",
      "timestamp": 1795502054418,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502035534",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:33:55",
      "timestamp": 1795502035289,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501647863",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:27:26",
      "timestamp": 1795501646980,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501599842",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:26:39",
      "timestamp": 1795501599724,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501562313",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E4",
      "espacioId": 4,
      "fechaHora": "24/11/2026, 01:26:01",
      "timestamp": 1795501561583,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501477792",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 01:24:37",
      "timestamp": 1795501477181,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501474920",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E4",
      "espacioId": 4,
      "fechaHora": "24/11/2026, 01:24:34",
      "timestamp": 1795501474556,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501474948",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 01:24:34",
      "timestamp": 1795501474556,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501466983",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:24:26",
      "timestamp": 1795501466817,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501454379",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:24:13",
      "timestamp": 1795501453719,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501391986",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:23:11",
      "timestamp": 1795501391869,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501350260",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:22:29",
      "timestamp": 1795501349544,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501347931",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:22:26",
      "timestamp": 1795501346947,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501345293",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:22:24",
      "timestamp": 1795501344359,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501318366",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:21:57",
      "timestamp": 1795501317950,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501297128",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:21:37",
      "timestamp": 1795501297101,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501271028",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:21:10",
      "timestamp": 1795501270494,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501242360",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:41",
      "timestamp": 1795501241648,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501239145",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:38",
      "timestamp": 1795501238908,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501234072",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:33",
      "timestamp": 1795501233748,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501231775",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:31",
      "timestamp": 1795501231203,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501228890",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:28",
      "timestamp": 1795501228641,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501226209",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:26",
      "timestamp": 1795501226143,
      "estado": "HISTÓRICO"
    }
  ],
  "contadorMovimientos": 128,
  "barreras": {
    "entrada": "abierta",
    "salida": "cerrada"
  },
  "estadisticas": {
    "totalIngresos": 42,
    "totalSalidas": 31,
    "picoOcupacion": 4
  },
  "incidencias": [
    {
      "id": 1795633376312,
      "fechaHora": "25/11/2026, 14:02:56",
      "tipo": "LLAMADA_OPERADOR",
      "mensaje": "Conductor solicita asistencia inmediata",
      "placa": "N/A",
      "estado": "PENDIENTE"
    },
    {
      "id": 1795629887755,
      "fechaHora": "25/11/2026, 13:04:47",
      "tipo": "BARRERA_BLOQUEADA",
      "mensaje": "Reporte enviado desde kiosco - Tipo: BARRERA_BLOQUEADA",
      "placa": "N/A",
      "estado": "PENDIENTE"
    },
    {
      "id": 1795624063591,
      "fechaHora": "25/11/2026, 11:27:43",
      "tipo": "LLAMADA_OPERADOR",
      "mensaje": "Conductor solicita asistencia inmediata",
      "placa": "N/A",
      "estado": "PENDIENTE"
    },
    {
      "id": 1795571627572,
      "fechaHora": "24/11/2026, 20:53:47",
      "tipo": "BARRERA_BLOQUEADA",
      "mensaje": "Reporte enviado desde kiosco - Tipo: BARRERA_BLOQUEADA",
      "placa": "N/A",
      "estado": "PENDIENTE"
    }
  ],
  "ultimaActualizacion": "2026-11-27T08:49:07.633Z"
}
{
  "espacios": [
    {
      "id": 1,
      "codigo": "A1",
      "ocupada": false,
      "estado": "disponible",
      "vehiculo": null,
      "distanciaHardware": 25.4
    },
    {
      "id": 2,
      "codigo": "A2",
      "ocupada": false,
      "estado": "disponible",
      "vehiculo": null,
      "distanciaHardware": 8.1
    },
    {
      "id": 3,
      "codigo": "B1",
      "ocupada": false,
      "estado": "disponible",
      "vehiculo": null,
      "distanciaHardware": -1
    },
    {
      "id": 4,
      "codigo": "B2",
      "ocupada": false,
      "estado": "disponible",
      "vehiculo": null,
      "distanciaHardware": 291.7
    }
  ],
  "movimientos": [
    {
      "id": "MOV-0126",
      "tipo": "ADMIN_LIBERAR",
      "placa": "SIN-PLACA",
      "espacio": "A2",
      "espacioId": 2,
      "fechaHora": "26/11/2026, 10:26:28",
      "timestamp": 1795706788542,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: 09673724"
    },
    {
      "id": "MOV-0125",
      "tipo": "ADMIN_LIBERAR",
      "placa": "SENSOR-HW",
      "espacio": "A2",
      "espacioId": 2,
      "fechaHora": "26/11/2026, 10:26:18",
      "timestamp": 1795706778683,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0124",
      "tipo": "ADMIN_LIBERAR",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 23:53:44",
      "timestamp": 1795668824402,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0123",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 13:17:05",
      "timestamp": 1795630625612,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0122",
      "movimientoEntradaId": "MOV-0121",
      "tipo": "SALIDA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "horaIngreso": "25/11/2026, 13:03:03",
      "fechaHora": "25/11/2026, 13:03:38",
      "timestamp": 1795629818119,
      "tiempoEstanciaMinutos": 1,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Salida confirmada por autoservicio. Tiempo de estancia: 1 min."
    },
    {
      "id": "MOV-0121",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 13:03:03",
      "timestamp": 1795629784012,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0120",
      "tipo": "ADMIN_LIBERAR",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 11:58:30",
      "timestamp": 1795625910587,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0119",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 11:26:32",
      "timestamp": 1795623992521,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0118",
      "tipo": "ADMIN_LIBERAR",
      "placa": "ABC-4321",
      "espacio": "B2",
      "espacioId": 4,
      "fechaHora": "25/11/2026, 08:10:39",
      "timestamp": 1795612239748,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0117",
      "tipo": "ADMIN_LIBERAR",
      "placa": "ABC-1232",
      "espacio": "B1",
      "espacioId": 3,
      "fechaHora": "25/11/2026, 08:10:36",
      "timestamp": 1795612236293,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0116",
      "tipo": "ADMIN_LIBERAR",
      "placa": "ABC-1433",
      "espacio": "A2",
      "espacioId": 2,
      "fechaHora": "25/11/2026, 08:10:19",
      "timestamp": 1795612219088,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0115",
      "movimientoEntradaId": "MOV-0111",
      "tipo": "SALIDA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "horaIngreso": "25/11/2026, 08:06:21",
      "fechaHora": "25/11/2026, 08:09:49",
      "timestamp": 1795612189290,
      "tiempoEstanciaMinutos": 3,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Salida confirmada por autoservicio. Tiempo de estancia: 3 min."
    },
    {
      "id": "MOV-0114",
      "tipo": "ENTRADA",
      "placa": "ABC-4321",
      "espacio": "B2",
      "espacioId": 4,
      "fechaHora": "25/11/2026, 08:09:37",
      "timestamp": 1795612177265,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0113",
      "tipo": "ENTRADA",
      "placa": "ABC-1433",
      "espacio": "A2",
      "espacioId": 2,
      "fechaHora": "25/11/2026, 08:09:19",
      "timestamp": 1795612159270,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0112",
      "tipo": "ENTRADA",
      "placa": "ABC-1232",
      "espacio": "B1",
      "espacioId": 3,
      "fechaHora": "25/11/2026, 08:08:55",
      "timestamp": 1795612135904,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0111",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 08:06:21",
      "timestamp": 1795611981968,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0110",
      "tipo": "ENTRADA",
      "placa": "ABC-2134",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 02:46:56",
      "timestamp": 1795592816709,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0109",
      "movimientoEntradaId": "MOV-0108",
      "tipo": "SALIDA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "horaIngreso": "25/11/2026, 02:46:20",
      "fechaHora": "25/11/2026, 02:46:35",
      "timestamp": 1795592795415,
      "tiempoEstanciaMinutos": 1,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Salida confirmada por autoservicio. Tiempo de estancia: 1 min."
    },
    {
      "id": "MOV-0108",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 02:46:20",
      "timestamp": 1795592780613,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0107",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 02:45:53",
      "timestamp": 1795592753009,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0106",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 02:43:37",
      "timestamp": 1795592617585,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0105",
      "tipo": "ENTRADA",
      "placa": "ABC-1234",
      "espacio": "A1",
      "espacioId": 1,
      "fechaHora": "25/11/2026, 02:31:56",
      "timestamp": 1795591916498,
      "estado": "ACTIVO",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "MOV-0104",
      "tipo": "ADMIN_LIBERAR",
      "placa": "DEF-0003",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 20:54:11",
      "timestamp": 1795571651508,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0103",
      "tipo": "ADMIN_LIBERAR",
      "placa": "DEF-0004",
      "espacio": "E4",
      "espacioId": 4,
      "fechaHora": "24/11/2026, 20:54:08",
      "timestamp": 1795571648543,
      "estado": "CORREGIDO",
      "notas": "Liberación administrativa forzada: Liberado por administrador"
    },
    {
      "id": "MOV-0102",
      "movimientoEntradaId": "MOV-0101",
      "tipo": "SALIDA",
      "placa": "TEST-9999",
      "espacio": "E1",
      "espacioId": 1,
      "horaIngreso": "24/11/2026, 20:24:21",
      "fechaHora": "24/11/2026, 20:24:21",
      "timestamp": 1795569861366,
      "tiempoEstanciaMinutos": 1,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Salida confirmada por autoservicio. Tiempo de estancia: 1 min."
    },
    {
      "id": "MOV-0101",
      "tipo": "ENTRADA",
      "placa": "TEST-9999",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 20:24:21",
      "timestamp": 1795569861358,
      "estado": "SALIDA_REGISTRADA",
      "notas": "Entrada registrada mediante autoservicio de estacionamiento"
    },
    {
      "id": "1795550510569",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 15:01:50",
      "timestamp": 1795550510440,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795550511324",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 15:01:50",
      "timestamp": 1795550510440,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795541526887",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E4",
      "espacioId": 4,
      "fechaHora": "24/11/2026, 12:32:06",
      "timestamp": 1795541526725,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795541527163",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 12:32:06",
      "timestamp": 1795541526725,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795541523350",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 12:32:02",
      "timestamp": 1795541522517,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502577997",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:42:57",
      "timestamp": 1795502577453,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502216670",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:36:55",
      "timestamp": 1795502215986,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502204371",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:36:44",
      "timestamp": 1795502204086,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502097545",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:34:57",
      "timestamp": 1795502097214,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502079704",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:34:38",
      "timestamp": 1795502078894,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502068190",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:34:28",
      "timestamp": 1795502068083,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502062854",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:34:22",
      "timestamp": 1795502062678,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502055144",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:34:14",
      "timestamp": 1795502054418,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795502035534",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:33:55",
      "timestamp": 1795502035289,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501647863",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:27:26",
      "timestamp": 1795501646980,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501599842",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:26:39",
      "timestamp": 1795501599724,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501562313",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E4",
      "espacioId": 4,
      "fechaHora": "24/11/2026, 01:26:01",
      "timestamp": 1795501561583,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501477792",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 01:24:37",
      "timestamp": 1795501477181,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501474920",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E4",
      "espacioId": 4,
      "fechaHora": "24/11/2026, 01:24:34",
      "timestamp": 1795501474556,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501474948",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E3",
      "espacioId": 3,
      "fechaHora": "24/11/2026, 01:24:34",
      "timestamp": 1795501474556,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501466983",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:24:26",
      "timestamp": 1795501466817,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501454379",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:24:13",
      "timestamp": 1795501453719,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501391986",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:23:11",
      "timestamp": 1795501391869,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501350260",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:22:29",
      "timestamp": 1795501349544,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501347931",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:22:26",
      "timestamp": 1795501346947,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501345293",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:22:24",
      "timestamp": 1795501344359,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501318366",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:21:57",
      "timestamp": 1795501317950,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501297128",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:21:37",
      "timestamp": 1795501297101,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501271028",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:21:10",
      "timestamp": 1795501270494,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501242360",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:41",
      "timestamp": 1795501241648,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501239145",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:38",
      "timestamp": 1795501238908,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501234072",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:33",
      "timestamp": 1795501233748,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501231775",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:31",
      "timestamp": 1795501231203,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501228890",
      "tipo": "ENTRADA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:28",
      "timestamp": 1795501228641,
      "estado": "HISTÓRICO"
    },
    {
      "id": "1795501226209",
      "tipo": "SALIDA",
      "placa": "DESC-000",
      "espacio": "E1",
      "espacioId": 1,
      "fechaHora": "24/11/2026, 01:20:26",
      "timestamp": 1795501226143,
      "estado": "HISTÓRICO"
    }
  ],
  "contadorMovimientos": 126,
  "barreras": {
    "entrada": "cerrada",
    "salida": "cerrada"
  },
  "estadisticas": {
    "totalIngresos": 41,
    "totalSalidas": 31,
    "picoOcupacion": 4
  },
  "incidencias": [
    {
      "id": 1795633376312,
      "fechaHora": "25/11/2026, 14:02:56",
      "tipo": "LLAMADA_OPERADOR",
      "mensaje": "Conductor solicita asistencia inmediata",
      "placa": "N/A",
      "estado": "PENDIENTE"
    },
    {
      "id": 1795629887755,
      "fechaHora": "25/11/2026, 13:04:47",
      "tipo": "BARRERA_BLOQUEADA",
      "mensaje": "Reporte enviado desde kiosco - Tipo: BARRERA_BLOQUEADA",
      "placa": "N/A",
      "estado": "PENDIENTE"
    },
    {
      "id": 1795624063591,
      "fechaHora": "25/11/2026, 11:27:43",
      "tipo": "LLAMADA_OPERADOR",
      "mensaje": "Conductor solicita asistencia inmediata",
      "placa": "N/A",
      "estado": "PENDIENTE"
    },
    {
      "id": 1795571627572,
      "fechaHora": "24/11/2026, 20:53:47",
      "tipo": "BARRERA_BLOQUEADA",
      "mensaje": "Reporte enviado desde kiosco - Tipo: BARRERA_BLOQUEADA",
      "placa": "N/A",
      "estado": "PENDIENTE"
    }
  ],
  "ultimaActualizacion": "2026-11-26T15:26:28.543Z"
}
{
  "name": "smart-parking-la-piazza",
  "version": "1.0.0",
  "lockfileVersion": 3,
  "requires": true,
  "packages": {
    "": {
      "name": "smart-parking-la-piazza",
      "version": "1.0.0",
      "license": "ISC",
      "dependencies": {
        "cors": "^2.8.5",
        "express": "^4.19.2"
      }
    },
    "node_modules/accepts": {
      "version": "1.3.8",
      "resolved": "https://registry.npmjs.org/accepts/-/accepts-1.3.8.tgz",
      "integrity": "sha512-PYAthTa2m2VKxuvSD3DPC/Gy+U+sOA1LAuT8mkmRuvw+NACSaeXEQ+NHcVF7rONl6qcaxV3Uuemwawk+7+SJLw==",
      "license": "MIT",
      "dependencies": {
        "mime-types": "~2.1.34",
        "negotiator": "0.6.3"
      },
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/array-flatten": {
      "version": "1.1.1",
      "resolved": "https://registry.npmjs.org/array-flatten/-/array-flatten-1.1.1.tgz",
      "integrity": "sha512-PCVAQswWemu6UdxsDFFX/+gVeYqKAod3D3UVm91jHwynguOwAvYPhx8nNlM++NqRcK6CxxpUafjmhIdKiHibqg==",
      "license": "MIT"
    },
    "node_modules/body-parser": {
      "version": "1.20.9",
      "resolved": "https://registry.npmjs.org/body-parser/-/body-parser-1.20.9.tgz",
      "integrity": "sha512-FISIQxV5u91Y9gvuFq3q/tA/qTqLJn3AhRcEvyozyhJTh5OBFFtv827AdHU7Rbyct4r+Ba1/99oFa1Y3yuFsdw==",
      "license": "MIT",
      "dependencies": {
        "bytes": "~3.1.2",
        "content-type": "~1.0.5",
        "debug": "2.6.9",
        "depd": "2.0.0",
        "destroy": "~1.2.0",
        "http-errors": "~2.0.1",
        "iconv-lite": "~0.4.24",
        "on-finished": "~2.4.1",
        "qs": "~6.16.0",
        "raw-body": "~2.5.3",
        "type-is": "~1.6.18",
        "unpipe": "~1.0.0"
      },
      "engines": {
        "node": ">= 0.8",
        "npm": "1.2.8000 || >= 1.4.16"
      }
    },
    "node_modules/bytes": {
      "version": "3.1.2",
      "resolved": "https://registry.npmjs.org/bytes/-/bytes-3.1.2.tgz",
      "integrity": "sha512-/Nf7TyzTx6S3yRJObOAV7956r8cr2+Oj8AC5dt8wSP3BQAoeX58NoHyCU8P8zGkNXStjTSi6fzO6F0pBdcYbEg==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.8"
      }
    },
    "node_modules/call-bind-apply-helpers": {
      "version": "1.0.2",
      "resolved": "https://registry.npmjs.org/call-bind-apply-helpers/-/call-bind-apply-helpers-1.0.2.tgz",
      "integrity": "sha512-Sp1ablJ0ivDkSzjcaJdxEunN5/XvksFJ2sMBFfq6x0ryhQV/2b/KwFe21cMpmHtPOSij8K99/wSfoEuTObmuMQ==",
      "license": "MIT",
      "dependencies": {
        "es-errors": "^1.3.0",
        "function-bind": "^1.1.2"
      },
      "engines": {
        "node": ">= 0.4"
      }
    },
    "node_modules/call-bound": {
      "version": "1.0.4",
      "resolved": "https://registry.npmjs.org/call-bound/-/call-bound-1.0.4.tgz",
      "integrity": "sha512-+ys997U96po4Kx/ABpBCqhA9EuxJaQWDQg7295H4hBphv3IZg0boBKuwYpt4YXp6MZ5AmZQnU/tyMTlRpaSejg==",
      "license": "MIT",
      "dependencies": {
        "call-bind-apply-helpers": "^1.0.2",
        "get-intrinsic": "^1.3.0"
      },
      "engines": {
        "node": ">= 0.4"
      },
      "funding": {
        "url": "https://github.com/sponsors/ljharb"
      }
    },
    "node_modules/content-disposition": {
      "version": "0.5.4",
      "resolved": "https://registry.npmjs.org/content-disposition/-/content-disposition-0.5.4.tgz",
      "integrity": "sha512-FveZTNuGw04cxlAiWbzi6zTAL/lhehaWbTtgluJh4/E95DqMwTmha3KZN1aAWA8cFIhHzMZUvLevkw5Rqk+tSQ==",
      "license": "MIT",
      "dependencies": {
        "safe-buffer": "5.2.1"
      },
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/content-type": {
      "version": "1.0.5",
      "resolved": "https://registry.npmjs.org/content-type/-/content-type-1.0.5.tgz",
      "integrity": "sha512-nTjqfcBFEipKdXCv4YDQWCfmcLZKm81ldF0pAopTvyrFGVbcR6P/VAAd5G7N+0tTr8QqiU0tFadD6FK4NtJwOA==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/cookie": {
      "version": "0.7.2",
      "resolved": "https://registry.npmjs.org/cookie/-/cookie-0.7.2.tgz",
      "integrity": "sha512-yki5XnKuf750l50uGTllt6kKILY4nQ1eNIQatoXEByZ5dWgnKqbnqmTrBE5B4N7lrMJKQ2ytWMiTO2o0v6Ew/w==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/cookie-signature": {
      "version": "1.0.7",
      "resolved": "https://registry.npmjs.org/cookie-signature/-/cookie-signature-1.0.7.tgz",
      "integrity": "sha512-NXdYc3dLr47pBkpUCHtKSwIOQXLVn8dZEuywboCOJY/osA0wFSLlSawr3KN8qXJEyX66FcONTH8EIlVuK0yyFA==",
      "license": "MIT"
    },
    "node_modules/cors": {
      "version": "2.8.6",
      "resolved": "https://registry.npmjs.org/cors/-/cors-2.8.6.tgz",
      "integrity": "sha512-tJtZBBHA6vjIAaF6EnIaq6laBBP9aq/Y3ouVJjEfoHbRBcHBAHYcMh/w8LDrk2PvIMMq8gmopa5D4V8RmbrxGw==",
      "license": "MIT",
      "dependencies": {
        "object-assign": "^4",
        "vary": "^1"
      },
      "engines": {
        "node": ">= 0.10"
      },
      "funding": {
        "type": "opencollective",
        "url": "https://opencollective.com/express"
      }
    },
    "node_modules/debug": {
      "version": "2.6.9",
      "resolved": "https://registry.npmjs.org/debug/-/debug-2.6.9.tgz",
      "integrity": "sha512-bC7ElrdJaJnPbAP+1EotYvqZsb3ecl5wi6Bfi6BJTUcNowp6cvspg0jXznRTKDjm/E7AdgFBVeAPVMNcKGsHMA==",
      "license": "MIT",
      "dependencies": {
        "ms": "2.0.0"
      }
    },
    "node_modules/depd": {
      "version": "2.0.0",
      "resolved": "https://registry.npmjs.org/depd/-/depd-2.0.0.tgz",
      "integrity": "sha512-g7nH6P6dyDioJogAAGprGpCtVImJhpPk/roCzdb3fIh61/s/nPsfR6onyMwkCAR/OlC3yBC0lESvUoQEAssIrw==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.8"
      }
    },
    "node_modules/destroy": {
      "version": "1.2.0",
      "resolved": "https://registry.npmjs.org/destroy/-/destroy-1.2.0.tgz",
      "integrity": "sha512-2sJGJTaXIIaR1w4iJSNoN0hnMY7Gpc/n8D4qSCJw8QqFWXf7cuAgnEHxBpweaVcPevC2l3KpjYCx3NypQQgaJg==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.8",
        "npm": "1.2.8000 || >= 1.4.16"
      }
    },
    "node_modules/dunder-proto": {
      "version": "1.0.1",
      "resolved": "https://registry.npmjs.org/dunder-proto/-/dunder-proto-1.0.1.tgz",
      "integrity": "sha512-KIN/nDJBQRcXw0MLVhZE9iQHmG68qAVIBg9CqmUYjmQIhgij9U5MFvrqkUL5FbtyyzZuOeOt0zdeRe4UY7ct+A==",
      "license": "MIT",
      "dependencies": {
        "call-bind-apply-helpers": "^1.0.1",
        "es-errors": "^1.3.0",
        "gopd": "^1.2.0"
      },
      "engines": {
        "node": ">= 0.4"
      }
    },
    "node_modules/ee-first": {
      "version": "1.1.1",
      "resolved": "https://registry.npmjs.org/ee-first/-/ee-first-1.1.1.tgz",
      "integrity": "sha512-WMwm9LhRUo+WUaRN+vRuETqG89IgZphVSNkdFgeb6sS/E4OrDIN7t48CAewSHXc6C8lefD8KKfr5vY61brQlow==",
      "license": "MIT"
    },
    "node_modules/encodeurl": {
      "version": "2.0.3",
      "resolved": "https://registry.npmjs.org/encodeurl/-/encodeurl-2.0.3.tgz",
      "integrity": "sha512-mIteYONiEfc4xWf2F1WXovh1c8npzS00vNeiUPdwFF+QlVJni+gNvpQltLMQhob8rew/bWWc/bGTuUr0EUGt0w==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.8"
      },
      "funding": {
        "type": "opencollective",
        "url": "https://opencollective.com/express"
      }
    },
    "node_modules/es-define-property": {
      "version": "1.0.1",
      "resolved": "https://registry.npmjs.org/es-define-property/-/es-define-property-1.0.1.tgz",
      "integrity": "sha512-e3nRfgfUZ4rNGL232gUgX06QNyyez04KdjFrF+LTRoOXmrOgFKDg4BCdsjW8EnT69eqdYGmRpJwiPVYNrCaW3g==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.4"
      }
    },
    "node_modules/es-errors": {
      "version": "1.3.0",
      "resolved": "https://registry.npmjs.org/es-errors/-/es-errors-1.3.0.tgz",
      "integrity": "sha512-Zf5H2Kxt2xjTvbJvP2ZWLEICxA6j+hAmMzIlypy4xcBg1vKVnx89Wy0GbS+kf5cwCVFFzdCFh2XSCFNULS6csw==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.4"
      }
    },
    "node_modules/es-object-atoms": {
      "version": "1.1.2",
      "resolved": "https://registry.npmjs.org/es-object-atoms/-/es-object-atoms-1.1.2.tgz",
      "integrity": "sha512-HWcBoN6NileqtSydK2FqHbS/LoDd2pqrnQHLyJzBj4kOp/ky2MWMN694xOfkK8/SnUsW2DH7EfyVlydKCsm1Zw==",
      "license": "MIT",
      "dependencies": {
        "es-errors": "^1.3.0"
      },
      "engines": {
        "node": ">= 0.4"
      }
    },
    "node_modules/escape-html": {
      "version": "1.0.3",
      "resolved": "https://registry.npmjs.org/escape-html/-/escape-html-1.0.3.tgz",
      "integrity": "sha512-NiSupZ4OeuGwr68lGIeym/ksIZMJodUGOSCZ/FSnTxcrekbvqrgdUxlJOMpijaKZVjAJrWrGs/6Jy8OMuyj9ow==",
      "license": "MIT"
    },
    "node_modules/etag": {
      "version": "1.8.1",
      "resolved": "https://registry.npmjs.org/etag/-/etag-1.8.1.tgz",
      "integrity": "sha512-aIL5Fx7mawVa300al2BnEE4iNvo1qETxLrPI/o05L7z6go7fCw1J6EQmbK4FmJ2AS7kgVF/KEZWufBfdClMcPg==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/express": {
      "version": "4.22.3",
      "resolved": "https://registry.npmjs.org/express/-/express-4.22.3.tgz",
      "integrity": "sha512-Bdcs4+3qlpVlx2NRn6fgX2Ue2/gGRaPeawebgclM0ERSCqDpA+owF1fdPwjJUTAJWMTuAaxjDf+hzb0/4eKvvw==",
      "license": "MIT",
      "dependencies": {
        "accepts": "~1.3.8",
        "array-flatten": "1.1.1",
        "body-parser": "~1.20.5",
        "content-disposition": "~0.5.4",
        "content-type": "~1.0.4",
        "cookie": "~0.7.1",
        "cookie-signature": "~1.0.6",
        "debug": "2.6.9",
        "depd": "2.0.0",
        "encodeurl": "~2.0.0",
        "escape-html": "~1.0.3",
        "etag": "~1.8.1",
        "finalhandler": "~1.3.1",
        "fresh": "~0.5.2",
        "http-errors": "~2.0.0",
        "merge-descriptors": "1.0.3",
        "methods": "~1.1.2",
        "on-finished": "~2.4.1",
        "parseurl": "~1.3.3",
        "path-to-regexp": "~0.1.13",
        "proxy-addr": "~2.0.7",
        "qs": "~6.16.0",
        "range-parser": "~1.2.1",
        "safe-buffer": "5.2.1",
        "send": "~0.19.0",
        "serve-static": "~1.16.2",
        "setprototypeof": "1.2.0",
        "statuses": "~2.0.1",
        "type-is": "~1.6.18",
        "utils-merge": "1.0.1",
        "vary": "~1.1.2"
      },
      "engines": {
        "node": ">= 0.10.0"
      },
      "funding": {
        "type": "opencollective",
        "url": "https://opencollective.com/express"
      }
    },
    "node_modules/finalhandler": {
      "version": "1.3.2",
      "resolved": "https://registry.npmjs.org/finalhandler/-/finalhandler-1.3.2.tgz",
      "integrity": "sha512-aA4RyPcd3badbdABGDuTXCMTtOneUCAYH/gxoYRTZlIJdF0YPWuGqiAsIrhNnnqdXGswYk6dGujem4w80UJFhg==",
      "license": "MIT",
      "dependencies": {
        "debug": "2.6.9",
        "encodeurl": "~2.0.0",
        "escape-html": "~1.0.3",
        "on-finished": "~2.4.1",
        "parseurl": "~1.3.3",
        "statuses": "~2.0.2",
        "unpipe": "~1.0.0"
      },
      "engines": {
        "node": ">= 0.8"
      }
    },
    "node_modules/forwarded": {
      "version": "0.2.0",
      "resolved": "https://registry.npmjs.org/forwarded/-/forwarded-0.2.0.tgz",
      "integrity": "sha512-buRG0fpBtRHSTCOASe6hD258tEubFoRLb4ZNA6NxMVHNw2gOcwHo9wyablzMzOA5z9xA9L1KNjk/Nt6MT9aYow==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/fresh": {
      "version": "0.5.2",
      "resolved": "https://registry.npmjs.org/fresh/-/fresh-0.5.2.tgz",
      "integrity": "sha512-zJ2mQYM18rEFOudeV4GShTGIQ7RbzA7ozbU9I/XBpm7kqgMywgmylMwXHxZJmkVoYkna9d2pVXVXPdYTP9ej8Q==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/function-bind": {
      "version": "1.1.2",
      "resolved": "https://registry.npmjs.org/function-bind/-/function-bind-1.1.2.tgz",
      "integrity": "sha512-7XHNxH7qX9xG5mIwxkhumTox/MIRNcOgDrxWsMt2pAr23WHp6MrRlN7FBSFpCpr+oVO0F744iUgR82nJMfG2SA==",
      "license": "MIT",
      "funding": {
        "url": "https://github.com/sponsors/ljharb"
      }
    },
    "node_modules/get-intrinsic": {
      "version": "1.3.0",
      "resolved": "https://registry.npmjs.org/get-intrinsic/-/get-intrinsic-1.3.0.tgz",
      "integrity": "sha512-9fSjSaos/fRIVIp+xSJlE6lfwhES7LNtKaCBIamHsjr2na1BiABJPo0mOjjz8GJDURarmCPGqaiVg5mfjb98CQ==",
      "license": "MIT",
      "dependencies": {
        "call-bind-apply-helpers": "^1.0.2",
        "es-define-property": "^1.0.1",
        "es-errors": "^1.3.0",
        "es-object-atoms": "^1.1.1",
        "function-bind": "^1.1.2",
        "get-proto": "^1.0.1",
        "gopd": "^1.2.0",
        "has-symbols": "^1.1.0",
        "hasown": "^2.0.2",
        "math-intrinsics": "^1.1.0"
      },
      "engines": {
        "node": ">= 0.4"
      },
      "funding": {
        "url": "https://github.com/sponsors/ljharb"
      }
    },
    "node_modules/get-proto": {
      "version": "1.0.1",
      "resolved": "https://registry.npmjs.org/get-proto/-/get-proto-1.0.1.tgz",
      "integrity": "sha512-sTSfBjoXBp89JvIKIefqw7U2CCebsc74kiY6awiGogKtoSGbgjYE/G/+l9sF3MWFPNc9IcoOC4ODfKHfxFmp0g==",
      "license": "MIT",
      "dependencies": {
        "dunder-proto": "^1.0.1",
        "es-object-atoms": "^1.0.0"
      },
      "engines": {
        "node": ">= 0.4"
      }
    },
    "node_modules/gopd": {
      "version": "1.2.0",
      "resolved": "https://registry.npmjs.org/gopd/-/gopd-1.2.0.tgz",
      "integrity": "sha512-ZUKRh6/kUFoAiTAtTYPZJ3hw9wNxx+BIBOijnlG9PnrJsCcSjs1wyyD6vJpaYtgnzDrKYRSqf3OO6Rfa93xsRg==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.4"
      },
      "funding": {
        "url": "https://github.com/sponsors/ljharb"
      }
    },
    "node_modules/has-symbols": {
      "version": "1.1.0",
      "resolved": "https://registry.npmjs.org/has-symbols/-/has-symbols-1.1.0.tgz",
      "integrity": "sha512-1cDNdwJ2Jaohmb3sg4OmKaMBwuC48sYni5HUw2DvsC8LjGTLK9h+eb1X6RyuOHe4hT0ULCW68iomhjUoKUqlPQ==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.4"
      },
      "funding": {
        "url": "https://github.com/sponsors/ljharb"
      }
    },
    "node_modules/hasown": {
      "version": "2.0.4",
      "resolved": "https://registry.npmjs.org/hasown/-/hasown-2.0.4.tgz",
      "integrity": "sha512-T2UbfbBEF32wiepXIsMlTW9+dDYC6wMh/t/vYA4tuOMKqWz/n3vr1NFSxQiyP+zk2mXsoMA/i/7qV6LKut1t1A==",
      "license": "MIT",
      "dependencies": {
        "function-bind": "^1.1.2"
      },
      "engines": {
        "node": ">= 0.4"
      }
    },
    "node_modules/http-errors": {
      "version": "2.0.1",
      "resolved": "https://registry.npmjs.org/http-errors/-/http-errors-2.0.1.tgz",
      "integrity": "sha512-4FbRdAX+bSdmo4AUFuS0WNiPz8NgFt+r8ThgNWmlrjQjt1Q7ZR9+zTlce2859x4KSXrwIsaeTqDoKQmtP8pLmQ==",
      "license": "MIT",
      "dependencies": {
        "depd": "~2.0.0",
        "inherits": "~2.0.4",
        "setprototypeof": "~1.2.0",
        "statuses": "~2.0.2",
        "toidentifier": "~1.0.1"
      },
      "engines": {
        "node": ">= 0.8"
      },
      "funding": {
        "type": "opencollective",
        "url": "https://opencollective.com/express"
      }
    },
    "node_modules/iconv-lite": {
      "version": "0.4.24",
      "resolved": "https://registry.npmjs.org/iconv-lite/-/iconv-lite-0.4.24.tgz",
      "integrity": "sha512-v3MXnZAcvnywkTUEZomIActle7RXXeedOR31wwl7VlyoXO4Qi9arvSenNQWne1TcRwhCL1HwLI21bEqdpj8/rA==",
      "license": "MIT",
      "dependencies": {
        "safer-buffer": ">= 2.1.2 < 3"
      },
      "engines": {
        "node": ">=0.10.0"
      }
    },
    "node_modules/inherits": {
      "version": "2.0.4",
      "resolved": "https://registry.npmjs.org/inherits/-/inherits-2.0.4.tgz",
      "integrity": "sha512-k/vGaX4/Yla3WzyMCvTQOXYeIHvqOKtnqBduzTHpzpQZzAskKMhZ2K+EnBiSM9zGSoIFeMpXKxa4dYeZIQqewQ==",
      "license": "ISC"
    },
    "node_modules/ipaddr.js": {
      "version": "1.9.1",
      "resolved": "https://registry.npmjs.org/ipaddr.js/-/ipaddr.js-1.9.1.tgz",
      "integrity": "sha512-0KI/607xoxSToH7GjN1FfSbLoU0+btTicjsQSWQlh/hZykN8KpmMf7uYwPW3R+akZ6R/w18ZlXSHBYXiYUPO3g==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.10"
      }
    },
    "node_modules/math-intrinsics": {
      "version": "1.1.0",
      "resolved": "https://registry.npmjs.org/math-intrinsics/-/math-intrinsics-1.1.0.tgz",
      "integrity": "sha512-/IXtbwEk5HTPyEwyKX6hGkYXxM9nbj64B+ilVJnC/R6B0pH5G4V3b0pVbL7DBj4tkhBAppbQUlf6F6Xl9LHu1g==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.4"
      }
    },
    "node_modules/media-typer": {
      "version": "0.3.0",
      "resolved": "https://registry.npmjs.org/media-typer/-/media-typer-0.3.0.tgz",
      "integrity": "sha512-dq+qelQ9akHpcOl/gUVRTxVIOkAJ1wR3QAvb4RsVjS8oVoFjDGTc679wJYmUmknUF5HwMLOgb5O+a3KxfWapPQ==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/merge-descriptors": {
      "version": "1.0.3",
      "resolved": "https://registry.npmjs.org/merge-descriptors/-/merge-descriptors-1.0.3.tgz",
      "integrity": "sha512-gaNvAS7TZ897/rVaZ0nMtAyxNyi/pdbjbAwUpFQpN70GqnVfOiXpeUUMKRBmzXaSQ8DdTX4/0ms62r2K+hE6mQ==",
      "license": "MIT",
      "funding": {
        "url": "https://github.com/sponsors/sindresorhus"
      }
    },
    "node_modules/methods": {
      "version": "1.1.2",
      "resolved": "https://registry.npmjs.org/methods/-/methods-1.1.2.tgz",
      "integrity": "sha512-iclAHeNqNm68zFtnZ0e+1L2yUIdvzNoauKU4WBA3VvH/vPFieF7qfRlwUZU+DA9P9bPXIS90ulxoUoCH23sV2w==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/mime": {
      "version": "1.6.0",
      "resolved": "https://registry.npmjs.org/mime/-/mime-1.6.0.tgz",
      "integrity": "sha512-x0Vn8spI+wuJ1O6S7gnbaQg8Pxh4NNHb7KSINmEWKiPE4RKOplvijn+NkmYmmRgP68mc70j2EbeTFRsrswaQeg==",
      "license": "MIT",
      "bin": {
        "mime": "cli.js"
      },
      "engines": {
        "node": ">=4"
      }
    },
    "node_modules/mime-db": {
      "version": "1.52.0",
      "resolved": "https://registry.npmjs.org/mime-db/-/mime-db-1.52.0.tgz",
      "integrity": "sha512-sPU4uV7dYlvtWJxwwxHD0PuihVNiE7TyAbQ5SWxDCB9mUYvOgroQOwYQQOKPJ8CIbE+1ETVlOoK1UC2nU3gYvg==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/mime-types": {
      "version": "2.1.35",
      "resolved": "https://registry.npmjs.org/mime-types/-/mime-types-2.1.35.tgz",
      "integrity": "sha512-ZDY+bPm5zTTF+YpCrAU9nK0UgICYPT0QtT1NZWFv4s++TNkcgVaT0g6+4R2uI4MjQjzysHB1zxuWL50hzaeXiw==",
      "license": "MIT",
      "dependencies": {
        "mime-db": "1.52.0"
      },
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/ms": {
      "version": "2.0.0",
      "resolved": "https://registry.npmjs.org/ms/-/ms-2.0.0.tgz",
      "integrity": "sha512-Tpp60P6IUJDTuOq/5Z8cdskzJujfwqfOTkrwIwj7IRISpnkJnT6SyJ4PCPnGMoFjC9ddhal5KVIYtAt97ix05A==",
      "license": "MIT"
    },
    "node_modules/negotiator": {
      "version": "0.6.3",
      "resolved": "https://registry.npmjs.org/negotiator/-/negotiator-0.6.3.tgz",
      "integrity": "sha512-+EUsqGPLsM+j/zdChZjsnX51g4XrHFOIXwfnCVPGlQk/k5giakcKsuxCObBRu6DSm9opw/O6slWbJdghQM4bBg==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/object-assign": {
      "version": "4.1.1",
      "resolved": "https://registry.npmjs.org/object-assign/-/object-assign-4.1.1.tgz",
      "integrity": "sha512-rJgTQnkUnH1sFw8yT6VSU3zD3sWmu6sZhIseY8VX+GRu3P6F7Fu+JNDoXfklElbLJSnc3FUQHVe4cU5hj+BcUg==",
      "license": "MIT",
      "engines": {
        "node": ">=0.10.0"
      }
    },
    "node_modules/object-inspect": {
      "version": "1.14.0",
      "resolved": "https://registry.npmjs.org/object-inspect/-/object-inspect-1.14.0.tgz",
      "integrity": "sha512-IVgHNlp/jwQX271+Xzoq9LZNTWXxZK+cEOrGBOBxXNbn7fapnZ+Ts6TVMgNOuAezwG2wdtnMX97tTPK6VEnuOQ==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.4"
      },
      "funding": {
        "url": "https://github.com/sponsors/ljharb"
      }
    },
    "node_modules/on-finished": {
      "version": "2.4.2",
      "resolved": "https://registry.npmjs.org/on-finished/-/on-finished-2.4.2.tgz",
      "integrity": "sha512-ATWUv387i+nLD49EiDoOft5scf32Vsdz3ktrQJG9bi7jRFmaXTssvyvj1EmeKVVgvesbqUtvQQvaS2TpTukAZQ==",
      "license": "MIT",
      "dependencies": {
        "ee-first": "1.1.1"
      },
      "engines": {
        "node": ">= 0.8"
      },
      "funding": {
        "type": "opencollective",
        "url": "https://opencollective.com/express"
      }
    },
    "node_modules/parseurl": {
      "version": "1.3.3",
      "resolved": "https://registry.npmjs.org/parseurl/-/parseurl-1.3.3.tgz",
      "integrity": "sha512-CiyeOxFT/JZyN5m0z9PfXw4SCBJ6Sygz1Dpl0wqjlhDEGGBP1GnsUVEL0p63hoG1fcj3fHynXi9NYO4nWOL+qQ==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.8"
      }
    },
    "node_modules/path-to-regexp": {
      "version": "0.1.13",
      "resolved": "https://registry.npmjs.org/path-to-regexp/-/path-to-regexp-0.1.13.tgz",
      "integrity": "sha512-A/AGNMFN3c8bOlvV9RreMdrv7jsmF9XIfDeCd87+I8RNg6s78BhJxMu69NEMHBSJFxKidViTEdruRwEk/WIKqA==",
      "license": "MIT"
    },
    "node_modules/proxy-addr": {
      "version": "2.0.8",
      "resolved": "https://registry.npmjs.org/proxy-addr/-/proxy-addr-2.0.8.tgz",
      "integrity": "sha512-5nnx0yGyVUcY6t9RnWcARWtwT9F1D8O9rt08htPvnd49W1IgZtmLkhu9WfMzQj1cFxjHIO6connUNVW5k7AVyQ==",
      "license": "MIT",
      "dependencies": {
        "forwarded": "0.2.0",
        "ipaddr.js": "1.9.1"
      },
      "engines": {
        "node": ">= 0.10"
      },
      "funding": {
        "type": "opencollective",
        "url": "https://opencollective.com/express"
      }
    },
    "node_modules/qs": {
      "version": "6.16.2",
      "resolved": "https://registry.npmjs.org/qs/-/qs-6.16.2.tgz",
      "integrity": "sha512-VYdnB5S7/0IeXzBacUtwNAaM6d7Y/PgYnNC7bJCI6meqA/OgnsQbZMtVW8Dt2D1PHgbHGtYmhSoEIgvt7xZ2ZA==",
      "license": "BSD-3-Clause",
      "dependencies": {
        "es-define-property": "^1.0.1",
        "side-channel": "^1.1.1"
      },
      "engines": {
        "node": ">=0.6"
      },
      "funding": {
        "url": "https://github.com/sponsors/ljharb"
      }
    },
    "node_modules/range-parser": {
      "version": "1.2.1",
      "resolved": "https://registry.npmjs.org/range-parser/-/range-parser-1.2.1.tgz",
      "integrity": "sha512-Hrgsx+orqoygnmhFbKaHE6c296J+HTAQXoxEF6gNupROmmGJRoyzfG3ccAveqCBrwr/2yxQ5BVd/GTl5agOwSg==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/raw-body": {
      "version": "2.5.3",
      "resolved": "https://registry.npmjs.org/raw-body/-/raw-body-2.5.3.tgz",
      "integrity": "sha512-s4VSOf6yN0rvbRZGxs8Om5CWj6seneMwK3oDb4lWDH0UPhWcxwOWw5+qk24bxq87szX1ydrwylIOp2uG1ojUpA==",
      "license": "MIT",
      "dependencies": {
        "bytes": "~3.1.2",
        "http-errors": "~2.0.1",
        "iconv-lite": "~0.4.24",
        "unpipe": "~1.0.0"
      },
      "engines": {
        "node": ">= 0.8"
      }
    },
    "node_modules/safe-buffer": {
      "version": "5.2.1",
      "resolved": "https://registry.npmjs.org/safe-buffer/-/safe-buffer-5.2.1.tgz",
      "integrity": "sha512-rp3So07KcdmmKbGvgaNxQSJr7bGVSVk5S9Eq1F+ppbRo70+YeaDxkw5Dd8NPN+GD6bjnYm2VuPuCXmpuYvmCXQ==",
      "funding": [
        {
          "type": "github",
          "url": "https://github.com/sponsors/feross"
        },
        {
          "type": "patreon",
          "url": "https://www.patreon.com/feross"
        },
        {
          "type": "consulting",
          "url": "https://feross.org/support"
        }
      ],
      "license": "MIT"
    },
    "node_modules/safer-buffer": {
      "version": "2.1.2",
      "resolved": "https://registry.npmjs.org/safer-buffer/-/safer-buffer-2.1.2.tgz",
      "integrity": "sha512-YZo3K82SD7Riyi0E1EQPojLz7kpepnSQI9IyPbHHg1XXXevb5dJI7tpyN2ADxGcQbHG7vcyRHk0cbwqcQriUtg==",
      "license": "MIT"
    },
    "node_modules/send": {
      "version": "0.19.2",
      "resolved": "https://registry.npmjs.org/send/-/send-0.19.2.tgz",
      "integrity": "sha512-VMbMxbDeehAxpOtWJXlcUS5E8iXh6QmN+BkRX1GARS3wRaXEEgzCcB10gTQazO42tpNIya8xIyNx8fll1OFPrg==",
      "license": "MIT",
      "dependencies": {
        "debug": "2.6.9",
        "depd": "2.0.0",
        "destroy": "1.2.0",
        "encodeurl": "~2.0.0",
        "escape-html": "~1.0.3",
        "etag": "~1.8.1",
        "fresh": "~0.5.2",
        "http-errors": "~2.0.1",
        "mime": "1.6.0",
        "ms": "2.1.3",
        "on-finished": "~2.4.1",
        "range-parser": "~1.2.1",
        "statuses": "~2.0.2"
      },
      "engines": {
        "node": ">= 0.8.0"
      }
    },
    "node_modules/send/node_modules/ms": {
      "version": "2.1.3",
      "resolved": "https://registry.npmjs.org/ms/-/ms-2.1.3.tgz",
      "integrity": "sha512-6FlzubTLZG3J2a/NVCAleEhjzq5oxgHyaCU9yYXvcLsvoVaHJq/s5xXI6/XXP6tz7R9xAOtHnSO/tXtF3WRTlA==",
      "license": "MIT"
    },
    "node_modules/serve-static": {
      "version": "1.16.3",
      "resolved": "https://registry.npmjs.org/serve-static/-/serve-static-1.16.3.tgz",
      "integrity": "sha512-x0RTqQel6g5SY7Lg6ZreMmsOzncHFU7nhnRWkKgWuMTu5NN0DR5oruckMqRvacAN9d5w6ARnRBXl9xhDCgfMeA==",
      "license": "MIT",
      "dependencies": {
        "encodeurl": "~2.0.0",
        "escape-html": "~1.0.3",
        "parseurl": "~1.3.3",
        "send": "~0.19.1"
      },
      "engines": {
        "node": ">= 0.8.0"
      }
    },
    "node_modules/setprototypeof": {
      "version": "1.2.0",
      "resolved": "https://registry.npmjs.org/setprototypeof/-/setprototypeof-1.2.0.tgz",
      "integrity": "sha512-E5LDX7Wrp85Kil5bhZv46j8jOeboKq5JMmYM3gVGdGH8xFpPWXUMsNrlODCrkoxMEeNi/XZIwuRvY4XNwYMJpw==",
      "license": "ISC"
    },
    "node_modules/side-channel": {
      "version": "1.1.1",
      "resolved": "https://registry.npmjs.org/side-channel/-/side-channel-1.1.1.tgz",
      "integrity": "sha512-6x6dK6zJdpTzF4sQeNYxwtvBzf6Eg4GtlesS94HOvTudUeyK2WXAaIfmDgsyslYrRBeFIlsi54AYsFGUuhmvrQ==",
      "license": "MIT",
      "dependencies": {
        "es-errors": "^1.3.0",
        "object-inspect": "^1.13.4",
        "side-channel-list": "^1.0.1",
        "side-channel-map": "^1.0.1",
        "side-channel-weakmap": "^1.0.2"
      },
      "engines": {
        "node": ">= 0.4"
      },
      "funding": {
        "url": "https://github.com/sponsors/ljharb"
      }
    },
    "node_modules/side-channel-list": {
      "version": "1.0.1",
      "resolved": "https://registry.npmjs.org/side-channel-list/-/side-channel-list-1.0.1.tgz",
      "integrity": "sha512-mjn/0bi/oUURjc5Xl7IaWi/OJJJumuoJFQJfDDyO46+hBWsfaVM65TBHq2eoZBhzl9EchxOijpkbRC8SVBQU0w==",
      "license": "MIT",
      "dependencies": {
        "es-errors": "^1.3.0",
        "object-inspect": "^1.13.4"
      },
      "engines": {
        "node": ">= 0.4"
      },
      "funding": {
        "url": "https://github.com/sponsors/ljharb"
      }
    },
    "node_modules/side-channel-map": {
      "version": "1.0.1",
      "resolved": "https://registry.npmjs.org/side-channel-map/-/side-channel-map-1.0.1.tgz",
      "integrity": "sha512-VCjCNfgMsby3tTdo02nbjtM/ewra6jPHmpThenkTYh8pG9ucZ/1P8So4u4FGBek/BjpOVsDCMoLA/iuBKIFXRA==",
      "license": "MIT",
      "dependencies": {
        "call-bound": "^1.0.2",
        "es-errors": "^1.3.0",
        "get-intrinsic": "^1.2.5",
        "object-inspect": "^1.13.3"
      },
      "engines": {
        "node": ">= 0.4"
      },
      "funding": {
        "url": "https://github.com/sponsors/ljharb"
      }
    },
    "node_modules/side-channel-weakmap": {
      "version": "1.0.2",
      "resolved": "https://registry.npmjs.org/side-channel-weakmap/-/side-channel-weakmap-1.0.2.tgz",
      "integrity": "sha512-WPS/HvHQTYnHisLo9McqBHOJk2FkHO/tlpvldyrnem4aeQp4hai3gythswg6p01oSoTl58rcpiFAjF2br2Ak2A==",
      "license": "MIT",
      "dependencies": {
        "call-bound": "^1.0.2",
        "es-errors": "^1.3.0",
        "get-intrinsic": "^1.2.5",
        "object-inspect": "^1.13.3",
        "side-channel-map": "^1.0.1"
      },
      "engines": {
        "node": ">= 0.4"
      },
      "funding": {
        "url": "https://github.com/sponsors/ljharb"
      }
    },
    "node_modules/statuses": {
      "version": "2.0.2",
      "resolved": "https://registry.npmjs.org/statuses/-/statuses-2.0.2.tgz",
      "integrity": "sha512-DvEy55V3DB7uknRo+4iOGT5fP1slR8wQohVdknigZPMpMstaKJQWhwiYBACJE3Ul2pTnATihhBYnRhZQHGBiRw==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.8"
      }
    },
    "node_modules/toidentifier": {
      "version": "1.0.1",
      "resolved": "https://registry.npmjs.org/toidentifier/-/toidentifier-1.0.1.tgz",
      "integrity": "sha512-o5sSPKEkg/DIQNmH43V0/uerLrpzVedkUh8tGNvaeXpfpuwjKenlSox/2O/BTlZUtEe+JG7s5YhEz608PlAHRA==",
      "license": "MIT",
      "engines": {
        "node": ">=0.6"
      }
    },
    "node_modules/type-is": {
      "version": "1.6.18",
      "resolved": "https://registry.npmjs.org/type-is/-/type-is-1.6.18.tgz",
      "integrity": "sha512-TkRKr9sUTxEH8MdfuCSP7VizJyzRNMjj2J2do2Jr3Kym598JVdEksuzPQCnlFPW4ky9Q+iA+ma9BGm06XQBy8g==",
      "license": "MIT",
      "dependencies": {
        "media-typer": "0.3.0",
        "mime-types": "~2.1.24"
      },
      "engines": {
        "node": ">= 0.6"
      }
    },
    "node_modules/unpipe": {
      "version": "1.0.0",
      "resolved": "https://registry.npmjs.org/unpipe/-/unpipe-1.0.0.tgz",
      "integrity": "sha512-pjy2bYhSsufwWlKwPc+l3cN7+wuJlK6uz0YdJEOlQDbl6jo/YlPi4mb8agUkVC8BF7V8NuzeyPNqRksA3hztKQ==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.8"
      }
    },
    "node_modules/utils-merge": {
      "version": "1.0.1",
      "resolved": "https://registry.npmjs.org/utils-merge/-/utils-merge-1.0.1.tgz",
      "integrity": "sha512-pMZTvIkT1d+TFGvDOqodOclx0QWkkgi6Tdoa8gC8ffGAAqz9pzPTZWAybbsHHoED/ztMtkv/VoYTYyShUn81hA==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.4.0"
      }
    },
    "node_modules/vary": {
      "version": "1.1.2",
      "resolved": "https://registry.npmjs.org/vary/-/vary-1.1.2.tgz",
      "integrity": "sha512-BNGbWLfd0eUPabhkXUVm0j8uuvREyTh5ovRa/dyow/BqAbZJyC+5fU+IzQOzmAKzYqYRAISoRhdQr3eIZ/PXqg==",
      "license": "MIT",
      "engines": {
        "node": ">= 0.8"
      }
    }
  }
}

{
  "name": "smart-parking-la-piazza",
  "version": "1.0.0",
  "description": "Sistema de monitoreo de parqueadero inteligente para La Piazza, Machala",
  "main": "server.js",
  "scripts": {
    "start": "node server.js"
  },
  "keywords": [
    "iot",
    "esp32",
    "smart-parking",
    "express"
  ],
  "author": "",
  "license": "ISC",
  "dependencies": {
    "cors": "^2.8.5",
    "express": "^4.19.2"
  }
}

// ============================================================
// ParkSense 32 — Unified Single-Page Application
// ============================================================
// 1. Registrar ScrollTrigger
gsap.registerPlugin(ScrollTrigger);

// 2. Inicializar Lenis (Smooth Scroll)
const lenis = new Lenis({
  duration: 1.2,
  easing: (t) => Math.min(1, 1.001 - Math.pow(2, -10 * t)),
  smoothWheel: true
});

// 3. Sincronizar Lenis con GSAP
lenis.on('scroll', ScrollTrigger.update);
gsap.ticker.add((time) => {
  lenis.raf(time * 1000);
});
gsap.ticker.lagSmoothing(0);

// ---- Module-level state ----
let pollingInterval = null;
let clockInterval = null;
let adminTimeoutTimer = null;
const ADMIN_TIMEOUT_MS = 15 * 60 * 1000; // 15 minutes

// ---- Live-Flow state (public activity card) ----
// Stores the last known occupancy snapshot { espId: true|false }
let _lfPrevSnapshot = null;
let _lfCountEntradas = 0;
let _lfCountSalidas  = 0;
const SPACE_CODES = { 1: 'A1', 2: 'A2', 3: 'B1', 4: 'B2' };

// ============================================================
// LIVE-FLOW HELPERS
// ============================================================

/** Returns HH:MM:SS string from a Date (or now). */
function _lfTimestamp(d) {
  d = d || new Date();
  return [d.getHours(), d.getMinutes(), d.getSeconds()]
    .map(n => String(n).padStart(2, '0')).join(':');
}

/**
 * Prepend a row to the given list element.
 * Removes the "empty" placeholder on first insert.
 */
function _lfAddRow(listEl, type, slot) {
  if (!listEl) return;

  // Remove placeholder
  const empty = listEl.querySelector('.live-flow-empty');
  if (empty) empty.remove();

  const isEntry = type === 'entrada';
  const label   = isEntry ? 'Ingreso detectado' : 'Salida liberada';

  const row = document.createElement('div');
  row.className = 'lf-row lf-row--' + (isEntry ? 'entry' : 'exit');
  row.innerHTML =
    '<span class="lf-row-time">' + _lfTimestamp() + '</span>' +
    '<span class="lf-row-label">' + label + '</span>' +
    '<span class="lf-row-slot">' + slot + '</span>';

  listEl.prepend(row);

  // Keep list tidy (max 50 items)
  const rows = listEl.querySelectorAll('.lf-row');
  if (rows.length > 50) rows[rows.length - 1].remove();
}

/**
 * Increment the counter badge with a quick pop animation.
 */
function _lfIncrementBadge(badgeId) {
  const el = document.getElementById(badgeId);
  if (!el) return;
  const val = parseInt(el.textContent, 10) || 0;
  el.textContent = val + 1;
  el.classList.remove('lf-pop');
  // Force reflow to restart animation
  void el.offsetWidth;
  el.classList.add('lf-pop');
}

/**
 * Compare current spaces array against previous snapshot.
 * Fires events for each plaza that changed state.
 */
function _lfProcessSnapshot(espacios) {
  if (!espacios || !espacios.length) return;

  const snap = {};
  espacios.forEach(esp => { snap[esp.id] = !!esp.ocupada; });

  if (_lfPrevSnapshot === null) {
    // First run — just capture baseline, no events
    _lfPrevSnapshot = snap;
    return;
  }

  espacios.forEach(esp => {
    const wasOccupied  = _lfPrevSnapshot[esp.id];
    const nowOccupied  = snap[esp.id];
    const slotCode     = SPACE_CODES[esp.id] || esp.codigo || ('E' + esp.id);

    if (!wasOccupied && nowOccupied) {
      // Plaza pasó de libre → ocupada  →  ENTRADA
      _lfCountEntradas++;
      _lfIncrementBadge('lf-count-entradas');
      _lfAddRow(document.getElementById('lf-list-entradas'), 'entrada', slotCode);
    } else if (wasOccupied && !nowOccupied) {
      // Plaza pasó de ocupada → libre  →  SALIDA
      _lfCountSalidas++;
      _lfIncrementBadge('lf-count-salidas');
      _lfAddRow(document.getElementById('lf-list-salidas'), 'salida', slotCode);
    }
  });

  _lfPrevSnapshot = snap;
}

// Entry flow state (Option 2)
let k2EspaciosLibres = [];
let k2Recomendado = null;
let k2PlacaActual = '';
let k2EspacioSeleccionado = null;

// ============================================================
// 1. MODE SWITCHING
// ============================================================

function cambiarModo(modo) {
  const secciones = document.querySelectorAll('.modo-seccion');
  secciones.forEach(s => s.classList.add('oculto'));

  const target = document.getElementById('modo-' + modo);
  if (target) target.classList.remove('oculto');

  document.body.classList.remove('vista-publica', 'vista-kiosco', 'vista-admin');
  document.body.classList.add('vista-' + modo);

  if (modo === 'kiosco') {
    mostrarMenuKiosco();
  }

  if (modo === 'admin') {
    cargarDatosAdmin();
    resetearTimeoutAdmin();
  }
}

function mostrarMenuKiosco() {
  const subvistas = document.querySelectorAll('.kiosco-subvista');
  subvistas.forEach(sv => sv.classList.add('oculto'));
  const menu = document.getElementById('kiosco-menu-principal');
  if (menu) menu.classList.remove('oculto');
}

// ============================================================
// 2. ADMIN AUTHENTICATION
// ============================================================

function obtenerToken() {
  return sessionStorage.getItem('sp_admin_token');
}

function esAdmin() {
  return !!obtenerToken();
}

function authHeaders() {
  const token = obtenerToken();
  return {
    'Content-Type': 'application/json',
    'Authorization': 'Bearer ' + (token || '')
  };
}

function cerrarSesionAdmin() {
  sessionStorage.removeItem('sp_admin_token');
  sessionStorage.removeItem('sp_admin_user');
  clearTimeout(adminTimeoutTimer);
  cambiarModo('publico');
}

function resetearTimeoutAdmin() {
  clearTimeout(adminTimeoutTimer);
  adminTimeoutTimer = setTimeout(() => {
    if (esAdmin()) {
      alert('Sesión de administrador expirada por inactividad.');
      cerrarSesionAdmin();
    }
  }, ADMIN_TIMEOUT_MS);
}

function abrirModalPin() {
  const modal = document.getElementById('modal-pin-seguridad');
  if (modal) {
    modal.classList.remove('oculto');
    const input = modal.querySelector('input');
    if (input) { input.value = ''; input.focus(); }
    const msgErr = document.getElementById('mensaje-error-pin');
    if (msgErr) msgErr.textContent = '';
  }
}

function cerrarModalPin() {
  const modal = document.getElementById('modal-pin-seguridad');
  if (modal) modal.classList.add('oculto');
}

async function verificarPin(e) {
  e.preventDefault();
  const form = e.target;
  const input = form.querySelector('input');
  const valor = (input ? input.value : '').trim();
  const msgErr = document.getElementById('mensaje-error-pin');

  if (!valor) {
    if (msgErr) msgErr.textContent = 'Ingrese el PIN o contraseña.';
    return;
  }

  const body = valor.length <= 6 ? { pin: valor } : { password: valor };

  try {
    const res = await fetch('/api/admin/verificar-pin', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body)
    });
    const data = await res.json();

    if (data.valido || data.success) {
      sessionStorage.setItem('sp_admin_token', data.token);
      sessionStorage.setItem('sp_admin_user', data.usuario || 'admin');
      cerrarModalPin();
      cambiarModo('admin');
    } else {
      if (msgErr) msgErr.textContent = data.mensaje || data.error || 'PIN o contraseña incorrectos.';
    }
  } catch (err) {
    if (msgErr) msgErr.textContent = 'Error de conexión. Intente nuevamente.';
  }
}

// ============================================================
// 3. PUBLIC MODE — LIVE STATE UPDATES
// ============================================================

async function actualizarEstadoPublico() {
  try {
    const res = await fetch('/api/kiosco/resumen');
    const data = await res.json();

    // Hero mini-slots
    if (data.espacios) {
      data.espacios.forEach(esp => {
        const miniSlot = document.getElementById('hero-mini-e' + esp.id);
        const miniState = document.getElementById('hero-mini-state-e' + esp.id);
        if (miniSlot) {
          miniSlot.classList.remove('slot-libre', 'slot-ocupado', 'slot-reservado');
          if (esp.estado === 'reservado' || esp.estado === 'mantenimiento') {
            miniSlot.classList.add('slot-reservado');
          } else if (esp.ocupada) {
            miniSlot.classList.add('slot-ocupado');
          } else {
            miniSlot.classList.add('slot-libre');
          }
        }
        if (miniState) {
          if (esp.estado === 'reservado') miniState.textContent = 'Reservado';
          else if (esp.estado === 'mantenimiento') miniState.textContent = 'Mant.';
          else miniState.textContent = esp.ocupada ? 'Ocupado' : 'Libre';
        }
      });
    }

    // Hero badge aforo
    const badge = document.getElementById('hero-badge-aforo');
    if (badge && data.totales) {
      badge.textContent = data.totales.disponibles + ' / ' + data.totales.total + ' disponibles';
      badge.classList.remove('badge-verde', 'badge-amarillo', 'badge-rojo');
      if (data.totales.disponibles === 0) badge.classList.add('badge-rojo');
      else if (data.totales.disponibles <= 1) badge.classList.add('badge-amarillo');
      else badge.classList.add('badge-verde');
    }

    // Summary cards
    if (data.totales) {
      setText('pub-total-espacios', data.totales.total);
      setText('pub-libres-espacios', data.totales.disponibles);
      setText('pub-ocupados-espacios', data.totales.ocupados);
      setText('pub-porcentaje-aforo', data.totales.porcentajeOcupacion + '%');
    }

    // 4 space cards in section B
    if (data.espacios) {
      data.espacios.forEach(esp => {
        const card = document.getElementById('card-pub-e' + esp.id);
        const pill = document.getElementById('pill-pub-e' + esp.id);
        const icon = document.getElementById('icon-pub-e' + esp.id);
        const desc = document.getElementById('desc-pub-e' + esp.id);
        const placa = document.getElementById('placa-pub-e' + esp.id);

        if (card) {
          card.classList.remove('card-libre', 'card-ocupado', 'card-reservado');
          if (esp.estado === 'reservado' || esp.estado === 'mantenimiento') {
            card.classList.add('card-reservado');
          } else if (esp.ocupada) {
            card.classList.add('card-ocupado');
          } else {
            card.classList.add('card-libre');
          }
        }

        if (pill) {
          pill.classList.remove('badge-verde', 'badge-rojo', 'badge-amarillo', 'badge-green', 'badge-red', 'badge-yellow');
          if (esp.estado === 'reservado') {
            pill.textContent = 'Reservado';
            pill.classList.add('badge-amarillo');
          } else if (esp.estado === 'mantenimiento') {
            pill.textContent = 'Mantenimiento';
            pill.classList.add('badge-amarillo');
          } else if (esp.ocupada) {
            pill.textContent = 'Ocupado';
            pill.classList.add('badge-rojo');
          } else {
            pill.textContent = 'Disponible';
            pill.classList.add('badge-verde');
          }
        }

        if (icon) {
          if (esp.ocupada) {
            icon.innerHTML = `
              <div class="car-slot-visual parked">
                <svg viewBox="0 0 120 64" width="110" height="58" fill="none" xmlns="http://www.w3.org/2000/svg">
                  <ellipse cx="60" cy="54" rx="46" ry="6" fill="rgba(0,0,0,0.45)"/>
                  <path d="M18 38C18 33 21 29 26 28L38 17C42 13 48 11 56 11H74C82 11 88 14 93 20L103 28C107 29 110 33 110 38V44C110 47 107 49 104 49H22C19 49 18 47 18 44V38Z" fill="url(#carBody${esp.id})"/>
                  <path d="M40 19L49 14H73C79 14 84 17 88 23H36L40 19Z" fill="#0f172a" opacity="0.88"/>
                  <rect x="26" y="42" width="14" height="14" rx="7" fill="#0f172a" stroke="#94a3b8" stroke-width="2.5"/>
                  <rect x="82" y="42" width="14" height="14" rx="7" fill="#0f172a" stroke="#94a3b8" stroke-width="2.5"/>
                  <circle cx="106" cy="35" r="3" fill="#fef08a"/>
                  <circle cx="21" cy="35" r="2.5" fill="#fb7185"/>
                  <defs>
                    <linearGradient id="carBody${esp.id}" x1="18" y1="11" x2="110" y2="49" gradientUnits="userSpaceOnUse">
                      <stop stop-color="#f43f5e"/>
                      <stop offset="1" stop-color="#e11d48"/>
                    </linearGradient>
                  </defs>
                </svg>
              </div>`;
          } else {
            icon.innerHTML = `
              <div class="car-slot-visual empty">
                <svg viewBox="0 0 120 64" width="110" height="58" fill="none" xmlns="http://www.w3.org/2000/svg">
                  <rect x="14" y="8" width="92" height="48" rx="10" stroke="#10b981" stroke-width="2" stroke-dasharray="6 5" fill="rgba(16,185,129,0.08)"/>
                  <circle cx="60" cy="32" r="15" fill="rgba(16,185,129,0.18)" stroke="#10b981" stroke-width="1.8"/>
                  <text x="60" y="37.5" text-anchor="middle" font-family="Plus Jakarta Sans, sans-serif" font-size="16" font-weight="800" fill="#34d399">P</text>
                </svg>
              </div>`;
          }
        }

        if (desc) {
          desc.textContent = esp.ocupada ? 'Vehículo estacionado' : 'Espacio disponible';
        }

        if (placa) {
          if (esp.ocupada && esp.vehiculo && esp.vehiculo.placa) {
            placa.textContent = esp.vehiculo.placa;
            placa.classList.remove('oculto');
          } else {
            placa.textContent = '';
            placa.classList.add('oculto');
          }
        }
      });
    }

    // Alert
    const alertaEl = document.getElementById('alerta-aforo-publico');
    if (alertaEl) {
      if (data.alerta && data.alerta.tipo === 'LLENO') {
        alertaEl.classList.remove('oculto');
        const alertMsg = alertaEl.querySelector('.alerta-mensaje, span, p');
        if (alertMsg) alertMsg.textContent = data.alerta.mensaje || 'Estacionamiento lleno';
      } else {
        alertaEl.classList.add('oculto');
      }
    }

    // Also update kiosk availability pill
    if (data.totales) {
      setText('kiosco-texto-disponibles', data.totales.disponibles + ' disponibles');
    }

    // Actualizar indicadores en vivo de la sección #monitoreo
    const connBadge = document.getElementById('monitoreo-conn-badge');
    const connText = document.getElementById('monitoreo-conn-text');
    if (connBadge && connText) {
      connBadge.classList.remove('offline');
      connBadge.classList.add('online');
      connText.textContent = 'Conectado · Telemetría en vivo';
    }

    const ultimaAct = document.getElementById('monitoreo-ultima-actualizacion');
    if (ultimaAct) {
      ultimaAct.textContent = new Date().toLocaleString('es-EC', { hour12: false });
    }

    if (data.espacios) {
      data.espacios.forEach(esp => {
        const d = typeof esp.distanciaHardware === 'number' && esp.distanciaHardware >= 0
          ? esp.distanciaHardware.toFixed(1) + ' cm'
          : (esp.ocupada ? 'Ocupado' : 'Libre');
        setText('tele-dist-e' + esp.id, d);
      });
    }

    if (data.barreras) {
      setText('tele-barrera-entrada', data.barreras.entrada === 'abierta' ? 'Abierta (90°)' : 'Cerrada (0°)');
      setText('tele-barrera-salida', data.barreras.salida === 'abierta' ? 'Abierta (90°)' : 'Cerrada (0°)');
    }

    const histBox = document.getElementById('monitoreo-historial-mediciones');
    if (histBox && data.totales) {
      histBox.textContent =
        'Resumen en vivo: ' + data.totales.disponibles + ' libres / ' +
        data.totales.ocupados + ' ocupados (' + data.totales.porcentajeOcupacion + '% aforo).';
    }

    // ── Live-Flow: detectar entradas / salidas por cambio de estado ──
    if (data.espacios) {
      _lfProcessSnapshot(data.espacios);
    }

  } catch (err) {
    const connBadge = document.getElementById('monitoreo-conn-badge');
    const connText = document.getElementById('monitoreo-conn-text');
    if (connBadge && connText) {
      connBadge.classList.remove('online');
      connBadge.classList.add('offline');
      connText.textContent = 'Desconectado · Sin respuesta del servidor';
    }
  }
}

// ============================================================
// 4. ROI CALCULATOR
// ============================================================

function configurarROI() {
  const slider = document.getElementById('input-roi-slider');
  if (!slider) return;

  const actualizar = () => {
    const autos = parseInt(slider.value, 10) || 0;
    setText('display-slider-autos', autos);

    const minutesSavedPerDay = autos * 8.5;
    const hoursSavedMonth = Math.round(minutesSavedPerDay * 30 / 60);
    const gallonsSavedMonth = Math.round(autos * 0.08 * 30);
    const co2TonsMonth = Math.round(gallonsSavedMonth * 8.887 / 1000 * 10) / 10;
    const rotationPct = Math.min(Math.round(20 + autos / 150), 48);

    setText('roi-horas-ahorradas', hoursSavedMonth.toLocaleString());
    setText('roi-combustible-ahorrado', gallonsSavedMonth.toLocaleString());
    setText('roi-co2-reducido', co2TonsMonth);
    setText('roi-rotacion-val', rotationPct + '%');
  };

  slider.addEventListener('input', actualizar);
  actualizar();
}

// ============================================================
// 5. KIOSK MODE — MENU NAVIGATION & CLOCK
// ============================================================

function mostrarVistaKiosco(opcionNum) {
  const subvistas = document.querySelectorAll('.kiosco-subvista');
  subvistas.forEach(sv => sv.classList.add('oculto'));
  const menu = document.getElementById('kiosco-menu-principal');
  if (menu) menu.classList.add('oculto');
  const vista = document.getElementById('kiosco-vista-opcion' + opcionNum);
  if (vista) vista.classList.remove('oculto');
}

function actualizarReloj() {
  const el = document.getElementById('kiosco-reloj-digital');
  if (!el) return;
  const now = new Date();
  const hh = String(now.getHours()).padStart(2, '0');
  const mm = String(now.getMinutes()).padStart(2, '0');
  const ss = String(now.getSeconds()).padStart(2, '0');
  el.textContent = hh + ':' + mm + ':' + ss;
}

// ============================================================
// 6. KIOSK OPTION 1 — AVAILABILITY
// ============================================================

async function cargarDisponibilidad() {
  try {
    const res = await fetch('/api/kiosco/resumen');
    const data = await res.json();

    if (data.totales) {
      setText('k1-total', data.totales.total);
      setText('k1-libres', data.totales.disponibles);
      setText('k1-ocupados', data.totales.ocupados);
    }

    const container = document.getElementById('k1-slots-container');
    if (container && data.espacios) {
      container.innerHTML = '';
      data.espacios.forEach(esp => {
        const card = document.createElement('div');
        card.className = 'k1-slot-card';

        let bgColor = '#22c55e'; // green - libre
        let statusText = 'LIBRE';
        let extraInfo = '';

        if (esp.estado === 'reservado') {
          bgColor = '#eab308';
          statusText = 'RESERVADO';
        } else if (esp.estado === 'mantenimiento') {
          bgColor = '#eab308';
          statusText = 'MANTENIMIENTO';
        } else if (esp.ocupada) {
          bgColor = '#ef4444';
          statusText = 'OCUPADO';
          if (esp.vehiculo && esp.vehiculo.placa) {
            extraInfo = '<p style="margin-top:0.5rem;font-size:0.9rem;opacity:0.9;">🚗 ' + escapeHtml(esp.vehiculo.placa) + '</p>';
          }
        }

        card.innerHTML = '<div style="background:' + bgColor + ';color:#fff;border-radius:12px;padding:1.5rem;text-align:center;min-width:140px;">' +
          '<h3 style="margin:0;font-size:1.3rem;">' + escapeHtml(esp.codigo) + '</h3>' +
          '<span style="display:inline-block;margin-top:0.5rem;padding:0.25rem 0.75rem;background:rgba(255,255,255,0.2);border-radius:999px;font-size:0.85rem;">' + statusText + '</span>' +
          extraInfo +
          '</div>';
        container.appendChild(card);
      });
    }
  } catch (err) {
    // Silently handle
  }
}

// ============================================================
// 7. KIOSK OPTION 2 — REGISTER ENTRY (Multi-step flow)
// ============================================================

function normalizarPlaca(placa) {
  return placa.toUpperCase().replace(/[^A-Z0-9-]/g, '');
}

function mostrarPasoK2(pasoNum) {
  for (let i = 1; i <= 5; i++) {
    const paso = document.getElementById('k2-paso' + i + '-' + getNombrePasoK2(i));
    if (paso) paso.classList.add('oculto');
  }
  const target = document.getElementById('k2-paso' + pasoNum + '-' + getNombrePasoK2(pasoNum));
  if (target) target.classList.remove('oculto');
}

function getNombrePasoK2(num) {
  const nombres = { 1: 'identificacion', 2: 'recomendacion', 3: 'seleccion-manual', 4: 'confirmacion', 5: 'exito' };
  return nombres[num] || '';
}

function resetearEntrada() {
  k2EspaciosLibres = [];
  k2Recomendado = null;
  k2PlacaActual = '';
  k2EspacioSeleccionado = null;
  const input = document.getElementById('k2-input-placa');
  if (input) input.value = '';
  const msgErr = document.getElementById('k2-mensaje-error-paso1');
  if (msgErr) {
    msgErr.textContent = '';
    msgErr.classList.add('oculto');
  }
  mostrarPasoK2(1);
}

async function verificarDisponibilidadPlaca() {
  const input = document.getElementById('k2-input-placa');
  const placa = normalizarPlaca(input ? input.value : '');
  const msgErr = document.getElementById('k2-mensaje-error-paso1');

  if (msgErr) {
    msgErr.textContent = '';
    msgErr.classList.add('oculto');
  }

  if (!placa || placa.length < 3) {
    if (msgErr) {
      msgErr.textContent = 'Ingrese una placa válida (mínimo 3 caracteres).';
      msgErr.classList.remove('oculto');
    }
    return;
  }

  try {
    const res = await fetch('/api/kiosco/verificar-disponibilidad', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ placa })
    });
    const data = await res.json();

    if (!res.ok || data.error || data.valido === false) {
      if (msgErr) {
        msgErr.textContent = data.mensaje || data.error || 'Vehículo ya registrado o sin espacios disponibles.';
        msgErr.classList.remove('oculto');
      }
      return;
    }

    // Store state
    k2PlacaActual = data.placa || placa;
    k2EspaciosLibres = data.espaciosLibres || [];
    k2Recomendado = data.recomendado || null;

    // Handle "solo uno disponible"
    const alertaUltimo = document.getElementById('k2-alerta-ultimo-espacio');
    const cajaNormal = document.getElementById('k2-caja-recomendado-normal');
    const btnElegirOtro = document.getElementById('btn-k2-elegir-otro');

    if (data.soloUnoDisponible) {
      if (alertaUltimo) {
        alertaUltimo.classList.remove('oculto');
        const textoUnico = alertaUltimo.querySelector('span, p, .texto-alerta');
        if (textoUnico) textoUnico.textContent = 'Solo queda 1 espacio: ' + (data.espacioUnico || (k2Recomendado ? k2Recomendado.codigo : ''));
      }
      if (cajaNormal) cajaNormal.classList.add('oculto');
      if (btnElegirOtro) btnElegirOtro.classList.add('oculto');
    } else {
      if (alertaUltimo) alertaUltimo.classList.add('oculto');
      if (cajaNormal) cajaNormal.classList.remove('oculto');
      if (btnElegirOtro) btnElegirOtro.classList.remove('oculto');
    }

    // Set recommendation tag
    if (k2Recomendado) {
      setText('k2-espacio-recomendado-tag', k2Recomendado.codigo);
    }

    mostrarPasoK2(2);
  } catch (err) {
    if (msgErr) msgErr.textContent = 'Error de conexión. Intente nuevamente.';
  }
}

function seleccionarEspacioYConfirmar(espacio) {
  k2EspacioSeleccionado = espacio;
  setText('k2-confirm-placa', k2PlacaActual);
  setText('k2-confirm-espacio', espacio.codigo);
  setText('k2-confirm-fechahora', formatearFechaHora(new Date()));
  mostrarPasoK2(4);
}

function renderizarSeleccionManual() {
  const grid = document.getElementById('k2-manual-slots-grid');
  if (!grid) return;

  // We need all 4 spaces, so fetch resumen first
  fetch('/api/kiosco/resumen')
    .then(r => r.json())
    .then(data => {
      grid.innerHTML = '';
      if (!data.espacios) return;

      const libresIds = new Set(k2EspaciosLibres.map(e => e.id));

      data.espacios.forEach(esp => {
        const esLibre = libresIds.has(esp.id);
        const card = document.createElement('div');
        card.className = 'k2-manual-slot';
        card.style.cssText = 'border-radius:12px;padding:1.5rem;text-align:center;cursor:' + (esLibre ? 'pointer' : 'not-allowed') + ';opacity:' + (esLibre ? '1' : '0.4') + ';background:' + (esLibre ? '#22c55e' : '#6b7280') + ';color:#fff;transition:transform 0.2s;';

        card.innerHTML = '<h3 style="margin:0;font-size:1.3rem;">' + escapeHtml(esp.codigo) + '</h3>' +
          '<span style="display:inline-block;margin-top:0.5rem;padding:0.25rem 0.75rem;background:rgba(255,255,255,0.2);border-radius:999px;font-size:0.85rem;">' +
          (esLibre ? 'DISPONIBLE' : 'OCUPADO') + '</span>';

        if (esLibre) {
          card.addEventListener('click', () => {
            seleccionarEspacioYConfirmar({ id: esp.id, codigo: esp.codigo });
          });
        }
        grid.appendChild(card);
      });
    })
    .catch(() => { grid.innerHTML = '<p>Error al cargar espacios.</p>'; });
}

async function completarIngreso() {
  if (!k2EspacioSeleccionado || !k2PlacaActual) return;

  try {
    const res = await fetch('/api/kiosco/entrada', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ placa: k2PlacaActual, espacioId: k2EspacioSeleccionado.id })
    });
    const data = await res.json();

    if (data.success) {
      setText('k2-exito-espacio-tag', k2EspacioSeleccionado.codigo);
      mostrarPasoK2(5);
    } else {
      alert(data.mensaje || data.error || 'Error al registrar entrada.');
      mostrarPasoK2(2);
    }
  } catch (err) {
    alert('Error de conexión. Intente nuevamente.');
    mostrarPasoK2(2);
  }
}

// ============================================================
// 8. KIOSK OPTION 3 — REGISTER EXIT (Multi-step flow)
// ============================================================

function mostrarPasoK3(pasoNum) {
  const nombres = { 1: 'busqueda', 2: 'confirmacion', 3: 'exito' };
  for (let i = 1; i <= 3; i++) {
    const paso = document.getElementById('k3-paso' + i + '-' + nombres[i]);
    if (paso) paso.classList.add('oculto');
  }
  const target = document.getElementById('k3-paso' + pasoNum + '-' + nombres[pasoNum]);
  if (target) target.classList.remove('oculto');
}

function resetearSalida() {
  const input = document.getElementById('k3-input-placa');
  if (input) input.value = '';
  const msgErr = document.getElementById('k3-mensaje-error');
  if (msgErr) msgErr.textContent = '';
  mostrarPasoK3(1);
}

let k3PlacaSalida = '';

async function buscarVehiculoSalida() {
  const input = document.getElementById('k3-input-placa');
  const placa = normalizarPlaca(input ? input.value : '');
  const msgErr = document.getElementById('k3-mensaje-error');

  if (!placa) {
    if (msgErr) msgErr.textContent = 'Ingrese la placa del vehículo.';
    return;
  }

  try {
    const res = await fetch('/api/kiosco/buscar-salida', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ placa })
    });
    const data = await res.json();

    if (!data.encontrado) {
      if (msgErr) msgErr.textContent = data.mensaje || data.error || 'Vehículo no encontrado en el estacionamiento.';
      return;
    }

    k3PlacaSalida = placa;
    const d = data.datos || data;
    setText('k3-salida-placa', d.placa || placa);
    setText('k3-salida-espacio', d.espacio || '');
    setText('k3-salida-horaingreso', d.horaIngreso || '');
    setText('k3-salida-tiempoestancia', (d.minutosTranscurridos || 0) + ' minutos');
    setText('k3-salida-mov-id', d.movimientoId || '');
    mostrarPasoK3(2);
  } catch (err) {
    if (msgErr) msgErr.textContent = 'Error de conexión. Intente nuevamente.';
  }
}

async function confirmarSalida() {
  if (!k3PlacaSalida) return;

  try {
    const res = await fetch('/api/kiosco/salida', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ placa: k3PlacaSalida })
    });
    const data = await res.json();

    if (data.success) {
      setText('k3-exito-espacio-liberado', data.movimiento ? data.movimiento.espacio : '');
      mostrarPasoK3(3);
    } else {
      alert(data.mensaje || data.error || 'Error al registrar salida.');
    }
  } catch (err) {
    alert('Error de conexión. Intente nuevamente.');
  }
}

// ============================================================
// 9. KIOSK OPTION 4 — SPACE DETAIL
// ============================================================

async function cargarDetalleEspacio(id) {
  // Toggle active class on selector buttons
  document.querySelectorAll('.btn-selector-espacio').forEach(btn => {
    btn.classList.toggle('active', btn.dataset.espacioId === String(id));
  });

  try {
    const res = await fetch('/api/kiosco/espacio/' + id);
    const data = await res.json();

    setText('k4-card-codigo', data.codigo || '');

    const pill = document.getElementById('k4-card-estado-pill');
    if (pill) {
      pill.classList.remove('badge-verde', 'badge-rojo', 'badge-amarillo');
      if (data.estado === 'reservado' || data.estado === 'mantenimiento') {
        pill.textContent = data.estado === 'reservado' ? 'Reservado' : 'Mantenimiento';
        pill.classList.add('badge-amarillo');
      } else if (data.ocupada) {
        pill.textContent = 'Ocupado';
        pill.classList.add('badge-rojo');
      } else {
        pill.textContent = 'Disponible';
        pill.classList.add('badge-verde');
      }
    }

    const body = document.getElementById('k4-card-body');
    if (body) {
      if (data.ocupada && data.vehiculo) {
        body.innerHTML =
          '<div style="padding:1rem;">' +
          '<p><strong>🚗 Placa:</strong> ' + escapeHtml(data.vehiculo.placa || '') + '</p>' +
          '<p><strong>🕐 Hora ingreso:</strong> ' + escapeHtml(data.vehiculo.horaIngreso || '') + '</p>' +
          '<p><strong>📋 Movimiento:</strong> ' + escapeHtml(data.vehiculo.movimientoId || '') + '</p>' +
          '</div>';
      } else {
        body.innerHTML = '<div style="padding:1rem;text-align:center;color:#22c55e;"><p style="font-size:1.2rem;">✅ Este espacio está libre</p></div>';
      }
    }

    const footer = document.getElementById('k4-card-footer');
    if (footer) {
      if (!data.ocupada && data.estado !== 'reservado' && data.estado !== 'mantenimiento') {
        footer.innerHTML = '<button id="btn-k4-asignar-este" class="btn-kiosco-accion btn-accion-verde btn-grande" style="width:100%;">Asignar este espacio &rarr;</button>';
        const btnAsignar = document.getElementById('btn-k4-asignar-este');
        if (btnAsignar) {
          btnAsignar.addEventListener('click', () => {
            mostrarVistaKiosco(2);
            resetearEntrada();
          });
        }
      } else {
        footer.innerHTML = '';
      }
    }
  } catch (err) {
    const body = document.getElementById('k4-card-body');
    if (body) body.innerHTML = '<p style="padding:1rem;color:#ef4444;">Error al cargar información del espacio.</p>';
  }
}

// ============================================================
// 10. KIOSK OPTION 5 — VEHICLE LOCATOR
// ============================================================

async function localizarVehiculo() {
  const input = document.getElementById('k5-input-placa');
  const placa = normalizarPlaca(input ? input.value : '');
  const resultBox = document.getElementById('k5-resultado-box');
  const errorBox = document.getElementById('k5-error-box');

  if (resultBox) resultBox.classList.add('oculto');
  if (errorBox) errorBox.classList.add('oculto');

  if (!placa) {
    if (errorBox) {
      errorBox.classList.remove('oculto');
      errorBox.textContent = 'Ingrese la placa del vehículo.';
    }
    return;
  }

  try {
    const res = await fetch('/api/kiosco/buscar-vehiculo', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ placa })
    });
    const data = await res.json();

    if (data.encontrado) {
      if (resultBox) resultBox.classList.remove('oculto');
      setText('k5-res-espacio', data.espacio || '');
      const detalles = document.getElementById('k5-res-detalles');
      if (detalles) {
        let info = '';
        if (data.horaIngreso) info += '<p><strong>Hora ingreso:</strong> ' + escapeHtml(data.horaIngreso) + '</p>';
        if (data.tiempoMinutos !== undefined) info += '<p><strong>Tiempo:</strong> ' + data.tiempoMinutos + ' minutos</p>';
        if (data.indicaciones) info += '<p><strong>Indicaciones:</strong> ' + escapeHtml(data.indicaciones) + '</p>';
        detalles.innerHTML = info;
      }
    } else {
      if (errorBox) {
        errorBox.classList.remove('oculto');
        errorBox.textContent = data.mensaje || data.error || 'Vehículo no encontrado.';
      }
    }
  } catch (err) {
    if (errorBox) {
      errorBox.classList.remove('oculto');
      errorBox.textContent = 'Error de conexión. Intente nuevamente.';
    }
  }
}

// ============================================================
// 13. KIOSK OPTION 8 — ASSISTANCE
// ============================================================

async function llamarOperador() {
  try {
    const res = await fetch('/api/kiosco/asistencia', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ tipo: 'LLAMADA_OPERADOR', mensaje: 'Conductor solicita asistencia inmediata' })
    });
    const data = await res.json();
    const msgEl = document.getElementById('k8-mensaje-confirmacion');
    if (msgEl) {
      msgEl.classList.remove('oculto');
      msgEl.textContent = data.mensaje || 'Se ha notificado al operador. Por favor espere asistencia.';
    }
  } catch (err) {
    const msgEl = document.getElementById('k8-mensaje-confirmacion');
    if (msgEl) {
      msgEl.classList.remove('oculto');
      msgEl.textContent = 'Error de conexión. Intente solicitar asistencia nuevamente.';
    }
  }
}

async function enviarReporte() {
  // Gather selected tipo and placa from form elements in option 8
  const tipoSelect = document.querySelector('#kiosco-vista-opcion8 select, #kiosco-vista-opcion8 [name="tipo"]');
  const placaInput = document.querySelector('#kiosco-vista-opcion8 input[type="text"], #k8-input-placa');

  const tipo = tipoSelect ? tipoSelect.value : 'REPORTE_PROBLEMA';
  const placa = placaInput ? normalizarPlaca(placaInput.value) : '';
  const mensaje = 'Reporte enviado desde kiosco - Tipo: ' + tipo + (placa ? ' - Placa: ' + placa : '');

  try {
    const res = await fetch('/api/kiosco/asistencia', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ tipo, mensaje, placa })
    });
    const data = await res.json();
    const msgEl = document.getElementById('k8-mensaje-confirmacion');
    if (msgEl) {
      msgEl.classList.remove('oculto');
      msgEl.textContent = data.mensaje || 'Reporte enviado exitosamente.';
    }
  } catch (err) {
    const msgEl = document.getElementById('k8-mensaje-confirmacion');
    if (msgEl) {
      msgEl.classList.remove('oculto');
      msgEl.textContent = 'Error al enviar el reporte. Intente nuevamente.';
    }
  }
}

// ============================================================
// 14. ADMIN MODE
// ============================================================

async function cargarDatosAdmin() {
  if (!esAdmin()) return;

  try {
    const res = await fetch('/api/admin/movimientos', {
      headers: authHeaders()
    });

    if (res.status === 401 || res.status === 403) {
      cerrarSesionAdmin();
      return;
    }

    const data = await res.json();

    // Stats
    if (data.resumen) {
      setText('stat-total-entradas', data.resumen.entradas || 0);
      setText('stat-total-salidas', data.resumen.salidas || 0);
      setText('stat-pico-aforo', data.resumen.picoAforo || data.resumen.pico || 0);
      setText('stat-incidencias-pendientes', data.resumen.incidenciasPendientes || (data.incidencias ? data.incidencias.length : 0));
    }

    // Fetch current spaces for admin cards
    const resResumen = await fetch('/api/kiosco/resumen');
    const resumenData = await resResumen.json();

    // Actualizar estado visual de barreras en Admin
    if (resumenData.barreras) {
      actualizarEstadoVisualBarreraAdmin('entrada', resumenData.barreras.entrada);
      actualizarEstadoVisualBarreraAdmin('salida', resumenData.barreras.salida);
    }

    // Render space cards
    const container = document.getElementById('admin-espacios-cards');
    if (container && resumenData.espacios) {
      container.innerHTML = '';
      resumenData.espacios.forEach(esp => {
        const card = document.createElement('div');
        card.className = 'admin-espacio-card';
        card.style.cssText = 'border:1px solid rgba(255,255,255,0.12);border-radius:14px;padding:1.25rem;background:#111827;color:#f8fafc;';

        let statusColor = '#10b981';
        let statusLabel = 'Disponible';
        if (esp.estado === 'reservado') { statusColor = '#f59e0b'; statusLabel = 'Reservado'; }
        else if (esp.estado === 'mantenimiento') { statusColor = '#f97316'; statusLabel = 'Mantenimiento'; }
        else if (esp.ocupada) { statusColor = '#ef4444'; statusLabel = 'Ocupado'; }

        let vehicleInfo = '';
        if (esp.ocupada && esp.vehiculo) {
          vehicleInfo = '<p style="margin:0.5rem 0;font-size:0.9rem;color:#e2e8f0;">Placa: <strong>' + escapeHtml(esp.vehiculo.placa || '') + '</strong></p>' +
            '<p style="margin:0.25rem 0;font-size:0.82rem;color:#94a3b8;">Ingreso: ' + escapeHtml(esp.vehiculo.horaIngreso || '') + '</p>';
        } else {
          vehicleInfo = '<p style="margin:0.5rem 0;font-size:0.85rem;color:#94a3b8;">Sin vehículo asignado</p>';
        }

        let actions = '<div style="margin-top:1rem;display:flex;gap:0.5rem;flex-wrap:wrap;">';

        if (esp.ocupada) {
          actions += '<button class="btn-admin-liberar" data-espacio-id="' + esp.id + '" style="padding:0.45rem 0.85rem;border:none;border-radius:8px;background:#ef4444;color:#fff;cursor:pointer;font-size:0.85rem;font-weight:600;">Liberar</button>';
        }

        actions += '<select class="select-admin-estado" data-espacio-id="' + esp.id + '" style="padding:0.45rem 0.65rem;border:1px solid rgba(255,255,255,0.18);border-radius:8px;font-size:0.85rem;background:#1e293b;color:#f8fafc;">' +
          '<option value="disponible"' + (esp.estado === 'disponible' ? ' selected' : '') + '>Disponible</option>' +
          '<option value="reservado"' + (esp.estado === 'reservado' ? ' selected' : '') + '>Reservado</option>' +
          '<option value="mantenimiento"' + (esp.estado === 'mantenimiento' ? ' selected' : '') + '>Mantenimiento</option>' +
          '</select>';
        actions += '</div>';

        card.innerHTML =
          '<div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:0.5rem;">' +
          '<h3 style="margin:0;font-size:1.15rem;color:#f8fafc;">' + escapeHtml(esp.codigo) + '</h3>' +
          '<span style="padding:0.22rem 0.65rem;border-radius:999px;font-size:0.78rem;font-weight:600;color:#fff;background:' + statusColor + ';">' + statusLabel + '</span>' +
          '</div>' +
          vehicleInfo +
          actions;

        container.appendChild(card);
      });

      // Event delegation for admin space actions
      container.querySelectorAll('.btn-admin-liberar').forEach(btn => {
        btn.addEventListener('click', async () => {
          const espacioId = parseInt(btn.dataset.espacioId, 10);
          const motivo = prompt('Motivo para liberar el espacio:') || 'Liberado por administrador';
          try {
            resetearTimeoutAdmin();
            const r = await fetch('/api/admin/liberar-espacio', {
              method: 'POST',
              headers: authHeaders(),
              body: JSON.stringify({ espacioId, motivo })
            });
            const d = await r.json();
            if (d.success) {
              alert('Espacio liberado correctamente.');
              cargarDatosAdmin();
            } else {
              alert(d.mensaje || d.error || 'Error al liberar espacio.');
            }
          } catch (err) {
            alert('Error de conexión.');
          }
        });
      });

      container.querySelectorAll('.select-admin-estado').forEach(sel => {
        sel.addEventListener('change', async () => {
          const espacioId = parseInt(sel.dataset.espacioId, 10);
          const estado = sel.value;
          try {
            resetearTimeoutAdmin();
            const r = await fetch('/api/admin/cambiar-estado-espacio', {
              method: 'POST',
              headers: authHeaders(),
              body: JSON.stringify({ espacioId, estado })
            });
            const d = await r.json();
            if (d.success) {
              cargarDatosAdmin();
            } else {
              alert(d.mensaje || d.error || 'Error al cambiar estado.');
            }
          } catch (err) {
            alert('Error de conexión.');
          }
        });
      });
    }

    // Render movements table
    const tbody = document.getElementById('cuerpo-tabla-movimientos');
    if (tbody && data.movimientos) {
      tbody.innerHTML = '';
      data.movimientos.forEach(mov => {
        const tr = document.createElement('tr');
        tr.innerHTML =
          '<td>' + escapeHtml(mov.id || '') + '</td>' +
          '<td>' + escapeHtml(mov.tipo || '') + '</td>' +
          '<td>' + escapeHtml(mov.placa || '') + '</td>' +
          '<td>' + escapeHtml(mov.espacio || '') + '</td>' +
          '<td>' + escapeHtml(mov.fechaHora || mov.timestamp || '') + '</td>' +
          '<td>' + escapeHtml(mov.estado || '') + '</td>';
        tbody.appendChild(tr);
      });
    }

  } catch (err) {
    // Handle silently
  }
}

async function aplicarFiltrosAdmin() {
  if (!esAdmin()) return;
  resetearTimeoutAdmin();

  const placa = (document.getElementById('filtro-placa-admin') || {}).value || '';
  const espacio = (document.getElementById('filtro-espacio-admin') || {}).value || '';

  let url = '/api/admin/movimientos?';
  if (placa) url += 'placa=' + encodeURIComponent(placa) + '&';
  if (espacio) url += 'espacio=' + encodeURIComponent(espacio);

  try {
    const res = await fetch(url, { headers: authHeaders() });
    const data = await res.json();

    const tbody = document.getElementById('cuerpo-tabla-movimientos');
    if (tbody && data.movimientos) {
      tbody.innerHTML = '';
      data.movimientos.forEach(mov => {
        const tr = document.createElement('tr');
        tr.innerHTML =
          '<td>' + escapeHtml(mov.id || '') + '</td>' +
          '<td>' + escapeHtml(mov.tipo || '') + '</td>' +
          '<td>' + escapeHtml(mov.placa || '') + '</td>' +
          '<td>' + escapeHtml(mov.espacio || '') + '</td>' +
          '<td>' + escapeHtml(mov.fechaHora || mov.timestamp || '') + '</td>' +
          '<td>' + escapeHtml(mov.estado || '') + '</td>';
        tbody.appendChild(tr);
      });
    }
  } catch (err) {
    alert('Error al filtrar movimientos.');
  }
}

function descargarCSV() {
  if (!esAdmin()) return;
  resetearTimeoutAdmin();
  const token = obtenerToken();
  window.open('/api/admin/reporte-csv?token=' + encodeURIComponent(token), '_blank');
}

// ============================================================
// 15. BARRIER CONTROL (Admin)
// ============================================================

function actualizarEstadoVisualBarreraAdmin(barrera, estado) {
  const badge = document.getElementById('admin-estado-barrera-' + barrera);
  if (!badge) return;
  const abierta = estado === 'abierta';
  badge.textContent = abierta ? 'ABIERTA' : 'CERRADA';
  badge.classList.remove('badge-green', 'badge-verde', 'badge-red', 'badge-rojo');
  badge.classList.add(abierta ? 'badge-green' : 'badge-red');
}

async function controlarBarrera(barrera, accion) {
  if (!esAdmin()) return;
  resetearTimeoutAdmin();

  try {
    const res = await fetch('/api/admin/barrera', {
      method: 'POST',
      headers: authHeaders(),
      body: JSON.stringify({ barrera, accion })
    });
    const data = await res.json();
    if (data.success && data.barreras) {
      actualizarEstadoVisualBarreraAdmin(barrera, data.barreras[barrera]);
      actualizarEstadoPublico();
    } else if (!data.success) {
      alert(data.mensaje || data.error || 'Error al controlar barrera.');
    }
  } catch (err) {
    alert('Error de conexión al controlar barrera.');
  }
}

// Make it globally accessible
window.controlarBarrera = controlarBarrera;

// ============================================================
// CREDENTIAL CHANGE MODAL
// ============================================================

function abrirModalClave() {
  const modal = document.getElementById('modal-cambio-clave');
  if (modal) modal.classList.remove('oculto');
}

function cerrarModalClave() {
  const modal = document.getElementById('modal-cambio-clave');
  if (modal) modal.classList.add('oculto');
}

async function cambiarCredenciales(e) {
  e.preventDefault();
  if (!esAdmin()) return;
  resetearTimeoutAdmin();

  const form = e.target;
  const nuevoUsuario = form.querySelector('[name="nuevoUsuario"], #input-nuevo-usuario');
  const nuevaPassword = form.querySelector('[name="nuevaPassword"], #input-nueva-password');
  const nuevoPin = form.querySelector('[name="nuevoPin"], #input-nuevo-pin');

  const body = {};
  if (nuevoUsuario && nuevoUsuario.value) body.nuevoUsuario = nuevoUsuario.value;
  if (nuevaPassword && nuevaPassword.value) body.nuevaPassword = nuevaPassword.value;
  if (nuevoPin && nuevoPin.value) body.nuevoPin = nuevoPin.value;

  try {
    const res = await fetch('/api/admin/cambiar-clave', {
      method: 'POST',
      headers: authHeaders(),
      body: JSON.stringify(body)
    });
    const data = await res.json();
    if (data.success) {
      alert('Credenciales actualizadas correctamente.');
      cerrarModalClave();
    } else {
      alert(data.mensaje || data.error || 'Error al cambiar credenciales.');
    }
  } catch (err) {
    alert('Error de conexión.');
  }
}

// ============================================================
// ON-SCREEN KEYBOARD SETUP
// ============================================================

function aplicarFormatoPlacaConGuion(input, prevLength) {
  let val = (input.value || '').toUpperCase().replace(/[^A-Z0-9-]/g, '');
  const sinGuion = val.replace(/-/g, '');
  const escribiendo = val.length >= prevLength;

  // Auto-insertar '-' después de las primeras 3 letras al ir escribiendo (ej. ABC -> ABC-)
  if (escribiendo && sinGuion.length >= 3 && !val.includes('-')) {
    if (/^[A-Z]{3}/.test(sinGuion)) {
      val = sinGuion.slice(0, 3) + '-' + sinGuion.slice(3, 7);
    }
  }

  if (val.length > 8) val = val.slice(0, 8);
  input.value = val;
}

function configurarTeclado(tecladoId, inputId) {
  const teclado = document.getElementById(tecladoId);
  const input = document.getElementById(inputId);
  if (!teclado || !input) return;

  let ultimaLongitud = input.value.length;

  input.addEventListener('input', () => {
    aplicarFormatoPlacaConGuion(input, ultimaLongitud);
    ultimaLongitud = input.value.length;
  });

  // Excluir botones de acción (.btn-tecla-accion) para que Borrar/Limpiar no escriban texto
  teclado.querySelectorAll('.btn-tecla:not(.btn-tecla-accion)').forEach(btn => {
    btn.addEventListener('click', () => {
      const tecla = (btn.dataset.tecla || btn.textContent || '').trim();
      if (!tecla || input.value.length >= 8) return;
      ultimaLongitud = input.value.length;
      input.value += tecla;
      input.dispatchEvent(new Event('input'));
    });
  });

  const borrar = teclado.querySelector('#btn-tecla-borrar') || teclado.querySelector('[data-accion="borrar"]');
  if (borrar) {
    borrar.addEventListener('click', (e) => {
      e.stopPropagation();
      ultimaLongitud = input.value.length;
      input.value = input.value.slice(0, -1);
      ultimaLongitud = input.value.length;
    });
  }

  const limpiar = teclado.querySelector('#btn-tecla-limpiar') || teclado.querySelector('[data-accion="limpiar"]');
  if (limpiar) {
    limpiar.addEventListener('click', (e) => {
      e.stopPropagation();
      input.value = '';
      ultimaLongitud = 0;
    });
  }
}

// ============================================================
// UTILITY FUNCTIONS
// ============================================================

function setText(id, text) {
  const el = document.getElementById(id);
  if (el) el.textContent = text;
}

function escapeHtml(str) {
  const div = document.createElement('div');
  div.textContent = String(str);
  return div.innerHTML;
}

function formatearFechaHora(date) {
  const dd = String(date.getDate()).padStart(2, '0');
  const mmm = String(date.getMonth() + 1).padStart(2, '0');
  const yyyy = date.getFullYear();
  const hh = String(date.getHours()).padStart(2, '0');
  const min = String(date.getMinutes()).padStart(2, '0');
  const ss = String(date.getSeconds()).padStart(2, '0');
  return dd + '/' + mmm + '/' + yyyy + ' ' + hh + ':' + min + ':' + ss;
}

// ============================================================
// 16. SMOOTH SCROLLING & DYNAMIC PUBLIC SECTION NAVIGATION
// ============================================================

const PUBLIC_SECTION_IDS = [
  'inicio',
  'nosotros',
  'producto',
  'como-funciona',
  'simulacion',
  'monitoreo',
  'desarrollo',
  'codigo',
  'resultados',
  'equipo',
  'contacto'
];

function mostrarSeccionPublica(sectionId, scrollToTop = true) {
  const targetId = PUBLIC_SECTION_IDS.includes(sectionId) ? sectionId : 'inicio';
  const sections = document.querySelectorAll('#modo-publico .main-public-content > section[id]');

  sections.forEach(sec => {
    if (sec.id === targetId) {
      sec.classList.remove('oculto');
      sec.classList.add('is-visible');
    } else {
      sec.classList.add('oculto');
    }
  });

  // Marcar como activo el enlace correspondiente en la barra de navegación
  const navLinks = document.querySelectorAll('#nav-menu-links .nav-link');
  const dropdownLinks = document.querySelectorAll('#nav-menu-links .nav-dropdown-link');

  navLinks.forEach(link => {
    const href = link.getAttribute('href');
    if (href === '#' + targetId) {
      link.classList.add('active');
      link.setAttribute('aria-current', 'page');
    } else {
      link.classList.remove('active');
      link.removeAttribute('aria-current');
    }
  });

  dropdownLinks.forEach(subLink => {
    const href = subLink.getAttribute('href');
    if (href === '#' + targetId) {
      subLink.classList.add('active');
      subLink.setAttribute('aria-current', 'page');
      const parentDropdown = subLink.closest('.nav-dropdown');
      const parentToggle = parentDropdown ? parentDropdown.querySelector('.nav-dropdown-toggle') : null;
      if (parentToggle) parentToggle.classList.add('active');
    } else {
      subLink.classList.remove('active');
      subLink.removeAttribute('aria-current');
    }
  });

  // Cerrar menú móvil y desplegables si están abiertos
  const navMenu = document.getElementById('nav-menu-links');
  if (navMenu) {
    navMenu.classList.remove('nav-open');
  }
  const btnMobileToggle = document.getElementById('btn-nav-mobile');
  if (btnMobileToggle) {
    btnMobileToggle.setAttribute('aria-expanded', 'false');
  }
  document.querySelectorAll('#nav-menu-links .nav-dropdown.open').forEach(dd => {
    dd.classList.remove('open');
    const toggle = dd.querySelector('.nav-dropdown-toggle');
    if (toggle) toggle.setAttribute('aria-expanded', 'false');
  });

  // Asegurar que los encabezados/elementos animados dentro de la sección visible no queden ocultos por ScrollTrigger
  const activeSection = document.getElementById(targetId);
  if (activeSection && typeof gsap !== 'undefined') {
    const headings = activeSection.querySelectorAll('h1, h2');
    if (headings.length) {
      gsap.to(headings, {
        y: 0,
        opacity: 1,
        clipPath: 'inset(0 0 0% 0)',
        duration: 0.45,
        ease: 'power3.out',
        overwrite: true
      });
    }
    const lines = activeSection.querySelectorAll('.linea-galeria');
    if (lines.length) {
      gsap.to(lines, {
        scaleX: 1,
        duration: 0.6,
        ease: 'power2.out',
        overwrite: true
      });
    }
    if (typeof ScrollTrigger !== 'undefined') {
      ScrollTrigger.refresh();
    }
  }

  // Scroll suave hacia arriba si es necesario
  if (scrollToTop && window.scrollY > 0) {
    if (typeof lenis !== 'undefined' && lenis && typeof lenis.scrollTo === 'function') {
      lenis.scrollTo(0, { immediate: false });
    } else {
      window.scrollTo({ top: 0, behavior: 'smooth' });
    }
  }
}

function configurarScrollSuave() {
  // Mostrar únicamente la primera sección (#inicio) al cargar
  mostrarSeccionPublica('inicio', false);

  document.querySelectorAll('a[href^="#"]').forEach(anchor => {
    anchor.addEventListener('click', (e) => {
      const href = anchor.getAttribute('href');
      if (href && href.length > 1) {
        const targetId = href.slice(1);
        if (PUBLIC_SECTION_IDS.includes(targetId)) {
          e.preventDefault();
          mostrarSeccionPublica(targetId, true);
          return;
        }
        const target = document.querySelector(href);
        if (target) {
          e.preventDefault();
          target.scrollIntoView({ behavior: 'smooth' });
        }
      }
    });
  });
}

// ============================================================
// 17. INITIALIZATION
// ============================================================

document.addEventListener('DOMContentLoaded', () => {
  // ---- Mode switching buttons ----
  const btnIniciarKioscoNav = document.getElementById('btn-iniciar-kiosco-nav');
  const btnLanzarKioscoHero = document.getElementById('btn-lanzar-kiosco-hero');
  const btnProbarKioscoContacto = document.getElementById('btn-probar-kiosco-contacto');
  const btnAdminIrPublico = document.getElementById('btn-admin-ir-publico');
  const btnAdminIrKiosco = document.getElementById('btn-admin-ir-kiosco');
  const btnCerrarSesion = document.getElementById('btn-cerrar-sesion-admin');

  if (btnIniciarKioscoNav) btnIniciarKioscoNav.addEventListener('click', () => cambiarModo('kiosco'));
  if (btnLanzarKioscoHero) btnLanzarKioscoHero.addEventListener('click', () => cambiarModo('kiosco'));
  if (btnProbarKioscoContacto) btnProbarKioscoContacto.addEventListener('click', () => cambiarModo('kiosco'));
  if (btnAdminIrPublico) btnAdminIrPublico.addEventListener('click', () => cambiarModo('publico'));
  if (btnAdminIrKiosco) btnAdminIrKiosco.addEventListener('click', () => cambiarModo('kiosco'));
  if (btnCerrarSesion) btnCerrarSesion.addEventListener('click', cerrarSesionAdmin);

  // ---- Admin auth ----
  const btnAbrirModalAdmin = document.getElementById('btn-abrir-modal-admin');
  if (btnAbrirModalAdmin) btnAbrirModalAdmin.addEventListener('click', abrirModalPin);

  const btnDesbloqueoKiosco = document.getElementById('btn-desbloqueo-kiosco');
  if (btnDesbloqueoKiosco) btnDesbloqueoKiosco.addEventListener('click', abrirModalPin);

  document.addEventListener('keydown', (e) => {
    if (e.ctrlKey && e.shiftKey && (e.key === 'A' || e.key === 'a')) {
      e.preventDefault();
      abrirModalPin();
    }
    if (e.ctrlKey && e.shiftKey && (e.key === 'K' || e.key === 'k')) {
      e.preventDefault();
      const enKiosco = document.body.classList.contains('vista-kiosco');
      cambiarModo(enKiosco ? 'publico' : 'kiosco');
    }
  });

  const formPin = document.getElementById('form-verificar-pin');
  if (formPin) formPin.addEventListener('submit', verificarPin);

  const btnCancelarPin = document.getElementById('btn-cancelar-pin');
  if (btnCancelarPin) btnCancelarPin.addEventListener('click', cerrarModalPin);

  const btnCerrarModalPin = document.getElementById('btn-cerrar-modal-pin');
  if (btnCerrarModalPin) btnCerrarModalPin.addEventListener('click', cerrarModalPin);

  // ---- Kiosk menu navigation ----
  document.querySelectorAll('.kiosco-tile-btn[data-opcion]').forEach(tile => {
    tile.addEventListener('click', () => {
      const opcion = parseInt(tile.dataset.opcion, 10);
      mostrarVistaKiosco(opcion);

      // Load data when entering specific options
      if (opcion === 1) cargarDisponibilidad();
      if (opcion === 2) resetearEntrada();
      if (opcion === 3) resetearSalida();
    });
  });

  document.querySelectorAll('.btn-regresar-menu').forEach(btn => {
    btn.addEventListener('click', mostrarMenuKiosco);
  });

  // ---- On-screen keyboards ----
  configurarTeclado('teclado-tactil-entrada', 'k2-input-placa');
  configurarTeclado('teclado-tactil-salida', 'k3-input-placa');

  // ---- Option 1 — Availability ----
  const btnK1IrEntrada = document.getElementById('btn-k1-ir-entrada');
  if (btnK1IrEntrada) btnK1IrEntrada.addEventListener('click', () => {
    mostrarVistaKiosco(2);
    resetearEntrada();
  });

  // ---- Option 2 — Entry flow ----
  const btnVerificarPlaca = document.getElementById('k2-btn-verificar-placa');
  if (btnVerificarPlaca) btnVerificarPlaca.addEventListener('click', verificarDisponibilidadPlaca);

  const btnAceptarRec = document.getElementById('btn-k2-aceptar-recomendado');
  if (btnAceptarRec) btnAceptarRec.addEventListener('click', () => {
    if (k2Recomendado) seleccionarEspacioYConfirmar(k2Recomendado);
  });

  const btnElegirOtro = document.getElementById('btn-k2-elegir-otro');
  if (btnElegirOtro) btnElegirOtro.addEventListener('click', () => {
    mostrarPasoK2(3);
    renderizarSeleccionManual();
  });

  const btnVolverRecom = document.getElementById('btn-k2-volver-a-recom');
  if (btnVolverRecom) btnVolverRecom.addEventListener('click', () => mostrarPasoK2(2));

  const btnCompletarIngreso = document.getElementById('btn-k2-completar-ingreso');
  if (btnCompletarIngreso) btnCompletarIngreso.addEventListener('click', completarIngreso);

  const btnK2Terminar = document.getElementById('btn-k2-terminar');
  if (btnK2Terminar) btnK2Terminar.addEventListener('click', () => {
    resetearEntrada();
    mostrarMenuKiosco();
  });

  // ---- Option 3 — Exit flow ----
  const btnBuscarSalida = document.getElementById('k3-btn-buscar-vehiculo');
  if (btnBuscarSalida) btnBuscarSalida.addEventListener('click', buscarVehiculoSalida);

  const btnConfirmarSalida = document.getElementById('btn-k3-confirmar-salida');
  if (btnConfirmarSalida) btnConfirmarSalida.addEventListener('click', confirmarSalida);

  const btnCancelarSalida = document.getElementById('btn-k3-cancelar-salida');
  if (btnCancelarSalida) btnCancelarSalida.addEventListener('click', () => {
    resetearSalida();
  });

  const btnK3Terminar = document.getElementById('btn-k3-terminar');
  if (btnK3Terminar) btnK3Terminar.addEventListener('click', () => {
    resetearSalida();
    mostrarMenuKiosco();
  });

  // ---- Option 4 — Space detail ----
  document.querySelectorAll('.btn-selector-espacio[data-espacio-id]').forEach(btn => {
    btn.addEventListener('click', () => {
      const id = parseInt(btn.dataset.espacioId, 10);
      cargarDetalleEspacio(id);
    });
  });

  // ---- Option 5 — Vehicle locator ----
  const btnLocalizar = document.getElementById('btn-k5-localizar');
  if (btnLocalizar) btnLocalizar.addEventListener('click', localizarVehiculo);

  // ---- Option 8 — Assistance ----
  const btnLlamarOp = document.getElementById('btn-k8-llamar-operador');
  if (btnLlamarOp) btnLlamarOp.addEventListener('click', llamarOperador);

  const btnEnviarReporte = document.getElementById('btn-k8-enviar-reporte');
  if (btnEnviarReporte) btnEnviarReporte.addEventListener('click', enviarReporte);

  // ---- Admin panel ----
  const btnAplicarFiltros = document.getElementById('btn-aplicar-filtros');
  if (btnAplicarFiltros) btnAplicarFiltros.addEventListener('click', aplicarFiltrosAdmin);

  const btnDescargarCSV = document.getElementById('btn-descargar-csv');
  if (btnDescargarCSV) btnDescargarCSV.addEventListener('click', descargarCSV);

  const btnCambiarCred = document.getElementById('btn-cambiar-credenciales');
  if (btnCambiarCred) btnCambiarCred.addEventListener('click', abrirModalClave);

  const formCambioClave = document.getElementById('form-cambio-clave');
  if (formCambioClave) formCambioClave.addEventListener('submit', cambiarCredenciales);

  const btnCancelarClave = document.getElementById('btn-cancelar-clave');
  if (btnCancelarClave) btnCancelarClave.addEventListener('click', cerrarModalClave);

  const btnCerrarModalClave = document.getElementById('btn-cerrar-modal-clave');
  if (btnCerrarModalClave) btnCerrarModalClave.addEventListener('click', cerrarModalClave);

  // Admin inactivity listener
  document.addEventListener('click', () => { if (esAdmin()) resetearTimeoutAdmin(); });
  document.addEventListener('keydown', () => { if (esAdmin()) resetearTimeoutAdmin(); });

  // ---- ROI Calculator ----
  configurarROI();

  // ---- Smooth scrolling (Lenis) & GSAP ScrollTrigger Animations ----
  configurarScrollSuave();
  configurarAnimacionesEditorialGSAP();

  // ---- Clock ----
  actualizarReloj();
  clockInterval = setInterval(actualizarReloj, 1000);

  // ---- Polling en tiempo real (cada 2 segundos para todos los modos) ----
  actualizarEstadoPublico();
  pollingInterval = setInterval(() => {
    actualizarEstadoPublico();
    if (modoActual === 'kiosco') {
      actualizarHeaderKiosco();
      const op1 = document.getElementById('kiosco-vista-opcion1');
      if (op1 && !op1.classList.contains('oculto')) {
        cargarKioscoOpcion1();
      }
    } else if (modoActual === 'admin' && esAdmin()) {
      const activo = document.activeElement;
      const editando = activo && (activo.tagName === 'INPUT' || activo.tagName === 'SELECT');
      if (!editando) {
        cargarDashboardAdmin();
      }
    }
  }, 2000);

  // ---- Check URL hash ----
  if (window.location.hash === '#kiosco') {
    cambiarModo('kiosco');
  } else {
    cambiarModo('publico');
  }
});


// ============================================================
// 18. SCROLL REVEAL ANIMATIONS
// ============================================================
function configurarAnimacionesScroll() {
  const targets = document.querySelectorAll(
    '.section-block, .tech-card, .proceso-step-card, .norma-item, .space-card, .solucion-card, .roi-card, .comp-table-wrap'
  );
  if (!('IntersectionObserver' in window)) {
    targets.forEach(el => el.classList.add('is-visible'));
    return;
  }
  targets.forEach((el, idx) => {
    el.classList.add('reveal-on-scroll');
    el.style.transitionDelay = ((idx % 4) * 55) + 'ms';
  });
  const observer = new IntersectionObserver((entries) => {
    entries.forEach(entry => {
      if (entry.isIntersecting) {
        entry.target.classList.add('is-visible');
        observer.unobserve(entry.target);
      }
    });
  }, { threshold: 0.1, rootMargin: '0px 0px -25px 0px' });
  targets.forEach(el => observer.observe(el));
}


// ============================================================
// 19. LENIS SMOOTH SCROLL + GSAP SCROLLTRIGGER (EDITORIAL)
// ============================================================
function configurarAnimacionesEditorialGSAP() {
  // 1. Lenis Smooth Scroll
  if (typeof Lenis !== 'undefined') {
    const lenis = new Lenis({
      duration: 1.15,
      easing: (t) => Math.min(1, 1.001 - Math.pow(2, -10 * t)),
      smoothWheel: true
    });

    if (typeof gsap !== 'undefined' && typeof ScrollTrigger !== 'undefined') {
      lenis.on('scroll', ScrollTrigger.update);
      gsap.ticker.add((time) => {
        lenis.raf(time * 1000);
      });
      gsap.ticker.lagSmoothing(0);
    } else {
      function raf(time) {
        lenis.raf(time);
        requestAnimationFrame(raf);
      }
      requestAnimationFrame(raf);
    }
  }

  // Fallback if GSAP is not loaded
  if (typeof gsap === 'undefined' || typeof ScrollTrigger === 'undefined') {
    configurarAnimacionesScroll();
    return;
  }

  gsap.registerPlugin(ScrollTrigger);

  // 2. Text Reveal (h1, h2 with y: 40, opacity: 0, clip-path)
  gsap.utils.toArray('#modo-publico h1, #modo-publico h2').forEach((heading) => {
    gsap.fromTo(
      heading,
      {
        y: 40,
        opacity: 0,
        clipPath: 'inset(0 0 100% 0)'
      },
      {
        y: 0,
        opacity: 1,
        clipPath: 'inset(0 0 0% 0)',
        duration: 0.9,
        ease: 'power3.out',
        scrollTrigger: {
          trigger: heading,
          start: 'top 88%',
          once: true
        }
      }
    );
  });

  // 3. Hairline Draw (1px horizontal lines scaleX 0 -> 1 from left)
  gsap.utils.toArray('.linea-galeria').forEach((line) => {
    gsap.fromTo(
      line,
      { scaleX: 0 },
      {
        scaleX: 1,
        transformOrigin: 'left center',
        duration: 1.0,
        ease: 'power2.out',
        scrollTrigger: {
          trigger: line,
          start: 'top 90%',
          once: true
        }
      }
    );
  });

  // 4. Number Counters (Track Record)
  gsap.utils.toArray('.gs-counter').forEach((el) => {
    const target = parseFloat(el.dataset.target || '0');
    const prefix = el.dataset.prefix || '';
    const suffix = el.dataset.suffix || '';
    const obj = { val: 0 };

    gsap.to(obj, {
      val: target,
      duration: 1.6,
      ease: 'power2.out',
      scrollTrigger: {
        trigger: '#track-record-strip',
        start: 'top 85%',
        once: true
      },
      onUpdate: () => {
        el.textContent = prefix + Math.round(obj.val) + suffix;
      }
    });
  });

  // 5. Subtle Hero Parallax
  const heroVisual = document.getElementById('hero-parallax-block');
  if (heroVisual) {
    gsap.to(heroVisual, {
      y: -36,
      ease: 'none',
      scrollTrigger: {
        trigger: '#inicio',
        start: 'top top',
        end: 'bottom top',
        scrub: true
      }
    });
  }
}


// ============================================================
// 20. PUBLIC CONTACT FORM FEEDBACK
// ============================================================
document.addEventListener('DOMContentLoaded', () => {
  const formContacto = document.getElementById('form-contacto-publico');
  const confirmMsg = document.getElementById('contacto-confirmacion');
  if (formContacto) {
    formContacto.addEventListener('submit', (e) => {
      e.preventDefault();
      if (confirmMsg) confirmMsg.classList.remove('oculto');
      formContacto.reset();
    });
  }
});

// ============================================================
// 21. PARKSENSE HERO VIDEO — PAUSE ON SCROLL & REDUCED MOTION
// ============================================================
(function () {
  'use strict';
  const video = document.getElementById('parksense-hero-video');
  const hero  = document.getElementById('inicio');
  if (!video || !hero) return;

  const rm = window.matchMedia('(prefers-reduced-motion: reduce)');
  let inView = true;

  function syncVideo(visible) {
    if (rm.matches || !visible) {
      video.pause();
    } else {
      const p = video.play();
      if (p && typeof p.catch === 'function') p.catch(function () {});
    }
  }

  if ('IntersectionObserver' in window) {
    new IntersectionObserver(function (entries) {
      inView = entries[0].isIntersecting;
      syncVideo(inView);
    }, { threshold: 0.1 }).observe(hero);
  }

  if (rm.addEventListener) {
    rm.addEventListener('change', function () { syncVideo(inView); });
  }

  // Initial play attempt
  syncVideo(true);
})();

// ============================================================
// 21. NAVEGACIÓN MÓVIL Y PESTAÑAS INTERACTIVAS DE CÓDIGO
// ============================================================
document.addEventListener('DOMContentLoaded', () => {
  // Menú móvil y desplegables/acordeones de la Navbar
  const btnMobile = document.getElementById('btn-nav-mobile');
  const navLinks = document.getElementById('nav-menu-links');
  if (btnMobile && navLinks) {
    btnMobile.addEventListener('click', () => {
      const isOpen = navLinks.classList.toggle('nav-open');
      btnMobile.setAttribute('aria-expanded', String(isOpen));
    });
    navLinks.querySelectorAll('a.nav-link, .nav-dropdown-link').forEach(link => {
      link.addEventListener('click', () => {
        navLinks.classList.remove('nav-open');
        btnMobile.setAttribute('aria-expanded', 'false');
      });
    });

    const dropdowns = navLinks.querySelectorAll('.nav-dropdown');
    dropdowns.forEach(dd => {
      const toggle = dd.querySelector('.nav-dropdown-toggle');
      if (!toggle) return;
      toggle.addEventListener('click', (e) => {
        e.stopPropagation();
        const willOpen = !dd.classList.contains('open');
        dropdowns.forEach(other => {
          if (other !== dd) {
            other.classList.remove('open');
            const otherToggle = other.querySelector('.nav-dropdown-toggle');
            if (otherToggle) otherToggle.setAttribute('aria-expanded', 'false');
          }
        });
        dd.classList.toggle('open', willOpen);
        toggle.setAttribute('aria-expanded', String(willOpen));
      });
    });

    document.addEventListener('click', (e) => {
      if (!navLinks.contains(e.target)) {
        dropdowns.forEach(dd => {
          dd.classList.remove('open');
          const toggle = dd.querySelector('.nav-dropdown-toggle');
          if (toggle) toggle.setAttribute('aria-expanded', 'false');
        });
      }
    });
  }

  // Pestañas interactivas de la sección #codigo (PSeInt / Java / ESP32)
  const tabBtns = document.querySelectorAll('.codigo-tab-btn');
  const tabPanels = document.querySelectorAll('.codigo-panel');
  tabBtns.forEach(btn => {
    btn.addEventListener('click', () => {
      const targetTab = btn.dataset.tab;
      const panel = document.getElementById('tab-panel-' + targetTab);
      if (!panel) return;

      tabBtns.forEach(b => b.classList.remove('active'));
      tabPanels.forEach(p => p.classList.remove('active'));
      btn.classList.add('active');

      // Reiniciar animación CSS limpiamente en cada cambio de pestaña
      void panel.offsetWidth;
      panel.classList.add('active');
    });
  });
});


