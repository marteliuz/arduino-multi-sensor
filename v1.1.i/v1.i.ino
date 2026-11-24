#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_AHTX0.h>
#include <Adafruit_BMP280.h>

#define ANCHO_PANTALLA 128
#define ALTO_PANTALLA 64
#define OLED_RESET -1

// --- DEFINICIÓN DE PINES ---
#define PIN_TRIG        2   // Trigger del HC-SR04 (Ultrasonido)
#define PIN_ECHO        3   // Echo del HC-SR04 (Ultrasonido)
#define PIN_AGUA_POWER  4   // Alimentación controlada del FZ0506 (evita electrólisis)
#define PIN_BUZZER      5   // Buzzer de alerta (alarma activa)
#define PIN_LDR_DO      6   // Salida Digital (DO) del módulo LM393 / LDR (Luz)
#define PIN_PIR         7   // Salida Digital (OUT) del sensor PIR HC-SR501 (Movimiento)
#define PIN_AGUA_SENSE  A0  // Lectura analógica del FZ0506 (Pluviómetro)
#define PIN_HALL_49E    A1  // Lectura analógica del Sensor Hall Lineal 49E

// --- PINES PARA LOS CIRCUITOS DE LEDS ---
#define PIN_LED_AZUL     9   // Alerta Ultrasonido / Auto en garaje (sin buzzer)
#define PIN_LED_ROJO     10  // Alarma de la casa (parpadea junto al buzzer)
#define PIN_LED_INTERIOR 11  // Luz interior (Noche + Movimiento PIR, sin buzzer)
#define PIN_LED_EXTERIOR 12  // Luz exterior (automatizada por oscuridad)

// Límite físico del recipiente (4 cm / 40 mm)
const float ALTURA_MAX_MM = 40.0;

// Umbral de proximidad en cm (Garaje / Auto)
float umbralProx = 2.5; 

// --- CALIBRACIÓN SENSOR HALL 49E (BIPOLAR) ---
const int HALL_REPOSO = 536;       // Valor sin imán
const int HALL_DELTA_UMBRAL = 70;  // Margen de desviación para considerar imán presente

// Objetos para los componentes I2C
Adafruit_SSD1306 display(ANCHO_PANTALLA, ALTO_PANTALLA, &Wire, OLED_RESET);
Adafruit_AHTX0 aht;
Adafruit_BMP280 bmp; 

// --- CONTROL DE TIEMPOS (MILLIS NO BLOQUEANTE) ---
unsigned long tiempoAnteriorSensores = 0;
const long intervaloSensores = 2000;      // Sensores ambientales cada 2 segundos

unsigned long tiempoAnteriorProximidad = 0;
const long intervaloProximidad = 150;     // Lectura rápida de proximidad cada 150 ms

unsigned long tiempoAnteriorBlink = 0;
const long intervaloBlink = 300;          // Velocidad de parpadeo de la alarma (300 ms)
bool estadoBlinkAlarma = false;

// Variables para almacenar las lecturas
float temperatura = 0.0;
float humedad = 0.0;
float presion = 0.0;
float nivelLluviaMM = 0.0;
float distanciaProximidadCm = 999.0;
int estadoLuzDO = HIGH;
int estadoPIR = LOW;
int lecturaCrudaAgua = 0;
int lecturaCruda49E = 512; 
bool puertaCerrada = false;

// Variables de Estado de la Alarma
bool sistemaArmado = false;
bool alarmaDisparada = false;

// Función de mapeo con decimales para Arduino
float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// Curva de calibración por tramos del FZ0506
float calcularNivelLluvia(int raw) {
  if (raw < 30) {
    return 0.0; 
  }
  else if (raw <= 312) {
    return mapFloat(raw, 30.0, 312.0, 0.0, 3.98);
  }
  else if (raw <= 325) {
    return mapFloat(raw, 312.0, 325.0, 3.98, 7.96);
  }
  else {
    float mm = mapFloat(raw, 325.0, 500.0, 7.96, 40.0);
    if (mm > ALTURA_MAX_MM) mm = ALTURA_MAX_MM;
    return mm;
  }
}

void setup() {
  Serial.begin(9600);

  // Configuración de pines de hardware
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW); 

  pinMode(PIN_LDR_DO, INPUT);     
  pinMode(PIN_PIR, INPUT);        

  // Configuración de pines de LEDs como salidas
  pinMode(PIN_LED_AZUL, OUTPUT);
  pinMode(PIN_LED_ROJO, OUTPUT);
  pinMode(PIN_LED_INTERIOR, OUTPUT);
  pinMode(PIN_LED_EXTERIOR, OUTPUT);

  // Apagar LEDs al iniciar
  digitalWrite(PIN_LED_AZUL, LOW);
  digitalWrite(PIN_LED_ROJO, LOW);
  digitalWrite(PIN_LED_INTERIOR, LOW);
  digitalWrite(PIN_LED_EXTERIOR, LOW);

  pinMode(PIN_AGUA_POWER, OUTPUT);
  digitalWrite(PIN_AGUA_POWER, LOW); 
  
  // Inicializar Pantalla OLED
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("Error: OLED no encontrada"));
    while (true);
  }

  // Inicializar Sensor AHT20
  if (!aht.begin()) {
    Serial.println(F("Error: AHT20 no encontrado"));
    while (true);
  }

  // Inicializar Sensor BMP280 en 0x77
  if (!bmp.begin(0x77)) { 
    Serial.println(F("Error: BMP280 no encontrado"));
    while (true);
  }

  bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,     
                  Adafruit_BMP280::SAMPLING_X2,     
                  Adafruit_BMP280::SAMPLING_X16,    
                  Adafruit_BMP280::FILTER_X16,      
                  Adafruit_BMP280::STANDBY_MS_500); 

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
}

void loop() {
  unsigned long tiempoActual = millis();

  // =========================================================================
  // 1. TAREA RÁPIDA: Sensor ultrasónico, LED Azul y Lógica de Alarma (Cada 150 ms)
  // =========================================================================
  if (tiempoActual - tiempoAnteriorProximidad >= intervaloProximidad) {
    tiempoAnteriorProximidad = tiempoActual;

    // Medición Ultrasonido (Garaje)
    digitalWrite(PIN_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);

    long duracionPulso = pulseIn(PIN_ECHO, HIGH, 20000); 
    if (duracionPulso == 0) {
      distanciaProximidadCm = 999.0;
    } else {
      distanciaProximidadCm = (duracionPulso * 0.0343) / 2.0; 
    }

    // Control del LED Azul (Auto en garaje detectado dentro del umbral)
    bool autoEnGaraje = (distanciaProximidadCm > 0 && distanciaProximidadCm <= umbralProx);
    if (autoEnGaraje) {
      digitalWrite(PIN_LED_AZUL, HIGH);
    } else {
      digitalWrite(PIN_LED_AZUL, LOW);
    }

    // Lecturas rápidas de estados digitales y analógicos críticos para la alarma
    estadoLuzDO = digitalRead(PIN_LDR_DO);      // HIGH = Noche / Oscuridad
    estadoPIR = digitalRead(PIN_PIR);           // Movimiento
    lecturaCruda49E = analogRead(PIN_HALL_49E); // Sensor Hall lineal

    // Evaluación de Puerta con Sensor Hall 49E (bipolar)
    if (abs(lecturaCruda49E - HALL_REPOSO) > HALL_DELTA_UMBRAL) {
      puertaCerrada = true;  // Imán cerca -> Puerta Cerrada
    } else {
      puertaCerrada = false; // Sin imán -> Puerta Abierta
    }

    // =====================================================================
    // MÁQUINA DE ESTADOS DE LA ALARMA
    // =====================================================================
    bool esDeNoche = (estadoLuzDO == HIGH);

    if (!esDeNoche) {
      // DÍA: Alarma desarmada y reseteada
      sistemaArmado = false;
      alarmaDisparada = false;
    } 
    else {
      // NOCHE: Evaluar armado si aún no está armada
      if (!sistemaArmado) {
        // Condiciones para armar: Auto en garaje (LED azul), Puerta cerrada y PIR sin movimiento
        if (autoEnGaraje && puertaCerrada && (estadoPIR == LOW)) {
          sistemaArmado = true;
          alarmaDisparada = false;
        }
      } 
      else {
        // SI YA ESTÁ ARMADA: Monitorear cambios/intrusiones en los sensores
        // Si el auto se va (!autoEnGaraje), la puerta se abre (!puertaCerrada) o hay movimiento (estadoPIR == HIGH)
        if (!autoEnGaraje || !puertaCerrada || (estadoPIR == HIGH)) {
          alarmaDisparada = true;
        }
      }
    }

    // =====================================================================
    // GESTIÓN DE SALIDAS DE ALARMA (Buzzer y LED Rojo parpadeantes)
    // =====================================================================
    if (alarmaDisparada) {
      // Parpadeo no bloqueante con millis()
      if (tiempoActual - tiempoAnteriorBlink >= intervaloBlink) {
        tiempoAnteriorBlink = tiempoActual;
        estadoBlinkAlarma = !estadoBlinkAlarma; // Alternar estado
      }
      digitalWrite(PIN_LED_ROJO, estadoBlinkAlarma ? HIGH : LOW);
      digitalWrite(PIN_BUZZER, estadoBlinkAlarma ? HIGH : LOW);
    } else {
      digitalWrite(PIN_LED_ROJO, LOW);
      digitalWrite(PIN_BUZZER, LOW);
    }
  }

  // =========================================================================
  // 2. TAREA PRINCIPAL: Sensores Ambientales, Lluvia, Iluminación y OLED (Cada 2s)
  // =========================================================================
  if (tiempoActual - tiempoAnteriorSensores >= intervaloSensores) {
    tiempoAnteriorSensores = tiempoActual;

    // AHT20 (Temperatura y Humedad)
    sensors_event_t humedadEvent, tempEvent;
    aht.getEvent(&humedadEvent, &tempEvent);
    temperatura = tempEvent.temperature;
    humedad = humedadEvent.relative_humidity;
    
    // BMP280 (Presión en hPa)
    presion = bmp.readPressure() / 100.0F; 

    // FZ0506 (Pluviómetro analógico con purga ADC)
    digitalWrite(PIN_AGUA_POWER, HIGH);
    delay(15); 
    analogRead(PIN_AGUA_SENSE); 
    delay(2);
    lecturaCrudaAgua = analogRead(PIN_AGUA_SENSE); 
    digitalWrite(PIN_AGUA_POWER, LOW);
    nivelLluviaMM = calcularNivelLluvia(lecturaCrudaAgua);

    // --- LÓGICA DE ILUMINACIÓN AUTOMATIZADA ---
    bool esDeNoche = (estadoLuzDO == HIGH);

    // Luz Exterior: Se enciende automáticamente de noche
    if (esDeNoche) { 
      digitalWrite(PIN_LED_EXTERIOR, HIGH);
    } else {
      digitalWrite(PIN_LED_EXTERIOR, LOW);
    }

    // Luz Interior: Se enciende SOLO de noche Y cuando hay movimiento PIR (sin buzzer)
    if (esDeNoche && (estadoPIR == HIGH)) {
      digitalWrite(PIN_LED_INTERIOR, HIGH);
    } else {
      digitalWrite(PIN_LED_INTERIOR, LOW);
    }

    // --- REPORTE DE VALORES EN MONITOR SERIE ---
    Serial.println(F("========================================"));
    Serial.print(F("TEMPERATURA [º C]:   ")); Serial.println(temperatura);
    Serial.print(F("HUMEDAD [%]:         ")); Serial.println(humedad);
    Serial.print(F("PRESION (hPa):       ")); Serial.println(presion);
    Serial.print(F("PLUVIOMETRO [Crudo]: ")); Serial.println(lecturaCrudaAgua);
    Serial.print(F("ULTRASONIDO [cm]:    ")); Serial.println(distanciaProximidadCm);
    Serial.print(F("ESTADO ALARMA:       ")); 
    if (!esDeNoche) {
      Serial.println(F("DESARMADA (De Dia)"));
    } else if (!sistemaArmado) {
      Serial.println(F("ESPERANDO CONDICIONES PARA ARMARSE"));
    } else if (alarmaDisparada) {
      Serial.println(F("¡¡ ALARMA DISPARADA (INTRUSION) ! !"));
    } else {
      Serial.println(F("ARMADA Y MONITOREANDO"));
    }

    // =========================================================================
    // RENDERIZADO EN PANTALLA OLED
    // =========================================================================
    display.clearDisplay();
    display.setTextSize(1);

    // 1. IZQUIERDA: Temperatura (## °C)
    display.setCursor(0, 0);
    display.print(temperatura, 1);
    display.write(247); 
    display.print(F("C"));

    // 2. CENTRO: Humedad (##,# %)
    display.setCursor(48, 0);
    display.print(humedad, 1);
    display.print(F("%"));

    // 3. DERECHA: Icono Día / Noche (Sol / Luna)
    if (estadoLuzDO == LOW) {
      // Sol (Día)
      display.fillCircle(114, 4, 3, SSD1306_WHITE);
      display.drawPixel(114, 0, SSD1306_WHITE);
      display.drawPixel(114, 8, SSD1306_WHITE);
      display.drawPixel(109, 4, SSD1306_WHITE);
      display.drawPixel(119, 4, SSD1306_WHITE);
    } else {
      // Luna (Noche)
      display.fillCircle(114, 4, 4, SSD1306_WHITE);
      display.fillCircle(116, 3, 3, SSD1306_BLACK);
    }

    // 4. ABAJO: 4 líneas (Presión, Lluvia, Movimiento y Estado de Alarma / Puerta)
    display.setCursor(0, 14);
    display.print(F("Pres: "));
    display.print((int)presion);
    display.print(F(" hPa"));

    display.setCursor(0, 27);
    display.print(F("Lluvia: "));
    display.print(nivelLluviaMM, 1);
    display.print(F(" mm"));

    display.setCursor(0, 40);
    display.print(F("Alarma: "));
    if (!esDeNoche) {
      display.print(F("Desarmada"));
    } else if (!sistemaArmado) {
      display.print(F("Armando..."));
    } else if (alarmaDisparada) {
      display.print(F("¡DISPARADA!"));
    } else {
      display.print(F("Armada (Activa)"));
    }

    display.setCursor(0, 53);
    display.print(F("Puerta: "));
    display.print(puertaCerrada ? F("Cerrada") : F("Abierta"));

    display.display();
  }
}