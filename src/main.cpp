// QuakExit Hub - Firmware para ESP32 (v2)
// Mismo mapa de GPIO que el esquema de Cirkit. Edge Computing: la acción crítica
// (liberar la chapa de la puerta) funciona sin Wi-Fi ni nube.
//
// Lógica de la chapa (fail-safe): relé en HIGH = bobina energizada = chapa energizada = BLOQUEADA.
// Relé en LOW (o ESP32 apagado / sin energía) = chapa liberada.

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <time.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

static constexpr char WIFI_SSID[] = "Vila";
static constexpr char WIFI_PASSWORD[] = "Vilaoff123";

static constexpr char API_LOGIN_URL[] =
    "https://quakexit-back.onrender.com/api/v1/auth/login";
static constexpr char API_COMMANDS_URL[] =
    "https://quakexit-back.onrender.com/api/v1/internal/devices/";

static constexpr char ADMIN_EMAIL[] = "admin@quakexit.com";
static constexpr char ADMIN_PASSWORD[] = "Pwv7OmGof4zXKoY8guAi7q7";

String authToken;
unsigned long tokenExpiresAt = 0;

static constexpr char DEVICE_CODE[] = "QX-482";
static constexpr char DEVICE_ALIAS[] = "QuakExit Hub Prototype";

enum RegistrationStatus {
    REGISTERED,
    NOT_REGISTERED,
    CHECK_FAILED,
    REGISTRATION_CONFLICT
};

struct SeismicEvent {
    float ax;
    float ay;
    float az;
    double freqHz;
    int battery;
    time_t timestamp;
};

void sendSeismicEventTask(void* parameter);
void sendSeismicEventAsync(float x, float y, float z);
int readAnalogPercentage(int pin);

int readAnalogPercentage(int pin) {
    int rawValue = analogRead(pin);
    return constrain(map(rawValue, 0, 4095, 0, 100), 0, 100);
}

void syncClock() {
    configTime(0, 0, "pool.ntp.org", "time.nist.gov");

    struct tm timeInfo;

    if (getLocalTime(&timeInfo, 10000)) {
        Serial.println("Clock synchronized!");
    } else {
        Serial.println("Warning: Unable to synchronize clock");
    }
}



// ---------- Pines ----------
static constexpr int PIN_RELAY = 26;   // relé de la chapa electromagnética
static constexpr int PIN_SDA = 21;     // I2C: datos (MPU6050)
static constexpr int PIN_SCL = 22;     // I2C: reloj (MPU6050)
static constexpr int PIN_RED = 15;      // LED rojo: emergencia
static constexpr int PIN_YELLOW = 2;  // LED amarillo: precaución
static constexpr int PIN_GREEN = 4;   // LED verde: normal
static constexpr int PIN_LIGHTS = 5;   // luces de emergencia (LED blanco)
static constexpr int PIN_BUZZER = 23;  // buzzer activo
static constexpr int PIN_BUTTON = 32;  // INPUT_PULLUP, botón a GND
static constexpr int PIN_BATTERY = 34; // ADC, divisor 100k/100k
static constexpr int PIN_MAINS = 35;   // ADC, divisor desde el adaptador de 5V

// ---------- Parámetros ajustables ----------
static constexpr uint8_t MPU_ADDR = 0x68;
static constexpr float TRIP_DELTA_G = 0.28f;       // cambio entre muestras (US10: sensibilidad)
static constexpr uint8_t WINDOW_SAMPLES = 10;      // ventana deslizante (10 x 20 ms)
static constexpr uint8_t TRIP_HITS = 3;            // golpes necesarios dentro de la ventana
static constexpr uint8_t MAX_READ_FAILS = 5;       // fallos I2C seguidos -> fail-safe
static constexpr uint32_t DRILL_MS = 10000UL;      // duración del simulacro (usar 60000 en pruebas reales)
static constexpr uint32_t BACKEND_TEST_DRILL_MS = 5000UL;
static constexpr uint32_t REARM_HOLD_MS = 3000UL;  // tiempo de botón presionado para rearmar
static constexpr uint32_t REARM_QUIET_MS = 5000UL; // tiempo sin movimiento exigido para rearmar
static constexpr uint32_t REPORT_MS = 5000UL;      // cada cuánto se imprime el estado

// Divisor de la red: R1=10k (arriba), R2=15k (abajo) -> 5V se convierte en 3.0V (seguro para el ADC).
static constexpr float MAINS_RATIO = 15.0f / (10.0f + 15.0f);
static constexpr float MAINS_LOST_V = 3.5f; // por debajo -> modo respaldo
static constexpr float MAINS_BACK_V = 4.3f; // por encima -> red restablecida
// Divisor de la batería 100k/100k.
static constexpr float BATT_RATIO = 0.5f;
static constexpr float BATT_LOW_V = 3.5f; // por debajo -> batería baja

// ---------- Estado ----------
enum class State
{
  NORMAL,
  DRILL,
  EMERGENCY
};

State state = State::NORMAL;

bool backupMode = false; // true si se perdió la energía de la red
bool batteryLow = false; // true si la batería está por debajo del umbral
bool sensorOk = false;   // true si el MPU6050 responde
uint8_t readFails = 0;   // fallos de lectura consecutivos

uint32_t drillStarted = 0;
uint32_t currentDrillDurationMs = DRILL_MS;
uint32_t lastSensorMs = 0;
uint32_t lastReportMs = 0;
uint32_t lastMotionMs = 0;

uint16_t motionHistory = 0; // el bit i vale 1 si la muestra i superó el umbral
float prevX = 0, prevY = 0, prevZ = 0;
bool havePrevious = false;

bool lastRawButton = HIGH;
bool stableButton = HIGH;
uint32_t buttonChangedAt = 0;
uint32_t buttonPressedAt = 0;
bool rearmHandled = false;

struct BackendCommand {
  long id;
  uint32_t durationMs;
};

struct BackendCommandResult {
  long id;
  bool succeeded;
};

QueueHandle_t backendCommandQueue = nullptr;
QueueHandle_t backendCommandResultQueue = nullptr;
long activeBackendCommandId = 0;

// ---------- MPU6050 ----------
// Escribe un valor en un registro del sensor.
bool writeMpu(uint8_t reg, uint8_t value)
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Despierta el sensor y configura el rango en +-2g.
bool initMpu()
{
  return writeMpu(0x6B, 0x00) && writeMpu(0x1C, 0x00);
}

// Lee la aceleración en los tres ejes, en unidades de g.
bool readAccel(float &x, float &y, float &z)
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // primer registro de aceleración
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6, (uint8_t)true) != 6)
    return false;
  int16_t rx = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t ry = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t rz = (int16_t)((Wire.read() << 8) | Wire.read());
  // Con rango de +-2g, 16384 unidades equivalen a 1g.
  x = rx / 16384.0f;
  y = ry / 16384.0f;
  z = rz / 16384.0f;
  return true;
}

// ---------- Transiciones de estado ----------
// Activa el Modo Emergencia: libera la puerta, enciende luces y alarma.
void enterEmergency(const char *reason)
{
  if (state == State::EMERGENCY)
    return;
  state = State::EMERGENCY;
  Serial.printf("[EMERGENCY] %s\n", reason);
  // Las salidas cambian de inmediato, sin esperar a nada más.
  digitalWrite(PIN_RELAY, LOW);
  digitalWrite(PIN_RED, HIGH);
}

// Inicia un simulacro de evacuación.
void startDrill(uint32_t now, uint32_t durationMs = DRILL_MS)
{
  state = State::DRILL;
  drillStarted = now;
  currentDrillDurationMs = durationMs;
  Serial.println("[DRILL] started");
}

// Vuelve al estado normal y bloquea la puerta de nuevo.
void rearm()
{
  if (!sensorOk)
  {
    sensorOk = initMpu();
    readFails = 0;
  }
  if (!sensorOk)
  {
    Serial.println("[REARM] refused: sensor not responding");
    return;
  }
  motionHistory = 0;
  havePrevious = false;
  state = State::NORMAL;
  Serial.println("[REARM] system armed, door locked");
}

// ---------- Salidas ----------
// Actualiza relé, luces, LEDs de estado y buzzer según el estado actual.
void updateOutputs(uint32_t now)
{
  const bool alarm = (state != State::NORMAL);

  digitalWrite(PIN_RELAY, alarm ? LOW : HIGH);
  //digitalWrite(PIN_LIGHTS, alarm ? HIGH : LOW);
  // LED blanco: enciende únicamente durante el simulacro (DRILL)
  digitalWrite(PIN_LIGHTS, (state == State::DRILL) ? HIGH : LOW);

  // LEDs de estado según la guía de estilo IoT: verde normal, amarillo precaución, rojo emergencia.
  const bool blink = (now / 500) % 2;
  const bool caution = !alarm && (backupMode || batteryLow);
  digitalWrite(PIN_GREEN, (!alarm && !caution) ? HIGH : LOW);
  // Modo respaldo: amarillo fijo. Batería baja: amarillo parpadeante.
  digitalWrite(PIN_YELLOW, caution ? ((batteryLow && !blink) ? LOW : HIGH) : LOW);
  digitalWrite(PIN_RED, alarm ? HIGH : LOW);

  // Buzzer: continuo en emergencia, pitidos cortos durante el simulacro.
  bool buzz = false;
  if (state == State::EMERGENCY)
    buzz = true;
  else if (state == State::DRILL)
    buzz = ((now / 250) % 4) == 0;
  digitalWrite(PIN_BUZZER, buzz ? HIGH : LOW);
}

// ---------- Entradas ----------
// Maneja el botón con antirrebote: pulsación corta = simulacro, larga = rearmar.
void handleButton(uint32_t now)
{
  const bool raw = digitalRead(PIN_BUTTON);
  if (raw != lastRawButton)
  {
    lastRawButton = raw;
    buttonChangedAt = now;
  }
  if (raw != stableButton && (uint32_t)(now - buttonChangedAt) >= 35)
  {
    stableButton = raw;
    if (stableButton == LOW)
    {
      buttonPressedAt = now;
      rearmHandled = false;
      // Una pulsación corta en estado NORMAL inicia un simulacro.
      if (state == State::NORMAL)
        startDrill(now);
    }
  }
  // Una pulsación larga (3 s) rearma el sistema después de una emergencia o un simulacro,
  // pero solo si no hubo movimiento durante unos segundos.
  if (stableButton == LOW && !rearmHandled && state != State::NORMAL &&
      activeBackendCommandId == 0 &&
      (uint32_t)(now - buttonPressedAt) >= REARM_HOLD_MS)
  {
    rearmHandled = true;
    if ((uint32_t)(now - lastMotionMs) >= REARM_QUIET_MS)
      rearm();
    else
      Serial.println("[REARM] refused: motion detected recently");
  }
}

// Mide la red eléctrica y la batería, y reporta el estado cada cierto tiempo.
void handlePower()
{
  const float mainsV = (analogReadMilliVolts(PIN_MAINS) / 1000.0f) / MAINS_RATIO;
  if (!backupMode && mainsV < MAINS_LOST_V)
  {
    backupMode = true;
  }
  else if (backupMode && mainsV > MAINS_BACK_V)
  {
    backupMode = false;
  }

  const float battV = (analogReadMilliVolts(PIN_BATTERY) / 1000.0f) / BATT_RATIO;
  // Histéresis de 0.1 V para que el indicador no parpadee por ruido.
  if (!batteryLow && battV < BATT_LOW_V)
  {
    batteryLow = true;
  }
  else if (batteryLow && battV > BATT_LOW_V + 0.1f)
  {
    batteryLow = false;
  }

  const uint32_t now = millis();
  if ((uint32_t)(now - lastReportMs) >= REPORT_MS)
  {
    lastReportMs = now;
    Serial.printf("state=%s power=%s mains=%.2fV battery=%.2fV sensor=%s\n",
                  state == State::NORMAL  ? "NORMAL"
                  : state == State::DRILL ? "DRILL"
                                          : "EMERGENCY",
                  backupMode ? "BACKUP" : "MAINS", mainsV, battV,
                  sensorOk ? "OK" : "FAIL");
    
    Serial.printf("state=%s power=%s mains=%.2fV battery=%.2fV yellow=%s sensor=%s\n",
              state == State::NORMAL ? "NORMAL" : state == State::DRILL ? "DRILL" : "EMERGENCY",
              backupMode ? "BACKUP" : "MAINS", mainsV, battV,
              (state == State::NORMAL && (backupMode || batteryLow)) ? (batteryLow ? "BLINK" : "SOLID") : "OFF",
              sensorOk ? "OK" : "FAIL");
  }
}

// Lee el acelerómetro y decide si hay actividad sísmica.
void handleSeismicSensor(uint32_t now)
{
  if ((uint32_t)(now - lastSensorMs) < 20)
    return; // ~50 Hz
  lastSensorMs = now;

  float x, y, z;
  if (!readAccel(x, y, z))
  {
    // Si el sensor falla varias veces seguidas, se activa el fail-safe.
    if (++readFails >= MAX_READ_FAILS)
    {
      sensorOk = false;
      enterEmergency("sensor not responding (fail-safe)");
    }
    return;
  }
  readFails = 0;
  sensorOk = true;

  // La primera lectura solo sirve como referencia.
  if (!havePrevious)
  {
    prevX = x;
    prevY = y;
    prevZ = z;
    havePrevious = true;
    return;
  }

  // Cambio de aceleración respecto a la muestra anterior.
  const float dx = x - prevX, dy = y - prevY, dz = z - prevZ;
  prevX = x;
  prevY = y;
  prevZ = z;
  const float delta = sqrtf(dx * dx + dy * dy + dz * dz);
  const bool hit = delta >= TRIP_DELTA_G;
  if (hit)
    lastMotionMs = now;

  // Ventana deslizante: se exigen TRIP_HITS golpes dentro de las últimas WINDOW_SAMPLES muestras.
  motionHistory = (uint16_t)((motionHistory << 1) | (hit ? 1 : 0));
  motionHistory &= (uint16_t)((1u << WINDOW_SAMPLES) - 1u);
  if (state != State::EMERGENCY && __builtin_popcount(motionHistory) >= TRIP_HITS)
  {
    enterEmergency("seismic activity detected");
    sendSeismicEventAsync(x, y, z);
  }
}

// ----- PETICION AL BACKEND-----

void connectWiFi() {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    Serial.println("\nConnecting to WiFi...");

    int attempts = 0;

    while (WiFi.status() != WL_CONNECTED && attempts < 30) {
        delay(500);

        Serial.print(".");
        attempts++;
    }

    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("WiFi connected!");
        Serial.print("IP: ");
          Serial.print("Device MAC: ");
          Serial.println(WiFi.macAddress());
        Serial.println(WiFi.localIP());
        Serial.print("Signal strength: ");
        Serial.println(WiFi.RSSI());
    } else {
        Serial.print("WiFi connection failed. Status: ");
        Serial.println(WiFi.status());
    }
}
// src/main.cpp

bool login() {
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("WiFi unavailable");
        return false;
    }

    WiFiClientSecure client;

    // Solo para la primera prueba. No usar en producción.
    client.setInsecure();

    HTTPClient http;

    if (!http.begin(client, API_LOGIN_URL)) {
        Serial.println("Unable to initialize HTTP");
        return false;
    }

    http.addHeader("Content-Type", "application/json");

    JsonDocument request;
    request["email"] = ADMIN_EMAIL;
    request["password"] = ADMIN_PASSWORD;

    String requestBody;
    serializeJson(request, requestBody);

    int httpCode = http.POST(requestBody);

    if (httpCode != HTTP_CODE_OK) {
        Serial.printf("Login failed. HTTP: %d\n", httpCode);
        Serial.println(http.getString());
        http.end();
        return false;
    }

    JsonDocument response;
    DeserializationError error = deserializeJson(response, http.getString());

    if (error || response["token"].isNull()) {
        Serial.println("Invalid login response");
        http.end();
        return false;
    }

    authToken = response["token"].as<String>();

    unsigned long expiresInMs = response["expiresInMs"] | 3600000UL;
    tokenExpiresAt = millis() + expiresInMs;

    Serial.println("Login successful!");
    Serial.printf("Token expires in: %lu ms\n", expiresInMs);

    http.end();
    return true;
}

// -------Registrar el dispositivo en el backend-------

RegistrationStatus checkDeviceRegistration() {
    if (WiFi.status() != WL_CONNECTED || authToken.isEmpty()) {
        Serial.println("Cannot check device registration");
        return CHECK_FAILED;
    }

    WiFiClientSecure client;
    client.setInsecure(); // Solo para pruebas

    HTTPClient http;

    const char* url = "https://quakexit-back.onrender.com/api/v1/devices";

    if (!http.begin(client, url)) {
        Serial.println("Unable to initialize device request");
        return CHECK_FAILED;
    }

    http.addHeader("Authorization", "Bearer " + authToken);

    int httpCode = http.GET();

    if (httpCode != HTTP_CODE_OK) {
        Serial.printf("Device lookup failed. HTTP: %d\n", httpCode);
        Serial.println(http.getString());
        http.end();
        return CHECK_FAILED;
    }

    String responseBody = http.getString();

    JsonDocument response;
    DeserializationError error = deserializeJson(response, responseBody);

    http.end();

    if (error || !response.is<JsonArray>()) {
        Serial.println("Invalid devices response");
        return CHECK_FAILED;
    }

    String macAddress = WiFi.macAddress();

    for (JsonObject device : response.as<JsonArray>()) {
        String registeredCode = device["deviceCode"] | "";
        String registeredMac = device["macAddress"] | "";

        bool codeMatches = registeredCode == DEVICE_CODE;
        bool macMatches = registeredMac.equalsIgnoreCase(macAddress);

        if (codeMatches || macMatches) {
            if (codeMatches && macMatches) {
                Serial.println("Device already registered!");
                return REGISTERED;
            }

            Serial.println("Device registration conflict!");
            Serial.printf("Registered code: %s\n", registeredCode.c_str());
            Serial.printf("Registered MAC: %s\n", registeredMac.c_str());

            return REGISTRATION_CONFLICT;
        }
    }

    Serial.println("Device not registered yet");
return NOT_REGISTERED;
} 
// src/main.cpp

bool bindDevice() {
    if (WiFi.status() != WL_CONNECTED  ||authToken.isEmpty()) {
        Serial.println("Cannot bind device");
        return false;
    }

    WiFiClientSecure client;
    client.setInsecure(); // Solo para pruebas

    HTTPClient http;

    const char* url =
        "https://quakexit-back.onrender.com/api/v1/devices/bind";

    if (!http.begin(client, url)) {
        Serial.println("Unable to initialize bind request");
        return false;
    }

    http.addHeader("Content-Type", "application/json");
    http.addHeader("Authorization", "Bearer " + authToken);

    JsonDocument request;

    request["deviceCode"] = DEVICE_CODE;
    request["macAddress"] = WiFi.macAddress();
    request["alias"] = DEVICE_ALIAS;

    String requestBody;
    serializeJson(request, requestBody);

    int httpCode = http.POST(requestBody);

    if (httpCode < 200 || httpCode >= 300) {
        Serial.printf("Device binding failed. HTTP: %d\n", httpCode);
        Serial.println(http.getString());
        http.end();
        return false;
    }

    Serial.println("Device successfully registered!");

    http.end();
    return true;
}

void backendCommandTask(void* parameter) {
    for (;;) {
        if (WiFi.status() == WL_CONNECTED &&
            (authToken.isEmpty() || (int32_t)(tokenExpiresAt - millis()) <= 30000)) {
            if (!login()) {
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
        }

        BackendCommandResult result;
        if (WiFi.status() == WL_CONNECTED && !authToken.isEmpty() &&
            xQueueReceive(backendCommandResultQueue, &result, 0) == pdTRUE) {
            WiFiClientSecure client;
            client.setInsecure(); // Solo para pruebas
            HTTPClient http;

            String url = String(API_COMMANDS_URL) + DEVICE_CODE + "/commands/" +
                String(result.id) + "/complete";
            bool reported = false;
            if (http.begin(client, url)) {
                http.setTimeout(3000);
                http.addHeader("Authorization", "Bearer " + authToken);
                http.addHeader("Content-Type", "application/json");
                JsonDocument request;
                request["succeeded"] = result.succeeded;
                String body;
                serializeJson(request, body);
                int code = http.POST(body);
                reported = code >= 200 && code < 300;
                if (!reported) {
                    Serial.printf("[COMMAND] Completion report failed. HTTP: %d\n", code);
                }
                http.end();
            }
            if (!reported) {
                xQueueSend(backendCommandResultQueue, &result, 0);
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
        }

        if (WiFi.status() == WL_CONNECTED && !authToken.isEmpty()) {
            WiFiClientSecure client;
            client.setInsecure(); // Solo para pruebas
            HTTPClient http;
            String url = String(API_COMMANDS_URL) + DEVICE_CODE + "/commands/next";
            if (http.begin(client, url)) {
                http.setTimeout(3000);
                http.addHeader("Authorization", "Bearer " + authToken);
                int code = http.GET();
                if (code == HTTP_CODE_OK) {
                    JsonDocument response;
                    DeserializationError error = deserializeJson(response, http.getString());
                    long commandId = response["commandId"] | 0L;
                    uint32_t durationSeconds = response["durationSeconds"] | 0U;
                    if (!error && commandId > 0 &&
                        durationSeconds == BACKEND_TEST_DRILL_MS / 1000UL) {
                        BackendCommand command{commandId, BACKEND_TEST_DRILL_MS};
                        xQueueSend(backendCommandQueue, &command, portMAX_DELAY);
                    } else {
                        Serial.println("[COMMAND] Invalid command response");
                    }
                } else if (code != HTTP_CODE_NO_CONTENT && code != HTTPC_ERROR_READ_TIMEOUT) {
                    Serial.printf("[COMMAND] Poll failed. HTTP: %d\n", code);
                }
                http.end();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/////////

void sendSeismicEventTask(void* parameter) {
    SeismicEvent* event = static_cast<SeismicEvent*>(parameter);

    WiFiClientSecure client;
    client.setInsecure(); // Solo para pruebas

    HTTPClient http;

    const char* url =
        "https://quakexit-back.onrender.com/api/v1/internal/mqtt/simulate-reading";

    if (!http.begin(client, url)) {
        Serial.println("[API] Unable to initialize request");
        delete event;
        vTaskDelete(nullptr);
        return;
    }

    http.setTimeout(5000);

    http.addHeader("Content-Type", "application/json");
    http.addHeader("Authorization", "Bearer " + authToken);

    struct tm timeInfo;
    gmtime_r(&event->timestamp, &timeInfo);

    char timestamp[25];
    strftime(
        timestamp,
        sizeof(timestamp),
        "%Y-%m-%dT%H:%M:%SZ",
        &timeInfo
    );

    JsonDocument request;

    request["deviceCode"] = DEVICE_CODE;
    request["timestamp"] = timestamp;
    request["ax"] = event->ax;
    request["ay"] = event->ay;
    request["az"] = event->az;
    request["freqHz"] = event->freqHz;
    request["battery"] = event->battery;

    String requestBody;
    serializeJson(request, requestBody);

    Serial.println("[API] Sending seismic event...");
    Serial.println(requestBody);

    int httpCode = http.POST(requestBody);

    if (httpCode >= 200 && httpCode < 300) {
        Serial.println("[API] Seismic event sent successfully!");
        Serial.println(http.getString());
    } else {
        Serial.printf("[API] Request failed. HTTP: %d\n", httpCode);
        Serial.println(http.getString());
    }

    http.end();

    delete event;
    vTaskDelete(nullptr);
}

//////

void sendSeismicEventAsync(float x, float y, float z) {
    if (WiFi.status() != WL_CONNECTED || authToken.isEmpty()) {
        Serial.println("[API] Cannot send event: no connection or token");
        return;
    }

    SeismicEvent* event = new SeismicEvent{
        x,
        y,
        z,
        static_cast<double>(readAnalogPercentage(PIN_MAINS)),
        readAnalogPercentage(PIN_BATTERY),
        time(nullptr)
    };

    if (event->timestamp < 1700000000) {
        Serial.println("[API] Invalid timestamp. Event not sent.");
        delete event;
        return;
    }

    BaseType_t result = xTaskCreate(
        sendSeismicEventTask,
        "SeismicEvent",
        8192,
        event,
        1,
        nullptr
    );

    if (result != pdPASS) {
        Serial.println("[API] Could not create event task");
        delete event;
    }
}

// ---------- Arduino ----------
void setup()
{
  Serial.begin(115200);

  //conectar a wifi
  connectWiFi();
  //login();

  syncClock();

  // Estado inicial seguro: chapa liberada hasta verificar el sensor.
  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, LOW);
  pinMode(PIN_LIGHTS, OUTPUT);
  pinMode(PIN_GREEN, OUTPUT);
  pinMode(PIN_YELLOW, OUTPUT);
  pinMode(PIN_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_BATTERY, INPUT);
  pinMode(PIN_MAINS, INPUT);
  digitalWrite(PIN_LIGHTS, LOW);
  digitalWrite(PIN_GREEN, LOW);
  digitalWrite(PIN_YELLOW, LOW);
  digitalWrite(PIN_RED, HIGH);
  digitalWrite(PIN_BUZZER, LOW);

  //
  if (login()) {
    RegistrationStatus status = checkDeviceRegistration();

    switch (status) {
        case REGISTERED:
            Serial.println("Device is ready!");
            break;

        case NOT_REGISTERED:
            Serial.println("Attempting device binding...");

            if (!bindDevice()) {
                Serial.println("Binding failed!");
            }
            break;

        case CHECK_FAILED:
            Serial.println("Could not verify device registration");
            break;

        case REGISTRATION_CONFLICT:
            Serial.println("Device identity conflict!");
            break;
    }
}

  // Configuración del ADC para leer hasta ~3.3V.
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_MAINS, ADC_11db);
  analogSetPinAttenuation(PIN_BATTERY, ADC_11db);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  sensorOk = initMpu();

  if (sensorOk)
  {
    state = State::NORMAL;
    Serial.println("QuakExit Hub ready: door locked, monitoring.");
  }
  else
  {
    state = State::NORMAL; // enterEmergency() necesita un cambio de estado
    enterEmergency("MPU6050 not found at startup");
  }
  lastMotionMs = millis();
  updateOutputs(millis());

  backendCommandQueue = xQueueCreate(1, sizeof(BackendCommand));
  backendCommandResultQueue = xQueueCreate(1, sizeof(BackendCommandResult));
  if (backendCommandQueue == nullptr || backendCommandResultQueue == nullptr) {
    Serial.println("[COMMAND] Could not create command queues");
  } else if (xTaskCreate(backendCommandTask, "BackendCommands", 8192, nullptr, 1, nullptr) != pdPASS) {
    Serial.println("[COMMAND] Could not start command polling task");
  }
}

void loop()
{
  const uint32_t now = millis();

  handleButton(now);
  handleSeismicSensor(now);
  handlePower();

  BackendCommand command;
  if (backendCommandQueue != nullptr &&
      xQueueReceive(backendCommandQueue, &command, 0) == pdTRUE) {
    if (state == State::NORMAL) {
      activeBackendCommandId = command.id;
      startDrill(now, command.durationMs);
    } else if (backendCommandResultQueue != nullptr) {
      BackendCommandResult result{command.id, false};
      xQueueSend(backendCommandResultQueue, &result, 0);
    }
  }

  if (activeBackendCommandId != 0 && state == State::EMERGENCY) {
    BackendCommandResult result{activeBackendCommandId, false};
    xQueueSend(backendCommandResultQueue, &result, 0);
    activeBackendCommandId = 0;
  }

  // El simulacro termina solo y vuelve al funcionamiento normal.
  if (state == State::DRILL && (uint32_t)(now - drillStarted) >= currentDrillDurationMs)
  {
    state = State::NORMAL;
    Serial.println("[DRILL] finished");
    if (activeBackendCommandId != 0 && backendCommandResultQueue != nullptr) {
      BackendCommandResult result{activeBackendCommandId, true};
      xQueueSend(backendCommandResultQueue, &result, 0);
      activeBackendCommandId = 0;
    }
  }

  updateOutputs(now);
  delay(2);
}