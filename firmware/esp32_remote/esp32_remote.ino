#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_system.h>
#include <esp_idf_version.h>

#include "remote_protocol.h"

namespace Config {
constexpr uint8_t ESPNOW_CHANNEL = 1;
constexpr uint32_t CONTROL_PERIOD_MS = 20;   // 50 Hz
constexpr uint32_t TELEMETRY_TIMEOUT_MS = 500;

constexpr int PIN_THROTTLE = 35;             // ADC1
constexpr int PIN_STEERING = 32;             // ADC1
constexpr int PIN_ARM = 4;                   // active LOW
constexpr int PIN_DEADMAN = 5;               // active LOW
constexpr int PIN_ESTOP = 18;                 // active LOW, optional
constexpr int PIN_STATUS_LED = 2;

/* Replace this with the Station MAC printed by the vehicle gateway. */
const uint8_t GATEWAY_MAC[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

constexpr int ADC_MIN = 0;
constexpr int ADC_MAX = 4095;
constexpr float FILTER_ALPHA = 0.22f;
constexpr float DEADZONE = 0.06f;
constexpr float LINEAR_MIX = 0.35f;           // y = 0.35x + 0.65x^3
}  // namespace Config

static esp_now_peer_info_t gatewayPeer{};
static uint16_t sessionId = 1;
static uint16_t controlSequence = 0;
static uint32_t lastControlSendMs = 0;
static uint32_t lastDebugMs = 0;

static int throttleCenter = 2048;
static int steeringCenter = 2048;
static float filteredThrottle = 2048.0f;
static float filteredSteering = 2048.0f;

static portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;
static WirelessTelemetryPacket latestTelemetry{};
static uint32_t lastTelemetryMs = 0;
static bool telemetryAvailable = false;

static bool macEquals(const uint8_t *a, const uint8_t *b) {
    return a != nullptr && b != nullptr && memcmp(a, b, 6) == 0;
}

static bool buttonPressed(int pin) {
    return digitalRead(pin) == LOW;
}

static void calibrateCenters() {
    constexpr int SAMPLE_COUNT = 100;
    int64_t throttleSum = 0;
    int64_t steeringSum = 0;

    Serial.println("Keep both joysticks centered: calibrating...");
    delay(300);

    for (int i = 0; i < SAMPLE_COUNT; ++i) {
        throttleSum += analogRead(Config::PIN_THROTTLE);
        steeringSum += analogRead(Config::PIN_STEERING);
        delay(5);
    }

    throttleCenter = static_cast<int>(throttleSum / SAMPLE_COUNT);
    steeringCenter = static_cast<int>(steeringSum / SAMPLE_COUNT);
    filteredThrottle = static_cast<float>(throttleCenter);
    filteredSteering = static_cast<float>(steeringCenter);

    Serial.printf("Joystick centers: throttle=%d steering=%d\n",
                  throttleCenter, steeringCenter);
}

static int16_t shapeJoystick(float raw, int center, bool reverse) {
    float x;

    if (raw >= center) {
        const int span = max(1, Config::ADC_MAX - center);
        x = (raw - center) / static_cast<float>(span);
    } else {
        const int span = max(1, center - Config::ADC_MIN);
        x = (raw - center) / static_cast<float>(span);
    }

    x = constrain(x, -1.0f, 1.0f);

    if (fabsf(x) < Config::DEADZONE) {
        return 0;
    }

    if (x > 0.0f) {
        x = (x - Config::DEADZONE) / (1.0f - Config::DEADZONE);
    } else {
        x = (x + Config::DEADZONE) / (1.0f - Config::DEADZONE);
    }

    const float cubic = x * x * x;
    float shaped = Config::LINEAR_MIX * x + (1.0f - Config::LINEAR_MIX) * cubic;
    if (reverse) {
        shaped = -shaped;
    }

    return proto_clamp_command(lroundf(shaped * 1000.0f));
}

static void handleTelemetryReceived(const uint8_t *sourceMac,
                                    const uint8_t *data,
                                    int length) {
    if (sourceMac == nullptr || data == nullptr ||
        !macEquals(sourceMac, Config::GATEWAY_MAC) ||
        length != static_cast<int>(sizeof(WirelessTelemetryPacket))) {
        return;
    }

    WirelessTelemetryPacket packet;
    memcpy(&packet, data, sizeof(packet));
    if (!proto_validate_wireless_telemetry(&packet) ||
        packet.session_id != sessionId) {
        return;
    }

    portENTER_CRITICAL(&telemetryMux);
    latestTelemetry = packet;
    lastTelemetryMs = millis();
    telemetryAvailable = true;
    portEXIT_CRITICAL(&telemetryMux);
}

#if ESP_IDF_VERSION_MAJOR >= 5
static void onTelemetryReceived(const esp_now_recv_info_t *info,
                                const uint8_t *data,
                                int length) {
    if (info != nullptr) {
        handleTelemetryReceived(info->src_addr, data, length);
    }
}
#else
static void onTelemetryReceived(const uint8_t *sourceMac,
                                const uint8_t *data,
                                int length) {
    handleTelemetryReceived(sourceMac, data, length);
}
#endif

static bool addGatewayPeer() {
    memset(&gatewayPeer, 0, sizeof(gatewayPeer));
    memcpy(gatewayPeer.peer_addr, Config::GATEWAY_MAC, 6);
    gatewayPeer.channel = Config::ESPNOW_CHANNEL;
    gatewayPeer.ifidx = WIFI_IF_STA;
    gatewayPeer.encrypt = false;  // Enable LMK encryption after the basic link is verified.

    if (esp_now_is_peer_exist(Config::GATEWAY_MAC)) {
        return true;
    }
    return esp_now_add_peer(&gatewayPeer) == ESP_OK;
}

static void sendControlPacket(uint32_t now) {
    const int rawThrottle = analogRead(Config::PIN_THROTTLE);
    const int rawSteering = analogRead(Config::PIN_STEERING);

    filteredThrottle += Config::FILTER_ALPHA * (rawThrottle - filteredThrottle);
    filteredSteering += Config::FILTER_ALPHA * (rawSteering - filteredSteering);

    WirelessControlPacket packet{};
    packet.session_id = sessionId;
    packet.sequence = controlSequence++;
    packet.timestamp_ms = now;
    packet.throttle = shapeJoystick(filteredThrottle, throttleCenter, true);
    packet.steering = shapeJoystick(filteredSteering, steeringCenter, false);

    const bool armPressed = buttonPressed(Config::PIN_ARM);
    const bool deadmanPressed = buttonPressed(Config::PIN_DEADMAN);
    const bool estopPressed = buttonPressed(Config::PIN_ESTOP);

    packet.buttons = (armPressed ? 1u : 0u) |
                     (deadmanPressed ? 2u : 0u) |
                     (estopPressed ? 4u : 0u);
    packet.flags = 0u;
    if (armPressed) {
        packet.flags |= CTRL_FLAG_ARM_REQUEST;
    }
    if (deadmanPressed) {
        packet.flags |= CTRL_FLAG_DEADMAN;
    }
    if (estopPressed) {
        packet.flags |= CTRL_FLAG_ESTOP;
    }

    proto_finalize_wireless_control(&packet);
    const esp_err_t result = esp_now_send(Config::GATEWAY_MAC,
                                          reinterpret_cast<const uint8_t *>(&packet),
                                          sizeof(packet));
    if (result != ESP_OK) {
        Serial.printf("ESP-NOW queue error: %d\n", static_cast<int>(result));
    }
}

static void updateStatusLed(uint32_t now) {
    bool available;
    uint32_t telemetryTime;
    WirelessTelemetryPacket telemetry;

    portENTER_CRITICAL(&telemetryMux);
    available = telemetryAvailable;
    telemetryTime = lastTelemetryMs;
    telemetry = latestTelemetry;
    portEXIT_CRITICAL(&telemetryMux);

    const bool linkOk = available && (now - telemetryTime <= Config::TELEMETRY_TIMEOUT_MS);
    const bool healthy = linkOk &&
                         telemetry.vehicle_state != VEHICLE_STATE_ESTOP &&
                         telemetry.vehicle_state != VEHICLE_STATE_FAULT;

    if (healthy) {
        digitalWrite(Config::PIN_STATUS_LED, HIGH);
    } else {
        /* Blink to make a lost link or fault visible without a display. */
        digitalWrite(Config::PIN_STATUS_LED, ((now / 200u) & 1u) ? HIGH : LOW);
    }
}

static void printDebug(uint32_t now) {
    bool available;
    uint32_t telemetryTime;
    WirelessTelemetryPacket telemetry;

    portENTER_CRITICAL(&telemetryMux);
    available = telemetryAvailable;
    telemetryTime = lastTelemetryMs;
    telemetry = latestTelemetry;
    portEXIT_CRITICAL(&telemetryMux);

    if (!available) {
        Serial.println("Waiting for vehicle telemetry...");
        return;
    }

    Serial.printf("Vehicle state=%u faults=0x%04X ack=%u link=%u%% RSSI=%ddBm age=%lums cmd=%d steer=%d\n",
                  telemetry.vehicle_state,
                  telemetry.fault_flags,
                  telemetry.ack_control_sequence,
                  telemetry.link_quality,
                  telemetry.rssi_dbm,
                  static_cast<unsigned long>(now - telemetryTime),
                  telemetry.motor_command,
                  telemetry.steering_angle_x10);
}

void setup() {
    Serial.begin(115200);
    delay(300);

    pinMode(Config::PIN_ARM, INPUT_PULLUP);
    pinMode(Config::PIN_DEADMAN, INPUT_PULLUP);
    pinMode(Config::PIN_ESTOP, INPUT_PULLUP);
    pinMode(Config::PIN_STATUS_LED, OUTPUT);
    digitalWrite(Config::PIN_STATUS_LED, LOW);

    analogReadResolution(12);
    calibrateCenters();

    WiFi.mode(WIFI_STA);
    WiFi.setChannel(Config::ESPNOW_CHANNEL);
    delay(100);

    Serial.printf("Remote MAC: %s\n", WiFi.macAddress().c_str());
    Serial.printf("ESP-NOW channel: %u\n", Config::ESPNOW_CHANNEL);

    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW initialization failed");
        ESP.restart();
    }

    esp_now_register_recv_cb(onTelemetryReceived);
    if (!addGatewayPeer()) {
        Serial.println("Cannot add gateway peer");
        ESP.restart();
    }

    sessionId = static_cast<uint16_t>(esp_random() & 0xFFFFu);
    if (sessionId == 0u) {
        sessionId = 1u;
    }
    Serial.printf("Control session: %u\n", sessionId);
}

void loop() {
    const uint32_t now = millis();

    if (now - lastControlSendMs >= Config::CONTROL_PERIOD_MS) {
        lastControlSendMs = now;
        sendControlPacket(now);
    }

    updateStatusLed(now);

    if (now - lastDebugMs >= 500u) {
        lastDebugMs = now;
        printDebug(now);
    }

    delay(1);
}
