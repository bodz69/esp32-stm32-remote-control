#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_idf_version.h>

#include "remote_protocol.h"

namespace Config {
constexpr uint8_t ESPNOW_CHANNEL = 1;
constexpr uint32_t UART_CONTROL_PERIOD_MS = 20;      // 50 Hz
constexpr uint32_t WIRELESS_TELEMETRY_PERIOD_MS = 100; // 10 Hz
constexpr uint32_t STM32_TELEMETRY_TIMEOUT_MS = 300;

constexpr int UART_RX_PIN = 16;  // ESP32 RX2 <- STM32 TX
constexpr int UART_TX_PIN = 17;  // ESP32 TX2 -> STM32 RX
constexpr int COMM_ENABLE_PIN = 25;
constexpr int STATUS_LED_PIN = 2;

/*
 * Prototype mode: learn the first CRC-valid controller MAC after boot.
 * For a finished product, set this to false and fill REMOTE_MAC.
 */
constexpr bool LEARN_REMOTE_ON_FIRST_VALID_PACKET = true;
const uint8_t REMOTE_MAC[6] = {0, 0, 0, 0, 0, 0};
}  // namespace Config

HardwareSerial Stm32Serial(2);

struct QueuedControl {
    WirelessControlPacket packet;
    uint8_t sourceMac[6];
    int8_t rssiDbm;
};

static QueueHandle_t controlQueue = nullptr;
static ProtoParser uartParser;

static WirelessControlPacket latestControl{};
static uint32_t lastWirelessControlMs = 0;
static bool haveWirelessControl = false;
static int8_t latestRssiDbm = -127;
static uint16_t lastAcceptedSequence = 0;
static uint16_t activeSessionId = 0;
static bool haveSequence = false;

static UartTelemetryPayload latestStm32Telemetry{};
static uint32_t lastStm32TelemetryMs = 0;
static bool haveStm32Telemetry = false;

static uint8_t activeRemoteMac[6] = {0};
static bool remoteKnown = false;
static uint16_t telemetrySequence = 0;
static uint16_t uartControlSequence = 0;
static uint32_t lastUartControlMs = 0;
static uint32_t lastWirelessTelemetryMs = 0;
static uint32_t lastDebugMs = 0;

static bool macIsZero(const uint8_t *mac) {
    static const uint8_t zero[6] = {0};
    return memcmp(mac, zero, 6) == 0;
}

static bool macEquals(const uint8_t *a, const uint8_t *b) {
    return a != nullptr && b != nullptr && memcmp(a, b, 6) == 0;
}

static void printMac(const uint8_t *mac) {
    Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static uint8_t rssiToQuality(int8_t rssi) {
    if (rssi >= -45) {
        return 100;
    }
    if (rssi <= -100) {
        return 0;
    }
    return static_cast<uint8_t>((static_cast<int>(rssi) + 100) * 100 / 55);
}

static bool addRemotePeer(const uint8_t *mac) {
    if (mac == nullptr) {
        return false;
    }

    if (esp_now_is_peer_exist(mac)) {
        memcpy(activeRemoteMac, mac, 6);
        remoteKnown = true;
        return true;
    }

    esp_now_peer_info_t peer{};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = Config::ESPNOW_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;  // Add PMK/LMK after validating the unencrypted prototype.

    if (esp_now_add_peer(&peer) != ESP_OK) {
        return false;
    }

    memcpy(activeRemoteMac, mac, 6);
    remoteKnown = true;
    Serial.print("Remote peer registered: ");
    printMac(activeRemoteMac);
    Serial.println();
    return true;
}

static void queueControlPacket(const uint8_t *sourceMac,
                               const uint8_t *data,
                               int length,
                               int8_t rssiDbm) {
    if (controlQueue == nullptr || sourceMac == nullptr || data == nullptr ||
        length != static_cast<int>(sizeof(WirelessControlPacket))) {
        return;
    }

    QueuedControl item{};
    memcpy(&item.packet, data, sizeof(item.packet));
    memcpy(item.sourceMac, sourceMac, 6);
    item.rssiDbm = rssiDbm;

    /* Queue length is one: always retain the newest command. */
    xQueueOverwrite(controlQueue, &item);
}

#if ESP_IDF_VERSION_MAJOR >= 5
static void onControlReceived(const esp_now_recv_info_t *info,
                              const uint8_t *data,
                              int length) {
    if (info != nullptr) {
        const int8_t rssi = (info->rx_ctrl != nullptr) ? info->rx_ctrl->rssi : -127;
        queueControlPacket(info->src_addr, data, length, rssi);
    }
}
#else
static void onControlReceived(const uint8_t *sourceMac,
                              const uint8_t *data,
                              int length) {
    queueControlPacket(sourceMac, data, length, -127);
}
#endif

static void processWirelessControl(uint32_t now) {
    QueuedControl item;
    if (xQueueReceive(controlQueue, &item, 0) != pdTRUE) {
        return;
    }

    if (!proto_validate_wireless_control(&item.packet)) {
        return;
    }

    if (remoteKnown) {
        if (!macEquals(item.sourceMac, activeRemoteMac)) {
            return;
        }
    } else if (!Config::LEARN_REMOTE_ON_FIRST_VALID_PACKET) {
        if (macIsZero(Config::REMOTE_MAC) ||
            !macEquals(item.sourceMac, Config::REMOTE_MAC) ||
            !addRemotePeer(Config::REMOTE_MAC)) {
            return;
        }
    } else if (!addRemotePeer(item.sourceMac)) {
        return;
    }

    const bool newSession = !haveSequence || item.packet.session_id != activeSessionId;
    if (!newSession && !proto_sequence_is_newer(item.packet.sequence, lastAcceptedSequence)) {
        return;
    }

    if (newSession) {
        activeSessionId = item.packet.session_id;
        haveSequence = false;
        Serial.printf("New control session: %u\n", activeSessionId);
    }

    latestControl = item.packet;
    lastAcceptedSequence = item.packet.sequence;
    haveSequence = true;
    lastWirelessControlMs = now;
    latestRssiDbm = item.rssiDbm;
    haveWirelessControl = true;
}

static void sendControlToStm32(uint32_t now) {
    UartControlPayload command{};
    const uint32_t age = haveWirelessControl ? now - lastWirelessControlMs : UINT32_MAX;
    const bool fresh = haveWirelessControl && age <= PROTO_CONTROL_TIMEOUT_MS;

    if (fresh) {
        command.session_id = latestControl.session_id;
        command.wireless_sequence = lastAcceptedSequence;
        command.command_age_ms = (age > UINT16_MAX) ? UINT16_MAX : static_cast<uint16_t>(age);
        command.throttle = proto_clamp_command(latestControl.throttle);
        command.steering = proto_clamp_command(latestControl.steering);
        command.buttons = latestControl.buttons;
        command.flags = latestControl.flags | CTRL_FLAG_LINK_OK;
        command.link_quality = rssiToQuality(latestRssiDbm);
    } else {
        /* Explicitly send a zero/disarmed command; never repeat an old throttle. */
        command.session_id = activeSessionId;
        command.wireless_sequence = lastAcceptedSequence;
        command.command_age_ms = UINT16_MAX;
        command.throttle = 0;
        command.steering = 0;
        command.buttons = 0;
        command.flags = 0;
        command.link_quality = 0;
    }

    digitalWrite(Config::COMM_ENABLE_PIN, fresh ? HIGH : LOW);

    uint8_t frame[PROTO_MAX_UART_FRAME];
    const size_t length = proto_encode_uart_frame(PROTO_MSG_UART_CONTROL,
                                                  uartControlSequence++,
                                                  &command,
                                                  sizeof(command),
                                                  frame,
                                                  sizeof(frame));
    if (length > 0u) {
        Stm32Serial.write(frame, length);
    }
}

static void processStm32Telemetry(uint32_t now) {
    while (Stm32Serial.available() > 0) {
        const uint8_t byte = static_cast<uint8_t>(Stm32Serial.read());
        ProtoMessage message{};
        if (!proto_parser_feed(&uartParser, byte, &message)) {
            continue;
        }

        if (message.message_type != PROTO_MSG_UART_TELEMETRY ||
            message.payload_length != sizeof(UartTelemetryPayload)) {
            continue;
        }

        memcpy(&latestStm32Telemetry, message.payload, sizeof(latestStm32Telemetry));
        lastStm32TelemetryMs = now;
        haveStm32Telemetry = true;
    }
}

static void sendTelemetryToRemote(uint32_t now) {
    if (!remoteKnown) {
        return;
    }

    WirelessTelemetryPacket packet{};
    packet.session_id = activeSessionId;
    packet.telemetry_sequence = telemetrySequence++;
    packet.timestamp_ms = now;
    packet.link_quality = (haveWirelessControl &&
                           now - lastWirelessControlMs <= PROTO_CONTROL_TIMEOUT_MS)
                              ? rssiToQuality(latestRssiDbm)
                              : 0;
    packet.rssi_dbm = latestRssiDbm;

    const bool stm32Fresh = haveStm32Telemetry &&
                            now - lastStm32TelemetryMs <= Config::STM32_TELEMETRY_TIMEOUT_MS;

    if (stm32Fresh) {
        packet.session_id = latestStm32Telemetry.session_id;
        packet.ack_control_sequence = latestStm32Telemetry.ack_control_sequence;
        packet.vehicle_state = latestStm32Telemetry.vehicle_state;
        packet.sensor_valid_flags = latestStm32Telemetry.sensor_valid_flags;
        packet.fault_flags = latestStm32Telemetry.fault_flags;
        packet.battery_mv = latestStm32Telemetry.battery_mv;
        packet.motor_current_ma = latestStm32Telemetry.motor_current_ma;
        packet.motor_speed_rpm = latestStm32Telemetry.motor_speed_rpm;
        packet.motor_command = latestStm32Telemetry.motor_command;
        packet.steering_angle_x10 = latestStm32Telemetry.steering_angle_x10;
    } else {
        packet.ack_control_sequence = lastAcceptedSequence;
        packet.vehicle_state = VEHICLE_STATE_FAULT;
        packet.fault_flags = FAULT_COMM_TIMEOUT;
        packet.motor_command = 0;
        packet.steering_angle_x10 = 900;
    }

    proto_finalize_wireless_telemetry(&packet);
    esp_now_send(activeRemoteMac,
                 reinterpret_cast<const uint8_t *>(&packet),
                 sizeof(packet));
}

static void printDebug(uint32_t now) {
    const uint32_t wirelessAge = haveWirelessControl ? now - lastWirelessControlMs : UINT32_MAX;
    const uint32_t stm32Age = haveStm32Telemetry ? now - lastStm32TelemetryMs : UINT32_MAX;

    Serial.printf("remote=%s session=%u seq=%u wireless_age=%lums rssi=%d stm32_age=%lums state=%u faults=0x%04X\n",
                  remoteKnown ? "yes" : "no",
                  activeSessionId,
                  lastAcceptedSequence,
                  static_cast<unsigned long>(wirelessAge),
                  latestRssiDbm,
                  static_cast<unsigned long>(stm32Age),
                  latestStm32Telemetry.vehicle_state,
                  latestStm32Telemetry.fault_flags);
}

void setup() {
    Serial.begin(115200);
    delay(300);

    pinMode(Config::COMM_ENABLE_PIN, OUTPUT);
    pinMode(Config::STATUS_LED_PIN, OUTPUT);
    digitalWrite(Config::COMM_ENABLE_PIN, LOW);
    digitalWrite(Config::STATUS_LED_PIN, LOW);

    Stm32Serial.begin(115200, SERIAL_8N1, Config::UART_RX_PIN, Config::UART_TX_PIN);
    proto_parser_init(&uartParser);

    controlQueue = xQueueCreate(1, sizeof(QueuedControl));
    if (controlQueue == nullptr) {
        Serial.println("Cannot create control queue");
        ESP.restart();
    }

    WiFi.mode(WIFI_STA);
    WiFi.setChannel(Config::ESPNOW_CHANNEL);
    delay(100);

    Serial.printf("Gateway MAC: %s\n", WiFi.macAddress().c_str());
    Serial.printf("ESP-NOW channel: %u\n", Config::ESPNOW_CHANNEL);

    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW initialization failed");
        ESP.restart();
    }

    esp_now_register_recv_cb(onControlReceived);

    if (!Config::LEARN_REMOTE_ON_FIRST_VALID_PACKET && !macIsZero(Config::REMOTE_MAC)) {
        if (!addRemotePeer(Config::REMOTE_MAC)) {
            Serial.println("Cannot register configured remote peer");
            ESP.restart();
        }
    }

    Serial.println("Gateway ready");
}

void loop() {
    const uint32_t now = millis();

    processWirelessControl(now);
    processStm32Telemetry(now);

    if (now - lastUartControlMs >= Config::UART_CONTROL_PERIOD_MS) {
        lastUartControlMs = now;
        sendControlToStm32(now);
    }

    if (now - lastWirelessTelemetryMs >= Config::WIRELESS_TELEMETRY_PERIOD_MS) {
        lastWirelessTelemetryMs = now;
        sendTelemetryToRemote(now);
    }

    const bool linkFresh = haveWirelessControl &&
                           now - lastWirelessControlMs <= PROTO_CONTROL_TIMEOUT_MS;
    digitalWrite(Config::STATUS_LED_PIN,
                 linkFresh ? HIGH : (((now / 200u) & 1u) ? HIGH : LOW));

    if (now - lastDebugMs >= 1000u) {
        lastDebugMs = now;
        printDebug(now);
    }

    delay(1);
}
