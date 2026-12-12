#include "sweeper_espnow.h"

#include <string.h>

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_wifi.h"
#include "esp_timer.h"
extern "C" {
#include "esp_hosted_misc.h"
}

namespace {
const char *TAG = "sweeper_espnow";
}

SweeperEspNow *SweeperEspNow::s_instance = nullptr;

uint16_t SweeperEspNow::crc16Ccitt(const uint8_t *data, size_t length)
{
    return TagRemoteProtocol::crc16Ccitt(data, length);
}

uint16_t SweeperEspNow::packetCrc(const Packet &packet)
{
    return TagRemoteProtocol::packetCrc(packet);
}

void SweeperEspNow::receiveCallback(uint32_t msg_id, const uint8_t *data,
                                    size_t length)
{
    SweeperEspNow *self = s_instance;
    if (self && msg_id == CIR_HOST_RX) {
        CirFrame frame = {};
        if (!data || length != sizeof(frame.relay) || !self->m_cir_queue) {
            ESP_LOGW(TAG, "Invalid CIR envelope");
            return;
        }
        memcpy(&frame.relay,data,sizeof(frame.relay));
        if (!cir_valid(&frame.relay.packet)) {
            ESP_LOGW(TAG, "Invalid CIR chunk");
            return;
        }
        frame.received_us = esp_timer_get_time();
        if (xQueueSend(self->m_cir_queue,&frame,0) != pdTRUE)
            ESP_LOGW(TAG, "CIR queue full; dropping diagnostic chunk");
        return;
    }
    if (self && msg_id == AC_HOST_RX) {
        ac_packet_t packet;
        if (self->m_calibration_queue && ac_decode(data, length, &packet) &&
            packet.type != AC_REQUEST) {
            xQueueOverwrite(self->m_calibration_queue, &packet);
        } else {
            ++self->m_rejected;
            ESP_LOGW(TAG, "Invalid calibration result");
        }
        return;
    }
    if (!self || !self->m_queue || !data || msg_id != kHostedMessageId ||
        length < TagRemoteProtocol::kRelayHeaderSize) {
        if (self) ++self->m_rejected;
        return;
    }

    QueueItem item = {};
    if (!TagRemoteProtocol::decode(data + TagRemoteProtocol::kRelayHeaderSize,
                                  length - TagRemoteProtocol::kRelayHeaderSize,
                                  item.packet)) {
        ++self->m_rejected;
        return;
    }

    memcpy(item.source_mac, data, sizeof(item.source_mac));
    item.received_us = esp_timer_get_time();
    memcpy(&item.rssi, data + sizeof(item.source_mac), sizeof(item.rssi));
    xQueueOverwrite(self->m_queue, &item);
}

bool SweeperEspNow::init()
{
    if (m_ready) return true;

    m_queue = xQueueCreate(1, sizeof(QueueItem));
    m_calibration_queue = xQueueCreate(1, sizeof(ac_packet_t));
    m_cir_queue = xQueueCreate(16, sizeof(CirFrame));
    if (!m_queue || !m_calibration_queue || !m_cir_queue) {
        ESP_LOGE(TAG, "receive queue allocation failed");
        return false;
    }
    s_instance = this;

    wifi_init_config_t wifi_cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&wifi_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(err));
        return false;
    }
    if ((err = esp_wifi_set_storage(WIFI_STORAGE_RAM)) != ESP_OK ||
        (err = esp_wifi_set_mode(WIFI_MODE_STA)) != ESP_OK ||
        (err = esp_wifi_start()) != ESP_OK ||
        (err = esp_wifi_set_ps(WIFI_PS_NONE)) != ESP_OK ||
        (err = esp_wifi_set_channel(kChannel, WIFI_SECOND_CHAN_NONE)) != ESP_OK) {
        ESP_LOGE(TAG, "remote Wi-Fi start failed: %s", esp_err_to_name(err));
        return false;
    }

    uint8_t channel = 0;
    wifi_second_chan_t secondary = WIFI_SECOND_CHAN_NONE;
    err = esp_wifi_get_channel(&channel, &secondary);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "C6 channel read failed: %s", esp_err_to_name(err));
        return false;
    }
    if (channel != kChannel) {
        ESP_LOGE(TAG, "C6 channel mismatch: actual=%u expected=%u", channel, kChannel);
        return false;
    }
    uint8_t mac[6] = {};
    err = esp_wifi_get_mac(WIFI_IF_STA, mac);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "C6 MAC read failed: %s", esp_err_to_name(err));
        return false;
    }
    ESP_LOGI(TAG, "C6 STA %02X:%02X:%02X:%02X:%02X:%02X channel=%u power_save=OFF",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], channel);

    if ((err = esp_hosted_register_custom_callback(kHostedMessageId,
                                                    &receiveCallback)) != ESP_OK) {
        ESP_LOGE(TAG, "C6 relay callback failed: %s", esp_err_to_name(err));
        return false;
    }

    m_ready = true;
    err = esp_hosted_register_custom_callback(AC_HOST_RX, &receiveCallback);
    if (err != ESP_OK) {
        m_ready = false;
        ESP_LOGE(TAG, "Calibration callback failed: %s", esp_err_to_name(err));
        return false;
    }
    err = esp_hosted_register_custom_callback(CIR_HOST_RX, &receiveCallback);
    if (err != ESP_OK) {
        m_ready = false;
        ESP_LOGE(TAG, "CIR callback failed: %s", esp_err_to_name(err));
        return false;
    }
    ESP_LOGI(TAG, "C6 ESP-NOW relay ready (EZRT v1/20B v2/24B v3/32B v4/45B, CIR v1)");
    return true;
}

bool SweeperEspNow::sendCalibration(const ac_packet_t &packet)
{
    if (!m_ready) return false;
    const esp_err_t err = esp_hosted_send_custom_data(AC_HOST_TX,
        reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
    if (err != ESP_OK) ESP_LOGW(TAG, "Calibration send failed: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

bool SweeperEspNow::pollCalibration(ac_packet_t &packet)
{
    return m_calibration_queue && xQueueReceive(m_calibration_queue, &packet, 0) == pdTRUE;
}

bool SweeperEspNow::pollCir(CirFrame &frame)
{
    return m_cir_queue && xQueueReceive(m_cir_queue,&frame,0) == pdTRUE;
}

SweeperEspNow::Frame SweeperEspNow::poll(TickType_t wait_ticks)
{
    Frame frame;
    QueueItem item = {};
    if (!m_queue || xQueueReceive(m_queue, &item, wait_ticks) != pdTRUE) {
        return frame;
    }
    frame.valid = true;
    frame.packet = item.packet;
    memcpy(frame.source_mac, item.source_mac, sizeof(frame.source_mac));
    frame.rssi = item.rssi;
    frame.received_us = item.received_us;
    return frame;
}

bool SweeperEspNow::sendFollowStatus(bool enabled)
{
    if (!m_ready) return false;

    StatusPacket status = {};
    status.magic = kStatusMagic;
    status.sequence = m_status_sequence++;
    status.flags = enabled ? 0x01 : 0x00;
    status.crc16 = crc16Ccitt(reinterpret_cast<const uint8_t *>(&status),
                              sizeof(status));
    const esp_err_t err = esp_hosted_send_custom_data(
        kHostedStatusMessageId,
        reinterpret_cast<const uint8_t *>(&status), sizeof(status));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "FOLLOW status send failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}
