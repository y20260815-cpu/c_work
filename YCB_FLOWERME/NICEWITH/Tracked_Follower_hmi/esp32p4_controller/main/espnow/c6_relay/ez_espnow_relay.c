#include <string.h>
#include <stdatomic.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_hosted_peer_data.h"
#include "anchor_calibration_protocol.h"
#include "tag_remote_v6.h"
#include "cir_protocol.h"

#define EZ_HOSTED_RX_MSG_ID     0x455A5258UL
#define EZ_HOSTED_STATUS_MSG_ID 0x455A5458UL
#define EZ_PACKET_MAGIC         0x455A5254UL
#define EZ_PACKET_V1_SIZE       20
#define EZ_PACKET_V2_SIZE       24
#define EZ_PACKET_V3_SIZE       sizeof(ezrt_packet_v3_t)
#define EZ_PACKET_V4_SIZE       sizeof(ezrt_packet_v4_t)
#define EZ_PACKET_V5_SIZE       sizeof(ezrt_packet_v5_t)
#define EZ_PACKET_V6_SIZE       sizeof(ezrt_packet_v6_t)
#define EZ_STATUS_SIZE          9
#define EZ_CHANNEL              1

typedef struct __attribute__((packed)) {
    uint8_t source_mac[6];
    int8_t rssi;
    uint8_t packet[EZ_PACKET_V6_SIZE];
} ez_relay_frame_t;

_Static_assert(sizeof(ez_relay_frame_t) == 193, "EZRT v6 relay frame size");

static const char *TAG = "ez_espnow_relay";
static atomic_uint radio_rx_count;
static atomic_uint tag_valid_count;
static atomic_uint tag_forwarded_count;
static atomic_uint tag_forward_error_count;
static const uint8_t broadcast_mac[ESP_NOW_ETH_ALEN] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

static void status_from_p4_cb(uint32_t msg_id, const uint8_t *data, size_t len)
{
    if (msg_id != EZ_HOSTED_STATUS_MSG_ID || !data || len != EZ_STATUS_SIZE) return;
    static unsigned status_count;
    if (++status_count == 50) {
        status_count = 0;
        ESP_LOGI(TAG, "RX_DIAG radio=%u tag_valid=%u forwarded=%u forward_error=%u",
                 atomic_load_explicit(&radio_rx_count, memory_order_relaxed),
                 atomic_load_explicit(&tag_valid_count, memory_order_relaxed),
                 atomic_load_explicit(&tag_forwarded_count, memory_order_relaxed),
                 atomic_load_explicit(&tag_forward_error_count, memory_order_relaxed));
    }
    const esp_err_t err = esp_now_send(broadcast_mac, data, len);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "FOLLOW status ESP-NOW send failed: %s", esp_err_to_name(err));
    }

}

static void calibration_from_p4_cb(uint32_t msg_id, const uint8_t *data, size_t len)
{
    ac_packet_t packet;
    if (msg_id != AC_HOST_TX || !ac_decode(data, len, &packet) || packet.type != AC_REQUEST) {
        ESP_LOGW(TAG, "Rejected calibration request");
        return;
    }
    esp_err_t err = esp_now_send(broadcast_mac, data, len);
    if (err != ESP_OK) ESP_LOGW(TAG, "Calibration request failed: %s", esp_err_to_name(err));
}

static void tag_recv_cb(const esp_now_recv_info_t *info,
                        const uint8_t *data, int len)
{
    atomic_fetch_add_explicit(&radio_rx_count, 1, memory_order_relaxed);
    if (info && data && len == sizeof(cir_packet_t)) {
        cir_relay_t cir = {0};
        if (!cir_decode(data, (size_t)len, &cir.packet)) {
            ESP_LOGW(TAG, "Rejected CIR chunk");
            return;
        }
        memcpy(cir.source_mac, info->src_addr, sizeof(cir.source_mac));
        cir.rssi = info->rx_ctrl ? info->rx_ctrl->rssi : 0;
        const esp_err_t err = esp_hosted_send_custom_data(CIR_HOST_RX,
            (const uint8_t *)&cir, sizeof(cir));
        if (err != ESP_OK) ESP_LOGW(TAG, "CIR relay failed: %s", esp_err_to_name(err));
        return;
    }
    ac_packet_t calibration;
    if (info && ac_decode(data, len, &calibration) && calibration.type != AC_REQUEST) {
        esp_err_t err = esp_hosted_send_custom_data(AC_HOST_RX, data, len);
        if (err != ESP_OK) ESP_LOGW(TAG, "Calibration result failed: %s", esp_err_to_name(err));
        return;
    }
    if (!info || !data ||
        (len != EZ_PACKET_V1_SIZE && len != EZ_PACKET_V2_SIZE &&
         len != EZ_PACKET_V3_SIZE && len != EZ_PACKET_V4_SIZE &&
         len != EZ_PACKET_V5_SIZE && len != EZ_PACKET_V6_SIZE)) return;
    uint32_t magic = 0;
    memcpy(&magic, data, sizeof(magic));
    if (magic != EZ_PACKET_MAGIC) return;
    if (len == EZ_PACKET_V3_SIZE) {
        ezrt_packet_v3_t packet;
        memcpy(&packet, data, sizeof(packet));
        if (!ezrt_v3_valid(packet)) {
            ESP_LOGW(TAG, "Rejected EZRT v3 packet");
            return;
        }
    }
    if (len == EZ_PACKET_V4_SIZE) {
        ezrt_packet_v4_t packet;
        memcpy(&packet, data, sizeof(packet));
        if (!ezrt_v4_valid(packet)) {
            ESP_LOGW(TAG, "Rejected EZRT v4 packet");
            return;
        }
    }
    if (len == EZ_PACKET_V5_SIZE) {
        ezrt_packet_v5_t packet;
        memcpy(&packet, data, sizeof(packet));
        if (!ezrt_v5_valid(packet)) {
            ESP_LOGW(TAG, "Rejected EZRT v5 packet");
            return;
        }
    }
    if (len == EZ_PACKET_V6_SIZE) {
        ezrt_packet_v6_t packet;
        memcpy(&packet, data, sizeof(packet));
        if (!ezrt_v6_valid(packet)) {
            ESP_LOGW(TAG, "Rejected EZRT v6 packet");
            return;
        }
    }

    atomic_fetch_add_explicit(&tag_valid_count, 1, memory_order_relaxed);
    ez_relay_frame_t frame = {0};
    memcpy(frame.source_mac, info->src_addr, sizeof(frame.source_mac));
    frame.rssi = info->rx_ctrl ? info->rx_ctrl->rssi : 0;
    memcpy(frame.packet, data, len);
    const size_t frame_length = sizeof(frame.source_mac) + sizeof(frame.rssi) + len;
    const esp_err_t err = esp_hosted_send_custom_data(EZ_HOSTED_RX_MSG_ID,
                                (const uint8_t *)&frame, frame_length);
    if (err != ESP_OK) {
        atomic_fetch_add_explicit(&tag_forward_error_count, 1, memory_order_relaxed);
        ESP_LOGW(TAG, "TAG relay to P4 failed: %s", esp_err_to_name(err));
    } else {
        atomic_fetch_add_explicit(&tag_forwarded_count, 1, memory_order_relaxed);
    }
}

esp_err_t ez_espnow_relay_start(void)
{
    static bool started;
    if (started) return ESP_OK;

    esp_err_t err = esp_now_init();
    if (err != ESP_OK) return err;
    err = esp_now_register_recv_cb(tag_recv_cb);
    if (err != ESP_OK) {
        esp_now_deinit();
        return err;
    }

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, broadcast_mac, sizeof(peer.peer_addr));
    peer.channel = EZ_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    err = esp_now_add_peer(&peer);
    if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
        esp_now_deinit();
        return err;
    }

    err = esp_hosted_register_custom_callback(EZ_HOSTED_STATUS_MSG_ID,
                                               status_from_p4_cb);
    if (err != ESP_OK) {
        esp_now_deinit();
        return err;
    }
    started = true;
    err = esp_hosted_register_custom_callback(AC_HOST_TX, calibration_from_p4_cb);
    if (err != ESP_OK) {
        started = false;
        esp_now_deinit();
        return err;
    }
    ESP_LOGI(TAG, "bidirectional ESP-NOW relay ready, channel=%d, EZRT v1/20B v2/24B v3/32B v4/45B v5/114B", EZ_CHANNEL);
    return ESP_OK;
}

esp_err_t ez_espnow_relay_init(void)
{
    ESP_LOGI(TAG, "relay waiting for Wi-Fi start");
    return ESP_OK;
}
