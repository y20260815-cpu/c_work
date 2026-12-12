#pragma once

#include <stdint.h>
#include "tag_remote_protocol.h"
#include "../../../shared/anchor_calibration_protocol.h"
#include "../../../shared/cir_protocol.h"

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

class SweeperEspNow {
public:
    static constexpr uint32_t kMagic = TagRemoteProtocol::kMagic; // "EZRT"
    static constexpr uint8_t kVersion = TagRemoteProtocol::kVersion;
    static constexpr uint8_t kChannel = 1;
    static constexpr uint32_t kHostedMessageId = 0x455A5258UL; // "EZRX"
    static constexpr uint32_t kHostedStatusMessageId = 0x455A5458UL; // "EZTX"
    static constexpr uint32_t kStatusMagic = 0x455A4653UL; // "EZFS"

    enum Key : uint8_t {
        KEY_FORWARD = 1U << 0,
        KEY_REVERSE = 1U << 1,
        KEY_LEFT    = 1U << 2,
        KEY_RIGHT   = 1U << 3,
        KEY_FOLLOW  = 1U << 4,
        KEY_VACUUM  = 1U << 5,
        KEY_MASK    = 0x3F,
    };

    using Packet = TagRemoteProtocol::PacketV4;

    struct Frame {
        bool valid = false;
        TagRemoteProtocol::Sample packet = {};
        uint8_t source_mac[6] = {};
        int8_t rssi = 0;
        int64_t received_us = 0;
    };

    struct __attribute__((packed)) StatusPacket {
        uint32_t magic;
        uint16_t sequence;
        uint8_t flags;       // bit0: FOLLOW enabled
        uint16_t crc16;
    };

    bool init();
    Frame poll(TickType_t wait_ticks = 0);
    bool sendFollowStatus(bool enabled);
    bool sendCalibration(const ac_packet_t &packet);
    bool pollCalibration(ac_packet_t &packet);
    struct CirFrame {
        cir_relay_t relay;
        int64_t received_us;
    };
    bool pollCir(CirFrame &frame);
    bool isReady() const { return m_ready; }
    uint32_t rejectedCount() const { return m_rejected; }

    static uint16_t packetCrc(const Packet &packet);

private:
    struct QueueItem {
        TagRemoteProtocol::Sample packet;
        uint8_t source_mac[6];
        int8_t rssi;
        int64_t received_us;
    };

    static void receiveCallback(uint32_t msg_id, const uint8_t *data,
                                size_t length);
    static uint16_t crc16Ccitt(const uint8_t *data, size_t length);

    static SweeperEspNow *s_instance;
    QueueHandle_t m_queue = nullptr;
    QueueHandle_t m_calibration_queue = nullptr;
    QueueHandle_t m_cir_queue = nullptr;
    bool m_ready = false;
    volatile uint32_t m_rejected = 0;
    uint16_t m_status_sequence = 0;
};

static_assert(sizeof(SweeperEspNow::Packet) == 45,
              "TagRemotePacket v4 must stay C6-compatible at 45 bytes");
static_assert(sizeof(SweeperEspNow::StatusPacket) == 9,
              "FOLLOW status packet must stay packed at 9 bytes");
