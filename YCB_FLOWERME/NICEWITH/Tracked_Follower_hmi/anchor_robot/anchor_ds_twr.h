#pragma once

static uint8_t ds_sequence = 0;
static ac_packet_t calibration_cache = {};
static uint32_t ds_completed = 0, ds_failed = 0;
static DsExchangeDiagnostic ds_pending_diagnostic;
static bool ds_diagnostic_pending = false;
static uint32_t ds_diagnostic_last_ms = 0, ds_diagnostic_dropped = 0;
static uint32_t ds_last_rx_status = 0;
static uint8_t ds_diagnostic_line = 0;
static size_t ds_diagnostic_offset = 0;
static char ds_diagnostic_text[384];

static void ds_queue_diagnostic(const DsExchangeDiagnostic &diagnostic)
{
    if (ds_diagnostic_pending) {
        ++ds_diagnostic_dropped;
        return;
    }
    ds_pending_diagnostic = diagnostic;
    ds_diagnostic_pending = true;
    ds_diagnostic_line = 0;
    ds_diagnostic_offset = 0;
    ds_diagnostic_text[0] = 0;
}

static void ds_flush_diagnostic()
{
    if (!ds_diagnostic_pending ||
        (is_master && (int32_t)(master_rx_guard_until_ms-millis()) > 0)) return;
    if (!ds_diagnostic_text[0]) {
        const auto &d = ds_pending_diagnostic;
        if (ds_diagnostic_line == 0)
            ds_format_exchange(ds_diagnostic_text,sizeof(ds_diagnostic_text),anchor_name,d);
        else if (ds_diagnostic_line <= 2)
            ds_format_rx(ds_diagnostic_text,sizeof(ds_diagnostic_text),anchor_name,
                         d.peer,d.sequence,ds_diagnostic_line == 1 ? "POLL" : "FINAL",
                         ds_diagnostic_line == 1 ? d.first_rx : d.second_rx);
        else
            snprintf(ds_diagnostic_text,sizeof(ds_diagnostic_text),
                     "[DS_DIAG_QUEUE] node=%s dropped=%lu\n",
                     anchor_name,(unsigned long)ds_diagnostic_dropped);
    }
    const size_t remaining = strlen(ds_diagnostic_text)-ds_diagnostic_offset;
    const int available = Serial.availableForWrite();
    if (available <= 0) return;
    const size_t count = remaining < (size_t)available ? remaining : (size_t)available;
    ds_diagnostic_offset += Serial.write(
        (const uint8_t *)ds_diagnostic_text+ds_diagnostic_offset,count);
    if (ds_diagnostic_offset == strlen(ds_diagnostic_text)) {
        ds_diagnostic_offset = 0;
        ds_diagnostic_text[0] = 0;
        if (++ds_diagnostic_line == 4) ds_diagnostic_pending = false;
    }
}

static void ds_clear()
{
    dwt_write32bitreg(SYS_STATUS_ID,
        SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
}

static void ds_header(uint8_t *frame, uint16_t destination, uint8_t function, uint8_t sequence)
{
    frame[0] = 0x41; frame[1] = 0x88; frame[2] = sequence;
    write_u16_le(frame+3, NET_PAN_ID);
    write_u16_le(frame+5, destination);
    write_u16_le(frame+7, anchor_id);
    frame[9] = function;
}

static bool ds_send(uint8_t *frame, uint16_t length, int mode)
{
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    dwt_writetxdata(length, frame, 0);
    dwt_writetxfctrl(length, 0, 1);
    if (uwb_starttx(mode) != DWT_SUCCESS) {
        ++delayed_tx_fail_count;
        return false;
    }
    const uint32_t started = millis();
    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
        if (millis()-started > 20) {
            ++delayed_tx_fail_count;
            dwt_forcetrxoff();
            Serial.printf("[%s] DS TX timeout\n", anchor_name);
            return false;
        }
    }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    return true;
}

static bool ds_receive(uint16_t peer, uint8_t function, uint8_t sequence,
                       uint16_t data_length, uint32_t timeout_uus = DS_RX_TIMEOUT_UUS)
{
    const uint32_t started = micros();
    while (true) {
        const uint32_t elapsed = micros()-started;
        if (elapsed+100 >= timeout_uus) return false;
        ds_clear();
        dwt_setrxtimeout(timeout_uus-elapsed);
        uwb_rxenable(DWT_START_RX_IMMEDIATE);
        uint32_t status;
        do {
            status = dwt_read32bitreg(SYS_STATUS_ID);
            if ((uint32_t)(micros()-started) > timeout_uus+3000) {
                dwt_forcetrxoff();
                return false;
            }
        } while (!(status & (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)));
        if (!(status & SYS_STATUS_RXFCG_BIT_MASK)) continue;
        if (!uwb_sts_good()) continue;
        ds_last_rx_status = status;
        last_rx_ts = get_rx_timestamp_u64();
        const uint32_t length = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
        if (length != (uint32_t)data_length+FCS_LEN || data_length > sizeof(rx_buffer)) continue;
        dwt_readrxdata(rx_buffer, data_length, 0);
        if (read_u16_le(rx_buffer+3) == NET_PAN_ID &&
            read_u16_le(rx_buffer+5) == anchor_id && read_u16_le(rx_buffer+7) == peer &&
            rx_buffer[2] == sequence && rx_buffer[9] == function &&
            (data_length != DS_DATA_LEN || rx_buffer[22] == DS_VERSION))
            return true;
    }
}

static void handle_ds_poll(uint16_t length)
{
    ++poll_seen_count;
    if (!uwb_sts_good()) { ++poll_reject_sts_count; return; }
    if (length != DS_DATA_LEN) { ++poll_reject_length_count; return; }
    if (rx_buffer[22] != DS_VERSION) { ++poll_reject_version_count; return; }
    if (read_u16_le(rx_buffer+5) != anchor_id) {
        ++poll_reject_destination_count; return;
    }
    const uint16_t peer = read_u16_le(rx_buffer+7);
    if ((peer != 0 && peer != MASTER_ANCHOR_ID && peer != SLAVE_ANCHOR_ID) ||
        peer == anchor_id) { ++poll_reject_peer_count; return; }
    const uint8_t sequence = rx_buffer[2];
    const bool capture_detail = millis()-ds_diagnostic_last_ms >= 500;
    if (capture_detail) ds_diagnostic_last_ms = millis();
    DsExchangeDiagnostic diagnostic;
    diagnostic.peer = peer;
    diagnostic.sequence = sequence;
    if (capture_detail) diagnostic.first_rx = ds_capture_rx(status_reg);
    const uint32_t poll_rx = (uint32_t)last_rx_ts;
    const uint32_t scheduled = (last_rx_ts + (uint64_t)DS_REPLY_UUS*UUS_TO_DWT_TIME) >> 8;
    const uint32_t response_tx =
        (uint32_t)(((uint64_t)(scheduled & 0xFFFFFFFEUL) << 8) + TX_ANT_DLY);
    uint8_t frame[DS_RESULT_FRAME_LEN] = {};
    ds_header(frame, peer, DS_RESPONSE, sequence); frame[22] = DS_VERSION;
    ac_put32(frame+10, poll_rx); ac_put32(frame+14, response_tx);
    diagnostic.poll_rx = poll_rx;
    diagnostic.response_tx = diagnostic.scheduled_tx = response_tx;
    dwt_setdelayedtrxtime(scheduled);
    ++poll_rx_count;
    if (!ds_send(frame, DS_FRAME_LEN, DWT_START_TX_DELAYED)) {
        ++response_tx_fail_count;
        if (capture_detail) ds_queue_diagnostic(diagnostic);
        ++ds_failed;
        return;
    }
    ++response_tx_ok_count;
    diagnostic.actual_tx = dwt_readtxtimestamplo32();
    diagnostic.tx_captured = true;
    if (!ds_receive(peer, DS_FINAL, sequence, DS_DATA_LEN)) {
        if (capture_detail) ds_queue_diagnostic(diagnostic);
        ++ds_failed;
        return;
    }
    const uint32_t final_rx = (uint32_t)last_rx_ts;
    ++final_rx_count;
    if (capture_detail) diagnostic.second_rx = ds_capture_rx(ds_last_rx_status);
    diagnostic.poll_tx = ac_get32(rx_buffer+10);
    diagnostic.response_rx = ac_get32(rx_buffer+14);
    diagnostic.final_tx = ac_get32(rx_buffer+18);
    diagnostic.final_rx = final_rx;
    diagnostic.intervals_captured = true;
    if (capture_detail) ds_queue_diagnostic(diagnostic);
    const double distance = ds_distance_cm(ac_get32(rx_buffer+10), ac_get32(rx_buffer+14),
        ac_get32(rx_buffer+18), poll_rx, response_tx, final_rx);
    if (!std::isfinite(distance) || distance < .5 || distance > 32767) {
        ++ds_failed;
        return;
    }
    frame[9] = DS_RESULT;
    ac_put32(frame+18, final_rx);
    const ds_responder_counters_t counters = {
        poll_rx_count, response_tx_ok_count, response_tx_fail_count,
        final_rx_count, result_tx_ok_count, result_tx_fail_count,
        rx_good_frame_count, poll_seen_count, poll_reject_sts_count,
        poll_reject_length_count, poll_reject_version_count,
        poll_reject_destination_count, poll_reject_peer_count, rx_error_count
    };
    memcpy(frame + DS_DATA_LEN, &counters, sizeof(counters));
    delayMicroseconds(DS_RESULT_TURNAROUND_US);
    if (ds_send(frame, DS_RESULT_FRAME_LEN, DWT_START_TX_IMMEDIATE)) {
        ++ds_completed; ++result_tx_ok_count;
    } else { ++ds_failed; ++result_tx_fail_count; }
}

static uint16_t ds_measure(uint16_t peer)
{
    uint8_t frame[DS_FRAME_LEN] = {};
    const uint8_t sequence = ds_sequence++;
    ds_header(frame, peer, DS_POLL, sequence); frame[22] = DS_VERSION;
    dwt_forcetrxoff(); ds_clear();
    if (!ds_send(frame, sizeof(frame), DWT_START_TX_IMMEDIATE)) return 0;
    const uint32_t poll_tx = dwt_readtxtimestamplo32();
    if (!ds_receive(peer, DS_RESPONSE, sequence, DS_DATA_LEN)) return 0;
    const uint32_t poll_rx = ac_get32(rx_buffer+10), response_tx = ac_get32(rx_buffer+14);
    const uint64_t response_rx = last_rx_ts;
    const uint32_t scheduled = (response_rx + (uint64_t)DS_REPLY_UUS*UUS_TO_DWT_TIME) >> 8;
    const uint32_t final_tx =
        (uint32_t)(((uint64_t)(scheduled & 0xFFFFFFFEUL) << 8) + TX_ANT_DLY);
    frame[9] = DS_FINAL;
    ac_put32(frame+10, poll_tx); ac_put32(frame+14, (uint32_t)response_rx);
    ac_put32(frame+18, final_tx);
    dwt_setdelayedtrxtime(scheduled);
    if (!ds_send(frame, sizeof(frame), DWT_START_TX_DELAYED) ||
        !ds_receive(peer, DS_RESULT, sequence, DS_RESULT_DATA_LEN)) return 0;
    if (ac_get32(rx_buffer+10) != poll_rx || ac_get32(rx_buffer+14) != response_tx) return 0;
    const double distance = ds_distance_cm(poll_tx, (uint32_t)response_rx, final_tx,
        poll_rx, response_tx, ac_get32(rx_buffer+18));
    return std::isfinite(distance) && distance >= .5 && distance <= 32767 ?
        (uint16_t)lround(distance) : 0;
}

static void handle_pair_command(uint16_t length)
{
    if (anchor_id != SLAVE_ANCHOR_ID || length != AC_PAIR_DATA_LEN ||
        read_u16_le(rx_buffer+5) != anchor_id ||
        read_u16_le(rx_buffer+7) != MASTER_ANCHOR_ID ||
        rx_buffer[14] != 2 || read_u16_le(rx_buffer+16) != A2_ANCHOR_ID ||
        !ac_get32(rx_buffer+10)) return;
    uint8_t reply[AC_PAIR_FRAME_LEN] = {};
    const uint8_t sequence = rx_buffer[2];
    memcpy(reply+10, rx_buffer+10, AC_PAIR_DATA_LEN-10);
    const uint16_t distance = ds_measure(A2_ANCHOR_ID);
    ds_header(reply, MASTER_ANCHOR_ID, AC_UWB_RESULT, sequence);
    write_u16_le(reply+18, distance);
    delayMicroseconds(DS_RESULT_TURNAROUND_US);
    if (!ds_send(reply, sizeof(reply), DWT_START_TX_IMMEDIATE))
        Serial.println("[A1] pair result TX failed");
}

static uint16_t measure_pair12(uint32_t request, uint8_t trial)
{
    uint8_t frame[AC_PAIR_FRAME_LEN] = {};
    const uint8_t sequence = ds_sequence++;
    ds_header(frame, SLAVE_ANCHOR_ID, AC_UWB_POLL, sequence);
    ac_put32(frame+10, request); frame[14] = 2; frame[15] = trial;
    write_u16_le(frame+16, A2_ANCHOR_ID);
    dwt_forcetrxoff(); ds_clear();
    if (!ds_send(frame, sizeof(frame), DWT_START_TX_IMMEDIATE) ||
        !ds_receive(SLAVE_ANCHOR_ID, AC_UWB_RESULT, sequence, AC_PAIR_DATA_LEN, 30000)) return 0;
    if (ac_get32(rx_buffer+10) != request || rx_buffer[14] != 2 ||
        rx_buffer[15] != trial || read_u16_le(rx_buffer+16) != A2_ANCHOR_ID) return 0;
    return read_u16_le(rx_buffer+18);
}

static void handle_calibration(uint16_t length)
{
    if (length != 10+sizeof(ac_packet_t) || read_u16_le(rx_buffer+5) != anchor_id ||
        read_u16_le(rx_buffer+7) != 0) return;
    ac_packet_t request;
    if (!ac_decode(rx_buffer+10, sizeof(request), &request) || request.type != AC_REQUEST) return;
    if (request.request_id != calibration_cache.request_id) {
        calibration_cache = request;
        calibration_cache.type = AC_RESULT;
        calibration_cache.valid_mask = 0;
        const uint8_t pair_mask = ac_requested_pair_mask(&request);
        const uint32_t started = millis();
        for (int pair = 0; pair < 3; ++pair) {
            if (!(pair_mask & (1U << pair))) continue;
            uint16_t values[AC_SAMPLES];
            uint8_t count = 0;
            for (int trial = 0; trial < AC_SAMPLES*2 && count < AC_SAMPLES; ++trial) {
                if (millis()-started > 12000) break;
                const uint16_t value = pair < 2 ?
                    ds_measure(pair == 0 ? SLAVE_ANCHOR_ID : A2_ANCHOR_ID) :
                    measure_pair12(request.request_id, (uint8_t)trial);
                if (value) values[count++] = value;
                // Allow peers to leave their result TX and re-arm RX.
                delay(10);
            }
            ac_summarize(&calibration_cache, pair, values, count);
        }
        if (!ac_result_valid_for(&calibration_cache, pair_mask)) {
            calibration_cache.type = AC_FAILED;
            calibration_cache.error = 2;
            for (int pair = 0; pair < 3; ++pair)
                if ((pair_mask & (1U << pair)) &&
                    calibration_cache.samples[pair] < AC_MIN_SAMPLES) calibration_cache.error = 1;
        }
        ac_seal(&calibration_cache);
        Serial.printf("[A0] CAL id=%lu type=%u 01=%u/%u 02=%u/%u 12=%u/%u\n",
            (unsigned long)request.request_id, calibration_cache.type,
            calibration_cache.distance_cm[0], calibration_cache.samples[0],
            calibration_cache.distance_cm[1], calibration_cache.samples[1],
            calibration_cache.distance_cm[2], calibration_cache.samples[2]);
    }
    uint8_t frame[10+sizeof(ac_packet_t)+FCS_LEN] = {};
    ds_header(frame, 0, AC_UWB_CONTROL, ds_sequence++);
    memcpy(frame+10, &calibration_cache, sizeof(calibration_cache));
    dwt_forcetrxoff(); ds_clear();
    delayMicroseconds(DS_RESULT_TURNAROUND_US);
    if (!ds_send(frame, sizeof(frame), DWT_START_TX_IMMEDIATE))
        Serial.println("[A0] calibration result TX failed");
    last_beacon_tx_ms = millis();
}
