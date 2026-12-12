#include "ota_update.h"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "esp_app_desc.h"
#include "esp_app_format.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "nvs.h"
#include "lwip/sockets.h"

namespace {
constexpr const char *TAG = "HMI_OTA";
constexpr EventBits_t kConnected = BIT0;
constexpr EventBits_t kDisconnected = BIT1;
constexpr EventBits_t kStopped = BIT2;
constexpr size_t kHeaderSize = sizeof(esp_image_header_t) +
                               sizeof(esp_image_segment_header_t) + sizeof(esp_app_desc_t);
struct Credentials {
    char ssid[33];
    char password[64];
};
struct Status {
    char message[160] = "Enter Wi-Fi settings, then CONNECT.";
    char address[48] = "";
    int progress = 0;
};

std::atomic_bool s_requested{false};
std::atomic_bool s_drive_ready{false};
std::atomic_bool s_uploading{false};
std::atomic_bool s_connecting{false};
std::atomic_bool s_wifi_available{false};
std::atomic_bool s_online{false};
std::atomic_bool s_discoverable{false};
bool s_maintenance = true;
int64_t s_restart_at = 0;
Status s_status;
portMUX_TYPE s_status_lock = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE s_operation_lock = portMUX_INITIALIZER_UNLOCKED;
QueueHandle_t s_queue = nullptr;
EventGroupHandle_t s_wifi_events = nullptr;
httpd_handle_t s_server = nullptr;
esp_netif_t *s_netif = nullptr;
lv_obj_t *s_screen = nullptr;
lv_obj_t *s_settings_return_screen = nullptr;
lv_obj_t *s_message = nullptr;
lv_obj_t *s_address = nullptr;
lv_obj_t *s_drive_label = nullptr;
lv_obj_t *s_progress = nullptr;
lv_obj_t *s_ssid = nullptr;
lv_obj_t *s_password = nullptr;
lv_obj_t *s_keyboard = nullptr;
lv_obj_t *s_connect_button = nullptr;
lv_obj_t *s_exit_button = nullptr;

bool beginUpload()
{
    portENTER_CRITICAL(&s_operation_lock);
    const bool allowed = !s_uploading.load() && !s_connecting.load() && s_restart_at == 0;
    if (allowed) s_uploading.store(true);
    portEXIT_CRITICAL(&s_operation_lock);
    return allowed;
}

bool beginConnection()
{
    portENTER_CRITICAL(&s_operation_lock);
    const bool allowed = !s_uploading.load() && !s_connecting.load() && s_restart_at == 0;
    if (allowed) s_connecting.store(true);
    portEXIT_CRITICAL(&s_operation_lock);
    return allowed;
}

void message(const char *text)
{
    portENTER_CRITICAL(&s_status_lock);
    snprintf(s_status.message, sizeof(s_status.message), "%s", text);
    portEXIT_CRITICAL(&s_status_lock);
}

void error(const char *operation, esp_err_t err)
{
    ESP_LOGE(TAG, "%s: %s", operation, esp_err_to_name(err));
    char text[160];
    snprintf(text, sizeof(text), "%s: %s", operation, esp_err_to_name(err));
    message(text);
}

esp_err_t readCredentials(Credentials &credentials)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("hmi_ota", NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
    if (err != ESP_OK) return err;
    size_t size = sizeof(credentials.ssid);
    err = nvs_get_str(handle, "ssid", credentials.ssid, &size);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) {
        size = sizeof(credentials.password);
        err = nvs_get_str(handle, "password", credentials.password, &size);
        if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    }
    nvs_close(handle);
    return err;
}

esp_err_t saveCredentials(const Credentials &credentials)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("hmi_ota", NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    err = nvs_set_str(handle, "ssid", credentials.ssid);
    if (err == ESP_OK) err = nvs_set_str(handle, "password", credentials.password);
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

void wifiEvent(void *, esp_event_base_t base, int32_t id, void *data)
{
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const auto *event = static_cast<const ip_event_got_ip_t *>(data);
        portENTER_CRITICAL(&s_status_lock);
        snprintf(s_status.address, sizeof(s_status.address), "http://" IPSTR,
                 IP2STR(&event->ip_info.ip));
        portEXIT_CRITICAL(&s_status_lock);
        s_online.store(true);
        xEventGroupSetBits(s_wifi_events, kConnected);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_online.store(false);
        portENTER_CRITICAL(&s_status_lock);
        s_status.address[0] = '\0';
        portEXIT_CRITICAL(&s_status_lock);
        ESP_LOGW(TAG, "Wi-Fi disconnected");
        message("Wi-Fi disconnected. Check settings and press CONNECT.");
        xEventGroupSetBits(s_wifi_events, kDisconnected);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_STOP) {
        xEventGroupSetBits(s_wifi_events, kStopped);
    }
}

esp_err_t reject(httpd_req_t *request, const char *status, const char *reason)
{
    ESP_LOGW(TAG, "Upload rejected: %s", reason);
    message(reason);
    httpd_resp_set_status(request, status);
    httpd_resp_set_hdr(request, "Connection", "close");
    const esp_err_t response = httpd_resp_sendstr(request, reason);
    if (response != ESP_OK) ESP_LOGW(TAG, "Error response failed: %s", esp_err_to_name(response));
    return ESP_FAIL; // Close the session rather than parse an unread body as another request.
}

bool onLocalWifiSubnet(httpd_req_t *request)
{
    if (!s_online.load() || !s_netif) return false;
    esp_netif_ip_info_t local = {};
    sockaddr_storage peer = {};
    socklen_t length = sizeof(peer);
    if (esp_netif_get_ip_info(s_netif, &local) != ESP_OK ||
        local.ip.addr == 0 || local.netmask.addr == 0 ||
        getpeername(httpd_req_to_sockfd(request),
                    reinterpret_cast<sockaddr *>(&peer), &length) != 0) return false;
    uint32_t address;
    if (peer.ss_family == AF_INET) {
        address = reinterpret_cast<const sockaddr_in *>(&peer)->sin_addr.s_addr;
#if CONFIG_LWIP_IPV6
    } else if (peer.ss_family == AF_INET6) {
        const auto &ipv6 = reinterpret_cast<const sockaddr_in6 *>(&peer)->sin6_addr;
        if (!IN6_IS_ADDR_V4MAPPED(&ipv6)) return false;
        memcpy(&address, ipv6.s6_addr + 12, sizeof(address));
#endif
    } else {
        return false;
    }
    return (address & local.netmask.addr) == (local.ip.addr & local.netmask.addr);
}

esp_err_t indexHandler(httpd_req_t *request)
{
    extern const uint8_t page_start[] asm("_binary_ota_upload_html_start");
    extern const uint8_t page_end[] asm("_binary_ota_upload_html_end");
    httpd_resp_set_type(request, "text/html; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    httpd_resp_set_hdr(request, "X-Frame-Options", "DENY");
    httpd_resp_set_hdr(request, "Content-Security-Policy",
                       "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; frame-ancestors 'none'");
    return httpd_resp_send(request, reinterpret_cast<const char *>(page_start),
                           page_end - page_start - 1);
}

esp_err_t uploadHandler(httpd_req_t *request)
{
    if (!onLocalWifiSubnet(request))
        return reject(request, "403 Forbidden", "OTA is available only on the HMI Wi-Fi subnet.");
    if (s_maintenance && !s_drive_ready.load())
        return reject(request, "409 Conflict", "Waiting for fresh CAN zero-RPM feedback.");
    char content_type[48];
    if (httpd_req_get_hdr_value_str(request, "Content-Type", content_type,
                                    sizeof(content_type)) != ESP_OK ||
        strcmp(content_type, "application/octet-stream") != 0)
        return reject(request, "400 Bad Request", "Send the raw P4 application binary.");
    const esp_partition_t *partition = esp_ota_get_next_update_partition(nullptr);
    if (!partition)
        return reject(request, "503 Service Unavailable", "No OTA partition. USB flash the new partition table first.");
    if (request->content_len < kHeaderSize || request->content_len > partition->size)
        return reject(request, "413 Content Too Large", "Invalid image size for the OTA slot.");
    if (!beginUpload())
        return reject(request, "409 Conflict", "Device busy: connecting, uploading or restarting.");
    if (!s_maintenance) {
        s_drive_ready.store(false);
        s_requested.store(true);
        message("Stopping drive before receiving firmware.");
        const int64_t stop_deadline = esp_timer_get_time() + 5000000;
        while (!s_drive_ready.load() && esp_timer_get_time() < stop_deadline)
            vTaskDelay(pdMS_TO_TICKS(50));
        if (!s_drive_ready.load()) {
            s_requested.store(false);
            s_uploading.store(false);
            return reject(request, "409 Conflict", "CAN zero-RPM confirmation timed out.");
        }
    }

    uint8_t buffer[4096];
    esp_ota_handle_t handle = 0;
    bool begun = false;
    size_t received = 0;
    size_t first_size = 0;
    unsigned timeouts = 0;
    const int64_t deadline = esp_timer_get_time() + 300000000;
    esp_err_t err = ESP_OK;
    const char *failure = nullptr;
    message("Receiving firmware. Do not switch off power.");
    portENTER_CRITICAL(&s_status_lock);
    s_status.progress = 0;
    portEXIT_CRITICAL(&s_status_lock);

    while (received < request->content_len) {
        if (!s_drive_ready.load()) { failure = "CAN stop confirmation lost. Update aborted."; break; }
        if (esp_timer_get_time() >= deadline) { failure = "Upload time limit exceeded."; break; }
        const size_t wanted = begun
            ? std::min(sizeof(buffer), request->content_len - received)
            : kHeaderSize - first_size;
        const int count = httpd_req_recv(request,
            reinterpret_cast<char *>(buffer + (begun ? 0 : first_size)), wanted);
        if (count == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts <= 3) continue;
        if (count <= 0) { failure = "Upload connection interrupted or timed out."; break; }
        timeouts = 0;
        received += count;
        size_t write_size = count;
        if (!begun) {
            first_size += count;
            if (first_size < kHeaderSize) continue;
            esp_image_header_t image;
            esp_app_desc_t description;
            memcpy(&image, buffer, sizeof(image));
            memcpy(&description, buffer + sizeof(image) + sizeof(esp_image_segment_header_t),
                    sizeof(description));
            if (image.magic != ESP_IMAGE_HEADER_MAGIC || image.chip_id != ESP_CHIP_ID_ESP32P4 ||
                description.magic_word != ESP_APP_DESC_MAGIC_WORD ||
                strncmp(description.project_name, esp_app_get_description()->project_name,
                        sizeof(description.project_name)) != 0) {
                failure = "Not a matching P4 HMI application image.";
                break;
            }
            err = esp_ota_begin(partition, OTA_WITH_SEQUENTIAL_WRITES, &handle);
            if (err != ESP_OK) { failure = "Cannot begin OTA."; break; }
            begun = true;
            write_size = first_size;
        }
        err = esp_ota_write(handle, buffer, write_size);
        if (err != ESP_OK) { failure = "Flash write failed."; break; }
        portENTER_CRITICAL(&s_status_lock);
        s_status.progress = static_cast<int>(received * 100 / request->content_len);
        portEXIT_CRITICAL(&s_status_lock);
    }

    if (failure) {
        if (begun) {
            const esp_err_t abort_err = esp_ota_abort(handle);
            if (abort_err != ESP_OK) error("OTA abort failed", abort_err);
        }
    } else {
        err = esp_ota_end(handle);
        if (err != ESP_OK) failure = "Image validation failed. Previous firmware retained.";
        else if (!s_drive_ready.load()) failure = "CAN stop confirmation lost. Previous firmware retained.";
        else {
            err = esp_ota_set_boot_partition(partition);
            if (err != ESP_OK) failure = "Cannot select new boot image.";
        }
    }
    if (failure) {
        if (err != ESP_OK) ESP_LOGE(TAG, "OTA failed: %s", esp_err_to_name(err));
        if (!s_maintenance) s_requested.store(false);
        s_uploading.store(false);
        return reject(request, "400 Bad Request", failure);
    }

    ESP_LOGI(TAG, "P4 OTA validated (%u bytes)", static_cast<unsigned>(received));
    message("Firmware validated. Restarting into normal mode.");
    httpd_resp_set_hdr(request, "Connection", "close");
    const esp_err_t response = httpd_resp_sendstr(request, "Firmware validated. Restarting.");
    if (response != ESP_OK) ESP_LOGW(TAG, "Success response failed: %s", esp_err_to_name(response));
    const int64_t restart_at = esp_timer_get_time() + 2000000;
    portENTER_CRITICAL(&s_operation_lock);
    s_restart_at = restart_at;
    portEXIT_CRITICAL(&s_operation_lock);
    return response;
}

esp_err_t startServer()
{
    if (s_server) return ESP_OK;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;
    config.max_open_sockets = 3;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 5;
    esp_err_t err = httpd_start(&s_server, &config);
    if (err != ESP_OK) return err;
    httpd_uri_t index = {};
    index.uri = "/";
    index.method = HTTP_GET;
    index.handler = indexHandler;
    httpd_uri_t upload = {};
    upload.uri = "/update";
    upload.method = HTTP_POST;
    upload.handler = uploadHandler;
    err = httpd_register_uri_handler(s_server, &index);
    if (err == ESP_OK) err = httpd_register_uri_handler(s_server, &upload);
    if (err != ESP_OK) {
        const esp_err_t stop_err = httpd_stop(s_server);
        if (stop_err != ESP_OK) error("HTTP server cleanup failed", stop_err);
        else s_server = nullptr;
    }
    return err;
}

esp_err_t prepareNetif()
{
    if (s_netif) return ESP_OK;
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    s_netif = esp_netif_create_default_wifi_sta();
    if (!s_netif) return ESP_ERR_NO_MEM;
    s_wifi_events = xEventGroupCreate();
    if (!s_wifi_events) return ESP_ERR_NO_MEM;
    err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifiEvent, nullptr);
    if (err == ESP_OK)
        err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifiEvent, nullptr);
    return err;
}

esp_err_t initializeWifi()
{
    esp_err_t err = prepareNetif();
    if (err != ESP_OK) return err;
    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&config);
    if (err == ESP_OK) err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err == ESP_OK) err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err == ESP_OK) err = esp_wifi_start();
    return err;
}

void networkTask(void *)
{
    const esp_err_t init_err = s_maintenance ? initializeWifi()
        : (s_netif && s_wifi_events ? ESP_OK : ESP_ERR_INVALID_STATE);
    if (init_err != ESP_OK) {
        error("Wi-Fi initialization failed; restart to retry", init_err);
        vTaskDelete(nullptr);
        return;
    }
    s_wifi_available.store(true);
    bool wifi_started = true;
    Credentials credentials = {};
    const esp_err_t saved = readCredentials(credentials);
    if (saved != ESP_OK) {
        error("Cannot read saved Wi-Fi settings", saved);
    } else if (credentials.ssid[0] && beginConnection()) {
        if (xQueueSend(s_queue, &credentials, 0) != pdTRUE)
            s_connecting.store(false);
    }
    memset(&credentials, 0, sizeof(credentials));
    while (xQueueReceive(s_queue, &credentials, portMAX_DELAY) == pdTRUE) {
        if (s_uploading.load()) {
            message("Cannot change Wi-Fi during an update.");
            s_connecting.store(false);
            continue;
        }
        if (s_server) {
            const esp_err_t stop_err = httpd_stop(s_server);
            if (stop_err != ESP_OK) {
                error("HTTP server stop failed", stop_err);
                s_connecting.store(false);
                continue;
            }
            s_server = nullptr;
        }
        // Wait for STA_STOP so the old disconnect event cannot fail the new connection.
        if (s_maintenance && wifi_started) {
            xEventGroupClearBits(s_wifi_events, kStopped);
            const esp_err_t stop_err = esp_wifi_stop();
            if (stop_err != ESP_OK) {
                error("Wi-Fi stop failed", stop_err);
                s_connecting.store(false);
                continue;
            }
            wifi_started = false;
            if (!(xEventGroupWaitBits(s_wifi_events, kStopped, pdTRUE, pdFALSE,
                                      pdMS_TO_TICKS(5000)) & kStopped)) {
                error("Wi-Fi stop event timed out", ESP_ERR_TIMEOUT);
                s_connecting.store(false);
                continue;
            }
        }
        if (!s_maintenance && s_online.load()) {
            xEventGroupClearBits(s_wifi_events, kDisconnected);
            const esp_err_t disconnect_err = esp_wifi_disconnect();
            if (disconnect_err != ESP_OK ||
                !(xEventGroupWaitBits(s_wifi_events, kDisconnected, pdTRUE, pdFALSE,
                                      pdMS_TO_TICKS(5000)) & kDisconnected)) {
                message("Could not disconnect from the previous Wi-Fi network.");
                s_connecting.store(false);
                continue;
            }
        }
        xEventGroupClearBits(s_wifi_events, kConnected | kDisconnected);
        wifi_config_t config = {};
        memcpy(config.sta.ssid, credentials.ssid, strlen(credentials.ssid));
        memcpy(config.sta.password, credentials.password, strlen(credentials.password));
        config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
        if (!s_maintenance) config.sta.channel = 1;
        esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &config);
        if (err == ESP_OK && s_maintenance) {
            err = esp_wifi_start();
            if (err == ESP_OK) wifi_started = true;
        }
        if (err == ESP_OK) err = esp_wifi_connect();
        if (err != ESP_OK) {
            error("Wi-Fi connection failed", err);
            s_connecting.store(false);
            continue;
        }
        message("Connecting to Wi-Fi...");
        const EventBits_t bits = xEventGroupWaitBits(s_wifi_events, kConnected | kDisconnected,
            pdTRUE, pdFALSE, pdMS_TO_TICKS(20000));
        if (!(bits & kConnected)) {
            ESP_LOGW(TAG, "Wi-Fi connection failed or timed out");
            message("Connection failed. Check SSID/password and 2.4 GHz Wi-Fi.");
        } else {
            wifi_ap_record_t ap = {};
            if (!s_maintenance &&
                (esp_wifi_sta_get_ap_info(&ap) != ESP_OK || ap.primary != 1)) {
                esp_wifi_disconnect();
                esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
                message("Wi-Fi must use channel 1 for simultaneous Tag operation.");
                s_connecting.store(false);
                continue;
            }
            if (s_maintenance) err = saveCredentials(credentials);
            if (err != ESP_OK) error("Wi-Fi credential save failed", err);
            const esp_err_t server_err = startServer();
            s_discoverable.store(server_err == ESP_OK);
            if (server_err != ESP_OK) error("HTTP server start failed", server_err);
            else if (err == ESP_OK) message("Connected. Scan for this HMI on your PC.");
        }
        memset(&credentials, 0, sizeof(credentials));
        s_connecting.store(false);
    }
    ESP_LOGE(TAG, "OTA command queue stopped");
    vTaskDelete(nullptr);
}

void discoveryTask(void *)
{
    constexpr char probe[] = "TRACKED_HMI_OTA_DISCOVER_V1";
    const int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd >= 0) {
        sockaddr_in address = {};
        address.sin_family = AF_INET;
        address.sin_port = htons(42176);
        address.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0) {
            for (;;) {
                sockaddr_in peer = {};
                socklen_t size = sizeof(peer);
                char packet[64];
                const int length = recvfrom(fd, packet, sizeof(packet), 0,
                    reinterpret_cast<sockaddr *>(&peer), &size);
                if (length < 0) break;
                if (length != sizeof(probe) - 1 ||
                    memcmp(packet, probe, sizeof(probe) - 1) != 0 ||
                    !s_online.load() || !s_discoverable.load()) continue;
                char reply[96];
                const int count = snprintf(reply, sizeof(reply), "TRACKED_HMI_OTA_V1|%.31s",
                                           esp_app_get_description()->version);
                sendto(fd, reply, count, 0, reinterpret_cast<sockaddr *>(&peer), size);
            }
        }
        close(fd);
    }
    ESP_LOGE(TAG, "OTA discovery socket stopped");
    vTaskDelete(nullptr);
}

void setLabel(lv_obj_t *label, const char *text)
{
    if (label && strcmp(lv_label_get_text(label), text) != 0) lv_label_set_text(label, text);
}

void refreshScreen(lv_timer_t *)
{
    Status status;
    portENTER_CRITICAL(&s_status_lock);
    status = s_status;
    portEXIT_CRITICAL(&s_status_lock);
    setLabel(s_message, status.message);
    setLabel(s_address, status.address);
    setLabel(s_drive_label, s_drive_ready.load()
        ? "Drive stopped. Motion controls disabled."
        : "Waiting for fresh CAN feedback: both motors must remain at 0 RPM.");
    if (s_progress) lv_bar_set_value(s_progress, status.progress, LV_ANIM_OFF);
    if (s_connect_button) {
        if (!s_wifi_available.load() || s_uploading.load() || s_connecting.load())
            lv_obj_add_state(s_connect_button, LV_STATE_DISABLED);
        else lv_obj_remove_state(s_connect_button, LV_STATE_DISABLED);
    }
    if (s_exit_button) {
        if (s_uploading.load()) lv_obj_add_state(s_exit_button, LV_STATE_DISABLED);
        else lv_obj_remove_state(s_exit_button, LV_STATE_DISABLED);
    }
}

void focusField(lv_event_t *event)
{
    lv_obj_t *field = lv_event_get_target_obj(event);
    if (!s_keyboard) {
        s_keyboard = lv_keyboard_create(s_screen);
        if (!s_keyboard) return;
        lv_obj_set_size(s_keyboard, 1024, 260);
        lv_obj_align(s_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
    }
    lv_obj_clear_flag(s_keyboard, LV_OBJ_FLAG_HIDDEN);
    lv_keyboard_set_textarea(s_keyboard, field);
}

bool credentialsFromFields(Credentials &credentials)
{
    const char *ssid = lv_textarea_get_text(s_ssid);
    const char *password = lv_textarea_get_text(s_password);
    if (strlen(ssid) == 0 || strlen(ssid) > 32 ||
        strlen(password) < 8 || strlen(password) > 63) {
        message("SSID: 1-32 bytes. WPA2 password: 8-63 bytes.");
        return false;
    }
    snprintf(credentials.ssid, sizeof(credentials.ssid), "%s", ssid);
    snprintf(credentials.password, sizeof(credentials.password), "%s", password);
    return true;
}

void saveSettingsEvent(lv_event_t *)
{
    Credentials credentials = {};
    if (!credentialsFromFields(credentials)) return;
    const esp_err_t err = saveCredentials(credentials);
    if (err == ESP_OK) {
        if (s_queue && s_wifi_available.load() && beginConnection()) {
            if (xQueueSend(s_queue, &credentials, 0) != pdTRUE) {
                s_connecting.store(false);
                message("Wi-Fi saved. Restart to connect.");
            }
        } else {
            message("Wi-Fi saved. Restart to connect.");
        }
    }
    else error("Wi-Fi credential save failed", err);
    memset(&credentials, 0, sizeof(credentials));
}

void closeSettingsEvent(lv_event_t *)
{
    if (s_requested.load() || !s_settings_return_screen) return;
    if (s_keyboard) lv_obj_add_flag(s_keyboard, LV_OBJ_FLAG_HIDDEN);
    lv_screen_load(s_settings_return_screen);
    s_settings_return_screen = nullptr;
}

void connectEvent(lv_event_t *)
{
    if (!s_queue || !s_wifi_available.load() || !beginConnection()) {
        ESP_LOGW(TAG, "Wi-Fi connect request unavailable");
        message("Wi-Fi is busy or unavailable. Wait or restart.");
        return;
    }
    Credentials credentials = {};
    if (!credentialsFromFields(credentials)) {
        s_connecting.store(false);
        return;
    }
    if (xQueueSend(s_queue, &credentials, 0) != pdTRUE) {
        ESP_LOGW(TAG, "OTA command queue is full");
        message("Wi-Fi command queue is full. Retry.");
        s_connecting.store(false);
    }
    memset(&credentials, 0, sizeof(credentials));
}

void exitEvent(lv_event_t *)
{
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_operation_lock);
    const bool allowed = !s_uploading.load();
    if (allowed) s_restart_at = now;
    portEXIT_CRITICAL(&s_operation_lock);
    if (!allowed) {
        ESP_LOGW(TAG, "Restart rejected during firmware upload");
        return;
    }
    message("Returning to normal mode when the drive is stopped.");
}

lv_obj_t *label(lv_obj_t *parent, const char *text, int x, int y, int width)
{
    lv_obj_t *object = lv_label_create(parent);
    lv_label_set_text(object, text);
    lv_obj_set_pos(object, x, y);
    lv_obj_set_width(object, width);
    lv_obj_set_style_text_font(object, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_color(object, lv_color_hex(0xFFFFFF), 0);
    return object;
}

lv_obj_t *button(lv_obj_t *parent, const char *text, int x, int y, lv_event_cb_t callback)
{
    lv_obj_t *object = lv_button_create(parent);
    lv_obj_set_pos(object, x, y);
    lv_obj_set_size(object, 230, 48);
    lv_obj_add_event_cb(object, callback, LV_EVENT_CLICKED, nullptr);
    lv_obj_t *caption = label(object, text, 0, 0, 210);
    lv_obj_set_style_text_align(caption, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(caption);
    return object;
}
}

namespace OtaUpdate {
esp_err_t prepareNetwork() { return prepareNetif(); }

esp_err_t loadBootMode(bool &maintenance)
{
    maintenance = false;
    nvs_handle_t handle;
    esp_err_t err = nvs_open("hmi_ota", NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    uint8_t boot = 0;
    err = nvs_get_u8(handle, "boot", &boot);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK && boot == 1) {
        err = nvs_set_u8(handle, "boot", 0);
        if (err == ESP_OK) err = nvs_commit(handle);
        if (err == ESP_OK) maintenance = true;
    }
    nvs_close(handle);
    s_requested.store(maintenance);
    return err;
}

bool requested() { return s_requested.load(); }
void setDriveReady(bool ready) { s_drive_ready.store(ready); }
bool restartDue()
{
    portENTER_CRITICAL(&s_operation_lock);
    const int64_t time = s_restart_at;
    portEXIT_CRITICAL(&s_operation_lock);
    return time != 0 && esp_timer_get_time() >= time;
}

esp_err_t restartIntoUpdate()
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("hmi_ota", NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, "boot", 1);
        if (err == ESP_OK) err = nvs_commit(handle);
        nvs_close(handle);
    }
    if (err != ESP_OK) error("Cannot enter update mode", err);
    else esp_restart();
    return err;
}

esp_err_t start(bool maintenance)
{
    s_maintenance = maintenance;
    s_queue = xQueueCreate(1, sizeof(Credentials));
    if (!s_queue) return ESP_ERR_NO_MEM;
    if (xTaskCreate(networkTask, "ota_wifi", 6144, nullptr, 3, nullptr) != pdPASS) {
        vQueueDelete(s_queue);
        s_queue = nullptr;
        return ESP_ERR_NO_MEM;
    }
    if (!maintenance &&
        xTaskCreate(discoveryTask, "ota_discovery", 3072, nullptr, 2, nullptr) != pdPASS)
        ESP_LOGE(TAG, "OTA discovery task creation failed");
    return ESP_OK;
}

void showScreen(bool maintenance)
{
    if (s_screen) {
        if (!maintenance) lv_screen_load(s_screen);
        return;
    }
    s_screen = lv_obj_create(maintenance ? lv_layer_top() : nullptr);
    lv_obj_set_size(s_screen, 1024, 600);
    lv_obj_set_pos(s_screen, 0, 0);
    lv_obj_set_style_pad_all(s_screen, 0, 0);
    lv_obj_set_style_border_width(s_screen, 0, 0);
    lv_obj_set_style_radius(s_screen, 0, 0);
    lv_obj_set_style_bg_color(s_screen, lv_color_hex(0x0F172A), 0);
    lv_obj_set_style_bg_opa(s_screen, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s_screen, LV_OBJ_FLAG_SCROLLABLE);
    label(s_screen, maintenance ? "P4 OTA UPDATE - keep power on" : "Wi-Fi Settings",
          16, 12, 990);
    s_message = label(s_screen, "", 16, 76, 990);
    s_address = label(s_screen, "", 16, 126, 470);
    if (maintenance) {
        s_drive_label = label(s_screen, "", 16, 44, 990);
        s_exit_button = button(s_screen, "RESTART / EXIT", 778, 268, exitEvent);
    } else {
        button(s_screen, "BACK", 778, 268, closeSettingsEvent);
        button(s_screen, "SAVE WI-FI", 16, 268, saveSettingsEvent);
    }
    {
        label(s_screen, "Wi-Fi SSID (2.4 GHz)", 16, 164, 460);
        label(s_screen, "Wi-Fi password (saved locally)", 490, 164, 518);
        s_ssid = lv_textarea_create(s_screen);
        s_password = lv_textarea_create(s_screen);
        for (lv_obj_t *field : {s_ssid, s_password}) {
            lv_textarea_set_one_line(field, true);
            lv_obj_set_size(field, 460, 54);
            lv_obj_set_style_text_font(field, &lv_font_montserrat_18, 0);
            lv_obj_add_event_cb(field, focusField, LV_EVENT_FOCUSED, nullptr);
            lv_obj_add_event_cb(field, focusField, LV_EVENT_CLICKED, nullptr);
        }
        lv_obj_set_pos(s_ssid, 16, 196);
        lv_obj_set_pos(s_password, 490, 196);
        lv_textarea_set_max_length(s_ssid, 32);
        lv_textarea_set_max_length(s_password, 63);
        lv_textarea_set_password_mode(s_password, true);
        lv_textarea_set_password_show_time(s_password, 0);
        Credentials credentials = {};
        const esp_err_t err = readCredentials(credentials);
        if (err != ESP_OK) error("Cannot read saved Wi-Fi settings", err);
        else {
            lv_textarea_set_text(s_ssid, credentials.ssid);
            lv_textarea_set_text(s_password, credentials.password);
        }
        memset(&credentials, 0, sizeof(credentials));
        if (maintenance) {
            s_connect_button = button(s_screen, "CONNECT", 16, 268, connectEvent);
            s_progress = lv_bar_create(s_screen);
            lv_obj_set_pos(s_progress, 523, 282);
            lv_obj_set_size(s_progress, 230, 20);
            lv_bar_set_range(s_progress, 0, 100);
        }
    }
    if (maintenance) lv_obj_move_foreground(s_screen);
    else lv_screen_load(s_screen);
    lv_timer_create(refreshScreen, 200, nullptr);
    refreshScreen(nullptr);
}

void requestFromSettings()
{
    if (s_requested.load() || s_settings_return_screen) return;
    s_settings_return_screen = lv_screen_active();
    ESP_LOGI(TAG, "Opening Wi-Fi Settings");
    showScreen(false);
    ESP_LOGI(TAG, "Wi-Fi Settings opened");
}

bool settingsVisible()
{
    return s_settings_return_screen != nullptr;
}

void finishBoot(bool healthy)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running->subtype == ESP_PARTITION_SUBTYPE_APP_FACTORY) return;
    esp_ota_img_states_t state;
    const esp_err_t state_err = esp_ota_get_state_partition(running, &state);
    if (state_err != ESP_OK) { error("Cannot read boot validation state", state_err); return; }
    if (state != ESP_OTA_IMG_PENDING_VERIFY) return;
    const esp_err_t err = healthy ? esp_ota_mark_app_valid_cancel_rollback()
                                  : esp_ota_mark_app_invalid_rollback_and_reboot();
    if (err != ESP_OK) error("Boot validation failed", err);
    else ESP_LOGI(TAG, "New P4 image confirmed");
}
}
