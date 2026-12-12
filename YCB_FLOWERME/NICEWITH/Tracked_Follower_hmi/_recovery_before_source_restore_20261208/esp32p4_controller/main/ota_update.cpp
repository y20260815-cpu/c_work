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
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "nvs.h"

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
int64_t s_restart_at = 0;
Status s_status;
portMUX_TYPE s_status_lock = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE s_operation_lock = portMUX_INITIALIZER_UNLOCKED;
QueueHandle_t s_queue = nullptr;
EventGroupHandle_t s_wifi_events = nullptr;
httpd_handle_t s_server = nullptr;
esp_netif_t *s_netif = nullptr;
char s_token[5] = {};
lv_obj_t *s_screen = nullptr;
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
        xEventGroupSetBits(s_wifi_events, kConnected);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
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

bool authorized(httpd_req_t *request)
{
    if (httpd_req_get_hdr_value_len(request, "X-OTA-Token") != sizeof(s_token) - 1) return false;
    char token[sizeof(s_token)];
    if (httpd_req_get_hdr_value_str(request, "X-OTA-Token", token, sizeof(token)) != ESP_OK)
        return false;
    unsigned difference = 0;
    for (size_t i = 0; i < sizeof(s_token) - 1; ++i) difference |= token[i] ^ s_token[i];
    return difference == 0;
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
    if (!authorized(request))
        return reject(request, "403 Forbidden", "Invalid update code.");
    if (!s_drive_ready.load())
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

esp_err_t initializeWifi()
{
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK) return err;
    err = esp_event_loop_create_default();
    if (err != ESP_OK) return err;
    s_netif = esp_netif_create_default_wifi_sta();
    if (!s_netif) return ESP_ERR_NO_MEM;
    s_wifi_events = xEventGroupCreate();
    if (!s_wifi_events) return ESP_ERR_NO_MEM;
    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&config);
    if (err == ESP_OK)
        err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifiEvent, nullptr);
    if (err == ESP_OK)
        err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifiEvent, nullptr);
    if (err == ESP_OK) err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err == ESP_OK) err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err == ESP_OK) err = esp_wifi_start();
    return err;
}

void networkTask(void *)
{
    const esp_err_t init_err = initializeWifi();
    if (init_err != ESP_OK) {
        error("Wi-Fi initialization failed; restart to retry", init_err);
        vTaskDelete(nullptr);
        return;
    }
    s_wifi_available.store(true);
    bool wifi_started = true;
    Credentials credentials;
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
        if (wifi_started) {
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
        xEventGroupClearBits(s_wifi_events, kConnected | kDisconnected);
        wifi_config_t config = {};
        memcpy(config.sta.ssid, credentials.ssid, strlen(credentials.ssid));
        memcpy(config.sta.password, credentials.password, strlen(credentials.password));
        config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
        esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &config);
        if (err == ESP_OK) {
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
            err = saveCredentials(credentials);
            if (err != ESP_OK) error("Wi-Fi credential save failed", err);
            const esp_err_t server_err = startServer();
            if (server_err != ESP_OK) error("HTTP server start failed", server_err);
            else if (err == ESP_OK) message("Open the address on your PC. Enter the update code.");
        }
        memset(&credentials, 0, sizeof(credentials));
        s_connecting.store(false);
    }
    ESP_LOGE(TAG, "OTA command queue stopped");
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
    lv_keyboard_set_textarea(s_keyboard, lv_event_get_target_obj(event));
}

void connectEvent(lv_event_t *)
{
    if (!s_queue || !s_wifi_available.load() || !beginConnection()) {
        ESP_LOGW(TAG, "Wi-Fi connect request unavailable");
        message("Wi-Fi is busy or unavailable. Wait or restart.");
        return;
    }
    Credentials credentials = {};
    const char *ssid = lv_textarea_get_text(s_ssid);
    const char *password = lv_textarea_get_text(s_password);
    if (strlen(ssid) == 0 || strlen(ssid) > 32 ||
        strlen(password) < 8 || strlen(password) > 63) {
        ESP_LOGW(TAG, "Invalid Wi-Fi credential lengths");
        message("SSID: 1-32 bytes. WPA2 password: 8-63 bytes.");
        s_connecting.store(false);
        return;
    }
    snprintf(credentials.ssid, sizeof(credentials.ssid), "%s", ssid);
    snprintf(credentials.password, sizeof(credentials.password), "%s", password);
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

esp_err_t start()
{
    snprintf(s_token, sizeof(s_token), "%04u", static_cast<unsigned>(esp_random() % 10000));
    s_queue = xQueueCreate(1, sizeof(Credentials));
    if (!s_queue) return ESP_ERR_NO_MEM;
    if (xTaskCreate(networkTask, "ota_wifi", 6144, nullptr, 3, nullptr) != pdPASS)
        return ESP_ERR_NO_MEM;
    return ESP_OK;
}

void showScreen(bool maintenance)
{
    s_screen = lv_obj_create(lv_layer_top());
    lv_obj_set_size(s_screen, 1024, 600);
    lv_obj_set_pos(s_screen, 0, 0);
    lv_obj_set_style_pad_all(s_screen, 0, 0);
    lv_obj_set_style_border_width(s_screen, 0, 0);
    lv_obj_set_style_radius(s_screen, 0, 0);
    lv_obj_set_style_bg_color(s_screen, lv_color_hex(0x0F172A), 0);
    lv_obj_set_style_bg_opa(s_screen, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s_screen, LV_OBJ_FLAG_SCROLLABLE);
    label(s_screen, "P4 OTA UPDATE - keep power on", 16, 12, 990);
    s_drive_label = label(s_screen, "", 16, 44, 990);
    s_message = label(s_screen, "", 16, 76, 990);
    s_address = label(s_screen, "", 16, 126, 470);
    s_exit_button = button(s_screen, "RESTART / EXIT", 778, 268, exitEvent);
    if (maintenance) {
        char code[64];
        snprintf(code, sizeof(code), "Update code: %s", s_token);
        label(s_screen, code, 490, 126, 518);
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
        s_connect_button = button(s_screen, "CONNECT", 16, 268, connectEvent);
        s_progress = lv_bar_create(s_screen);
        lv_obj_set_pos(s_progress, 268, 282);
        lv_obj_set_size(s_progress, 486, 20);
        lv_bar_set_range(s_progress, 0, 100);
        s_keyboard = lv_keyboard_create(s_screen);
        lv_obj_set_size(s_keyboard, 1024, 260);
        lv_obj_align(s_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
        lv_keyboard_set_textarea(s_keyboard, s_ssid);
    } else {
        message("Stopping the drive before restarting into update mode.");
    }
    lv_obj_move_foreground(s_screen);
    lv_timer_create(refreshScreen, 200, nullptr);
    refreshScreen(nullptr);
}

void requestFromSettings()
{
    if (s_requested.exchange(true)) return;
    showScreen(false);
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
