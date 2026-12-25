#include "camera_vision.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "bsp/esp-bsp.h"
#include "esp_private/esp_cache_private.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_video_device.h"
#include "esp_video_init.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "linux/videodev2.h"

namespace {
constexpr const char *kTag = "camera_vision";
}

CameraVision::~CameraVision()
{
    stop();
}

esp_err_t CameraVision::start()
{
    if (task_ != nullptr) return ESP_OK;

    if (!mutex_) {
        mutex_ = xSemaphoreCreateMutex();
        if (!mutex_) return ESP_ERR_NO_MEM;
    }

    if (!video_initialized_) {
        esp_video_init_csi_config_t csi{};
        csi.sccb_config.init_sccb = false;
        csi.sccb_config.i2c_handle = bsp_i2c_get_handle();
        csi.sccb_config.freq = 100000;
        csi.reset_pin = GPIO_NUM_NC;
        csi.pwdn_pin = GPIO_NUM_NC;
        esp_video_init_config_t config{};
        config.csi = &csi;
        const esp_err_t error = esp_video_init(&config);
        if (error != ESP_OK) {
            ESP_LOGE(kTag, "esp_video_init failed: %s", esp_err_to_name(error));
            return error;
        }
        video_initialized_ = true;
    }

    video_fd_ = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
    if (video_fd_ < 0) {
        ESP_LOGE(kTag, "open %s failed (errno=%d)", ESP_VIDEO_MIPI_CSI_DEVICE_NAME, errno);
        return ESP_FAIL;
    }

    v4l2_format native{};
    native.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(video_fd_, VIDIOC_G_FMT, &native) != 0) {
        ESP_LOGE(kTag, "VIDIOC_G_FMT failed (errno=%d)", errno);
        releaseResources();
        return ESP_FAIL;
    }

    v4l2_format rgb{};
    rgb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    rgb.fmt.pix.width = native.fmt.pix.width;
    rgb.fmt.pix.height = native.fmt.pix.height;
    rgb.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB565;
    if (ioctl(video_fd_, VIDIOC_S_FMT, &rgb) != 0) {
        ESP_LOGE(kTag, "VIDIOC_S_FMT RGB565 failed (errno=%d)", errno);
        releaseResources();
        return ESP_FAIL;
    }
    width_ = rgb.fmt.pix.width;
    height_ = rgb.fmt.pix.height;
    frame_length_ = static_cast<size_t>(width_) * height_ * sizeof(uint16_t);

    size_t alignment = 0;
    if (esp_cache_get_alignment(MALLOC_CAP_SPIRAM, &alignment) != ESP_OK) {
        releaseResources();
        return ESP_FAIL;
    }
    v4l2_requestbuffers request{};
    request.count = kBufferCount;
    request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    request.memory = V4L2_MEMORY_USERPTR;
    if (ioctl(video_fd_, VIDIOC_REQBUFS, &request) != 0 || request.count < kBufferCount) {
        ESP_LOGE(kTag, "VIDIOC_REQBUFS failed (errno=%d count=%lu)", errno,
                 static_cast<unsigned long>(request.count));
        releaseResources();
        return ESP_FAIL;
    }
    for (int index = 0; index < kBufferCount; ++index) {
        v4l2_buffer buffer{};
        buffer.type = request.type;
        buffer.memory = request.memory;
        buffer.index = index;
        if (ioctl(video_fd_, VIDIOC_QUERYBUF, &buffer) != 0) {
            releaseResources();
            return ESP_FAIL;
        }
        buffer_lengths_[index] = buffer.length;
        buffers_[index] = heap_caps_aligned_alloc(alignment, buffer.length, MALLOC_CAP_SPIRAM);
        if (!buffers_[index]) {
            releaseResources();
            return ESP_ERR_NO_MEM;
        }
        buffer.m.userptr = reinterpret_cast<unsigned long>(buffers_[index]);
        buffer.length = buffer_lengths_[index];
        if (ioctl(video_fd_, VIDIOC_QBUF, &buffer) != 0) {
            releaseResources();
            return ESP_FAIL;
        }
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(video_fd_, VIDIOC_STREAMON, &type) != 0) {
        ESP_LOGE(kTag, "VIDIOC_STREAMON failed (errno=%d)", errno);
        releaseResources();
        return ESP_FAIL;
    }
    streaming_ = true;
    stop_requested_ = false;
    TaskHandle_t handle = nullptr;
    if (xTaskCreatePinnedToCore(taskEntry, "camera_rx", 6144, this, 4, &handle, 0) != pdPASS) {
        releaseResources();
        return ESP_ERR_NO_MEM;
    }
    task_ = handle;
    ESP_LOGI(kTag, "OV02C10 ready: %lux%lu RGB565", static_cast<unsigned long>(width_),
             static_cast<unsigned long>(height_));
    return ESP_OK;
}

void CameraVision::stop()
{
    stop_requested_ = true;
    for (int waits = 0; task_ && waits < 100; ++waits) vTaskDelay(pdMS_TO_TICKS(10));
    releaseResources();
    if (mutex_) {
        vSemaphoreDelete(static_cast<SemaphoreHandle_t>(mutex_));
        mutex_ = nullptr;
    }
}

void CameraVision::releaseResources()
{
    if (video_fd_ >= 0 && streaming_) {
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        ioctl(video_fd_, VIDIOC_STREAMOFF, &type);
        streaming_ = false;
    }
    for (void *&buffer : buffers_) {
        if (buffer) heap_caps_free(buffer);
        buffer = nullptr;
    }
    if (video_fd_ >= 0) close(video_fd_);
    video_fd_ = -1;
    frame_length_ = 0;
}

CameraVision::Status CameraVision::status() const
{
    Status result;
    if (!mutex_) return result;
    xSemaphoreTake(static_cast<SemaphoreHandle_t>(mutex_), portMAX_DELAY);
    result = {task_ != nullptr && last_frame_us_ != 0, width_, height_, frames_, last_frame_us_};
    xSemaphoreGive(static_cast<SemaphoreHandle_t>(mutex_));
    return result;
}

void CameraVision::taskEntry(void *context)
{
    static_cast<CameraVision *>(context)->captureLoop();
}

void CameraVision::captureLoop()
{
    while (!stop_requested_) {
        v4l2_buffer buffer{};
        buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buffer.memory = V4L2_MEMORY_USERPTR;
        if (ioctl(video_fd_, VIDIOC_DQBUF, &buffer) != 0) break;
        if (buffer.index < kBufferCount && buffer.bytesused >= frame_length_) {
            xSemaphoreTake(static_cast<SemaphoreHandle_t>(mutex_), portMAX_DELAY);
            ++frames_;
            last_frame_us_ = esp_timer_get_time();
            xSemaphoreGive(static_cast<SemaphoreHandle_t>(mutex_));
            if (frame_handler_)
                frame_handler_(static_cast<const uint16_t *>(buffers_[buffer.index]),
                               width_, height_, frame_context_);
        }
        if (buffer.index >= kBufferCount) break;
        buffer.m.userptr = reinterpret_cast<unsigned long>(buffers_[buffer.index]);
        buffer.length = buffer_lengths_[buffer.index];
        if (ioctl(video_fd_, VIDIOC_QBUF, &buffer) != 0) break;
    }
    task_ = nullptr;
    vTaskDelete(nullptr);
}
