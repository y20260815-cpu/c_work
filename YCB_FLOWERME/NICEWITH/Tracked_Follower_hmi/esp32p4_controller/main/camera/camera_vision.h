#pragma once

#include <cstddef>
#include <cstdint>

#include "esp_err.h"

/** OV02C10 MIPI-CSI capture service.
 *
 * CameraVision owns the V4L2 buffers and continuously captures RGB565 frames
 * in PSRAM. The frame handler borrows a buffer until it returns.
 */
class CameraVision {
public:
    using FrameHandler = void (*)(const uint16_t *rgb565, uint32_t width,
                                  uint32_t height, void *context);
    struct Status {
        bool ready = false;
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t frames = 0;
        int64_t last_frame_us = 0;
    };

    CameraVision() = default;
    ~CameraVision();

    esp_err_t start();
    void stop();
    void setFrameHandler(FrameHandler handler, void *context = nullptr)
    {
        frame_handler_ = handler;
        frame_context_ = context;
    }
    Status status() const;

private:
    static void taskEntry(void *context);
    void captureLoop();
    void releaseResources();

    static constexpr int kBufferCount = 2;
    int video_fd_ = -1;
    void *buffers_[kBufferCount]{};
    size_t buffer_lengths_[kBufferCount]{};
    size_t frame_length_ = 0;
    uint32_t width_ = 0;
    uint32_t height_ = 0;
    uint32_t frames_ = 0;
    int64_t last_frame_us_ = 0;
    void *mutex_ = nullptr;
    void *task_ = nullptr;
    volatile bool stop_requested_ = false;
    bool video_initialized_ = false;
    bool streaming_ = false;
    FrameHandler frame_handler_ = nullptr;
    void *frame_context_ = nullptr;
};
