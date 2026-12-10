#pragma once

#include <opencv2/core.hpp>

#include <cstdint>
#include <chrono>

namespace perception {

    struct FrameBuffer {
        cv::Mat depth{};
        cv::Mat frame{};
        cv::Mat blob{};

        std::int64_t sequenceNumber{};
        std::chrono::steady_clock::time_point timestamp{};
    };
}