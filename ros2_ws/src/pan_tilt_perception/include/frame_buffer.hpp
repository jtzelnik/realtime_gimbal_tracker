#pragma once

#include <opencv2/core.hpp>
#include <Eigen/Core>

#include <cstdint>
#include <chrono>

namespace perception {

    struct FrameBuffer {
        cv::Mat depth;
        cv::Mat frame;
        cv::Mat blob;

        // intrinsic matrix of oak-d s-2
        Eigen::Matrix3f K{Eigen::Matrix3f::Identity()};

        std::int64_t sequenceNumber{};
        std::chrono::steady_clock::time_point timestamp{};
    };

}