#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <optional>

namespace perception {

    class Spatial {
    public:
        explicit Spatial(const Eigen::Matrix3f& K);

        std::optional<Eigen::Vector3f> backProject(
            const cv::Rect& box,
            const cv::Mat& depth
        ) const;

    private:
        const Eigen::Matrix3f Kinv_;

        const int stride_{4};
        const float roiScale_{0.5f};
        const float minValidFraction_{0.25f};
    };

}