#include "spatial.hpp"

#include <Eigen/LU>
#include <algorithm>
#include <vector>
#include <cstdint>

perception::Spatial::Spatial(const Eigen::Matrix3f& K)
    : Kinv_{K.inverse()}
{}

std::optional<Eigen::Vector3f>
perception::Spatial::backProject(const cv::Rect& box,const cv::Mat& depth) const {

    if (depth.empty() || depth.type() != CV_16UC1) return std::nullopt;

    const cv::Rect bounds(0, 0, depth.cols, depth.rows);

    // crops the box to the edges of the depth map frame
    const cv::Rect clipped = box & bounds;

    if (clipped.empty()) return std::nullopt;

    // ensures the clipped region is at least 1 pixel wide and high
    const int w = std::max(1, int(clipped.width * roiScale_));
    const int h = std::max(1, int(clipped.height * roiScale_));

    // define ROI rect
    const cv::Rect roi(
        clipped.x + (clipped.width - w) / 2,
        clipped.y + (clipped.height - h) / 2,
        w,
        h
    );

    // sample depth map
    std::vector<std::uint16_t> samples;

    const int total =
        ((roi.width + stride_ - 1) / stride_) *
        ((roi.height + stride_ - 1) / stride_);

    samples.reserve(total);

    for (int v = roi.y; v < roi.y + roi.height; v += stride_) {

        const auto* row = depth.ptr<std::uint16_t>(v);

        for (int u = roi.x; u < roi.x + roi.width; u += stride_) {

            const std::uint16_t d = row[u];

            if (d != 0)
                samples.push_back(d);
        }
    }

    //reject unreliable observations

    if (samples.empty())
        return std::nullopt;

    const float validFraction =
        float(samples.size()) / float(total);

    if (validFraction < minValidFraction_)
        return std::nullopt;

    // calculate median depth

    auto middle = samples.begin() + samples.size() / 2;

    std::nth_element(
        samples.begin(),
        middle,
        samples.end()
    );

     //convert median Z-depth to meters
    const float Z = float(*middle) * 0.001f;

    // back project into 3D
        // get roi center
    const float u = roi.x + (roi.width - 1) * 0.5f;
    const float v = roi.y + (roi.height - 1) * 0.5f;
        // 
    const Eigen::Vector3f pixel{u, v, 1.0f};
    const Eigen::Vector3f ray = Kinv_ * pixel;
    const Eigen::Vector3f position = Z * ray;

    return position;
}
