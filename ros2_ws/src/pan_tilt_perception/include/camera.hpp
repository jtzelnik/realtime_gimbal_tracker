#pragma once

#include <depthai/depthai.hpp>
#include <Eigen/Core>

#include <memory>

namespace perception{
    class OAK_D {
        public:
        explicit OAK_D();
        int getW() const {return camW_;}
        int getH() const {return camH_;}
        const std::shared_ptr<dai::MessageQueue>& getQueue() const {return syncQueue_;}
        const dai::Pipeline& getPipeline() const {return pipeline_;}
        const Eigen::Matrix3f& getK() const {return K_;}

        private:
        // Create DepthAI pipeline
        dai::Pipeline pipeline_;
        std::shared_ptr<dai::MessageQueue> syncQueue_;
        // intrinsic matrix of oak-d s-2
        Eigen::Matrix3f K_{Eigen::Matrix3f::Identity()};
        const int camW_{1280};
        const int camH_{960};
        const int monoW_{1280};
        const int monoH_{800};
        const float fps_{25.0f};
    };
}