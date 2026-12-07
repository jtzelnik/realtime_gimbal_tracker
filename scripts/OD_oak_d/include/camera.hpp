#pragma once

#include <depthai/depthai.hpp>

#include <memory>

namespace perception{
    class OAK_D {
        public:
        explicit OAK_D();
        int getW() const {return camW_;}
        int getH() const {return camH_;}
        const std::shared_ptr<dai::MessageQueue>& getQueue() const {return leftQueue_;}
        const dai::Pipeline& getPipeline() const {return pipeline_;}
        

        private:
        // Create DepthAI pipeline
        dai::Pipeline pipeline_;
        std::shared_ptr<dai::MessageQueue> leftQueue_;
        const int camW_{1280};
        const int camH_{800};
        const float fps_{30.0f};
    };
}