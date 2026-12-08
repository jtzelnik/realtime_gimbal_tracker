#pragma once

#include "frame_buffer.hpp"

#include <opencv2/opencv.hpp>   // OpenCV 
#include <depthai/depthai.hpp>
#include <chrono>
#include <eigen/core>

namespace perception{
    class Preprocessing{
        public:
        explicit Preprocessing(int, int, int, int);
        bool prepareFrame(perception::FrameBuffer& ,const std::shared_ptr<dai::MessageQueue>& ,bool);
        const int& getPadX() const {return padX_;}
        const int& getPadY() const {return padY_;}
        const float& getScale() const {return scale_;}

        private:
        //letterbox();

        int boxedW_{}, boxedH_{}, padX_{}, padY_{}, netInW_{}, netInH_{}, camW_{}, camH_{};
        float scale_{};
        cv::Mat resized_, boxed_, boxedBGR_;

        bool intrinsicsReady_{false};
    };
}