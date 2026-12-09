#define DEPTHAI_HAVE_OPENCV_SUPPORT
#include <preprocessing.hpp>
#include <algorithm>    //std::min
#include <nvtx3/nvToolsExt.h>
#include "frame_buffer.hpp"

perception::Preprocessing::Preprocessing(int camW, int camH, int netInW, int netInH){
    netInW_ = netInW;
    netInH_ = netInH;
    camW_ = camW;
    camH_ = camH;
    // --- letterbox = resize keeping aspect ratio, pad with gray 114
    scale_ = std::min(netInW / float(camW), netInH / float(camH));
    boxedW_ = int(camW * scale_), boxedH_ = int(camH * scale_);
    padX_ = (netInW - boxedW_) / 2, padY_ = (netInH - boxedH_) / 2;
}

bool perception::Preprocessing::prepareFrame(perception::FrameBuffer& buffer, const std::shared_ptr<dai::MessageQueue>& syncQueue,  bool wait) {

    if (!syncQueue) throw std::runtime_error("Camera queue is uninitialized");

    auto packet = wait
        ? syncQueue->get<dai::MessageGroup>()
        : syncQueue->tryGet<dai::MessageGroup>();

    if (!packet) {          // if queue returned nullptr
        return false;       // nextReady = false
    }

    // colour frame and the depth map aligned to it (names set on the Sync node in camera.cpp)
    auto rgbFrame = packet->get<dai::ImgFrame>("rgb");
    auto depthFrame = packet->get<dai::ImgFrame>("depth");

    if (!rgbFrame || !depthFrame) return false;

    // no sequence-number check: colour and depth come from different sensors with separate counters

    buffer.frame = rgbFrame->getCvFrame();      // BGR, 3 channels (getCvFrame always copies)
    buffer.depth = depthFrame->getFrame(true);  // true = deep copy, so it outlives the packet

    buffer.sequenceNumber = rgbFrame->getSequenceNum();
    buffer.timestamp = rgbFrame->getTimestamp();

    // validate colour cv frame
    if (buffer.frame.cols != camW_ ||
        buffer.frame.rows != camH_ ||
        buffer.frame.type() != CV_8UC3) {

        std::cerr << "Unexpected frame format\n";
        return false;
    }

    // validate depth frame (must have the colour frame's size after alignment)
    if (buffer.depth.cols != camW_ ||
        buffer.depth.rows != camH_ ||
        buffer.depth.type() != CV_16UC1) {

        std::cerr << "Unexpected depth format: " << buffer.depth.cols << "x" << buffer.depth.rows << "\n";
        return false;
    }

    cv::resize(
        buffer.frame, resized_,
        cv::Size(boxedW_, boxedH_)
    );

    cv::copyMakeBorder(
        resized_, boxed_,
        padY_, netInH_ - boxedH_ - padY_,
        padX_, netInW_ - boxedW_ - padX_,
        cv::BORDER_CONSTANT,
        cv::Scalar(114, 114, 114)               // grey on all three channels
    );

    // already BGR: no GRAY2BGR conversion needed
    cv::dnn::blobFromImage(
        boxed_, buffer.blob,
        1.0 / 255.0,
        cv::Size(), cv::Scalar(),
        true, false, CV_32F                     // swapRB = true: BGR -> RGB for YOLO
    );

    return true;
};