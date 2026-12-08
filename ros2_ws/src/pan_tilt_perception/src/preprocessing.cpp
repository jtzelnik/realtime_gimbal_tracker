#define DEPTHAI_HAVE_OPENCV_SUPPORT
#include <preprocessing.hpp>
#include <algorithm>    //std::min
#include <nvtx3/nvToolsExt.h>
#include "frame_buffer.hpp"

perception::Preprocessing::Preprocessing(perception::FrameBuffer& buffer, int camW, int camH, int netInW, int netInH){
    netInW_ = netInW;
    netInH_ = netInH;
    camW_ = camW;
    camH_ = camH;
    // --- letterbox = resize keeping aspect ratio, pad with gray 114
    scale_ = std::min(netInW / float(camW), netInH / float(camH));
    boxedW_ = int(camW * scale_), boxedH_ = int(camH * scale_);
    padX_ = (netInW - boxedW_) / 2, padY_ = (netInH - boxedH_) / 2;

    // set up intrinsic matrix of oak-d
    const auto K = leftFrame->getTransformation().getIntrinsicMatrix();

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            buffer.K(i, j) = K[i][j];
        }
    }

    std::cout << buffer.K << "\n";
}

bool perception::Preprocessing::prepareFrame(perception::FrameBuffer& buffer, const std::shared_ptr<dai::MessageQueue>& syncQueue,  bool wait) {

    if (!syncQueue) throw std::runtime_error("Camera queue is uninitialized");

    auto packet = wait
        ? syncQueue->get<dai::MessageGroup>()
        : syncQueue->tryGet<dai::MessageGroup>();

    if (!packet) {          // if queue returned nullptr   
        return false;       // nextReady = false
    }

    auto leftFrame = packet->get<dai::ImgFrame>("left");
    auto depthFrame = packet->get<dai::ImgFrame>("depth");

    if (leftFrame->getSequenceNum() != depthFrame->getSequenceNum()) {
    std::cerr << "Sequence number mismatch\n";
}

    if (!leftFrame || !depthFrame) return false;

    /*
    auto packet = wait
        ? leftQueue->get<dai::ImgFrame>()       // block until new frame available
        : leftQueue->tryGet<dai::ImgFrame>();   // get frame if available, if not nullptr
    */
    buffer.frame = leftFrame->getCvFrame();
    buffer.depth = depthFrame->getFrame();

    buffer.sequenceNumber = leftFrame->getSequenceNum();
    buffer.timestamp = leftFrame->getTimestamp();


    // validate greyscale cv frame
    if(buffer.frame.cols != camW_ ||
        buffer.frame.rows != camH_ ||
        buffer.frame.type() != CV_8UC1) {

        std::cerr << "Unexpected frame format\n";
        return false;
    }

    // validate depth frame-
    if (buffer.depth.cols != camW_ ||
        buffer.depth.rows != camH_ ||
        buffer.depth.type() != CV_16UC1) {

        std::cerr << "Unexpected depth format\n";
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
        cv::Scalar(114)
    );

    cv::cvtColor(boxed_, boxedBGR_, cv::COLOR_GRAY2BGR);

    cv::dnn::blobFromImage(
        boxedBGR_, buffer.blob,
        1.0 / 255.0,
        cv::Size(), cv::Scalar(),
        true, false, CV_32F
    );

    return true;
};