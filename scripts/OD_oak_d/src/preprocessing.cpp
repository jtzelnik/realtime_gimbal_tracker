//#define DEPTHAI_HAVE_OPENCV_SUPPORT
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

bool perception::Preprocessing::prepareFrame(perception::FrameBuffer& buffer, const std::shared_ptr<dai::MessageQueue>& leftQueue,  bool wait) {

    if (!leftQueue) throw std::runtime_error("Camera queue is uninitialized");

    /******************************************/
    nvtxRangePushA(wait ? "OAK Blocking Read" : "OAK Nonblocking Read");
    /******************************************/

    auto packet = wait
        ? leftQueue->get<dai::ImgFrame>()       // block until new frame available
        : leftQueue->tryGet<dai::ImgFrame>();   // get frame if available, if not nullptr

    if (!packet) {          // if queue returned nullptr
        nvtxRangePop();     
        return false;       // nextReady = false
    }

    buffer.timestamp = packet->getTimestamp();          
    buffer.sequenceNumber = packet->getSequenceNum();   

    buffer.frame = packet->getCvFrame();

    /******************************************/
    nvtxRangePop(); // pop OAK READ
    /******************************************/

    if(buffer.frame.cols != camW_ ||
        buffer.frame.rows != camH_ ||
        buffer.frame.type() != CV_8UC1) {

        std::cerr << "Unexpected frame format\n";
        return false;
    }

    /******************************************/
    nvtxRangePushA("PREPROCESSING");
    nvtxRangePushA("Letterboxing");
    /******************************************/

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

    /******************************************/
    nvtxRangePop(); // pop letterboxing
    nvtxRangePushA("Greyscale to BGR");
    /******************************************/

    cv::cvtColor(boxed_, boxedBGR_, cv::COLOR_GRAY2BGR);

    /******************************************/
    nvtxRangePop(); // pop BGR
    nvtxRangePushA("Load Input Buffer");
    /******************************************/

    cv::dnn::blobFromImage(
        boxedBGR_, buffer.blob,
        1.0 / 255.0,
        cv::Size(), cv::Scalar(),
        true, false, CV_32F
    );

    /******************************************/
    nvtxRangePop(); // pop load input buffer
    nvtxRangePop(); // pop preprocessing
    /******************************************/

    return true;
};