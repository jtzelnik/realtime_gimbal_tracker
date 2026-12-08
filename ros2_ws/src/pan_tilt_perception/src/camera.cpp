#include <camera.hpp>


perception::OAK_D::OAK_D(){

    // Create camera nodes
    auto left = pipeline_.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);

    auto right = pipeline_.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);

    // Request monochrome camera outputs
    auto leftOut = left->requestOutput(
        {camW_, camH_},
        dai::ImgFrame::Type::RAW8,
        dai::ImgResizeMode::STRETCH,
        fps_
    );

    auto rightOut = right->requestOutput(
        {camW_, camH_},
        dai::ImgFrame::Type::RAW8,
        dai::ImgResizeMode::STRETCH,
        fps_
    );

    // Create stereo processing node
    auto stereo = pipeline_.create<dai::node::StereoDepth>();

    leftOut->link(stereo->left);
    rightOut->link(stereo->right);

    // Configure stereo processing
    stereo->setRectification(true);
    // remove inconsisten stereo matches, particularly around occlusion boundaries
    stereo->setLeftRightCheck(true);
    // Improves disparity precision, particularly at longer distances
    stereo->setSubpixel(true);
    // Extends the minimum measurable distance
    stereo->setExtendedDisparity(false);
    stereo->setDepthAlign(dai::StereoDepthConfig::AlgorithmControl::DepthAlign::RECTIFIED_LEFT);

    auto sync = pipeline_.create<dai::node::Sync>();

    sync->setRunOnHost(false);
    sync->setSyncThreshold(std::chrono::milliseconds(5));
    sync->setSyncAttempts(-1);

    stereo->rectifiedLeft.link(sync->inputs["left"]);
    stereo->depth.link(sync->inputs["depth"]);

    syncQueue_ = sync->out.createOutputQueue(1, false);

    // Start executing the pipeline
    pipeline_.start();
}