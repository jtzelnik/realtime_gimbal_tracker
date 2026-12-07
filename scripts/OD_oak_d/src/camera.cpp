#include <camera.hpp>


perception::OAK_D::OAK_D(){

    // Create DepthAI pipeline
    dai::Pipeline pipeline_;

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
    stereo->setLeftRightCheck(false);
    stereo->setSubpixel(false);
    stereo->setExtendedDisparity(false);

    // Create host output queue
    auto leftQueue_ = stereo->rectifiedLeft.createOutputQueue(
        1,      // max queue depth of one
        false   // dont block when full
    );

    // Start executing the pipeline
    pipeline_.start();
}