#include <camera.hpp>

#include <Eigen/Core>

#include <iostream>
#include <stdexcept>
#include <chrono>


perception::OAK_D::OAK_D(){

    // Create camera nodes
    auto rgb = pipeline_.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);

    auto left = pipeline_.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);

    auto right = pipeline_.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    
    auto rgbOut = rgb->requestOutput(
        {camW_, camH_},
        dai::ImgFrame::Type::BGR888i,
        dai::ImgResizeMode::CROP,
        fps_,
        true
    );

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
    rgbOut->link(stereo->inputAlignTo);

    auto sync = pipeline_.create<dai::node::Sync>();

    sync->setRunOnHost(false);
    sync->setSyncThreshold(std::chrono::milliseconds(5));
    sync->setSyncAttempts(-1);

        rgbOut->link(sync->inputs["rgb"]);
    stereo->depth.link(sync->inputs["depth"]);

    syncQueue_ = sync->out.createOutputQueue(1, false);

    // Start executing the pipeline
    pipeline_.start();

    // Retrieve first synchronized message group
    bool timedOut{false};

    auto packet = syncQueue_->get<dai::MessageGroup>(
        std::chrono::seconds(5), timedOut
    );

    if (timedOut || !packet)
        throw std::runtime_error("Camera initialization failed");

    // Extract rectified left image
    auto leftFrame = packet->get<dai::ImgFrame>("left");

    if (!leftFrame)
        throw std::runtime_error("Missing left frame");

    // Retrieve effective intrinsic matrix
    const auto K = leftFrame->getTransformation().getIntrinsicMatrix();

    // Copy intrinsics into Eigen matrix
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            K_(i, j) = K[i][j];
        }
    }


    // verify depth metrics
    auto depthFrame = packet->get<dai::ImgFrame>("depth");

    if (!depthFrame)
        throw std::runtime_error("Missing depth frame");

    const auto depthK =
        depthFrame->getTransformation().getIntrinsicMatrix();

    std::cout << "Depth intrinsics:\n";

    for (const auto& row : depthK) {
        for (float value : row)
            std::cout << value << " ";

        std::cout << "\n";
    }

    std::cout << "Rectified intrinsics:\n" << K_ << "\n";
}