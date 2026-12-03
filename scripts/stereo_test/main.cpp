#include <atomic>
#include <csignal>
#include <opencv2/opencv.hpp>
#include "depthai/depthai.hpp"
#include <chrono>

std::atomic<bool> quitEvent(false);

void signalHandler(int) {
    quitEvent = true;
}

int main() {
    signal(SIGTERM, signalHandler);
    signal(SIGINT, signalHandler);

    dai::Pipeline pipeline;

    // DEPTH CAM
    auto monoLeft = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto monoRight = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);

    auto stereo = pipeline.create<dai::node::StereoDepth>();

    // Full Resolution
    //auto monoLeftOut = monoLeft->requestFullResolutionOutput();
    //auto monoRightOut = monoRight->requestFullResolutionOutput();

    // 400P instead of full-res 800P
    auto monoLeftOut  = monoLeft->requestOutput({640, 400});
    auto monoRightOut = monoRight->requestOutput({640, 400});

    monoLeftOut->link(stereo->left);
    monoRightOut->link(stereo->right);

    stereo->setRectification(true);
    //stereo->setExtendedDisparity(true);
    // 3. Drop extended disparity unless you need depth closer than ~0.5 m
    stereo->setExtendedDisparity(false);
    stereo->setLeftRightCheck(true);

    // Create queue with default arguments (16 frame queue)
    //auto depthQueue = stereo->depth.createOutputQueue();

    // Newest frame only; drop the backlog
    auto depthQueue = stereo->depth.createOutputQueue(1, false);

    // IMU: on-chip fusion without the magnetometer (servos nearby)
    auto imu = pipeline.create<dai::node::IMU>();
    imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER_CALIBRATED, 480);
    imu->enableIMUSensor(dai::IMUSensor::GYROSCOPE_CALIBRATED, 400);
    imu->setBatchReportThreshold(1);
    imu->setMaxBatchReports(10);
    auto imuQueue = imu->out.createOutputQueue(100, false);   // deep: keep every sample

    pipeline.start();
    while(pipeline.isRunning() && !quitEvent) {
        // 1. Newest depth frame (blocks until one arrives)
        auto depth = depthQueue->get<dai::ImgFrame>();
        auto lat = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - depth->getTimestamp()).count();

        // 2. Drain every IMU sample that arrived since the last frame
        int nImu = 0;
        float ax = 0, ay = 0, az = 0;
        float wx = 0, wy = 0, wz = 0;
        while(auto imuData = imuQueue->tryGet<dai::IMUData>()) {
            for(auto& p : imuData->packets) {
                ax = p.acceleroMeter.x;  ay = p.acceleroMeter.y;  az = p.acceleroMeter.z;   // m/s^2
                wx = p.gyroscope.x;    wy = p.gyroscope.y;    wz = p.gyroscope.z;     // rad/s
                ++nImu;
            }
        }

        // 3. Display
        cv::Mat colorizedDepth = dai::utility::colorizeDepthFrame(*depth).getCvFrame();
        cv::imshow("depth", colorizedDepth);

        std::cout << std::fixed << std::setprecision(1)
                  << "lat " << lat << " ms | imu pkts " << nImu
                  << std::setprecision(3)
                  << " | a (" << ax << ", " << ay << ", " << az << ")"
                  << " | w (" << wx << ", " << wy << ", " << wz << ") rad/s\n";

        int key = cv::waitKey(1);
        if(key == 'q') {
            break;
        }
    }
}