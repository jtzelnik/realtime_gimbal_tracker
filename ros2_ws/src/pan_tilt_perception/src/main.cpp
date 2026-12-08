#include "inference.hpp"
#include "camera.hpp"
#include "preprocessing.hpp"
#include "postprocessing.hpp"
#include "frame_buffer.hpp"
#include "spatial.hpp"

#include <opencv2/core.hpp>   // OpenCV 
#include <nvtx3/nvToolsExt.h>
#include <cv_bridge/cv_bridge.hpp>

#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <cv_bridge/cv_bridge.hpp>

#include <iostream> //std::cerr
#include <chrono>
#include <memory>
#include <string>

rclcpp::Time toRosTimestamp(const rclcpp::Node& node, const std::chrono::steady_clock::time_point& timestamp)
{
    const auto steadyNow = std::chrono::steady_clock::now();
    const auto rosNow = node.now();

    const auto age = std::chrono::duration_cast<std::chrono::nanoseconds>(steadyNow - timestamp);

    return rosNow - rclcpp::Duration::from_nanoseconds(age.count());
}

vision_msgs::msg::Detection2DArray makeDetectionMessage(const perception::Postprocessing& postprocessing, const std_msgs::msg::Header& header)
{
    vision_msgs::msg::Detection2DArray msg;
    msg.header = header;

    const auto& boxes = postprocessing.getBoxes();
    const auto& scores = postprocessing.getScores();
    const auto& classIds = postprocessing.getClassIds();
    const auto& keep = postprocessing.getKeep();

    msg.detections.reserve(keep.size());

    for (int k : keep) {
        vision_msgs::msg::Detection2D detection;

        detection.header = header;

        const cv::Rect& box = boxes[k];

        detection.bbox.center.position.x = box.x + box.width / 2.0;

        detection.bbox.center.position.y = box.y + box.height / 2.0;

        detection.bbox.center.theta = 0.0;

        detection.bbox.size_x = box.width;
        detection.bbox.size_y = box.height;

        vision_msgs::msg::ObjectHypothesisWithPose result;

        result.hypothesis.class_id = std::to_string(classIds[k]);
        result.hypothesis.score = scores[k];

        detection.results.push_back(result);
        msg.detections.push_back(detection);
    }

    return msg;
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("perception_node");

    const auto enginePath = node->declare_parameter<std::string>("engine_path", "/app/models/yolov5s.engine");
    const auto frameId = node->declare_parameter<std::string>("frame_id", "oak_left_rectified_optical_frame");
    const float CONF = node->declare_parameter<double>("confidence_threshold", 0.25);
    const float IOU = node->declare_parameter<double>("iou_threshold", 0.45);

    auto detectionPub = node->create_publisher<vision_msgs::msg::Detection2DArray>("/perception/detections", rclcpp::SensorDataQoS());
    auto imagePub = node->create_publisher<sensor_msgs::msg::Image>("/perception/image_rect", rclcpp::SensorDataQoS());
    auto annotatedPub = node->create_publisher<sensor_msgs::msg::Image>("/perception/image_annotated", rclcpp::SensorDataQoS());
    auto depthPub = node->create_publisher<sensor_msgs::msg::Image>("/perception/depth", rclcpp::SensorDataQoS());

    perception::FrameBuffer buffers[2];

    perception::Inference inference{enginePath.c_str(), buffers};
    
    perception::OAK_D oak_d;

    perception::OAK_D oak_d;

    perception::Spatial spatial{oak_d.getK()};  

    perception::Preprocessing preprocessing(
        oak_d.getW(),
        oak_d.getH(),
        inference.getInW(),
        inference.getInH()
    );

    perception::Postprocessing postprocessing(CONF, IOU);
    
        //counter for processed frames
    int n{}, current{};
    //  store the starting time of the entire processing loop
    auto start = std::chrono::steady_clock::now();
    bool ready = preprocessing.prepareFrame(buffers[current], oak_d.getQueue(), true);

    while (ready && oak_d.getPipeline().isRunning() && rclcpp::ok()) {

        //  record start time of processing current frame
        auto t0 = std::chrono::steady_clock::now();
        int next = 1 - current;

        inference.infer(buffers[current]);
     
        //  Prepare next frame while GPU is working
        bool nextReady = preprocessing.prepareFrame(buffers[next], oak_d.getQueue(), false);

        cudaStreamSynchronize(inference.getStream());   // wait until the output is actually here

        // --- postprocess: each row = cx,cy,w,h,obj,cls0..cls79 (in 640x640 pixels)
        postprocessing.unpackBoxes(inference, preprocessing);

        postprocessing.NMS(n, buffers[current]);


        // call back-projection
        const auto& boxes = postprocessing.getBoxes();
        const auto& keep = postprocessing.getKeep();
        const auto& classIds = postprocessing.getClassIds();

        for (int k : keep) {

            const auto position = spatial.backProject(
                boxes[k],
                buffers[current].depth
            );

            if (!position)
                continue;

            if (n % 60 == 0) {
                std::cout << "Class: " << classIds[k]
                        << " | Position (m): "
                        << position->transpose()
                        << "\n";
            }
        }

        std_msgs::msg::Header header;

        // rclcpp duration from when frame was created to now
        header.stamp = toRosTimestamp(*node, buffers[current].timestamp);
        header.frame_id = frameId;

        /********************************************************************************************************/
        detectionPub->publish(makeDetectionMessage(postprocessing, header));
        /********************************************************************************************************/

        if (imagePub->get_subscription_count() > 0) {
            const cv::Mat& frame = buffers[current].frame;
            const std::string encoding = frame.channels() == 1 ? "mono8" : "bgr8";
            auto imageMsg = cv_bridge::CvImage( header, encoding, frame).toImageMsg();
            imagePub->publish(*imageMsg);
        }

        if (depthPub->get_subscription_count() > 0) {
            auto depthMsg = cv_bridge::CvImage(
                header,
                "16UC1",
                buffers[current].depth
            ).toImageMsg();

            depthPub->publish(*depthMsg);
        }

        postprocessing.drawAnnotations(buffers[current]);

        if (annotatedPub->get_subscription_count() > 0) {
            const cv::Mat& frame = buffers[current].frame;
            const std::string encoding = frame.channels() == 1 ? "mono8" : "bgr8";
            auto msg = cv_bridge::CvImage(header, encoding, frame).toImageMsg();
            annotatedPub->publish(*msg);
        }

        // Calculate per=frame processing time
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        cv::putText(buffers[current].frame, cv::format("%.1f ms  %.0f FPS", ms, 1000.0 / ms), {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 255), 2);

        // Advance to next frame
        if (!nextReady && oak_d.getPipeline().isRunning()) {
            nextReady = preprocessing.prepareFrame(buffers[next], oak_d.getQueue(), true);
        }

        current = next;
        ready = nextReady;

        // increments frame counter, prints processing time every 100 frames
        if (n % 100 == 0) std::cout << n << " frames " << n << "  " << ms << " ms\n";        

        rclcpp::spin_some(node);
    }
    // Caclulate overall throughput
    //  calculate elapsed time of the entire frame-processing loop in seconds
    double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    //  print number of processed frames, average overall throughput, and output filename
    std::cout << n << " frames, " << n / secs << " FPS overall\n";

    cudaStreamSynchronize(inference.getStream());
    inference.destroy();
    rclcpp::shutdown();
    return 0;
}
