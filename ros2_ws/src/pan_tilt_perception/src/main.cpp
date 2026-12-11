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
#include <Eigen/Geometry>
#include <tf2/exceptions.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include <iostream> //std::cerr
#include <chrono>
#include <memory>
#include <string>

Eigen::Isometry3d toEigenTransform(const geometry_msgs::msg::TransformStamped& tf) {
    const auto& q = tf.transform.rotation;
    const auto& t = tf.transform.translation;

    const Eigen::Quaterniond rotation{
        q.w, q.x, q.y, q.z
    };

    Eigen::Isometry3d T{
        Eigen::Isometry3d::Identity()
    };

    T.linear() = rotation.normalized().toRotationMatrix();

    T.translation() = Eigen::Vector3d{
        t.x, t.y, t.z
    };

    return T;
}

rclcpp::Time toRosTimestamp(const rclcpp::Node& node, const std::chrono::steady_clock::time_point& timestamp)
{
    // system monotonic
    const auto steadyNow = std::chrono::steady_clock::now();
    // system wall-clock
    const auto rosNow = node.now();
    // nanoseconds since image was created
    const auto age = std::chrono::duration_cast<std::chrono::nanoseconds>(steadyNow - timestamp);
    // wallclock time when the image was taken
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
    // Initialize ROS for the process
    rclcpp::init(argc, argv);

    // Instantiate node in heap with shared pointer in stack
    auto node = std::make_shared<rclcpp::Node>("perception_node");

    // hand a shared pointer to the node's clock to the buffer so timestamps are synchronized
        // buffer stores the last several seconds of every transform indexed by time
    tf2_ros::Buffer tfBuffer{node->get_clock()};

    // Subscribes to /tf (moving links send periodically) and /tf_static (fixed links sent once), populates the buffer
    tf2_ros::TransformListener tfListener{tfBuffer};

    // frame for which to get the transformation from the sensor frame
    const std::string targetFrame{"base_link"};

    // define default parameter values (overwritten from launch or CLI)
    const auto enginePath = node->declare_parameter<std::string>("engine_path", "/app/models/yolov5s.engine");
    const auto frameId = node->declare_parameter<std::string>("frame_id", "oak_left_rectified_optical_frame");
    const float CONF = node->declare_parameter<double>("confidence_threshold", 0.25);
    const float IOU = node->declare_parameter<double>("iou_threshold", 0.45);

    // create shared_ptr to publisher object associated with the main node on the ros graph
    auto detectionPub = node->create_publisher<vision_msgs::msg::Detection2DArray>("/perception/detections", rclcpp::SensorDataQoS());
    auto imagePub = node->create_publisher<sensor_msgs::msg::Image>("/perception/image_rect", rclcpp::SensorDataQoS());
    auto annotatedPub = node->create_publisher<sensor_msgs::msg::Image>("/perception/image_annotated", rclcpp::SensorDataQoS());
    auto depthPub = node->create_publisher<sensor_msgs::msg::Image>("/perception/depth", rclcpp::SensorDataQoS());
    auto spatialPub = node->create_publisher<visualization_msgs::msg::Marker>("/perception/spatial_markers", 1);
    auto detection3dPub = node->create_publisher<vision_msgs::msg::Detection3DArray>("/perception/detections_3d", rclcpp::SensorDataQoS());

    // instantiate an array of two buffers for multi frame processing
    perception::FrameBuffer buffers[2];

    // 
    perception::Inference inference{enginePath.c_str(), buffers};
    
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

        // Construct header
        std_msgs::msg::Header header;

        // gets wallclock time of image creation
        header.stamp = toRosTimestamp(
            *node,
            buffers[current].timestamp
        );

        // which coordinate frame the numbers in the message are wrt
        header.frame_id = frameId;

        // Configure spatial visualization marker
        visualization_msgs::msg::Marker marker;

        marker.header = header;
        marker.header.frame_id = targetFrame;

        marker.ns = "spatial_detections";
        marker.id = 0;

        marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;

        marker.pose.orientation.w = 1.0;

        marker.scale.x = 0.10;
        marker.scale.y = 0.10;
        marker.scale.z = 0.10;

        marker.color.r = 1.0f;
        marker.color.g = 0.5f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0f;

        marker.lifetime = rclcpp::Duration::from_seconds(0.3);

        // Retrieve surviving detections
        const auto& boxes = postprocessing.getBoxes();
        const auto& keep = postprocessing.getKeep();
        const auto& classIds = postprocessing.getClassIds();

        // empty array message, refreshed every loop
        vision_msgs::msg::Detection3DArray det3d;
        // copy header from viz message. 
        det3d.header = marker.header;

        ////////////////////////////////////
        std::vector<std::pair<cv::Point, std::string>> labels;
        ////////////////////////////////////

        if (!keep.empty()) {
            try {
                // Retrieve camera (wrt base) pose at image acquisition time
                const auto tf = tfBuffer.lookupTransform(
                    targetFrame,
                    frameId,
                    rclcpp::Time(header.stamp, node->get_clock()->get_clock_type()),
                    rclcpp::Duration::from_seconds(0.05)
                );

                // Convert ROS transformation to Eigen
                const Eigen::Isometry3d T = toEigenTransform(tf);

                for (int k : keep) {

                    // Back-project detection into camera coordinates
                    const auto position = spatial.backProject(
                        boxes[k],
                        buffers[current].depth
                    );

                    if (!position) continue;

                        //filter
                    if (position->z() < 0.6f || position->z() > 6.0f) continue;
                    if (classIds[k] != 0) continue;   // class 0 = remote (fine-tuned model)

                    ////////////////////////////////////////////////////
                    labels.emplace_back(boxes[k].tl(), cv::format("Z=%.2f m", position->z()));
                    ////////////////////////////////////////////////////

                    const Eigen::Vector3d pCamera = position->cast<double>();

                    // Transform point into robot base coordinates
                    const Eigen::Vector3d pBase = T * pCamera;

                    // Convert Eigen vector into ROS point
                    geometry_msgs::msg::Point point;

                    point.x = pBase.x();
                    point.y = pBase.y();
                    point.z = pBase.z();

                    marker.points.push_back(point);

                    /////////////////////////////////////////
                    vision_msgs::msg::Detection3D d;
                    d.header = det3d.header;
                    d.bbox.center.position = point;

                    vision_msgs::msg::ObjectHypothesisWithPose h;
                    h.hypothesis.class_id = std::to_string(classIds[k]);
                    h.hypothesis.score = postprocessing.getScores()[k];
                    h.pose.pose.position = point;

                    d.results.push_back(h);
                    det3d.detections.push_back(d);
                    /////////////////////////////////////////

                    // Print diagnostic every 60 processed frames
                    if (n % 60 == 0) {
                        std::cout
                            << "Class: " << classIds[k]
                            << " | Camera: " << pCamera.transpose()
                            << " | Base: " << pBase.transpose()
                            << "\n";
                    }
                }
            } catch (const tf2::TransformException& e) {
                RCLCPP_WARN_THROTTLE(
                    node->get_logger(),
                    *node->get_clock(),
                    2000,
                    "TF lookup failed: %s",
                    e.what()
                );
            }
        }

        // Clear previous markers if no valid measurements exist
        if (marker.points.empty()) {
            marker.action = visualization_msgs::msg::Marker::DELETE;
        }

        spatialPub->publish(marker);
        detection3dPub->publish(det3d);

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

        //////////////////////////////////////////////////////////////////////////
        for (const auto& [corner, text] : labels)
    cv::putText(buffers[current].frame, text, corner + cv::Point(0, 40),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
        /////////////////////////////////////////////////////////////////////////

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
