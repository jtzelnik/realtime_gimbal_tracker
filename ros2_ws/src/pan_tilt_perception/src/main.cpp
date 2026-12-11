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
    // auto detectionPub = node->create_publisher<vision_msgs::msg::Detection2DArray>("/perception/detections", rclcpp::SensorDataQoS());
    // raw rgb image for viewing in rviz
    auto imagePub = node->create_publisher<sensor_msgs::msg::Image>("/perception/image_rect", rclcpp::SensorDataQoS());
    // annotated rgb image for viewing in rviz
    auto annotatedPub = node->create_publisher<sensor_msgs::msg::Image>("/perception/image_annotated", rclcpp::SensorDataQoS());
    // stereo depth image for viewing in rviz
    auto depthPub = node->create_publisher<sensor_msgs::msg::Image>("/perception/depth", rclcpp::SensorDataQoS());
    // detections for rviz 
    auto spatialPub = node->create_publisher<visualization_msgs::msg::Marker>("/perception/spatial_markers", 1);
    // detections for the tracker_node
    auto detection3dPub = node->create_publisher<vision_msgs::msg::Detection3DArray>("/perception/detections_3d", rclcpp::SensorDataQoS());

    // instantiate an array of two buffers for multi frame processing
    perception::FrameBuffer buffers[2];

    // initialize inference pipeline
    perception::Inference inference{enginePath.c_str(), buffers};

    // initialize oak_d connection
    perception::OAK_D oak_d;

    // initialize spatial processing object
    perception::Spatial spatial{oak_d.getK()};  

    // initialize image preprocessing object
    perception::Preprocessing preprocessing(
        oak_d.getW(),
        oak_d.getH(),
        inference.getInW(),
        inference.getInH()
    );

    // initialize postprocessing object
    perception::Postprocessing postprocessing(CONF, IOU);
    
        //counter for processed frames
    int n{}, current{};
    //  store the starting time of the entire processing loop
    auto start = std::chrono::steady_clock::now();

    // retreive first frame from oak_d queue and populate buffer, wait until available
    bool ready = preprocessing.prepareFrame(buffers[current], oak_d.getQueue(), true);

    while (ready && oak_d.getPipeline().isRunning() && rclcpp::ok() && ++n) {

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
        header.stamp = toRosTimestamp(*node, buffers[current].timestamp);

        // which coordinate frame the numbers in the message are wrt
        header.frame_id = frameId;

        // Configure spatial visualization marker
        visualization_msgs::msg::Marker marker;

        // consistent wallclock time and reference frame
        marker.header = header;
        marker.header.frame_id = targetFrame;

        // namespace and ID for manipulating and refering to the message
        marker.ns = "spatial_detections";
        marker.id = 0;

        // type of message and action for adding
        marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;

        marker.pose.orientation.w = 1.0;

        // marker size
        marker.scale.x = 0.10;
        marker.scale.y = 0.10;
        marker.scale.z = 0.10;

        // marker color
        marker.color.r = 1.0f;
        marker.color.g = 0.5f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0f;

        // how long the marker lasts before deletion
        marker.lifetime = rclcpp::Duration::from_seconds(0.3);

        // Retrieve surviving detections
        const auto& boxes = postprocessing.getBoxes();
        const auto& keep = postprocessing.getKeep();
        const auto& classIds = postprocessing.getClassIds();

        // empty array message, refreshed every loop
        vision_msgs::msg::Detection3DArray detection3dArray;

        // copy header from marker message. 
        detection3dArray.header = marker.header;

        if (!keep.empty()) {
            try {
                // Retrieve camera (wrt base) pose at image acquisition time
                const auto tf = tfBuffer.lookupTransform(
                    targetFrame,
                    frameId,
                    rclcpp::Time(header.stamp, node->get_clock()->get_clock_type()), // rclcpp::Time and clock type
                    rclcpp::Duration::from_seconds(0.05)
                );

                // Convert ROS transformation to Eigen
                const Eigen::Isometry3d T = toEigenTransform(tf);

                // create a hypothesis 
                for (int k : keep) { // for every index of a kept detection from NMS

                    // Back-project detection into camera coordinates
                    const auto position = spatial.backProject(boxes[k], buffers[current].depth);

                    if (!position) continue;

                        //filter distance
                    if (position->z() < 0.6f || position->z() > 6.0f) continue;
                    if (classIds[k] != 0) continue;   // class 0 = remote (fine-tuned model)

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
                    // Detection3DArray contains a vector of Detection3D
                    vision_msgs::msg::Detection3D detection3d;
                    detection3d.header = detection3dArray.header;
                    detection3d.bbox.center.position = point;

                    // Detection3D contains a vector of ObjectHypothesisWithPose
                    vision_msgs::msg::ObjectHypothesisWithPose objectHypothesisWithPose;
                    objectHypothesisWithPose.hypothesis.class_id = std::to_string(classIds[k]);
                    objectHypothesisWithPose.hypothesis.score = postprocessing.getScores()[k];
                    objectHypothesisWithPose.pose.pose.position = point;

                    detection3d.results.push_back(objectHypothesisWithPose);
                    detection3dArray.detections.push_back(detection3d);
                    /////////////////////////////////////////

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
        if (marker.points.empty()) marker.action = visualization_msgs::msg::Marker::DELETE;

        // publish object detection markers for rviz
        spatialPub->publish(marker); //perception/spatial_markers

        // publish detections for tracker
        detection3dPub->publish(detection3dArray); //perception/detections_3d

        // publish rgb image
        if (imagePub->get_subscription_count() > 0) { // if anything subscribes to /perception/image_rect
            const cv::Mat& frame = buffers[current].frame;
            const std::string encoding = frame.channels() == 1 ? "mono8" : "bgr8";
            auto imageMsg = cv_bridge::CvImage( header, encoding, frame).toImageMsg();
            imagePub->publish(*imageMsg);
        }

        // publish depth image
        if (depthPub->get_subscription_count() > 0) { // if anything subscribes to /perception/image_depth
            auto depthMsg = cv_bridge::CvImage(header, "16UC1", buffers[current].depth).toImageMsg();
            depthPub->publish(*depthMsg);
        }
        
        // publish annotated rgb image
        if (annotatedPub->get_subscription_count() > 0) { // if anything subscribes to /perception/image_annotated
            postprocessing.drawAnnotations(buffers[current]);
            const cv::Mat& frame = buffers[current].frame;
            const std::string encoding = frame.channels() == 1 ? "mono8" : "bgr8";
            auto msg = cv_bridge::CvImage(header, encoding, frame).toImageMsg();
            annotatedPub->publish(*msg);
        }

        // Calculate per-frame processing time
        double ms_proc = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        // calculate time since frame was created.
        double ageMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - buffers[current].timestamp).count();

        // get next frame from the oak-d queue
        if (!nextReady && oak_d.getPipeline().isRunning()) nextReady = preprocessing.prepareFrame(buffers[next], oak_d.getQueue(), true);

        current = next;
        ready = nextReady;

        // Calculate time since image was created
        double ms_loop = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        
        // increments frame counter, prints processing time every 100 frames

        if (n % 100 == 0) {RCLCPP_INFO(node->get_logger(), "Frame age (after publishing): %.1fms", ageMs);
                           RCLCPP_INFO(node->get_logger(), "Processing: %31d frames, %.1f ms/frame (%.0f FPS)", n, ms_proc, 1000.0 / ms_proc);
                           RCLCPP_INFO(node->get_logger(), "Full loop (include frame aquisition): %d frames, %.1f ms/frame (%.0f FPS)", n, ms_loop, 1000.0 / ms_loop);}

        rclcpp::spin_some(node);
    }
    // Caclulate overall throughput
    //  calculate elapsed time of the entire frame-processing loop in seconds
    double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

    //  print number of processed frames, average overall throughput, and output filename
    RCLCPP_INFO(node->get_logger(), "TOTAL: %d frames, %.2f FPS.", n, n / secs);

    cudaStreamSynchronize(inference.getStream());
    inference.destroy();
    rclcpp::shutdown();
    return 0;
}
