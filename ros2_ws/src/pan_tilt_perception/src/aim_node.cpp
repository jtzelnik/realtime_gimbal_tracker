// aim_node.cpp
// Points the camera at the locked target by driving the yaw and pitch servos.
// In:  /tracker/target                       (geometry_msgs/PointStamped, base_link)
//      /joint_states                         (sensor_msgs/JointState, measured servo angles)
//      TF base_link -> aim_frame             (where the camera is looking right now)
//      /robot_description                    (the URDF: each joint's velocity limit)
// Out: /forward_position_controller/commands (std_msgs/Float64MultiArray, [yaw, pitch] rad)
//
// Motion is OFF by default: it only prints what it would command.
// Turn it on with:  --ros-args -p enable:=true
//
// How it aims, every 40 ms (25 Hz, the controller's rate):
//   1. Express the target in the camera's own frame (x right, y down, z forward).
//   2. Its angle right of centre is atan2(x, z), below centre atan2(y, z).
//   3. Positive yaw turns the camera LEFT, positive pitch tilts it DOWN (from the URDF),
//      so the wanted angles are  yaw = yaw_measured - gain*right_error,  pitch = pitch_measured + gain*down_error.
//      gain = 1 points straight at the target; gain < 1 corrects only part of the error each tick.
//      The target and joint angles arrive late, so a high gain can overshoot and wobble.
//   4. Clamp to the limits and move toward the wanted angles no faster than each joint's
//      <limit velocity="..."> in the URDF. No motion until the URDF has been read.
//   5. Publish [yaw, pitch] to the forward_position_controller (only if enable is true).

#include <rclcpp/rclcpp.hpp>                           // Node, timers, logging
#include <geometry_msgs/msg/point_stamped.hpp>         // the target
#include <sensor_msgs/msg/joint_state.hpp>             // measured joint angles
#include <std_msgs/msg/float64_multi_array.hpp>        // the servo command
#include <std_msgs/msg/string.hpp>                     // /robot_description is a string (the URDF XML)
#include <tf2/exceptions.hpp>                          // tf2::TransformException
#include <tf2_ros/buffer.hpp>                          // stores recent transforms
#include <tf2_ros/transform_listener.hpp>              // fills the buffer from /tf
#include <Eigen/Geometry>                              // Quaterniond, Vector3d
#include <urdf/model.h>                                // parses URDF XML into joints and limits

#include <algorithm>                                   // std::clamp
#include <chrono>                                      // std::chrono::milliseconds
#include <cmath>                                       // std::atan2, std::abs
#include <memory>                                      // std::make_shared, std::make_unique
#include <string>                                      // std::string

// control period in seconds: one tick every 40 ms = 25 Hz, the controller manager's update rate
constexpr double kDt = 0.04;
// radians -> degrees, only used to make the log line readable
constexpr double kRadToDeg = 180.0 / M_PI;

// the node is a class deriving from rclcpp::Node, so it has its own name, parameters, clock and logger
class AimNode : public rclcpp::Node {
public:
    // constructor: runs once at startup, names the node "aim_node" and wires up all inputs and outputs
    AimNode() : Node("aim_node") {

        // define default parameter values (overwritten from launch or CLI with -p name:=value)
        // send servo commands? false = only log what would be sent
        enable_ = declare_parameter<bool>("enable", false);
        // the camera frame to aim with; its +z axis is the line of sight
        aimFrame_ = declare_parameter<std::string>("aim_frame", "oak_rgb_optical_frame");
        // yaw command range (rad), kept just inside the URDF's +-1.5 joint limits
        yawMin_ = declare_parameter<double>("yaw_min", -1.4);
        yawMax_ = declare_parameter<double>("yaw_max",  1.4);
        // pitch command range (rad): -0.6 is about 34 deg up, +0.6 about 34 deg down
        pitchMin_ = declare_parameter<double>("pitch_min", -0.6);
        pitchMax_ = declare_parameter<double>("pitch_max",  0.6);
        // errors smaller than this (rad, about 0.6 deg) are ignored, so a still target doesn't make the turret jitter
        deadband_ = declare_parameter<double>("deadband", 0.01);
        // seconds without a new /tracker/target before the turret stops and holds
        targetTimeout_ = declare_parameter<double>("target_timeout", 0.5);
        // fraction of the angular error corrected per tick (0..1); 1 = point straight at the target
        gain_ = declare_parameter<double>("gain", 1);

        // buffer stores the last several seconds of every transform, indexed by time; it shares the node's clock
        tfBuffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        // subscribes to /tf (moving links) and /tf_static (fixed links) and fills the buffer in the background
        tfListener_ = std::make_shared<tf2_ros::TransformListener>(*tfBuffer_);

        // locked target from the tracker (base_link, camera capture time), queue depth 10
        // the lambda runs on every message; [this] lets it write the node's member variables
        targetSub_ = create_subscription<geometry_msgs::msg::PointStamped>(
            "/tracker/target", 10,
            [this](geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {
                // remember the latest target
                target_ = *msg;
                // and when it arrived, so tick() can tell when it goes quiet
                targetTime_ = now();
                haveTarget_ = true;
            });

        // the URDF, read once for the joint velocity limits
        // robot_state_publisher publishes it once, "transient local": a late subscriber still receives the last message,
        // but only if the QoS here asks for the same durability
        descSub_ = create_subscription<std_msgs::msg::String>(
            "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
            [this](std_msgs::msg::String::ConstSharedPtr msg) { onRobotDescription(msg->data); });

        // measured servo angles, published by ros2_control
        jointSub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) { onJointState(*msg); });

        // [yaw, pitch] position commands (rad) for ros2_control's forward_position_controller
        cmdPub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
            "/forward_position_controller/commands", 10);

        // call tick() every 40 ms, independent of when messages arrive
        timer_ = create_wall_timer(std::chrono::milliseconds(40), [this] { tick(); });

        // startup summary: which frame it aims with, and whether motion is on
        RCLCPP_INFO(get_logger(), "aim_node: aiming %s, motion %s",
                    aimFrame_.c_str(), enable_ ? "ON" : "OFF (print only, enable:=true to move)");
    }

private:
    // read each joint's velocity limit (rad/s) from the URDF
    void onRobotDescription(const std::string& xml) {
        urdf::Model model;

        // parse the XML; give up if it isn't valid URDF
        if (!model.initString(xml)) {
            RCLCPP_ERROR(get_logger(), "Could not parse /robot_description");
            return;
        }

        // look up both joints by name (nullptr if missing)
        const auto yaw = model.getJoint("yaw_joint");
        const auto pitch = model.getJoint("pitch_joint");

        // both joints must exist and have a positive <limit velocity="...">, otherwise never move
        if (!yaw || !pitch || !yaw->limits || !pitch->limits ||
            yaw->limits->velocity <= 0.0 || pitch->limits->velocity <= 0.0) {
            RCLCPP_ERROR(get_logger(), "URDF has no positive <limit velocity> on yaw_joint/pitch_joint");
            return;
        }

        // store the limits and allow motion
        yawMaxSpeed_ = yaw->limits->velocity;
        pitchMaxSpeed_ = pitch->limits->velocity;
        haveLimits_ = true;

        RCLCPP_INFO(get_logger(), "URDF speed limits: yaw %.2f rad/s, pitch %.2f rad/s",
                    yawMaxSpeed_, pitchMaxSpeed_);
    }

    // pick yaw_joint and pitch_joint out of /joint_states by name (the order of the arrays is not guaranteed)
    void onJointState(const sensor_msgs::msg::JointState& msg) {
        bool gotYaw = false, gotPitch = false;

        // name[k] and position[k] describe the same joint; stop at the shorter array to stay in bounds
        for (std::size_t k = 0; k < msg.name.size() && k < msg.position.size(); ++k) {
            if (msg.name[k] == "yaw_joint")   { yawMeas_ = msg.position[k];   gotYaw = true; }
            if (msg.name[k] == "pitch_joint") { pitchMeas_ = msg.position[k]; gotPitch = true; }
        }

        // only a message with both joints counts as fresh
        if (gotYaw && gotPitch) {
            jointTime_ = now();
            haveJoints_ = true;
        }
    }

    // the control loop, called by the timer every 40 ms
    void tick() {
        // 0. safety: no fresh joint angles -> do nothing (servos hold their last command)
        //    the WARN_THROTTLE macros print at most once per 2000 ms
        if (!haveJoints_ || (now() - jointTime_).seconds() > 0.5) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No fresh /joint_states");
            // restart from the measured angles once they come back
            haveCmd_ = false;
            return;
        }

        // no speed limits yet (URDF not received): never move without them
        if (!haveLimits_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for /robot_description");
            haveCmd_ = false;
            return;
        }

        // no target, or it went quiet: hold still, and restart from the measured angles
        // next time, so a new target never makes the turret jump
        if (!haveTarget_ || (now() - targetTime_).seconds() > targetTimeout_) {
            haveCmd_ = false;
            return;
        }

        // first tick with a target: the command starts where the turret actually is
        if (!haveCmd_) {
            cmdYaw_ = yawMeas_;
            cmdPitch_ = pitchMeas_;
            haveCmd_ = true;
        }

        // 1. where is the camera looking now? transform base_link -> aim_frame
        //    TimePointZero = the newest transform available, not the one at the target's capture time
        geometry_msgs::msg::TransformStamped tf;
        try {
            tf = tfBuffer_->lookupTransform(aimFrame_, target_.header.frame_id, tf2::TimePointZero);
        } catch (const tf2::TransformException& e) {
            // transform not available yet (e.g. robot_state_publisher still starting): skip this tick
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF: %s", e.what());
            return;
        }

        // unpack the transform: rotation as a quaternion, translation as a vector
        const auto& r = tf.transform.rotation;
        const auto& t = tf.transform.translation;
        // rotation base_link -> camera (Eigen takes w first)
        const Eigen::Quaterniond q(r.w, r.x, r.y, r.z);
        // target position in base_link
        const Eigen::Vector3d p(target_.point.x, target_.point.y, target_.point.z);
        // target in the camera frame: rotate, then translate
        const Eigen::Vector3d pc = q * p + Eigen::Vector3d(t.x, t.y, t.z);

        // target behind or touching the lens: the angles below would be meaningless
        if (pc.z() < 0.2) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Target not in front of camera");
            return;
        }

        // 2. angular errors in the image (rad): + = target right of centre / below centre
        const double errRight = std::atan2(pc.x(), pc.z());
        const double errDown  = std::atan2(pc.y(), pc.z());

        // 3. wanted joint angles, measured from where the joints are now
        //    inside the deadband keep the current command (no jitter)
        double yawWant = cmdYaw_;
        double pitchWant = cmdPitch_;
        if (std::abs(errRight) > deadband_) yawWant = yawMeas_ - gain_ * errRight; // + yaw turns left: target right -> subtract
        if (std::abs(errDown) > deadband_) pitchWant = pitchMeas_ + gain_ * errDown; // + pitch tilts down: target below -> add

        // 4. never outside the limits
        yawWant = std::clamp(yawWant, yawMin_, yawMax_);
        pitchWant = std::clamp(pitchWant, pitchMin_, pitchMax_);

        // 5. move toward the wanted angles, at most (URDF velocity limit) * 40 ms per tick
        //    largest allowed change this tick (rad)
        const double yawStep = yawMaxSpeed_ * kDt;
        const double pitchStep = pitchMaxSpeed_ * kDt;
        //    clamp the change, not the angle: small changes pass through, large ones are cut to one step
        cmdYaw_ += std::clamp(yawWant - cmdYaw_, -yawStep, yawStep);
        cmdPitch_ += std::clamp(pitchWant - cmdPitch_, -pitchStep, pitchStep);

        // 6. send it (only if enabled); order [yaw, pitch], as in controllers.yaml
        if (enable_) {
            std_msgs::msg::Float64MultiArray cmd;
            cmd.data = {cmdYaw_, cmdPitch_};
            cmdPub_->publish(cmd); // /forward_position_controller/commands
        }

        // status twice a second, in degrees: image error, measured joints, command
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
            "err right %+5.1f down %+5.1f | joints yaw %+6.1f pitch %+6.1f | cmd yaw %+6.1f pitch %+6.1f deg%s",
            errRight * kRadToDeg, errDown * kRadToDeg,
            yawMeas_ * kRadToDeg, pitchMeas_ * kRadToDeg,
            cmdYaw_ * kRadToDeg, cmdPitch_ * kRadToDeg,
            enable_ ? "" : "  (motion OFF)");
    }

    // parameters, set once in the constructor
    bool enable_;
    std::string aimFrame_;
    double yawMin_, yawMax_, pitchMin_, pitchMax_, deadband_, targetTimeout_, gain_;

    // latest target and the time it arrived; time of the last complete /joint_states
    geometry_msgs::msg::PointStamped target_;
    rclcpp::Time targetTime_, jointTime_;
    // has each input arrived yet? haveCmd_ = cmdYaw_/cmdPitch_ are valid (false -> restart from the measured angles)
    bool haveTarget_{false}, haveJoints_{false}, haveCmd_{false}, haveLimits_{false};
    // joint velocity limits (rad/s), from the URDF
    double yawMaxSpeed_{0.0}, pitchMaxSpeed_{0.0};
    // measured joint angles (rad), from /joint_states
    double yawMeas_{0.0}, pitchMeas_{0.0};
    // last command sent (rad)
    double cmdYaw_{0.0}, cmdPitch_{0.0};

    // ROS plumbing: smart pointers keep each object alive for as long as the node exists
    std::unique_ptr<tf2_ros::Buffer> tfBuffer_;
    std::shared_ptr<tf2_ros::TransformListener> tfListener_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr targetSub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointSub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr descSub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmdPub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    // initialize ROS for the process
    rclcpp::init(argc, argv);
    // create the node on the heap and run its callbacks (subscriptions, timer) until Ctrl+C
    rclcpp::spin(std::make_shared<AimNode>());
    rclcpp::shutdown();
    return 0;
}
