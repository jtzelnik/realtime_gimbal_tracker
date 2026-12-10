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
//      so the wanted angles are  yaw = yaw_now - gain*right_error,  pitch = pitch_now + gain*down_error.
//      gain < 1 corrects only part of the error each tick. The target and joint angles arrive
//      late, so correcting all of it at once overshoots and wobbles.
//   4. Clamp to the limits and move toward the wanted angles no faster than each joint's
//      <limit velocity="..."> in the URDF. No motion until the URDF has been read.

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

constexpr double kDt = 0.04;                           // control period (s) = 25 Hz
constexpr double kRadToDeg = 180.0 / M_PI;             // for printing only

class AimNode : public rclcpp::Node {
public:
    AimNode() : Node("aim_node") {
        enable_        = declare_parameter<bool>("enable", false);               // send commands?
        aimFrame_      = declare_parameter<std::string>("aim_frame", "oak_rgb_optical_frame");
        yawMin_        = declare_parameter<double>("yaw_min", -1.4);             // rad, inside the +-1.5 joint limits
        yawMax_        = declare_parameter<double>("yaw_max",  1.4);             // rad
        pitchMin_      = declare_parameter<double>("pitch_min", -0.6);           // rad, about -34 deg (up)
        pitchMax_      = declare_parameter<double>("pitch_max",  0.6);           // rad, about +34 deg (down)
        deadband_      = declare_parameter<double>("deadband", 0.01);            // rad, about 0.6 deg
        targetTimeout_ = declare_parameter<double>("target_timeout", 0.5);       // s without a target -> hold
        gain_          = declare_parameter<double>("gain", 0.3);                 // fraction of the error fixed per tick (0..1)

        tfBuffer_   = std::make_unique<tf2_ros::Buffer>(get_clock());
        tfListener_ = std::make_shared<tf2_ros::TransformListener>(*tfBuffer_);

        targetSub_ = create_subscription<geometry_msgs::msg::PointStamped>(
            "/tracker/target", 10,
            [this](geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {
                target_ = *msg;                        // remember the latest target
                targetTime_ = now();                   // and when it arrived
                haveTarget_ = true;
            });

        // robot_state_publisher publishes the URDF once, "transient local": a late subscriber
        // still receives the last message. The QoS here must ask for the same durability.
        descSub_ = create_subscription<std_msgs::msg::String>(
            "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
            [this](std_msgs::msg::String::ConstSharedPtr msg) { onRobotDescription(msg->data); });

        jointSub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) { onJointState(*msg); });

        cmdPub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
            "/forward_position_controller/commands", 10);

        timer_ = create_wall_timer(std::chrono::milliseconds(40), [this] { tick(); });

        RCLCPP_INFO(get_logger(), "aim_node: aiming %s, motion %s",
                    aimFrame_.c_str(), enable_ ? "ON" : "OFF (print only, enable:=true to move)");
    }

private:
    // Read each joint's velocity limit (rad/s) from the URDF.
    void onRobotDescription(const std::string& xml) {
        urdf::Model model;
        if (!model.initString(xml)) {                                 // parse the XML
            RCLCPP_ERROR(get_logger(), "Could not parse /robot_description");
            return;
        }
        const auto yaw = model.getJoint("yaw_joint");                 // nullptr if missing
        const auto pitch = model.getJoint("pitch_joint");
        if (!yaw || !pitch || !yaw->limits || !pitch->limits ||
            yaw->limits->velocity <= 0.0 || pitch->limits->velocity <= 0.0) {
            RCLCPP_ERROR(get_logger(), "URDF has no positive <limit velocity> on yaw_joint/pitch_joint");
            return;
        }
        yawMaxSpeed_ = yaw->limits->velocity;
        pitchMaxSpeed_ = pitch->limits->velocity;
        haveLimits_ = true;
        RCLCPP_INFO(get_logger(), "URDF speed limits: yaw %.2f rad/s, pitch %.2f rad/s",
                    yawMaxSpeed_, pitchMaxSpeed_);
    }

    // Pick yaw_joint and pitch_joint out of /joint_states by name (the order is not guaranteed).
    void onJointState(const sensor_msgs::msg::JointState& msg) {
        bool gotYaw = false, gotPitch = false;
        for (std::size_t k = 0; k < msg.name.size() && k < msg.position.size(); ++k) {
            if (msg.name[k] == "yaw_joint")   { yawMeas_ = msg.position[k];   gotYaw = true; }
            if (msg.name[k] == "pitch_joint") { pitchMeas_ = msg.position[k]; gotPitch = true; }
        }
        if (gotYaw && gotPitch) {
            jointTime_ = now();
            haveJoints_ = true;
        }
    }

    void tick() {
        // 0. Safety: no fresh joint angles -> do nothing (servos hold their last command).
        if (!haveJoints_ || (now() - jointTime_).seconds() > 0.5) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No fresh /joint_states");
            haveCmd_ = false;                                         // restart from measured later
            return;
        }

        // No speed limits yet (URDF not received): never move without them.
        if (!haveLimits_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for /robot_description");
            haveCmd_ = false;
            return;
        }

        // No target, or it went quiet: hold still, and restart from the measured angles
        // next time, so a new target never makes the turret jump.
        if (!haveTarget_ || (now() - targetTime_).seconds() > targetTimeout_) {
            haveCmd_ = false;
            return;
        }

        // The command starts where the turret actually is.
        if (!haveCmd_) {
            cmdYaw_ = yawMeas_;
            cmdPitch_ = pitchMeas_;
            haveCmd_ = true;
        }

        // 1. Where is the camera looking now? Transform base_link -> aim_frame, latest available.
        geometry_msgs::msg::TransformStamped tf;
        try {
            tf = tfBuffer_->lookupTransform(aimFrame_, target_.header.frame_id, tf2::TimePointZero);
        } catch (const tf2::TransformException& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF: %s", e.what());
            return;
        }
        const auto& r = tf.transform.rotation;
        const auto& t = tf.transform.translation;
        const Eigen::Quaterniond q(r.w, r.x, r.y, r.z);               // rotation base_link -> camera
        const Eigen::Vector3d p(target_.point.x, target_.point.y, target_.point.z);
        const Eigen::Vector3d pc = q * p + Eigen::Vector3d(t.x, t.y, t.z);  // target in camera frame

        if (pc.z() < 0.2) {                                           // behind or touching the lens
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Target not in front of camera");
            return;
        }

        // 2. Angular errors in the image: + = target right of centre / below centre.
        const double errRight = std::atan2(pc.x(), pc.z());
        const double errDown  = std::atan2(pc.y(), pc.z());

        // 3. Wanted joint angles. Inside the deadband keep the current command (no jitter).
        double yawWant = cmdYaw_;
        double pitchWant = cmdPitch_;
        if (std::abs(errRight) > deadband_) yawWant = yawMeas_ - gain_ * errRight;   // + yaw = turn left
        if (std::abs(errDown) > deadband_)  pitchWant = pitchMeas_ + gain_ * errDown; // + pitch = tilt down

        // 4. Never outside the limits.
        yawWant = std::clamp(yawWant, yawMin_, yawMax_);
        pitchWant = std::clamp(pitchWant, pitchMin_, pitchMax_);

        // 5. Move toward the wanted angles, at most (URDF velocity limit) * 40 ms per tick.
        const double yawStep = yawMaxSpeed_ * kDt;
        const double pitchStep = pitchMaxSpeed_ * kDt;
        cmdYaw_ += std::clamp(yawWant - cmdYaw_, -yawStep, yawStep);
        cmdPitch_ += std::clamp(pitchWant - cmdPitch_, -pitchStep, pitchStep);

        // 6. Send it (only if enabled). Order [yaw, pitch], as in controllers.yaml.
        if (enable_) {
            std_msgs::msg::Float64MultiArray cmd;
            cmd.data = {cmdYaw_, cmdPitch_};
            cmdPub_->publish(cmd);
        }

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
            "err right %+5.1f down %+5.1f | joints yaw %+6.1f pitch %+6.1f | cmd yaw %+6.1f pitch %+6.1f deg%s",
            errRight * kRadToDeg, errDown * kRadToDeg,
            yawMeas_ * kRadToDeg, pitchMeas_ * kRadToDeg,
            cmdYaw_ * kRadToDeg, cmdPitch_ * kRadToDeg,
            enable_ ? "" : "  (motion OFF)");
    }

    // parameters
    bool enable_;
    std::string aimFrame_;
    double yawMin_, yawMax_, pitchMin_, pitchMax_, deadband_, targetTimeout_, gain_;

    // state
    geometry_msgs::msg::PointStamped target_;
    rclcpp::Time targetTime_, jointTime_;
    bool haveTarget_{false}, haveJoints_{false}, haveCmd_{false}, haveLimits_{false};
    double yawMaxSpeed_{0.0}, pitchMaxSpeed_{0.0};     // rad/s, from the URDF
    double yawMeas_{0.0}, pitchMeas_{0.0};             // measured angles (rad)
    double cmdYaw_{0.0}, cmdPitch_{0.0};               // last command (rad)

    // ROS plumbing
    std::unique_ptr<tf2_ros::Buffer> tfBuffer_;
    std::shared_ptr<tf2_ros::TransformListener> tfListener_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr targetSub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointSub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr descSub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmdPub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);                          // start ROS
    rclcpp::spin(std::make_shared<AimNode>());         // run callbacks until Ctrl+C
    rclcpp::shutdown();
    return 0;
}
