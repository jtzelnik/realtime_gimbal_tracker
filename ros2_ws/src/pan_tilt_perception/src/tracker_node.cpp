// tracker_node.cpp
// Multi-object tracker: one constant-velocity Kalman filter per object, plus a target lock.
// In:  /perception/detections_3d  (vision_msgs/Detection3DArray, base_link)
// Tracks classes "65,67" (remote, cell phone) as one object type by default;
// change with -p track_class:=<id>[,<id>...]  ("" = every class, each kept separate).
// Out: /tracker/tracks            (vision_msgs/Detection3DArray, confirmed tracks, id = track ID)
//      /tracker/markers           (visualization_msgs/MarkerArray, green spheres + ID labels,
//                                  the locked target drawn as a bigger red sphere)
//      /tracker/target            (geometry_msgs/PointStamped, position of the locked target)

#include <rclcpp/rclcpp.hpp>                           // Node, subscriptions, publishers, logging
#include <vision_msgs/msg/detection3_d_array.hpp>      // input and output message
#include <visualization_msgs/msg/marker_array.hpp>     // RViz markers
#include <geometry_msgs/msg/point_stamped.hpp>         // the target position message
#include <Eigen/Dense>                                 // matrices, vectors, inverse()

#include <algorithm>                                   // std::sort
#include <memory>                                      // std::make_shared
#include <string>                                      // std::string, std::to_string
#include <tuple>                                       // std::tuple
#include <vector>                                      // std::vector, std::erase_if

using Vec3  = Eigen::Vector3d;                         // 3x1: a position
using Mat3  = Eigen::Matrix3d;                         // 3x3: a position covariance
using Vec6  = Eigen::Matrix<double, 6, 1>;             // 6x1: state [x y z vx vy vz]
using Mat6  = Eigen::Matrix<double, 6, 6>;             // 6x6: state covariance
using Mat63 = Eigen::Matrix<double, 6, 3>;             // 6x3: Kalman gain

// ---------------------------------------------------------------------------------------
// Constant-velocity Kalman filter (unchanged from the single-target version).
// ---------------------------------------------------------------------------------------
struct KalmanCV {
    Vec6 x = Vec6::Zero();                             // state estimate
    Mat6 P = Mat6::Identity();                         // state covariance (uncertainty)

    // Start from a first measurement z: position = z, velocity = 0 (but very uncertain).
    void init(const Vec3& z, double sigmaMeas, double sigmaVel0) {
        x.setZero();                                                  // velocity part = 0
        x.head<3>() = z;                                              // position part = z
        P.setZero();                                                  // no cross-correlation yet
        P.topLeftCorner<3, 3>() = sigmaMeas * sigmaMeas * Mat3::Identity();     // position variance
        P.bottomRightCorner<3, 3>() = sigmaVel0 * sigmaVel0 * Mat3::Identity(); // velocity variance
    }

    // Move the estimate dt seconds forward. sigmaAccel = how hard the target may accelerate.
    void predict(double dt, double sigmaAccel) {
        Mat6 F = Mat6::Identity();                                    // F = [I  dt*I; 0  I]
        F.topRightCorner<3, 3>() = dt * Mat3::Identity();             // p_new = p + v*dt

        const double q = sigmaAccel * sigmaAccel;                     // acceleration variance
        Mat6 Q = Mat6::Zero();                                        // process noise
        Q.topLeftCorner<3, 3>()     = q * dt * dt * dt * dt / 4.0 * Mat3::Identity();
        Q.topRightCorner<3, 3>()    = q * dt * dt * dt / 2.0 * Mat3::Identity();
        Q.bottomLeftCorner<3, 3>()  = q * dt * dt * dt / 2.0 * Mat3::Identity();
        Q.bottomRightCorner<3, 3>() = q * dt * dt * Mat3::Identity();

        x = F * x;                                                    // move the state
        P = F * P * F.transpose() + Q;                                // grow the uncertainty
    }

    // Correct the estimate with a measured position z.
    void update(const Vec3& z, double sigmaMeas) {
        const Mat3 R = sigmaMeas * sigmaMeas * Mat3::Identity();      // measurement noise
        const Vec3 y = z - x.head<3>();                               // innovation: measured - predicted
        const Mat3 S = P.topLeftCorner<3, 3>() + R;                   // innovation covariance H P H^T + R
        const Mat63 K = P.leftCols<3>() * S.inverse();                // gain K = P H^T S^-1
        x += K * y;                                                   // pull estimate toward z
        P -= K * P.topRows<3>();                                      // P = (I - K H) P
        P = 0.5 * (P + P.transpose());                                // keep P exactly symmetric
    }

    // Squared Mahalanobis distance: how far z is from the prediction, in units of uncertainty.
    double mahalanobis2(const Vec3& z, double sigmaMeas) const {
        const Mat3 R = sigmaMeas * sigmaMeas * Mat3::Identity();      // measurement noise
        const Vec3 y = z - x.head<3>();                               // innovation
        const Mat3 S = P.topLeftCorner<3, 3>() + R;                   // its covariance
        return y.dot(S.inverse() * y);                                // y^T S^-1 y
    }
};

// ---------------------------------------------------------------------------------------
// One tracked object: its filter plus the bookkeeping that decides its life cycle.
// ---------------------------------------------------------------------------------------
struct Track {
    int id{};                  // unique number, never reused
    std::string classId;       // YOLO class as a string, "0" = person
    KalmanCV kf;               // this object's filter
    double lastTime{};         // time the filter state refers to (s)
    double lastHit{};          // time of the last matched detection (s)
    int hits{};                // how many detections it has absorbed
    double score{};            // YOLO confidence of the last matched detection
};

// One detection, reduced to what the tracker needs.
struct Measurement {
    Vec3 z;                    // position in base_link (m)
    std::string classId;       // YOLO class
    double score;              // YOLO confidence
};

// ---------------------------------------------------------------------------------------
// ROS node
// ---------------------------------------------------------------------------------------
class TrackerNode : public rclcpp::Node {
public:
    TrackerNode() : Node("tracker_node") {
        trackClass_      = declare_parameter<std::string>("track_class", "0"); // fine-tuned remote class
        sigmaMeas_       = declare_parameter<double>("sigma_meas", 0.05);        // m
        sigmaAccel_      = declare_parameter<double>("sigma_accel", 2.0);        // m/s^2
        sigmaVel0_       = declare_parameter<double>("sigma_vel0", 1.0);         // m/s
        gate_            = declare_parameter<double>("gate", 11.34);             // chi-square 3 dof, 99%
        minHits_         = declare_parameter<int>("min_hits", 3);                // hits to confirm
        maxAgeConfirmed_ = declare_parameter<double>("max_age_confirmed", 1.0);  // s without a hit
        maxAgeTentative_ = declare_parameter<double>("max_age_tentative", 0.3);  // s without a hit

        sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
            "/perception/detections_3d", rclcpp::SensorDataQoS(),
            [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr msg) { onDetections(*msg); });

        tracksPub_  = create_publisher<vision_msgs::msg::Detection3DArray>("/tracker/tracks", 10);
        markersPub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/tracker/markers", 1);
        targetPub_  = create_publisher<geometry_msgs::msg::PointStamped>("/tracker/target", 10);
    }

private:
    bool isConfirmed(const Track& tr) const { return tr.hits >= minHits_; }

    // The track with this ID, or nullptr if no such track exists (any more).
    const Track* findTrack(int id) const {
        for (const auto& tr : tracks_)
            if (tr.id == id) return &tr;
        return nullptr;
    }

    void onDetections(const vision_msgs::msg::Detection3DArray& msg) {
        const double t = rclcpp::Time(msg.header.stamp).seconds();   // image time, seconds

        // 1. Collect the detections of the class(es) we track.
        std::vector<Measurement> meas;
        for (const auto& d : msg.detections) {
            if (d.results.empty()) continue;                          // no class info
            const auto& h = d.results.front().hypothesis;             // class_id + score
            if (!trackClass_.empty() &&
                ("," + trackClass_ + ",").find("," + h.class_id + ",") == std::string::npos)
                continue;                                             // class not in the list
            const std::string cls = trackClass_.empty() ? h.class_id : trackClass_;  // listed classes share tracks
            const auto& p = d.bbox.center.position;
            meas.push_back({Vec3(p.x, p.y, p.z), cls, h.score});
        }

        // 2. Predict every track forward to this image's time.
        for (auto& tr : tracks_) {
            if (t > tr.lastTime) {
                tr.kf.predict(t - tr.lastTime, sigmaAccel_);
                tr.lastTime = t;
            }
        }

        // 3. List every (track, detection) pair that passes the gate, with its distance.
        //    Confirmed tracks get priority 0 and tentative ones 1, so a fresh duplicate
        //    track can never steal detections from an established one.
        std::vector<std::tuple<int, double, std::size_t, std::size_t>> pairs;  // (priority, d2, i, j)
        for (std::size_t i = 0; i < tracks_.size(); ++i) {
            for (std::size_t j = 0; j < meas.size(); ++j) {
                if (tracks_[i].classId != meas[j].classId) continue;  // a chair can't update a person
                const double d2 = tracks_[i].kf.mahalanobis2(meas[j].z, sigmaMeas_);
                if (d2 < gate_) pairs.emplace_back(isConfirmed(tracks_[i]) ? 0 : 1, d2, i, j);
            }
        }

        // 4. Greedy matching: confirmed before tentative, then closest first;
        //    each track and each detection used at most once.
        std::sort(pairs.begin(), pairs.end());                        // sorts by priority, then d2
        std::vector<bool> trackUsed(tracks_.size(), false);
        std::vector<bool> measUsed(meas.size(), false);
        for (const auto& [priority, d2, i, j] : pairs) {
            if (trackUsed[i] || measUsed[j]) continue;                // already taken
            Track& tr = tracks_[i];
            tr.kf.update(meas[j].z, sigmaMeas_);
            tr.lastHit = t;
            tr.score = meas[j].score;
            tr.hits++;
            if (tr.hits == minHits_)
                RCLCPP_INFO(get_logger(), "Track %d confirmed", tr.id);
            trackUsed[i] = true;
            measUsed[j] = true;
        }

        // 5. Every detection nobody claimed starts a new, tentative track.
        for (std::size_t j = 0; j < meas.size(); ++j) {
            if (measUsed[j]) continue;
            Track tr;
            tr.id = nextId_++;
            tr.classId = meas[j].classId;
            tr.kf.init(meas[j].z, sigmaMeas_, sigmaVel0_);
            tr.lastTime = t;
            tr.lastHit = t;
            tr.hits = 1;
            tr.score = meas[j].score;
            tracks_.push_back(tr);
        }

        // 6. Delete tracks that have gone too long without a hit.
        //    Tentative tracks get a short leash, so one-frame false detections vanish quickly.
        std::erase_if(tracks_, [&](const Track& tr) {
            const double maxAge = isConfirmed(tr) ? maxAgeConfirmed_ : maxAgeTentative_;
            const bool stale = t - tr.lastHit > maxAge;
            if (stale && isConfirmed(tr))
                RCLCPP_INFO(get_logger(), "Track %d deleted", tr.id);
            return stale;
        });

        // 7. Target lock. Keep the current target for as long as its track exists;
        //    other tracks, however close or confident, cannot take the lock away.
        //    Only when the target's track has been deleted (step 6) do we choose again:
        //    the confirmed track with the most hits, i.e. the longest-established object.
        if (targetId_ != -1 && findTrack(targetId_) == nullptr) {
            RCLCPP_INFO(get_logger(), "Target #%d lost", targetId_);
            targetId_ = -1;                                           // -1 = no target
        }
        
        if (targetId_ == -1) {
            const Track* best = nullptr;
            for (const auto& tr : tracks_)
                if (isConfirmed(tr) && (best == nullptr || tr.hits > best->hits))
                    best = &tr;
            if (best != nullptr) {
                targetId_ = best->id;
                RCLCPP_INFO(get_logger(), "Locked on track #%d", targetId_);
            }
        }

        // 8. Publish the confirmed tracks and the target.
        publish(msg.header);
    }

    void publish(const std_msgs::msg::Header& header) {
        vision_msgs::msg::Detection3DArray out;
        out.header = header;                                          // base_link, image time

        visualization_msgs::msg::MarkerArray markers;
        visualization_msgs::msg::Marker clear;                        // wipe last frame's markers
        clear.header = header;
        clear.action = visualization_msgs::msg::Marker::DELETEALL;
        markers.markers.push_back(clear);

        for (const auto& tr : tracks_) {
            if (!isConfirmed(tr)) continue;                           // tentative: not shown yet
            const bool isTarget = (tr.id == targetId_);               // is this the locked one?

            vision_msgs::msg::Detection3D d;
            d.header = header;
            d.id = std::to_string(tr.id);                             // the track ID
            d.bbox.center.position.x = tr.kf.x(0);
            d.bbox.center.position.y = tr.kf.x(1);
            d.bbox.center.position.z = tr.kf.x(2);
            d.bbox.center.orientation.w = 1.0;
            vision_msgs::msg::ObjectHypothesisWithPose h;
            h.hypothesis.class_id = tr.classId;
            h.hypothesis.score = tr.score;
            h.pose.pose = d.bbox.center;
            d.results.push_back(h);
            out.detections.push_back(d);

            visualization_msgs::msg::Marker sphere;
            sphere.header = header;
            sphere.ns = "tracks";
            sphere.id = tr.id;                                        // one marker per track
            sphere.type = visualization_msgs::msg::Marker::SPHERE;
            sphere.action = visualization_msgs::msg::Marker::ADD;
            sphere.pose = d.bbox.center;
            const double size = isTarget ? 0.20 : 0.15;               // target drawn a bit bigger
            sphere.scale.x = sphere.scale.y = sphere.scale.z = size;
            if (isTarget) sphere.color.r = 1.0f;                      // target: red
            else          sphere.color.g = 1.0f;                      // others: green
            sphere.color.a = 0.6f;                                    // see-through
            sphere.lifetime = rclcpp::Duration::from_seconds(0.5);
            markers.markers.push_back(sphere);

            visualization_msgs::msg::Marker label = sphere;           // same header, pose, lifetime
            label.ns = "track_ids";
            label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            label.pose.position.z += 0.2;                             // float 20 cm above the sphere
            label.scale.x = label.scale.y = 0.0;                      // unused for text
            label.scale.z = 0.12;                                     // text height (m)
            label.color.r = label.color.g = label.color.b = 1.0f;     // white
            label.color.a = 1.0f;
            label.text = "#" + std::to_string(tr.id) + (isTarget ? " TARGET" : "");
            markers.markers.push_back(label);
        }

        tracksPub_->publish(out);
        markersPub_->publish(markers);

        // The target's position, only while we have one. findTrack(-1) is always nullptr.
        if (const Track* target = findTrack(targetId_)) {
            geometry_msgs::msg::PointStamped p;
            p.header = header;                                        // base_link, image time
            p.point.x = target->kf.x(0);                              // filtered position (m)
            p.point.y = target->kf.x(1);
            p.point.z = target->kf.x(2);
            targetPub_->publish(p);
        }

        const std::string targetText =
            targetId_ == -1 ? "none" : "#" + std::to_string(targetId_);
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "%zu tracks (%zu confirmed), target %s",
            tracks_.size(), out.detections.size(), targetText.c_str());
    }

    std::vector< Track > tracks_;
    int nextId_{1};
    int targetId_{-1};                                 // ID of the locked track, -1 = none

    std::string trackClass_;
    double sigmaMeas_, sigmaAccel_, sigmaVel0_, gate_, maxAgeConfirmed_, maxAgeTentative_;
    int minHits_;

    rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_;
    rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr tracksPub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markersPub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr targetPub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);                          // start ROS
    rclcpp::spin(std::make_shared<TrackerNode>());     // run callbacks until Ctrl+C
    rclcpp::shutdown();
    return 0;
}
