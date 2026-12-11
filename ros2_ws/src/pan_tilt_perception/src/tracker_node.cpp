// tracker_node.cpp
// Multi-object tracker: one constant-velocity Kalman filter per object, plus a target lock.
// In:  /perception/detections_3d  (vision_msgs/Detection3DArray, base_link)
// Tracks class "0" (the fine-tuned remote) by default;
// change with -p track_class:=<id>[,<id>...]  (listed classes share tracks; "" = every class, each kept separate).
// Out: /tracker/tracks            (vision_msgs/Detection3DArray, confirmed tracks, id = track ID)
//      /tracker/markers           (visualization_msgs/MarkerArray, green spheres + ID labels,
//                                  the locked target drawn as a bigger red sphere)
//      /tracker/target            (geometry_msgs/PointStamped, position of the locked target)
//
// On every detection message:
//   1. keep the detections of the tracked class(es)
//   2. predict every track forward to the image's capture time
//   3. gate: list every (track, detection) pair whose squared Mahalanobis distance d2 is under the gate
//   4. greedy match: confirmed tracks first, then smallest d2; matched tracks are updated with their detection
//   5. every unmatched detection starts a tentative track
//   6. tracks without a hit for too long are deleted
//   7. target lock: keep the locked track while it exists, otherwise lock the most established confirmed track
//   8. publish the confirmed tracks, their markers and the target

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

// short names for the fixed-size Eigen types (fixed size = stored inside the object, no heap allocation)
using Vec3  = Eigen::Vector3d;                         // 3x1: a position
using Mat3  = Eigen::Matrix3d;                         // 3x3: a position covariance
using Vec6  = Eigen::Matrix<double, 6, 1>;             // 6x1: state [x y z vx vy vz]
using Mat6  = Eigen::Matrix<double, 6, 6>;             // 6x6: state covariance
using Mat63 = Eigen::Matrix<double, 6, 3>;             // 6x3: Kalman gain

// ---------------------------------------------------------------------------------------
// Constant-velocity Kalman filter for one object.
// State x = [x y z vx vy vz] in base_link (m, m/s); P = how uncertain each part of x is.
// Only the position is measured, so H = [I 0]; it is never built, the code takes the position block instead.
// ---------------------------------------------------------------------------------------
struct KalmanCV {
    // state estimate: position and velocity
    Vec6 x = Vec6::Zero();
    // state covariance: the uncertainty of x
    Mat6 P = Mat6::Identity();

    // start from a first measurement z: position = z, velocity = 0 (but very uncertain)
    void init(const Vec3& z, double sigmaMeas, double sigmaVel0) {
        // velocity part = 0
        x.setZero();
        // position part = z
        x.head<3>() = z;
        // no correlation between position and velocity yet
        P.setZero();
        // position variance: as uncertain as one measurement
        P.topLeftCorner<3, 3>() = sigmaMeas * sigmaMeas * Mat3::Identity();
        // velocity variance: unknown, so wide (sigmaVel0 m/s)
        P.bottomRightCorner<3, 3>() = sigmaVel0 * sigmaVel0 * Mat3::Identity();
    }

    // move the estimate dt seconds forward; sigmaAccel = how hard the target may accelerate (m/s^2)
    void predict(double dt, double sigmaAccel) {
        // motion model F = [I  dt*I; 0  I]: p_new = p + v*dt, v_new = v
        Mat6 F = Mat6::Identity();
        F.topRightCorner<3, 3>() = dt * Mat3::Identity();

        // process noise Q: a random acceleration a (variance q) during dt
        // moves the position by a*dt^2/2 and the velocity by a*dt
        const double q = sigmaAccel * sigmaAccel;
        Mat6 Q = Mat6::Zero();
        // position-position: q * (dt^2/2)^2
        Q.topLeftCorner<3, 3>()     = q * dt * dt * dt * dt / 4.0 * Mat3::Identity();
        // position-velocity: q * (dt^2/2) * dt; the same push moves both, so their errors are correlated
        Q.topRightCorner<3, 3>()    = q * dt * dt * dt / 2.0 * Mat3::Identity();
        Q.bottomLeftCorner<3, 3>()  = q * dt * dt * dt / 2.0 * Mat3::Identity();
        // velocity-velocity: q * dt^2
        Q.bottomRightCorner<3, 3>() = q * dt * dt * Mat3::Identity();

        // move the state
        x = F * x;
        // grow the uncertainty: the old uncertainty carried through the motion, plus the new process noise
        P = F * P * F.transpose() + Q;
    }

    // correct the estimate with a measured position z
    void update(const Vec3& z, double sigmaMeas) {
        // measurement noise: sigmaMeas in every direction
        const Mat3 R = sigmaMeas * sigmaMeas * Mat3::Identity();
        // innovation: measured - predicted position
        const Vec3 y = z - x.head<3>();
        // innovation covariance S = H P H^T + R (H P H^T is just the position block of P)
        const Mat3 S = P.topLeftCorner<3, 3>() + R;
        // Kalman gain K = P H^T S^-1: how much to trust z over the prediction, for each state element
        const Mat63 K = P.leftCols<3>() * S.inverse();
        // pull the estimate toward z; the velocity is corrected too, through the correlations in P
        x += K * y;
        // shrink the uncertainty: P = (I - K H) P
        P -= K * P.topRows<3>();
        // keep P exactly symmetric (rounding errors would otherwise build up)
        P = 0.5 * (P + P.transpose());
    }

    // squared Mahalanobis distance: how far z is from the prediction, in units of uncertainty
    double mahalanobis2(const Vec3& z, double sigmaMeas) const {
        // same R, y and S as in update()
        const Mat3 R = sigmaMeas * sigmaMeas * Mat3::Identity();
        const Vec3 y = z - x.head<3>();
        const Mat3 S = P.topLeftCorner<3, 3>() + R;
        // y^T S^-1 y; for a genuine detection it follows chi-square with 3 dof (under 11.34 in 99% of cases)
        return y.dot(S.inverse() * y);
    }
};

// ---------------------------------------------------------------------------------------
// One tracked object: its filter plus the bookkeeping that decides its life cycle.
// ---------------------------------------------------------------------------------------
struct Track {
    // unique number, never reused
    int id{};
    // class key: the track_class string when listed classes share tracks, otherwise the YOLO class id
    std::string classId;
    // this object's filter
    KalmanCV kf;
    // time the filter state refers to (s)
    double lastTime{};
    // time of the last matched detection (s)
    double lastHit{};
    // how many detections it has absorbed
    int hits{};
    // YOLO confidence of the last matched detection
    double score{};
};

// one detection, reduced to what the tracker needs
struct Measurement {
    // position in base_link (m)
    Vec3 z;
    // class key, same meaning as Track::classId
    std::string classId;
    // YOLO confidence
    double score;
};

// ---------------------------------------------------------------------------------------
// ROS node
// ---------------------------------------------------------------------------------------
class TrackerNode : public rclcpp::Node {
public:
    // constructor: runs once at startup, names the node "tracker_node" and wires up its input and outputs
    TrackerNode() : Node("tracker_node") {

        // define default parameter values (overwritten from launch or CLI with -p name:=value)
        // class id(s) to track, comma-separated; "0" = the fine-tuned remote; "" = every class
        trackClass_ = declare_parameter<std::string>("track_class", "0");
        // measurement noise: how far (m) a detection may be off in any direction (1 sigma)
        sigmaMeas_ = declare_parameter<double>("sigma_meas", 0.05);
        // process noise: how hard (m/s^2) the target may accelerate; higher follows turns faster but passes more jitter
        sigmaAccel_ = declare_parameter<double>("sigma_accel", 2.0);
        // velocity uncertainty (m/s) of a brand-new track
        sigmaVel0_ = declare_parameter<double>("sigma_vel0", 1.0);
        // gate on d2: chi-square with 3 dof, 99% of genuine detections pass
        gate_ = declare_parameter<double>("gate", 11.34);
        // matched detections needed before a track is confirmed (shown and published)
        minHits_ = declare_parameter<int>("min_hits", 3);
        // seconds without a hit before a confirmed / tentative track is deleted
        maxAgeConfirmed_ = declare_parameter<double>("max_age_confirmed", 1.0);
        maxAgeTentative_ = declare_parameter<double>("max_age_tentative", 0.3);

        // detections from perception_node; SensorDataQoS (best effort) to match its publisher
        // the lambda runs on every message; [this] lets it call the node's member functions
        sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
            "/perception/detections_3d", rclcpp::SensorDataQoS(),
            [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr msg) { onDetections(*msg); });

        // confirmed tracks with filtered positions, for any node that wants all of them
        tracksPub_ = create_publisher<vision_msgs::msg::Detection3DArray>("/tracker/tracks", 10);
        // spheres and ID labels for rviz
        markersPub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/tracker/markers", 1);
        // the locked target's position, for aim_node
        targetPub_ = create_publisher<geometry_msgs::msg::PointStamped>("/tracker/target", 10);
    }

private:
    // a track counts as real once it has absorbed minHits_ detections
    bool isConfirmed(const Track& tr) const { return tr.hits >= minHits_; }

    // the track with this ID, or nullptr if no such track exists (any more)
    const Track* findTrack(int id) const {
        for (const auto& tr : tracks_) {
            if (tr.id == id) return &tr;
        }
        return nullptr;
    }

    // runs on every /perception/detections_3d message (once per camera frame)
    void onDetections(const vision_msgs::msg::Detection3DArray& msg) {
        // image capture time in seconds; every time comparison below uses it
        const double t = rclcpp::Time(msg.header.stamp).seconds();

        // 1. collect the detections of the class(es) we track
        std::vector<Measurement> meas;
        for (const auto& d : msg.detections) {
            // no class info: skip
            if (d.results.empty()) continue;
            // class_id + score of the first (and only) hypothesis
            const auto& h = d.results.front().hypothesis;
            // class not in the comma-separated list: skip
            // wrapping both sides in commas makes "1" match ",1," but not ",10,"
            if (!trackClass_.empty() && ("," + trackClass_ + ",").find("," + h.class_id + ",") == std::string::npos) continue;
            // listed classes share one class key, so a flicker between listed classes can't split one object into two tracks
            const std::string cls = trackClass_.empty() ? h.class_id : trackClass_;
            // position in base_link (perception sets the bbox center and the hypothesis pose to the same point)
            const auto& p = d.bbox.center.position;
            meas.push_back({Vec3(p.x, p.y, p.z), cls, h.score});
        }

        // 2. predict every track forward to this image's time
        for (auto& tr : tracks_) {
            // only forward in time: an older, out-of-order message is not predicted backwards
            if (t > tr.lastTime) {
                tr.kf.predict(t - tr.lastTime, sigmaAccel_);
                tr.lastTime = t;
            }
        }

        // 3. list every (track, detection) pair that passes the gate, with its distance
        //    confirmed tracks get priority 0 and tentative ones 1, so a fresh duplicate
        //    track can never steal detections from an established one
        // each entry is (priority, d2, track index i, detection index j)
        std::vector<std::tuple<int, double, std::size_t, std::size_t>> pairs;
        for (std::size_t i = 0; i < tracks_.size(); ++i) {
            for (std::size_t j = 0; j < meas.size(); ++j) {
                // different class key: can't be the same object
                if (tracks_[i].classId != meas[j].classId) continue;
                // distance of detection j from track i's prediction
                const double d2 = tracks_[i].kf.mahalanobis2(meas[j].z, sigmaMeas_);
                // inside the gate: a candidate pair (emplace_back builds the tuple in place)
                if (d2 < gate_) pairs.emplace_back(isConfirmed(tracks_[i]) ? 0 : 1, d2, i, j);
            }
        }

        // 4. greedy matching: confirmed before tentative, then closest first;
        //    each track and each detection used at most once
        // tuples sort by their first element, then their second: priority, then d2
        std::sort(pairs.begin(), pairs.end());
        // which tracks / detections are already taken in this frame
        std::vector<bool> trackUsed(tracks_.size(), false);
        std::vector<bool> measUsed(meas.size(), false);
        // structured binding: unpack each tuple into four named variables
        for (const auto& [priority, d2, i, j] : pairs) {
            // either side already matched to something closer: skip
            if (trackUsed[i] || measUsed[j]) continue;
            Track& tr = tracks_[i];
            // correct the filter with the detection
            tr.kf.update(meas[j].z, sigmaMeas_);
            // bookkeeping for the life cycle and the output
            tr.lastHit = t;
            tr.score = meas[j].score;
            tr.hits++;
            // log the moment a track becomes confirmed
            if (tr.hits == minHits_) RCLCPP_INFO(get_logger(), "Track %d confirmed", tr.id);
            trackUsed[i] = true;
            measUsed[j] = true;
        }

        // 5. every detection nobody claimed starts a new, tentative track
        for (std::size_t j = 0; j < meas.size(); ++j) {
            // already used to update a track: skip
            if (measUsed[j]) continue;
            Track tr;
            // post-increment: take the current value of nextId_, then add 1 for the next track
            tr.id = nextId_++;
            tr.classId = meas[j].classId;
            // filter starts at the detection, velocity unknown
            tr.kf.init(meas[j].z, sigmaMeas_, sigmaVel0_);
            // the filter state and the last hit both refer to this image
            tr.lastTime = t;
            tr.lastHit = t;
            // this detection is its first hit
            tr.hits = 1;
            tr.score = meas[j].score;
            tracks_.push_back(tr);
        }

        // 6. delete tracks that have gone too long without a hit
        //    tentative tracks get a short leash, so one-frame false detections vanish quickly
        // std::erase_if removes every track for which the lambda returns true, in one pass
        // [&] captures t and this by reference
        std::erase_if(tracks_, [&](const Track& tr) {
            // allowed time without a hit depends on whether the track is confirmed
            const double maxAge = isConfirmed(tr) ? maxAgeConfirmed_ : maxAgeTentative_;
            const bool stale = t - tr.lastHit > maxAge;
            // only the deletion of a confirmed track is worth a log line
            if (stale && isConfirmed(tr)) RCLCPP_INFO(get_logger(), "Track %d deleted", tr.id);
            return stale;
        });

        // 7. target lock. Keep the current target for as long as its track exists;
        //    other tracks, however close or confident, cannot take the lock away.
        //    Only when the target's track has been deleted (step 6) do we choose again:
        //    the confirmed track with the most hits, i.e. the longest-established object.
        // the locked track was deleted in step 6: release the lock (-1 = no target)
        if (targetId_ != -1 && findTrack(targetId_) == nullptr) {
            RCLCPP_INFO(get_logger(), "Target #%d lost", targetId_);
            targetId_ = -1;
        }

        // no target: lock the confirmed track with the most hits
        if (targetId_ == -1) {
            const Track* best = nullptr;
            for (const auto& tr : tracks_) {
                if (isConfirmed(tr) && (best == nullptr || tr.hits > best->hits)) best = &tr;
            }
            // nothing confirmed yet: stay without a target until next frame
            if (best != nullptr) {
                targetId_ = best->id;
                RCLCPP_INFO(get_logger(), "Locked on track #%d", targetId_);
            }
        }

        // 8. publish the confirmed tracks and the target
        publish(msg.header);
    }

    // build and send /tracker/tracks, /tracker/markers and /tracker/target
    void publish(const std_msgs::msg::Header& header) {
        // all confirmed tracks; header = base_link, image capture time
        vision_msgs::msg::Detection3DArray out;
        out.header = header;

        // rviz markers; the first one wipes last frame's markers, so deleted tracks disappear
        visualization_msgs::msg::MarkerArray markers;
        visualization_msgs::msg::Marker clear;
        clear.header = header;
        clear.action = visualization_msgs::msg::Marker::DELETEALL;
        markers.markers.push_back(clear);

        for (const auto& tr : tracks_) {
            // tentative: not shown or published yet
            if (!isConfirmed(tr)) continue;
            // is this the locked one?
            const bool isTarget = (tr.id == targetId_);

            // Detection3D for /tracker/tracks: filtered position, id = the track ID
            vision_msgs::msg::Detection3D d;
            d.header = header;
            d.id = std::to_string(tr.id);
            // filtered position: the first three elements of the state
            d.bbox.center.position.x = tr.kf.x(0);
            d.bbox.center.position.y = tr.kf.x(1);
            d.bbox.center.position.z = tr.kf.x(2);
            // identity rotation, so the pose is a valid quaternion (orientation is not tracked)
            d.bbox.center.orientation.w = 1.0;
            // one hypothesis: class key and last score, at the same filtered pose
            vision_msgs::msg::ObjectHypothesisWithPose h;
            h.hypothesis.class_id = tr.classId;
            h.hypothesis.score = tr.score;
            h.pose.pose = d.bbox.center;
            d.results.push_back(h);
            out.detections.push_back(d);

            // sphere marker, one per track: rviz replaces the marker with the same ns + id every frame
            visualization_msgs::msg::Marker sphere;
            sphere.header = header;
            sphere.ns = "tracks";
            sphere.id = tr.id;
            sphere.type = visualization_msgs::msg::Marker::SPHERE;
            sphere.action = visualization_msgs::msg::Marker::ADD;
            sphere.pose = d.bbox.center;
            // target drawn a bit bigger (diameter, m)
            const double size = isTarget ? 0.20 : 0.15;
            sphere.scale.x = sphere.scale.y = sphere.scale.z = size;
            // target red, others green
            if (isTarget) sphere.color.r = 1.0f;
            else sphere.color.g = 1.0f;
            // see-through
            sphere.color.a = 0.6f;
            // disappears after 0.5 s unless refreshed
            sphere.lifetime = rclcpp::Duration::from_seconds(0.5);
            markers.markers.push_back(sphere);

            // text label: copy the sphere (same header, pose, lifetime) and change what differs
            visualization_msgs::msg::Marker label = sphere;
            label.ns = "track_ids";
            label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            // float 20 cm above the sphere
            label.pose.position.z += 0.2;
            // for text only scale.z is used: the text height (m)
            label.scale.x = label.scale.y = 0.0;
            label.scale.z = 0.12;
            // white, opaque
            label.color.r = label.color.g = label.color.b = 1.0f;
            label.color.a = 1.0f;
            // "#3", or "#3 TARGET" for the locked track
            label.text = "#" + std::to_string(tr.id) + (isTarget ? " TARGET" : "");
            markers.markers.push_back(label);
        }

        // publish confirmed tracks
        tracksPub_->publish(out); // /tracker/tracks
        // publish markers for rviz
        markersPub_->publish(markers); // /tracker/markers

        // the target's position, only while we have one; findTrack(-1) is always nullptr
        // declaring target inside the if tests it for nullptr and limits it to this block
        if (const Track* target = findTrack(targetId_)) {
            geometry_msgs::msg::PointStamped p;
            // base_link, image capture time
            p.header = header;
            // filtered position (m)
            p.point.x = target->kf.x(0);
            p.point.y = target->kf.x(1);
            p.point.z = target->kf.x(2);
            targetPub_->publish(p); // /tracker/target
        }

        // status once a second: how many tracks, how many confirmed, which one is locked
        const std::string targetText =
            targetId_ == -1 ? "none" : "#" + std::to_string(targetId_);
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "%zu tracks (%zu confirmed), target %s",
            tracks_.size(), out.detections.size(), targetText.c_str());
    }

    // every live track, tentative and confirmed, stored by value
    std::vector< Track > tracks_;
    // next track ID to hand out (IDs are never reused)
    int nextId_{1};
    // ID of the locked track, -1 = none
    int targetId_{-1};

    // parameters, set once in the constructor
    std::string trackClass_;
    double sigmaMeas_, sigmaAccel_, sigmaVel0_, gate_, maxAgeConfirmed_, maxAgeTentative_;
    int minHits_;

    // ROS plumbing
    rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr sub_;
    rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr tracksPub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markersPub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr targetPub_;
};

int main(int argc, char** argv) {
    // initialize ROS for the process
    rclcpp::init(argc, argv);
    // create the node on the heap and run its callbacks until Ctrl+C
    rclcpp::spin(std::make_shared<TrackerNode>());
    rclcpp::shutdown();
    return 0;
}
