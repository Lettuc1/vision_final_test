// =============================================================================
// Rotating target tracker (PDF item 9).
//
// Input : /ft/detection  (ft_detection/DetectionFrame)
// Output: /ft/target     (ft_tracker/Target)
//         /ft/target/marker
//
// The armour plate centre P is on a circle around the vehicle centre C:
//     P = C - R * n(theta),  C = P + R * n(theta)
// where n is the plate's inward normal from PnP (object +z).  This is how the
// vehicle centre is distinguished from the armour centre.
//
// State: [cx, cy, cz, vx, vy, vz] + theta + omega.
// theta is wrapped to (-pi, pi].  The visible plate after lead_time is chosen
// from the four faces theta + k*pi/2 by the largest n.C dot product.
// =============================================================================

#include <ros/ros.h>
#include <ft_detection/DetectionFrame.h>
#include <ft_tracker/Target.h>
#include <geometry_msgs/Point.h>
#include <visualization_msgs/Marker.h>
#include <std_msgs/Header.h>

#include <opencv2/core.hpp>
#include <opencv2/video/tracking.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace ft_target_node {

constexpr double kPi = 3.14159265358979323846;

double wrapAngle(double a) {
    while (a <= -kPi) a += 2.0 * kPi;
    while (a > kPi) a -= 2.0 * kPi;
    return a;
}

double clampd(double v, double lo, double hi) {
    return std::max(lo, std::min(hi, v));
}

struct Params {
    std::string detection_topic = "/ft/detection";
    std::string target_topic = "/ft/target";
    std::string marker_topic = "/ft/target/marker";
    int queue_size = 50;

    double armor_radius = 0.18;
    double car_gate_distance = 0.8;
    double max_innovation = 0.8;
    double max_lost_time = 0.7;

    double q_accel = 4.0;
    double r_center = 0.01;
    double initial_position_var = 0.1;
    double initial_velocity_var = 1.0;

    double q_phase = 0.5;
    double r_phase = 0.15;
    double initial_phase_var = 0.5;
    double initial_omega_var = 4.0;
    double max_omega = 12.0;

    double lead_time = 0.1;
    double visibility_dot_min = 0.0;
    double aim_visibility_weight = 1.0;
    double aim_rate_weight = 0.15;
    double aim_distance_weight = 0.05;
    double rotation_rate_threshold = 0.05;
    double min_dt = 0.001;
    double max_dt = 0.5;
};

struct Measurement {
    bool valid = false;
    cv::Vec3d armor_center{0, 0, 0};
    cv::Vec3d normal{0, 0, 1};
    double phase = 0.0;
    double confidence = 0.0;
};

class TargetNode {
public:
    TargetNode() : nh_(), pnh_("~") {
        loadParams();
        sub_ = nh_.subscribe(p_.detection_topic, p_.queue_size,
                             &TargetNode::detectionCallback, this);
        pub_ = nh_.advertise<ft_tracker::Target>(p_.target_topic, p_.queue_size);
        marker_pub_ = nh_.advertise<visualization_msgs::Marker>(p_.marker_topic, 10);
        ROS_INFO_STREAM("ft_target: listening " << p_.detection_topic
                        << " -> " << p_.target_topic
                        << ", R=" << p_.armor_radius
                        << " m, lead=" << p_.lead_time << " s");
    }

private:
    void loadParams() {
        pnh_.param<std::string>("detection_topic", p_.detection_topic, p_.detection_topic);
        pnh_.param<std::string>("target_topic", p_.target_topic, p_.target_topic);
        pnh_.param<std::string>("marker_topic", p_.marker_topic, p_.marker_topic);
        pnh_.param<int>("queue_size", p_.queue_size, p_.queue_size);
        pnh_.param<double>("armor_radius", p_.armor_radius, p_.armor_radius);
        pnh_.param<double>("car_gate_distance", p_.car_gate_distance, p_.car_gate_distance);
        pnh_.param<double>("max_innovation", p_.max_innovation, p_.max_innovation);
        pnh_.param<double>("max_lost_time", p_.max_lost_time, p_.max_lost_time);
        pnh_.param<double>("q_accel", p_.q_accel, p_.q_accel);
        pnh_.param<double>("r_center", p_.r_center, p_.r_center);
        pnh_.param<double>("initial_position_var", p_.initial_position_var, p_.initial_position_var);
        pnh_.param<double>("initial_velocity_var", p_.initial_velocity_var, p_.initial_velocity_var);
        pnh_.param<double>("q_phase", p_.q_phase, p_.q_phase);
        pnh_.param<double>("r_phase", p_.r_phase, p_.r_phase);
        pnh_.param<double>("initial_phase_var", p_.initial_phase_var, p_.initial_phase_var);
        pnh_.param<double>("initial_omega_var", p_.initial_omega_var, p_.initial_omega_var);
        pnh_.param<double>("max_omega", p_.max_omega, p_.max_omega);
        pnh_.param<double>("lead_time", p_.lead_time, p_.lead_time);
        pnh_.param<double>("visibility_dot_min", p_.visibility_dot_min, p_.visibility_dot_min);
        pnh_.param<double>("aim_visibility_weight", p_.aim_visibility_weight, p_.aim_visibility_weight);
        pnh_.param<double>("aim_rate_weight", p_.aim_rate_weight, p_.aim_rate_weight);
        pnh_.param<double>("aim_distance_weight", p_.aim_distance_weight, p_.aim_distance_weight);
        pnh_.param<double>("rotation_rate_threshold", p_.rotation_rate_threshold, p_.rotation_rate_threshold);

        if (p_.queue_size < 1) p_.queue_size = 1;
        if (p_.armor_radius < 0.02) p_.armor_radius = 0.02;
        if (p_.car_gate_distance <= 0.0) p_.car_gate_distance = 0.8;
        if (p_.max_innovation <= 0.0) p_.max_innovation = 0.8;
        if (p_.max_lost_time <= 0.0) p_.max_lost_time = 0.7;
        if (p_.lead_time < 0.0) p_.lead_time = 0.0;
        if (p_.max_omega <= 0.1) p_.max_omega = 12.0;
        if (p_.min_dt <= 0.0) p_.min_dt = 0.001;
        if (p_.max_dt <= p_.min_dt) p_.max_dt = 0.5;
    }

    bool detectionNormal(const ft_detection::Detection& d, cv::Vec3d& n) const {
        const auto& q = d.pose.orientation;
        const double qn = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
        if (!std::isfinite(qn) || qn < 1e-9) return false;
        const double x = q.x/qn, y = q.y/qn, z = q.z/qn, w = q.w/qn;
        // Rotation of (0,0,1): third column of R(q).
        n[0] = 2.0 * (x*z + w*y);
        n[1] = 2.0 * (y*z - w*x);
        n[2] = 1.0 - 2.0 * (x*x + y*y);
        const double nn = cv::norm(n);
        if (!std::isfinite(nn) || nn < 1e-9) return false;
        n /= nn;
        // PnP's object +z points into the plate/car.  Make the normal point
        // away from the camera so that C = P + R*n is behind the plate.
        const cv::Vec3d p(d.pose.position.x, d.pose.position.y, d.pose.position.z);
        if (n.dot(p) < 0.0) n = -n;
        if (!std::isfinite(n[0]) || !std::isfinite(n[1]) || !std::isfinite(n[2])) return false;
        return true;
    }

    Measurement measure(const ft_detection::Detection& d) const {
        Measurement m;
        cv::Vec3d n;
        if (!detectionNormal(d, n)) return m;
        const cv::Vec3d p(d.pose.position.x, d.pose.position.y, d.pose.position.z);
        m.armor_center = p;
        m.normal = n;
        m.phase = wrapAngle(std::atan2(n[0], n[2]));
        m.confidence = std::isfinite(d.confidence) ? static_cast<double>(d.confidence) : 0.0;
        m.valid = true;
        return m;
    }

    void initCenter(const cv::Vec3d& c) {
        center_.init(6, 3, 0);
        cv::setIdentity(center_.transitionMatrix);
        center_.measurementMatrix.setTo(cv::Scalar(0));
        for (int i = 0; i < 3; ++i) center_.measurementMatrix.at<float>(i, i) = 1.0f;
        center_.processNoiseCov.setTo(cv::Scalar(0));
        center_.measurementNoiseCov.setTo(cv::Scalar(0));
        for (int i = 0; i < 3; ++i) {
            center_.measurementNoiseCov.at<float>(i, i) = static_cast<float>(p_.r_center);
        }
        center_.statePost.setTo(cv::Scalar(0));
        for (int i = 0; i < 3; ++i) center_.statePost.at<float>(i, 0) = static_cast<float>(c[i]);
        center_.errorCovPost.setTo(cv::Scalar(0));
        for (int i = 0; i < 3; ++i) {
            center_.errorCovPost.at<float>(i, i) = static_cast<float>(p_.initial_position_var);
            center_.errorCovPost.at<float>(i + 3, i + 3) = static_cast<float>(p_.initial_velocity_var);
        }
        center_ready_ = true;
    }

    void predictCenter(double dt) {
        if (!center_ready_) return;
        dt = clampd(dt, p_.min_dt, p_.max_dt);
        center_.transitionMatrix.setTo(cv::Scalar(0));
        for (int i = 0; i < 6; ++i) center_.transitionMatrix.at<float>(i, i) = 1.0f;
        for (int i = 0; i < 3; ++i) center_.transitionMatrix.at<float>(i, i + 3) = static_cast<float>(dt);
        const double q = p_.q_accel * p_.q_accel;
        const double dt2 = dt*dt, dt3 = dt2*dt, dt4 = dt3*dt;
        center_.processNoiseCov.setTo(cv::Scalar(0));
        for (int i = 0; i < 3; ++i) {
            center_.processNoiseCov.at<float>(i, i) = static_cast<float>(0.25*dt4*q);
            center_.processNoiseCov.at<float>(i, i + 3) = static_cast<float>(0.5*dt3*q);
            center_.processNoiseCov.at<float>(i + 3, i) = static_cast<float>(0.5*dt3*q);
            center_.processNoiseCov.at<float>(i + 3, i + 3) = static_cast<float>(dt2*q);
        }
        center_.predict();
    }

    void correctCenter(const cv::Vec3d& c) {
        cv::Mat z(3, 1, CV_32F);
        z.at<float>(0,0) = static_cast<float>(c[0]);
        z.at<float>(1,0) = static_cast<float>(c[1]);
        z.at<float>(2,0) = static_cast<float>(c[2]);
        center_.correct(z);
    }

    void initPhase(double theta) {
        phase_ = wrapAngle(theta);
        omega_ = 0.0;
        phase_p00_ = p_.initial_phase_var;
        phase_p01_ = 0.0;
        phase_p11_ = p_.initial_omega_var;
    }

    void predictPhase(double dt) {
        if (!phase_ready_) return;
        dt = clampd(dt, p_.min_dt, p_.max_dt);
        phase_ = wrapAngle(phase_ + omega_ * dt);
        // [theta, omega] constant-velocity covariance.
        phase_p00_ += 2.0 * dt * phase_p01_ + dt * dt * phase_p11_ + p_.q_phase * dt;
        phase_p01_ += dt * phase_p11_;
        phase_p11_ += p_.q_phase * dt;
    }

    void correctPhase(double measured_phase) {
        if (!phase_ready_) { initPhase(measured_phase); phase_ready_ = true; return; }
        const double innovation = wrapAngle(measured_phase - phase_);
        const double s = phase_p00_ + p_.r_phase;
        const double k0 = phase_p00_ / std::max(1e-9, s);
        const double k1 = phase_p01_ / std::max(1e-9, s);
        phase_ = wrapAngle(phase_ + k0 * innovation);
        omega_ = clampd(omega_ + k1 * innovation, -p_.max_omega, p_.max_omega);
        const double p00 = (1.0 - k0) * phase_p00_;
        const double p01 = (1.0 - k0) * phase_p01_;
        const double p11 = phase_p11_ - k1 * phase_p01_;
        phase_p00_ = std::max(1.0e-6, p00);
        phase_p01_ = p01;
        phase_p11_ = std::max(1.0e-6, p11);
    }

    cv::Vec3d center() const {
        return cv::Vec3d(center_.statePost.at<float>(0,0),
                         center_.statePost.at<float>(1,0),
                         center_.statePost.at<float>(2,0));
    }
    cv::Vec3d centerPredicted() const {
        const cv::Mat& s = center_.statePre.empty() ? center_.statePost : center_.statePre;
        return cv::Vec3d(s.at<float>(0,0), s.at<float>(1,0), s.at<float>(2,0));
    }
    cv::Vec3d centerVelocity() const {
        return cv::Vec3d(center_.statePost.at<float>(3,0),
                         center_.statePost.at<float>(4,0),
                         center_.statePost.at<float>(5,0));
    }
    cv::Vec3d centerPredictedVelocity() const {
        const cv::Mat& s = center_.statePre.empty() ? center_.statePost : center_.statePre;
        return cv::Vec3d(s.at<float>(3,0), s.at<float>(4,0), s.at<float>(5,0));
    }

    cv::Vec3d normalAt(double phase) const {
        return cv::Vec3d(std::sin(phase), 0.0, std::cos(phase));
    }

    void startTrack(const Measurement& m, const ros::Time& stamp,
                    const std::string& frame) {
        cv::Vec3d c = m.armor_center + p_.armor_radius * m.normal;
        initCenter(c);
        initPhase(m.phase);
        phase_ready_ = true;
        active_ = true;
        track_id_ = next_id_++;
        last_seen_ = stamp;
        last_stamp_ = stamp;
        have_prev_pred_ = false;
        last_linear_error_ = 0.0;
        last_rotation_error_ = 0.0;
        ROS_INFO_STREAM("ft_target: acquired target " << track_id_
                        << " center=(" << c[0] << "," << c[1] << "," << c[2]
                        << ") phase=" << phase_);
        publish(stamp, frame, true);
    }

    void clearTarget(const std::string& frame, const ros::Time& stamp) {
        if (!active_) return;
        ROS_INFO_STREAM("ft_target: target " << track_id_ << " lost");
        active_ = false;
        center_ready_ = false;
        phase_ready_ = false;
        have_prev_pred_ = false;
        clearMarkers(frame, stamp);
        ft_tracker::Target out;
        out.header.stamp = stamp;
        out.header.frame_id = frame;
        out.id = track_id_;
        out.has_target = false;
        out.tracking = false;
        pub_.publish(out);
    }

    struct AimChoice {
        int face = 0;
        double score = 0.0;
        double visibility = 0.0;
        double visibility_rate = 0.0;
        int state = 0;  // 0 stable, 1 coming, 2 leaving
        cv::Vec3d normal{0, 0, 1};
    };

    // Aimer: score all four faces at T.  The normal n points away from the
    // camera, so n.C / |C| is +1 for a face aimed at us.  A positive rate
    // means the face is turning toward the camera (coming).
    AimChoice chooseAim(const cv::Vec3d& c, const cv::Vec3d& v,
                        double phase, double omega) const {
        AimChoice best;
        const cv::Vec3d c_pred = c + v * p_.lead_time;
        const double phase_pred = wrapAngle(phase + omega * p_.lead_time);
        const double c_norm = std::max(1e-6, cv::norm(c_pred));
        constexpr double eps = 0.01;
        const cv::Vec3d c2 = c_pred + v * eps;
        const double phase2 = wrapAngle(phase_pred + omega * eps);
        const double c2_norm = std::max(1e-6, cv::norm(c2));
        double best_score = -std::numeric_limits<double>::infinity();
        for (int k = 0; k < 4; ++k) {
            const cv::Vec3d n = normalAt(phase_pred + k * kPi * 0.5);
            const cv::Vec3d n2 = normalAt(phase2 + k * kPi * 0.5);
            const double vis = n.dot(c_pred) / c_norm;
            const double vis2 = n2.dot(c2) / c2_norm;
            const double rate = (vis2 - vis) / eps;
            const double dist = cv::norm(c_pred - p_.armor_radius * n);
            const double score = p_.aim_visibility_weight * vis
                               + p_.aim_rate_weight * rate
                               - p_.aim_distance_weight * dist;
            if (score > best_score) {
                best_score = score;
                best.face = k;
                best.score = score;
                best.visibility = vis;
                best.visibility_rate = rate;
                best.state = rate > p_.rotation_rate_threshold ? 1
                           : (rate < -p_.rotation_rate_threshold ? 2 : 0);
                best.normal = n;
            }
        }
        return best;
    }

    void publish(const ros::Time& stamp, const std::string& frame, bool observed) {
        if (!active_ || !center_ready_) return;
        // When the current frame has no observation, publish the KF
        // prediction (statePre), not the previous posterior.
        const cv::Vec3d c = observed ? center() : centerPredicted();
        const cv::Vec3d v = observed ? centerVelocity() : centerPredictedVelocity();
        const double phase = wrapAngle(phase_);
        const cv::Vec3d n_now = normalAt(phase);
        const cv::Vec3d armor_now = c - p_.armor_radius * n_now;

        const cv::Vec3d c_pred = c + v * p_.lead_time;
        const double phase_pred = wrapAngle(phase + omega_ * p_.lead_time);
        const AimChoice aim = chooseAim(c, v, phase, omega_);
        const cv::Vec3d armor_pred = c_pred - p_.armor_radius * aim.normal;
        const cv::Vec3d armor_linear = armor_now + v * p_.lead_time;

        if (have_prev_pred_ && observed) {
            const cv::Vec3d measured = armor_now;
            last_linear_error_ = cv::norm(prev_linear_pred_ - measured);
            last_rotation_error_ = cv::norm(prev_rotation_pred_ - measured);
        }

        ft_tracker::Target out;
        out.header.stamp = stamp;
        out.header.frame_id = frame;
        out.id = track_id_;
        out.has_target = true;
        out.tracking = observed;
        out.car_center.x = c[0]; out.car_center.y = c[1]; out.car_center.z = c[2];
        out.car_velocity.x = v[0]; out.car_velocity.y = v[1]; out.car_velocity.z = v[2];
        out.armor_center.x = armor_now[0]; out.armor_center.y = armor_now[1]; out.armor_center.z = armor_now[2];
        out.armor_velocity.x = v[0]; out.armor_velocity.y = v[1]; out.armor_velocity.z = v[2];
        out.position_predict.x = armor_pred[0]; out.position_predict.y = armor_pred[1]; out.position_predict.z = armor_pred[2];
        out.position_linear_predict.x = armor_linear[0]; out.position_linear_predict.y = armor_linear[1]; out.position_linear_predict.z = armor_linear[2];
        out.position_rotation_predict.x = armor_pred[0]; out.position_rotation_predict.y = armor_pred[1]; out.position_rotation_predict.z = armor_pred[2];
        out.phase = phase;
        out.phase_predict = phase_pred;
        out.omega = omega_;
        out.lead_time = p_.lead_time;
        out.armor_radius = p_.armor_radius;
        out.face_id = 0;
        out.predicted_face_id = aim.face;
        out.aim_face_id = aim.face;
        out.aim_score = aim.score;
        out.aim_visibility = aim.visibility;
        out.visibility_rate = aim.visibility_rate;
        out.rotation_state = aim.state;
        out.linear_error = last_linear_error_;
        out.rotation_error = last_rotation_error_;
        pub_.publish(out);

        publishMarkers(frame, stamp, c, armor_now, armor_pred);
        prev_linear_pred_ = armor_linear;
        prev_rotation_pred_ = armor_pred;
        have_prev_pred_ = true;
    }

    void publishMarkers(const std::string& frame, const ros::Time& stamp,
                        const cv::Vec3d& c, const cv::Vec3d& armor,
                        const cv::Vec3d& pred) {
        visualization_msgs::Marker m;
        m.header.stamp = stamp;
        m.header.frame_id = frame;
        m.ns = "ft_target";
        m.action = visualization_msgs::Marker::ADD;
        m.pose.orientation.w = 1.0;
        m.lifetime = ros::Duration(0.0);

        m.id = 10; m.type = visualization_msgs::Marker::SPHERE;
        m.pose.position.x=c[0];m.pose.position.y=c[1];m.pose.position.z=c[2];
        m.scale.x=m.scale.y=m.scale.z=0.12;
        m.color.r=0.2f;m.color.g=0.6f;m.color.b=1.0f;m.color.a=1.0f;
        marker_pub_.publish(m);

        m.id = 11; m.type = visualization_msgs::Marker::SPHERE;
        m.pose.position.x=armor[0];m.pose.position.y=armor[1];m.pose.position.z=armor[2];
        m.scale.x=m.scale.y=m.scale.z=0.10;
        m.color.r=0.1f;m.color.g=1.0f;m.color.b=0.1f;m.color.a=1.0f;
        marker_pub_.publish(m);

        m.id = 12; m.type = visualization_msgs::Marker::SPHERE;
        m.pose.position.x=pred[0];m.pose.position.y=pred[1];m.pose.position.z=pred[2];
        m.scale.x=m.scale.y=m.scale.z=0.10;
        m.color.r=1.0f;m.color.g=0.3f;m.color.b=0.1f;m.color.a=1.0f;
        marker_pub_.publish(m);

        m.id = 13; m.type = visualization_msgs::Marker::ARROW;
        m.points.clear();
        geometry_msgs::Point a; a.x=armor[0];a.y=armor[1];a.z=armor[2];
        geometry_msgs::Point b; b.x=pred[0];b.y=pred[1];b.z=pred[2];
        m.points.push_back(a); m.points.push_back(b);
        m.scale.x=0.03;m.scale.y=0.07;m.scale.z=0.08;
        m.color.r=1.0f;m.color.g=0.9f;m.color.b=0.1f;m.color.a=1.0f;
        marker_pub_.publish(m);
    }

    void clearMarkers(const std::string& frame, const ros::Time& stamp) {
        visualization_msgs::Marker m;
        m.header.stamp = stamp;
        m.header.frame_id = frame;
        m.ns = "ft_target";
        m.action = visualization_msgs::Marker::DELETE;
        for (int id = 10; id <= 13; ++id) {
            m.id = id;
            marker_pub_.publish(m);
        }
    }

    void detectionCallback(const ft_detection::DetectionFrame::ConstPtr& msg) {
        const ros::Time stamp = msg->header.stamp;
        if (stamp.isZero()) return;

        if (active_ && (stamp - last_seen_).toSec() > p_.max_lost_time) {
            clearTarget(msg->header.frame_id, stamp);
        }

        double dt = 0.0;
        if (active_ && !last_stamp_.isZero()) {
            dt = (stamp - last_stamp_).toSec();
            if (dt >= p_.min_dt) {
                dt = std::min(dt, p_.max_dt);
                predictCenter(dt);
                predictPhase(dt);
            }
        }

        std::vector<Measurement> measurements;
        for (const auto& d : msg->detections) {
            Measurement m = measure(d);
            if (m.valid) measurements.push_back(m);
        }

        int best = -1;
        double best_dist = std::numeric_limits<double>::max();
        if (active_ && center_ready_) {
            const cv::Vec3d pc = centerPredicted();
            for (size_t i = 0; i < measurements.size(); ++i) {
                const cv::Vec3d c = measurements[i].armor_center +
                                    p_.armor_radius * measurements[i].normal;
                const double dist = cv::norm(c - pc);
                if (dist <= p_.car_gate_distance && dist <= p_.max_innovation &&
                    dist < best_dist) {
                    best_dist = dist;
                    best = static_cast<int>(i);
                }
            }
        }

        if (active_ && best >= 0) {
            const Measurement& m = measurements[best];
            const cv::Vec3d c = m.armor_center + p_.armor_radius * m.normal;
            correctCenter(c);
            correctPhase(m.phase);
            last_seen_ = stamp;
            last_stamp_ = stamp;
            publish(stamp, msg->header.frame_id, true);
            return;
        }

        if (active_) {
            last_stamp_ = stamp;
            publish(stamp, msg->header.frame_id, false);
            return;
        }

        // Acquisition: highest confidence detection with a valid PnP normal.
        if (!measurements.empty()) {
            int best_acq = 0;
            for (size_t i = 1; i < measurements.size(); ++i) {
                if (measurements[i].confidence > measurements[best_acq].confidence) best_acq = static_cast<int>(i);
            }
            startTrack(measurements[best_acq], stamp, msg->header.frame_id);
        } else {
            last_stamp_ = stamp;
        }
    }

    ros::NodeHandle nh_, pnh_;
    ros::Subscriber sub_;
    ros::Publisher pub_, marker_pub_;
    Params p_;

    cv::KalmanFilter center_;
    bool center_ready_ = false;
    bool phase_ready_ = false;
    bool active_ = false;

    double phase_ = 0.0, omega_ = 0.0;
    double phase_p00_ = 0.5, phase_p01_ = 0.0, phase_p11_ = 4.0;

    uint32_t next_id_ = 1;
    uint32_t track_id_ = 0;
    ros::Time last_stamp_, last_seen_;

    bool have_prev_pred_ = false;
    cv::Vec3d prev_linear_pred_{0,0,0};
    cv::Vec3d prev_rotation_pred_{0,0,0};
    double last_linear_error_ = 0.0;
    double last_rotation_error_ = 0.0;
};

}  // namespace ft_target_node

int main(int argc, char** argv) {
    ros::init(argc, argv, "target_node");
    ft_target_node::TargetNode node;
    ros::spin();
    return 0;
}
