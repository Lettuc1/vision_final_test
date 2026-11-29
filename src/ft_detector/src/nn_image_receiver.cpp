// Full-image 640x480 armour.onnx detector.  This is the neural-network mode
// of the image receiver: it follows the model protocol from
// models/nn_model/README.md and publishes the same /ft/detection message as
// the traditional detector.

#include "nn_armor_detector.h"

#include <ros/ros.h>
#include <ros/package.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/image_encodings.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>

#include <ft_detection/DetectionFrame.h>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>
#include <vector>
#include <chrono>
#include <numeric>

namespace {

struct Params {
    std::string image_topic = "/hk_camera/image_raw";
    std::string camera_info_topic = "/hk_camera/camera_info";
    std::string detection_topic = "/ft/detection";
    std::string debug_image_topic = "/ft/debug/image";
    int queue_size = 2;
    bool publish_tf = true;

    std::string camera_frame_fallback = "camera_optical_frame";
    std::string camera_frame_override = "camera_optical_frame";
    double fallback_fx = 1000.0;
    double fallback_fy = 1000.0;
    double fallback_cx = 720.0;
    double fallback_cy = 540.0;
    std::vector<double> fallback_distortion{0,0,0,0,0};

    double armor_small_width = 120.0;
    double armor_large_width = 235.0;
    double armor_small_height = 125.0;
    double armor_large_height = 127.0;
    double max_reproj_error = 20.0;
    double min_depth = 0.10;
    double max_depth = 50.0;

    std::string nn_model_path;
    int nn_input_width = 640;
    int nn_input_height = 480;
    float nn_pad_value = 124.0f;
    float nn_color_threshold = 0.5f;
    float nn_number_threshold = 0.5f;
    float nn_score_threshold = 0.5f;
    float nn_nms_iou = 0.45f;
    int nn_max_detections = 50;
    float nn_large_aspect_threshold = 1.35f;
};

double readDouble(ros::NodeHandle& pnh, const std::string& key, double def) {
    pnh.param<double>(key, def, def);
    return def;
}
int readInt(ros::NodeHandle& pnh, const std::string& key, int def) {
    pnh.param<int>(key, def, def);
    return def;
}

geometry_msgs::Quaternion quatFromRvec(const cv::Vec3d& rvec) {
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    const double qx = std::sqrt(std::max(0.0, 1.0 + R.at<double>(0,0) - R.at<double>(1,1) - R.at<double>(2,2))) * 0.5;
    const double qy = std::sqrt(std::max(0.0, 1.0 - R.at<double>(0,0) + R.at<double>(1,1) - R.at<double>(2,2))) * 0.5;
    const double qz = std::sqrt(std::max(0.0, 1.0 - R.at<double>(0,0) - R.at<double>(1,1) + R.at<double>(2,2))) * 0.5;
    const double qw = std::sqrt(std::max(0.0, 1.0 + R.at<double>(0,0) + R.at<double>(1,1) + R.at<double>(2,2))) * 0.5;
    geometry_msgs::Quaternion q;
    q.x = qx; q.y = qy; q.z = qz; q.w = qw;
    const double n = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (n > 1e-9) { q.x /= n; q.y /= n; q.z /= n; q.w /= n; }
    return q;
}

class NnImageReceiver {
public:
    NnImageReceiver() : nh_(), pnh_("~"), it_(nh_) {
        loadParams();
        initializeNn();
        image_sub_ = it_.subscribe(p_.image_topic, p_.queue_size,
                                   &NnImageReceiver::imageCallback, this,
                                   image_transport::TransportHints("compressed"));
        info_sub_ = nh_.subscribe(p_.camera_info_topic, p_.queue_size,
                                  &NnImageReceiver::cameraInfoCallback, this);
        detection_pub_ = nh_.advertise<ft_detection::DetectionFrame>(
            p_.detection_topic, 10);
        debug_pub_ = nh_.advertise<sensor_msgs::Image>(p_.debug_image_topic, 1);
        tf_broadcaster_.reset(new tf2_ros::TransformBroadcaster());
    }

private:
    void loadParams() {
        pnh_.param<std::string>("image_topic", p_.image_topic, p_.image_topic);
        pnh_.param<std::string>("camera_info_topic", p_.camera_info_topic, p_.camera_info_topic);
        pnh_.param<std::string>("detection_topic", p_.detection_topic, p_.detection_topic);
        pnh_.param<std::string>("debug_image_topic", p_.debug_image_topic, p_.debug_image_topic);
        p_.queue_size = readInt(pnh_, "queue_size", p_.queue_size);
        pnh_.param<bool>("publish_tf", p_.publish_tf, p_.publish_tf);
        pnh_.param<std::string>("camera_frame_fallback", p_.camera_frame_fallback, p_.camera_frame_fallback);
        pnh_.param<std::string>("camera_frame_override", p_.camera_frame_override, p_.camera_frame_override);
        p_.fallback_fx = readDouble(pnh_, "fallback_fx", p_.fallback_fx);
        p_.fallback_fy = readDouble(pnh_, "fallback_fy", p_.fallback_fy);
        p_.fallback_cx = readDouble(pnh_, "fallback_cx", p_.fallback_cx);
        p_.fallback_cy = readDouble(pnh_, "fallback_cy", p_.fallback_cy);
        p_.armor_small_width = readDouble(pnh_, "armor_small_width", p_.armor_small_width);
        p_.armor_large_width = readDouble(pnh_, "armor_large_width", p_.armor_large_width);
        p_.armor_small_height = readDouble(pnh_, "armor_small_height", p_.armor_small_height);
        p_.armor_large_height = readDouble(pnh_, "armor_large_height", p_.armor_large_height);
        p_.max_reproj_error = readDouble(pnh_, "max_reproj_error", p_.max_reproj_error);
        p_.min_depth = readDouble(pnh_, "min_depth", p_.min_depth);
        p_.max_depth = readDouble(pnh_, "max_depth", p_.max_depth);

        pnh_.param<std::string>("nn_model_path", p_.nn_model_path, p_.nn_model_path);
        p_.nn_input_width = readInt(pnh_, "nn_input_width", p_.nn_input_width);
        p_.nn_input_height = readInt(pnh_, "nn_input_height", p_.nn_input_height);
        p_.nn_pad_value = static_cast<float>(readDouble(pnh_, "nn_pad_value", p_.nn_pad_value));
        p_.nn_color_threshold = static_cast<float>(readDouble(pnh_, "nn_color_threshold", p_.nn_color_threshold));
        p_.nn_number_threshold = static_cast<float>(readDouble(pnh_, "nn_number_threshold", p_.nn_number_threshold));
        p_.nn_score_threshold = static_cast<float>(readDouble(pnh_, "nn_score_threshold", p_.nn_score_threshold));
        p_.nn_nms_iou = static_cast<float>(readDouble(pnh_, "nn_nms_iou", p_.nn_nms_iou));
        p_.nn_max_detections = readInt(pnh_, "nn_max_detections", p_.nn_max_detections);
        p_.nn_large_aspect_threshold = static_cast<float>(readDouble(
            pnh_, "nn_large_aspect_threshold", p_.nn_large_aspect_threshold));
        if (p_.nn_model_path.empty()) {
            p_.nn_model_path = ros::package::getPath("ft_detector") +
                               "/models/nn_model/armor.onnx";
        }
    }

    void initializeNn() {
        ft_nn::NnParams np;
        np.model_path = p_.nn_model_path;
        np.input_width = p_.nn_input_width;
        np.input_height = p_.nn_input_height;
        np.pad_value = p_.nn_pad_value;
        np.color_threshold = p_.nn_color_threshold;
        np.number_threshold = p_.nn_number_threshold;
        np.score_threshold = p_.nn_score_threshold;
        np.nms_iou = p_.nn_nms_iou;
        np.max_detections = p_.nn_max_detections;
        np.large_aspect_threshold = p_.nn_large_aspect_threshold;
        nn_.reset(new ft_nn::NnArmorDetector(np));
        std::string err;
        if (!nn_->initialize(err)) {
            ROS_ERROR_STREAM("NN detector init failed: " << err);
            ROS_ERROR_STREAM("model path: " << p_.nn_model_path);
            nn_ready_ = false;
        } else {
            nn_ready_ = true;
            ROS_INFO_STREAM("NN detector ready: " << p_.nn_model_path
                            << " (ONNX Runtime " << nn_->runtimeVersion() << ")");
        }
    }

    void cameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(camera_mutex_);
        cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) K.at<double>(r, c) = msg->K[r * 3 + c];
        cv::Mat D;
        if (!msg->D.empty()) {
            D = cv::Mat(1, static_cast<int>(msg->D.size()), CV_64F);
            for (size_t i = 0; i < msg->D.size(); ++i) D.at<double>(0, static_cast<int>(i)) = msg->D[i];
        } else D = cv::Mat::zeros(1, 5, CV_64F);
        K_ = K; D_ = D;
        width_ = msg->width; height_ = msg->height;
        if (!msg->header.frame_id.empty()) frame_info_ = msg->header.frame_id;
        has_info_ = true;
    }

    bool solvePose(const ft_nn::NnArmor& a, const cv::Mat& K, const cv::Mat& D,
                   cv::Vec3d& rvec, cv::Vec3d& tvec, double& reproj) const {
        // Validation against sample_2 / reference corners showed that the
        // model corners are armor-body corners (definition 2), not light-bar
        // endpoints: body-small PnP gives z≈2.31 m vs reference z≈2.24 m,
        // while light-bar PnP gives z≈1.85 m.  Use body W/H here.
        const double W = (a.is_large ? p_.armor_large_width : p_.armor_small_width) / 1000.0;
        const double H = (a.is_large ? p_.armor_large_height : p_.armor_small_height) / 1000.0;
        const float wf = static_cast<float>(W * 0.5);
        const float hf = static_cast<float>(H * 0.5);
        std::vector<cv::Point3f> obj = {
            {-wf, -hf, 0}, {wf, -hf, 0}, {wf, hf, 0}, {-wf, hf, 0}};
        std::vector<cv::Point2f> img(a.corners.begin(), a.corners.end());
        bool ok = cv::solvePnP(obj, img, K, D, rvec, tvec, false, cv::SOLVEPNP_IPPE);
        if (!ok) ok = cv::solvePnP(obj, img, K, D, rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
        if (!ok) return false;
        std::vector<cv::Point2f> proj;
        cv::projectPoints(obj, rvec, tvec, K, D, proj);
        double se = 0; for (size_t i=0;i<4;i++){ auto d=proj[i]-img[i]; se+=d.dot(d); }
        reproj = std::sqrt(se/4.0);
        return reproj <= p_.max_reproj_error;
    }

    struct DetItem {
        ft_detection::Detection d;
        ft_nn::NnArmor a;
        cv::Vec3d rvec;
        cv::Vec3d tvec;
    };

    void drawDebug(cv::Mat& img, const std::vector<DetItem>& items,
                   const cv::Mat& K, const cv::Mat& D) {
        for (size_t i = 0; i < items.size(); ++i) {
            const auto& d = items[i].d;
            const cv::Scalar color = d.is_red ? cv::Scalar(0, 0, 255) : cv::Scalar(255, 0, 0);
            std::vector<cv::Point> p;
            for (const auto& c : d.corners) p.emplace_back(cvRound(c.x), cvRound(c.y));
            cv::polylines(img, p, true, color, 2);
            for (const auto& q : p) cv::circle(img, q, 3, color, -1);
            const std::string label = "#" + std::to_string(d.id) +
                (d.is_red ? " RED" : " BLUE") +
                (d.is_large_armor ? " LARGE" : " SMALL") +
                " n=" + std::to_string(items[i].a.number) +
                " " + std::to_string(static_cast<int>(d.confidence * 100)) + "%";
            cv::putText(img, label, p[0], cv::FONT_HERSHEY_SIMPLEX, 0.5,
                        cv::Scalar(0, 255, 0), 1);

            std::vector<cv::Point3f> axes = {
                {0, 0, 0}, {0.03f, 0, 0}, {0, 0.03f, 0}, {0, 0, 0.03f}};
            std::vector<cv::Point2f> projected;
            cv::projectPoints(axes, items[i].rvec, items[i].tvec, K, D, projected);
            const cv::Scalar axis_colors[3] = {
                cv::Scalar(0, 0, 255), cv::Scalar(0, 255, 0), cv::Scalar(255, 0, 0)};
            for (int k = 1; k <= 3; ++k) {
                cv::line(img, projected[0], projected[k], axis_colors[k - 1], 2);
            }
        }
    }

    void imageCallback(const sensor_msgs::ImageConstPtr& msg) {
        const auto t_callback_start = std::chrono::steady_clock::now();
        cv_bridge::CvImageConstPtr cvp;
        try {
            cvp = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
        } catch (const cv_bridge::Exception& e) {
            ROS_ERROR_STREAM_THROTTLE(2, "cv_bridge: " << e.what());
            return;
        }
        if (!cvp || cvp->image.empty() || !nn_ready_) return;

        cv::Mat K, D;
        std::string frame;
        {
            std::lock_guard<std::mutex> lock(camera_mutex_);
            K = K_.clone();
            D = D_.clone();
            frame = frame_info_;
        }
        if (!has_info_) {
            K = cv::Mat::eye(3, 3, CV_64F);
            K.at<double>(0, 0) = p_.fallback_fx;
            K.at<double>(1, 1) = p_.fallback_fy;
            K.at<double>(0, 2) = p_.fallback_cx;
            K.at<double>(1, 2) = p_.fallback_cy;
            D = cv::Mat::zeros(1, 5, CV_64F);
            frame = msg->header.frame_id.empty() ? p_.camera_frame_fallback
                                                 : msg->header.frame_id;
        }
        if (!p_.camera_frame_override.empty()) frame = p_.camera_frame_override;

        std_msgs::Header header = msg->header;
        if (!frame.empty()) header.frame_id = frame;

        std::vector<ft_nn::NnArmor> nn;
        std::string err;
        const auto t_detect_start = std::chrono::steady_clock::now();
        if (!nn_->detect(cvp->image, nn, err)) {
            ROS_ERROR_STREAM_THROTTLE(2, "NN detect: " << err);
            return;
        }
        const double detect_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t_detect_start).count();

        std::vector<DetItem> items;
        items.reserve(nn.size());
        for (const auto& a : nn) {
            cv::Vec3d rvec, tvec;
            double reproj = 0.0;
            if (!solvePose(a, K, D, rvec, tvec, reproj)) continue;
            if (tvec[2] < p_.min_depth || tvec[2] > p_.max_depth) continue;
            DetItem it;
            it.a = a;
            it.rvec = rvec;
            it.tvec = tvec;
            it.d.is_red = a.is_red;
            it.d.is_large_armor = a.is_large;
            it.d.pose.position.x = tvec[0];
            it.d.pose.position.y = tvec[1];
            it.d.pose.position.z = tvec[2];
            it.d.pose.orientation = quatFromRvec(rvec);
            for (int k = 0; k < 4; ++k) {
                it.d.corners[k].x = a.corners[k].x;
                it.d.corners[k].y = a.corners[k].y;
                it.d.corners[k].z = 0.0f;
            }
            it.d.confidence = a.score;
            items.push_back(it);
        }

        std::sort(items.begin(), items.end(), [](const DetItem& a, const DetItem& b) {
            const float ax = (a.d.corners[0].x + a.d.corners[2].x) * 0.5f;
            const float bx = (b.d.corners[0].x + b.d.corners[2].x) * 0.5f;
            return ax < bx;
        });

        ft_detection::DetectionFrame out;
        out.header = header;
        out.detections.reserve(items.size());
        for (size_t i = 0; i < items.size(); ++i) {
            items[i].d.id = static_cast<int>(i);
            out.detections.push_back(items[i].d);
            if (p_.publish_tf && !frame.empty()) {
                geometry_msgs::TransformStamped t;
                t.header = header;
                t.child_frame_id = "armor_" + std::to_string(i);
                t.transform.translation.x = items[i].d.pose.position.x;
                t.transform.translation.y = items[i].d.pose.position.y;
                t.transform.translation.z = items[i].d.pose.position.z;
                t.transform.rotation = items[i].d.pose.orientation;
                tf_broadcaster_->sendTransform(t);
            }
        }
        detection_pub_.publish(out);

        cv::Mat dbg = cvp->image.clone();
        drawDebug(dbg, items, K, D);
        cv_bridge::CvImage dbg_cv;
        dbg_cv.header = header;
        dbg_cv.encoding = sensor_msgs::image_encodings::BGR8;
        dbg_cv.image = dbg;
        debug_pub_.publish(dbg_cv.toImageMsg());

        static std::vector<double> callback_ms;
        static std::vector<double> detect_ms_hist;
        callback_ms.push_back(
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t_callback_start).count());
        detect_ms_hist.push_back(detect_ms);
        if (callback_ms.size() >= 100) {
            std::vector<double> sorted = callback_ms;
            std::sort(sorted.begin(), sorted.end());
            const double avg = std::accumulate(sorted.begin(), sorted.end(), 0.0) /
                               sorted.size();
            const double p95 = sorted[static_cast<size_t>(0.95 * (sorted.size() - 1))];
            std::vector<double> dsorted = detect_ms_hist;
            std::sort(dsorted.begin(), dsorted.end());
            const double d_avg = std::accumulate(dsorted.begin(), dsorted.end(), 0.0) /
                                 dsorted.size();
            const double d_p95 = dsorted[static_cast<size_t>(0.95 * (dsorted.size() - 1))];
            ROS_INFO_STREAM("NN timing: n=" << sorted.size()
                << " avg=" << avg << " ms p95=" << p95
                << " max=" << sorted.back() << " ms"
                << " | detect avg=" << d_avg
                << " ms p95=" << d_p95 << " ms");
            callback_ms.clear();
            detect_ms_hist.clear();
        }
    }

    ros::NodeHandle nh_,pnh_; image_transport::ImageTransport it_;
    image_transport::Subscriber image_sub_; ros::Subscriber info_sub_;
    ros::Publisher detection_pub_,debug_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<ft_nn::NnArmorDetector> nn_;
    bool nn_ready_=false;
    Params p_;
    std::mutex camera_mutex_;
    cv::Mat K_,D_; int width_=0,height_=0; bool has_info_=false; std::string frame_info_;
};

}  // namespace

int main(int argc,char**argv){ros::init(argc,argv,"nn_image_receiver_node");NnImageReceiver node;ros::spin();return 0;}
