// =============================================================================
// Optional Bad Case candidate recorder.
//
// This node is deliberately NOT started by ft_bringup.  It subscribes to
// /ft/target and /ft/debug/image, keeps a short pre-roll, and when the target
// has been tracked but has no observation for trigger_frames frames, it saves
// the pre/post-roll images and metadata for manual review.
//
// It is a "candidate miss" recorder, not a ground-truth failure detector.
// cv::imwrite runs in a writer thread, never in the image callback.
// =============================================================================

#include <ros/ros.h>
#include <ft_tracker/Target.h>
#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <sys/stat.h>
#include <sys/types.h>

#include <condition_variable>
#include <cstdio>
#include <deque>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace ft_bad_case {

struct Params {
    bool enabled = true;
    std::string target_topic = "/ft/target";
    std::string image_topic = "/ft/debug/image";
    std::string output_dir = "/tmp/ft_bad_cases";
    int trigger_frames = 5;
    int pre_roll_frames = 15;
    int post_roll_frames = 12;
    int max_events = 50;
    int max_queue = 8;
    int queue_size = 50;
};

struct Frame {
    ros::Time stamp;
    cv::Mat image;
};

struct Job {
    std::string dir;
    std::vector<Frame> frames;
    std::string metadata;
};

class Recorder {
public:
    Recorder() : nh_(), pnh_("~"), writer_(&Recorder::writerLoop, this) {
        loadParams();
        if (!p_.enabled) {
            ROS_INFO("ft_bad_case: disabled by parameter");
            return;
        }
        target_sub_ = nh_.subscribe(p_.target_topic, p_.queue_size,
                                    &Recorder::targetCallback, this);
        image_sub_ = nh_.subscribe(p_.image_topic, p_.queue_size,
                                   &Recorder::imageCallback, this);
        ROS_INFO_STREAM("ft_bad_case: recording candidate misses to "
                        << p_.output_dir << ", trigger=" << p_.trigger_frames
                        << " frames, pre=" << p_.pre_roll_frames
                        << ", post=" << p_.post_roll_frames);
    }

    ~Recorder() {
        {
            std::lock_guard<std::mutex> lock(writer_mutex_);
            stop_ = true;
        }
        writer_cv_.notify_all();
        if (writer_.joinable()) writer_.join();
    }

private:
    void loadParams() {
        pnh_.param<bool>("enabled", p_.enabled, p_.enabled);
        pnh_.param<std::string>("target_topic", p_.target_topic, p_.target_topic);
        pnh_.param<std::string>("image_topic", p_.image_topic, p_.image_topic);
        pnh_.param<std::string>("output_dir", p_.output_dir, p_.output_dir);
        pnh_.param<int>("trigger_frames", p_.trigger_frames, p_.trigger_frames);
        pnh_.param<int>("pre_roll_frames", p_.pre_roll_frames, p_.pre_roll_frames);
        pnh_.param<int>("post_roll_frames", p_.post_roll_frames, p_.post_roll_frames);
        pnh_.param<int>("max_events", p_.max_events, p_.max_events);
        pnh_.param<int>("max_queue", p_.max_queue, p_.max_queue);
        pnh_.param<int>("queue_size", p_.queue_size, p_.queue_size);
        p_.trigger_frames = std::max(1, p_.trigger_frames);
        p_.pre_roll_frames = std::max(0, p_.pre_roll_frames);
        p_.post_roll_frames = std::max(1, p_.post_roll_frames);
        p_.max_events = std::max(1, p_.max_events);
        p_.max_queue = std::max(1, p_.max_queue);
        p_.queue_size = std::max(1, p_.queue_size);
    }

    static bool makeDir(const std::string& path) {
        if (path.empty()) return false;
        std::string cur;
        for (size_t i = 0; i < path.size(); ++i) {
            cur += path[i];
            if (path[i] == '/' || i + 1 == path.size()) {
                if (cur == "/" || cur.empty()) continue;
                if (mkdir(cur.c_str(), 0755) != 0 && errno != EEXIST) {
                    return false;
                }
            }
        }
        return true;
    }

    static std::string stampString(const ros::Time& t) {
        std::ostringstream os;
        os << std::fixed << std::setprecision(9) << t.toSec();
        std::string s = os.str();
        for (char& c : s) if (c == '.') c = '_';
        return s;
    }

    void targetCallback(const ft_tracker::Target::ConstPtr& msg) {
        if (!p_.enabled) return;
        last_target_ = *msg;
        have_target_ = true;

        if (msg->tracking) {
            miss_count_ = 0;
            if (event_active_) {
                // Keep writing the post-roll even if tracking resumes.
            }
            return;
        }

        // A "candidate miss" is only counted when a target exists.  A message
        // with has_target=false means the track was already deleted; that is
        // also worth saving once, but it is not the same as an occluded plate.
        if (msg->has_target) {
            ++miss_count_;
        } else {
            miss_count_ = std::max(miss_count_ + 1, p_.trigger_frames);
        }

        if (!event_active_ && miss_count_ >= p_.trigger_frames) {
            startEvent(msg->header.stamp);
        }
    }

    void imageCallback(const sensor_msgs::ImageConstPtr& msg) {
        if (!p_.enabled) return;
        cv_bridge::CvImageConstPtr cvp;
        try {
            cvp = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
        } catch (const cv_bridge::Exception& e) {
            ROS_WARN_STREAM_THROTTLE(2.0, "ft_bad_case cv_bridge: " << e.what());
            return;
        }
        Frame f;
        f.stamp = msg->header.stamp;
        f.image = cvp->image.clone();  // keep a private copy for the ring/writer

        ring_.push_back(f);
        while (static_cast<int>(ring_.size()) > p_.pre_roll_frames + 2) {
            ring_.pop_front();
        }

        if (!event_active_) return;
        event_.frames.push_back(f);
        ++event_post_seen_;
        if (event_post_seen_ >= p_.post_roll_frames) {
            finishEvent();
        }
    }

    void startEvent(const ros::Time& stamp) {
        if (event_active_) return;
        event_active_ = true;
        event_post_seen_ = 0;
        event_start_stamp_ = stamp;
        event_.frames.clear();
        const int n = std::min<int>(p_.pre_roll_frames, ring_.size());
        for (int i = 0; i < n; ++i) {
            event_.frames.push_back(ring_[ring_.size() - n + i]);
        }
        event_.dir = p_.output_dir + "/" + stampString(stamp) + "_id" +
                     std::to_string(last_target_.id);
        makeDir(event_.dir);
        ROS_INFO_STREAM("ft_bad_case: candidate miss id=" << last_target_.id
                        << " stamp=" << stamp << " -> " << event_.dir);
    }

    void finishEvent() {
        if (!event_active_) return;
        event_active_ = false;
        event_.metadata = buildMetadata();
        std::lock_guard<std::mutex> lock(writer_mutex_);
        if (events_ >= p_.max_events) {
            ROS_WARN_STREAM("ft_bad_case: max_events reached (" << p_.max_events
                            << "), dropping event");
            return;
        }
        if (static_cast<int>(queue_.size()) >= p_.max_queue) {
            ROS_WARN("ft_bad_case: writer queue full, dropping event");
            return;
        }
        ++events_;
        queue_.push_back(std::move(event_));
        event_ = Job();
        writer_cv_.notify_one();
    }

    std::string buildMetadata() const {
        std::ostringstream os;
        os << std::fixed << std::setprecision(6);
        os << "event_start_stamp: " << event_start_stamp_.toSec() << "\n";
        os << "target_id: " << last_target_.id << "\n";
        os << "tracking: " << (last_target_.tracking ? "true" : "false") << "\n";
        os << "has_target: " << (last_target_.has_target ? "true" : "false") << "\n";
        os << "car_center: [" << last_target_.car_center.x << ", "
           << last_target_.car_center.y << ", " << last_target_.car_center.z << "]\n";
        os << "armor_center: [" << last_target_.armor_center.x << ", "
           << last_target_.armor_center.y << ", " << last_target_.armor_center.z << "]\n";
        os << "phase: " << last_target_.phase << "\n";
        os << "omega: " << last_target_.omega << "\n";
        os << "aim_face_id: " << last_target_.aim_face_id << "\n";
        os << "aim_visibility: " << last_target_.aim_visibility << "\n";
        os << "visibility_rate: " << last_target_.visibility_rate << "\n";
        os << "rotation_state: " << last_target_.rotation_state << "\n";
        os << "miss_frames: " << miss_count_ << "\n";
        os << "note: candidate miss, not ground truth\n";
        return os.str();
    }

    void writerLoop() {
        while (true) {
            Job job;
            {
                std::unique_lock<std::mutex> lock(writer_mutex_);
                writer_cv_.wait(lock, [this] { return stop_ || !queue_.empty(); });
                if (stop_ && queue_.empty()) return;
                job = std::move(queue_.front());
                queue_.pop_front();
            }
            if (!makeDir(job.dir)) {
                ROS_WARN_STREAM("ft_bad_case: cannot create " << job.dir);
                continue;
            }
            for (size_t i = 0; i < job.frames.size(); ++i) {
                std::ostringstream name;
                name << job.dir << "/frame_" << std::setw(3) << std::setfill('0') << i
                     << "_" << stampString(job.frames[i].stamp) << ".png";
                if (!cv::imwrite(name.str(), job.frames[i].image)) {
                    ROS_WARN_STREAM("ft_bad_case: imwrite failed: " << name.str());
                }
            }
            std::ofstream meta(job.dir + "/meta.yaml");
            meta << job.metadata;
            meta.close();
        }
    }

    ros::NodeHandle nh_, pnh_;
    ros::Subscriber target_sub_, image_sub_;
    Params p_;
    ft_tracker::Target last_target_;
    bool have_target_ = false;

    std::deque<Frame> ring_;
    int miss_count_ = 0;
    bool event_active_ = false;
    int event_post_seen_ = 0;
    ros::Time event_start_stamp_;
    Job event_;
    int events_ = 0;

    std::thread writer_;
    std::mutex writer_mutex_;
    std::condition_variable writer_cv_;
    std::deque<Job> queue_;
    bool stop_ = false;
};

}  // namespace ft_bad_case

int main(int argc, char** argv) {
    ros::init(argc, argv, "bad_case_recorder");
    ft_bad_case::Recorder recorder;
    ros::spin();
    return 0;
}
