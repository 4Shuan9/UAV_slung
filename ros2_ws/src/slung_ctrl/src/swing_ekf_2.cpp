// ==============================================================================
// @File     : swing_ekf_2.cpp
// @Author   : 4Shuan9
// @Date     : 2026-07-31
// @Brief    : 两状态非线性 EKF，在图像采集时刻校正并外推到当前时刻。
// Codex-modified: align input timestamps and replay the existing two-state EKF.
// ==============================================================================
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include "slung_ctrl/ekf_2.hpp"
#include "slung_ctrl/future_input_queue.hpp"
#include <cstdint>
#include <deque>
#include <functional>
#include <string>

class SwingAngleEKF : public rclcpp::Node {
public:
    SwingAngleEKF() : Node("swing_ekf_2"), parameters_(read_filter_parameters()), filter_(parameters_) {
        max_vision_age_ = declare_parameter("max_vision_age", 0.25);
        max_delay_ = declare_parameter("max_visual_delay", 0.5);
        max_input_age_ = declare_parameter("max_input_age", 0.05);
        future_tolerance_ = declare_parameter("input_future_tolerance", 0.02);
        input_delay_ = declare_parameter("input_delay", 0.0);
        input_time_mode_ = declare_parameter("input_time_mode", std::string("synchronized"));
        const double publish_hz = declare_parameter("publish_hz", 200.0);
        const auto vision_topic = declare_parameter("vision_topic", std::string("/uav/swing/vision/angle"));
        for (double value : {max_vision_age_, max_delay_, max_input_age_, future_tolerance_, input_delay_, publish_hz}) {
            if (!std::isfinite(value)) throw std::invalid_argument("Non-finite EKF timing parameter");
        }
        if (max_vision_age_ <= 0 || max_delay_ <= 0 || max_delay_ >= parameters_.history_sec ||
            max_input_age_ <= 0 || future_tolerance_ < 0 || future_tolerance_ > max_input_age_ ||
            input_delay_ < 0 || publish_hz <= 0 || publish_hz > 1000 ||
            (input_time_mode_ != "synchronized" && input_time_mode_ != "offset")) {
            throw std::invalid_argument("Invalid EKF timing/domain parameters");
        }
        future_inputs_.configure(parameters_.max_inputs, parameters_.history_sec);

        sub_accel_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position", rclcpp::SensorDataQoS(),
            std::bind(&SwingAngleEKF::accel_callback, this, std::placeholders::_1));
        sub_vision_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(vision_topic, 20,
            std::bind(&SwingAngleEKF::vision_callback, this, std::placeholders::_1));
        pub_angle_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("/uav/swing/ekf_2/angle", 10);
        pub_rate_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("/uav/swing/ekf_2/rate", 10);
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / publish_hz),
            std::bind(&SwingAngleEKF::publish_estimate, this));
        param_guard_ = add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter> &) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = false;
            result.reason = "EKF parameters are fixed per run; restart with new parameters";
            return result;
        });
        RCLCPP_INFO(get_logger(), "Two-state EKF ready: capture-time updates and replay to now; clock=%s, output=%.1f Hz",
                    input_time_mode_.c_str(), publish_hz);
    }

private:
    struct VisionFrame { double capture, east, north; };

    slung_ctrl::ekf2::Parameters read_filter_parameters() {
        const auto max_inputs = declare_parameter("max_inputs", 2048);
        if (max_inputs < 4) throw std::invalid_argument("max_inputs must be >=4");
        return {
            declare_parameter("g", 9.81),
            declare_parameter("l", 1.0),
            declare_parameter("q_omega", 0.01),
            declare_parameter("max_step", 0.005),
            declare_parameter("initial_rate_std", 0.5),
            declare_parameter("nis_threshold", 9.0),
            declare_parameter("vision_std_deg", 0.5) * M_PI / 180.0,
            declare_parameter("vision_time_std", 0.002),
            declare_parameter("history_sec", 2.0),
            declare_parameter("max_input_gap", 0.05),
            declare_parameter("max_visual_gap", 0.5),
            static_cast<std::size_t>(max_inputs)
        };
    }

    void reset(const char *reason) {
        filter_.reset();
        pending_frames_.clear();
        future_inputs_.clear();
        offset_set_ = false;
        last_px4_stamp_ = 0;
        last_published_ = -1;
        RCLCPP_WARN(get_logger(), "EKF reset: %s; waiting for input + a new visual frame", reason);
    }

    bool clock_ready(double t) {
        if (t <= 0) return false;
        if (last_clock_ >= 0 && t < last_clock_ - 0.001) reset("ROS clock moved backwards");
        last_clock_ = t;
        return true;
    }

    void accel_callback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
        const double t = now().seconds();
        if (!clock_ready(t) || msg->timestamp_sample == 0 ||
            !std::isfinite(msg->ax) || !std::isfinite(msg->ay)) return;
        if (last_px4_stamp_ && msg->timestamp_sample < last_px4_stamp_) reset("PX4 sample clock restarted");
        last_px4_stamp_ = msg->timestamp_sample;
        const double px4_time = msg->timestamp_sample * 1e-6;
        if (!offset_set_) {
            input_offset_ = (input_time_mode_ == "offset" ? t - px4_time : 0.0) - input_delay_;
            offset_set_ = true;
        }
        const double sample = px4_time + input_offset_;
        if (sample <= 0 || t - sample > max_input_age_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "EKF acceleration timestamp age %.4fs invalid; check PX4/ROS clocks", t - sample);
            return;
        }
        // PX4 NED ax is North and ay is East.
        if (!future_inputs_.empty() || sample > t + future_tolerance_) {
            if (!future_inputs_.push(sample, msg->ay, msg->ax)) {
                reset("future acceleration queue exceeded history limits");
                return;
            }
            if (!flush_future_inputs(t)) return;
        } else {
            filter_.add_input(sample, msg->ay, msg->ax);
        }
        process_pending(t);
    }

    bool flush_future_inputs(double t) {
        using Status = slung_ctrl::FutureInputQueue::Status;
        const auto status = future_inputs_.status(t, max_input_age_);
        if (status == Status::empty) return true;
        if (status == Status::waiting) return false;
        if (status == Status::expired) {
            reset("future acceleration queue expired without fresh input/clock");
            return false;
        }
        for (const auto &sample : future_inputs_.take_ready(t)) {
            filter_.add_input(sample.time, sample.east, sample.north);
        }
        return future_inputs_.source_within_tolerance(t, future_tolerance_);
    }

    void vision_callback(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
        const double t = now().seconds();
        if (!clock_ready(t) || msg->header.stamp.sec < 0 ||
            msg->header.stamp.nanosec >= 1000000000u) return;
        const double capture = rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type()).seconds();
        if (!std::isfinite(msg->vector.x) || !std::isfinite(msg->vector.y) || capture <= 0 ||
            capture > t || t - capture > max_delay_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "EKF visual frame rejected: capture time or measurement invalid");
            return;
        }
        // Follow the same ordered-frame policy as PESO.
        if (capture <= filter_.anchor_time() + 1e-10 ||
            (!pending_frames_.empty() && capture <= pending_frames_.back().capture + 1e-10)) return;
        if (pending_frames_.size() == 128) pending_frames_.pop_front();
        pending_frames_.push_back({capture, msg->vector.x, msg->vector.y});
        if (future_inputs_.empty()) process_pending(t);
    }

    void process_pending(double t) {
        try {
            while (!pending_frames_.empty()) {
                const auto &frame = pending_frames_.front();
                if (t - frame.capture <= max_delay_ &&
                    filter_.add_vision(frame.capture, frame.east, frame.north) ==
                        slung_ctrl::ekf2::FrameResult::wait_for_input) return;
                pending_frames_.pop_front();
            }
        } catch (const std::exception &e) {
            reset(e.what());
        }
    }

    void publish_estimate() {
        const auto stamp = now();
        const double t = stamp.seconds();
        if (!clock_ready(t) || !flush_future_inputs(t)) return;
        process_pending(t);
        const double capture = filter_.anchor_time();
        if (capture < 0 || t < capture || t <= last_published_ || t - capture > max_vision_age_ ||
            t - filter_.latest_input_time() > max_input_age_) return;
        try {
            const auto estimate = filter_.estimate_at(t);
            geometry_msgs::msg::Vector3Stamped angle, rate;
            angle.header.stamp = rate.header.stamp = stamp;
            angle.header.frame_id = rate.header.frame_id = "world";
            angle.vector.x = estimate.axes[0].x(0);
            angle.vector.y = estimate.axes[1].x(0);
            rate.vector.x = estimate.axes[0].x(1);
            rate.vector.y = estimate.axes[1].x(1);
            pub_angle_->publish(angle);
            pub_rate_->publish(rate);
            last_published_ = t;
        } catch (const std::exception &e) {
            reset(e.what());
        }
    }

    const slung_ctrl::ekf2::Parameters parameters_;
    slung_ctrl::ekf2::History filter_;
    slung_ctrl::FutureInputQueue future_inputs_;
    std::deque<VisionFrame> pending_frames_;
    double max_vision_age_, max_delay_, max_input_age_, future_tolerance_, input_delay_;
    double last_clock_ = -1, last_published_ = -1, input_offset_ = 0;
    uint64_t last_px4_stamp_ = 0;
    bool offset_set_ = false;
    std::string input_time_mode_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr sub_vision_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr sub_accel_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr pub_angle_, pub_rate_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_guard_;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    try { rclcpp::spin(std::make_shared<SwingAngleEKF>()); }
    catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("swing_ekf_2"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
