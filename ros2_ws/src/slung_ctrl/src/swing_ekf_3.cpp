// ==============================================================================
// @File  : swing_ekf_3.cpp
// @Brief : 三状态 EKF + 视觉历史校正/重传播；East/North 原子状态输出。
//          Nominal input is measured acceleration, never acceleration setpoint.
// ==============================================================================
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include "slung_ctrl/msg/swing_adrc_state.hpp"
#include "slung_ctrl/ekf_3.hpp"
#include "slung_ctrl/future_input_queue.hpp"
#include <deque>
#include <memory>
#include <string>

class SwingAngleAugmentedEKF : public rclcpp::Node {
public:
    SwingAngleAugmentedEKF() : Node("swing_ekf_3") {
        // === [ Parameters: fixed for one replay epoch ] ===
        slung_ctrl::EKFParameters p;
        p.g = declare_parameter("g", 9.81);
        p.l = declare_parameter("l", 1.0);
        p.q_omega = declare_parameter("q_omega", 0.01);
        p.q_f = declare_parameter("q_f", 0.05);
        p.max_step = declare_parameter("max_step", 0.005);
        p.initial_rate_std = declare_parameter("initial_rate_std", 0.5);
        p.initial_disturbance_std = declare_parameter("initial_disturbance_std", 0.5);
        p.nis_threshold = declare_parameter("nis_threshold", 9.0);
        p.history_sec = declare_parameter("history_sec", 1.0);
        const auto max_events = declare_parameter("max_events", 2048);
        if (max_events < 4) throw std::invalid_argument("max_events must be >= 4");
        p.max_events = static_cast<std::size_t>(max_events);
        p.validate();
        future_inputs_.configure(p.max_events, p.history_sec);
        max_pending_vision_ = p.max_events;
        filter_ = std::make_unique<slung_ctrl::DelayedSwingEKF>(p);
        vision_std_ = declare_parameter("vision_std_deg", 0.5) * M_PI / 180.0;
        time_std_ = declare_parameter("vision_time_std", 0.002);
        max_vision_age_ = declare_parameter("max_vision_age", 0.25);
        max_input_age_ = declare_parameter("max_input_age", 0.05);
        input_future_tolerance_ = declare_parameter("input_future_tolerance", 0.02);
        max_delay_ = declare_parameter("max_visual_delay", 0.5);
        input_delay_ = declare_parameter("input_delay", 0.0);
        bias_east_ = declare_parameter("accel_bias_east", 0.0);
        bias_north_ = declare_parameter("accel_bias_north", 0.0);
        input_time_mode_ = declare_parameter("input_time_mode", std::string("offset"));
        const double publish_hz = declare_parameter("publish_hz", 200.0);
        const auto vision_topic = declare_parameter("vision_topic",
            std::string("/uav/swing/vision/angle"));
        for (double value : {vision_std_, time_std_, max_vision_age_, max_input_age_,
                             max_delay_, input_future_tolerance_, input_delay_, bias_east_, bias_north_, publish_hz}) {
            if (!std::isfinite(value)) throw std::invalid_argument("Non-finite node parameter");
        }
        if (vision_std_ <= 0 || time_std_ < 0 ||
            max_vision_age_ <= 0 || max_input_age_ <= 0 || input_future_tolerance_ < 0 ||
            input_future_tolerance_ > max_input_age_ || max_delay_ <= 0 ||
            max_delay_ >= p.history_sec || input_delay_ < 0 || publish_hz <= 0 || publish_hz > 1000 ||
            (input_time_mode_ != "offset" && input_time_mode_ != "synchronized")) {
            throw std::invalid_argument("Invalid timing/measurement parameters");
        }

        // === [ Sub/Pub ] ===
        sub_accel_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
            "/fmu/out/vehicle_local_position", rclcpp::SensorDataQoS(),
            std::bind(&SwingAngleAugmentedEKF::accel_callback, this, std::placeholders::_1));
        sub_vision_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(vision_topic, 20,
            std::bind(&SwingAngleAugmentedEKF::vision_callback, this, std::placeholders::_1));
        pub_state_ = create_publisher<slung_ctrl::msg::SwingADRCState>("/uav/swing/ekf_3/state", 10);
        pub_angle_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "/uav/swing/ekf_3/angle", 10);
        pub_rate_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "/uav/swing/ekf_3/rate", 10);
        pub_dist_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "/uav/swing/ekf_3/disturbance", 10);
        pub_cov_ = create_publisher<std_msgs::msg::Float64MultiArray>("/uav/swing/ekf_3/covariance", 10);
        pub_diag_ = create_publisher<std_msgs::msg::Float64MultiArray>("/uav/swing/ekf_3/diagnostics", 10);
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / publish_hz),
            std::bind(&SwingAngleAugmentedEKF::publish_estimate, this));
        param_guard_ = add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter> &) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = false;
            result.reason = "EKF replay parameters are fixed per run; restart with new parameters";
            return result;
        });
        RCLCPP_INFO(get_logger(), "Augmented EKF ready: two 3-state axes, replay %.2fs, input clock=%s",
                    p.history_sec, input_time_mode_.c_str());
    }

private:
    bool clock_ready(double t) {
        if (t <= 0) return false;
        if (last_clock_ >= 0 && t < last_clock_ - 0.001) {
            reset("ROS clock moved backwards");
        }
        last_clock_ = t;
        return true;
    }
    void reset(const char *reason) {
        filter_->reset();
        discarded_inputs_ += future_inputs_.size();
        future_inputs_.clear();
        discarded_vision_ += pending_vision_.size();
        pending_vision_.clear();
        offset_set_ = false;
        last_px4_stamp_ = 0;
        last_input_ = last_published_ = -1;
        RCLCPP_WARN(get_logger(), "EKF reset: %s; waiting for input + a new visual frame", reason);
    }
    void accel_callback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
        const double t = now().seconds();
        if (!clock_ready(t) || !std::isfinite(msg->ax) || !std::isfinite(msg->ay) ||
            msg->timestamp_sample == 0) return;
        // DDS preserves ordering for this writer. A backward PX4 sample means restart.
        if (last_px4_stamp_ && msg->timestamp_sample < last_px4_stamp_) reset("PX4 sample clock restarted");
        last_px4_stamp_ = msg->timestamp_sample;
        if (!offset_set_) {
            // Constant anchor, NOT re-estimated every callback. Transport delay remains a
            // calibration uncertainty; this does not claim exact PX4/ROS synchronization.
            input_offset_ = input_time_mode_ == "offset" ? t - msg->timestamp_sample * 1e-6 - input_delay_ : -input_delay_;
            offset_set_ = true;
        }
        const double sample_time = msg->timestamp_sample * 1e-6 + input_offset_;
        if (t - sample_time > max_input_age_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "Input timestamp age %.4fs invalid; check PX4/ROS physical clocks", t - sample_time);
            return;
        }
        // Codex-generated: hold exceptionally future-dated input and any
        // followers until ROS catches up. Preserve the normal input path.
        if (!future_inputs_.empty() || sample_time > t + input_future_tolerance_) {
            const auto old_size=future_inputs_.size();
            if (!future_inputs_.push(sample_time, msg->ay - bias_east_, msg->ax - bias_north_)) {
                ++discarded_inputs_;
                reset("future acceleration queue exceeded existing history limits");return;
            }
            queued_inputs_+=future_inputs_.size()-old_size;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "EKF future acceleration queued (age %.4fs)", t - sample_time);
            flush_future_inputs(t);
            return;
        }
        try {
            // PX4 NED ax=North, ay=East; visual world x=East, y=North.
            const auto result = filter_->add_input(sample_time, msg->ay - bias_east_, msg->ax - bias_north_);
            if (result == slung_ctrl::EventResult::accepted) last_input_ = std::max(last_input_, sample_time);
        } catch (const std::exception &e) { reset(e.what()); }
    }
    bool flush_future_inputs(double t) {
        using Status=slung_ctrl::FutureInputQueue::Status;
        const auto status=future_inputs_.status(t,max_input_age_);
        if (status==Status::empty) return true;
        if (status==Status::waiting) return false;
        if (status==Status::expired) {
            reset("future acceleration queue expired without fresh input/clock");return false;
        }
        auto inputs=future_inputs_.take_ready(t);
        try {
            for (const auto &input:inputs) {
                const auto result=filter_->add_input(input.time,input.east,input.north);
                if (result==slung_ctrl::EventResult::accepted) {last_input_=std::max(last_input_,input.time);++released_inputs_;}
                else ++discarded_inputs_;
            }
        } catch (const std::exception &e) { reset(e.what()); return false; }
        ++recovered_batches_;
        // Do not publish a prefix as current while the known source tail is
        // still ahead by more than the existing future tolerance.
        if (!future_inputs_.source_within_tolerance(t,0.0)) return false;
        if (!process_deferred_vision(t)) return false;
        if (future_inputs_.empty()) RCLCPP_INFO(get_logger(),
            "EKF future queue cleared: queued_samples=%llu released_samples=%llu released_batches=%llu discarded_samples=%llu",
            static_cast<unsigned long long>(queued_inputs_),static_cast<unsigned long long>(released_inputs_),
            static_cast<unsigned long long>(recovered_batches_),static_cast<unsigned long long>(discarded_inputs_));
        return true;
    }
    void vision_callback(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
        const double t = now().seconds();
        if (!clock_ready(t)) return;
        const double capture = rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type()).seconds();
        const double east = msg->vector.x;
        const double north = msg->vector.y;
        if (!std::isfinite(east) || !std::isfinite(north) || capture <= 0 || capture > t ||
            t - capture > max_delay_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Visual frame rejected: time/domain invalid");
            return;
        }
        // Codex-generated: while historical acceleration is incomplete, hold
        // only already-valid vision frames; normal receipt behavior is unchanged.
        if (!future_inputs_.empty()) {
            if (pending_vision_.size() >= max_pending_vision_) {
                pending_vision_.pop_front();++discarded_vision_;
            }
            pending_vision_.push_back({capture,east,north});
            return;
        }
        last_delay_ = t - capture;
        apply_vision(capture,east,north);
    }
    bool apply_vision(double capture, double east, double north) {
        try {
            const auto result = filter_->add_vision(capture, east, north,
                vision_std_ * vision_std_, vision_std_ * vision_std_, time_std_);
            if (result == slung_ctrl::EventResult::too_old || result == slung_ctrl::EventResult::no_input) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Visual frame has no preceding input/checkpoint; skipped");
            }
            return true;
        } catch (const std::exception &e) { reset(e.what()); return false; }
    }
    bool process_deferred_vision(double t) {
        while (!pending_vision_.empty()) {
            const auto vision=pending_vision_.front();
            pending_vision_.pop_front();
            if (vision.capture > t || t-vision.capture > max_delay_) {++discarded_vision_;continue;}
            last_delay_=t-vision.capture;
            // An exception resets the filter and clears remaining deferred frames.
            if (!apply_vision(vision.capture,vision.east,vision.north)) return false;
        }
        return true;
    }
    void publish_estimate() {
        const auto stamp = now();
        const double t = stamp.seconds();
        if (!clock_ready(t)) return;
        if (!flush_future_inputs(t)) return;
        if (!filter_->initialized() || t <= last_published_ ||
            last_input_ < 0 || t < last_input_ || t - last_input_ > max_input_age_) return;
        try {
            const auto s = filter_->estimate_at(t);
            std_msgs::msg::Float64MultiArray diag;
            diag.data = {t - s.last_vision[0], t - s.last_vision[1], t - last_input_,
                static_cast<double>(filter_->event_count()), s.nis[0], s.nis[1], last_delay_};
            pub_diag_->publish(diag);
            for (int i = 0; i < 2; ++i) {
                if (t - s.last_vision[i] > max_vision_age_) return;
            }
            slung_ctrl::msg::SwingADRCState state;
            state.header.stamp = stamp; state.header.frame_id = "world";
            state.theta_east_rad = s.axis[0].x(0);
            state.theta_north_rad = s.axis[1].x(0);
            state.rate_east_rad_s = s.axis[0].x(1);
            state.rate_north_rad_s = s.axis[1].x(1);
            state.disturbance_east_rad_s2 = s.axis[0].x(2);
            state.disturbance_north_rad_s2 = s.axis[1].x(2);
            pub_state_->publish(state);
            geometry_msgs::msg::Vector3Stamped angle, rate, dist;
            angle.header = rate.header = dist.header = state.header;
            angle.vector.x = state.theta_east_rad; angle.vector.y = state.theta_north_rad;
            rate.vector.x = state.rate_east_rad_s; rate.vector.y = state.rate_north_rad_s;
            dist.vector.x = state.disturbance_east_rad_s2; dist.vector.y = state.disturbance_north_rad_s2;
            pub_angle_->publish(angle); pub_rate_->publish(rate); pub_dist_->publish(dist);
            std_msgs::msg::Float64MultiArray covariance;
            for (const auto &axis : s.axis) {
                for (int row = 0; row < 3; ++row) for (int col = 0; col < 3; ++col) {
                    covariance.data.push_back(axis.P(row, col));
                }
            }
            pub_cov_->publish(covariance);
            last_published_ = t;
        } catch (const std::exception &e) { reset(e.what()); }
    }

    std::unique_ptr<slung_ctrl::DelayedSwingEKF> filter_;
    slung_ctrl::FutureInputQueue future_inputs_;
    struct Vision { double capture, east, north; };
    std::deque<Vision> pending_vision_;
    std::size_t max_pending_vision_ = 0;
    double vision_std_, time_std_, max_vision_age_, max_input_age_, max_delay_;
    double input_future_tolerance_, input_delay_, bias_east_, bias_north_, input_offset_ = 0;
    double last_clock_ = -1, last_input_ = -1, last_published_ = -1, last_delay_ = 0;
    uint64_t last_px4_stamp_ = 0;
    uint64_t queued_inputs_ = 0, released_inputs_ = 0, recovered_batches_ = 0, discarded_inputs_ = 0;
    uint64_t discarded_vision_ = 0;
    bool offset_set_ = false;
    std::string input_time_mode_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr sub_accel_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr sub_vision_;
    rclcpp::Publisher<slung_ctrl::msg::SwingADRCState>::SharedPtr pub_state_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr pub_angle_, pub_rate_, pub_dist_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_cov_, pub_diag_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_guard_;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    try { rclcpp::spin(std::make_shared<SwingAngleAugmentedEKF>()); }
    catch (const std::exception &e) { RCLCPP_FATAL(rclcpp::get_logger("swing_ekf_3"), "%s", e.what()); rclcpp::shutdown(); return 1; }
    rclcpp::shutdown();
    return 0;
}
