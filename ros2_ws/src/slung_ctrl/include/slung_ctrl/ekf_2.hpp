#pragma once
// Codex-generated: two-state EKF with capture-time updates and input replay.

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace slung_ctrl::ekf2 {

struct Parameters {
    double g, l, q_omega, max_step;
    double initial_rate_std, nis_threshold, vision_std, time_std;
    double history_sec, max_input_gap, max_visual_gap;
    std::size_t max_inputs;
};

struct AxisState {
    Eigen::Vector2d x = Eigen::Vector2d::Zero();
    Eigen::Matrix2d P = Eigen::Matrix2d::Identity();
};

// Coupled RK4 for the nonlinear two-state model and continuous covariance.
inline void predict_axis(AxisState &s, double a, double dt, const Parameters &p) {
    if (!std::isfinite(dt) || dt < 0 || !std::isfinite(a)) {
        throw std::invalid_argument("Invalid prediction interval/input");
    }
    Eigen::Matrix2d W = Eigen::Matrix2d::Zero();
    W(1, 1) = p.q_omega;  // continuous rad^2/s^3
    const auto derivative = [&](const Eigen::Vector2d &x, const Eigen::Matrix2d &P) {
        Eigen::Vector2d dx{x(1), -p.g / p.l * std::sin(x(0)) - a / p.l * std::cos(x(0))};
        Eigen::Matrix2d A = Eigen::Matrix2d::Zero();
        A(0, 1) = 1.0;
        A(1, 0) = -p.g / p.l * std::cos(x(0)) + a / p.l * std::sin(x(0));
        return std::make_pair(dx, Eigen::Matrix2d(A * P + P * A.transpose() + W));
    };
    const int steps = std::max(1, static_cast<int>(std::ceil(dt / p.max_step)));
    const double h = dt / steps;
    for (int i = 0; i < steps; ++i) {
        const auto k1 = derivative(s.x, s.P);
        const auto k2 = derivative(s.x + h / 2 * k1.first, s.P + h / 2 * k1.second);
        const auto k3 = derivative(s.x + h / 2 * k2.first, s.P + h / 2 * k2.second);
        const auto k4 = derivative(s.x + h * k3.first, s.P + h * k3.second);
        s.x += h / 6 * (k1.first + 2 * k2.first + 2 * k3.first + k4.first);
        s.P += h / 6 * (k1.second + 2 * k2.second + 2 * k3.second + k4.second);
        s.P = (0.5 * (s.P + s.P.transpose())).eval();
    }
    if (!s.x.allFinite() || !s.P.allFinite()) throw std::runtime_error("Non-finite prediction");
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(s.P);
    if (eig.info() != Eigen::Success || eig.eigenvalues().minCoeff() < -1e-10) {
        throw std::runtime_error("Prediction covariance lost positive semidefiniteness");
    }
}

inline void correct_axis(AxisState &s, double y, double R, double threshold) {
    if (!std::isfinite(y) || !std::isfinite(R) || R <= 0) {
        throw std::invalid_argument("Invalid visual measurement");
    }
    const double residual = y - s.x(0);
    const double S = s.P(0, 0) + R;
    if (!std::isfinite(S) || S <= 0) throw std::runtime_error("Invalid innovation covariance");
    if (threshold > 0 && residual * residual / S > threshold) return;
    const Eigen::Vector2d K = s.P.col(0) / S;
    Eigen::Matrix2d M = Eigen::Matrix2d::Identity();
    M.col(0) -= K;
    s.x += K * residual;
    s.P = M * s.P * M.transpose() + R * K * K.transpose();  // Joseph form
    s.P = (0.5 * (s.P + s.P.transpose())).eval();
}

struct Estimate {
    double time = 0.0;
    std::array<AxisState, 2> axes;
};

enum class FrameResult { processed, wait_for_input, discarded };

class History {
public:
    explicit History(Parameters parameters) : p_(parameters) {
        for (double value : {p_.g, p_.l, p_.q_omega, p_.max_step, p_.initial_rate_std,
                             p_.nis_threshold, p_.vision_std, p_.time_std, p_.history_sec,
                             p_.max_input_gap, p_.max_visual_gap}) {
            if (!std::isfinite(value)) throw std::invalid_argument("Non-finite EKF parameter");
        }
        if (p_.g <= 0 || p_.l <= 0 || p_.q_omega < 0 || p_.max_step <= 0 ||
            p_.initial_rate_std <= 0 || p_.vision_std <= 0 || p_.time_std < 0 ||
            p_.max_input_gap <= 0 || p_.max_visual_gap <= 0 ||
            p_.history_sec <= p_.max_visual_gap || p_.max_inputs < 4) {
            throw std::invalid_argument("Invalid EKF parameters");
        }
    }

    void reset() {
        inputs_.clear();
        initialized_ = false;
    }

    double anchor_time() const { return initialized_ ? anchor_.time : -1.0; }
    double latest_input_time() const { return inputs_.empty() ? -1.0 : inputs_.back().time; }

    void add_input(double time, double east, double north) {
        if (!std::isfinite(time) || !std::isfinite(east) || !std::isfinite(north) ||
            (!inputs_.empty() && time <= inputs_.back().time)) return;
        inputs_.push_back({time, {east, north}});
        while (inputs_.size() > p_.max_inputs ||
               (inputs_.size() > 1 && inputs_[1].time < time - p_.history_sec)) {
            inputs_.pop_front();
        }
        if (initialized_ && (anchor_.time < inputs_.front().time || time - anchor_.time > p_.history_sec)) {
            initialized_ = false;
        }
    }

    FrameResult add_vision(double time, double east, double north) {
        if (!std::isfinite(time) || !std::isfinite(east) || !std::isfinite(north) ||
            (initialized_ && time <= anchor_.time + 1e-10)) return FrameResult::discarded;
        if (inputs_.empty() || time > inputs_.back().time) return FrameResult::wait_for_input;
        if (time < inputs_.front().time) return FrameResult::discarded;
        const std::array<double, 2> measurements{east, north};

        Estimate next;
        if (!initialized_ || time - anchor_.time > p_.max_visual_gap) {
            next.time = time;
            for (std::size_t i = 0; i < next.axes.size(); ++i) {
                next.axes[i].x << measurements[i], 0.0;
                next.axes[i].P = Eigen::Vector2d(p_.vision_std * p_.vision_std,
                    p_.initial_rate_std * p_.initial_rate_std).asDiagonal();
            }
        } else {
            next = propagate(time);
            for (std::size_t i = 0; i < next.axes.size(); ++i) {
                const double rate_uncertainty = next.axes[i].x(1) * p_.time_std;
                const double R = p_.vision_std * p_.vision_std + rate_uncertainty * rate_uncertainty;
                correct_axis(next.axes[i], measurements[i], R, p_.nis_threshold);
            }
        }
        anchor_ = next;
        initialized_ = true;
        return FrameResult::processed;
    }

    Estimate estimate_at(double time) const { return propagate(time); }

private:
    struct Input {
        double time;
        std::array<double, 2> acceleration;
    };

    Estimate propagate(double target) const {
        if (!initialized_ || !std::isfinite(target) || target < anchor_.time) {
            throw std::invalid_argument("EKF prediction needs a valid historical state");
        }
        auto next = anchor_;
        auto following = std::upper_bound(inputs_.begin(), inputs_.end(), next.time,
            [](double time, const Input &sample) { return time < sample.time; });
        if (following == inputs_.begin()) throw std::runtime_error("EKF missing preceding acceleration");

        while (next.time < target) {
            const auto &input = *std::prev(following);
            const double end = following == inputs_.end() ? target : std::min(target, following->time);
            if (end - input.time > p_.max_input_gap + 1e-9) {
                throw std::runtime_error("EKF historical acceleration gap exceeds limit");
            }
            for (std::size_t i = 0; i < next.axes.size(); ++i) {
                predict_axis(next.axes[i], input.acceleration[i], end - next.time, p_);
            }
            next.time = end;
            if (following != inputs_.end() && next.time == following->time) ++following;
        }
        // Publishing projects a copy. Only a new frame commits a historical state.
        return next;
    }

    Parameters p_;
    std::deque<Input> inputs_;
    Estimate anchor_;
    bool initialized_ = false;
};

}  // namespace slung_ctrl::ekf2
