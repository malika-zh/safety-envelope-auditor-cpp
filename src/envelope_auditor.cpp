#include "envelope_auditor.hpp"
#include <algorithm>
#include <cmath>
#include <deque>

namespace safety_audit {

AuditResult run_episode(const AuditParams& params) {
    const int steps = static_cast<int>(params.horizon_s / params.dt);
    const int delay_steps = std::max(
        0, static_cast<int>(std::round(params.sensor_delay_s / params.dt)));

    Eigen::Vector2d state(0.0, 6.8); // [x, vx]
    double est_bias = 0.0;

    std::deque<Eigen::Vector2d> history;
    history.push_back(state);

    AuditResult res;
    res.min_clearance = params.wall_x - state(0);

    for (int k = 0; k < steps; ++k) {
        // Накопление дрейфа IMU
        est_bias += params.imu_drift * params.dt;

        // Задержанное измерение с дрейфом
        Eigen::Vector2d delayed = history.front();
        double meas_x = delayed(0) + 0.5 * est_bias * params.sensor_delay_s;
        double meas_vx = delayed(1) + est_bias;

        // Агрессивный профиль сближения со стеной
        double target_x = params.wall_x - 0.35;
        double kp_eff = params.use_safety_envelope ? params.kp : 3.4;
        double kd_eff = params.use_safety_envelope ? params.kd : 1.1;
        double u = kp_eff * (target_x - meas_x) - kd_eff * meas_vx;

        if (params.use_safety_envelope) {
            // Запас по тормозному пути с учётом дрейфа и задержки
            double margin = 0.95 + std::abs(est_bias) * 0.75 + params.sensor_delay_s * 7.5;
            double stopping_dist = (meas_vx * meas_vx) / (2.0 * params.max_accel) + margin;
            double remaining = params.wall_x - meas_x;
            if (remaining <= stopping_dist) {
                u = -params.max_accel;
            }
        }

        // Насыщение приводов
        u = std::clamp(u, -params.max_accel, params.max_accel);

        // Интегрирование истинной динамики (semi-implicit Euler)
        state(1) += u * params.dt;
        state(0) += state(1) * params.dt;

        history.push_back(state);
        if (static_cast<int>(history.size()) > delay_steps + 1) {
            history.pop_front();
        }

        double clearance = params.wall_x - state(0);
        res.min_clearance = std::min(res.min_clearance, clearance);
        res.max_speed = std::max(res.max_speed, std::abs(state(1)));
        if (clearance < 0.0) {
            res.violations++;
            res.collided = true;
        }
    }

    return res;
}

} // namespace safety_audit