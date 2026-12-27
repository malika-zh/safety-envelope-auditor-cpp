#pragma once
#include <Eigen/Dense>
#include <vector>

namespace safety_audit {

struct AuditParams {
    double dt = 0.01;
    double horizon_s = 6.0;
    double wall_x = 10.0;        // Граница препятствия по X
    double max_accel = 8.0;       // Насыщение приводов
    double kp = 2.2;
    double kd = 2.6;
    double sensor_delay_s = 0.0;  // Задержка измерений
    double imu_drift = 0.0;       // Дрейф скорости/оценки
    bool use_safety_envelope = false;
};

struct AuditResult {
    double min_clearance = 0.0;
    double max_speed = 0.0;
    int violations = 0;
    bool collided = false;
};

AuditResult run_episode(const AuditParams& params);

} // namespace safety_audit