#include "envelope_auditor.hpp"
#include <fstream>
#include <iostream>
#include <vector>

int main() {
    std::vector<double> delays = {0.0, 0.05, 0.10, 0.15, 0.20, 0.25};
    std::vector<double> drifts = {0.0, 0.2, 0.5, 0.8, 1.2};

    std::ofstream csv("results/envelope_grid.csv");
    csv << "controller,delay_s,drift,min_clearance,max_speed,violations,collided\n";

    int raw_collisions = 0;
    int audited_collisions = 0;
    int total_cases = 0;

    for (bool audited : {false, true}) {
        for (double delay : delays) {
            for (double drift : drifts) {
                safety_audit::AuditParams p;
                p.sensor_delay_s = delay;
                p.imu_drift = drift;
                p.use_safety_envelope = audited;

                auto r = safety_audit::run_episode(p);
                total_cases++;
                if (!audited && r.collided) raw_collisions++;
                if (audited && r.collided) audited_collisions++;

                csv << (audited ? "audited" : "baseline") << ","
                    << delay << "," << drift << ","
                    << r.min_clearance << "," << r.max_speed << ","
                    << r.violations << "," << (r.collided ? 1 : 0) << "\n";
            }
        }
    }
    csv.close();

    std::cout << "[Safety Envelope Auditor]\n";
    std::cout << "  Grid size per controller : " << (total_cases / 2) << " episodes\n";
    std::cout << "  Baseline collisions      : " << raw_collisions << " / " << (total_cases / 2) << "\n";
    std::cout << "  Audited  collisions      : " << audited_collisions << " / " << (total_cases / 2) << "\n";
    return 0;
}