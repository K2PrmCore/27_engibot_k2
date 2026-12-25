#include "swerve_vehicle_mhe/swerve_vehicle_mhe.hpp"
#include <chrono>
#include <cstdio>
#include <thread>

using namespace swerve_mhe;
int main(int argc, char** argv) {
    double period_ms = argc > 1 ? atof(argv[1]) : 16.0;
    SwerveVehicleMhe::Config cfg;
    if (argc > 2) cfg.max_gap_s = atof(argv[2]);
    SwerveVehicleMhe mhe(cfg);
    if (!mhe.initialization_error().empty()) {
        std::printf("init error: %s\n", mhe.initialization_error().c_str());
        return 1;
    }
    mhe.reset();
    auto t0 = std::chrono::steady_clock::now();
    double next = 0;
    int n = 0, valid = 0, got = 0;
    double max_solve = 0, sum_solve = 0;
    int solve_n = 0;
    for (int i = 0; i < 900; ++i) {
        auto now = std::chrono::steady_clock::now();
        auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(now - t0).count();
        SwerveVehicleMhe::Sample s;
        s.stamp_ns = stamp;
        s.dt = period_ms * 1e-3;
        s.generation = 1;
        s.torque_valid = true;
        s.feedback.gyro_wz = 0.0;
        for (int k = 0; k < 4; ++k) {
            s.drive_torque[k] = 0.01; s.steer_torque[k] = 0.02;
            s.feedback.drive_omega[k] = 0.0;
            s.feedback.steer_angle[k] = 0.0;
            s.feedback.steer_omega[k] = 0.0;
        }
        bool ok = mhe.submit(s);
        n += ok ? 1 : 0;
        std::this_thread::sleep_for(std::chrono::microseconds((int)(period_ms * 1000)));
        SwerveVehicleEstimate e;
        if (mhe.try_get(e)) got++;
        auto lat = mhe.latest();
        if (lat.solve_time_us > 0) {
            if (lat.sequence != 0 && (int)lat.sequence != solve_n) {
                solve_n = (int)lat.sequence;
                sum_solve += lat.solve_time_us;
                if (lat.solve_time_us > max_solve) max_solve = lat.solve_time_us;
                if (solve_n <= 6 || solve_n % 10 == 0 || lat.valid)
                    std::printf("seq=%d t=%.3f valid=%d solve_us=%.0f samples=%zu it=%d status=%d rms=%.4f\n",
                        solve_n, stamp * 1e-9, int(lat.valid), lat.solve_time_us, lat.samples,
                        lat.iterations, lat.solver_status, lat.measurement_rms);
            }
        }
        if (e.valid) valid++;
    }
    std::printf("DONE submit_ok=%d try_get_valid=%d solves=%d avg_solve_us=%.0f max_solve_us=%.0f has_valid=%d\n",
        n, got, solve_n, solve_n ? sum_solve / solve_n : 0.0, max_solve, int(mhe.has_valid_solution()));
    return 0;
}
