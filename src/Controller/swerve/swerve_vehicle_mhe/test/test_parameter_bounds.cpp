#include "../src/parameter_bounds.hpp"
#include <gtest/gtest.h>

namespace swerve_mhe {

TEST(ParameterBounds, SteerInertiaAtLowerLimit) {
    const auto bounds = parameter_bounds({}, 15);
    constexpr double value = 9.999999991611554e-6;  // 平地右移记录 122221，6.72 s
    EXPECT_FALSE(bounds.contains(value));
    EXPECT_DOUBLE_EQ(bounds.project(value, model::scale[15]), 1e-5);
    EXPECT_FALSE(bounds.contains(bounds.project(0, model::scale[15])));

    SwerveVehicleMhe::Config cfg;
    cfg.motor_prior.steer_eff_inertia[0] = value;
    SwerveVehicleMhe mhe(cfg);
    EXPECT_FALSE(mhe.initialization_error().empty());
}

TEST(ParameterBounds, ProjectionUsesSolverScale) {
    for (int i = 0; i < SwerveVehicleMhe::kParameterSize; ++i) {
        SCOPED_TRACE(i);
        const auto bounds = parameter_bounds({}, i);
        const double scale = model::scale[i];
        const double tolerance = SwerveVehicleEstimate::inequality_tolerance * scale;
        EXPECT_DOUBLE_EQ(bounds.project(bounds.lower - tolerance / 2, scale), bounds.lower);
        EXPECT_DOUBLE_EQ(bounds.project(bounds.upper + tolerance / 2, scale), bounds.upper);
        EXPECT_FALSE(bounds.contains(bounds.project(bounds.lower - 2 * tolerance, scale)));
        EXPECT_FALSE(bounds.contains(bounds.project(bounds.upper + 2 * tolerance, scale)));
        const double middle = (bounds.lower + bounds.upper) / 2;
        EXPECT_DOUBLE_EQ(bounds.project(middle, scale), middle);
    }
}

}  // namespace swerve_mhe
