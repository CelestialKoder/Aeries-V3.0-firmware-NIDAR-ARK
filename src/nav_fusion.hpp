#ifndef NIDAR_NAV_FUSION_HPP
#define NIDAR_NAV_FUSION_HPP

#include "gnss_filter.hpp"
#include "imu_pipeline.hpp"

namespace nav32 {
struct Config {
    bool enableHorizontalFusion = true;
    float gravityMS2 = 9.80665f;
    float horizontalTimeS = 1.5f, verticalTimeS = 1.5f;
    float maxHAccM = 10.0f, maxVAccM = 20.0f;
    float innovationFloorM = 5.0f, accuracyMultiplier = 4.0f;
    float maxSpecificForceMS2 = 100.0f;
    uint32_t maxImuGapUs = 20000, maxGnssLagUs = 250000, maxCoastUs = 3000000;
};
enum class Status : uint8_t {
    Started, Predicted, Corrected, NeedStart, NeedHeading, BadConfig, BadImu,
    BadFix, Outlier, OutsideLocalFrame, OldTime, FutureFix, LateFix, Gap, CoastExpired
};
struct Estimate {
    imu32::Vec3 positionEnuM{}, velocityEnuMps{};
    int32_t originAltitudeMm = 0;
    uint32_t epochUs = 0, lastFixUs = 0;
    bool valid = false, horizontalFused = false;
};

class Fusion {
public:
    explicit Fusion(const Config& config = Config{});
    // Before start: pass the mean calibrated specific force over a verified still interval.
    bool setGravityFromStationaryMean(imu32::Vec3 meanAccelMS2);
    // Rotation from the Mahony world frame to ENU, positive east toward north.
    // Zero is a valid *explicit* alignment. Update if an independent heading is available.
    bool setHeadingOffsetDeg(float degrees);
    // GNSS epochUs is measurement time on the SAME clock as attitudeUs, not packet arrival.
    // start establishes a new origin. Default initial velocity is suitable for a stationary start.
    Status start(const gnss32::Fix& fix, uint32_t epochUs,
                 imu32::Vec3 initialVelocityEnuMps = imu32::Vec3{0, 0, 0});
    // For a delayed first fix only if stationary throughout [fixEpochUs, nowUs].
    Status startAtRest(const gnss32::Fix& fix, uint32_t fixEpochUs, uint32_t nowUs);
    Status predict(const imu32::Output& imu);
    Status correct(const gnss32::Fix& fix, uint32_t epochUs);
    const Estimate& output() const { return state_; }
    bool fresh(uint32_t nowUs) const;
private:
    bool quality(const gnss32::Fix& fix) const;
    Config cfg_;
    gnss32::LocalProjection frame_{};
    Estimate state_{};
    float headingCos_ = 1, headingSin_ = 0;
    bool configOK_ = false, headingKnown_ = false;
};
}
#endif
