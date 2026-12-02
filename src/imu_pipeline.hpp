#ifndef NIDAR_IMU_PIPELINE_HPP
#define NIDAR_IMU_PIPELINE_HPP

#include <stdint.h>
#include "mahony_imu_softfloat.hpp"

namespace imu32 {
using Vec3 = mahony32::Vec3;
using Quaternion = mahony32::Quaternion;
using EulerDeg = mahony32::EulerDeg;

// Driver supplies fresh samples in a common right-handed body frame, SI units.
// With a level stationary IMU and body z pointing up, accel.z is +9.80665.
struct Sample {
    uint32_t timeUs;
    Vec3 gyroRadS, accelMS2;
    bool gyroOK, accelOK;
};
struct Calibration {
    Vec3 gyroOffsetRadS{}, accelOffsetMS2{};
    Vec3 gyroScale{1, 1, 1}, accelScale{1, 1, 1};
};
struct Config {
    Calibration calibration{};
    float gyroCutoffHz = 90.0f, eulerCutoffHz = 25.0f; // 0 bypasses that LPF
    float kp = 2.0f, ki = 0.05f, biasLimitRadS = 0.35f;
    float accelTolerance = 0.15f; // fraction of g
    float gyroAxisLimitRadS = 35.0f, alignRateLimitRadS = 0.20f;
    uint32_t maxIntervalUs = 20000, eulerPeriodUs = 5000; // 0 period: every sample
};
enum class Status : uint8_t {
    NeedAlignment, BadConfig, BadAlignment, InvalidGyro, OldTime,
    Gap, NumericFault, Updated, GyroOnly
};
struct Output {
    Vec3 rawGyroRadS{}, rawAccelMS2{}, calibratedGyroRadS{}, filteredGyroRadS{};
    Quaternion quaternion{1, 0, 0, 0};
    EulerDeg rawEulerDeg{}, smoothedEulerDeg{};
    float continuousSmoothedYawDeg = 0.0f;
    uint32_t sampleUs = 0, attitudeUs = 0, eulerUs = 0;
    Status status = Status::NeedAlignment;
    bool gyroValid = false, accelValid = false, accelUsed = false;
    bool filterValid = false, eulerUpdated = false;
    Vec3 calibratedAccelMS2{};
};

class Pipeline {
public:
    explicit Pipeline(const Config& config = Config{});
    // Call at rest, ideally with a stationary mean and the last acquisition time.
    // gyroOffsetRadS is subtracted before filtering; alignment does not learn it.
    Status align(const Sample& stationary);
    Status update(const Sample& sample);
    const Output& output() const { return out_; }
    bool aligned() const { return aligned_; }
    bool fresh(uint32_t nowUs) const;
private:
    struct Pole { float tau = 0, gain = 1; uint32_t interval = 0; };
    static float coefficient(Pole& p, uint32_t us, float seconds);
    void capture(const Sample& s, Vec3& accel);
    void publishEuler(uint32_t timeUs, bool seed);
    Status finish(Status s);
    Config cfg_;
    mahony32::MahonyIMU attitude_;
    Output out_{};
    Pole gyroPole_{}, eulerPole_{};
    bool configOK_ = false, aligned_ = false, plainGyro_ = false, plainAccel_ = false;
};
}
#endif
