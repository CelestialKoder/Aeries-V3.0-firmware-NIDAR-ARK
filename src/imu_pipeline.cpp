#include "imu_pipeline.hpp"
#include <cmath>

namespace imu32 {
namespace {
using F = vega::Float32;
bool finite(Vec3 v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
bool positive(float f) { return f > 0 && std::isfinite(f); }
bool nonnegative(float f) { return f >= 0 && std::isfinite(f); }
bool scalesOK(Vec3 v) { return positive(v.x) && positive(v.y) && positive(v.z); }
bool identity(Vec3 offset, Vec3 scale) {
    return offset.x == 0 && offset.y == 0 && offset.z == 0 &&
           scale.x == 1 && scale.y == 1 && scale.z == 1;
}
Vec3 calibrate(Vec3 v, Vec3 offset, Vec3 scale) {
    return {((F(v.x) - offset.x) * scale.x).toFloat(),
            ((F(v.y) - offset.y) * scale.y).toFloat(),
            ((F(v.z) - offset.z) * scale.z).toFloat()};
}
float tau(float hz) { return hz > 0 ? (F(0.1591549431f) / hz).toFloat() : 0.0f; }
float seconds(uint32_t us) { return (F(static_cast<float>(us)) * 1.0e-6f).toFloat(); }
float blend(float old, float target, F gain) { return (F(old) + gain*(F(target) - old)).toFloat(); }
F wrap(F x) {
    if (x.toFloat() >= 180.0f) return x - 360.0f;
    if (x.toFloat() < -180.0f) return x + 360.0f;
    return x;
}
}

Pipeline::Pipeline(const Config& c)
    : cfg_(c), attitude_(c.kp, c.ki, c.accelTolerance, c.biasLimitRadS) {
    const Calibration& k = c.calibration;
    plainGyro_ = identity(k.gyroOffsetRadS, k.gyroScale);
    plainAccel_ = identity(k.accelOffsetMS2, k.accelScale);
    gyroPole_.tau = tau(c.gyroCutoffHz);
    eulerPole_.tau = tau(c.eulerCutoffHz);
    configOK_ = finite(k.gyroOffsetRadS) && finite(k.accelOffsetMS2) &&
                scalesOK(k.gyroScale) && scalesOK(k.accelScale) &&
                nonnegative(c.gyroCutoffHz) && nonnegative(c.eulerCutoffHz) &&
                std::isfinite(gyroPole_.tau) && std::isfinite(eulerPole_.tau) &&
                nonnegative(c.kp) && nonnegative(c.ki) && nonnegative(c.biasLimitRadS) &&
                c.accelTolerance > 0 && c.accelTolerance < 1 &&
                positive(c.gyroAxisLimitRadS) && positive(c.alignRateLimitRadS) &&
                c.maxIntervalUs > 0 && c.maxIntervalUs < UINT32_C(0x80000000) &&
                c.eulerPeriodUs < UINT32_C(0x80000000);
    if (!configOK_) out_.status = Status::BadConfig;
}

float Pipeline::coefficient(Pole& p, uint32_t us, float dt) {
    if (p.tau == 0) return 1.0f;
    if (us != p.interval) {
        p.gain = (F(dt) / (F(p.tau) + dt)).toFloat();
        p.interval = us;
    }
    return p.gain;
}

void Pipeline::capture(const Sample& s, Vec3& a) {
    out_.sampleUs = s.timeUs;
    out_.rawGyroRadS = s.gyroRadS;
    out_.rawAccelMS2 = s.accelMS2;
    out_.accelUsed = out_.eulerUpdated = out_.filterValid = false;
    out_.gyroValid = s.gyroOK && finite(s.gyroRadS);
    out_.accelValid = s.accelOK && finite(s.accelMS2);
    const Calibration& k = cfg_.calibration;
    out_.calibratedGyroRadS = {};
    a = {};
    if (out_.gyroValid) {
        const Vec3 g = plainGyro_ ? s.gyroRadS : calibrate(s.gyroRadS, k.gyroOffsetRadS, k.gyroScale);
        out_.calibratedGyroRadS = g;
        out_.gyroValid = finite(g) && std::fabs(g.x) <= cfg_.gyroAxisLimitRadS &&
                         std::fabs(g.y) <= cfg_.gyroAxisLimitRadS && std::fabs(g.z) <= cfg_.gyroAxisLimitRadS;
    }
    if (out_.accelValid) {
        a = plainAccel_ ? s.accelMS2 : calibrate(s.accelMS2, k.accelOffsetMS2, k.accelScale);
        out_.accelValid = finite(a);
        if (!out_.accelValid) a = {};
    }
    out_.calibratedAccelMS2 = a;
}

Status Pipeline::finish(Status status) {
    out_.status = status;
    out_.filterValid = status == Status::Updated || status == Status::GyroOnly;
    return status;
}

Status Pipeline::align(const Sample& stationary) {
    aligned_ = false;
    out_ = Output{};
    Vec3 a{};
    capture(stationary, a);
    if (!configOK_) return finish(Status::BadConfig);
    if (!out_.gyroValid) return finish(Status::InvalidGyro);
    const Vec3 g = out_.calibratedGyroRadS;
    const F speed2 = F(g.x)*g.x + F(g.y)*g.y + F(g.z)*g.z;
    if (!out_.accelValid || speed2.toFloat() > (F(cfg_.alignRateLimitRadS)*cfg_.alignRateLimitRadS).toFloat() ||
        !attitude_.initialize(a)) return finish(Status::BadAlignment);
    aligned_ = true;
    out_.filteredGyroRadS = g;
    out_.accelUsed = true;
    out_.quaternion = attitude_.quaternion();
    out_.attitudeUs = stationary.timeUs;
    publishEuler(stationary.timeUs, true);
    return finish(Status::Updated);
}

Status Pipeline::update(const Sample& s) {
    Vec3 a{};
    capture(s, a);
    if (!configOK_) return finish(Status::BadConfig);
    if (!aligned_) return finish(Status::NeedAlignment);
    const uint32_t interval = s.timeUs - out_.attitudeUs;
    if (interval == 0 || interval >= UINT32_C(0x80000000)) return finish(Status::OldTime);
    if (interval > cfg_.maxIntervalUs) {
        aligned_ = false;
        return finish(Status::Gap);
    }
    if (!out_.gyroValid) return finish(Status::InvalidGyro);
    const float dt = seconds(interval);
    const float gain = coefficient(gyroPole_, interval, dt);
    const Vec3 old = out_.filteredGyroRadS, g = out_.calibratedGyroRadS;
    const Vec3 filtered = gain == 1.0f ? g : Vec3{blend(old.x, g.x, gain),
                                                   blend(old.y, g.y, gain), blend(old.z, g.z, gain)};
    if (!attitude_.update(filtered, a, dt)) {
        aligned_ = false;
        return finish(Status::NumericFault);
    }
    out_.filteredGyroRadS = filtered;
    out_.quaternion = attitude_.quaternion();
    out_.attitudeUs = s.timeUs;
    out_.accelUsed = attitude_.accelUsed();
    if (uint32_t(s.timeUs - out_.eulerUs) >= cfg_.eulerPeriodUs) publishEuler(s.timeUs, false);
    return finish(out_.accelUsed ? Status::Updated : Status::GyroOnly);
}

void Pipeline::publishEuler(uint32_t timeUs, bool seed) {
    const EulerDeg raw = attitude_.eulerDeg();
    out_.rawEulerDeg = raw;
    if (seed) {
        out_.smoothedEulerDeg = {wrap(raw.roll).toFloat(), raw.pitch, wrap(raw.yaw).toFloat()};
        out_.continuousSmoothedYawDeg = out_.smoothedEulerDeg.yaw;
    } else {
        const uint32_t us = timeUs - out_.eulerUs;
        const float gain = coefficient(eulerPole_, us, seconds(us));
        const EulerDeg old = out_.smoothedEulerDeg;
        const F yawStep = F(gain) * wrap(F(raw.yaw) - old.yaw);
        out_.continuousSmoothedYawDeg = (F(out_.continuousSmoothedYawDeg) + yawStep).toFloat();
        if (gain == 1.0f) {
            out_.smoothedEulerDeg = {wrap(raw.roll).toFloat(), raw.pitch, wrap(raw.yaw).toFloat()};
        } else {
            out_.smoothedEulerDeg = {
                wrap(F(old.roll) + gain * wrap(F(raw.roll) - old.roll)).toFloat(),
                blend(old.pitch, raw.pitch, gain), wrap(F(old.yaw) + yawStep).toFloat()
            };
        }
    }
    out_.eulerUs = timeUs;
    out_.eulerUpdated = true;
}

bool Pipeline::fresh(uint32_t nowUs) const {
    return aligned_ && out_.filterValid && uint32_t(nowUs - out_.attitudeUs) <= cfg_.maxIntervalUs;
}
}
