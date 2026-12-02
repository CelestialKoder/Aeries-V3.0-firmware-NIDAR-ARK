#include "nav_fusion.hpp"
#include <cmath>

namespace nav32 {
namespace {
using F = vega::Float32;
using V = imu32::Vec3;
constexpr uint32_t halfRange = UINT32_C(0x80000000);
bool positive(float x) { return x > 0 && std::isfinite(x); }
bool finite(V a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }
F seconds(uint32_t us) { return F(static_cast<float>(us)) * 1.0e-6f; }
F square(F x) { return x * x; }
void integrate(float& p, float& v, F acc, F dt) {
    const F dv = acc * dt;
    p = (F(p) + (F(v) + 0.5f * dv) * dt).toFloat();
    v = (F(v) + dv).toFloat();
}
F innovation(float position, float velocity, float measurement, F lag) {
    return F(measurement) - (F(position) - F(velocity) * lag);
}
struct Gains { F alpha, betaOverDt; };
Gains gains(F dt, float tau) {
    const F k = dt / (dt + tau);
    return {k * (2.0f - k), k * k / dt};
}
void apply(float& p, float& v, F error, const Gains& k, F lag) {
    const F dv = k.betaOverDt * error;
    p = (F(p) + k.alpha * error + lag * dv).toFloat();
    v = (F(v) + dv).toFloat();
}
}

Fusion::Fusion(const Config& c) : cfg_(c) {
    configOK_ = positive(c.gravityMS2) && positive(c.verticalTimeS) && positive(c.maxVAccM) &&
                positive(c.maxSpecificForceMS2) && positive(c.innovationFloorM) &&
                positive(c.accuracyMultiplier) && c.maxImuGapUs > 0 && c.maxImuGapUs < halfRange &&
                c.maxCoastUs >= c.maxImuGapUs && c.maxCoastUs < halfRange &&
                c.maxGnssLagUs <= c.maxCoastUs && (!c.enableHorizontalFusion ||
                (positive(c.horizontalTimeS) && positive(c.maxHAccM)));
}

bool Fusion::setGravityFromStationaryMean(V a) {
    if (!configOK_ || state_.valid || !finite(a)) return false;
    const float magnitude = std::sqrt((square(a.x) + square(a.y) + square(a.z)).toFloat());
    if (!(magnitude >= 9.5f && magnitude <= 10.1f)) return false;
    cfg_.gravityMS2 = magnitude;
    return true;
}

bool Fusion::setHeadingOffsetDeg(float deg) {
    if (!std::isfinite(deg) || deg < -360 || deg > 360) return false;
    const float rad = (F(deg) * 0.01745329252f).toFloat();
    headingCos_ = std::cos(rad);
    headingSin_ = std::sin(rad);
    headingKnown_ = true;
    return true;
}

bool Fusion::quality(const gnss32::Fix& f) const {
    if (!f.valid3D || !positive(f.verticalAccuracyM) || f.verticalAccuracyM > cfg_.maxVAccM) return false;
    return !cfg_.enableHorizontalFusion || (positive(f.horizontalAccuracyM) &&
           f.horizontalAccuracyM <= cfg_.maxHAccM && f.latitudeE7 >= -850000000 &&
           f.latitudeE7 <= 850000000 && f.longitudeE7 >= -1800000000 && f.longitudeE7 <= 1800000000);
}

Status Fusion::start(const gnss32::Fix& fix, uint32_t epoch, V velocity) {
    if (!configOK_) return Status::BadConfig;
    if (cfg_.enableHorizontalFusion && !headingKnown_) return Status::NeedHeading;
    if (!cfg_.enableHorizontalFusion) velocity.x = velocity.y = 0;
    if (!quality(fix) || !finite(velocity)) return Status::BadFix;
    if (cfg_.enableHorizontalFusion) frame_.setOrigin(fix);
    state_ = Estimate{};
    state_.originAltitudeMm = fix.altitudeMm;
    state_.epochUs = state_.lastFixUs = epoch;
    state_.velocityEnuMps = velocity;
    state_.valid = true;
    state_.horizontalFused = cfg_.enableHorizontalFusion;
    return Status::Started;
}

Status Fusion::startAtRest(const gnss32::Fix& fix, uint32_t fixEpochUs, uint32_t nowUs) {
    if (!configOK_) return Status::BadConfig;
    const uint32_t age = nowUs - fixEpochUs;
    if (age >= halfRange) return Status::FutureFix;
    if (age > cfg_.maxGnssLagUs) return Status::LateFix;
    const Status result = start(fix, fixEpochUs);
    if (result == Status::Started) state_.epochUs = nowUs;
    return result;
}

Status Fusion::predict(const imu32::Output& imu) {
    if (!state_.valid) return Status::NeedStart;
    if (!imu.filterValid || !imu.accelValid || imu.sampleUs != imu.attitudeUs) return Status::BadImu;
    const uint32_t us = imu.attitudeUs - state_.epochUs;
    if (us == 0 || us >= halfRange) return Status::OldTime;
    if (us > cfg_.maxImuGapUs || uint32_t(imu.attitudeUs - state_.lastFixUs) > cfg_.maxCoastUs) {
        state_.valid = false;
        return us > cfg_.maxImuGapUs ? Status::Gap : Status::CoastExpired;
    }
    const V a = imu.calibratedAccelMS2;
    if (!finite(a) || (square(a.x) + square(a.y) + square(a.z)).toFloat() >
                       square(cfg_.maxSpecificForceMS2).toFloat()) return Status::BadImu;
    const F w = imu.quaternion.w, x = imu.quaternion.x, y = imu.quaternion.y, z = imu.quaternion.z;
    const float q2 = (w*w + x*x + y*y + z*z).toFloat();
    if (!(q2 >= 0.999f && q2 <= 1.001f)) return Status::BadImu;
    const F dt = seconds(us);
    const F up = (2.0f*(x*z - w*y))*a.x + (2.0f*(y*z + w*x))*a.y +
                 (1.0f - 2.0f*(x*x + y*y))*a.z - cfg_.gravityMS2;
    V p = state_.positionEnuM, v = state_.velocityEnuMps;
    integrate(p.z, v.z, up, dt);
    if (cfg_.enableHorizontalFusion) {
        const F wx = (1.0f - 2.0f*(y*y + z*z))*a.x + (2.0f*(x*y - w*z))*a.y + (2.0f*(x*z + w*y))*a.z;
        const F wy = (2.0f*(x*y + w*z))*a.x + (1.0f - 2.0f*(x*x + z*z))*a.y + (2.0f*(y*z - w*x))*a.z;
        integrate(p.x, v.x, headingCos_*wx - headingSin_*wy, dt);
        integrate(p.y, v.y, headingSin_*wx + headingCos_*wy, dt);
    }
    if (!finite(p) || !finite(v)) return Status::BadImu;
    state_.positionEnuM = p;
    state_.velocityEnuMps = v;
    state_.epochUs = imu.attitudeUs;
    return Status::Predicted;
}

Status Fusion::correct(const gnss32::Fix& f, uint32_t epoch) {
    if (!state_.valid) return Status::NeedStart;
    if (!quality(f)) return Status::BadFix;
    const uint32_t interval = epoch - state_.lastFixUs;
    if (interval == 0 || interval >= halfRange) return Status::OldTime;
    const uint32_t age = state_.epochUs - epoch;
    if (age >= halfRange) return Status::FutureFix;
    if (age > cfg_.maxGnssLagUs) return Status::LateFix;
    const F lag = seconds(age), dt = seconds(interval);
    V p = state_.positionEnuM, v = state_.velocityEnuMps;
    const float altitude = (F(static_cast<float>(int64_t(f.altitudeMm) - state_.originAltitudeMm)) * 0.001f).toFloat();
    const F uz = innovation(p.z, v.z, altitude, lag);
    const F limitV = cfg_.innovationFloorM + F(cfg_.accuracyMultiplier) * f.verticalAccuracyM;
    if (std::fabs(uz.toFloat()) > limitV.toFloat()) return Status::Outlier;
    if (cfg_.enableHorizontalFusion) {
        const V measured = frame_.project(f);
        if ((square(measured.x) + square(measured.y)).toFloat() > 25000000.0f) return Status::OutsideLocalFrame;
        const F ex = innovation(p.x, v.x, measured.x, lag), ey = innovation(p.y, v.y, measured.y, lag);
        const F limitH = cfg_.innovationFloorM + F(cfg_.accuracyMultiplier)*f.horizontalAccuracyM;
        if ((ex*ex + ey*ey).toFloat() > square(limitH).toFloat()) return Status::Outlier;
        const Gains k = gains(dt, cfg_.horizontalTimeS);
        apply(p.x, v.x, ex, k, lag);
        apply(p.y, v.y, ey, k, lag);
    }
    apply(p.z, v.z, uz, gains(dt, cfg_.verticalTimeS), lag);
    if (!finite(p) || !finite(v)) return Status::BadFix;
    state_.positionEnuM = p;
    state_.velocityEnuMps = v;
    state_.lastFixUs = epoch;
    return Status::Corrected;
}

bool Fusion::fresh(uint32_t now) const {
    return state_.valid && uint32_t(now - state_.epochUs) <= cfg_.maxImuGapUs &&
           uint32_t(now - state_.lastFixUs) <= cfg_.maxCoastUs;
}
}
