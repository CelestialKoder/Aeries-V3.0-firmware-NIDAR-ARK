#ifndef NIDAR_GNSS_FILTER_HPP
#define NIDAR_GNSS_FILTER_HPP

#include <cmath>
#include <stdint.h>
#include "mahony_imu_softfloat.hpp"
#include "vega_fpu32.h"

namespace gnss32 {

using Vec3 = mahony32::Vec3;

struct Fix {
    int32_t latitudeE7;
    int32_t longitudeE7;
    int32_t altitudeMm;
    uint32_t sampleMs;
    float horizontalAccuracyM;
    float verticalAccuracyM;
    bool valid3D;
};

struct Config {
    float smoothingTimeS = 1.2f;
    float maxHorizontalAccuracyM = 10.0f;
    float maxVerticalAccuracyM = 20.0f;
    float maxHorizontalSpeedMps = 60.0f;
    float maxVerticalSpeedMps = 20.0f;
    uint32_t maxGapMs = 2500;
};

enum class Status {
    Accepted, InvalidConfig, InvalidFix, LowAccuracy, OldTimestamp,
    Outlier, StaleTrack, OutsideLocalFrame
};

struct Estimate {
    Vec3 positionEnuM;
    Vec3 velocityEnuMps;
    uint32_t sampleMs;
    bool hasVelocity;
};

class LocalProjection {
    using F = vega::Float32;
public:
    void setOrigin(const Fix& fix) {
        origin_ = fix;
        const F radPerE7 = 1.745329252e-9f;
        const F latitude = F(static_cast<float>(fix.latitudeE7)) * radPerE7;
        const F s = std::sin(latitude.toFloat());
        const F c = std::cos(latitude.toFloat());
        const F d = 1.0f - 0.00669437999f * s * s;
        const F radius = F(6378137.0f) / std::sqrt(d.toFloat());
        eastPerE7_ = radius * c * radPerE7;
        northPerE7_ = radius * 0.99330562001f / d * radPerE7;
    }
    Vec3 project(const Fix& fix) const {
        int64_t lon = int64_t(fix.longitudeE7) - origin_.longitudeE7;
        if (lon > INT64_C(1800000000)) lon -= INT64_C(3600000000);
        if (lon < -INT64_C(1800000000)) lon += INT64_C(3600000000);
        const int64_t lat = int64_t(fix.latitudeE7) - origin_.latitudeE7;
        const int64_t alt = int64_t(fix.altitudeMm) - origin_.altitudeMm;
        return {(F(static_cast<float>(lon)) * eastPerE7_).toFloat(),
                (F(static_cast<float>(lat)) * northPerE7_).toFloat(),
                (F(static_cast<float>(alt)) * 0.001f).toFloat()};
    }
    const Fix& origin() const { return origin_; }
private:
    Fix origin_{};
    F eastPerE7_{}, northPerE7_{};
};

class Filter {
    using F = vega::Float32;
    struct V { F x, y, z; };

public:
    explicit Filter(Config config = Config{}) : cfg_(config) {}

    void reset() { *this = Filter(cfg_); }
    void restartTracking() { tracking_ = false; haveVelocity_ = false; }
    bool hasEstimate() const { return tracking_; }
    bool fresh(uint32_t nowMs) const {
        return tracking_ && uint32_t(nowMs - acceptedMs_) <= cfg_.maxGapMs;
    }
    bool origin(Fix& out) const {
        if (!haveOrigin_) return false;
        out = frame_.origin();
        return true;
    }
    bool estimate(Estimate& out) const {
        if (!tracking_) return false;
        out = {native(position_), native(velocity_), acceptedMs_, haveVelocity_};
        return true;
    }

    Status update(const Fix& fix) {
        if (!validConfig()) return Status::InvalidConfig;
        if (haveTime_) {
            const uint32_t elapsed = fix.sampleMs - seenMs_;
            if (elapsed == 0 || elapsed >= UINT32_C(0x80000000)) return Status::OldTimestamp;
        }
        haveTime_ = true;
        seenMs_ = fix.sampleMs;
        if (!fix.valid3D || fix.latitudeE7 < -900000000 || fix.latitudeE7 > 900000000 ||
            fix.longitudeE7 < -1800000000 || fix.longitudeE7 > 1800000000 ||
            !positive(fix.horizontalAccuracyM) || !positive(fix.verticalAccuracyM)) {
            return Status::InvalidFix;
        }
        if (fix.horizontalAccuracyM > cfg_.maxHorizontalAccuracyM ||
            fix.verticalAccuracyM > cfg_.maxVerticalAccuracyM) return Status::LowAccuracy;
        if (fix.latitudeE7 < -850000000 || fix.latitudeE7 > 850000000) return Status::OutsideLocalFrame;
        if (!haveOrigin_) { frame_.setOrigin(fix); haveOrigin_ = true; }
        const Vec3 local = frame_.project(fix);
        const V z{local.x, local.y, local.z};
        if ((z.x * z.x + z.y * z.y).toFloat() > 25000000.0f) return Status::OutsideLocalFrame;
        if (!tracking_) {
            position_ = z;
            velocity_ = {};
            tracking_ = true;
            haveVelocity_ = false;
        } else {
            const uint32_t elapsed = fix.sampleMs - acceptedMs_;
            if (elapsed > cfg_.maxGapMs) return Status::StaleTrack;
            const F dt = F(static_cast<float>(elapsed)) * 0.001f;
            const V step = subtract(z, lastMeasured_);
            const F limitH = cfg_.maxHorizontalSpeedMps * dt +
                             2.0f * (F(fix.horizontalAccuracyM) + lastHacc_);
            const F limitV = cfg_.maxVerticalSpeedMps * dt +
                             2.0f * (F(fix.verticalAccuracyM) + lastVacc_);
            if ((step.x * step.x + step.y * step.y).toFloat() > (limitH * limitH).toFloat() ||
                std::fabs(step.z.toFloat()) > limitV.toFloat()) return Status::Outlier;
            const F gain = dt / (F(cfg_.smoothingTimeS) + dt);
            const F alpha = gain * (2.0f - gain);
            const F betaOverDt = (gain * gain) / dt;
            const V predicted = add(position_, scale(velocity_, dt));
            const V residual = subtract(z, predicted);
            position_ = add(predicted, scale(residual, alpha));
            velocity_ = add(velocity_, scale(residual, betaOverDt));
            haveVelocity_ = true;
        }
        acceptedMs_ = fix.sampleMs;
        lastMeasured_ = z;
        lastHacc_ = fix.horizontalAccuracyM;
        lastVacc_ = fix.verticalAccuracyM;
        return Status::Accepted;
    }

private:
    static bool positive(float x) { return x > 0.0f && std::isfinite(x); }
    bool validConfig() const {
        return positive(cfg_.smoothingTimeS) && positive(cfg_.maxHorizontalAccuracyM) &&
               positive(cfg_.maxVerticalAccuracyM) && positive(cfg_.maxHorizontalSpeedMps) &&
               positive(cfg_.maxVerticalSpeedMps) && cfg_.maxGapMs > 0 &&
               cfg_.maxGapMs < UINT32_C(0x80000000);
    }
    static V add(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
    static V subtract(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
    static V scale(V a, F s) { return {a.x * s, a.y * s, a.z * s}; }
    static Vec3 native(V a) { return {a.x.toFloat(), a.y.toFloat(), a.z.toFloat()}; }

    Config cfg_;
    LocalProjection frame_{};
    bool haveOrigin_ = false, haveTime_ = false, tracking_ = false, haveVelocity_ = false;
    uint32_t seenMs_ = 0, acceptedMs_ = 0;
    F lastHacc_{}, lastVacc_{};
    V position_{}, velocity_{}, lastMeasured_{};
};

} 
#endif
