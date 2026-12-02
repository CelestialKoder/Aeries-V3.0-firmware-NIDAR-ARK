#ifndef NIDAR_MAHONY_IMU_SOFTFLOAT_HPP
#define NIDAR_MAHONY_IMU_SOFTFLOAT_HPP

#include <cmath>
#include "vega_fpu32.h"

namespace mahony32 {
struct Vec3 { float x, y, z; };
struct Quaternion { float w, x, y, z; };
struct EulerDeg { float roll, pitch, yaw; };

class MahonyIMU {
    using F = vega::Float32;
    struct V { F x, y, z; };
    struct Q { F w, x, y, z; };
public:
    explicit MahonyIMU(float kp = 2.0f, float ki = 0.05f,
                       float accelTolerance = 0.15f, float biasLimit = 0.35f)
        : kp_(kp), ki_(ki), limit_(biasLimit),
          valid_(nonnegative(kp) && nonnegative(ki) && nonnegative(biasLimit) &&
                 accelTolerance > 0.0f && accelTolerance < 1.0f),
          lo_(square(F(9.80665f) * (F(1.0f) - accelTolerance)).toFloat()),
          hi_(square(F(9.80665f) * (F(1.0f) + accelTolerance)).toFloat()) {}

    bool initialize(Vec3 a, Vec3 gyroBias = Vec3{0, 0, 0}) {
        if (!valid_ || !finite(a) || !finite(gyroBias) || !gate(norm2(vector(a)))) return false;
        const F r = F(0.5f) * std::atan2(a.y, a.z);
        const F p = F(0.5f) * std::atan2(-a.x, std::hypot(a.y, a.z));
        const F cr = std::cos(r.toFloat()), sr = std::sin(r.toFloat());
        const F cp = std::cos(p.toFloat()), sp = std::sin(p.toFloat());
        q_ = {cr * cp, sr * cp, cr * sp, -sr * sp};
        bias_ = {};
        startup_ = vector(gyroBias);
        ready_ = used_ = true;
        return true;
    }

    bool update(Vec3 gyro, Vec3 accel, float dt) {
        if (!ready_ || !finite(gyro) || !finite(accel) || !std::isfinite(dt) || dt <= 0) return false;
        const Q q = q_;
        const V a = vector(accel);
        const F n2 = norm2(a);
        const bool use = gate(n2);
        V bias = bias_, error{};
        if (use) {
            const F inv = invRoot(n2);
            const V m{a.x * inv, a.y * inv, a.z * inv};
            const V up{2.0f * (q.x*q.z - q.w*q.y), 2.0f * (q.y*q.z + q.w*q.x),
                       1.0f - 2.0f * (q.x*q.x + q.y*q.y)};
            error = {m.y*up.z - m.z*up.y, m.z*up.x - m.x*up.z, m.x*up.y - m.y*up.x};
            const F k = ki_ * dt;
            bias = {clamp(bias.x - k*error.x, limit_), clamp(bias.y - k*error.y, limit_),
                    clamp(bias.z - k*error.z, limit_)};
        }
        const F halfDt = F(dt) * 0.5f;
        const V h{(F(gyro.x) - startup_.x - bias.x + kp_*error.x)*halfDt,
                  (F(gyro.y) - startup_.y - bias.y + kp_*error.y)*halfDt,
                  (F(gyro.z) - startup_.z - bias.z + kp_*error.z)*halfDt};
        const F h2 = norm2(h);
        if (!std::isfinite(h2.toFloat())) return false;
        F c, s;
        if (h2.toFloat() <= 0.0625f) {
            c = 1.0f + h2 * (-0.5f + h2 * (0.04166666667f - h2 * 0.001388888889f));
            s = 1.0f + h2 * (-0.1666666667f + h2 * (0.008333333333f - h2 * 0.0001984126984f));
        } else {
            const F angle = std::sqrt(h2.toFloat());
            c = std::cos(angle.toFloat());
            s = F(std::sin(angle.toFloat())) / angle;
        }
        const F x = h.x*s, y = h.y*s, z = h.z*s;
        const Q next{q.w*c - q.x*x - q.y*y - q.z*z, q.w*x + q.x*c + q.y*z - q.z*y,
                     q.w*y - q.x*z + q.y*c + q.z*x, q.w*z + q.x*y - q.y*x + q.z*c};
        const F mag = square(next.w) + square(next.x) + square(next.y) + square(next.z);
        if (!std::isfinite(mag.toFloat()) || mag.toFloat() <= 0) return false;
        const F inv = invRoot(mag);
        q_ = {next.w*inv, next.x*inv, next.y*inv, next.z*inv};
        bias_ = bias;
        used_ = use;
        return true;
    }

    Quaternion quaternion() const { return {q_.w.toFloat(), q_.x.toFloat(), q_.y.toFloat(), q_.z.toFloat()}; }
    bool initialized() const { return ready_; }
    bool accelUsed() const { return used_; }
    EulerDeg eulerDeg() const {
        const Q q = q_;
        const F ry = 2.0f*(q.w*q.x + q.y*q.z), rx = 1.0f - 2.0f*(q.x*q.x + q.y*q.y);
        const F sp = clamp(2.0f*(q.w*q.y - q.z*q.x), 1.0f);
        const F yy = 2.0f*(q.w*q.z + q.x*q.y), yx = 1.0f - 2.0f*(q.y*q.y + q.z*q.z);
        const F deg = 57.295779513f;
        return {(deg*std::atan2(ry.toFloat(), rx.toFloat())).toFloat(),
                (deg*std::asin(sp.toFloat())).toFloat(), (deg*std::atan2(yy.toFloat(), yx.toFloat())).toFloat()};
    }
private:
    static bool nonnegative(float x) { return x >= 0 && std::isfinite(x); }
    static bool finite(Vec3 v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
    static V vector(Vec3 v) { return {v.x, v.y, v.z}; }
    static F square(F x) { return x*x; }
    static F norm2(V v) { return square(v.x) + square(v.y) + square(v.z); }
    static F invRoot(F n) { return F(1.0f) / std::sqrt(n.toFloat()); }
    static F clamp(F x, F limit) {
        if (x.toFloat() < -limit.toFloat()) return -limit;
        return x.toFloat() > limit.toFloat() ? limit : x;
    }
    bool gate(F n) const { return n.toFloat() > 0 && n.toFloat() >= lo_ && n.toFloat() <= hi_; }
    F kp_, ki_, limit_;
    bool valid_;
    float lo_, hi_;
    Q q_{1, 0, 0, 0};
    V bias_{}, startup_{};
    bool ready_ = false, used_ = false;
};
}
#endif
