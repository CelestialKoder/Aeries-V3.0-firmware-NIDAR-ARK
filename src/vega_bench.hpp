#ifndef NIDAR_VEGA_BENCH_HPP
#define NIDAR_VEGA_BENCH_HPP

#include "nav_fusion.hpp"
#include <stdint.h>

namespace bench32 {

struct Timing {
    uint32_t calls = 0, worstUs = 0;
    void add(uint32_t us) {
        ++calls;
        if (us > worstUs) worstUs = us;
    }
};
struct TimedFix {
    gnss32::Fix fix;
    uint32_t epochUs;
};
struct Tick {
    imu32::Status imuStatus = imu32::Status::NeedAlignment;
    nav32::Status predictStatus = nav32::Status::NeedStart;
    nav32::Status correctStatus = nav32::Status::NeedStart;
    bool correctedAttempted = false, usableCombined = false;
    uint32_t imuUs = 0, predictUs = 0, correctUs = 0, elapsedUs = 0;
};
struct Profile {
    Timing imu, predict, correct, allTicks, combined, acceptedCombined, acceptedCombinedWithEuler, fullLoop;
    uint32_t periodUs = 5000, targetUs = 2000;
    uint32_t coreOverTarget = 0, coreDeadlineMisses = 0, loopDeadlineMisses = 0;

    void recordFullLoop(uint32_t startUs, uint32_t endUs) {
        const uint32_t elapsed = endUs - startUs;
        fullLoop.add(elapsed);
        if (elapsed >= periodUs) ++loopDeadlineMisses;
    }

    // Pass a timer callable reading the target's monotonic microsecond clock.
    // A FutureFix is not consumed: keep it queued until its epoch is reached.
    template<class Clock>
    Tick run(Clock now, imu32::Pipeline& pipeline, nav32::Fusion& fusion,
             const imu32::Sample& sample, const TimedFix* fix = nullptr) {
        Tick t;
        const uint32_t start = now();
        t.imuStatus = pipeline.update(sample);
        const uint32_t afterImu = now();
        t.predictStatus = fusion.predict(pipeline.output());
        const uint32_t afterPredict = now();
        uint32_t end = afterPredict;
        if (fix) {
            t.correctStatus = fusion.correct(fix->fix, fix->epochUs);
            end = now();
            t.correctedAttempted = true;
            t.correctUs = end - afterPredict;
            correct.add(t.correctUs);
        }
        t.elapsedUs = end - start;
        t.imuUs = afterImu - start;
        t.predictUs = afterPredict - afterImu;
        imu.add(t.imuUs);
        predict.add(t.predictUs);
        allTicks.add(t.elapsedUs);
        if (fix) {
            combined.add(t.elapsedUs);
            t.usableCombined = pipeline.output().filterValid &&
                t.predictStatus == nav32::Status::Predicted && t.correctStatus == nav32::Status::Corrected;
            if (t.usableCombined) {
                acceptedCombined.add(t.elapsedUs);
                if (pipeline.output().eulerUpdated) acceptedCombinedWithEuler.add(t.elapsedUs);
            }
        }
        if (t.elapsedUs >= targetUs) ++coreOverTarget;
        if (t.elapsedUs >= periodUs) ++coreDeadlineMisses;
        return t;
    }
};

class PpsClock {
public:
    void invalidate() { valid_ = false; }
    // Main-loop call after associating a captured GPIO edge with its validated
    // integer GPS second. Never bind the latest edge to a packet by arrival order.
    bool bind(uint32_t edgeUs, uint32_t gpsTowMs) {
        valid_ = gpsTowMs < weekMs && gpsTowMs % 1000u == 0;
        if (valid_) {
            edge_ = edgeUs;
            tow_ = gpsTowMs;
        }
        return valid_;
    }
    bool epoch(uint32_t fixTowMs, uint32_t firstByteUs, uint32_t& result) const {
        if (!valid_ || fixTowMs >= weekMs) return false;
        int32_t deltaMs = static_cast<int32_t>(fixTowMs) - static_cast<int32_t>(tow_);
        if (deltaMs > int32_t(weekMs / 2)) deltaMs -= int32_t(weekMs);
        if (deltaMs < -int32_t(weekMs / 2)) deltaMs += int32_t(weekMs);
        if (deltaMs < -1500 || deltaMs > 1500) return false;
        const uint32_t mapped = edge_ + static_cast<uint32_t>(deltaMs * 1000);
        // Broad sanity guard only; the fusion layer enforces its own 250 ms gate.
        if (uint32_t(firstByteUs - mapped) > 1000000u) return false;
        result = mapped;
        return true;
    }
private:
    static constexpr uint32_t weekMs = 604800000u;
    uint32_t edge_ = 0, tow_ = 0;
    bool valid_ = false;
};

inline uint32_t estimatedEpochFromUart(uint32_t firstByteUs, uint32_t measuredLatencyUs) {
    return firstByteUs - measuredLatencyUs;
}
}
#endif
