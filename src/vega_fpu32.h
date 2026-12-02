#ifndef NIDAR_VEGA_FPU32_H
#define NIDAR_VEGA_FPU32_H
#include <stdint.h>
#include <string.h>
#include <float.h>

#if FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128 || FLT_MIN_EXP != -125
#error "The native float adapters require IEEE binary32 float."
#endif
typedef char vega_fpu32_float_size_check[(sizeof(float) == sizeof(uint32_t)) ? 1 : -1];

#define VEGA_SF32_SIGN UINT32_C(0x80000000)
#define VEGA_SF32_INF  UINT32_C(0x7f800000)
#define VEGA_SF32_QNAN UINT32_C(0x7fc00000)
#define VEGA_SF32_ONE  UINT32_C(0x00800000) 

static inline uint32_t vega_sf32_bits(float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}
static inline float vega_sf32_float(uint32_t bits) {
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

typedef struct { uint32_t sig; int exp; } vega_sf32_parts;
static inline vega_sf32_parts vega_sf32_decode(uint32_t mag) {
    vega_sf32_parts p;
    const int field = (int)(mag >> 23);
    p.sig = mag & (VEGA_SF32_ONE - 1u);
    if (field != 0) {
        p.sig |= VEGA_SF32_ONE;
        p.exp = field - 127;
    } else {
        p.exp = -126;
        while (p.sig < VEGA_SF32_ONE) {
            p.sig <<= 1;
            --p.exp;
        }
    }
    return p;
}

static inline uint32_t vega_sf32_shrjam(uint32_t x, unsigned n) {
    if (n == 0) return x;
    if (n >= 32) return (uint32_t)(x != 0);
    return (x >> n) | (uint32_t)((x << (32u - n)) != 0);
}


static inline uint32_t vega_sf32_pack(uint32_t sign, int exp, uint32_t sig) {
    if (sig == 0) return sign;
    if (sig >= (VEGA_SF32_ONE << 4)) {
        sig = vega_sf32_shrjam(sig, 1);
        ++exp;
    }
    while (sig < (VEGA_SF32_ONE << 3)) {
        sig <<= 1;
        --exp;
    }
    if (exp < -126) {
        sig = vega_sf32_shrjam(sig, (unsigned)(-126 - exp));
        exp = -126;
    }
    {
        const uint32_t tail = sig & 7u;
        uint32_t mant = sig >> 3;
        if (tail > 4u || (tail == 4u && (mant & 1u))) ++mant;
        if (mant == (VEGA_SF32_ONE << 1)) {
            mant >>= 1;
            ++exp;
        }
        if (exp > 127) return sign | VEGA_SF32_INF;
        if (mant < VEGA_SF32_ONE) return sign | mant;
        return sign | ((uint32_t)(exp + 127) << 23) | (mant - VEGA_SF32_ONE);
    }
}

static inline uint32_t vega_sf32_add(uint32_t a, uint32_t b) {
    uint32_t ma = a & ~VEGA_SF32_SIGN, mb = b & ~VEGA_SF32_SIGN;
    if (ma > VEGA_SF32_INF || mb > VEGA_SF32_INF) return VEGA_SF32_QNAN;
    if (ma == VEGA_SF32_INF) {
        return (mb == VEGA_SF32_INF && a != b) ? VEGA_SF32_QNAN : a;
    }
    if (mb == VEGA_SF32_INF) return b;
    if (ma == 0) return mb == 0 ? (a & b) : b;
    if (mb == 0) return a;
    if (ma < mb) {
        const uint32_t temp = a;
        a = b; b = temp;
        ma = a & ~VEGA_SF32_SIGN;
        mb = b & ~VEGA_SF32_SIGN;
    }
    {
        const int subtract = ((a ^ b) & VEGA_SF32_SIGN) != 0;
        const vega_sf32_parts x = vega_sf32_decode(ma), y = vega_sf32_decode(mb);
        const uint32_t left = x.sig << 3;
        const uint32_t right = vega_sf32_shrjam(y.sig << 3, (unsigned)(x.exp - y.exp));
        if (subtract && ma == mb) return 0; /* exact cancellation -> +0 */
        return vega_sf32_pack(a & VEGA_SF32_SIGN, x.exp, subtract ? left - right : left + right);
    }
}
static inline uint32_t vega_sf32_sub(uint32_t a, uint32_t b) {
    return vega_sf32_add(a, b ^ VEGA_SF32_SIGN);
}
static inline uint32_t vega_sf32_mul(uint32_t a, uint32_t b) {
    const uint32_t sign = (a ^ b) & VEGA_SF32_SIGN;
    const uint32_t ma = a & ~VEGA_SF32_SIGN, mb = b & ~VEGA_SF32_SIGN;
    if (ma > VEGA_SF32_INF || mb > VEGA_SF32_INF) return VEGA_SF32_QNAN;
    if (ma == VEGA_SF32_INF || mb == VEGA_SF32_INF) {
        return (ma == 0 || mb == 0) ? VEGA_SF32_QNAN : sign | VEGA_SF32_INF;
    }
    if (ma == 0 || mb == 0) return sign;
    {
        const vega_sf32_parts x = vega_sf32_decode(ma), y = vega_sf32_decode(mb);
        const uint64_t product = (uint64_t)x.sig * y.sig; /* exact 48-bit product */
        const uint32_t sig = (uint32_t)(product >> 20) | (uint32_t)((product & UINT64_C(0xfffff)) != 0);
        return vega_sf32_pack(sign, x.exp + y.exp, sig);
    }
}
static inline uint32_t vega_sf32_div(uint32_t a, uint32_t b) {
    const uint32_t sign = (a ^ b) & VEGA_SF32_SIGN;
    const uint32_t ma = a & ~VEGA_SF32_SIGN, mb = b & ~VEGA_SF32_SIGN;
    if (ma > VEGA_SF32_INF || mb > VEGA_SF32_INF) return VEGA_SF32_QNAN;
    if ((ma == 0 && mb == 0) || (ma == VEGA_SF32_INF && mb == VEGA_SF32_INF)) return VEGA_SF32_QNAN;
    if (ma == VEGA_SF32_INF || mb == 0) return sign | VEGA_SF32_INF;
    if (ma == 0 || mb == VEGA_SF32_INF) return sign;
    {
        const vega_sf32_parts x = vega_sf32_decode(ma), y = vega_sf32_decode(mb);
        int exp = x.exp - y.exp;
        uint32_t rem = x.sig, quotient = 1u;
        unsigned i;
        if (rem < y.sig) { rem <<= 1; --exp; }
        rem -= y.sig;
        /* Binary long division using 32-bit integers, no 64-bit division. */
        for (i = 0; i < 26; ++i) {
            rem <<= 1;
            quotient <<= 1;
            if (rem >= y.sig) {
                rem -= y.sig;
                quotient |= 1u;
            }
        }
        return vega_sf32_pack(sign, exp, quotient | (uint32_t)(rem != 0));
    }
}

static inline float vega_fadd(float a, float b) {
    return vega_sf32_float(vega_sf32_add(vega_sf32_bits(a), vega_sf32_bits(b)));
}
static inline float vega_fsub(float a, float b) {
    return vega_sf32_float(vega_sf32_sub(vega_sf32_bits(a), vega_sf32_bits(b)));
}
static inline float vega_fmul(float a, float b) {
    return vega_sf32_float(vega_sf32_mul(vega_sf32_bits(a), vega_sf32_bits(b)));
}
static inline float vega_fdiv(float a, float b) {
    return vega_sf32_float(vega_sf32_div(vega_sf32_bits(a), vega_sf32_bits(b)));
}

#ifdef __cplusplus
namespace vega {
class Float32 {
public:
    Float32() : bits_(0) {}
    Float32(float value) : bits_(vega_sf32_bits(value)) {} /* allow float literals */
    static Float32 fromBits(uint32_t bits) {
        Float32 result;
        result.bits_ = bits;
        return result;
    }
    uint32_t bits() const { return bits_; }
    float toFloat() const { return vega_sf32_float(bits_); }
    explicit operator float() const { return toFloat(); }
    Float32 operator+() const { return *this; }
    Float32 operator-() const { return fromBits(bits_ ^ VEGA_SF32_SIGN); }
    friend Float32 operator+(Float32 a, Float32 b) { return fromBits(vega_sf32_add(a.bits_, b.bits_)); }
    friend Float32 operator-(Float32 a, Float32 b) { return fromBits(vega_sf32_sub(a.bits_, b.bits_)); }
    friend Float32 operator*(Float32 a, Float32 b) { return fromBits(vega_sf32_mul(a.bits_, b.bits_)); }
    friend Float32 operator/(Float32 a, Float32 b) { return fromBits(vega_sf32_div(a.bits_, b.bits_)); }
    Float32& operator+=(Float32 b) { return *this = *this + b; }
    Float32& operator-=(Float32 b) { return *this = *this - b; }
    Float32& operator*=(Float32 b) { return *this = *this * b; }
    Float32& operator/=(Float32 b) { return *this = *this / b; }
private:
    uint32_t bits_;
};
} 
#endif
#endif 
