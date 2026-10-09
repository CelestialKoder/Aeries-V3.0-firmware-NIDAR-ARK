#include "softfp.h"

/*
 * Software IEEE-754 binary32 arithmetic for RV32IM targets (optimised).
 *
 * No floating-point arithmetic is performed inside this file; everything
 * works on the 32-bit bit pattern using integer operations only.
 *
 * Supported: + - * /, signed zero, infinities, NaN (canonical quiet NaN
 * result), subnormal operands/results, round-to-nearest-even.
 *
 * Optimisation notes (vs. the first version):
 *   - No uint64_t arithmetic except one 32x32->64 multiply in sf_mul,
 *     which RV32IM does natively with MUL + MULHU. 64-bit shifts and
 *     64-bit division (__udivdi3 / __ashldi3 ...) are gone.
 *   - Normal numbers take a short inline fast path; zero/subnormal/
 *     Inf/NaN are handled in a rarely-taken branch.
 *   - Normalisation uses a branchy count-leading-zeros instead of a
 *     shift-by-one loop, and is skipped entirely in the common case.
 *   - Rounding + exponent packing is one add (carry into the exponent
 *     field gives the correct round-up / overflow-to-Inf result).
 *   - sf_div needs 3 hardware 32-bit DIVU (+1 compare) instead of a
 *     64/32 software division.
 *
 * Internal significand format ("sig"): 27 bits, hidden bit at bit 26,
 * 23 fraction bits above 3 low guard/round/sticky bits.
 */

#define SF_SIGN 0x80000000u
#define SF_EXP  0x7f800000u
#define SF_FRAC 0x007fffffu
#define SF_HID  0x00800000u
#define SF_QNAN 0x7fc00000u

#define LIKELY(x)   __builtin_expect(!!(x), 1)
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

/* Count leading zeros; x must be non-zero. */
static inline int clz32(uint32_t x)
{
    int n = 0;
    if (!(x >> 16)) { n += 16; x <<= 16; }
    if (!(x >> 24)) { n +=  8; x <<=  8; }
    if (!(x >> 28)) { n +=  4; x <<=  4; }
    if (!(x >> 30)) { n +=  2; x <<=  2; }
    if (!(x >> 31)) { n +=  1; }
    return n;
}

/* Right shift keeping a sticky (jam) bit in bit 0. */
static inline uint32_t shr_jam32(uint32_t x, unsigned n)
{
    if (n == 0)
        return x;
    if (n < 32)
        return (x >> n) | ((x << (32 - n)) != 0);
    return x != 0;
}

/*
 * Round (nearest-even) and pack. sig is 27 bits with the leading one at
 * bit 26 and exp is the biased exponent of that leading one (may be <= 0
 * for results that become subnormal).
 */
static inline sf32 pack_round(uint32_t sign, int exp, uint32_t sig)
{
    if (exp >= 255)
        return sign | SF_EXP;                     /* overflow -> Inf */

    if (exp <= 0) {                               /* subnormal result */
        sig = shr_jam32(sig, (unsigned)(1 - exp));
        exp = 1;                                  /* field 0 + carry-in */
    }

    /*
     * +3 rounds up when guard/round/sticky > 4; the extra lsb term
     * turns an exact tie (== 4) into round-to-even.
     */
    uint32_t rounded = (sig + 3u + ((sig >> 3) & 1u)) >> 3;

    /*
     * The hidden bit (bit 23) adds 1 to the exponent field, hence
     * (exp - 1). A rounding carry (rounded == 1<<24) bumps the exponent
     * again; 254 -> 255 with zero fraction is exactly Inf.
     * For subnormals rounded < 1<<23 and exp == 1, so the field is 0
     * (or becomes 1 = smallest normal if rounding carries).
     */
    return sign | (((uint32_t)(exp - 1) << 23) + rounded);
}

/* Normalise a subnormal fraction f (non-zero) to a 24-bit mantissa. */
static inline void norm_sub(uint32_t f, int *exp, uint32_t *mant)
{
    int k = clz32(f) - 8;
    *mant = f << k;
    *exp  = 1 - k;
}

/* ------------------------------------------------------------------ */

sf32 sf_add(sf32 a, sf32 b)
{
    uint32_t ea = (a >> 23) & 255u, eb = (b >> 23) & 255u;
    uint32_t ma = a & SF_FRAC,      mb = b & SF_FRAC;
    int xa = (int)ea, xb = (int)eb;

    if (LIKELY(ea - 1u < 254u && eb - 1u < 254u)) {
        ma |= SF_HID;
        mb |= SF_HID;
    } else {
        /* Inf / NaN */
        if (ea == 255u || eb == 255u) {
            if ((ea == 255u && ma) || (eb == 255u && mb))
                return SF_QNAN;
            if (ea == 255u && eb == 255u)
                return ((a ^ b) & SF_SIGN) ? SF_QNAN : a;  /* inf-inf */
            return (ea == 255u) ? a : b;
        }
        /* Zeros */
        if (ea == 0u && ma == 0u) {
            if (eb == 0u && mb == 0u)
                return a & b;      /* +0 + -0 = +0, -0 + -0 = -0 */
            return b;
        }
        if (eb == 0u && mb == 0u)
            return a;
        /* Subnormal and/or normal operands: normalise to 24-bit mantissa */
        if (ea == 0u) norm_sub(ma, &xa, &ma); else ma |= SF_HID;
        if (eb == 0u) norm_sub(mb, &xb, &mb); else mb |= SF_HID;
    }

    uint32_t sa = a & SF_SIGN, sb = b & SF_SIGN;

    /* Make A the operand with the larger magnitude. */
    if (xa < xb || (xa == xb && ma < mb)) {
        uint32_t t;
        int ti;
        t = ma; ma = mb; mb = t;
        ti = xa; xa = xb; xb = ti;
        t = sa; sa = sb; sb = t;
    }

    uint32_t siga = ma << 3;
    uint32_t sigb = shr_jam32(mb << 3, (unsigned)(xa - xb));
    uint32_t sig;

    if (sa == sb) {
        sig = siga + sigb;
        if (sig & (1u << 27)) {
            sig = (sig >> 1) | (sig & 1u);
            ++xa;
        }
    } else {
        sig = siga - sigb;
        if (sig == 0u)
            return 0u;             /* exact cancellation -> +0 (RNE) */
        if (sig < (1u << 26)) {    /* rare unless exponents are close */
            int sh = clz32(sig) - 5;
            sig <<= sh;
            xa  -= sh;
        }
    }

    return pack_round(sa, xa, sig);
}

sf32 sf_sub(sf32 a, sf32 b)
{
    return sf_add(a, b ^ SF_SIGN);
}

sf32 sf_mul(sf32 a, sf32 b)
{
    uint32_t ea = (a >> 23) & 255u, eb = (b >> 23) & 255u;
    uint32_t ma = a & SF_FRAC,      mb = b & SF_FRAC;
    int xa = (int)ea, xb = (int)eb;
    uint32_t sign = (a ^ b) & SF_SIGN;

    if (LIKELY(ea - 1u < 254u && eb - 1u < 254u)) {
        ma |= SF_HID;
        mb |= SF_HID;
    } else {
        int za = (ea == 0u && ma == 0u), zb = (eb == 0u && mb == 0u);

        if ((ea == 255u && ma) || (eb == 255u && mb))
            return SF_QNAN;
        if ((ea == 255u && zb) || (eb == 255u && za))
            return SF_QNAN;                     /* inf * 0 */
        if (ea == 255u || eb == 255u)
            return sign | SF_EXP;
        if (za || zb)
            return sign;
        if (ea == 0u) norm_sub(ma, &xa, &ma); else ma |= SF_HID;
        if (eb == 0u) norm_sub(mb, &xb, &mb); else mb |= SF_HID;
    }

    int exp = xa + xb - 127;

    /*
     * (ma<<7) * (mb<<8) = ma*mb * 2^15, a 63/64-bit value. Its top word
     * "hi" has its leading one at bit 29 or 30; everything below goes
     * into the sticky bit. One MUL + one MULHU on RV32IM.
     */
    uint64_t p  = (uint64_t)(ma << 7) * (uint64_t)(mb << 8);
    uint32_t hi = (uint32_t)(p >> 32);
    uint32_t lo = (uint32_t)p;
    uint32_t sig;

    hi |= (lo != 0u);
    if (hi & (1u << 30)) {
        sig = (hi >> 4) | ((hi & 15u) != 0u);
        ++exp;
    } else {
        sig = (hi >> 3) | ((hi & 7u) != 0u);
    }

    return pack_round(sign, exp, sig);
}

sf32 sf_div(sf32 a, sf32 b)
{
    uint32_t ea = (a >> 23) & 255u, eb = (b >> 23) & 255u;
    uint32_t ma = a & SF_FRAC,      mb = b & SF_FRAC;
    int xa = (int)ea, xb = (int)eb;
    uint32_t sign = (a ^ b) & SF_SIGN;

    if (LIKELY(ea - 1u < 254u && eb - 1u < 254u)) {
        ma |= SF_HID;
        mb |= SF_HID;
    } else {
        int za = (ea == 0u && ma == 0u), zb = (eb == 0u && mb == 0u);
        int ia = (ea == 255u && ma == 0u), ib = (eb == 255u && mb == 0u);

        if ((ea == 255u && ma) || (eb == 255u && mb))
            return SF_QNAN;
        if ((za && zb) || (ia && ib))
            return SF_QNAN;                     /* 0/0, inf/inf */
        if (ia) return sign | SF_EXP;
        if (ib) return sign;
        if (zb) return sign | SF_EXP;           /* finite / 0 */
        if (za) return sign;
        if (ea == 0u) norm_sub(ma, &xa, &ma); else ma |= SF_HID;
        if (eb == 0u) norm_sub(mb, &xb, &mb); else mb |= SF_HID;
    }

    int exp = xa - xb + 127;

    /*
     * Long division in base 2^8 using only 32-bit DIVU:
     *   q = floor(ma * 2^24 / mb)       (24 or 25 bits)
     * mb is in [2^23, 2^24) so every partial dividend (r << 8) < 2^32.
     * The first quotient digit is up to 9 bits wide.
     */
    uint32_t n, q1, q2, q3, r, q;

    n  = ma << 8;
    q1 = n / mb;  r = n - q1 * mb;
    n  = r << 8;
    q2 = n / mb;  r = n - q2 * mb;
    n  = r << 8;
    q3 = n / mb;  r = n - q3 * mb;

    q = (q1 << 16) | (q2 << 8) | q3;

    if (q < (1u << 24)) {                       /* ma < mb: need one more bit */
        q <<= 1;
        r <<= 1;
        if (r >= mb) { q |= 1u; r -= mb; }
        --exp;
    }

    /* q has its leading one at bit 24: 24 bits + guard. Add sticky. */
    uint32_t sig = (q << 2) | (r != 0u);

    return pack_round(sign, exp, sig);
}

/*
 * GCC soft-float ABI entry points. On the ilp32 soft-float ABI a float
 * is passed in an integer register, so these compile to a plain tail
 * call into the sf_* routine (at -O1 and above).
 */
static inline sf32 f2u(float x)
{
    union { float f; uint32_t u; } v;
    v.f = x;
    return v.u;
}

static inline float u2f(sf32 x)
{
    union { float f; uint32_t u; } v;
    v.u = x;
    return v.f;
}

float __addsf3(float a, float b) { return u2f(sf_add(f2u(a), f2u(b))); }
float __subsf3(float a, float b) { return u2f(sf_sub(f2u(a), f2u(b))); }
float __mulsf3(float a, float b) { return u2f(sf_mul(f2u(a), f2u(b))); }
float __divsf3(float a, float b) { return u2f(sf_div(f2u(a), f2u(b))); }
