/*
 * Host regression test for softfp.c
 *
 * Build (PC, x86-64/SSE or any IEEE-754 host, no fast-math):
 *   gcc -O2 -ffp-contract=off host_test.c softfp.c -o host_test
 *   ./host_test [iterations]
 *
 * Compares sf_add/sf_sub/sf_mul/sf_div against the host FPU bit-for-bit.
 * NaN results are only required to be NaN (payload/sign are
 * implementation defined and differ between x86 and RISC-V).
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "softfp.h"

static uint32_t bits(float x)
{
    union { float f; uint32_t u; } v;
    v.f = x;
    return v.u;
}

static float from_bits(uint32_t x)
{
    union { float f; uint32_t u; } v;
    v.u = x;
    return v.f;
}

static uint32_t rng_state = 0x12345678u;
static uint32_t rng(void)
{
    uint32_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return rng_state = x;
}

static int is_nan(uint32_t x)
{
    return ((x >> 23) & 255u) == 255u && (x & 0x7fffffu);
}

static int same(uint32_t got, uint32_t ref)
{
    if (is_nan(ref)) return is_nan(got);
    return got == ref;
}

static long failures;
static long checks;

static void check(const char *op, uint32_t a, uint32_t b, uint32_t got, uint32_t ref)
{
    ++checks;
    if (!same(got, ref)) {
        if (failures < 20)
            printf("FAIL %s a=%08x b=%08x got=%08x ref=%08x\n",
                   op, (unsigned)a, (unsigned)b, (unsigned)got, (unsigned)ref);
        ++failures;
    }
}

static void test_pair(uint32_t a, uint32_t b)
{
    volatile float af = from_bits(a);
    volatile float bf = from_bits(b);

    check("add", a, b, sf_add(a, b), bits(af + bf));
    check("sub", a, b, sf_sub(a, b), bits(af - bf));
    check("mul", a, b, sf_mul(a, b), bits(af * bf));
    check("div", a, b, sf_div(a, b), bits(af / bf));
}

/* Random operand biased towards the interesting corners. */
static uint32_t gen(void)
{
    uint32_t r = rng();
    uint32_t sign = (r & 1u) << 31;
    uint32_t frac;
    uint32_t exp;

    switch ((r >> 1) & 7u) {
    case 0:  exp = 0;                       break;   /* zero / subnormal */
    case 1:  exp = 255;                     break;   /* inf / nan */
    case 2:  exp = 1 + (rng() & 3u);        break;   /* near underflow */
    case 3:  exp = 251 + (rng() % 4u);      break;   /* near overflow */
    case 4:  exp = 127 + (rng() & 7u) - 4;  break;   /* near 1.0 */
    default: exp = rng() & 255u;            break;
    }

    switch ((r >> 4) & 7u) {
    case 0:  frac = 0;                      break;
    case 1:  frac = 0x7fffffu;              break;
    case 2:  frac = rng() & 3u;             break;
    case 3:  frac = 0x7fffffu - (rng() & 3u); break;
    case 4:  frac = 0x400000u;              break;
    default: frac = rng() & 0x7fffffu;      break;
    }

    return sign | (exp << 23) | frac;
}

/* Operand b close to a (for cancellation / rounding-edge tests). */
static uint32_t gen_near(uint32_t a)
{
    uint32_t r = rng();
    uint32_t b = a;

    switch (r & 3u) {
    case 0:  b = a ^ 0x80000000u; break;
    case 1:  b = a + (rng() & 15u); break;
    case 2:  b = (a ^ 0x80000000u) - (rng() & 15u); break;
    default: b = a ^ (1u << (rng() % 31u)); break;
    }
    return b;
}

int main(int argc, char **argv)
{
    long iters = (argc > 1) ? atol(argv[1]) : 2000000;

    /* 1. Directed: all pairs from a list of special values. */
    static const uint32_t sp[] = {
        0x00000000u, 0x80000000u, 0x00000001u, 0x80000001u, 0x007fffffu,
        0x807fffffu, 0x00800000u, 0x80800000u, 0x00800001u, 0x3f800000u,
        0xbf800000u, 0x3f800001u, 0x3f7fffffu, 0x40000000u, 0x40400000u,
        0x3effffffu, 0x7f7fffffu, 0xff7fffffu, 0x7f000000u, 0x7f800000u,
        0xff800000u, 0x7fc00000u, 0xffc00000u, 0x7f800001u, 0x7fffffffu,
        0x34000000u, 0x33800000u, 0x33800001u, 0x3fffffffu, 0x00400000u,
        0x7e800000u, 0x01000000u, 0x7f000001u, 0x40490fdbu, 0x3dcccccdu
    };
    int n = (int)(sizeof sp / sizeof sp[0]);
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j)
            test_pair(sp[i], sp[j]);

    /* 2. Biased random, independent operands. */
    for (long i = 0; i < iters; ++i)
        test_pair(gen(), gen());

    /* 3. Biased random, b derived from a. */
    for (long i = 0; i < iters; ++i) {
        uint32_t a = gen();
        test_pair(a, gen_near(a));
    }

    /* 4. Uniform random bit patterns. */
    for (long i = 0; i < iters; ++i)
        test_pair(rng(), rng());

    printf("checks = %ld, software FP regression failures = %ld\n", checks, failures);
    return failures ? 1 : 0;
}
