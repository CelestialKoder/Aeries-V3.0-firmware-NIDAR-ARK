#ifndef SOFTFP_H
#define SOFTFP_H

#include <stdint.h>

typedef uint32_t sf32;

/* Explicit software-FP API */
sf32 sf_add(sf32 a, sf32 b);
sf32 sf_sub(sf32 a, sf32 b);
sf32 sf_mul(sf32 a, sf32 b);
sf32 sf_div(sf32 a, sf32 b);

/*
 * GCC soft-float runtime entry points.
 * When the compiler emits calls to these symbols for float arithmetic,
 * these implementations can satisfy those calls instead of libgcc's
 * versions.
 */
float __addsf3(float a, float b);
float __subsf3(float a, float b);
float __mulsf3(float a, float b);
float __divsf3(float a, float b);

#endif
