# Software floating point for VEGA ARIES v3 / ET1031

## Hardware conclusion

ARIES v3 uses the VEGA ET1031 in the THEJAS32 SoC.
The ET1031 ISA is RV32IM. There is no RISC-V F extension,
so there is no hardware IEEE-754 single-precision FPU.

This project implements binary32 software floating point using
integer operations only.

## Files

- softfp.h       public API
- softfp.c       IEEE-754 binary32 add/sub/mul/div implementation
                 (optimised: 32-bit integer math, fast path for normal numbers)
- arduino_test.ino  Arduino BSP test
- host_test.c    PC test harness (directed + edge-biased + random, bit-exact vs host FPU)

## Important

This is a software FPU/library. It is NOT a new hardware FPU block.
It lets a program perform binary32 arithmetic on the existing integer CPU.

The __addsf3/__subsf3/__mulsf3/__divsf3 symbols are provided so that
GCC's soft-float ABI can resolve ordinary float arithmetic through
this implementation when the objects are linked before libgcc.

## VEGA SDK route

C-DAC's SDK documentation says to install the Thejas32 tools:

    git clone https://gitlab.com/cdac-vega/vega-tools-rv32.git
    cd vega-tools-rv32
    ./setup-env.sh
    cd ..

Then:

    git clone https://gitlab.com/cdac-vega/vega-sdk.git
    cd vega-sdk
    git checkout aries
    ./setup.sh

Create a project by copying an existing SDK example, add softfp.c,
and build with `make`.

For ARIES v3 the SDK build produces ELF/BIN/HEX/DUMP artifacts.

## Optimisations / fixes in this revision

- No 64-bit shifts, no 64-bit division. On RV32IM those become libgcc
  helpers (__udivdi3, __ashldi3, ...) and were the main cost in sf_div
  and sf_add. The only 64-bit operation left is one 32x32->64 multiply
  in sf_mul, which is a native MUL + MULHU pair.
- sf_div: 3 hardware 32-bit DIVU (base-2^8 long division) + 1 compare
  instead of one 64/32 software division.
- Fast inline path for normal numbers; zero/subnormal/Inf/NaN take a
  separate rarely-used branch.
- Normalisation uses count-leading-zeros and is skipped in the common
  case; rounding and exponent packing is a single add.
- PC benchmark (x86-64, -O2): add 23.5 -> 15.3 ns, sub 24.1 -> 15.6 ns,
  mul 14.2 -> 7.7 ns. div is not representative on a PC (x86-64 has a
  native 64-bit divide); on RV32IM the old 64/32 division was a software
  loop, so div is expected to gain the most on the board.
- Bug fixes (found by the extended host test):
    * (+0) + (-0) and (+0) - (+0) returned the wrong zero sign.
    * Results that round up from the largest subnormal region to the
      smallest normal number (e.g. 0x007fffff * 0x3f800001) came out
      as 0 or lost the carry.

## Validation

First test on the host using host_test.c:

    gcc -O2 -ffp-contract=off host_test.c softfp.c -o host_test
    ./host_test            # optional argument: iterations per phase

It checks add/sub/mul/div bit-for-bit against the host FPU using
directed special values, edge-biased random operands, near-equal
operands (cancellation) and uniform random bit patterns. NaN results
only need to be NaN.

Then test on ARIES v3.

For performance work, benchmark:
- sf_add
- sf_mul
- sf_div

The division routine no longer uses a 64-bit division. It performs three
32-bit DIVU steps (base-2^8 long division), so its cost is roughly three
hardware divides plus a little glue. It is still the slowest of the four
operations, so benchmark it on the board (cycle counter, -O2 or -Os)
before using division inside a high-rate loop. The speed-ups listed above
were measured only on a PC; cycle counts on the ET1031 are not measured yet.

## Recommended flight-control use

Do not put division in a 1 kHz loop until its cycle cost is known.
Prefer precomputed reciprocals, multiplication, or fixed-point where
appropriate.

For sensor filtering/control, use binary32 first for correctness,
benchmark it, then optimize hot paths. If division is still too slow,
the next step is a reciprocal-based divide using MULHU.
