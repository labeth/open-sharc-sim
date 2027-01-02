// ENGMODEL-OWNER-UNIT: FU-SHARC
// Where do ties go when the multiplier rounds a fraction: to the even value, or up?
// It only computes: no pin, no peripheral. The result stays in memory at _result.
    .section .text;
    .global _start;
_start:
    M5 = 0;
    M6 = 1;
    I4 = _result;
    L4 = 0;
    R0 = 1;                             // half a step above 0, then half a step above 1
    R1 = 0x40000000;
    R5 = 2;
    LCNTR = 2, DO _last UNTIL LCE;
// in question
    R2 = R0 * R1 (SSFR);
// up to here
    DM(I4, M6) = R2;
_last:
    R0 = R0 + R5;
_halt:
    IDLE;
    JUMP _halt;
    .section .data;
    .global _result;
_result:
    .space 2;
