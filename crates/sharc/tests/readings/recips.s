// ENGMODEL-OWNER-UNIT: FU-SHARC
// The seeds of RECIPS: one for each of the 128 intervals of the first seven fraction bits
// It only computes: no pin, no peripheral. The result stays in memory at _result.
    .section .text;
    .global _start;
_start:
    M5 = 0;
    M6 = 1;
    I4 = _result;
    L4 = 0;
    R0 = 0x3F800000;
    R1 = 0x00010000;
    LCNTR = 128, DO _last UNTIL LCE;
// in question
    F2 = RECIPS F0;
// up to here
    DM(I4, M6) = R2;
_last:
    R0 = R0 + R1;
_halt:
    IDLE;
    JUMP _halt;
    .section .data;
    .global _result;
_result:
    .space 128;
