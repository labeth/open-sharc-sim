// ENGMODEL-OWNER-UNIT: FU-SHARC
// CLIP of the number whose magnitude 32 bits do not hold
// It only computes: no pin, no peripheral. The result stays in memory at _result.
    .section .text;
    .global _start;
_start:
    R0 = 0x80000000;
    R1 = 5;
// in question
    R2 = CLIP R0 BY R1;
// up to here
    DM(_result) = R2;
_halt:
    IDLE;
    JUMP _halt;
    .section .data;
    .global _result;
_result:
    .space 1;
