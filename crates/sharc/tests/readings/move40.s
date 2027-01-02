// ENGMODEL-OWNER-UNIT: FU-SHARC
// Does a move between data registers carry all 40 bits?
// It only computes: no pin, no peripheral. The result stays in memory at _result.
    .section .text;
    .global _start;
_start:
    R0 = 0x01000001;                    // 25 bits: exact in 40-bit floating point only
    R4 = 0x01000000;
    F0 = FLOAT R0;
    F4 = FLOAT R4;
// in question
    R1 = R0;
// up to here
    F2 = F1 - F4;                       // 1.0 or 0.0
    DM(_result) = R2;
_halt:
    IDLE;
    JUMP _halt;
    .section .data;
    .global _result;
_result:
    .space 1;
