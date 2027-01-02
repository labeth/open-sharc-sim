// ENGMODEL-OWNER-UNIT: FU-SHARC
// Does RND read all 40 bits of its operand while RND32 is set?
// It only computes: no pin, no peripheral. The result stays in memory at _result.
    .section .text;
    .global _start;
_start:
    R0 = 0x01000003;                    // 25 bits; the 24-bit neighbours end in 2 and 4
    F0 = FLOAT R0;
    BIT SET MODE1 0x00010000;           // RND32
    NOP;
// in question
    F1 = RND F0;
// up to here
    DM(_result) = R1;
_halt:
    IDLE;
    JUMP _halt;
    .section .data;
    .global _result;
_result:
    .space 1;
