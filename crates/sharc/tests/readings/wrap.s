// ENGMODEL-OWNER-UNIT: FU-SHARC
// Where a circular buffer wraps: is base + length still inside?
// It only computes: no pin, no peripheral. The result stays in memory at _result.
    .section .text;
    .global _start;
_start:
    M5 = 0;
    M0 = 1;
    M1 = -1;
    B0 = _result;
    L0 = 4;
    I0 = _result;
    BIT SET MODE1 0x01000000;           // CBUFEN
    NOP;
    MODIFY(I0, 3);
// in question
    MODIFY(I0, M0);                     // from the last word on by one
// up to here
    R0 = I0;
    I0 = _result;
    NOP;
    MODIFY(I0, M1);                     // from the first word back by one
    R1 = I0;
    R2 = _result;
    R0 = R0 - R2;
    R1 = R1 - R2;
    DM(_result) = R0;
    DM(_result + 1) = R1;
_halt:
    IDLE;
    JUMP _halt;
    .section .data;
    .global _result;
_result:
    .space 4;
