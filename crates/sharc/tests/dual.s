// ENGMODEL-OWNER-UNIT: FU-SHARC
// Which access is first when one instruction loads and stores the same word: DM's or PM's?
// It only computes: no pin, no peripheral. The results stay in memory at
// _result: 1099 and 1100 if DM is first, 100 twice if PM is.
    .section .text;
    .global _start;
_start:
    M4 = 0;
    M12 = 0;
    I4 = _word;
    I12 = _word;
    L4 = 0;
    L12 = 0;
    R0 = 0;
    R1 = 1;
    R3 = 1000;
    LCNTR = 100, DO _last UNTIL LCE;
    R0 = R0 + R1;
    R3 = R3 + R1;
// in question
    R2 = DM(I4, M4), PM(I12, M12) = R0;  // the word before the store: R3 of the last pass
    DM(I4, M4) = R3, R4 = PM(I12, M12);  // the word just stored: R3
// up to here
_last:
    NOP;
    DM(_result) = R2;
    DM(_result + 1) = R4;
_halt:
    IDLE;
    JUMP _halt;
    .section .data;
    .global _result;
_result:
    .space 2;
_word:
    .space 1;
