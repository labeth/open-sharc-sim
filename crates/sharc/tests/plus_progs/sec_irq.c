// SPDX-License-Identifier: GPL-3.0-or-later
/* Interrupt-driven SHARC+ program for the simulator's SEC model (tests/sharcplus_mem.rs):
 * two software-raised SEC sources (HWR table 6-5: 29 SOFT0_INT, 30 SOFT1_INT) handled through
 * libsharc-rt's SECI dispatcher (crt0 enables SECI and IRPTEN, sec.c acknowledges and ends).
 * Compiled by the test with sharc-cc -mcpu=adsp-2156x -O2. */
void sharc_install_sec_isr(int sid, void (*handler)(int));

#define SEC0_RAISE ((volatile unsigned *)0x31089008u)

volatile int sec_count;
volatile int sid_sum;

static void on_soft(int sid)
{
    sec_count = sec_count + 1;
    sid_sum = sid_sum * 100 + sid;
}

int main(void)
{
    sharc_install_sec_isr(29, on_soft);
    sharc_install_sec_isr(30, on_soft);
    *SEC0_RAISE = 30u;
    while (sec_count < 1) {
    }
    *SEC0_RAISE = 29u;
    while (sec_count < 2) {
    }
    return sid_sum;
}
