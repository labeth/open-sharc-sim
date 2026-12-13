// SPDX-License-Identifier: GPL-3.0-or-later
/* SHARC+ program with code in L2 and in L3 (DDR3 behind DMC0) and data in L3, for the
 * simulator's I-cache, L2/L3 views and DMC model (tests/sharcplus_mem.rs). far.mem places
 * .l2text at ISA 0x5C0000 (DS-2156x table 3), .l3text at ISA 0x400000 and .l3data at normal
 * word 0x10180000 (table 6; the DMC ISA view aliases the normal words below it). main initialises DMC0 (HWR chapter 9) before touching L3.
 * Compiled by the test with sharc-cc -mcpu=adsp-2156x -O2. */
#define DMC0_CTL ((volatile unsigned *)0x31070004u)
#define DMC0_STAT ((volatile unsigned *)0x31070008u)
#define DMC0_CFG ((volatile unsigned *)0x31070040u)
#define DMC0_TR0 ((volatile unsigned *)0x31070044u)
#define DMC0_TR1 ((volatile unsigned *)0x31070048u)
#define DMC0_MR ((volatile unsigned *)0x31070060u)

__attribute__((section(".l3data"))) int table[16];

volatile int arg_a = 3;
volatile int arg_b = 5;
volatile int arg_k = 7;
volatile int l2_first;
volatile int l2_second;
volatile int l3_sum;

__attribute__((noinline, section(".l2text"))) int l2_poly(int x)
{
    int s = 0;
    int i;
    for (i = 0; i < 16; i++)
        s = s + (x * i ^ i);
    return s;
}

__attribute__((noinline, section(".l3text"))) int l3_fill_and_sum(int k)
{
    int s = 0;
    int i;
    for (i = 0; i < 16; i++)
        table[i] = i * k;
    for (i = 0; i < 16; i++)
        s = s + table[i];
    return s;
}

int main(void)
{
    /* 4 Gbit x16 part, tRP 7 / tRCD 7, tRFC 130 / tREF 3900, CL 7, then INIT */
    *DMC0_CFG = 0x0622u;
    *DMC0_TR0 = 0x0707u;
    *DMC0_TR1 = (130u << 16) | 3900u;
    *DMC0_MR = 0x0030u;
    *DMC0_CTL = 0x0005u;
    while ((*DMC0_STAT & 4u) == 0u) {
    }
    l2_first = l2_poly(arg_a);
    l2_second = l2_poly(arg_b);
    l3_sum = l3_fill_and_sum(arg_k);
    return 0;
}
