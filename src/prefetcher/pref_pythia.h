/* Copyright 2020 HPS/SAFARI Research Groups
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

/***************************************************************************************
 * File         : pref_pythia.h
 * Description  : CSE220 Lab 4 Part B. Pythia-style reinforcement-learning MLC prefetcher
 *                (Bera et al., MICRO 2021): SARSA over (PC+delta, delta-sequence) features
 *                choosing an in-page prefetch offset, rewarded for accuracy and timeliness.
 ***************************************************************************************/
#ifndef __PREF_PYTHIA_H__
#define __PREF_PYTHIA_H__

#include "pref_common.h"

#define PYTHIA_NACT 16

typedef struct Pythia_Page_Struct {
  Flag valid;
  Addr page;
  int last_off;
  int deltas[4];
  Counter lru;
} Pythia_Page;

typedef struct Pythia_EQ_Struct {
  Flag valid;
  uns f1, f2;     /* feature rows */
  uns act;
  Addr line;      /* prefetched line (0 = none) */
  Flag rewarded;
  float reward;
} Pythia_EQ;

typedef struct Pref_Pythia_Struct {
  HWP_Info* hwp_info;
  HWP_Type dest;
  float* q1;      /* rows x PYTHIA_NACT */
  float* q2;
  Pythia_Page* pages;
  Pythia_EQ* eq;  /* circular, head = oldest */
  uns eq_head, eq_count;
  uns64 rng;
  uns rows;       /* QVStore rows for this instance */
  Flag dc;        /* L1D-trained instance */
} Pref_Pythia;

void pref_pythia_init(HWP* hwp);
void pref_pythia_dl0_miss(Addr lineAddr, Addr loadPC);
void pref_pythia_dl0_pref_hit(Addr lineAddr, Addr loadPC);
void pref_pythia_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_pythia_umlc_pref_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);

#endif /* __PREF_PYTHIA_H__ */
