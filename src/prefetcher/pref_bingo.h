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
 * File         : pref_bingo.h
 * Description  : CSE220 Lab 4 Part B. Bingo-style spatial footprint MLC prefetcher.
 ***************************************************************************************/
#ifndef __PREF_BINGO_H__
#define __PREF_BINGO_H__

#include "pref_common.h"

typedef struct Bingo_AT_Struct {
  Flag valid;
  Addr region;
  Addr pc;
  Addr trig_line;
  uns64 footprint;
  Counter lru;
} Bingo_AT;

typedef struct Bingo_PHT_Struct {
  Flag valid;
  uns16 long_tag;
  uns8 short_tag;
  uns64 footprint;
  Counter lru;
} Bingo_PHT;

typedef struct Pref_Bingo_Struct {
  HWP_Info* hwp_info;
  HWP_Type dest;
  Bingo_AT* at;
  Bingo_PHT* pht;
  uns16* filt;    /* accuracy filter: 1 valid + 12 tag bits per entry */
  uns useful, predicted;
  Flag on;
  int psel; /* set dueling: >0 means the always-on leader regions miss more */
} Pref_Bingo;

void pref_bingo_init(HWP* hwp);
void pref_bingo_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_bingo_umlc_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_bingo_umlc_pref_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);

#endif /* __PREF_BINGO_H__ */
