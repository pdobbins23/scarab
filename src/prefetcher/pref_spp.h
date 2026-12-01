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
 * File         : prefetcher/pref_spp.h
 * Description  : CSE220 Lab 4 Part B: Signature Path Prefetcher (Kim et al., MICRO 2016)
 *                trained on MLC demand accesses (loads and stores).
 ***************************************************************************************/

#ifndef __PREF_SPP_H__
#define __PREF_SPP_H__

#include "pref_common.h"

#define SPP_NDELTA 4   /* deltas per pattern-table entry */
#define SPP_GHR_N 8    /* global history register entries */

typedef struct Spp_ST_Entry_Struct {
  Flag valid;
  Addr page;       /* line index >> 6 (4KB page) */
  uns8 last_off;   /* last block offset in the page (6 bits) */
  uns16 sig;       /* 12-bit delta signature */
  Counter lru;
} Spp_ST_Entry;

typedef struct Spp_PT_Entry_Struct {
  uns8 c_sig;                 /* 4-bit signature counter */
  int delta[SPP_NDELTA];      /* 7-bit signed deltas */
  uns8 c_delta[SPP_NDELTA];   /* 4-bit delta counters */
} Spp_PT_Entry;

typedef struct Spp_Filter_Entry_Struct {
  Addr line;     /* line tag (hardware: a partial tag) */
  Flag valid;
  Flag used;     /* demand access seen since the prefetch */
  Flag mlc;      /* sent to the MLC (an LLC-only prefetch may later be upgraded) */
} Spp_Filter_Entry;

typedef struct Spp_GHR_Entry_Struct {
  Flag valid;
  uns16 sig;
  uns conf;      /* path confidence when the lookahead left the page (%) */
  uns8 last_off; /* offset the lookahead reached */
  int delta;     /* delta that crossed the boundary */
} Spp_GHR_Entry;

typedef struct Pref_SPP_Struct {
  HWP_Info* hwp_info;
  Spp_ST_Entry* st;
  Spp_PT_Entry* pt;
  Spp_Filter_Entry* filter;
  Spp_GHR_Entry ghr[SPP_GHR_N];
  uns issued;    /* global accuracy counters (10 bits each in hardware) */
  uns useful;
} Pref_SPP;

void pref_spp_init(HWP* hwp);
void pref_spp_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_spp_umlc_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_spp_umlc_pref_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);

#endif /* __PREF_SPP_H__ */
