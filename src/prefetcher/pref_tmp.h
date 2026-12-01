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
 * File         : prefetcher/pref_tmp.h
 * Description  : CSE220 Lab 4 Part B: PC-localized temporal (address-correlating)
 *                prefetcher at the MLC, in the spirit of Triage (Wu et al., MICRO 2019).
 ***************************************************************************************/

#ifndef __PREF_TMP_H__
#define __PREF_TMP_H__

#include "pref_common.h"

typedef struct Tmp_Train_Entry_Struct {
  Addr pc;        /* full PC compared (billed 48b) */
  Addr last;      /* last MLC miss line of this PC (billed 42b) */
  Flag valid;
} Tmp_Train_Entry;

typedef struct Tmp_Meta_Entry_Struct {
  Addr trig;      /* compact: 10-bit hashed tag; non-compact: full line (42b) */
  Addr next;      /* compact: low 16 bits + 6-bit LUT index; non-compact: full line */
  Counter lru;    /* hardware: 4-bit LRU rank */
  Flag valid;
  Flag conf;      /* 1-bit confidence: survives one disagreeing update */
} Tmp_Meta_Entry;

typedef struct Pref_Tmp_Struct {
  HWP_Info* hwp_info;
  HWP_Type dest;
  Tmp_Train_Entry* train;
  Tmp_Meta_Entry* meta;
  Addr* recent;   /* recently issued lines (duplicate filter) */
  uns recent_pos;
  Addr* lut;      /* compact mode: upper-bit LUT for successors */
  Flag* lut_valid;
  uns lut_pos;
} Pref_Tmp;

void pref_tmp_init(HWP* hwp);
void pref_tmp_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_tmp_umlc_pref_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);

#endif
