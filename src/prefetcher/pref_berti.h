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
 * File         : pref_berti.h
 * Description  : CSE220 Lab 4 Part B. Berti-style L1D prefetcher (Navarro-Torres et al.,
 *                MICRO 2022): per-IP "timely local deltas" learned from measured fetch
 *                latency; high-coverage deltas fill the L1D, medium ones the MLC.
 ***************************************************************************************/
#ifndef __PREF_BERTI_H__
#define __PREF_BERTI_H__

#include "pref_common.h"

#define BERTI_NDELTA 16

#define BERTI_ST_NONE 0
#define BERTI_ST_L2 1
#define BERTI_ST_L1 2

typedef struct Berti_Hist_Struct {
  Flag valid;
  uns16 ip;     /* IP tag */
  Addr line;    /* line index */
  Counter time; /* access cycle */
} Berti_Hist;

typedef struct Berti_Delta_Struct {
  int delta;
  uns8 cov;    /* timely occurrences in the current evaluation window */
  uns8 status; /* BERTI_ST_* decided at the last evaluation */
} Berti_Delta;

typedef struct Berti_IP_Struct {
  Flag valid;
  uns16 ip;
  uns8 searches; /* training searches since the last evaluation */
  Berti_Delta d[BERTI_NDELTA];
} Berti_IP;

typedef struct Berti_Inflight_Struct {
  Flag valid;
  uns16 ip;
  Addr line;
  Counter time; /* cycle the demand miss was issued */
} Berti_Inflight;

typedef struct Pref_Berti_Struct {
  HWP_Info* hwp_info;
  Berti_Hist* hist;   /* sets x ways */
  uns* hist_head;     /* FIFO pointer per set */
  Berti_IP* ipt;
  uns ipt_head;
  Berti_Inflight* infl;
  uns infl_head;
  Addr* rrf;
  Counter lat;        /* EWMA of measured latency */
} Pref_Berti;

void pref_berti_init(HWP* hwp);
void pref_berti_dl0_miss(Addr lineAddr, Addr loadPC);
void pref_berti_dl0_hit(Addr lineAddr, Addr loadPC);
void pref_berti_dl0_pref_hit(Addr lineAddr, Addr loadPC);

#endif /* __PREF_BERTI_H__ */
