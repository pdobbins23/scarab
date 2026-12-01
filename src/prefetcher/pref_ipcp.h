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
 * File         : pref_ipcp.h
 * Description  : CSE220 Lab 4 Part B. IPCP-style prefetcher (instruction pointer
 *                classifier: constant stride / complex stride / global stream / next line),
 *                trained on L1D accesses; near prefetches fill the L1D, far ones the MLC.
 ***************************************************************************************/
#ifndef __PREF_IPCP_H__
#define __PREF_IPCP_H__

#include "pref_common.h"

typedef struct Ipcp_IP_Entry_Struct {
  Flag valid;
  uns16 tag;
  Addr last_line;   /* last line index accessed by this IP */
  int stride;       /* CS: line stride */
  uns8 conf;        /* CS: 2-bit confidence */
  uns16 sig;        /* CPLX: delta signature */
  int pf_stride;    /* stride the frontiers below were built for */
  Addr l1_frontier; /* furthest line already prefetched into the L1D */
  Addr mlc_frontier;/* furthest line already prefetched into the MLC */
} Ipcp_IP_Entry;

typedef struct Ipcp_DPT_Entry_Struct {
  int delta;
  uns8 conf;
} Ipcp_DPT_Entry;

typedef struct Ipcp_Region_Struct {
  Flag valid;
  Addr region;      /* line index >> 5 (2KB) */
  uns32 bitmap;     /* lines touched */
  uns8 count;
  int dir;          /* saturating +/- direction counter */
  Addr last_line;
  Counter lru;
} Ipcp_Region;

typedef struct Pref_IPCP_Struct {
  HWP_Info* hwp_info;
  HWP_Type type;
  Ipcp_IP_Entry* ipt;
  Ipcp_DPT_Entry* dpt;
  Ipcp_Region* rgn;
  Addr* rrf;
  uns8* rrf_cls;          /* class that issued each RRF line (IPCP_NCLS = already credited) */
  uns acc_issued[4];      /* per-class L1D prefetches issued this epoch */
  uns acc_useful[4];      /* per-class prefetched lines later hit by a demand load */
  uns8 acc_level[4];      /* 2 = full degree, 1 = half, 0 = minimum */
} Pref_IPCP;

#define IPCP_CLS_CS 0
#define IPCP_CLS_CPLX 1
#define IPCP_CLS_GS 2
#define IPCP_CLS_NL 3
#define IPCP_NCLS 4

void pref_ipcp_init(HWP* hwp);
void pref_ipcp_dl0_miss(Addr lineAddr, Addr loadPC);
void pref_ipcp_dl0_hit(Addr lineAddr, Addr loadPC);
void pref_ipcp_dl0_pref_hit(Addr lineAddr, Addr loadPC);

#endif /* __PREF_IPCP_H__ */
