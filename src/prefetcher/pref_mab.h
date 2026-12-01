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
 * File         : prefetcher/pref_mab.h
 * Description  : CSE220 Lab 4 Part B: multi-armed-bandit controller that picks the MLC
 *                prefetcher ensemble at runtime (after Gerogiannis & Torrellas,
 *                "Micro-Armed Bandit", MICRO 2023).
 ***************************************************************************************/

#ifndef __PREF_MAB_H__
#define __PREF_MAB_H__

#include "globals/global_types.h"

/* Called from the MLC stream (mstream) training hook; ends an epoch when due. */
void pref_mab_tick(uns8 proc_id);
/* Current arm's settings. With the bandit off they return the static defaults. */
uns pref_mab_distance(uns8 proc_id, uns dflt);
Flag pref_mab_spp_on(uns8 proc_id);
Flag pref_mab_bingo_on(uns8 proc_id);
Flag pref_mab_tmp_on(uns8 proc_id);
Flag pref_mab_tmp_l1(uns8 proc_id);
uns pref_dram_util(uns8 proc_id);
Flag pref_mab_tmpdest_live(uns8 proc_id);
/* L1D (IPCP) bandit; with it off they return the static defaults. */
uns pref_mab_l1_cs_deg(uns8 proc_id, uns dflt);
Flag pref_mab_l1_cplx_on(uns8 proc_id);
Flag pref_mab_l1_on(uns8 proc_id);

#endif
