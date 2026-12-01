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
 * File         : prefetcher/pref_mstream.h
 * Description  : CSE220 Lab 4 Part B: MLC stream prefetcher with its own parameters.
 *                Reuses the stock stream engine (pref_stream.c) on a private instance so
 *                the MLC distance/degree/training can be tuned independently of the
 *                golden_cove LLC stream prefetcher, and optionally adapts its distance
 *                and degree from measured accuracy (feedback-directed prefetching).
 ***************************************************************************************/

#ifndef __PREF_MSTREAM_H__
#define __PREF_MSTREAM_H__

#include "pref_common.h"

void pref_mstream_init(HWP* hwp);
void pref_mstream_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_mstream_umlc_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);

#endif
