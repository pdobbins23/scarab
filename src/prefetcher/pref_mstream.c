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
 * File         : prefetcher/pref_mstream.c
 * Description  : CSE220 Lab 4 Part B: MLC stream prefetcher with private parameters.
 *
 * The stock stream prefetcher reads STREAM_LENGTH / STREAM_PREFETCH_N / STREAM_TRAIN_NUM
 * globally, so tuning it at the MLC also changes the golden_cove LLC stream prefetcher.
 * This type drives the same stream engine on its own instance with its own settings and
 * its own prefetcher id (so accuracy feedback is measured for the MLC instance alone).
 * Storage: 16 stream buffers + train filter, same as the stock stream prefetcher (<1KB).
 ***************************************************************************************/

#include "prefetcher/pref_mstream.h"

#include "globals/assert.h"
#include "globals/global_defs.h"
#include "globals/global_types.h"
#include "globals/global_vars.h"
#include "globals/utils.h"

#include "core.param.h"
#include "general.param.h"
#include "memory/memory.param.h"
#include "prefetcher/pref.param.h"
#include "prefetcher/pref_mstream.param.h"
#include "prefetcher/pref_mab.param.h"
#include "prefetcher/pref_stream.h"
#include "prefetcher/pref_mab.h"

#include "prefetcher/pref_common.h"
#include "statistics.h"

static Pref_Stream* mstream = NULL;

void pref_mstream_init(HWP* hwp) {
  if (!pref_hwp_enabled(hwp))
    return;
  ASSERTM(0, !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_DCACHE) &&
                 !pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UL1),
          "TYPE_MSTREAM is an MLC prefetcher: list it in --pref_mlc_prefetchers only\n");
  if (!pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UMLC))
    return;
  hwp->hwp_info->enabled = TRUE;
  HWP_Type dest = pref_hwp_instance_dest(hwp, PREF_TRAIN_LEVEL_UMLC);
  mstream = (Pref_Stream*)calloc(NUM_CORES, sizeof(Pref_Stream));
  for (uns p = 0; p < NUM_CORES; p++)
    mstream[p].type = dest;
  init_stream_core(hwp, mstream);
  for (uns p = 0; p < NUM_CORES; p++) {
    mstream[p].distance = PREF_MSTREAM_LENGTH;
    mstream[p].num_tosend = PREF_MSTREAM_PREFETCH_N;
    mstream[p].train_num = PREF_MSTREAM_TRAIN_NUM;
  }
}

static void mstream_train(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist, Flag create) {
  if (!mstream)
    return;
  Pref_Stream* s = &mstream[proc_id];
  pref_mab_tick(proc_id);
  if (PREF_MAB_ON)
    s->distance = pref_mab_distance(proc_id, PREF_MSTREAM_LENGTH);
  if (PREF_MSTREAM_THROTTLE == 1)
    pref_stream_throttle(s, proc_id);
  else if (PREF_MSTREAM_THROTTLE == 2)
    pref_stream_throttle_fb(s, proc_id);
  pref_stream_train(s, proc_id, lineAddr, loadPC, global_hist, create, TRUE);
}

void pref_mstream_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  mstream_train(proc_id, lineAddr, loadPC, global_hist, TRUE);
}

void pref_mstream_umlc_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  mstream_train(proc_id, lineAddr, loadPC, global_hist, FALSE);
}
