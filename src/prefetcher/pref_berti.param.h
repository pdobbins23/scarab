/* CSE220 Lab 4 Part B: Berti-style L1D prefetcher parameters */
#ifndef __PREF_BERTI_PARAM_H__
#define __PREF_BERTI_PARAM_H__

#include "globals/global_types.h"

#define DEF_PARAM(name, variable, type, func, def, const) extern const type variable;
#include "pref_berti.param.def"
#undef DEF_PARAM

#endif
