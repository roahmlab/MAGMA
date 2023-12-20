//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// getdHdq_crb_coder.h
//
// Code generation for function 'getdHdq_crb_coder'
//

#pragma once

// Include files
#include "getdHdq_crb_coder_types.h"
#include "rtwtypes.h"
#include "coder_array.h"
#include "emlrt.h"
#include "mex.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

// Function Declarations
void getdHdq_crb_coder(const emlrtStack *sp, real_T N,
                       const coder::array<cell_wrap_0, 2U> &jtype,
                       const coder::array<cell_wrap_1, 2U> &Xtree,
                       const coder::array<real_T, 2U> &parent,
                       const coder::array<cell_wrap_1, 2U> &b_I,
                       const coder::array<real_T, 2U> &transmissionInertia,
                       const coder::array<real_T, 2U> &q,
                       const coder::array<real_T, 2U> &qd,
                       coder::array<real_T, 2U> &H,
                       coder::array<real_T, 3U> &dHdq);

// End of code generation (getdHdq_crb_coder.h)
