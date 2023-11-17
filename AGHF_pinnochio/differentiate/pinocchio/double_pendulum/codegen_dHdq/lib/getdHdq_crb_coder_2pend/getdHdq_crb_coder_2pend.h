//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// getdHdq_crb_coder_2pend.h
//
// Code generation for function 'getdHdq_crb_coder_2pend'
//

#ifndef GETDHDQ_CRB_CODER_2PEND_H
#define GETDHDQ_CRB_CODER_2PEND_H

// Include files
#include "getdHdq_crb_coder_2pend_types.h"
#include "rtwtypes.h"
#include "coder_array.h"
#include <cstddef>
#include <cstdlib>

// Function Declarations
extern void getdHdq_crb_coder_2pend(
    double N, const cell_wrap_0 jtype[2], const cell_wrap_1 Xtree[2],
    const double parent[2], const cell_wrap_1 b_I[2],
    const double transmissionInertia[2], const double q[2], const double qd[2],
    coder::array<double, 2U> &H, coder::array<double, 3U> &dHdq);

#endif
// End of code generation (getdHdq_crb_coder_2pend.h)
