//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// _coder_getdHdq_crb_coder_2pend_api.h
//
// Code generation for function 'getdHdq_crb_coder_2pend'
//

#ifndef _CODER_GETDHDQ_CRB_CODER_2PEND_API_H
#define _CODER_GETDHDQ_CRB_CODER_2PEND_API_H

// Include files
#include "coder_array_mex.h"
#include "emlrt.h"
#include "tmwtypes.h"
#include <algorithm>
#include <cstring>

// Type Definitions
struct cell_wrap_0 {
  char_T f1[2];
};

struct cell_wrap_1 {
  real_T f1[36];
};

// Variable Declarations
extern emlrtCTX emlrtRootTLSGlobal;
extern emlrtContext emlrtContextGlobal;

// Function Declarations
void getdHdq_crb_coder_2pend(real_T N, cell_wrap_0 jtype[2],
                             cell_wrap_1 Xtree[2], real_T parent[2],
                             cell_wrap_1 b_I[2], real_T transmissionInertia[2],
                             real_T q[2], real_T qd[2],
                             coder::array<real_T, 2U> *H,
                             coder::array<real_T, 3U> *dHdq);

void getdHdq_crb_coder_2pend_api(const mxArray *const prhs[8], int32_T nlhs,
                                 const mxArray *plhs[2]);

void getdHdq_crb_coder_2pend_atexit();

void getdHdq_crb_coder_2pend_initialize();

void getdHdq_crb_coder_2pend_terminate();

void getdHdq_crb_coder_2pend_xil_shutdown();

void getdHdq_crb_coder_2pend_xil_terminate();

#endif
// End of code generation (_coder_getdHdq_crb_coder_2pend_api.h)
