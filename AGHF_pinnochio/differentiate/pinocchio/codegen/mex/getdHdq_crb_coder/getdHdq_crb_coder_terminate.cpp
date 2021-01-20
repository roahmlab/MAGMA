/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * getdHdq_crb_coder_terminate.cpp
 *
 * Code generation for function 'getdHdq_crb_coder_terminate'
 *
 */

/* Include files */
#include "rt_nonfinite.h"
#include "getdHdq_crb_coder.h"
#include "getdHdq_crb_coder_terminate.h"
#include "_coder_getdHdq_crb_coder_mex.h"
#include "getdHdq_crb_coder_data.h"

/* Function Definitions */
void getdHdq_crb_coder_atexit()
{
  emlrtStack st = { NULL,              /* site */
    NULL,                              /* tls */
    NULL                               /* prev */
  };

  mexFunctionCreateRootTLS();
  st.tls = emlrtRootTLSGlobal;
  emlrtEnterRtStackR2012b(&st);
  emlrtLeaveRtStackR2012b(&st);
  emlrtDestroyRootTLS(&emlrtRootTLSGlobal);
  emlrtExitTimeCleanup(&emlrtContextGlobal);
}

void getdHdq_crb_coder_terminate()
{
  emlrtStack st = { NULL,              /* site */
    NULL,                              /* tls */
    NULL                               /* prev */
  };

  st.tls = emlrtRootTLSGlobal;
  emlrtLeaveRtStackR2012b(&st);
  emlrtDestroyRootTLS(&emlrtRootTLSGlobal);
}

/* End of code generation (getdHdq_crb_coder_terminate.cpp) */
