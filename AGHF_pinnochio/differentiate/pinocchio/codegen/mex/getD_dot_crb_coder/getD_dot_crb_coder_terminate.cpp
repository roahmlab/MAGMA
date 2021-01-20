/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * getD_dot_crb_coder_terminate.cpp
 *
 * Code generation for function 'getD_dot_crb_coder_terminate'
 *
 */

/* Include files */
#include "rt_nonfinite.h"
#include "getD_dot_crb_coder.h"
#include "getD_dot_crb_coder_terminate.h"
#include "_coder_getD_dot_crb_coder_mex.h"
#include "getD_dot_crb_coder_data.h"

/* Function Definitions */
void getD_dot_crb_coder_atexit()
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

void getD_dot_crb_coder_terminate()
{
  emlrtStack st = { NULL,              /* site */
    NULL,                              /* tls */
    NULL                               /* prev */
  };

  st.tls = emlrtRootTLSGlobal;
  emlrtLeaveRtStackR2012b(&st);
  emlrtDestroyRootTLS(&emlrtRootTLSGlobal);
}

/* End of code generation (getD_dot_crb_coder_terminate.cpp) */
