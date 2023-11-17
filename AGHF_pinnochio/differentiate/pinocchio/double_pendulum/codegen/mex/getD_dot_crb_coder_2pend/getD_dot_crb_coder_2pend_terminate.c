/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * getD_dot_crb_coder_2pend_terminate.c
 *
 * Code generation for function 'getD_dot_crb_coder_2pend_terminate'
 *
 */

/* Include files */
#include "getD_dot_crb_coder_2pend_terminate.h"
#include "_coder_getD_dot_crb_coder_2pend_mex.h"
#include "getD_dot_crb_coder_2pend_data.h"
#include "rt_nonfinite.h"
#include <string.h>

/* Function Definitions */
void getD_dot_crb_coder_2pend_atexit(void)
{
  emlrtStack st = {
      NULL, /* site */
      NULL, /* tls */
      NULL  /* prev */
  };
  mexFunctionCreateRootTLS();
  st.tls = emlrtRootTLSGlobal;
  emlrtEnterRtStackR2012b(&st);
  emlrtDestroyRootTLS(&emlrtRootTLSGlobal);
  emlrtExitTimeCleanup(&emlrtContextGlobal);
}

void getD_dot_crb_coder_2pend_terminate(void)
{
  emlrtDestroyRootTLS(&emlrtRootTLSGlobal);
}

/* End of code generation (getD_dot_crb_coder_2pend_terminate.c) */
