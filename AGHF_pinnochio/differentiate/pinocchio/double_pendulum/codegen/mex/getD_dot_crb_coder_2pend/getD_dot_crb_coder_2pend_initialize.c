/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * getD_dot_crb_coder_2pend_initialize.c
 *
 * Code generation for function 'getD_dot_crb_coder_2pend_initialize'
 *
 */

/* Include files */
#include "getD_dot_crb_coder_2pend_initialize.h"
#include "_coder_getD_dot_crb_coder_2pend_mex.h"
#include "getD_dot_crb_coder_2pend_data.h"
#include "rt_nonfinite.h"
#include <string.h>

/* Function Declarations */
static void getD_dot_crb_coder_2pend_once(void);

/* Function Definitions */
static void getD_dot_crb_coder_2pend_once(void)
{
  mex_InitInfAndNan();
}

void getD_dot_crb_coder_2pend_initialize(void)
{
  emlrtStack st = {
      NULL, /* site */
      NULL, /* tls */
      NULL  /* prev */
  };
  mexFunctionCreateRootTLS();
  st.tls = emlrtRootTLSGlobal;
  emlrtBreakCheckR2012bFlagVar = emlrtGetBreakCheckFlagAddressR2022b(&st);
  emlrtClearAllocCountR2012b(&st, false, 0U, NULL);
  emlrtEnterRtStackR2012b(&st);
  if (emlrtFirstTimeR2012b(emlrtRootTLSGlobal)) {
    getD_dot_crb_coder_2pend_once();
  }
}

/* End of code generation (getD_dot_crb_coder_2pend_initialize.c) */
