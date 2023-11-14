/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * _coder_getD_dot_crb_coder_2pend_mex.c
 *
 * Code generation for function '_coder_getD_dot_crb_coder_2pend_mex'
 *
 */

/* Include files */
#include "_coder_getD_dot_crb_coder_2pend_mex.h"
#include "_coder_getD_dot_crb_coder_2pend_api.h"
#include "getD_dot_crb_coder_2pend_data.h"
#include "getD_dot_crb_coder_2pend_initialize.h"
#include "getD_dot_crb_coder_2pend_terminate.h"
#include "rt_nonfinite.h"
#include <string.h>

/* Function Definitions */
void getD_dot_crb_coder_2pend_mexFunction(int32_T nlhs, mxArray *plhs[2],
                                          int32_T nrhs, const mxArray *prhs[8])
{
  emlrtStack st = {
      NULL, /* site */
      NULL, /* tls */
      NULL  /* prev */
  };
  const mxArray *outputs[2];
  int32_T i;
  st.tls = emlrtRootTLSGlobal;
  /* Check for proper number of arguments. */
  if (nrhs != 8) {
    emlrtErrMsgIdAndTxt(&st, "EMLRT:runTime:WrongNumberOfInputs", 5, 12, 8, 4,
                        24, "getD_dot_crb_coder_2pend");
  }
  if (nlhs > 2) {
    emlrtErrMsgIdAndTxt(&st, "EMLRT:runTime:TooManyOutputArguments", 3, 4, 24,
                        "getD_dot_crb_coder_2pend");
  }
  /* Call the function. */
  getD_dot_crb_coder_2pend_api(prhs, nlhs, outputs);
  /* Copy over outputs to the caller. */
  if (nlhs < 1) {
    i = 1;
  } else {
    i = nlhs;
  }
  emlrtReturnArrays(i, &plhs[0], &outputs[0]);
}

void mexFunction(int32_T nlhs, mxArray *plhs[], int32_T nrhs,
                 const mxArray *prhs[])
{
  mexAtExit(&getD_dot_crb_coder_2pend_atexit);
  /* Module initialization. */
  getD_dot_crb_coder_2pend_initialize();
  /* Dispatch the entry-point. */
  getD_dot_crb_coder_2pend_mexFunction(nlhs, plhs, nrhs, prhs);
  /* Module termination. */
  getD_dot_crb_coder_2pend_terminate();
}

emlrtCTX mexFunctionCreateRootTLS(void)
{
  emlrtCreateRootTLSR2022a(&emlrtRootTLSGlobal, &emlrtContextGlobal, NULL, 1,
                           NULL, "UTF-8", true);
  return emlrtRootTLSGlobal;
}

/* End of code generation (_coder_getD_dot_crb_coder_2pend_mex.c) */
