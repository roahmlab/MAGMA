/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * _coder_getD_dot_crb_coder_mex.cpp
 *
 * Code generation for function '_coder_getD_dot_crb_coder_mex'
 *
 */

/* Include files */
#include "getD_dot_crb_coder.h"
#include "_coder_getD_dot_crb_coder_mex.h"
#include "getD_dot_crb_coder_terminate.h"
#include "_coder_getD_dot_crb_coder_api.h"
#include "getD_dot_crb_coder_initialize.h"
#include "getD_dot_crb_coder_data.h"

/* Function Declarations */
static void getD_dot_crb_coder_mexFunction(int32_T nlhs, mxArray *plhs[2],
  int32_T nrhs, const mxArray *prhs[8]);

/* Function Definitions */
static void getD_dot_crb_coder_mexFunction(int32_T nlhs, mxArray *plhs[2],
  int32_T nrhs, const mxArray *prhs[8])
{
  const mxArray *outputs[2];
  int32_T b_nlhs;
  emlrtStack st = { NULL,              /* site */
    NULL,                              /* tls */
    NULL                               /* prev */
  };

  st.tls = emlrtRootTLSGlobal;

  /* Check for proper number of arguments. */
  if (nrhs != 8) {
    emlrtErrMsgIdAndTxt(&st, "EMLRT:runTime:WrongNumberOfInputs", 5, 12, 8, 4,
                        18, "getD_dot_crb_coder");
  }

  if (nlhs > 2) {
    emlrtErrMsgIdAndTxt(&st, "EMLRT:runTime:TooManyOutputArguments", 3, 4, 18,
                        "getD_dot_crb_coder");
  }

  /* Call the function. */
  getD_dot_crb_coder_api(prhs, nlhs, outputs);

  /* Copy over outputs to the caller. */
  if (nlhs < 1) {
    b_nlhs = 1;
  } else {
    b_nlhs = nlhs;
  }

  emlrtReturnArrays(b_nlhs, plhs, outputs);
}

void mexFunction(int32_T nlhs, mxArray *plhs[], int32_T nrhs, const mxArray
                 *prhs[])
{
  mexAtExit(getD_dot_crb_coder_atexit);

  /* Module initialization. */
  getD_dot_crb_coder_initialize();

  /* Dispatch the entry-point. */
  getD_dot_crb_coder_mexFunction(nlhs, plhs, nrhs, prhs);

  /* Module termination. */
  getD_dot_crb_coder_terminate();
}

emlrtCTX mexFunctionCreateRootTLS()
{
  emlrtCreateRootTLS(&emlrtRootTLSGlobal, &emlrtContextGlobal, NULL, 1);
  return emlrtRootTLSGlobal;
}

/* End of code generation (_coder_getD_dot_crb_coder_mex.cpp) */
