//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// _coder_getdHdq_crb_coder_2pend_mex.cpp
//
// Code generation for function 'getdHdq_crb_coder_2pend'
//

// Include files
#include "_coder_getdHdq_crb_coder_2pend_mex.h"
#include "_coder_getdHdq_crb_coder_2pend_api.h"

// Function Definitions
void mexFunction(int32_T nlhs, mxArray *plhs[], int32_T nrhs,
                 const mxArray *prhs[])
{
  mexAtExit(&getdHdq_crb_coder_2pend_atexit);
  // Module initialization.
  getdHdq_crb_coder_2pend_initialize();
  // Dispatch the entry-point.
  unsafe_getdHdq_crb_coder_2pend_mexFunction(nlhs, plhs, nrhs, prhs);
  // Module termination.
  getdHdq_crb_coder_2pend_terminate();
}

emlrtCTX mexFunctionCreateRootTLS()
{
  emlrtCreateRootTLSR2022a(&emlrtRootTLSGlobal, &emlrtContextGlobal, nullptr, 1,
                           nullptr, "UTF-8", true);
  return emlrtRootTLSGlobal;
}

void unsafe_getdHdq_crb_coder_2pend_mexFunction(int32_T nlhs, mxArray *plhs[2],
                                                int32_T nrhs,
                                                const mxArray *prhs[8])
{
  emlrtStack st{
      nullptr, // site
      nullptr, // tls
      nullptr  // prev
  };
  const mxArray *outputs[2];
  int32_T i;
  st.tls = emlrtRootTLSGlobal;
  // Check for proper number of arguments.
  if (nrhs != 8) {
    emlrtErrMsgIdAndTxt(&st, "EMLRT:runTime:WrongNumberOfInputs", 5, 12, 8, 4,
                        23, "getdHdq_crb_coder_2pend");
  }
  if (nlhs > 2) {
    emlrtErrMsgIdAndTxt(&st, "EMLRT:runTime:TooManyOutputArguments", 3, 4, 23,
                        "getdHdq_crb_coder_2pend");
  }
  // Call the function.
  getdHdq_crb_coder_2pend_api(prhs, nlhs, outputs);
  // Copy over outputs to the caller.
  if (nlhs < 1) {
    i = 1;
  } else {
    i = nlhs;
  }
  emlrtReturnArrays(i, &plhs[0], &outputs[0]);
}

// End of code generation (_coder_getdHdq_crb_coder_2pend_mex.cpp)
