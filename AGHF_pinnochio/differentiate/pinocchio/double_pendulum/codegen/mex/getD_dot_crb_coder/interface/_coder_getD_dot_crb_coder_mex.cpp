//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// _coder_getD_dot_crb_coder_mex.cpp
//
// Code generation for function '_coder_getD_dot_crb_coder_mex'
//

// Include files
#include "_coder_getD_dot_crb_coder_mex.h"
#include "_coder_getD_dot_crb_coder_api.h"
#include "getD_dot_crb_coder_data.h"
#include "getD_dot_crb_coder_initialize.h"
#include "getD_dot_crb_coder_terminate.h"
#include "rt_nonfinite.h"
#include <stdexcept>

void emlrtExceptionBridge();
void emlrtExceptionBridge()
{
  throw std::runtime_error("");
}
// Function Definitions
void getD_dot_crb_coder_mexFunction(int32_T nlhs, mxArray *plhs[2],
                                    int32_T nrhs, const mxArray *prhs[8])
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
                        18, "getD_dot_crb_coder");
  }
  if (nlhs > 2) {
    emlrtErrMsgIdAndTxt(&st, "EMLRT:runTime:TooManyOutputArguments", 3, 4, 18,
                        "getD_dot_crb_coder");
  }
  // Call the function.
  getD_dot_crb_coder_api(prhs, nlhs, outputs);
  // Copy over outputs to the caller.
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
  mexAtExit(&getD_dot_crb_coder_atexit);
  // Module initialization.
  getD_dot_crb_coder_initialize();
  try {
    // Dispatch the entry-point.
    getD_dot_crb_coder_mexFunction(nlhs, plhs, nrhs, prhs);
    // Module termination.
    getD_dot_crb_coder_terminate();
  } catch (...) {
    emlrtCleanupOnException((emlrtCTX *)emlrtRootTLSGlobal);
    throw;
  }
}

emlrtCTX mexFunctionCreateRootTLS()
{
  emlrtCreateRootTLSR2022a(&emlrtRootTLSGlobal, &emlrtContextGlobal, nullptr, 1,
                           (void *)&emlrtExceptionBridge, "UTF-8", true);
  return emlrtRootTLSGlobal;
}

// End of code generation (_coder_getD_dot_crb_coder_mex.cpp)
