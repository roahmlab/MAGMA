//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// getdHdq_crb_coder_terminate.cpp
//
// Code generation for function 'getdHdq_crb_coder_terminate'
//

// Include files
#include "getdHdq_crb_coder_terminate.h"
#include "_coder_getdHdq_crb_coder_mex.h"
#include "getdHdq_crb_coder_data.h"
#include "rt_nonfinite.h"

// Function Definitions
void getdHdq_crb_coder_atexit()
{
  emlrtStack st{
      nullptr, // site
      nullptr, // tls
      nullptr  // prev
  };
  mexFunctionCreateRootTLS();
  st.tls = emlrtRootTLSGlobal;
  emlrtEnterRtStackR2012b(&st);
  emlrtDestroyRootTLS(&emlrtRootTLSGlobal);
  emlrtExitTimeCleanup(&emlrtContextGlobal);
}

void getdHdq_crb_coder_terminate()
{
  emlrtDestroyRootTLS(&emlrtRootTLSGlobal);
}

// End of code generation (getdHdq_crb_coder_terminate.cpp)
