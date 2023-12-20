//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// getdHdq_crb_coder_initialize.cpp
//
// Code generation for function 'getdHdq_crb_coder_initialize'
//

// Include files
#include "getdHdq_crb_coder_initialize.h"
#include "_coder_getdHdq_crb_coder_mex.h"
#include "getdHdq_crb_coder_data.h"
#include "rt_nonfinite.h"

// Function Declarations
static void getdHdq_crb_coder_once();

// Function Definitions
static void getdHdq_crb_coder_once()
{
  mex_InitInfAndNan();
}

void getdHdq_crb_coder_initialize()
{
  emlrtStack st{
      nullptr, // site
      nullptr, // tls
      nullptr  // prev
  };
  mexFunctionCreateRootTLS();
  st.tls = emlrtRootTLSGlobal;
  emlrtBreakCheckR2012bFlagVar = emlrtGetBreakCheckFlagAddressR2022b(&st);
  emlrtClearAllocCountR2012b(&st, false, 0U, nullptr);
  emlrtEnterRtStackR2012b(&st);
  if (emlrtFirstTimeR2012b(emlrtRootTLSGlobal)) {
    getdHdq_crb_coder_once();
  }
}

// End of code generation (getdHdq_crb_coder_initialize.cpp)
