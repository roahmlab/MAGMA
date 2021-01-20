/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * getdHdq_crb_coder.cpp
 *
 * Code generation for function 'getdHdq_crb_coder'
 *
 */

/* Include files */
#include "mwmathutil.h"
#include "rt_nonfinite.h"
#include "getdHdq_crb_coder.h"
#include "getdHdq_crb_coder_emxutil.h"
#include "d_jcalc.h"
#include "getdHdq_crb_coder_data.h"

/* Variable Definitions */
static emlrtRSInfo emlrtRSI = { 60,    /* lineNo */
  "getdHdq_crb_coder",                 /* fcnName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pathName */
};

static emlrtRTEInfo emlrtRTEI = { 20,  /* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo b_emlrtRTEI = { 98,/* lineNo */
  16,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo c_emlrtRTEI = { 95,/* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo d_emlrtRTEI = { 32,/* lineNo */
  5,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo e_emlrtRTEI = { 123,/* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo f_emlrtRTEI = { 101,/* lineNo */
  5,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo g_emlrtRTEI = { 33,/* lineNo */
  5,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo h_emlrtRTEI = { 124,/* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo i_emlrtRTEI = { 130,/* lineNo */
  3,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo j_emlrtRTEI = { 17,/* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo k_emlrtRTEI = { 18,/* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo l_emlrtRTEI = { 19,/* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo m_emlrtRTEI = { 23,/* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo n_emlrtRTEI = { 24,/* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo o_emlrtRTEI = { 25,/* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo p_emlrtRTEI = { 98,/* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtBCInfo emlrtBCI = { -1,    /* iFirst */
  -1,                                  /* iLast */
  152,                                 /* lineNo */
  17,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo b_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  133,                                 /* lineNo */
  13,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo c_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  85,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx{i}",                           /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo d_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  150,                                 /* lineNo */
  44,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo e_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  150,                                 /* lineNo */
  29,                                  /* colNo */
  "dXupdq",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo f_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  152,                                 /* lineNo */
  26,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo g_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  157,                                 /* lineNo */
  14,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo h_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  32,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo i_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  85,                                  /* lineNo */
  32,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo j_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  40,                                  /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo k_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  85,                                  /* lineNo */
  40,                                  /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo l_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  133,                                 /* lineNo */
  24,                                  /* colNo */
  "dICdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo m_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  53,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo n_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  36,                                  /* colNo */
  "v",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo o_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  31,                                  /* colNo */
  "dXupdq",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo p_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  84,                                  /* lineNo */
  28,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo q_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  61,                                  /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo r_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  84,                                  /* lineNo */
  36,                                  /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo s_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  145,                                 /* colNo */
  "dXupdq",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo t_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  135,                                 /* colNo */
  "IC",                                /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo u_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  128,                                 /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo v_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  119,                                 /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo w_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  95,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo x_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  86,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo y_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  79,                                  /* colNo */
  "IC",                                /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ab_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  72,                                  /* colNo */
  "dXupdq",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo bb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  115,                                 /* lineNo */
  93,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo cb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  115,                                 /* lineNo */
  69,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo db_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  105,                                 /* colNo */
  "dICdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo eb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  115,                                 /* lineNo */
  79,                                  /* colNo */
  "dICdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo fb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  45,                                  /* colNo */
  "dICdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo gb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  115,                                 /* lineNo */
  45,                                  /* colNo */
  "dICdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo hb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  127,                                 /* lineNo */
  11,                                  /* colNo */
  "IC",                                /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ib_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  76,                                  /* lineNo */
  21,                                  /* colNo */
  "v",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo jb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  76,                                  /* lineNo */
  16,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo kb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  68,                                  /* lineNo */
  29,                                  /* colNo */
  "Xtree",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo lb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  65,                                  /* lineNo */
  23,                                  /* colNo */
  "Xtree",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo mb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  108,                                 /* lineNo */
  55,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo nb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  108,                                 /* lineNo */
  48,                                  /* colNo */
  "IC",                                /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ob_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  108,                                 /* lineNo */
  41,                                  /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo pb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  59,                                  /* lineNo */
  14,                                  /* colNo */
  "jtype",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo qb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  164,                                 /* lineNo */
  39,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo rb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  164,                                 /* lineNo */
  25,                                  /* colNo */
  "S",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo r_emlrtRTEI = { 163,/* lineNo */
  13,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtBCInfo sb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  159,                                 /* lineNo */
  18,                                  /* colNo */
  "S",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo emlrtDCI = { 159,   /* lineNo */
  18,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo tb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  152,                                 /* lineNo */
  40,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ub_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  150,                                 /* lineNo */
  17,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo vb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  150,                                 /* lineNo */
  58,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo s_emlrtRTEI = { 148,/* lineNo */
  13,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtBCInfo wb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  142,                                 /* lineNo */
  37,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo xb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  142,                                 /* lineNo */
  23,                                  /* colNo */
  "S",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo t_emlrtRTEI = { 141,/* lineNo */
  11,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtBCInfo yb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  138,                                 /* lineNo */
  16,                                  /* colNo */
  "S",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ac_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  133,                                 /* lineNo */
  40,                                  /* colNo */
  "S",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo bc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  133,                                 /* lineNo */
  31,                                  /* colNo */
  "dICdq{i}",                          /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo u_emlrtRTEI = { 132,/* lineNo */
  11,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtBCInfo cc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  127,                                 /* lineNo */
  20,                                  /* colNo */
  "S",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo v_emlrtRTEI = { 126,/* lineNo */
  9,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtBCInfo dc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  115,                                 /* lineNo */
  34,                                  /* colNo */
  "dICdq{parent(i)}",                  /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo b_emlrtDCI = { 115, /* lineNo */
  19,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo ec_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  115,                                 /* lineNo */
  86,                                  /* colNo */
  "dICdq{i}",                          /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo fc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  115,                                 /* lineNo */
  60,                                  /* colNo */
  "dICdq{parent(i)}",                  /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo c_emlrtDCI = { 115, /* lineNo */
  45,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo gc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  34,                                  /* colNo */
  "dICdq{parent(i)}",                  /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo d_emlrtDCI = { 113, /* lineNo */
  19,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo hc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  112,                                 /* colNo */
  "dICdq{i}",                          /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ic_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  60,                                  /* colNo */
  "dICdq{parent(i)}",                  /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo e_emlrtDCI = { 113, /* lineNo */
  45,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtRTEInfo w_emlrtRTEI = { 111,/* lineNo */
  13,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo x_emlrtRTEI = { 106,/* lineNo */
  9,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo y_emlrtRTEI = { 100,/* lineNo */
  9,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtBCInfo jc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  85,                                  /* lineNo */
  53,                                  /* colNo */
  "dvdx{parent(i)}",                   /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo f_emlrtDCI = { 85,  /* lineNo */
  40,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo kc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  84,                                  /* lineNo */
  49,                                  /* colNo */
  "dvdx{parent(i)}",                   /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo g_emlrtDCI = { 84,  /* lineNo */
  36,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo lc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx{i}",                           /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo mc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  66,                                  /* colNo */
  "S",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo nc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  53,                                  /* colNo */
  "dvdx{parent(i)}",                   /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo h_emlrtDCI = { 82,  /* lineNo */
  40,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo oc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx{i}",                           /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo pc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  74,                                  /* colNo */
  "dvdx{parent(i)}",                   /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo i_emlrtDCI = { 81,  /* lineNo */
  61,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo j_emlrtDCI = { 81,  /* lineNo */
  36,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtRTEInfo ab_emlrtRTEI = { 79,/* lineNo */
  13,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtDCInfo k_emlrtDCI = { 76,  /* lineNo */
  21,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo qc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  73,                                  /* lineNo */
  15,                                  /* colNo */
  "dvdx{i}",                           /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo rc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  73,                                  /* lineNo */
  28,                                  /* colNo */
  "S",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo sc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  64,                                  /* lineNo */
  18,                                  /* colNo */
  "qd",                                /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo tc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  64,                                  /* lineNo */
  12,                                  /* colNo */
  "S",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo bb_emlrtRTEI = { 41,/* lineNo */
  9,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtRTEInfo cb_emlrtRTEI = { 27,/* lineNo */
  9,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m"/* pName */
};

static emlrtDCInfo l_emlrtDCI = { 17,  /* lineNo */
  14,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo m_emlrtDCI = { 17,  /* lineNo */
  14,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  4                                    /* checkKind */
};

static emlrtBCInfo uc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  84,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx{i}",                           /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo n_emlrtDCI = { 20,  /* lineNo */
  19,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo o_emlrtDCI = { 20,  /* lineNo */
  1,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo vc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  28,                                  /* lineNo */
  5,                                   /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo wc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  29,                                  /* lineNo */
  5,                                   /* colNo */
  "v",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo xc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  30,                                  /* lineNo */
  5,                                   /* colNo */
  "fvp",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo yc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  31,                                  /* lineNo */
  5,                                   /* colNo */
  "dXupdq",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo p_emlrtDCI = { 32,  /* lineNo */
  21,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo ad_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  32,                                  /* lineNo */
  5,                                   /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo q_emlrtDCI = { 101, /* lineNo */
  22,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo r_emlrtDCI = { 33,  /* lineNo */
  23,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo bd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  101,                                 /* lineNo */
  5,                                   /* colNo */
  "dICdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo s_emlrtDCI = { 101, /* lineNo */
  5,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo t_emlrtDCI = { 123, /* lineNo */
  11,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo cd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  33,                                  /* lineNo */
  5,                                   /* colNo */
  "dfvpdx",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo dd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  107,                                 /* lineNo */
  6,                                   /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ed_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  60,                                  /* lineNo */
  49,                                  /* colNo */
  "q",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo fd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  60,                                  /* lineNo */
  25,                                  /* colNo */
  "S",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo u_emlrtDCI = { 124, /* lineNo */
  14,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo gd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  65,                                  /* lineNo */
  3,                                   /* colNo */
  "Xup",                               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo hd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  108,                                 /* lineNo */
  21,                                  /* colNo */
  "IC",                                /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo v_emlrtDCI = { 108, /* lineNo */
  21,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo id_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  108,                                 /* lineNo */
  21,                                  /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo jd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  108,                                 /* lineNo */
  5,                                   /* colNo */
  "IC",                                /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo w_emlrtDCI = { 108, /* lineNo */
  5,                                   /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo kd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  108,                                 /* lineNo */
  5,                                   /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ld_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  68,                                  /* lineNo */
  3,                                   /* colNo */
  "dXupdq",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo md_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  71,                                  /* lineNo */
  6,                                   /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo nd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  76,                                  /* lineNo */
  21,                                  /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo od_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  72,                                  /* lineNo */
  5,                                   /* colNo */
  "v",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo x_emlrtDCI = { 130, /* lineNo */
  17,                                  /* colNo */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo pd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  115,                                 /* lineNo */
  45,                                  /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo qd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  45,                                  /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo rd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  115,                                 /* lineNo */
  19,                                  /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo sd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  19,                                  /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo td_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  76,                                  /* lineNo */
  5,                                   /* colNo */
  "v",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ud_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  84,                                  /* lineNo */
  36,                                  /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo vd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  61,                                  /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo wd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  36,                                  /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo xd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  138,                                 /* lineNo */
  27,                                  /* colNo */
  "transmissionInertia",               /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo yd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  138,                                 /* lineNo */
  3,                                   /* colNo */
  "H",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ae_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  85,                                  /* lineNo */
  40,                                  /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo be_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  146,                                 /* lineNo */
  9,                                   /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ce_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  142,                                 /* lineNo */
  5,                                   /* colNo */
  "dHdq",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo de_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  40,                                  /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ee_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  158,                                 /* lineNo */
  9,                                   /* colNo */
  "parent",                            /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo fe_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  159,                                 /* lineNo */
  5,                                   /* colNo */
  "H",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ge_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  160,                                 /* lineNo */
  14,                                  /* colNo */
  "H",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo he_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  160,                                 /* lineNo */
  5,                                   /* colNo */
  "H",                                 /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ie_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  164,                                 /* lineNo */
  7,                                   /* colNo */
  "dHdq",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo je_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  165,                                 /* lineNo */
  21,                                  /* colNo */
  "dHdq",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ke_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  165,                                 /* lineNo */
  7,                                   /* colNo */
  "dHdq",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo le_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  73,                                  /* lineNo */
  15,                                  /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo me_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  73,                                  /* lineNo */
  5,                                   /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ne_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  115,                                 /* lineNo */
  34,                                  /* colNo */
  "dICdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo oe_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  84,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo pe_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  115,                                 /* lineNo */
  13,                                  /* colNo */
  "dICdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo qe_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  84,                                  /* lineNo */
  9,                                   /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo re_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo se_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  9,                                   /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo te_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  85,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ue_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  34,                                  /* colNo */
  "dICdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ve_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  85,                                  /* lineNo */
  9,                                   /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo we_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo xe_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  113,                                 /* lineNo */
  13,                                  /* colNo */
  "dICdq",                             /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ye_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  9,                                   /* colNo */
  "dvdx",                              /* aName */
  "getdHdq_crb_coder",                 /* fName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio/getdHdq_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

/* Function Definitions */
void getdHdq_crb_coder(const emlrtStack *sp, real_T N, const
  emxArray_cell_wrap_0 *jtype, const emxArray_cell_wrap_1 *Xtree, const
  emxArray_real_T *parent, const emxArray_cell_wrap_1 *b_I, const
  emxArray_real_T *transmissionInertia, const emxArray_real_T *q, const
  emxArray_real_T *qd, emxArray_real_T *H, emxArray_real_T *dHdq)
{
  emxArray_real_T *S;
  int32_T i0;
  int32_T i1;
  int32_T loop_ub_tmp;
  emxArray_cell_wrap_1 *Xup;
  emxArray_cell_wrap_2 *v;
  emxArray_cell_wrap_2 *fvp;
  emxArray_cell_wrap_1 *dXupdq;
  emxArray_cell_wrap_3 *dvdx;
  emxArray_cell_wrap_3 *dfvpdx;
  int32_T i;
  int32_T i2;
  emxArray_cell_wrap_1 *IC;
  int32_T loop_ub;
  real_T d0;
  emxArray_cell_wrap_4 *dICdq;
  int32_T b_loop_ub_tmp;
  real_T b_i;
  int32_T i3;
  real_T XJ[36];
  real_T dXJdq[36];
  real_T ddXJddq[36];
  int32_T i4;
  real_T b_qd;
  real_T vJ[6];
  emxArray_real_T *dfhdq;
  int32_T i5;
  int32_T i6;
  int32_T j;
  real_T b_j;
  real_T b_Xup[6];
  uint32_T u0;
  int32_T exitg1;
  real_T b_dXupdq[6];
  emlrtStack st;
  st.prev = sp;
  st.tls = sp->tls;
  emlrtHeapReferenceStackEnterFcnR2012b(sp);
  emxInit_real_T(sp, &S, 2, &emlrtRTEI, true);

  /* A function to get the mass matrix and it's derivative based featherstone's */
  /* implementation of the Composite Rigid Body Algorithm. This function has */
  /* been modified to be able to be acccepted by matlab coder. */
  /*  get_gravity(model);%get_gravity(model); */
  /*  variables that need to be differentiated: */
  /*  1. Xup (Xup{i} -> q{i}) */
  /*  2. fvp (fvp{i} -> q{1:i}, qd{1:i}) */
  /*  3. IC  (IC{i}  -> q{1:i}) */
  if (!(N >= 0.0)) {
    emlrtNonNegativeCheckR2012b(N, &m_emlrtDCI, sp);
  }

  if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
    emlrtIntegerCheckR2012b(N, &l_emlrtDCI, sp);
  }

  i0 = S->size[0] * S->size[1];
  S->size[0] = 6;
  if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
    emlrtIntegerCheckR2012b(N, &n_emlrtDCI, sp);
  }

  i1 = static_cast<int32_T>(N);
  S->size[1] = i1;
  emxEnsureCapacity_real_T(sp, S, i0, &emlrtRTEI);
  if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
    emlrtIntegerCheckR2012b(N, &o_emlrtDCI, sp);
  }

  loop_ub_tmp = 6 * i1;
  for (i0 = 0; i0 < loop_ub_tmp; i0++) {
    S->data[i0] = 0.0;
  }

  emxInit_cell_wrap_1(sp, &Xup, 2, &j_emlrtRTEI, true);
  emxInit_cell_wrap_2(sp, &v, 2, &k_emlrtRTEI, true);
  emxInit_cell_wrap_2(sp, &fvp, 2, &l_emlrtRTEI, true);
  emxInit_cell_wrap_1(sp, &dXupdq, 2, &m_emlrtRTEI, true);
  emxInit_cell_wrap_3(sp, &dvdx, 2, &n_emlrtRTEI, true);
  emxInit_cell_wrap_3(sp, &dfvpdx, 2, &o_emlrtRTEI, true);
  emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
    &cb_emlrtRTEI, sp);
  i0 = Xup->size[0] * Xup->size[1];
  Xup->size[0] = 1;
  Xup->size[1] = i1;
  emxEnsureCapacity_cell_wrap_1(sp, Xup, i0, &b_emlrtRTEI);
  i0 = v->size[0] * v->size[1];
  v->size[0] = 1;
  v->size[1] = i1;
  emxEnsureCapacity_cell_wrap_2(sp, v, i0, &b_emlrtRTEI);
  i0 = fvp->size[0] * fvp->size[1];
  fvp->size[0] = 1;
  fvp->size[1] = i1;
  emxEnsureCapacity_cell_wrap_2(sp, fvp, i0, &b_emlrtRTEI);
  i0 = dXupdq->size[0] * dXupdq->size[1];
  dXupdq->size[0] = 1;
  dXupdq->size[1] = i1;
  emxEnsureCapacity_cell_wrap_1(sp, dXupdq, i0, &b_emlrtRTEI);
  i0 = dvdx->size[0] * dvdx->size[1];
  dvdx->size[0] = 1;
  dvdx->size[1] = i1;
  emxEnsureCapacity_cell_wrap_3(sp, dvdx, i0, &b_emlrtRTEI);
  i0 = dfvpdx->size[0] * dfvpdx->size[1];
  dfvpdx->size[0] = 1;
  dfvpdx->size[1] = i1;
  emxEnsureCapacity_cell_wrap_3(sp, dfvpdx, i0, &b_emlrtRTEI);
  for (i = 0; i < i1; i++) {
    i0 = Xup->size[1] - 1;
    for (i2 = 0; i2 < 36; i2++) {
      if (i > i0) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i0, &vc_emlrtBCI, sp);
      }

      Xup->data[i].f1[i2] = 0.0;
    }

    i0 = v->size[1] - 1;
    for (i2 = 0; i2 < 6; i2++) {
      if (i > i0) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i0, &wc_emlrtBCI, sp);
      }

      v->data[i].f1[i2] = 0.0;
    }

    i0 = fvp->size[1] - 1;
    for (i2 = 0; i2 < 6; i2++) {
      if (i > i0) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i0, &xc_emlrtBCI, sp);
      }

      fvp->data[i].f1[i2] = 0.0;
    }

    i0 = dXupdq->size[1] - 1;
    for (i2 = 0; i2 < 36; i2++) {
      if (i > i0) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i0, &yc_emlrtBCI, sp);
      }

      dXupdq->data[i].f1[i2] = 0.0;
    }

    d0 = 2.0 * N;
    if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
      emlrtIntegerCheckR2012b(d0, &p_emlrtDCI, sp);
    }

    b_loop_ub_tmp = static_cast<int32_T>(d0);
    loop_ub = 6 * b_loop_ub_tmp - 1;
    i0 = dvdx->size[1] - 1;
    if (i > i0) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i0, &ad_emlrtBCI, sp);
    }

    i0 = dvdx->data[i].f1->size[0] * dvdx->data[i].f1->size[1];
    dvdx->data[i].f1->size[0] = 6;
    i2 = dvdx->size[1] - 1;
    if (i > i2) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i2, &ad_emlrtBCI, sp);
    }

    dvdx->data[i].f1->size[1] = b_loop_ub_tmp;
    emxEnsureCapacity_real_T(sp, dvdx->data[i].f1, i0, &d_emlrtRTEI);
    i0 = dvdx->size[1] - 1;
    i2 = dvdx->size[1] - 1;
    if (i > i2) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i2, &ad_emlrtBCI, sp);
    }

    i2 = dvdx->size[1] - 1;
    if (i > i2) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i2, &ad_emlrtBCI, sp);
    }

    for (i2 = 0; i2 <= loop_ub; i2++) {
      if (i > i0) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i0, &ad_emlrtBCI, sp);
      }

      dvdx->data[i].f1->data[i2] = 0.0;
    }

    d0 = 2.0 * N;
    if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
      emlrtIntegerCheckR2012b(d0, &r_emlrtDCI, sp);
    }

    b_loop_ub_tmp = static_cast<int32_T>(d0);
    loop_ub = 6 * b_loop_ub_tmp - 1;
    i0 = dfvpdx->size[1] - 1;
    if (i > i0) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i0, &cd_emlrtBCI, sp);
    }

    i0 = dfvpdx->data[i].f1->size[0] * dfvpdx->data[i].f1->size[1];
    dfvpdx->data[i].f1->size[0] = 6;
    i2 = dfvpdx->size[1] - 1;
    if (i > i2) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i2, &cd_emlrtBCI, sp);
    }

    dfvpdx->data[i].f1->size[1] = b_loop_ub_tmp;
    emxEnsureCapacity_real_T(sp, dfvpdx->data[i].f1, i0, &g_emlrtRTEI);
    i0 = dfvpdx->size[1] - 1;
    i2 = dfvpdx->size[1] - 1;
    if (i > i2) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i2, &cd_emlrtBCI, sp);
    }

    i2 = dfvpdx->size[1] - 1;
    if (i > i2) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i2, &cd_emlrtBCI, sp);
    }

    for (i2 = 0; i2 <= loop_ub; i2++) {
      if (i > i0) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i0, &cd_emlrtBCI, sp);
      }

      dfvpdx->data[i].f1->data[i2] = 0.0;
    }

    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b(sp);
    }
  }

  emxFree_cell_wrap_3(&dfvpdx);
  emxFree_cell_wrap_2(&fvp);
  emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
    &bb_emlrtRTEI, sp);
  for (i = 0; i < i1; i++) {
    /*      switch jtype{i} */
    /*        case 'x' */
    /*          jt = 'Rx'; */
    /*        case 'y' */
    /*          jt = 'Ry'; */
    /*        case 'z' */
    /*          jt = 'Rz'; */
    /*        case 'a' */
    /*          jt = '-Rx'; */
    /*        case 'b' */
    /*          jt = '-Ry'; */
    /*        case 'c' */
    /*          jt = '-Rz'; */
    /*        otherwise */
    /*          error('Unrecognized joint type!'); */
    /*      end */
    i0 = jtype->size[1] - 1;
    if (i > i0) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i0, &pb_emlrtBCI, sp);
    }

    i0 = q->size[0] * q->size[1];
    i2 = 1 + i;
    if ((i2 < 1) || (i2 > i0)) {
      emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &ed_emlrtBCI, sp);
    }

    i0 = S->size[1];
    i3 = 1 + i;
    if ((i3 < 1) || (i3 > i0)) {
      emlrtDynamicBoundsCheckR2012b(i3, 1, i0, &fd_emlrtBCI, sp);
    }

    st.site = &emlrtRSI;
    d_jcalc(&st, jtype->data[i].f1, q->data[i2 - 1], XJ, dXJdq, ddXJddq,
            *(real_T (*)[6])&S->data[6 * (i3 - 1)]);
    i0 = S->size[1];
    i2 = 1 + i;
    if ((i2 < 1) || (i2 > i0)) {
      emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &tc_emlrtBCI, sp);
    }

    i0 = qd->size[0] * qd->size[1];
    i2 = 1 + i;
    if ((i2 < 1) || (i2 > i0)) {
      emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &sc_emlrtBCI, sp);
    }

    b_qd = qd->data[i];
    for (i0 = 0; i0 < 6; i0++) {
      vJ[i0] = S->data[i0 + 6 * i] * b_qd;
    }

    i0 = Xtree->size[1] - 1;
    if (i > i0) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i0, &lb_emlrtBCI, sp);
    }

    i0 = Xup->size[1] - 1;
    for (i2 = 0; i2 < 6; i2++) {
      for (i3 = 0; i3 < 6; i3++) {
        if (i > i0) {
          emlrtDynamicBoundsCheckR2012b(i, 0, i0, &gd_emlrtBCI, sp);
        }

        i4 = i2 + 6 * i3;
        Xup->data[i].f1[i4] = 0.0;
        for (i5 = 0; i5 < 6; i5++) {
          if (i > i0) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i0, &gd_emlrtBCI, sp);
          }

          Xup->data[i].f1[i4] += XJ[i2 + 6 * i5] * Xtree->data[i].f1[i5 + 6 * i3];
        }
      }
    }

    i0 = Xtree->size[1] - 1;
    if (i > i0) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i0, &kb_emlrtBCI, sp);
    }

    i0 = dXupdq->size[1] - 1;
    for (i2 = 0; i2 < 6; i2++) {
      for (i3 = 0; i3 < 6; i3++) {
        if (i > i0) {
          emlrtDynamicBoundsCheckR2012b(i, 0, i0, &ld_emlrtBCI, sp);
        }

        i4 = i2 + 6 * i3;
        dXupdq->data[i].f1[i4] = 0.0;
        for (i5 = 0; i5 < 6; i5++) {
          if (i > i0) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i0, &ld_emlrtBCI, sp);
          }

          dXupdq->data[i].f1[i4] += dXJdq[i2 + 6 * i5] * Xtree->data[i].f1[i5 +
            6 * i3];
        }
      }
    }

    i0 = parent->size[1];
    i2 = 1 + i;
    if ((i2 < 1) || (i2 > i0)) {
      emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &md_emlrtBCI, sp);
    }

    if (parent->data[i2 - 1] == 0.0) {
      i0 = v->size[1] - 1;
      for (i2 = 0; i2 < 6; i2++) {
        if (i > i0) {
          emlrtDynamicBoundsCheckR2012b(i, 0, i0, &od_emlrtBCI, sp);
        }

        v->data[i].f1[i2] = vJ[i2];
      }

      i0 = dvdx->size[1] - 1;
      i2 = dvdx->size[1] - 1;
      if (i > i2) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i2, &le_emlrtBCI, sp);
      }

      i2 = dvdx->data[i].f1->size[1];
      i3 = S->size[1];
      i4 = 1 + i;
      if ((i4 < 1) || (i4 > i3)) {
        emlrtDynamicBoundsCheckR2012b(i4, 1, i3, &rc_emlrtBCI, sp);
      }

      i3 = static_cast<int32_T>(((1.0 + static_cast<real_T>(i)) + N));
      if ((i3 < 1) || (i3 > i2)) {
        emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &qc_emlrtBCI, sp);
      }

      for (i2 = 0; i2 < 6; i2++) {
        if (i > i0) {
          emlrtDynamicBoundsCheckR2012b(i, 0, i0, &me_emlrtBCI, sp);
        }

        dvdx->data[i].f1->data[i2 + 6 * (i3 - 1)] = S->data[i2 + 6 * (i4 - 1)];
      }
    } else {
      i0 = Xup->size[1] - 1;
      if (i > i0) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i0, &jb_emlrtBCI, sp);
      }

      i0 = v->size[1] - 1;
      i2 = parent->size[1];
      i3 = 1 + i;
      if ((i3 < 1) || (i3 > i2)) {
        emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &nd_emlrtBCI, sp);
      }

      d0 = parent->data[i3 - 1];
      if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
        emlrtIntegerCheckR2012b(d0, &k_emlrtDCI, sp);
      }

      i2 = static_cast<int32_T>(d0) - 1;
      if ((i2 < 0) || (i2 > i0)) {
        emlrtDynamicBoundsCheckR2012b(i2, 0, i0, &ib_emlrtBCI, sp);
      }

      i0 = v->size[1] - 1;
      for (i2 = 0; i2 < 6; i2++) {
        d0 = 0.0;
        for (i3 = 0; i3 < 6; i3++) {
          d0 += Xup->data[i].f1[i2 + 6 * i3] * v->data[static_cast<int32_T>
            (parent->data[i]) - 1].f1[i3];
        }

        b_Xup[i2] = d0 + vJ[i2];
      }

      for (i2 = 0; i2 < 6; i2++) {
        if (i > i0) {
          emlrtDynamicBoundsCheckR2012b(i, 0, i0, &td_emlrtBCI, sp);
        }

        v->data[i].f1[i2] = b_Xup[i2];
      }

      emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
        &ab_emlrtRTEI, sp);
      for (loop_ub = 0; loop_ub < i1; loop_ub++) {
        u0 = 1U + loop_ub;
        if (u0 == static_cast<uint32_T>((1 + i))) {
          i0 = dvdx->size[1] - 1;
          i2 = parent->size[1];
          i3 = 1 + i;
          if ((i3 < 1) || (i3 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &vd_emlrtBCI, sp);
          }

          d0 = parent->data[i3 - 1];
          if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
            emlrtIntegerCheckR2012b(d0, &i_emlrtDCI, sp);
          }

          i2 = static_cast<int32_T>(d0) - 1;
          if ((i2 < 0) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 0, i0, &q_emlrtBCI, sp);
          }

          i0 = dXupdq->size[1] - 1;
          if (i > i0) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i0, &o_emlrtBCI, sp);
          }

          i0 = v->size[1] - 1;
          i2 = parent->size[1];
          i3 = 1 + i;
          if ((i3 < 1) || (i3 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &wd_emlrtBCI, sp);
          }

          d0 = parent->data[i3 - 1];
          if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
            emlrtIntegerCheckR2012b(d0, &j_emlrtDCI, sp);
          }

          i2 = static_cast<int32_T>(d0) - 1;
          if ((i2 < 0) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 0, i0, &n_emlrtBCI, sp);
          }

          i0 = Xup->size[1] - 1;
          if (i > i0) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i0, &m_emlrtBCI, sp);
          }

          i0 = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1].f1->size[1];
          i2 = 1 + loop_ub;
          if ((i2 < 1) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &pc_emlrtBCI, sp);
          }

          for (i0 = 0; i0 < 6; i0++) {
            d0 = 0.0;
            for (i2 = 0; i2 < 6; i2++) {
              d0 += dXupdq->data[i].f1[i0 + 6 * i2] * v->data[static_cast<
                int32_T>(parent->data[i]) - 1].f1[i2];
            }

            b_dXupdq[i0] = d0;
          }

          for (i0 = 0; i0 < 6; i0++) {
            d0 = 0.0;
            for (i2 = 0; i2 < 6; i2++) {
              d0 += Xup->data[i].f1[i0 + 6 * i2] * dvdx->data[static_cast<
                int32_T>(parent->data[i]) - 1].f1->data[i2 + 6 * loop_ub];
            }

            b_Xup[i0] = d0;
          }

          i0 = dvdx->size[1] - 1;
          i2 = dvdx->size[1] - 1;
          if (i > i2) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i2, &re_emlrtBCI, sp);
          }

          i2 = dvdx->data[i].f1->size[1];
          i3 = static_cast<int32_T>((1U + loop_ub));
          if ((i3 < 1) || (i3 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &oc_emlrtBCI, sp);
          }

          for (i2 = 0; i2 < 6; i2++) {
            if (i > i0) {
              emlrtDynamicBoundsCheckR2012b(i, 0, i0, &se_emlrtBCI, sp);
            }

            dvdx->data[i].f1->data[i2 + 6 * loop_ub] = b_dXupdq[i2] + b_Xup[i2];
          }

          i0 = dvdx->size[1] - 1;
          i2 = parent->size[1];
          i3 = 1 + i;
          if ((i3 < 1) || (i3 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &de_emlrtBCI, sp);
          }

          d0 = parent->data[i3 - 1];
          if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
            emlrtIntegerCheckR2012b(d0, &h_emlrtDCI, sp);
          }

          i2 = static_cast<int32_T>(d0) - 1;
          if ((i2 < 0) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 0, i0, &j_emlrtBCI, sp);
          }

          i0 = Xup->size[1] - 1;
          if (i > i0) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i0, &h_emlrtBCI, sp);
          }

          i0 = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1].f1->size[1];
          i2 = static_cast<int32_T>(((1.0 + static_cast<real_T>(loop_ub)) + N));
          if ((i2 < 1) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &nc_emlrtBCI, sp);
          }

          for (i0 = 0; i0 < 6; i0++) {
            vJ[i0] = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1]
              .f1->data[i0 + 6 * (i2 - 1)];
          }

          i0 = dvdx->size[1] - 1;
          i2 = dvdx->size[1] - 1;
          if (i > i2) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i2, &we_emlrtBCI, sp);
          }

          i2 = dvdx->data[i].f1->size[1];
          i3 = S->size[1];
          i4 = 1 + i;
          if ((i4 < 1) || (i4 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i4, 1, i3, &mc_emlrtBCI, sp);
          }

          i3 = static_cast<int32_T>(((1.0 + static_cast<real_T>(loop_ub)) + N));
          if ((i3 < 1) || (i3 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &lc_emlrtBCI, sp);
          }

          for (i2 = 0; i2 < 6; i2++) {
            d0 = 0.0;
            for (i5 = 0; i5 < 6; i5++) {
              d0 += Xup->data[i].f1[i2 + 6 * i5] * vJ[i5];
            }

            if (i > i0) {
              emlrtDynamicBoundsCheckR2012b(i, 0, i0, &ye_emlrtBCI, sp);
            }

            dvdx->data[i].f1->data[i2 + 6 * (i3 - 1)] = d0 + S->data[i2 + 6 *
              (i4 - 1)];
          }
        } else {
          i0 = dvdx->size[1] - 1;
          i2 = parent->size[1];
          i3 = 1 + i;
          if ((i3 < 1) || (i3 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &ud_emlrtBCI, sp);
          }

          d0 = parent->data[i3 - 1];
          if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
            emlrtIntegerCheckR2012b(d0, &g_emlrtDCI, sp);
          }

          i2 = static_cast<int32_T>(d0) - 1;
          if ((i2 < 0) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 0, i0, &r_emlrtBCI, sp);
          }

          i0 = Xup->size[1] - 1;
          if (i > i0) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i0, &p_emlrtBCI, sp);
          }

          i0 = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1].f1->size[1];
          i2 = 1 + loop_ub;
          if ((i2 < 1) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &kc_emlrtBCI, sp);
          }

          i0 = dvdx->size[1] - 1;
          i2 = dvdx->size[1] - 1;
          if (i > i2) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i2, &oe_emlrtBCI, sp);
          }

          i2 = dvdx->data[i].f1->size[1];
          for (i3 = 0; i3 < 6; i3++) {
            d0 = 0.0;
            for (i4 = 0; i4 < 6; i4++) {
              d0 += Xup->data[i].f1[i3 + 6 * i4] * dvdx->data[static_cast<
                int32_T>(parent->data[i]) - 1].f1->data[i4 + 6 * loop_ub];
            }

            b_Xup[i3] = d0;
          }

          i3 = static_cast<int32_T>(u0);
          if ((i3 < 1) || (i3 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &uc_emlrtBCI, sp);
          }

          for (i2 = 0; i2 < 6; i2++) {
            if (i > i0) {
              emlrtDynamicBoundsCheckR2012b(i, 0, i0, &qe_emlrtBCI, sp);
            }

            dvdx->data[i].f1->data[i2 + 6 * loop_ub] = b_Xup[i2];
          }

          i0 = dvdx->size[1] - 1;
          i2 = parent->size[1];
          i3 = 1 + i;
          if ((i3 < 1) || (i3 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &ae_emlrtBCI, sp);
          }

          d0 = parent->data[i3 - 1];
          if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
            emlrtIntegerCheckR2012b(d0, &f_emlrtDCI, sp);
          }

          i2 = static_cast<int32_T>(d0) - 1;
          if ((i2 < 0) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 0, i0, &k_emlrtBCI, sp);
          }

          i0 = Xup->size[1] - 1;
          if (i > i0) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i0, &i_emlrtBCI, sp);
          }

          i0 = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1].f1->size[1];
          i2 = static_cast<int32_T>(((1.0 + static_cast<real_T>(loop_ub)) + N));
          if ((i2 < 1) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &jc_emlrtBCI, sp);
          }

          for (i0 = 0; i0 < 6; i0++) {
            vJ[i0] = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1]
              .f1->data[i0 + 6 * (i2 - 1)];
          }

          i0 = dvdx->size[1] - 1;
          i3 = dvdx->size[1] - 1;
          if (i > i3) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i3, &te_emlrtBCI, sp);
          }

          i3 = dvdx->data[i].f1->size[1];
          if ((i2 < 1) || (i2 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i2, 1, i3, &c_emlrtBCI, sp);
          }

          i2--;
          for (i3 = 0; i3 < 6; i3++) {
            if (i > i0) {
              emlrtDynamicBoundsCheckR2012b(i, 0, i0, &ve_emlrtBCI, sp);
            }

            i4 = i3 + 6 * i2;
            dvdx->data[i].f1->data[i4] = 0.0;
            for (i5 = 0; i5 < 6; i5++) {
              if (i > i0) {
                emlrtDynamicBoundsCheckR2012b(i, 0, i0, &ve_emlrtBCI, sp);
              }

              dvdx->data[i].f1->data[i4] += Xup->data[i].f1[i3 + 6 * i5] * vJ[i5];
            }
          }
        }

        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b(sp);
        }
      }
    }

    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b(sp);
    }
  }

  emxFree_cell_wrap_3(&dvdx);
  emxFree_cell_wrap_2(&v);
  emxInit_cell_wrap_1(sp, &IC, 2, &c_emlrtRTEI, true);
  i0 = IC->size[0] * IC->size[1];
  IC->size[0] = 1;
  IC->size[1] = b_I->size[1];
  emxEnsureCapacity_cell_wrap_1(sp, IC, i0, &c_emlrtRTEI);
  loop_ub = b_I->size[0] * b_I->size[1];
  for (i0 = 0; i0 < loop_ub; i0++) {
    IC->data[i0] = b_I->data[i0];
  }

  emxInit_cell_wrap_4(sp, &dICdq, 2, &p_emlrtRTEI, true);

  /*  composite inertia calculation */
  i0 = static_cast<int32_T>(((1.0 + (-1.0 - N)) / -1.0));
  emlrtForLoopVectorCheckR2012b(N, -1.0, 1.0, mxDOUBLE_CLASS, i0, &y_emlrtRTEI,
    sp);
  i2 = dICdq->size[0] * dICdq->size[1];
  dICdq->size[0] = 1;
  dICdq->size[1] = i1;
  emxEnsureCapacity_cell_wrap_4(sp, dICdq, i2, &b_emlrtRTEI);
  for (i = 0; i < i0; i++) {
    b_i = N + -static_cast<real_T>(i);
    if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
      emlrtIntegerCheckR2012b(N, &q_emlrtDCI, sp);
    }

    loop_ub = 36 * i1 - 1;
    i2 = dICdq->size[1] - 1;
    d0 = static_cast<int32_T>(muDoubleScalarFloor(b_i));
    if (b_i != d0) {
      emlrtIntegerCheckR2012b(b_i, &s_emlrtDCI, sp);
    }

    i3 = static_cast<int32_T>(b_i) - 1;
    if ((i3 < 0) || (i3 > i2)) {
      emlrtDynamicBoundsCheckR2012b(i3, 0, i2, &bd_emlrtBCI, sp);
    }

    i2 = dICdq->data[i3].f1->size[0] * dICdq->data[i3].f1->size[1] * dICdq->
      data[i3].f1->size[2];
    dICdq->data[i3].f1->size[0] = 6;
    i4 = dICdq->size[1] - 1;
    if (b_i != d0) {
      emlrtIntegerCheckR2012b(b_i, &s_emlrtDCI, sp);
    }

    if ((i3 < 0) || (i3 > i4)) {
      emlrtDynamicBoundsCheckR2012b(i3, 0, i4, &bd_emlrtBCI, sp);
    }

    dICdq->data[i3].f1->size[1] = 6;
    i4 = dICdq->size[1] - 1;
    if (b_i != d0) {
      emlrtIntegerCheckR2012b(b_i, &s_emlrtDCI, sp);
    }

    if ((i3 < 0) || (i3 > i4)) {
      emlrtDynamicBoundsCheckR2012b(i3, 0, i4, &bd_emlrtBCI, sp);
    }

    dICdq->data[i3].f1->size[2] = i1;
    emxEnsureCapacity_real_T(sp, dICdq->data[i3].f1, i2, &f_emlrtRTEI);
    i2 = dICdq->size[1] - 1;
    i4 = dICdq->size[1] - 1;
    if (b_i != d0) {
      emlrtIntegerCheckR2012b(b_i, &s_emlrtDCI, sp);
    }

    if ((i3 < 0) || (i3 > i4)) {
      emlrtDynamicBoundsCheckR2012b(i3, 0, i4, &bd_emlrtBCI, sp);
    }

    i4 = dICdq->size[1] - 1;
    if (b_i != d0) {
      emlrtIntegerCheckR2012b(b_i, &s_emlrtDCI, sp);
    }

    if ((i3 < 0) || (i3 > i4)) {
      emlrtDynamicBoundsCheckR2012b(i3, 0, i4, &bd_emlrtBCI, sp);
    }

    i4 = dICdq->size[1] - 1;
    if (b_i != d0) {
      emlrtIntegerCheckR2012b(b_i, &s_emlrtDCI, sp);
    }

    if ((i3 < 0) || (i3 > i4)) {
      emlrtDynamicBoundsCheckR2012b(i3, 0, i4, &bd_emlrtBCI, sp);
    }

    for (i4 = 0; i4 <= loop_ub; i4++) {
      if (b_i != d0) {
        emlrtIntegerCheckR2012b(b_i, &s_emlrtDCI, sp);
      }

      if ((i3 < 0) || (i3 > i2)) {
        emlrtDynamicBoundsCheckR2012b(i3, 0, i2, &bd_emlrtBCI, sp);
      }

      dICdq->data[i3].f1->data[i4] = 0.0;
    }

    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b(sp);
    }
  }

  emlrtForLoopVectorCheckR2012b(N, -1.0, 1.0, mxDOUBLE_CLASS, i0, &x_emlrtRTEI,
    sp);
  for (i = 0; i < i0; i++) {
    b_i = N + -static_cast<real_T>(i);
    i2 = parent->size[1];
    i3 = static_cast<int32_T>(b_i);
    if ((i3 < 1) || (i3 > i2)) {
      emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &dd_emlrtBCI, sp);
    }

    if (parent->data[i3 - 1] != 0.0) {
      i2 = Xup->size[1] - 1;
      i4 = static_cast<int32_T>(b_i) - 1;
      if ((i4 < 0) || (i4 > i2)) {
        emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &ob_emlrtBCI, sp);
      }

      i2 = IC->size[1] - 1;
      i4 = static_cast<int32_T>(b_i) - 1;
      if ((i4 < 0) || (i4 > i2)) {
        emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &nb_emlrtBCI, sp);
      }

      i2 = Xup->size[1] - 1;
      i4 = static_cast<int32_T>(b_i) - 1;
      if ((i4 < 0) || (i4 > i2)) {
        emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &mb_emlrtBCI, sp);
      }

      i2 = IC->size[1] - 1;
      for (i4 = 0; i4 < 6; i4++) {
        for (i5 = 0; i5 < 6; i5++) {
          d0 = 0.0;
          for (i6 = 0; i6 < 6; i6++) {
            loop_ub = static_cast<int32_T>(b_i) - 1;
            b_loop_ub_tmp = static_cast<int32_T>(b_i) - 1;
            d0 += Xup->data[loop_ub].f1[i6 + 6 * i4] * IC->data[b_loop_ub_tmp].
              f1[i6 + 6 * i5];
          }

          ddXJddq[i4 + 6 * i5] = d0;
        }
      }

      i4 = IC->size[1] - 1;
      for (i5 = 0; i5 < 6; i5++) {
        for (i6 = 0; i6 < 6; i6++) {
          d0 = 0.0;
          for (loop_ub = 0; loop_ub < 6; loop_ub++) {
            b_loop_ub_tmp = static_cast<int32_T>(b_i) - 1;
            d0 += ddXJddq[i5 + 6 * loop_ub] * Xup->data[b_loop_ub_tmp]
              .f1[loop_ub + 6 * i6];
          }

          loop_ub = parent->size[1];
          if ((i3 < 1) || (i3 > loop_ub)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, loop_ub, &id_emlrtBCI, sp);
          }

          b_qd = parent->data[i3 - 1];
          if (b_qd != static_cast<int32_T>(muDoubleScalarFloor(b_qd))) {
            emlrtIntegerCheckR2012b(b_qd, &v_emlrtDCI, sp);
          }

          loop_ub = static_cast<int32_T>(b_qd) - 1;
          if ((loop_ub < 0) || (loop_ub > i2)) {
            emlrtDynamicBoundsCheckR2012b(loop_ub, 0, i2, &hd_emlrtBCI, sp);
          }

          b_loop_ub_tmp = i5 + 6 * i6;
          XJ[b_loop_ub_tmp] = IC->data[loop_ub].f1[b_loop_ub_tmp] + d0;
        }
      }

      for (i2 = 0; i2 < 36; i2++) {
        i5 = parent->size[1];
        if ((i3 < 1) || (i3 > i5)) {
          emlrtDynamicBoundsCheckR2012b(i3, 1, i5, &kd_emlrtBCI, sp);
        }

        d0 = parent->data[i3 - 1];
        if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
          emlrtIntegerCheckR2012b(d0, &w_emlrtDCI, sp);
        }

        i5 = static_cast<int32_T>(d0) - 1;
        if ((i5 < 0) || (i5 > i4)) {
          emlrtDynamicBoundsCheckR2012b(i5, 0, i4, &jd_emlrtBCI, sp);
        }

        IC->data[i5].f1[i2] = XJ[i2];
      }

      emlrtForLoopVectorCheckR2012b(N, -1.0, 1.0, mxDOUBLE_CLASS, i0,
        &w_emlrtRTEI, sp);
      for (j = 0; j < i0; j++) {
        b_j = N + -static_cast<real_T>(j);
        if (b_i == b_j) {
          i2 = dICdq->size[1] - 1;
          i4 = parent->size[1];
          if ((i3 < 1) || (i3 > i4)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i4, &qd_emlrtBCI, sp);
          }

          d0 = parent->data[i3 - 1];
          if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
            emlrtIntegerCheckR2012b(d0, &e_emlrtDCI, sp);
          }

          i4 = static_cast<int32_T>(d0) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &fb_emlrtBCI, sp);
          }

          i2 = dICdq->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &db_emlrtBCI, sp);
          }

          i2 = parent->size[1];
          if ((i3 < 1) || (i3 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &sd_emlrtBCI, sp);
          }

          d0 = parent->data[i3 - 1];
          if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
            emlrtIntegerCheckR2012b(d0, &d_emlrtDCI, sp);
          }

          i2 = dXupdq->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &ab_emlrtBCI, sp);
          }

          i2 = IC->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &y_emlrtBCI, sp);
          }

          i2 = Xup->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &x_emlrtBCI, sp);
          }

          i2 = Xup->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &w_emlrtBCI, sp);
          }

          i2 = dICdq->data[static_cast<int32_T>(b_i) - 1].f1->size[2];
          i4 = static_cast<int32_T>(b_j);
          if ((i4 < 1) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 1, i2, &hc_emlrtBCI, sp);
          }

          i2 = Xup->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &v_emlrtBCI, sp);
          }

          i2 = Xup->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &u_emlrtBCI, sp);
          }

          i2 = IC->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &t_emlrtBCI, sp);
          }

          i2 = dXupdq->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &s_emlrtBCI, sp);
          }

          i2 = dICdq->data[static_cast<int32_T>(parent->data[static_cast<int32_T>
            (b_i) - 1]) - 1].f1->size[2];
          for (i4 = 0; i4 < 6; i4++) {
            for (i5 = 0; i5 < 6; i5++) {
              d0 = 0.0;
              for (i6 = 0; i6 < 6; i6++) {
                loop_ub = static_cast<int32_T>(b_i) - 1;
                b_loop_ub_tmp = static_cast<int32_T>(b_i) - 1;
                d0 += dXupdq->data[loop_ub].f1[i6 + 6 * i4] * IC->
                  data[b_loop_ub_tmp].f1[i6 + 6 * i5];
              }

              XJ[i4 + 6 * i5] = d0;
            }
          }

          for (i4 = 0; i4 < 6; i4++) {
            for (i5 = 0; i5 < 6; i5++) {
              d0 = 0.0;
              for (i6 = 0; i6 < 6; i6++) {
                loop_ub = static_cast<int32_T>(b_i) - 1;
                d0 += Xup->data[loop_ub].f1[i6 + 6 * i4] * dICdq->
                  data[static_cast<int32_T>(b_i) - 1].f1->data[(i6 + 6 * i5) +
                  36 * (static_cast<int32_T>(b_j) - 1)];
              }

              ddXJddq[i4 + 6 * i5] = d0;
            }
          }

          i4 = static_cast<int32_T>(b_j);
          if ((i4 < 1) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 1, i2, &ic_emlrtBCI, sp);
          }

          for (i2 = 0; i2 < 6; i2++) {
            for (i4 = 0; i4 < 6; i4++) {
              d0 = 0.0;
              for (i5 = 0; i5 < 6; i5++) {
                i6 = static_cast<int32_T>(b_i) - 1;
                d0 += XJ[i2 + 6 * i5] * Xup->data[i6].f1[i5 + 6 * i4];
              }

              b_loop_ub_tmp = i2 + 6 * i4;
              dXJdq[b_loop_ub_tmp] = dICdq->data[static_cast<int32_T>
                (parent->data[static_cast<int32_T>(b_i) - 1]) - 1].f1->
                data[b_loop_ub_tmp + 36 * (static_cast<int32_T>(b_j) - 1)] + d0;
            }
          }

          for (i2 = 0; i2 < 6; i2++) {
            for (i4 = 0; i4 < 6; i4++) {
              d0 = 0.0;
              for (i5 = 0; i5 < 6; i5++) {
                i6 = static_cast<int32_T>(b_i) - 1;
                d0 += ddXJddq[i2 + 6 * i5] * Xup->data[i6].f1[i5 + 6 * i4];
              }

              XJ[i2 + 6 * i4] = d0;
            }
          }

          for (i2 = 0; i2 < 6; i2++) {
            for (i4 = 0; i4 < 6; i4++) {
              d0 = 0.0;
              for (i5 = 0; i5 < 6; i5++) {
                i6 = static_cast<int32_T>(b_i) - 1;
                loop_ub = static_cast<int32_T>(b_i) - 1;
                d0 += Xup->data[i6].f1[i5 + 6 * i2] * IC->data[loop_ub].f1[i5 +
                  6 * i4];
              }

              ddXJddq[i2 + 6 * i4] = d0;
            }
          }

          i2 = dICdq->size[1] - 1;
          i4 = dICdq->size[1] - 1;
          i5 = static_cast<int32_T>(parent->data[static_cast<int32_T>(b_i) - 1])
            - 1;
          if ((i5 < 0) || (i5 > i4)) {
            emlrtDynamicBoundsCheckR2012b(i5, 0, i4, &ue_emlrtBCI, sp);
          }

          i4 = dICdq->data[i5].f1->size[2];
          i5 = static_cast<int32_T>(b_j);
          if ((i5 < 1) || (i5 > i4)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i4, &gc_emlrtBCI, sp);
          }

          for (i4 = 0; i4 < 6; i4++) {
            for (i5 = 0; i5 < 6; i5++) {
              d0 = 0.0;
              for (i6 = 0; i6 < 6; i6++) {
                loop_ub = static_cast<int32_T>(b_i) - 1;
                d0 += ddXJddq[i4 + 6 * i6] * dXupdq->data[loop_ub].f1[i6 + 6 *
                  i5];
              }

              i6 = static_cast<int32_T>(parent->data[static_cast<int32_T>(b_i) -
                1]) - 1;
              if ((i6 < 0) || (i6 > i2)) {
                emlrtDynamicBoundsCheckR2012b(i6, 0, i2, &xe_emlrtBCI, sp);
              }

              loop_ub = i4 + 6 * i5;
              dICdq->data[i6].f1->data[loop_ub + 36 * (static_cast<int32_T>(b_j)
                - 1)] = (dXJdq[loop_ub] + XJ[loop_ub]) + d0;
            }
          }
        } else {
          i2 = dICdq->size[1] - 1;
          i4 = parent->size[1];
          if ((i3 < 1) || (i3 > i4)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i4, &pd_emlrtBCI, sp);
          }

          d0 = parent->data[i3 - 1];
          if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
            emlrtIntegerCheckR2012b(d0, &c_emlrtDCI, sp);
          }

          i4 = static_cast<int32_T>(d0) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &gb_emlrtBCI, sp);
          }

          i2 = dICdq->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &eb_emlrtBCI, sp);
          }

          i2 = parent->size[1];
          if ((i3 < 1) || (i3 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i2, &rd_emlrtBCI, sp);
          }

          d0 = parent->data[i3 - 1];
          if (d0 != static_cast<int32_T>(muDoubleScalarFloor(d0))) {
            emlrtIntegerCheckR2012b(d0, &b_emlrtDCI, sp);
          }

          i2 = Xup->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &cb_emlrtBCI, sp);
          }

          i2 = dICdq->data[static_cast<int32_T>(b_i) - 1].f1->size[2];
          i4 = static_cast<int32_T>(b_j);
          if ((i4 < 1) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 1, i2, &ec_emlrtBCI, sp);
          }

          i2 = Xup->size[1] - 1;
          i4 = static_cast<int32_T>(b_i) - 1;
          if ((i4 < 0) || (i4 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i4, 0, i2, &bb_emlrtBCI, sp);
          }

          i2 = dICdq->data[static_cast<int32_T>(parent->data[static_cast<int32_T>
            (b_i) - 1]) - 1].f1->size[2];
          for (i4 = 0; i4 < 6; i4++) {
            for (i5 = 0; i5 < 6; i5++) {
              d0 = 0.0;
              for (i6 = 0; i6 < 6; i6++) {
                loop_ub = static_cast<int32_T>(b_i) - 1;
                d0 += Xup->data[loop_ub].f1[i6 + 6 * i4] * dICdq->
                  data[static_cast<int32_T>(b_i) - 1].f1->data[(i6 + 6 * i5) +
                  36 * (static_cast<int32_T>(b_j) - 1)];
              }

              ddXJddq[i4 + 6 * i5] = d0;
            }
          }

          i4 = dICdq->size[1] - 1;
          i5 = dICdq->size[1] - 1;
          i6 = static_cast<int32_T>(parent->data[static_cast<int32_T>(b_i) - 1])
            - 1;
          if ((i6 < 0) || (i6 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i6, 0, i5, &ne_emlrtBCI, sp);
          }

          i5 = dICdq->data[i6].f1->size[2];
          i6 = static_cast<int32_T>(b_j);
          if ((i6 < 1) || (i6 > i2)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i2, &fc_emlrtBCI, sp);
          }

          for (i2 = 0; i2 < 6; i2++) {
            for (i6 = 0; i6 < 6; i6++) {
              d0 = 0.0;
              for (loop_ub = 0; loop_ub < 6; loop_ub++) {
                b_loop_ub_tmp = static_cast<int32_T>(b_i) - 1;
                d0 += ddXJddq[i2 + 6 * loop_ub] * Xup->data[b_loop_ub_tmp]
                  .f1[loop_ub + 6 * i6];
              }

              b_loop_ub_tmp = i2 + 6 * i6;
              dXJdq[b_loop_ub_tmp] = dICdq->data[static_cast<int32_T>
                (parent->data[static_cast<int32_T>(b_i) - 1]) - 1].f1->
                data[b_loop_ub_tmp + 36 * (static_cast<int32_T>(b_j) - 1)] + d0;
            }
          }

          i2 = static_cast<int32_T>(b_j);
          if ((i2 < 1) || (i2 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i2, 1, i5, &dc_emlrtBCI, sp);
          }

          for (i2 = 0; i2 < 6; i2++) {
            for (i5 = 0; i5 < 6; i5++) {
              i6 = static_cast<int32_T>(parent->data[static_cast<int32_T>(b_i) -
                1]) - 1;
              if ((i6 < 0) || (i6 > i4)) {
                emlrtDynamicBoundsCheckR2012b(i6, 0, i4, &pe_emlrtBCI, sp);
              }

              loop_ub = i5 + 6 * i2;
              dICdq->data[i6].f1->data[loop_ub + 36 * (static_cast<int32_T>(b_j)
                - 1)] = dXJdq[loop_ub];
            }
          }
        }

        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b(sp);
        }
      }
    }

    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b(sp);
    }
  }

  if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
    emlrtIntegerCheckR2012b(N, &t_emlrtDCI, sp);
  }

  i0 = H->size[0] * H->size[1];
  H->size[0] = i1;
  H->size[1] = i1;
  emxEnsureCapacity_real_T(sp, H, i0, &e_emlrtRTEI);
  b_loop_ub_tmp = i1 * i1;
  for (i0 = 0; i0 < b_loop_ub_tmp; i0++) {
    H->data[i0] = 0.0;
  }

  if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
    emlrtIntegerCheckR2012b(N, &u_emlrtDCI, sp);
  }

  i0 = dHdq->size[0] * dHdq->size[1] * dHdq->size[2];
  dHdq->size[0] = i1;
  dHdq->size[1] = i1;
  dHdq->size[2] = i1;
  emxEnsureCapacity_real_T(sp, dHdq, i0, &h_emlrtRTEI);
  loop_ub = b_loop_ub_tmp * i1;
  for (i0 = 0; i0 < loop_ub; i0++) {
    dHdq->data[i0] = 0.0;
  }

  emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
    &v_emlrtRTEI, sp);
  emxInit_real_T(sp, &dfhdq, 2, &i_emlrtRTEI, true);
  for (i = 0; i < i1; i++) {
    i0 = IC->size[1] - 1;
    if (i > i0) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i0, &hb_emlrtBCI, sp);
    }

    i0 = S->size[1];
    i2 = 1 + i;
    if ((i2 < 1) || (i2 > i0)) {
      emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &cc_emlrtBCI, sp);
    }

    for (i0 = 0; i0 < 6; i0++) {
      d0 = 0.0;
      for (i2 = 0; i2 < 6; i2++) {
        d0 += IC->data[i].f1[i0 + 6 * i2] * S->data[i2 + 6 * i];
      }

      vJ[i0] = d0;
    }

    if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
      emlrtIntegerCheckR2012b(N, &x_emlrtDCI, sp);
    }

    i0 = dfhdq->size[0] * dfhdq->size[1];
    dfhdq->size[0] = 6;
    dfhdq->size[1] = i1;
    emxEnsureCapacity_real_T(sp, dfhdq, i0, &i_emlrtRTEI);
    for (i0 = 0; i0 < loop_ub_tmp; i0++) {
      dfhdq->data[i0] = 0.0;
    }

    emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
      &u_emlrtRTEI, sp);
    for (loop_ub = 0; loop_ub < i1; loop_ub++) {
      i0 = dICdq->size[1] - 1;
      if (i > i0) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i0, &l_emlrtBCI, sp);
      }

      i0 = dICdq->data[i].f1->size[2];
      i2 = 1 + loop_ub;
      if ((i2 < 1) || (i2 > i0)) {
        emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &bc_emlrtBCI, sp);
      }

      i0 = S->size[1];
      i2 = 1 + i;
      if ((i2 < 1) || (i2 > i0)) {
        emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &ac_emlrtBCI, sp);
      }

      i0 = dfhdq->size[1];
      i2 = static_cast<int32_T>((1U + loop_ub));
      if ((i2 < 1) || (i2 > i0)) {
        emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &b_emlrtBCI, sp);
      }

      for (i0 = 0; i0 < 6; i0++) {
        i2 = i0 + 6 * loop_ub;
        dfhdq->data[i2] = 0.0;
        for (i3 = 0; i3 < 6; i3++) {
          dfhdq->data[i2] += dICdq->data[i].f1->data[(i0 + 6 * i3) + 36 *
            loop_ub] * S->data[i3 + 6 * i];
        }
      }

      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(sp);
      }
    }

    i0 = S->size[1];
    i2 = 1 + i;
    if ((i2 < 1) || (i2 > i0)) {
      emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &yb_emlrtBCI, sp);
    }

    b_qd = 0.0;
    for (loop_ub = 0; loop_ub < 6; loop_ub++) {
      b_qd += S->data[loop_ub + 6 * i] * vJ[loop_ub];
    }

    i0 = transmissionInertia->size[1] - 1;
    if (i > i0) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i0, &xd_emlrtBCI, sp);
    }

    i0 = H->size[0];
    i2 = 1 + i;
    if ((i2 < 1) || (i2 > i0)) {
      emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &yd_emlrtBCI, sp);
    }

    i0 = H->size[1];
    i3 = 1 + i;
    if ((i3 < 1) || (i3 > i0)) {
      emlrtDynamicBoundsCheckR2012b(i3, 1, i0, &yd_emlrtBCI, sp);
    }

    H->data[(i2 + H->size[0] * (i3 - 1)) - 1] = b_qd + transmissionInertia->
      data[i];
    emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
      &t_emlrtRTEI, sp);
    for (loop_ub = 0; loop_ub < i1; loop_ub++) {
      i0 = S->size[1];
      i2 = 1 + i;
      if ((i2 < 1) || (i2 > i0)) {
        emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &xb_emlrtBCI, sp);
      }

      i0 = dfhdq->size[1];
      i2 = 1 + loop_ub;
      if ((i2 < 1) || (i2 > i0)) {
        emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &wb_emlrtBCI, sp);
      }

      b_qd = 0.0;
      for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
        b_qd += S->data[b_loop_ub_tmp + 6 * i] * dfhdq->data[b_loop_ub_tmp + 6 *
          loop_ub];
      }

      i0 = dHdq->size[0];
      i2 = 1 + i;
      if ((i2 < 1) || (i2 > i0)) {
        emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &ce_emlrtBCI, sp);
      }

      i0 = dHdq->size[1];
      i3 = 1 + i;
      if ((i3 < 1) || (i3 > i0)) {
        emlrtDynamicBoundsCheckR2012b(i3, 1, i0, &ce_emlrtBCI, sp);
      }

      i0 = dHdq->size[2];
      i4 = static_cast<int32_T>((1U + loop_ub));
      if ((i4 < 1) || (i4 > i0)) {
        emlrtDynamicBoundsCheckR2012b(i4, 1, i0, &ce_emlrtBCI, sp);
      }

      dHdq->data[((i2 + dHdq->size[0] * (i3 - 1)) + dHdq->size[0] * dHdq->size[1]
                  * (i4 - 1)) - 1] = b_qd;
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(sp);
      }
    }

    b_j = 1.0 + static_cast<real_T>(i);
    do {
      exitg1 = 0;
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(sp);
      }

      i0 = parent->size[1];
      i2 = static_cast<int32_T>(b_j);
      if ((i2 < 1) || (i2 > i0)) {
        emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &be_emlrtBCI, sp);
      }

      if (parent->data[i2 - 1] > 0.0) {
        emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
          &s_emlrtRTEI, sp);
        for (loop_ub = 0; loop_ub < i1; loop_ub++) {
          u0 = 1U + loop_ub;
          if (u0 == static_cast<uint32_T>(b_j)) {
            i0 = dXupdq->size[1] - 1;
            i3 = static_cast<int32_T>(b_j) - 1;
            if ((i3 < 0) || (i3 > i0)) {
              emlrtDynamicBoundsCheckR2012b(i3, 0, i0, &e_emlrtBCI, sp);
            }

            i0 = Xup->size[1] - 1;
            i3 = static_cast<int32_T>(b_j) - 1;
            if ((i3 < 0) || (i3 > i0)) {
              emlrtDynamicBoundsCheckR2012b(i3, 0, i0, &d_emlrtBCI, sp);
            }

            i0 = dfhdq->size[1];
            i3 = 1 + loop_ub;
            if ((i3 < 1) || (i3 > i0)) {
              emlrtDynamicBoundsCheckR2012b(i3, 1, i0, &vb_emlrtBCI, sp);
            }

            for (i0 = 0; i0 < 6; i0++) {
              d0 = 0.0;
              for (i3 = 0; i3 < 6; i3++) {
                d0 += dXupdq->data[static_cast<int32_T>(b_j) - 1].f1[i3 + 6 * i0]
                  * vJ[i3];
              }

              b_dXupdq[i0] = d0;
            }

            for (i0 = 0; i0 < 6; i0++) {
              d0 = 0.0;
              for (i3 = 0; i3 < 6; i3++) {
                d0 += Xup->data[static_cast<int32_T>(b_j) - 1].f1[i3 + 6 * i0] *
                  dfhdq->data[i3 + 6 * loop_ub];
              }

              b_Xup[i0] = d0;
            }

            i0 = dfhdq->size[1];
            i3 = static_cast<int32_T>((1U + loop_ub));
            if ((i3 < 1) || (i3 > i0)) {
              emlrtDynamicBoundsCheckR2012b(i3, 1, i0, &ub_emlrtBCI, sp);
            }

            for (i0 = 0; i0 < 6; i0++) {
              dfhdq->data[i0 + 6 * loop_ub] = b_dXupdq[i0] + b_Xup[i0];
            }
          } else {
            i0 = Xup->size[1] - 1;
            i3 = static_cast<int32_T>(b_j) - 1;
            if ((i3 < 0) || (i3 > i0)) {
              emlrtDynamicBoundsCheckR2012b(i3, 0, i0, &f_emlrtBCI, sp);
            }

            i0 = dfhdq->size[1];
            i3 = 1 + loop_ub;
            if ((i3 < 1) || (i3 > i0)) {
              emlrtDynamicBoundsCheckR2012b(i3, 1, i0, &tb_emlrtBCI, sp);
            }

            i0 = dfhdq->size[1];
            for (i3 = 0; i3 < 6; i3++) {
              d0 = 0.0;
              for (i4 = 0; i4 < 6; i4++) {
                d0 += Xup->data[static_cast<int32_T>(b_j) - 1].f1[i4 + 6 * i3] *
                  dfhdq->data[i4 + 6 * loop_ub];
              }

              b_Xup[i3] = d0;
            }

            i3 = static_cast<int32_T>(u0);
            if ((i3 < 1) || (i3 > i0)) {
              emlrtDynamicBoundsCheckR2012b(i3, 1, i0, &emlrtBCI, sp);
            }

            for (i0 = 0; i0 < 6; i0++) {
              dfhdq->data[i0 + 6 * loop_ub] = b_Xup[i0];
            }
          }

          if (*emlrtBreakCheckR2012bFlagVar != 0) {
            emlrtBreakCheckR2012b(sp);
          }
        }

        i0 = Xup->size[1] - 1;
        i3 = static_cast<int32_T>(b_j) - 1;
        if ((i3 < 0) || (i3 > i0)) {
          emlrtDynamicBoundsCheckR2012b(i3, 0, i0, &g_emlrtBCI, sp);
        }

        for (i0 = 0; i0 < 6; i0++) {
          d0 = 0.0;
          for (i3 = 0; i3 < 6; i3++) {
            d0 += Xup->data[static_cast<int32_T>(b_j) - 1].f1[i3 + 6 * i0] *
              vJ[i3];
          }

          b_Xup[i0] = d0;
        }

        for (i0 = 0; i0 < 6; i0++) {
          vJ[i0] = b_Xup[i0];
        }

        i0 = parent->size[1];
        if ((i2 < 1) || (i2 > i0)) {
          emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &ee_emlrtBCI, sp);
        }

        b_j = parent->data[i2 - 1];
        i0 = S->size[1];
        if (b_j != static_cast<int32_T>(muDoubleScalarFloor(b_j))) {
          emlrtIntegerCheckR2012b(b_j, &emlrtDCI, sp);
        }

        i2 = static_cast<int32_T>(b_j);
        if ((i2 < 1) || (i2 > i0)) {
          emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &sb_emlrtBCI, sp);
        }

        b_qd = 0.0;
        for (loop_ub = 0; loop_ub < 6; loop_ub++) {
          b_qd += S->data[loop_ub + 6 * (static_cast<int32_T>(b_j) - 1)] *
            vJ[loop_ub];
        }

        i0 = H->size[0];
        i2 = 1 + i;
        if ((i2 < 1) || (i2 > i0)) {
          emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &fe_emlrtBCI, sp);
        }

        i0 = H->size[1];
        i3 = static_cast<int32_T>(b_j);
        if ((i3 < 1) || (i3 > i0)) {
          emlrtDynamicBoundsCheckR2012b(i3, 1, i0, &fe_emlrtBCI, sp);
        }

        H->data[(i2 + H->size[0] * (i3 - 1)) - 1] = b_qd;
        i0 = H->size[0];
        i2 = 1 + i;
        if ((i2 < 1) || (i2 > i0)) {
          emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &ge_emlrtBCI, sp);
        }

        i0 = H->size[1];
        i3 = static_cast<int32_T>(b_j);
        if ((i3 < 1) || (i3 > i0)) {
          emlrtDynamicBoundsCheckR2012b(i3, 1, i0, &ge_emlrtBCI, sp);
        }

        i0 = H->size[0];
        i4 = static_cast<int32_T>(b_j);
        if ((i4 < 1) || (i4 > i0)) {
          emlrtDynamicBoundsCheckR2012b(i4, 1, i0, &he_emlrtBCI, sp);
        }

        i0 = H->size[1];
        i5 = 1 + i;
        if ((i5 < 1) || (i5 > i0)) {
          emlrtDynamicBoundsCheckR2012b(i5, 1, i0, &he_emlrtBCI, sp);
        }

        H->data[(i4 + H->size[0] * (i5 - 1)) - 1] = H->data[(i2 + H->size[0] *
          (i3 - 1)) - 1];
        emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
          &r_emlrtRTEI, sp);
        for (loop_ub = 0; loop_ub < i1; loop_ub++) {
          i0 = S->size[1];
          i2 = static_cast<int32_T>(b_j);
          if ((i2 < 1) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &rb_emlrtBCI, sp);
          }

          i0 = dfhdq->size[1];
          i2 = 1 + loop_ub;
          if ((i2 < 1) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &qb_emlrtBCI, sp);
          }

          b_qd = 0.0;
          for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
            b_qd += S->data[b_loop_ub_tmp + 6 * (static_cast<int32_T>(b_j) - 1)]
              * dfhdq->data[b_loop_ub_tmp + 6 * loop_ub];
          }

          i0 = dHdq->size[0];
          i2 = 1 + i;
          if ((i2 < 1) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &ie_emlrtBCI, sp);
          }

          i0 = dHdq->size[1];
          i3 = static_cast<int32_T>(b_j);
          if ((i3 < 1) || (i3 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i0, &ie_emlrtBCI, sp);
          }

          i0 = dHdq->size[2];
          i4 = static_cast<int32_T>((1U + loop_ub));
          if ((i4 < 1) || (i4 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i4, 1, i0, &ie_emlrtBCI, sp);
          }

          dHdq->data[((i2 + dHdq->size[0] * (i3 - 1)) + dHdq->size[0] *
                      dHdq->size[1] * (i4 - 1)) - 1] = b_qd;
          i0 = dHdq->size[0];
          i2 = 1 + i;
          if ((i2 < 1) || (i2 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i2, 1, i0, &je_emlrtBCI, sp);
          }

          i0 = dHdq->size[1];
          i3 = static_cast<int32_T>(b_j);
          if ((i3 < 1) || (i3 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i3, 1, i0, &je_emlrtBCI, sp);
          }

          i0 = dHdq->size[2];
          if ((i4 < 1) || (i4 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i4, 1, i0, &je_emlrtBCI, sp);
          }

          i0 = dHdq->size[0];
          i5 = static_cast<int32_T>(b_j);
          if ((i5 < 1) || (i5 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i0, &ke_emlrtBCI, sp);
          }

          i0 = dHdq->size[1];
          i6 = 1 + i;
          if ((i6 < 1) || (i6 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i0, &ke_emlrtBCI, sp);
          }

          i0 = dHdq->size[2];
          if ((i4 < 1) || (i4 > i0)) {
            emlrtDynamicBoundsCheckR2012b(i4, 1, i0, &ke_emlrtBCI, sp);
          }

          dHdq->data[((i5 + dHdq->size[0] * (i6 - 1)) + dHdq->size[0] *
                      dHdq->size[1] * (i4 - 1)) - 1] = dHdq->data[((i2 +
            dHdq->size[0] * (i3 - 1)) + dHdq->size[0] * dHdq->size[1] * (i4 - 1))
            - 1];
          if (*emlrtBreakCheckR2012bFlagVar != 0) {
            emlrtBreakCheckR2012b(sp);
          }
        }

        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b(sp);
        }
      } else {
        exitg1 = 1;
      }
    } while (exitg1 == 0);
  }

  emxFree_real_T(&dfhdq);
  emxFree_cell_wrap_4(&dICdq);
  emxFree_cell_wrap_1(&IC);
  emxFree_cell_wrap_1(&dXupdq);
  emxFree_real_T(&S);
  emxFree_cell_wrap_1(&Xup);
  emlrtHeapReferenceStackLeaveFcnR2012b(sp);
}

/* End of code generation (getdHdq_crb_coder.cpp) */
