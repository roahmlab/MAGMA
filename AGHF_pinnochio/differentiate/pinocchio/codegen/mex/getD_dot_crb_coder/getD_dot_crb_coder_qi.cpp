/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * getD_dot_crb_coder_qi.cpp
 *
 * Code generation for function 'getD_dot_crb_coder_qi'
 *
 */

/* Include files */
#include "mwmathutil.h"
#include "rt_nonfinite.h"
#include "getD_dot_crb_coder.h"
#include "getD_dot_crb_coder_qi.h"
#include "getD_dot_crb_coder_emxutil.h"
#include "d_jcalc.h"
#include "getD_dot_crb_coder_data.h"

/* Variable Definitions */
static emlrtRSInfo b_emlrtRSI = { 57,  /* lineNo */
  "getD_dot_crb_coder_qi",             /* fcnName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pathName */
};

static emlrtRTEInfo f_emlrtRTEI = { 17,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo g_emlrtRTEI = { 95,/* lineNo */
  16,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo h_emlrtRTEI = { 92,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo i_emlrtRTEI = { 29,/* lineNo */
  5,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo j_emlrtRTEI = { 120,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo k_emlrtRTEI = { 98,/* lineNo */
  5,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo l_emlrtRTEI = { 30,/* lineNo */
  5,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo m_emlrtRTEI = { 121,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo n_emlrtRTEI = { 169,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo o_emlrtRTEI = { 127,/* lineNo */
  3,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo p_emlrtRTEI = { 172,/* lineNo */
  5,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo q_emlrtRTEI = { 173,/* lineNo */
  5,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo r_emlrtRTEI = { 14,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo s_emlrtRTEI = { 15,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo t_emlrtRTEI = { 16,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo u_emlrtRTEI = { 20,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo v_emlrtRTEI = { 21,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo w_emlrtRTEI = { 22,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo x_emlrtRTEI = { 95,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtBCInfo e_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  149,                                 /* lineNo */
  17,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo f_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  130,                                 /* lineNo */
  13,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo g_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx{i}",                           /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo h_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  147,                                 /* lineNo */
  44,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo i_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  147,                                 /* lineNo */
  29,                                  /* colNo */
  "dXupdq",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo j_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  149,                                 /* lineNo */
  26,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo k_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  154,                                 /* lineNo */
  14,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo l_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  79,                                  /* lineNo */
  32,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo m_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  32,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo n_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  79,                                  /* lineNo */
  40,                                  /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo o_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  40,                                  /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo p_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  130,                                 /* lineNo */
  24,                                  /* colNo */
  "dICdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo q_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  78,                                  /* lineNo */
  53,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo r_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  78,                                  /* lineNo */
  36,                                  /* colNo */
  "v",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo s_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  78,                                  /* lineNo */
  31,                                  /* colNo */
  "dXupdq",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo t_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  28,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo u_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  78,                                  /* lineNo */
  61,                                  /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo v_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  36,                                  /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo w_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  145,                                 /* colNo */
  "dXupdq",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo x_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  135,                                 /* colNo */
  "IC",                                /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo y_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  128,                                 /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ab_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  119,                                 /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo bb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  95,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo cb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  86,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo db_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  79,                                  /* colNo */
  "IC",                                /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo eb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  72,                                  /* colNo */
  "dXupdq",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo fb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  112,                                 /* lineNo */
  93,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo gb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  112,                                 /* lineNo */
  69,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo hb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  105,                                 /* colNo */
  "dICdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ib_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  112,                                 /* lineNo */
  79,                                  /* colNo */
  "dICdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo jb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  45,                                  /* colNo */
  "dICdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo kb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  112,                                 /* lineNo */
  45,                                  /* colNo */
  "dICdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo lb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  124,                                 /* lineNo */
  11,                                  /* colNo */
  "IC",                                /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo mb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  73,                                  /* lineNo */
  21,                                  /* colNo */
  "v",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo nb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  73,                                  /* lineNo */
  16,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ob_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  65,                                  /* lineNo */
  29,                                  /* colNo */
  "Xtree",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo pb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  62,                                  /* lineNo */
  23,                                  /* colNo */
  "Xtree",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo qb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  105,                                 /* lineNo */
  55,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo rb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  105,                                 /* lineNo */
  48,                                  /* colNo */
  "IC",                                /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo sb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  105,                                 /* lineNo */
  41,                                  /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo tb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  56,                                  /* lineNo */
  14,                                  /* colNo */
  "jtype",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtECInfo c_emlrtECI = { 2,   /* nDims */
  173,                                 /* lineNo */
  13,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtBCInfo ub_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  172,                                 /* lineNo */
  32,                                  /* colNo */
  "qd",                                /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo vb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  172,                                 /* lineNo */
  25,                                  /* colNo */
  "dHdq",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo ab_emlrtRTEI = { 171,/* lineNo */
  10,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtBCInfo wb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  161,                                 /* lineNo */
  39,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo xb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  161,                                 /* lineNo */
  25,                                  /* colNo */
  "S",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo bb_emlrtRTEI = { 160,/* lineNo */
  13,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtBCInfo yb_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  156,                                 /* lineNo */
  18,                                  /* colNo */
  "S",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo h_emlrtDCI = { 156, /* lineNo */
  18,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo ac_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  149,                                 /* lineNo */
  40,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo bc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  147,                                 /* lineNo */
  17,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo cc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  147,                                 /* lineNo */
  58,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo cb_emlrtRTEI = { 145,/* lineNo */
  13,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtBCInfo dc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  139,                                 /* lineNo */
  37,                                  /* colNo */
  "dfhdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ec_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  139,                                 /* lineNo */
  23,                                  /* colNo */
  "S",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo db_emlrtRTEI = { 138,/* lineNo */
  11,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtBCInfo fc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  135,                                 /* lineNo */
  16,                                  /* colNo */
  "S",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo gc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  130,                                 /* lineNo */
  40,                                  /* colNo */
  "S",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo hc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  130,                                 /* lineNo */
  31,                                  /* colNo */
  "dICdq{i}",                          /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo eb_emlrtRTEI = { 129,/* lineNo */
  11,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtBCInfo ic_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  124,                                 /* lineNo */
  20,                                  /* colNo */
  "S",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo fb_emlrtRTEI = { 123,/* lineNo */
  9,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtBCInfo jc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  112,                                 /* lineNo */
  34,                                  /* colNo */
  "dICdq{parent(i)}",                  /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo i_emlrtDCI = { 112, /* lineNo */
  19,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo kc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  112,                                 /* lineNo */
  86,                                  /* colNo */
  "dICdq{i}",                          /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo lc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  112,                                 /* lineNo */
  60,                                  /* colNo */
  "dICdq{parent(i)}",                  /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo j_emlrtDCI = { 112, /* lineNo */
  45,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo mc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  34,                                  /* colNo */
  "dICdq{parent(i)}",                  /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo k_emlrtDCI = { 110, /* lineNo */
  19,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo nc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  112,                                 /* colNo */
  "dICdq{i}",                          /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo oc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  60,                                  /* colNo */
  "dICdq{parent(i)}",                  /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo l_emlrtDCI = { 110, /* lineNo */
  45,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtRTEInfo gb_emlrtRTEI = { 108,/* lineNo */
  13,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo hb_emlrtRTEI = { 103,/* lineNo */
  9,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo ib_emlrtRTEI = { 97,/* lineNo */
  9,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtBCInfo pc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  53,                                  /* colNo */
  "dvdx{parent(i)}",                   /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo m_emlrtDCI = { 82,  /* lineNo */
  40,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo qc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  49,                                  /* colNo */
  "dvdx{parent(i)}",                   /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo n_emlrtDCI = { 81,  /* lineNo */
  36,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo rc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  79,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx{i}",                           /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo sc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  79,                                  /* lineNo */
  66,                                  /* colNo */
  "S",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo tc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  79,                                  /* lineNo */
  53,                                  /* colNo */
  "dvdx{parent(i)}",                   /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo o_emlrtDCI = { 79,  /* lineNo */
  40,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo uc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  78,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx{i}",                           /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo vc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  78,                                  /* lineNo */
  74,                                  /* colNo */
  "dvdx{parent(i)}",                   /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo p_emlrtDCI = { 78,  /* lineNo */
  61,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo q_emlrtDCI = { 78,  /* lineNo */
  36,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtRTEInfo jb_emlrtRTEI = { 76,/* lineNo */
  13,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtDCInfo r_emlrtDCI = { 73,  /* lineNo */
  21,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo wc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  70,                                  /* lineNo */
  15,                                  /* colNo */
  "dvdx{i}",                           /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo xc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  70,                                  /* lineNo */
  28,                                  /* colNo */
  "S",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo yc_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  61,                                  /* lineNo */
  18,                                  /* colNo */
  "qd",                                /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ad_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  61,                                  /* lineNo */
  12,                                  /* colNo */
  "S",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtRTEInfo kb_emlrtRTEI = { 38,/* lineNo */
  9,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtRTEInfo lb_emlrtRTEI = { 24,/* lineNo */
  9,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m"/* pName */
};

static emlrtBCInfo bd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx{i}",                           /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo s_emlrtDCI = { 17,  /* lineNo */
  19,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo t_emlrtDCI = { 169, /* lineNo */
  15,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo u_emlrtDCI = { 169, /* lineNo */
  17,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo v_emlrtDCI = { 14,  /* lineNo */
  14,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo w_emlrtDCI = { 17,  /* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo cd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  25,                                  /* lineNo */
  5,                                   /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo dd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  26,                                  /* lineNo */
  5,                                   /* colNo */
  "v",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ed_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  27,                                  /* lineNo */
  5,                                   /* colNo */
  "fvp",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo fd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  28,                                  /* lineNo */
  5,                                   /* colNo */
  "dXupdq",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo x_emlrtDCI = { 29,  /* lineNo */
  21,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo gd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  29,                                  /* lineNo */
  5,                                   /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo y_emlrtDCI = { 98,  /* lineNo */
  22,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo ab_emlrtDCI = { 30, /* lineNo */
  23,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo hd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  98,                                  /* lineNo */
  5,                                   /* colNo */
  "dICdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo bb_emlrtDCI = { 98, /* lineNo */
  5,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo cb_emlrtDCI = { 120,/* lineNo */
  11,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo id_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  30,                                  /* lineNo */
  5,                                   /* colNo */
  "dfvpdx",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo jd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  104,                                 /* lineNo */
  6,                                   /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo kd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  57,                                  /* lineNo */
  49,                                  /* colNo */
  "q",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ld_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  57,                                  /* lineNo */
  25,                                  /* colNo */
  "S",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo db_emlrtDCI = { 121,/* lineNo */
  14,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo md_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  62,                                  /* lineNo */
  3,                                   /* colNo */
  "Xup",                               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo nd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  65,                                  /* lineNo */
  3,                                   /* colNo */
  "dXupdq",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo od_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  68,                                  /* lineNo */
  6,                                   /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo pd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  105,                                 /* lineNo */
  21,                                  /* colNo */
  "IC",                                /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo eb_emlrtDCI = { 105,/* lineNo */
  21,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo qd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  105,                                 /* lineNo */
  21,                                  /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo rd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  73,                                  /* lineNo */
  21,                                  /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo sd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  69,                                  /* lineNo */
  5,                                   /* colNo */
  "v",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo td_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  105,                                 /* lineNo */
  5,                                   /* colNo */
  "IC",                                /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo fb_emlrtDCI = { 105,/* lineNo */
  5,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo ud_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  105,                                 /* lineNo */
  5,                                   /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo vd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  73,                                  /* lineNo */
  5,                                   /* colNo */
  "v",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtDCInfo gb_emlrtDCI = { 127,/* lineNo */
  17,                                  /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo hb_emlrtDCI = { 169,/* lineNo */
  1,                                   /* colNo */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  1                                    /* checkKind */
};

static emlrtBCInfo wd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  112,                                 /* lineNo */
  45,                                  /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo xd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  45,                                  /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo yd_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  112,                                 /* lineNo */
  19,                                  /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ae_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  19,                                  /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo be_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  36,                                  /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ce_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  78,                                  /* lineNo */
  61,                                  /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo de_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  78,                                  /* lineNo */
  36,                                  /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ee_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  135,                                 /* lineNo */
  27,                                  /* colNo */
  "transmissionInertia",               /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo fe_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  135,                                 /* lineNo */
  3,                                   /* colNo */
  "H",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ge_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  40,                                  /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo he_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  79,                                  /* lineNo */
  40,                                  /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ie_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  143,                                 /* lineNo */
  9,                                   /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo je_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  139,                                 /* lineNo */
  5,                                   /* colNo */
  "dHdq",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ke_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  155,                                 /* lineNo */
  9,                                   /* colNo */
  "parent",                            /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo le_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  156,                                 /* lineNo */
  5,                                   /* colNo */
  "H",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo me_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  157,                                 /* lineNo */
  14,                                  /* colNo */
  "H",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ne_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  157,                                 /* lineNo */
  5,                                   /* colNo */
  "H",                                 /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo oe_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  161,                                 /* lineNo */
  7,                                   /* colNo */
  "dHdq",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo pe_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  162,                                 /* lineNo */
  21,                                  /* colNo */
  "dHdq",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo qe_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  162,                                 /* lineNo */
  7,                                   /* colNo */
  "dHdq",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo re_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  70,                                  /* lineNo */
  15,                                  /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo se_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  70,                                  /* lineNo */
  5,                                   /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo te_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ue_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  112,                                 /* lineNo */
  34,                                  /* colNo */
  "dICdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ve_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  81,                                  /* lineNo */
  9,                                   /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo we_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  78,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo xe_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  112,                                 /* lineNo */
  13,                                  /* colNo */
  "dICdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ye_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  78,                                  /* lineNo */
  9,                                   /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo af_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo bf_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  82,                                  /* lineNo */
  9,                                   /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo cf_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  79,                                  /* lineNo */
  19,                                  /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo df_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  34,                                  /* colNo */
  "dICdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ef_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  79,                                  /* lineNo */
  9,                                   /* colNo */
  "dvdx",                              /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo ff_emlrtBCI = { -1, /* iFirst */
  -1,                                  /* iLast */
  110,                                 /* lineNo */
  13,                                  /* colNo */
  "dICdq",                             /* aName */
  "getD_dot_crb_coder_qi",             /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder_qi.m",/* pName */
  0                                    /* checkKind */
};

/* Function Definitions */
void getD_dot_crb_coder_qi(const emlrtStack *sp, real_T N, const
  emxArray_cell_wrap_0 *jtype, const emxArray_cell_wrap_1 *Xtree, const
  emxArray_real_T *parent, const emxArray_cell_wrap_1 *b_I, const
  emxArray_real_T *transmissionInertia, const emxArray_real_T *q, const
  emxArray_real_T *qd, emxArray_real_T *H, emxArray_real_T *dHdq,
  emxArray_real_T *H_dot)
{
  emxArray_real_T *S;
  real_T d0;
  int32_T i3;
  int32_T i4;
  int32_T loop_ub_tmp;
  emxArray_cell_wrap_1 *Xup;
  emxArray_cell_wrap_2 *v;
  emxArray_cell_wrap_2 *fvp;
  emxArray_cell_wrap_1 *dXupdq;
  emxArray_cell_wrap_3 *dvdx;
  emxArray_cell_wrap_3 *dfvpdx;
  int32_T i;
  int32_T i5;
  emxArray_cell_wrap_1 *IC;
  int32_T loop_ub;
  real_T d1;
  emxArray_cell_wrap_4 *dICdq;
  int32_T b_loop_ub_tmp;
  real_T b_i;
  int32_T i6;
  real_T XJ[36];
  real_T dXJdq[36];
  real_T ddXJddq[36];
  int32_T i7;
  real_T b_qd;
  real_T vJ[6];
  emxArray_real_T *dfhdq;
  int32_T i8;
  int32_T i9;
  int32_T XJ_tmp;
  real_T j;
  emxArray_real_T *dHdq_q_i;
  real_T b_Xup[6];
  uint32_T u0;
  int32_T b_H_dot[2];
  int32_T b_dHdq_q_i[2];
  int32_T exitg1;
  real_T b_dXupdq[6];
  emlrtStack st;
  st.prev = sp;
  st.tls = sp->tls;
  emlrtHeapReferenceStackEnterFcnR2012b(sp);
  emxInit_real_T(sp, &S, 2, &f_emlrtRTEI, true);

  /*  get_gravity(model);%get_gravity(model); */
  /*  variables that need to be differentiated: */
  /*  1. Xup (Xup{i} -> q{i}) */
  /*  2. fvp (fvp{i} -> q{1:i}, qd{1:i}) */
  /*  3. IC  (IC{i}  -> q{1:i}) */
  d0 = static_cast<int32_T>(muDoubleScalarFloor(N));
  if (N != d0) {
    emlrtIntegerCheckR2012b(N, &v_emlrtDCI, sp);
  }

  i3 = S->size[0] * S->size[1];
  S->size[0] = 6;
  if (N != d0) {
    emlrtIntegerCheckR2012b(N, &s_emlrtDCI, sp);
  }

  i4 = static_cast<int32_T>(N);
  S->size[1] = i4;
  emxEnsureCapacity_real_T(sp, S, i3, &f_emlrtRTEI);
  if (N != d0) {
    emlrtIntegerCheckR2012b(N, &w_emlrtDCI, sp);
  }

  loop_ub_tmp = 6 * i4;
  for (i3 = 0; i3 < loop_ub_tmp; i3++) {
    S->data[i3] = 0.0;
  }

  emxInit_cell_wrap_1(sp, &Xup, 2, &r_emlrtRTEI, true);
  emxInit_cell_wrap_2(sp, &v, 2, &s_emlrtRTEI, true);
  emxInit_cell_wrap_2(sp, &fvp, 2, &t_emlrtRTEI, true);
  emxInit_cell_wrap_1(sp, &dXupdq, 2, &u_emlrtRTEI, true);
  emxInit_cell_wrap_3(sp, &dvdx, 2, &v_emlrtRTEI, true);
  emxInit_cell_wrap_3(sp, &dfvpdx, 2, &w_emlrtRTEI, true);
  emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
    &lb_emlrtRTEI, sp);
  i3 = Xup->size[0] * Xup->size[1];
  Xup->size[0] = 1;
  Xup->size[1] = i4;
  emxEnsureCapacity_cell_wrap_1(sp, Xup, i3, &g_emlrtRTEI);
  i3 = v->size[0] * v->size[1];
  v->size[0] = 1;
  v->size[1] = i4;
  emxEnsureCapacity_cell_wrap_2(sp, v, i3, &g_emlrtRTEI);
  i3 = fvp->size[0] * fvp->size[1];
  fvp->size[0] = 1;
  fvp->size[1] = i4;
  emxEnsureCapacity_cell_wrap_2(sp, fvp, i3, &g_emlrtRTEI);
  i3 = dXupdq->size[0] * dXupdq->size[1];
  dXupdq->size[0] = 1;
  dXupdq->size[1] = i4;
  emxEnsureCapacity_cell_wrap_1(sp, dXupdq, i3, &g_emlrtRTEI);
  i3 = dvdx->size[0] * dvdx->size[1];
  dvdx->size[0] = 1;
  dvdx->size[1] = i4;
  emxEnsureCapacity_cell_wrap_3(sp, dvdx, i3, &g_emlrtRTEI);
  i3 = dfvpdx->size[0] * dfvpdx->size[1];
  dfvpdx->size[0] = 1;
  dfvpdx->size[1] = i4;
  emxEnsureCapacity_cell_wrap_3(sp, dfvpdx, i3, &g_emlrtRTEI);
  for (i = 0; i < i4; i++) {
    i3 = Xup->size[1] - 1;
    for (i5 = 0; i5 < 36; i5++) {
      if (i > i3) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i3, &cd_emlrtBCI, sp);
      }

      Xup->data[i].f1[i5] = 0.0;
    }

    i3 = v->size[1] - 1;
    for (i5 = 0; i5 < 6; i5++) {
      if (i > i3) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i3, &dd_emlrtBCI, sp);
      }

      v->data[i].f1[i5] = 0.0;
    }

    i3 = fvp->size[1] - 1;
    for (i5 = 0; i5 < 6; i5++) {
      if (i > i3) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i3, &ed_emlrtBCI, sp);
      }

      fvp->data[i].f1[i5] = 0.0;
    }

    i3 = dXupdq->size[1] - 1;
    for (i5 = 0; i5 < 36; i5++) {
      if (i > i3) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i3, &fd_emlrtBCI, sp);
      }

      dXupdq->data[i].f1[i5] = 0.0;
    }

    d1 = 2.0 * N;
    if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
      emlrtIntegerCheckR2012b(d1, &x_emlrtDCI, sp);
    }

    b_loop_ub_tmp = static_cast<int32_T>(d1);
    loop_ub = 6 * b_loop_ub_tmp - 1;
    i3 = dvdx->size[1] - 1;
    if (i > i3) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i3, &gd_emlrtBCI, sp);
    }

    i3 = dvdx->data[i].f1->size[0] * dvdx->data[i].f1->size[1];
    dvdx->data[i].f1->size[0] = 6;
    i5 = dvdx->size[1] - 1;
    if (i > i5) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i5, &gd_emlrtBCI, sp);
    }

    dvdx->data[i].f1->size[1] = b_loop_ub_tmp;
    emxEnsureCapacity_real_T(sp, dvdx->data[i].f1, i3, &i_emlrtRTEI);
    i3 = dvdx->size[1] - 1;
    i5 = dvdx->size[1] - 1;
    if (i > i5) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i5, &gd_emlrtBCI, sp);
    }

    i5 = dvdx->size[1] - 1;
    if (i > i5) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i5, &gd_emlrtBCI, sp);
    }

    for (i5 = 0; i5 <= loop_ub; i5++) {
      if (i > i3) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i3, &gd_emlrtBCI, sp);
      }

      dvdx->data[i].f1->data[i5] = 0.0;
    }

    d1 = 2.0 * N;
    if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
      emlrtIntegerCheckR2012b(d1, &ab_emlrtDCI, sp);
    }

    b_loop_ub_tmp = static_cast<int32_T>(d1);
    loop_ub = 6 * b_loop_ub_tmp - 1;
    i3 = dfvpdx->size[1] - 1;
    if (i > i3) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i3, &id_emlrtBCI, sp);
    }

    i3 = dfvpdx->data[i].f1->size[0] * dfvpdx->data[i].f1->size[1];
    dfvpdx->data[i].f1->size[0] = 6;
    i5 = dfvpdx->size[1] - 1;
    if (i > i5) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i5, &id_emlrtBCI, sp);
    }

    dfvpdx->data[i].f1->size[1] = b_loop_ub_tmp;
    emxEnsureCapacity_real_T(sp, dfvpdx->data[i].f1, i3, &l_emlrtRTEI);
    i3 = dfvpdx->size[1] - 1;
    i5 = dfvpdx->size[1] - 1;
    if (i > i5) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i5, &id_emlrtBCI, sp);
    }

    i5 = dfvpdx->size[1] - 1;
    if (i > i5) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i5, &id_emlrtBCI, sp);
    }

    for (i5 = 0; i5 <= loop_ub; i5++) {
      if (i > i3) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i3, &id_emlrtBCI, sp);
      }

      dfvpdx->data[i].f1->data[i5] = 0.0;
    }

    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b(sp);
    }
  }

  emxFree_cell_wrap_3(&dfvpdx);
  emxFree_cell_wrap_2(&fvp);
  emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
    &kb_emlrtRTEI, sp);
  for (i = 0; i < i4; i++) {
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
    i3 = jtype->size[1] - 1;
    if (i > i3) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i3, &tb_emlrtBCI, sp);
    }

    i3 = q->size[0];
    i5 = 1 + i;
    if ((i5 < 1) || (i5 > i3)) {
      emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &kd_emlrtBCI, sp);
    }

    i3 = S->size[1];
    i6 = 1 + i;
    if ((i6 < 1) || (i6 > i3)) {
      emlrtDynamicBoundsCheckR2012b(i6, 1, i3, &ld_emlrtBCI, sp);
    }

    st.site = &b_emlrtRSI;
    d_jcalc(&st, jtype->data[i].f1, q->data[i5 - 1], XJ, dXJdq, ddXJddq,
            *(real_T (*)[6])&S->data[6 * (i6 - 1)]);
    i3 = S->size[1];
    i5 = 1 + i;
    if ((i5 < 1) || (i5 > i3)) {
      emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &ad_emlrtBCI, sp);
    }

    i3 = qd->size[0];
    i5 = 1 + i;
    if ((i5 < 1) || (i5 > i3)) {
      emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &yc_emlrtBCI, sp);
    }

    b_qd = qd->data[i];
    for (i3 = 0; i3 < 6; i3++) {
      vJ[i3] = S->data[i3 + 6 * i] * b_qd;
    }

    i3 = Xtree->size[1] - 1;
    if (i > i3) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i3, &pb_emlrtBCI, sp);
    }

    i3 = Xup->size[1] - 1;
    for (i5 = 0; i5 < 6; i5++) {
      for (i6 = 0; i6 < 6; i6++) {
        if (i > i3) {
          emlrtDynamicBoundsCheckR2012b(i, 0, i3, &md_emlrtBCI, sp);
        }

        i7 = i5 + 6 * i6;
        Xup->data[i].f1[i7] = 0.0;
        for (i8 = 0; i8 < 6; i8++) {
          if (i > i3) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i3, &md_emlrtBCI, sp);
          }

          Xup->data[i].f1[i7] += XJ[i5 + 6 * i8] * Xtree->data[i].f1[i8 + 6 * i6];
        }
      }
    }

    i3 = Xtree->size[1] - 1;
    if (i > i3) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i3, &ob_emlrtBCI, sp);
    }

    i3 = dXupdq->size[1] - 1;
    for (i5 = 0; i5 < 6; i5++) {
      for (i6 = 0; i6 < 6; i6++) {
        if (i > i3) {
          emlrtDynamicBoundsCheckR2012b(i, 0, i3, &nd_emlrtBCI, sp);
        }

        i7 = i5 + 6 * i6;
        dXupdq->data[i].f1[i7] = 0.0;
        for (i8 = 0; i8 < 6; i8++) {
          if (i > i3) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i3, &nd_emlrtBCI, sp);
          }

          dXupdq->data[i].f1[i7] += dXJdq[i5 + 6 * i8] * Xtree->data[i].f1[i8 +
            6 * i6];
        }
      }
    }

    i3 = parent->size[1];
    i5 = 1 + i;
    if ((i5 < 1) || (i5 > i3)) {
      emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &od_emlrtBCI, sp);
    }

    if (parent->data[i5 - 1] == 0.0) {
      i3 = v->size[1] - 1;
      for (i5 = 0; i5 < 6; i5++) {
        if (i > i3) {
          emlrtDynamicBoundsCheckR2012b(i, 0, i3, &sd_emlrtBCI, sp);
        }

        v->data[i].f1[i5] = vJ[i5];
      }

      i3 = dvdx->size[1] - 1;
      i5 = dvdx->size[1] - 1;
      if (i > i5) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i5, &re_emlrtBCI, sp);
      }

      i5 = dvdx->data[i].f1->size[1];
      i6 = S->size[1];
      i7 = 1 + i;
      if ((i7 < 1) || (i7 > i6)) {
        emlrtDynamicBoundsCheckR2012b(i7, 1, i6, &xc_emlrtBCI, sp);
      }

      i6 = static_cast<int32_T>(((1.0 + static_cast<real_T>(i)) + N));
      if ((i6 < 1) || (i6 > i5)) {
        emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &wc_emlrtBCI, sp);
      }

      for (i5 = 0; i5 < 6; i5++) {
        if (i > i3) {
          emlrtDynamicBoundsCheckR2012b(i, 0, i3, &se_emlrtBCI, sp);
        }

        dvdx->data[i].f1->data[i5 + 6 * (i6 - 1)] = S->data[i5 + 6 * (i7 - 1)];
      }
    } else {
      i3 = Xup->size[1] - 1;
      if (i > i3) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i3, &nb_emlrtBCI, sp);
      }

      i3 = v->size[1] - 1;
      i5 = parent->size[1];
      i6 = 1 + i;
      if ((i6 < 1) || (i6 > i5)) {
        emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &rd_emlrtBCI, sp);
      }

      d1 = parent->data[i6 - 1];
      if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
        emlrtIntegerCheckR2012b(d1, &r_emlrtDCI, sp);
      }

      i5 = static_cast<int32_T>(d1) - 1;
      if ((i5 < 0) || (i5 > i3)) {
        emlrtDynamicBoundsCheckR2012b(i5, 0, i3, &mb_emlrtBCI, sp);
      }

      i3 = v->size[1] - 1;
      for (i5 = 0; i5 < 6; i5++) {
        d1 = 0.0;
        for (i6 = 0; i6 < 6; i6++) {
          d1 += Xup->data[i].f1[i5 + 6 * i6] * v->data[static_cast<int32_T>
            (parent->data[i]) - 1].f1[i6];
        }

        b_Xup[i5] = d1 + vJ[i5];
      }

      for (i5 = 0; i5 < 6; i5++) {
        if (i > i3) {
          emlrtDynamicBoundsCheckR2012b(i, 0, i3, &vd_emlrtBCI, sp);
        }

        v->data[i].f1[i5] = b_Xup[i5];
      }

      emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
        &jb_emlrtRTEI, sp);
      for (loop_ub = 0; loop_ub < i4; loop_ub++) {
        u0 = 1U + loop_ub;
        if (u0 == static_cast<uint32_T>((1 + i))) {
          i3 = dvdx->size[1] - 1;
          i5 = parent->size[1];
          i6 = 1 + i;
          if ((i6 < 1) || (i6 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &ce_emlrtBCI, sp);
          }

          d1 = parent->data[i6 - 1];
          if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
            emlrtIntegerCheckR2012b(d1, &p_emlrtDCI, sp);
          }

          i5 = static_cast<int32_T>(d1) - 1;
          if ((i5 < 0) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 0, i3, &u_emlrtBCI, sp);
          }

          i3 = dXupdq->size[1] - 1;
          if (i > i3) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i3, &s_emlrtBCI, sp);
          }

          i3 = v->size[1] - 1;
          i5 = parent->size[1];
          i6 = 1 + i;
          if ((i6 < 1) || (i6 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &de_emlrtBCI, sp);
          }

          d1 = parent->data[i6 - 1];
          if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
            emlrtIntegerCheckR2012b(d1, &q_emlrtDCI, sp);
          }

          i5 = static_cast<int32_T>(d1) - 1;
          if ((i5 < 0) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 0, i3, &r_emlrtBCI, sp);
          }

          i3 = Xup->size[1] - 1;
          if (i > i3) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i3, &q_emlrtBCI, sp);
          }

          i3 = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1].f1->size[1];
          i5 = 1 + loop_ub;
          if ((i5 < 1) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &vc_emlrtBCI, sp);
          }

          for (i3 = 0; i3 < 6; i3++) {
            d1 = 0.0;
            for (i5 = 0; i5 < 6; i5++) {
              d1 += dXupdq->data[i].f1[i3 + 6 * i5] * v->data[static_cast<
                int32_T>(parent->data[i]) - 1].f1[i5];
            }

            b_dXupdq[i3] = d1;
          }

          for (i3 = 0; i3 < 6; i3++) {
            d1 = 0.0;
            for (i5 = 0; i5 < 6; i5++) {
              d1 += Xup->data[i].f1[i3 + 6 * i5] * dvdx->data[static_cast<
                int32_T>(parent->data[i]) - 1].f1->data[i5 + 6 * loop_ub];
            }

            b_Xup[i3] = d1;
          }

          i3 = dvdx->size[1] - 1;
          i5 = dvdx->size[1] - 1;
          if (i > i5) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i5, &we_emlrtBCI, sp);
          }

          i5 = dvdx->data[i].f1->size[1];
          i6 = static_cast<int32_T>((1U + loop_ub));
          if ((i6 < 1) || (i6 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &uc_emlrtBCI, sp);
          }

          for (i5 = 0; i5 < 6; i5++) {
            if (i > i3) {
              emlrtDynamicBoundsCheckR2012b(i, 0, i3, &ye_emlrtBCI, sp);
            }

            dvdx->data[i].f1->data[i5 + 6 * loop_ub] = b_dXupdq[i5] + b_Xup[i5];
          }

          i3 = dvdx->size[1] - 1;
          i5 = parent->size[1];
          i6 = 1 + i;
          if ((i6 < 1) || (i6 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &he_emlrtBCI, sp);
          }

          d1 = parent->data[i6 - 1];
          if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
            emlrtIntegerCheckR2012b(d1, &o_emlrtDCI, sp);
          }

          i5 = static_cast<int32_T>(d1) - 1;
          if ((i5 < 0) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 0, i3, &n_emlrtBCI, sp);
          }

          i3 = Xup->size[1] - 1;
          if (i > i3) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i3, &l_emlrtBCI, sp);
          }

          i3 = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1].f1->size[1];
          i5 = static_cast<int32_T>(((1.0 + static_cast<real_T>(loop_ub)) + N));
          if ((i5 < 1) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &tc_emlrtBCI, sp);
          }

          for (i3 = 0; i3 < 6; i3++) {
            vJ[i3] = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1]
              .f1->data[i3 + 6 * (i5 - 1)];
          }

          i3 = dvdx->size[1] - 1;
          i5 = dvdx->size[1] - 1;
          if (i > i5) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i5, &cf_emlrtBCI, sp);
          }

          i5 = dvdx->data[i].f1->size[1];
          i6 = S->size[1];
          i7 = 1 + i;
          if ((i7 < 1) || (i7 > i6)) {
            emlrtDynamicBoundsCheckR2012b(i7, 1, i6, &sc_emlrtBCI, sp);
          }

          i6 = static_cast<int32_T>(((1.0 + static_cast<real_T>(loop_ub)) + N));
          if ((i6 < 1) || (i6 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &rc_emlrtBCI, sp);
          }

          for (i5 = 0; i5 < 6; i5++) {
            d1 = 0.0;
            for (i8 = 0; i8 < 6; i8++) {
              d1 += Xup->data[i].f1[i5 + 6 * i8] * vJ[i8];
            }

            if (i > i3) {
              emlrtDynamicBoundsCheckR2012b(i, 0, i3, &ef_emlrtBCI, sp);
            }

            dvdx->data[i].f1->data[i5 + 6 * (i6 - 1)] = d1 + S->data[i5 + 6 *
              (i7 - 1)];
          }
        } else {
          i3 = dvdx->size[1] - 1;
          i5 = parent->size[1];
          i6 = 1 + i;
          if ((i6 < 1) || (i6 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &be_emlrtBCI, sp);
          }

          d1 = parent->data[i6 - 1];
          if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
            emlrtIntegerCheckR2012b(d1, &n_emlrtDCI, sp);
          }

          i5 = static_cast<int32_T>(d1) - 1;
          if ((i5 < 0) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 0, i3, &v_emlrtBCI, sp);
          }

          i3 = Xup->size[1] - 1;
          if (i > i3) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i3, &t_emlrtBCI, sp);
          }

          i3 = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1].f1->size[1];
          i5 = 1 + loop_ub;
          if ((i5 < 1) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &qc_emlrtBCI, sp);
          }

          i3 = dvdx->size[1] - 1;
          i5 = dvdx->size[1] - 1;
          if (i > i5) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i5, &te_emlrtBCI, sp);
          }

          i5 = dvdx->data[i].f1->size[1];
          for (i6 = 0; i6 < 6; i6++) {
            d1 = 0.0;
            for (i7 = 0; i7 < 6; i7++) {
              d1 += Xup->data[i].f1[i6 + 6 * i7] * dvdx->data[static_cast<
                int32_T>(parent->data[i]) - 1].f1->data[i7 + 6 * loop_ub];
            }

            b_Xup[i6] = d1;
          }

          i6 = static_cast<int32_T>(u0);
          if ((i6 < 1) || (i6 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &bd_emlrtBCI, sp);
          }

          for (i5 = 0; i5 < 6; i5++) {
            if (i > i3) {
              emlrtDynamicBoundsCheckR2012b(i, 0, i3, &ve_emlrtBCI, sp);
            }

            dvdx->data[i].f1->data[i5 + 6 * loop_ub] = b_Xup[i5];
          }

          i3 = dvdx->size[1] - 1;
          i5 = parent->size[1];
          i6 = 1 + i;
          if ((i6 < 1) || (i6 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &ge_emlrtBCI, sp);
          }

          d1 = parent->data[i6 - 1];
          if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
            emlrtIntegerCheckR2012b(d1, &m_emlrtDCI, sp);
          }

          i5 = static_cast<int32_T>(d1) - 1;
          if ((i5 < 0) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 0, i3, &o_emlrtBCI, sp);
          }

          i3 = Xup->size[1] - 1;
          if (i > i3) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i3, &m_emlrtBCI, sp);
          }

          i3 = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1].f1->size[1];
          i5 = static_cast<int32_T>(((1.0 + static_cast<real_T>(loop_ub)) + N));
          if ((i5 < 1) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &pc_emlrtBCI, sp);
          }

          for (i3 = 0; i3 < 6; i3++) {
            vJ[i3] = dvdx->data[static_cast<int32_T>(parent->data[i]) - 1]
              .f1->data[i3 + 6 * (i5 - 1)];
          }

          i3 = dvdx->size[1] - 1;
          i6 = dvdx->size[1] - 1;
          if (i > i6) {
            emlrtDynamicBoundsCheckR2012b(i, 0, i6, &af_emlrtBCI, sp);
          }

          i6 = dvdx->data[i].f1->size[1];
          if ((i5 < 1) || (i5 > i6)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i6, &g_emlrtBCI, sp);
          }

          i5--;
          for (i6 = 0; i6 < 6; i6++) {
            if (i > i3) {
              emlrtDynamicBoundsCheckR2012b(i, 0, i3, &bf_emlrtBCI, sp);
            }

            i7 = i6 + 6 * i5;
            dvdx->data[i].f1->data[i7] = 0.0;
            for (i8 = 0; i8 < 6; i8++) {
              if (i > i3) {
                emlrtDynamicBoundsCheckR2012b(i, 0, i3, &bf_emlrtBCI, sp);
              }

              dvdx->data[i].f1->data[i7] += Xup->data[i].f1[i6 + 6 * i8] * vJ[i8];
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
  emxInit_cell_wrap_1(sp, &IC, 2, &h_emlrtRTEI, true);
  i3 = IC->size[0] * IC->size[1];
  IC->size[0] = 1;
  IC->size[1] = b_I->size[1];
  emxEnsureCapacity_cell_wrap_1(sp, IC, i3, &h_emlrtRTEI);
  loop_ub = b_I->size[0] * b_I->size[1];
  for (i3 = 0; i3 < loop_ub; i3++) {
    IC->data[i3] = b_I->data[i3];
  }

  emxInit_cell_wrap_4(sp, &dICdq, 2, &x_emlrtRTEI, true);

  /*  composite inertia calculation */
  i3 = static_cast<int32_T>(((1.0 + (-1.0 - N)) / -1.0));
  emlrtForLoopVectorCheckR2012b(N, -1.0, 1.0, mxDOUBLE_CLASS, i3, &ib_emlrtRTEI,
    sp);
  i5 = dICdq->size[0] * dICdq->size[1];
  dICdq->size[0] = 1;
  dICdq->size[1] = i4;
  emxEnsureCapacity_cell_wrap_4(sp, dICdq, i5, &g_emlrtRTEI);
  for (i = 0; i < i3; i++) {
    b_i = N + -static_cast<real_T>(i);
    if (N != d0) {
      emlrtIntegerCheckR2012b(N, &y_emlrtDCI, sp);
    }

    loop_ub = 36 * i4 - 1;
    i5 = dICdq->size[1] - 1;
    d1 = static_cast<int32_T>(muDoubleScalarFloor(b_i));
    if (b_i != d1) {
      emlrtIntegerCheckR2012b(b_i, &bb_emlrtDCI, sp);
    }

    i6 = static_cast<int32_T>(b_i) - 1;
    if ((i6 < 0) || (i6 > i5)) {
      emlrtDynamicBoundsCheckR2012b(i6, 0, i5, &hd_emlrtBCI, sp);
    }

    i5 = dICdq->data[i6].f1->size[0] * dICdq->data[i6].f1->size[1] * dICdq->
      data[i6].f1->size[2];
    dICdq->data[i6].f1->size[0] = 6;
    i7 = dICdq->size[1] - 1;
    if (b_i != d1) {
      emlrtIntegerCheckR2012b(b_i, &bb_emlrtDCI, sp);
    }

    if ((i6 < 0) || (i6 > i7)) {
      emlrtDynamicBoundsCheckR2012b(i6, 0, i7, &hd_emlrtBCI, sp);
    }

    dICdq->data[i6].f1->size[1] = 6;
    i7 = dICdq->size[1] - 1;
    if (b_i != d1) {
      emlrtIntegerCheckR2012b(b_i, &bb_emlrtDCI, sp);
    }

    if ((i6 < 0) || (i6 > i7)) {
      emlrtDynamicBoundsCheckR2012b(i6, 0, i7, &hd_emlrtBCI, sp);
    }

    dICdq->data[i6].f1->size[2] = i4;
    emxEnsureCapacity_real_T(sp, dICdq->data[i6].f1, i5, &k_emlrtRTEI);
    i5 = dICdq->size[1] - 1;
    i7 = dICdq->size[1] - 1;
    if (b_i != d1) {
      emlrtIntegerCheckR2012b(b_i, &bb_emlrtDCI, sp);
    }

    if ((i6 < 0) || (i6 > i7)) {
      emlrtDynamicBoundsCheckR2012b(i6, 0, i7, &hd_emlrtBCI, sp);
    }

    i7 = dICdq->size[1] - 1;
    if (b_i != d1) {
      emlrtIntegerCheckR2012b(b_i, &bb_emlrtDCI, sp);
    }

    if ((i6 < 0) || (i6 > i7)) {
      emlrtDynamicBoundsCheckR2012b(i6, 0, i7, &hd_emlrtBCI, sp);
    }

    i7 = dICdq->size[1] - 1;
    if (b_i != d1) {
      emlrtIntegerCheckR2012b(b_i, &bb_emlrtDCI, sp);
    }

    if ((i6 < 0) || (i6 > i7)) {
      emlrtDynamicBoundsCheckR2012b(i6, 0, i7, &hd_emlrtBCI, sp);
    }

    for (i7 = 0; i7 <= loop_ub; i7++) {
      if (b_i != d1) {
        emlrtIntegerCheckR2012b(b_i, &bb_emlrtDCI, sp);
      }

      if ((i6 < 0) || (i6 > i5)) {
        emlrtDynamicBoundsCheckR2012b(i6, 0, i5, &hd_emlrtBCI, sp);
      }

      dICdq->data[i6].f1->data[i7] = 0.0;
    }

    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b(sp);
    }
  }

  emlrtForLoopVectorCheckR2012b(N, -1.0, 1.0, mxDOUBLE_CLASS, i3, &hb_emlrtRTEI,
    sp);
  for (i = 0; i < i3; i++) {
    b_i = N + -static_cast<real_T>(i);
    i5 = parent->size[1];
    i6 = static_cast<int32_T>(b_i);
    if ((i6 < 1) || (i6 > i5)) {
      emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &jd_emlrtBCI, sp);
    }

    if (parent->data[i6 - 1] != 0.0) {
      i5 = Xup->size[1] - 1;
      i7 = static_cast<int32_T>(b_i) - 1;
      if ((i7 < 0) || (i7 > i5)) {
        emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &sb_emlrtBCI, sp);
      }

      i5 = IC->size[1] - 1;
      i7 = static_cast<int32_T>(b_i) - 1;
      if ((i7 < 0) || (i7 > i5)) {
        emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &rb_emlrtBCI, sp);
      }

      i5 = Xup->size[1] - 1;
      i7 = static_cast<int32_T>(b_i) - 1;
      if ((i7 < 0) || (i7 > i5)) {
        emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &qb_emlrtBCI, sp);
      }

      i5 = IC->size[1] - 1;
      for (i7 = 0; i7 < 6; i7++) {
        for (i8 = 0; i8 < 6; i8++) {
          d1 = 0.0;
          for (i9 = 0; i9 < 6; i9++) {
            b_loop_ub_tmp = static_cast<int32_T>(b_i) - 1;
            loop_ub = static_cast<int32_T>(b_i) - 1;
            d1 += Xup->data[b_loop_ub_tmp].f1[i9 + 6 * i7] * IC->data[loop_ub].
              f1[i9 + 6 * i8];
          }

          ddXJddq[i7 + 6 * i8] = d1;
        }
      }

      i7 = IC->size[1] - 1;
      for (i8 = 0; i8 < 6; i8++) {
        for (i9 = 0; i9 < 6; i9++) {
          d1 = 0.0;
          for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
            loop_ub = static_cast<int32_T>(b_i) - 1;
            d1 += ddXJddq[i8 + 6 * b_loop_ub_tmp] * Xup->data[loop_ub]
              .f1[b_loop_ub_tmp + 6 * i9];
          }

          b_loop_ub_tmp = parent->size[1];
          if ((i6 < 1) || (i6 > b_loop_ub_tmp)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, b_loop_ub_tmp, &qd_emlrtBCI, sp);
          }

          b_qd = parent->data[i6 - 1];
          if (b_qd != static_cast<int32_T>(muDoubleScalarFloor(b_qd))) {
            emlrtIntegerCheckR2012b(b_qd, &eb_emlrtDCI, sp);
          }

          b_loop_ub_tmp = static_cast<int32_T>(b_qd) - 1;
          if ((b_loop_ub_tmp < 0) || (b_loop_ub_tmp > i5)) {
            emlrtDynamicBoundsCheckR2012b(b_loop_ub_tmp, 0, i5, &pd_emlrtBCI, sp);
          }

          XJ_tmp = i8 + 6 * i9;
          XJ[XJ_tmp] = IC->data[b_loop_ub_tmp].f1[XJ_tmp] + d1;
        }
      }

      for (i5 = 0; i5 < 36; i5++) {
        i8 = parent->size[1];
        if ((i6 < 1) || (i6 > i8)) {
          emlrtDynamicBoundsCheckR2012b(i6, 1, i8, &ud_emlrtBCI, sp);
        }

        d1 = parent->data[i6 - 1];
        if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
          emlrtIntegerCheckR2012b(d1, &fb_emlrtDCI, sp);
        }

        i8 = static_cast<int32_T>(d1) - 1;
        if ((i8 < 0) || (i8 > i7)) {
          emlrtDynamicBoundsCheckR2012b(i8, 0, i7, &td_emlrtBCI, sp);
        }

        IC->data[i8].f1[i5] = XJ[i5];
      }

      emlrtForLoopVectorCheckR2012b(N, -1.0, 1.0, mxDOUBLE_CLASS, i3,
        &gb_emlrtRTEI, sp);
      for (XJ_tmp = 0; XJ_tmp < i3; XJ_tmp++) {
        j = N + -static_cast<real_T>(XJ_tmp);
        if (b_i == j) {
          i5 = dICdq->size[1] - 1;
          i7 = parent->size[1];
          if ((i6 < 1) || (i6 > i7)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i7, &xd_emlrtBCI, sp);
          }

          d1 = parent->data[i6 - 1];
          if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
            emlrtIntegerCheckR2012b(d1, &l_emlrtDCI, sp);
          }

          i7 = static_cast<int32_T>(d1) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &jb_emlrtBCI, sp);
          }

          i5 = dICdq->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &hb_emlrtBCI, sp);
          }

          i5 = parent->size[1];
          if ((i6 < 1) || (i6 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &ae_emlrtBCI, sp);
          }

          d1 = parent->data[i6 - 1];
          if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
            emlrtIntegerCheckR2012b(d1, &k_emlrtDCI, sp);
          }

          i5 = dXupdq->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &eb_emlrtBCI, sp);
          }

          i5 = IC->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &db_emlrtBCI, sp);
          }

          i5 = Xup->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &cb_emlrtBCI, sp);
          }

          i5 = Xup->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &bb_emlrtBCI, sp);
          }

          i5 = dICdq->data[static_cast<int32_T>(b_i) - 1].f1->size[2];
          i7 = static_cast<int32_T>(j);
          if ((i7 < 1) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 1, i5, &nc_emlrtBCI, sp);
          }

          i5 = Xup->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &ab_emlrtBCI, sp);
          }

          i5 = Xup->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &y_emlrtBCI, sp);
          }

          i5 = IC->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &x_emlrtBCI, sp);
          }

          i5 = dXupdq->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &w_emlrtBCI, sp);
          }

          i5 = dICdq->data[static_cast<int32_T>(parent->data[static_cast<int32_T>
            (b_i) - 1]) - 1].f1->size[2];
          for (i7 = 0; i7 < 6; i7++) {
            for (i8 = 0; i8 < 6; i8++) {
              d1 = 0.0;
              for (i9 = 0; i9 < 6; i9++) {
                b_loop_ub_tmp = static_cast<int32_T>(b_i) - 1;
                loop_ub = static_cast<int32_T>(b_i) - 1;
                d1 += dXupdq->data[b_loop_ub_tmp].f1[i9 + 6 * i7] * IC->
                  data[loop_ub].f1[i9 + 6 * i8];
              }

              XJ[i7 + 6 * i8] = d1;
            }
          }

          for (i7 = 0; i7 < 6; i7++) {
            for (i8 = 0; i8 < 6; i8++) {
              d1 = 0.0;
              for (i9 = 0; i9 < 6; i9++) {
                b_loop_ub_tmp = static_cast<int32_T>(b_i) - 1;
                d1 += Xup->data[b_loop_ub_tmp].f1[i9 + 6 * i7] * dICdq->
                  data[static_cast<int32_T>(b_i) - 1].f1->data[(i9 + 6 * i8) +
                  36 * (static_cast<int32_T>(j) - 1)];
              }

              ddXJddq[i7 + 6 * i8] = d1;
            }
          }

          i7 = static_cast<int32_T>(j);
          if ((i7 < 1) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 1, i5, &oc_emlrtBCI, sp);
          }

          for (i5 = 0; i5 < 6; i5++) {
            for (i7 = 0; i7 < 6; i7++) {
              d1 = 0.0;
              for (i8 = 0; i8 < 6; i8++) {
                i9 = static_cast<int32_T>(b_i) - 1;
                d1 += XJ[i5 + 6 * i8] * Xup->data[i9].f1[i8 + 6 * i7];
              }

              b_loop_ub_tmp = i5 + 6 * i7;
              dXJdq[b_loop_ub_tmp] = dICdq->data[static_cast<int32_T>
                (parent->data[static_cast<int32_T>(b_i) - 1]) - 1].f1->
                data[b_loop_ub_tmp + 36 * (static_cast<int32_T>(j) - 1)] + d1;
            }
          }

          for (i5 = 0; i5 < 6; i5++) {
            for (i7 = 0; i7 < 6; i7++) {
              d1 = 0.0;
              for (i8 = 0; i8 < 6; i8++) {
                i9 = static_cast<int32_T>(b_i) - 1;
                d1 += ddXJddq[i5 + 6 * i8] * Xup->data[i9].f1[i8 + 6 * i7];
              }

              XJ[i5 + 6 * i7] = d1;
            }
          }

          for (i5 = 0; i5 < 6; i5++) {
            for (i7 = 0; i7 < 6; i7++) {
              d1 = 0.0;
              for (i8 = 0; i8 < 6; i8++) {
                i9 = static_cast<int32_T>(b_i) - 1;
                b_loop_ub_tmp = static_cast<int32_T>(b_i) - 1;
                d1 += Xup->data[i9].f1[i8 + 6 * i5] * IC->data[b_loop_ub_tmp]
                  .f1[i8 + 6 * i7];
              }

              ddXJddq[i5 + 6 * i7] = d1;
            }
          }

          i5 = dICdq->size[1] - 1;
          i7 = dICdq->size[1] - 1;
          i8 = static_cast<int32_T>(parent->data[static_cast<int32_T>(b_i) - 1])
            - 1;
          if ((i8 < 0) || (i8 > i7)) {
            emlrtDynamicBoundsCheckR2012b(i8, 0, i7, &df_emlrtBCI, sp);
          }

          i7 = dICdq->data[i8].f1->size[2];
          i8 = static_cast<int32_T>(j);
          if ((i8 < 1) || (i8 > i7)) {
            emlrtDynamicBoundsCheckR2012b(i8, 1, i7, &mc_emlrtBCI, sp);
          }

          for (i7 = 0; i7 < 6; i7++) {
            for (i8 = 0; i8 < 6; i8++) {
              d1 = 0.0;
              for (i9 = 0; i9 < 6; i9++) {
                b_loop_ub_tmp = static_cast<int32_T>(b_i) - 1;
                d1 += ddXJddq[i7 + 6 * i9] * dXupdq->data[b_loop_ub_tmp].f1[i9 +
                  6 * i8];
              }

              i9 = static_cast<int32_T>(parent->data[static_cast<int32_T>(b_i) -
                1]) - 1;
              if ((i9 < 0) || (i9 > i5)) {
                emlrtDynamicBoundsCheckR2012b(i9, 0, i5, &ff_emlrtBCI, sp);
              }

              b_loop_ub_tmp = i7 + 6 * i8;
              dICdq->data[i9].f1->data[b_loop_ub_tmp + 36 * (static_cast<int32_T>
                (j) - 1)] = (dXJdq[b_loop_ub_tmp] + XJ[b_loop_ub_tmp]) + d1;
            }
          }
        } else {
          i5 = dICdq->size[1] - 1;
          i7 = parent->size[1];
          if ((i6 < 1) || (i6 > i7)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i7, &wd_emlrtBCI, sp);
          }

          d1 = parent->data[i6 - 1];
          if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
            emlrtIntegerCheckR2012b(d1, &j_emlrtDCI, sp);
          }

          i7 = static_cast<int32_T>(d1) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &kb_emlrtBCI, sp);
          }

          i5 = dICdq->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &ib_emlrtBCI, sp);
          }

          i5 = parent->size[1];
          if ((i6 < 1) || (i6 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i5, &yd_emlrtBCI, sp);
          }

          d1 = parent->data[i6 - 1];
          if (d1 != static_cast<int32_T>(muDoubleScalarFloor(d1))) {
            emlrtIntegerCheckR2012b(d1, &i_emlrtDCI, sp);
          }

          i5 = Xup->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &gb_emlrtBCI, sp);
          }

          i5 = dICdq->data[static_cast<int32_T>(b_i) - 1].f1->size[2];
          i7 = static_cast<int32_T>(j);
          if ((i7 < 1) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 1, i5, &kc_emlrtBCI, sp);
          }

          i5 = Xup->size[1] - 1;
          i7 = static_cast<int32_T>(b_i) - 1;
          if ((i7 < 0) || (i7 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i7, 0, i5, &fb_emlrtBCI, sp);
          }

          i5 = dICdq->data[static_cast<int32_T>(parent->data[static_cast<int32_T>
            (b_i) - 1]) - 1].f1->size[2];
          for (i7 = 0; i7 < 6; i7++) {
            for (i8 = 0; i8 < 6; i8++) {
              d1 = 0.0;
              for (i9 = 0; i9 < 6; i9++) {
                b_loop_ub_tmp = static_cast<int32_T>(b_i) - 1;
                d1 += Xup->data[b_loop_ub_tmp].f1[i9 + 6 * i7] * dICdq->
                  data[static_cast<int32_T>(b_i) - 1].f1->data[(i9 + 6 * i8) +
                  36 * (static_cast<int32_T>(j) - 1)];
              }

              ddXJddq[i7 + 6 * i8] = d1;
            }
          }

          i7 = dICdq->size[1] - 1;
          i8 = dICdq->size[1] - 1;
          i9 = static_cast<int32_T>(parent->data[static_cast<int32_T>(b_i) - 1])
            - 1;
          if ((i9 < 0) || (i9 > i8)) {
            emlrtDynamicBoundsCheckR2012b(i9, 0, i8, &ue_emlrtBCI, sp);
          }

          i8 = dICdq->data[i9].f1->size[2];
          i9 = static_cast<int32_T>(j);
          if ((i9 < 1) || (i9 > i5)) {
            emlrtDynamicBoundsCheckR2012b(i9, 1, i5, &lc_emlrtBCI, sp);
          }

          for (i5 = 0; i5 < 6; i5++) {
            for (i9 = 0; i9 < 6; i9++) {
              d1 = 0.0;
              for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                loop_ub = static_cast<int32_T>(b_i) - 1;
                d1 += ddXJddq[i5 + 6 * b_loop_ub_tmp] * Xup->data[loop_ub]
                  .f1[b_loop_ub_tmp + 6 * i9];
              }

              b_loop_ub_tmp = i5 + 6 * i9;
              dXJdq[b_loop_ub_tmp] = dICdq->data[static_cast<int32_T>
                (parent->data[static_cast<int32_T>(b_i) - 1]) - 1].f1->
                data[b_loop_ub_tmp + 36 * (static_cast<int32_T>(j) - 1)] + d1;
            }
          }

          i5 = static_cast<int32_T>(j);
          if ((i5 < 1) || (i5 > i8)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i8, &jc_emlrtBCI, sp);
          }

          for (i5 = 0; i5 < 6; i5++) {
            for (i8 = 0; i8 < 6; i8++) {
              i9 = static_cast<int32_T>(parent->data[static_cast<int32_T>(b_i) -
                1]) - 1;
              if ((i9 < 0) || (i9 > i7)) {
                emlrtDynamicBoundsCheckR2012b(i9, 0, i7, &xe_emlrtBCI, sp);
              }

              b_loop_ub_tmp = i8 + 6 * i5;
              dICdq->data[i9].f1->data[b_loop_ub_tmp + 36 * (static_cast<int32_T>
                (j) - 1)] = dXJdq[b_loop_ub_tmp];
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

  if (N != d0) {
    emlrtIntegerCheckR2012b(N, &cb_emlrtDCI, sp);
  }

  i3 = H->size[0] * H->size[1];
  H->size[0] = i4;
  H->size[1] = i4;
  emxEnsureCapacity_real_T(sp, H, i3, &j_emlrtRTEI);
  b_loop_ub_tmp = i4 * i4;
  for (i3 = 0; i3 < b_loop_ub_tmp; i3++) {
    H->data[i3] = 0.0;
  }

  if (N != d0) {
    emlrtIntegerCheckR2012b(N, &db_emlrtDCI, sp);
  }

  i3 = dHdq->size[0] * dHdq->size[1] * dHdq->size[2];
  dHdq->size[0] = i4;
  dHdq->size[1] = i4;
  dHdq->size[2] = i4;
  emxEnsureCapacity_real_T(sp, dHdq, i3, &m_emlrtRTEI);
  loop_ub = b_loop_ub_tmp * i4;
  for (i3 = 0; i3 < loop_ub; i3++) {
    dHdq->data[i3] = 0.0;
  }

  emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
    &fb_emlrtRTEI, sp);
  emxInit_real_T(sp, &dfhdq, 2, &o_emlrtRTEI, true);
  for (i = 0; i < i4; i++) {
    i3 = IC->size[1] - 1;
    if (i > i3) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i3, &lb_emlrtBCI, sp);
    }

    i3 = S->size[1];
    i5 = 1 + i;
    if ((i5 < 1) || (i5 > i3)) {
      emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &ic_emlrtBCI, sp);
    }

    for (i3 = 0; i3 < 6; i3++) {
      d1 = 0.0;
      for (i5 = 0; i5 < 6; i5++) {
        d1 += IC->data[i].f1[i3 + 6 * i5] * S->data[i5 + 6 * i];
      }

      vJ[i3] = d1;
    }

    if (N != d0) {
      emlrtIntegerCheckR2012b(N, &gb_emlrtDCI, sp);
    }

    i3 = dfhdq->size[0] * dfhdq->size[1];
    dfhdq->size[0] = 6;
    dfhdq->size[1] = i4;
    emxEnsureCapacity_real_T(sp, dfhdq, i3, &o_emlrtRTEI);
    for (i3 = 0; i3 < loop_ub_tmp; i3++) {
      dfhdq->data[i3] = 0.0;
    }

    emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
      &eb_emlrtRTEI, sp);
    for (loop_ub = 0; loop_ub < i4; loop_ub++) {
      i3 = dICdq->size[1] - 1;
      if (i > i3) {
        emlrtDynamicBoundsCheckR2012b(i, 0, i3, &p_emlrtBCI, sp);
      }

      i3 = dICdq->data[i].f1->size[2];
      i5 = 1 + loop_ub;
      if ((i5 < 1) || (i5 > i3)) {
        emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &hc_emlrtBCI, sp);
      }

      i3 = S->size[1];
      i5 = 1 + i;
      if ((i5 < 1) || (i5 > i3)) {
        emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &gc_emlrtBCI, sp);
      }

      i3 = dfhdq->size[1];
      i5 = static_cast<int32_T>((1U + loop_ub));
      if ((i5 < 1) || (i5 > i3)) {
        emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &f_emlrtBCI, sp);
      }

      for (i3 = 0; i3 < 6; i3++) {
        i5 = i3 + 6 * loop_ub;
        dfhdq->data[i5] = 0.0;
        for (i6 = 0; i6 < 6; i6++) {
          dfhdq->data[i5] += dICdq->data[i].f1->data[(i3 + 6 * i6) + 36 *
            loop_ub] * S->data[i6 + 6 * i];
        }
      }

      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(sp);
      }
    }

    i3 = S->size[1];
    i5 = 1 + i;
    if ((i5 < 1) || (i5 > i3)) {
      emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &fc_emlrtBCI, sp);
    }

    b_qd = 0.0;
    for (loop_ub = 0; loop_ub < 6; loop_ub++) {
      b_qd += S->data[loop_ub + 6 * i] * vJ[loop_ub];
    }

    i3 = transmissionInertia->size[1] - 1;
    if (i > i3) {
      emlrtDynamicBoundsCheckR2012b(i, 0, i3, &ee_emlrtBCI, sp);
    }

    i3 = H->size[0];
    i5 = 1 + i;
    if ((i5 < 1) || (i5 > i3)) {
      emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &fe_emlrtBCI, sp);
    }

    i3 = H->size[1];
    i6 = 1 + i;
    if ((i6 < 1) || (i6 > i3)) {
      emlrtDynamicBoundsCheckR2012b(i6, 1, i3, &fe_emlrtBCI, sp);
    }

    H->data[(i5 + H->size[0] * (i6 - 1)) - 1] = b_qd + transmissionInertia->
      data[i];
    emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
      &db_emlrtRTEI, sp);
    for (loop_ub = 0; loop_ub < i4; loop_ub++) {
      i3 = S->size[1];
      i5 = 1 + i;
      if ((i5 < 1) || (i5 > i3)) {
        emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &ec_emlrtBCI, sp);
      }

      i3 = dfhdq->size[1];
      i5 = 1 + loop_ub;
      if ((i5 < 1) || (i5 > i3)) {
        emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &dc_emlrtBCI, sp);
      }

      b_qd = 0.0;
      for (XJ_tmp = 0; XJ_tmp < 6; XJ_tmp++) {
        b_qd += S->data[XJ_tmp + 6 * i] * dfhdq->data[XJ_tmp + 6 * loop_ub];
      }

      i3 = dHdq->size[0];
      i5 = 1 + i;
      if ((i5 < 1) || (i5 > i3)) {
        emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &je_emlrtBCI, sp);
      }

      i3 = dHdq->size[1];
      i6 = 1 + i;
      if ((i6 < 1) || (i6 > i3)) {
        emlrtDynamicBoundsCheckR2012b(i6, 1, i3, &je_emlrtBCI, sp);
      }

      i3 = dHdq->size[2];
      i7 = static_cast<int32_T>((1U + loop_ub));
      if ((i7 < 1) || (i7 > i3)) {
        emlrtDynamicBoundsCheckR2012b(i7, 1, i3, &je_emlrtBCI, sp);
      }

      dHdq->data[((i5 + dHdq->size[0] * (i6 - 1)) + dHdq->size[0] * dHdq->size[1]
                  * (i7 - 1)) - 1] = b_qd;
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(sp);
      }
    }

    j = 1.0 + static_cast<real_T>(i);
    do {
      exitg1 = 0;
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(sp);
      }

      i3 = parent->size[1];
      i5 = static_cast<int32_T>(j);
      if ((i5 < 1) || (i5 > i3)) {
        emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &ie_emlrtBCI, sp);
      }

      if (parent->data[i5 - 1] > 0.0) {
        emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
          &cb_emlrtRTEI, sp);
        for (loop_ub = 0; loop_ub < i4; loop_ub++) {
          u0 = 1U + loop_ub;
          if (u0 == static_cast<uint32_T>(j)) {
            i3 = dXupdq->size[1] - 1;
            i6 = static_cast<int32_T>(j) - 1;
            if ((i6 < 0) || (i6 > i3)) {
              emlrtDynamicBoundsCheckR2012b(i6, 0, i3, &i_emlrtBCI, sp);
            }

            i3 = Xup->size[1] - 1;
            i6 = static_cast<int32_T>(j) - 1;
            if ((i6 < 0) || (i6 > i3)) {
              emlrtDynamicBoundsCheckR2012b(i6, 0, i3, &h_emlrtBCI, sp);
            }

            i3 = dfhdq->size[1];
            i6 = 1 + loop_ub;
            if ((i6 < 1) || (i6 > i3)) {
              emlrtDynamicBoundsCheckR2012b(i6, 1, i3, &cc_emlrtBCI, sp);
            }

            for (i3 = 0; i3 < 6; i3++) {
              d1 = 0.0;
              for (i6 = 0; i6 < 6; i6++) {
                d1 += dXupdq->data[static_cast<int32_T>(j) - 1].f1[i6 + 6 * i3] *
                  vJ[i6];
              }

              b_dXupdq[i3] = d1;
            }

            for (i3 = 0; i3 < 6; i3++) {
              d1 = 0.0;
              for (i6 = 0; i6 < 6; i6++) {
                d1 += Xup->data[static_cast<int32_T>(j) - 1].f1[i6 + 6 * i3] *
                  dfhdq->data[i6 + 6 * loop_ub];
              }

              b_Xup[i3] = d1;
            }

            i3 = dfhdq->size[1];
            i6 = static_cast<int32_T>((1U + loop_ub));
            if ((i6 < 1) || (i6 > i3)) {
              emlrtDynamicBoundsCheckR2012b(i6, 1, i3, &bc_emlrtBCI, sp);
            }

            for (i3 = 0; i3 < 6; i3++) {
              dfhdq->data[i3 + 6 * loop_ub] = b_dXupdq[i3] + b_Xup[i3];
            }
          } else {
            i3 = Xup->size[1] - 1;
            i6 = static_cast<int32_T>(j) - 1;
            if ((i6 < 0) || (i6 > i3)) {
              emlrtDynamicBoundsCheckR2012b(i6, 0, i3, &j_emlrtBCI, sp);
            }

            i3 = dfhdq->size[1];
            i6 = 1 + loop_ub;
            if ((i6 < 1) || (i6 > i3)) {
              emlrtDynamicBoundsCheckR2012b(i6, 1, i3, &ac_emlrtBCI, sp);
            }

            i3 = dfhdq->size[1];
            for (i6 = 0; i6 < 6; i6++) {
              d1 = 0.0;
              for (i7 = 0; i7 < 6; i7++) {
                d1 += Xup->data[static_cast<int32_T>(j) - 1].f1[i7 + 6 * i6] *
                  dfhdq->data[i7 + 6 * loop_ub];
              }

              b_Xup[i6] = d1;
            }

            i6 = static_cast<int32_T>(u0);
            if ((i6 < 1) || (i6 > i3)) {
              emlrtDynamicBoundsCheckR2012b(i6, 1, i3, &e_emlrtBCI, sp);
            }

            for (i3 = 0; i3 < 6; i3++) {
              dfhdq->data[i3 + 6 * loop_ub] = b_Xup[i3];
            }
          }

          if (*emlrtBreakCheckR2012bFlagVar != 0) {
            emlrtBreakCheckR2012b(sp);
          }
        }

        i3 = Xup->size[1] - 1;
        i6 = static_cast<int32_T>(j) - 1;
        if ((i6 < 0) || (i6 > i3)) {
          emlrtDynamicBoundsCheckR2012b(i6, 0, i3, &k_emlrtBCI, sp);
        }

        for (i3 = 0; i3 < 6; i3++) {
          d1 = 0.0;
          for (i6 = 0; i6 < 6; i6++) {
            d1 += Xup->data[static_cast<int32_T>(j) - 1].f1[i6 + 6 * i3] * vJ[i6];
          }

          b_Xup[i3] = d1;
        }

        for (i3 = 0; i3 < 6; i3++) {
          vJ[i3] = b_Xup[i3];
        }

        i3 = parent->size[1];
        if ((i5 < 1) || (i5 > i3)) {
          emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &ke_emlrtBCI, sp);
        }

        j = parent->data[i5 - 1];
        i3 = S->size[1];
        if (j != static_cast<int32_T>(muDoubleScalarFloor(j))) {
          emlrtIntegerCheckR2012b(j, &h_emlrtDCI, sp);
        }

        i5 = static_cast<int32_T>(j);
        if ((i5 < 1) || (i5 > i3)) {
          emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &yb_emlrtBCI, sp);
        }

        b_qd = 0.0;
        for (loop_ub = 0; loop_ub < 6; loop_ub++) {
          b_qd += S->data[loop_ub + 6 * (static_cast<int32_T>(j) - 1)] *
            vJ[loop_ub];
        }

        i3 = H->size[0];
        i5 = 1 + i;
        if ((i5 < 1) || (i5 > i3)) {
          emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &le_emlrtBCI, sp);
        }

        i3 = H->size[1];
        i6 = static_cast<int32_T>(j);
        if ((i6 < 1) || (i6 > i3)) {
          emlrtDynamicBoundsCheckR2012b(i6, 1, i3, &le_emlrtBCI, sp);
        }

        H->data[(i5 + H->size[0] * (i6 - 1)) - 1] = b_qd;
        i3 = H->size[0];
        i5 = 1 + i;
        if ((i5 < 1) || (i5 > i3)) {
          emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &me_emlrtBCI, sp);
        }

        i3 = H->size[1];
        i6 = static_cast<int32_T>(j);
        if ((i6 < 1) || (i6 > i3)) {
          emlrtDynamicBoundsCheckR2012b(i6, 1, i3, &me_emlrtBCI, sp);
        }

        i3 = H->size[0];
        i7 = static_cast<int32_T>(j);
        if ((i7 < 1) || (i7 > i3)) {
          emlrtDynamicBoundsCheckR2012b(i7, 1, i3, &ne_emlrtBCI, sp);
        }

        i3 = H->size[1];
        i8 = 1 + i;
        if ((i8 < 1) || (i8 > i3)) {
          emlrtDynamicBoundsCheckR2012b(i8, 1, i3, &ne_emlrtBCI, sp);
        }

        H->data[(i7 + H->size[0] * (i8 - 1)) - 1] = H->data[(i5 + H->size[0] *
          (i6 - 1)) - 1];
        emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
          &bb_emlrtRTEI, sp);
        for (loop_ub = 0; loop_ub < i4; loop_ub++) {
          i3 = S->size[1];
          i5 = static_cast<int32_T>(j);
          if ((i5 < 1) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &xb_emlrtBCI, sp);
          }

          i3 = dfhdq->size[1];
          i5 = 1 + loop_ub;
          if ((i5 < 1) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &wb_emlrtBCI, sp);
          }

          b_qd = 0.0;
          for (XJ_tmp = 0; XJ_tmp < 6; XJ_tmp++) {
            b_qd += S->data[XJ_tmp + 6 * (static_cast<int32_T>(j) - 1)] *
              dfhdq->data[XJ_tmp + 6 * loop_ub];
          }

          i3 = dHdq->size[0];
          i5 = 1 + i;
          if ((i5 < 1) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &oe_emlrtBCI, sp);
          }

          i3 = dHdq->size[1];
          i6 = static_cast<int32_T>(j);
          if ((i6 < 1) || (i6 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i3, &oe_emlrtBCI, sp);
          }

          i3 = dHdq->size[2];
          i7 = static_cast<int32_T>((1U + loop_ub));
          if ((i7 < 1) || (i7 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i7, 1, i3, &oe_emlrtBCI, sp);
          }

          dHdq->data[((i5 + dHdq->size[0] * (i6 - 1)) + dHdq->size[0] *
                      dHdq->size[1] * (i7 - 1)) - 1] = b_qd;
          i3 = dHdq->size[0];
          i5 = 1 + i;
          if ((i5 < 1) || (i5 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &pe_emlrtBCI, sp);
          }

          i3 = dHdq->size[1];
          i6 = static_cast<int32_T>(j);
          if ((i6 < 1) || (i6 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i6, 1, i3, &pe_emlrtBCI, sp);
          }

          i3 = dHdq->size[2];
          if ((i7 < 1) || (i7 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i7, 1, i3, &pe_emlrtBCI, sp);
          }

          i3 = dHdq->size[0];
          i8 = static_cast<int32_T>(j);
          if ((i8 < 1) || (i8 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i8, 1, i3, &qe_emlrtBCI, sp);
          }

          i3 = dHdq->size[1];
          i9 = 1 + i;
          if ((i9 < 1) || (i9 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i9, 1, i3, &qe_emlrtBCI, sp);
          }

          i3 = dHdq->size[2];
          if ((i7 < 1) || (i7 > i3)) {
            emlrtDynamicBoundsCheckR2012b(i7, 1, i3, &qe_emlrtBCI, sp);
          }

          dHdq->data[((i8 + dHdq->size[0] * (i9 - 1)) + dHdq->size[0] *
                      dHdq->size[1] * (i7 - 1)) - 1] = dHdq->data[((i5 +
            dHdq->size[0] * (i6 - 1)) + dHdq->size[0] * dHdq->size[1] * (i7 - 1))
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
  i3 = H_dot->size[0] * H_dot->size[1];
  if (N != d0) {
    emlrtIntegerCheckR2012b(N, &t_emlrtDCI, sp);
  }

  H_dot->size[0] = i4;
  if (N != d0) {
    emlrtIntegerCheckR2012b(N, &u_emlrtDCI, sp);
  }

  H_dot->size[1] = i4;
  emxEnsureCapacity_real_T(sp, H_dot, i3, &n_emlrtRTEI);
  if (N != d0) {
    emlrtIntegerCheckR2012b(N, &hb_emlrtDCI, sp);
  }

  for (i3 = 0; i3 < b_loop_ub_tmp; i3++) {
    H_dot->data[i3] = 0.0;
  }

  emlrtForLoopVectorCheckR2012b(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
    &ab_emlrtRTEI, sp);
  emxInit_real_T(sp, &dHdq_q_i, 2, &p_emlrtRTEI, true);
  for (XJ_tmp = 0; XJ_tmp < i4; XJ_tmp++) {
    i3 = dHdq->size[2];
    i5 = 1 + XJ_tmp;
    if ((i5 < 1) || (i5 > i3)) {
      emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &vb_emlrtBCI, sp);
    }

    i3 = qd->size[0];
    i5 = 1 + XJ_tmp;
    if ((i5 < 1) || (i5 > i3)) {
      emlrtDynamicBoundsCheckR2012b(i5, 1, i3, &ub_emlrtBCI, sp);
    }

    b_qd = qd->data[XJ_tmp];
    loop_ub = dHdq->size[0];
    b_loop_ub_tmp = dHdq->size[1];
    i3 = dHdq_q_i->size[0] * dHdq_q_i->size[1];
    dHdq_q_i->size[0] = loop_ub;
    dHdq_q_i->size[1] = b_loop_ub_tmp;
    emxEnsureCapacity_real_T(sp, dHdq_q_i, i3, &p_emlrtRTEI);
    for (i3 = 0; i3 < b_loop_ub_tmp; i3++) {
      for (i5 = 0; i5 < loop_ub; i5++) {
        dHdq_q_i->data[i5 + dHdq_q_i->size[0] * i3] = dHdq->data[(i5 +
          dHdq->size[0] * i3) + dHdq->size[0] * dHdq->size[1] * XJ_tmp] * b_qd;
      }
    }

    b_H_dot[0] = H_dot->size[0];
    b_H_dot[1] = H_dot->size[1];
    b_dHdq_q_i[0] = dHdq_q_i->size[0];
    b_dHdq_q_i[1] = dHdq_q_i->size[1];
    if ((b_H_dot[0] != b_dHdq_q_i[0]) || (b_H_dot[1] != b_dHdq_q_i[1])) {
      emlrtSizeEqCheckNDR2012b(&b_H_dot[0], &b_dHdq_q_i[0], &c_emlrtECI, sp);
    }

    i3 = H_dot->size[0] * H_dot->size[1];
    i5 = H_dot->size[0] * H_dot->size[1];
    emxEnsureCapacity_real_T(sp, H_dot, i5, &q_emlrtRTEI);
    loop_ub = i3 - 1;
    for (i3 = 0; i3 <= loop_ub; i3++) {
      H_dot->data[i3] += dHdq_q_i->data[i3];
    }

    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b(sp);
    }
  }

  emxFree_real_T(&dHdq_q_i);
  emlrtHeapReferenceStackLeaveFcnR2012b(sp);
}

/* End of code generation (getD_dot_crb_coder_qi.cpp) */
