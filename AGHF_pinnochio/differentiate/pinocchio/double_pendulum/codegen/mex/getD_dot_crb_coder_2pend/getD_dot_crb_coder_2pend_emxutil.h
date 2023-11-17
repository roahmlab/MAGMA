/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * getD_dot_crb_coder_2pend_emxutil.h
 *
 * Code generation for function 'getD_dot_crb_coder_2pend_emxutil'
 *
 */

#pragma once

/* Include files */
#include "getD_dot_crb_coder_2pend_types.h"
#include "rtwtypes.h"
#include "emlrt.h"
#include "mex.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Function Declarations */
void emxEnsureCapacity_cell_wrap_1(const emlrtStack *sp,
                                   emxArray_cell_wrap_1 *emxArray,
                                   int32_T oldNumel,
                                   const emlrtRTEInfo *srcLocation);

void emxEnsureCapacity_cell_wrap_2(const emlrtStack *sp,
                                   emxArray_cell_wrap_2 *emxArray,
                                   int32_T oldNumel,
                                   const emlrtRTEInfo *srcLocation);

void emxEnsureCapacity_cell_wrap_3(const emlrtStack *sp,
                                   emxArray_cell_wrap_3 *emxArray,
                                   int32_T oldNumel,
                                   const emlrtRTEInfo *srcLocation);

void emxEnsureCapacity_cell_wrap_4(const emlrtStack *sp,
                                   emxArray_cell_wrap_4 *emxArray,
                                   int32_T oldNumel,
                                   const emlrtRTEInfo *srcLocation);

void emxEnsureCapacity_real_T(const emlrtStack *sp, emxArray_real_T *emxArray,
                              int32_T oldNumel,
                              const emlrtRTEInfo *srcLocation);

void emxExpand_cell_wrap_3(const emlrtStack *sp, emxArray_cell_wrap_3 *emxArray,
                           int32_T fromIndex, int32_T toIndex,
                           const emlrtRTEInfo *srcLocation);

void emxExpand_cell_wrap_4(const emlrtStack *sp, emxArray_cell_wrap_4 *emxArray,
                           int32_T fromIndex, int32_T toIndex,
                           const emlrtRTEInfo *srcLocation);

void emxFreeStruct_cell_wrap_3(const emlrtStack *sp, cell_wrap_3 *pStruct);

void emxFreeStruct_cell_wrap_4(const emlrtStack *sp, cell_wrap_4 *pStruct);

void emxFree_cell_wrap_1(const emlrtStack *sp,
                         emxArray_cell_wrap_1 **pEmxArray);

void emxFree_cell_wrap_2(const emlrtStack *sp,
                         emxArray_cell_wrap_2 **pEmxArray);

void emxFree_cell_wrap_3(const emlrtStack *sp,
                         emxArray_cell_wrap_3 **pEmxArray);

void emxFree_cell_wrap_4(const emlrtStack *sp,
                         emxArray_cell_wrap_4 **pEmxArray);

void emxFree_real_T(const emlrtStack *sp, emxArray_real_T **pEmxArray);

void emxInitStruct_cell_wrap_3(const emlrtStack *sp, cell_wrap_3 *pStruct,
                               const emlrtRTEInfo *srcLocation);

void emxInitStruct_cell_wrap_4(const emlrtStack *sp, cell_wrap_4 *pStruct,
                               const emlrtRTEInfo *srcLocation);

void emxInit_cell_wrap_1(const emlrtStack *sp, emxArray_cell_wrap_1 **pEmxArray,
                         const emlrtRTEInfo *srcLocation);

void emxInit_cell_wrap_2(const emlrtStack *sp, emxArray_cell_wrap_2 **pEmxArray,
                         const emlrtRTEInfo *srcLocation);

void emxInit_cell_wrap_3(const emlrtStack *sp, emxArray_cell_wrap_3 **pEmxArray,
                         const emlrtRTEInfo *srcLocation);

void emxInit_cell_wrap_4(const emlrtStack *sp, emxArray_cell_wrap_4 **pEmxArray,
                         const emlrtRTEInfo *srcLocation);

void emxInit_real_T(const emlrtStack *sp, emxArray_real_T **pEmxArray,
                    int32_T numDimensions, const emlrtRTEInfo *srcLocation,
                    boolean_T doPush);

void emxTrim_cell_wrap_3(const emlrtStack *sp, emxArray_cell_wrap_3 *emxArray,
                         int32_T fromIndex, int32_T toIndex);

void emxTrim_cell_wrap_4(const emlrtStack *sp, emxArray_cell_wrap_4 *emxArray,
                         int32_T fromIndex, int32_T toIndex);

/* End of code generation (getD_dot_crb_coder_2pend_emxutil.h) */
