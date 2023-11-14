//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// main.cpp
//
// Code generation for function 'main'
//

/*************************************************************************/
/* This automatically generated example C++ main file shows how to call  */
/* entry-point functions that MATLAB Coder generated. You must customize */
/* this file for your application. Do not modify this file directly.     */
/* Instead, make a copy of this file, modify it, and integrate it into   */
/* your development environment.                                         */
/*                                                                       */
/* This file initializes entry-point function arguments to a default     */
/* size and value before calling the entry-point functions. It does      */
/* not store or use any values returned from the entry-point functions.  */
/* If necessary, it does pre-allocate memory for returned values.        */
/* You can use this file as a starting point for a main function that    */
/* you can deploy in your application.                                   */
/*                                                                       */
/* After you copy the file, and before you deploy it, you must make the  */
/* following changes:                                                    */
/* * For variable-size function arguments, change the example sizes to   */
/* the sizes that your application requires.                             */
/* * Change the example values of function arguments to the values that  */
/* your application requires.                                            */
/* * If the entry-point functions return values, store these values or   */
/* otherwise use them as required by your application.                   */
/*                                                                       */
/*************************************************************************/

// Include files
#include "main.h"
#include "getdHdq_crb_coder_2pend.h"
#include "getdHdq_crb_coder_2pend_terminate.h"
#include "getdHdq_crb_coder_2pend_types.h"
#include "coder_array.h"
#include <string.h>

// Function Declarations
static void argInit_1x2_cell_wrap_0(cell_wrap_0 result[2]);

static void argInit_1x2_cell_wrap_1(cell_wrap_1 result[2]);

static void argInit_1x2_char_T(char result[2]);

static void argInit_1x2_real_T(double result[2]);

static void argInit_6x6_real_T(double result[36]);

static cell_wrap_0 argInit_cell_wrap_0();

static void argInit_cell_wrap_1(cell_wrap_1 *result);

static char argInit_char_T();

static double argInit_real_T();

// Function Definitions
static void argInit_1x2_cell_wrap_0(cell_wrap_0 result[2])
{
  // Loop over the array to initialize each element.
  for (int idx1{0}; idx1 < 2; idx1++) {
    // Set the value of the array element.
    // Change this value to the value that the application requires.
    result[idx1] = argInit_cell_wrap_0();
  }
}

static void argInit_1x2_cell_wrap_1(cell_wrap_1 result[2])
{
  // Loop over the array to initialize each element.
  for (int idx1{0}; idx1 < 2; idx1++) {
    // Set the value of the array element.
    // Change this value to the value that the application requires.
    argInit_cell_wrap_1(&result[idx1]);
  }
}

static void argInit_1x2_char_T(char result[2])
{
  // Loop over the array to initialize each element.
  for (int idx1{0}; idx1 < 2; idx1++) {
    // Set the value of the array element.
    // Change this value to the value that the application requires.
    result[idx1] = argInit_char_T();
  }
}

static void argInit_1x2_real_T(double result[2])
{
  // Loop over the array to initialize each element.
  for (int idx1{0}; idx1 < 2; idx1++) {
    // Set the value of the array element.
    // Change this value to the value that the application requires.
    result[idx1] = argInit_real_T();
  }
}

static void argInit_6x6_real_T(double result[36])
{
  // Loop over the array to initialize each element.
  for (int i{0}; i < 36; i++) {
    // Set the value of the array element.
    // Change this value to the value that the application requires.
    result[i] = argInit_real_T();
  }
}

static cell_wrap_0 argInit_cell_wrap_0()
{
  cell_wrap_0 result;
  // Set the value of each structure field.
  // Change this value to the value that the application requires.
  argInit_1x2_char_T(result.f1);
  return result;
}

static void argInit_cell_wrap_1(cell_wrap_1 *result)
{
  // Set the value of each structure field.
  // Change this value to the value that the application requires.
  argInit_6x6_real_T(result->f1);
}

static char argInit_char_T()
{
  return '?';
}

static double argInit_real_T()
{
  return 0.0;
}

int main(int, char **)
{
  // The initialize function is being called automatically from your entry-point
  // function. So, a call to initialize is not included here. Invoke the
  // entry-point functions.
  // You can call entry-point functions multiple times.
  main_getdHdq_crb_coder_2pend();
  // Terminate the application.
  // You do not need to do this more than one time.
  getdHdq_crb_coder_2pend_terminate();
  return 0;
}

void main_getdHdq_crb_coder_2pend()
{
  coder::array<double, 3U> dHdq;
  coder::array<double, 2U> H;
  cell_wrap_0 rv[2];
  cell_wrap_1 Xtree_tmp[2];
  double parent_tmp[2];
  double q_tmp[2];
  // Initialize function 'getdHdq_crb_coder_2pend' input arguments.
  // Initialize function input argument 'jtype'.
  // Initialize function input argument 'Xtree'.
  argInit_1x2_cell_wrap_1(Xtree_tmp);
  // Initialize function input argument 'parent'.
  argInit_1x2_real_T(parent_tmp);
  // Initialize function input argument 'I'.
  // Initialize function input argument 'transmissionInertia'.
  // Initialize function input argument 'q'.
  argInit_1x2_real_T(q_tmp);
  // Initialize function input argument 'qd'.
  // Call the entry-point 'getdHdq_crb_coder_2pend'.
  argInit_1x2_cell_wrap_0(rv);
  getdHdq_crb_coder_2pend(argInit_real_T(), rv, Xtree_tmp, parent_tmp,
                          Xtree_tmp, parent_tmp, q_tmp, q_tmp, H, dHdq);
}

// End of code generation (main.cpp)
