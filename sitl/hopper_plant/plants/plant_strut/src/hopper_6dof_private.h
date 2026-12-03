/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: hopper_6dof_private.h
 *
 * Code generated for Simulink model 'hopper_6dof'.
 *
 * Model version                  : 4.17
 * Simulink Coder version         : 26.2 (R2026b) 22-May-2026
 * C/C++ source code generated on : Mon Nov 23 17:53:20 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM 64-bit (LP64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef hopper_6dof_private_h_
#define hopper_6dof_private_h_
#include <stdbool.h>
#include <stdint.h>
#include "complex_types.h"
#include "hopper_6dof_types.h"
#include "hopper_6dof.h"

/* Private macros used by the generated code to access rtModel */
#ifndef rtmIsMajorTimeStep
#define rtmIsMajorTimeStep(rtm)        (((rtm)->Timing.simTimeStep) == MAJOR_TIME_STEP)
#endif

#ifndef rtmIsMinorTimeStep
#define rtmIsMinorTimeStep(rtm)        (((rtm)->Timing.simTimeStep) == MINOR_TIME_STEP)
#endif

#ifndef rtmSetTPtr
#define rtmSetTPtr(rtm, val)           ((rtm)->Timing.t = (val))
#endif

extern double rt_roundd_snf(double u);
extern double rt_urand_Upu32_Yd_f_pw_snf(uint32_t *u);
extern double rt_nrand_Upu32_Yd_f_pw_snf(uint32_t *u);
extern double rt_TDelayInterpolate(double tMinusDelay, double tStart, double
  *uBuf, int32_t bufSz, int32_t *lastIdx, int32_t oldestIdx, int32_t newIdx,
  double initOutput, bool discrete, bool minorStepAndTAtLastMajorOutput);
extern double look2_binlxpw(double u0, double u1, const double bp0[], const
  double bp1[], const double table[], const uint32_t maxIndex[2], uint32_t
  stride);
extern uint32_t plook_binx(double u, const double bp[], uint32_t maxIndex,
  double *fraction);
extern double intrp3d_l_pw(const uint32_t bpIndex[], const double frac[], const
  double table[], const uint32_t stride[]);
extern uint32_t binsearch_u32d(double u, const double bp[], uint32_t startIndex,
  uint32_t maxIndex);

/* private model entry point functions */
extern void hopper_6dof_derivatives(void);

#endif                                 /* hopper_6dof_private_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
