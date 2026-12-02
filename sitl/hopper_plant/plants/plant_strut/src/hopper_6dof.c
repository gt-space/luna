/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: hopper_6dof.c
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

#include "hopper_6dof.h"
#include "hopper_6dof_types.h"
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include "hopper_6dof_private.h"
#include "rt_assert.h"
#include "rt_nonfinite.h"

/* Continuous states */
X_hopper_6dof_T hopper_6dof_X;

/* Disabled State Vector */
XDis_hopper_6dof_T hopper_6dof_XDis;

/* Block signals and states (default storage) */
DW_hopper_6dof_T hopper_6dof_DW;

/* External inputs (root inport signals with default storage) */
ExtU_hopper_6dof_T hopper_6dof_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_hopper_6dof_T hopper_6dof_Y;

/* Real-time model */
static RT_MODEL_hopper_6dof_T hopper_6dof_M_;
RT_MODEL_hopper_6dof_T *const hopper_6dof_M = &hopper_6dof_M_;

/* Forward declaration for local functions */
static void hopper_6dof_cross(const double a[3], const double b[3], double c[3]);
static void hopper_6dof_nav_quat_from_dcm(const double A[9], double q[4]);
static double hopper_6dof_norm(const double x[3]);
static void hopper_6dof_completeFrame(const double direction[3], double A[9]);
static void hopper_6dof_sensor_frame(const double x[13], const double f_b[3],
  const double dcm_be[9], const double cg[3], const double noise[26], double t,
  s32nthNZxbItXzpgMJkidMD_hoppe_T *st, double meas[26], bool valid[9], double
  stamp[9], double truth[26]);
static void hopper_6dof_mt19937ar_reset(coder_internal_mt19937ar_hopp_T *obj,
  uint32_t varargin_1);
static double hopper_6dof_RandStream_rand(coder_internal_RandStream_hop_T *s);
static void hopper_6d_genrand_uint32_vector(uint32_t mt[625], uint32_t u[2]);
static double hopper_6dof_genrandu(uint32_t mt[625]);
static void rate_scheduler(void);
double rt_TDelayInterpolate(double tMinusDelay, double tStart, double *uBuf,
  int32_t bufSz, int32_t *lastIdx, int32_t oldestIdx, int32_t newIdx, double
  initOutput, bool discrete, bool minorStepAndTAtLastMajorOutput)
{
  double yout;
  if ((newIdx == 0) && (oldestIdx == 0) && (tMinusDelay > tStart)) {
    yout = initOutput;
  } else if (tMinusDelay <= tStart) {
    yout = initOutput;
  } else if (tMinusDelay <= uBuf[bufSz + oldestIdx]) {
    if (discrete) {
      yout = uBuf[oldestIdx];
    } else {
      double t1;
      double t2;
      double u2;
      int32_t i;
      i = oldestIdx + 1;
      if (bufSz - 1 == oldestIdx) {
        i = 0;
      }

      t1 = uBuf[bufSz + oldestIdx];
      t2 = uBuf[bufSz + i];
      yout = uBuf[oldestIdx];
      u2 = uBuf[i];
      if (t2 == t1) {
        if (tMinusDelay >= t2) {
          yout = u2;
        }
      } else {
        t1 = (t2 - tMinusDelay) / (t2 - t1);
        yout = (1.0 - t1) * u2 + t1 * yout;
      }
    }
  } else {
    int32_t i;
    if (minorStepAndTAtLastMajorOutput) {
      if (newIdx != 0) {
        if (*lastIdx == newIdx) {
          (*lastIdx)--;
        }

        newIdx--;
      } else {
        if (*lastIdx == newIdx) {
          *lastIdx = bufSz - 1;
        }

        newIdx = bufSz - 1;
      }
    }

    i = *lastIdx;
    if (uBuf[bufSz + i] < tMinusDelay) {
      while ((uBuf[bufSz + i] < tMinusDelay) && !(i == newIdx)) {
        if (i < bufSz - 1) {
          i++;
        } else {
          i = 0;
        }
      }
    } else {
      while (uBuf[bufSz + i] >= tMinusDelay) {
        if (i > 0) {
          i--;
        } else {
          i = bufSz - 1;
        }
      }

      if (i < bufSz - 1) {
        i++;
      } else {
        i = 0;
      }
    }

    *lastIdx = i;
    if (discrete) {
      double t1;
      t1 = 2.842170943040401E-14 * fabs(uBuf[bufSz + i]);
      t1 = fmax(t1, 2.842170943040401E-14) / 2.0;
      if (tMinusDelay >= uBuf[bufSz + i] - t1) {
        yout = uBuf[i];
      } else if (i == 0) {
        yout = uBuf[bufSz - 1];
      } else {
        yout = uBuf[i - 1];
      }
    } else {
      double t1;
      double t2;
      double u2;
      if (i == 0) {
        t1 = uBuf[bufSz + (bufSz - 1)];
        yout = uBuf[bufSz - 1];
      } else {
        t1 = uBuf[bufSz + (i - 1)];
        yout = uBuf[i - 1];
      }

      t2 = uBuf[bufSz + i];
      u2 = uBuf[i];
      if (t2 == t1) {
        if (tMinusDelay >= t2) {
          yout = u2;
        }
      } else {
        t1 = (t2 - tMinusDelay) / (t2 - t1);
        yout = (1.0 - t1) * u2 + t1 * yout;
      }
    }
  }

  return yout;
}

double look2_binlxpw(double u0, double u1, const double bp0[], const double bp1[],
                     const double table[], const uint32_t maxIndex[2], uint32_t
                     stride)
{
  double fractions[2];
  double frac;
  double yL_0d0;
  double yL_0d1;
  uint32_t bpIndices[2];
  uint32_t bpIdx;
  uint32_t iLeft;
  uint32_t iRght;

  /* Column-major Lookup 2-D
     Search method: 'binary'
     Use previous index: 'off'
     Interpolation method: 'Linear point-slope'
     Extrapolation method: 'Linear'
     Use last breakpoint for index at or above upper limit: 'off'
     Remove protection against out-of-range input in generated code: 'off'
   */
  /* Prelookup - Index and Fraction
     Index Search method: 'binary'
     Extrapolation method: 'Linear'
     Use previous index: 'off'
     Use last breakpoint for index at or above upper limit: 'off'
     Remove protection against out-of-range input in generated code: 'off'
   */
  if (u0 <= bp0[0U]) {
    iLeft = 0U;
    frac = (u0 - bp0[0U]) / (bp0[1U] - bp0[0U]);
  } else if (u0 < bp0[maxIndex[0U]]) {
    /* Binary Search */
    bpIdx = maxIndex[0U] >> 1U;
    iLeft = 0U;
    iRght = maxIndex[0U];
    while (iRght - iLeft > 1U) {
      if (u0 < bp0[bpIdx]) {
        iRght = bpIdx;
      } else {
        iLeft = bpIdx;
      }

      bpIdx = (iRght + iLeft) >> 1U;
    }

    frac = (u0 - bp0[iLeft]) / (bp0[iLeft + 1U] - bp0[iLeft]);
  } else {
    iLeft = maxIndex[0U] - 1U;
    frac = (u0 - bp0[maxIndex[0U] - 1U]) / (bp0[maxIndex[0U]] - bp0[maxIndex[0U]
      - 1U]);
  }

  fractions[0U] = frac;
  bpIndices[0U] = iLeft;

  /* Prelookup - Index and Fraction
     Index Search method: 'binary'
     Extrapolation method: 'Linear'
     Use previous index: 'off'
     Use last breakpoint for index at or above upper limit: 'off'
     Remove protection against out-of-range input in generated code: 'off'
   */
  if (u1 <= bp1[0U]) {
    iLeft = 0U;
    frac = (u1 - bp1[0U]) / (bp1[1U] - bp1[0U]);
  } else if (u1 < bp1[maxIndex[1U]]) {
    /* Binary Search */
    bpIdx = maxIndex[1U] >> 1U;
    iLeft = 0U;
    iRght = maxIndex[1U];
    while (iRght - iLeft > 1U) {
      if (u1 < bp1[bpIdx]) {
        iRght = bpIdx;
      } else {
        iLeft = bpIdx;
      }

      bpIdx = (iRght + iLeft) >> 1U;
    }

    frac = (u1 - bp1[iLeft]) / (bp1[iLeft + 1U] - bp1[iLeft]);
  } else {
    iLeft = maxIndex[1U] - 1U;
    frac = (u1 - bp1[maxIndex[1U] - 1U]) / (bp1[maxIndex[1U]] - bp1[maxIndex[1U]
      - 1U]);
  }

  /* Column-major Interpolation 2-D
     Interpolation method: 'Linear point-slope'
     Use last breakpoint for index at or above upper limit: 'off'
     Overflow mode: 'portable wrapping'
   */
  bpIdx = iLeft * stride + bpIndices[0U];
  yL_0d0 = table[bpIdx];
  yL_0d0 += (table[bpIdx + 1U] - yL_0d0) * fractions[0U];
  bpIdx += stride;
  yL_0d1 = table[bpIdx];
  return (((table[bpIdx + 1U] - yL_0d1) * fractions[0U] + yL_0d1) - yL_0d0) *
    frac + yL_0d0;
}

uint32_t plook_binx(double u, const double bp[], uint32_t maxIndex, double
                    *fraction)
{
  uint32_t bpIndex;

  /* Prelookup - Index and Fraction
     Index Search method: 'binary'
     Extrapolation method: 'Linear'
     Use previous index: 'off'
     Use last breakpoint for index at or above upper limit: 'off'
     Remove protection against out-of-range input in generated code: 'off'
   */
  if (u <= bp[0U]) {
    bpIndex = 0U;
    *fraction = (u - bp[0U]) / (bp[1U] - bp[0U]);
  } else if (u < bp[maxIndex]) {
    bpIndex = binsearch_u32d(u, bp, maxIndex >> 1U, maxIndex);
    *fraction = (u - bp[bpIndex]) / (bp[bpIndex + 1U] - bp[bpIndex]);
  } else {
    bpIndex = maxIndex - 1U;
    *fraction = (u - bp[maxIndex - 1U]) / (bp[maxIndex] - bp[maxIndex - 1U]);
  }

  return bpIndex;
}

double intrp3d_l_pw(const uint32_t bpIndex[], const double frac[], const double
                    table[], const uint32_t stride[])
{
  double yL_0d0;
  double yL_1d;
  double yL_2d;
  uint32_t offset_0d;
  uint32_t offset_2d;

  /* Column-major Interpolation 3-D
     Interpolation method: 'Linear point-slope'
     Use last breakpoint for index at or above upper limit: 'off'
     Overflow mode: 'portable wrapping'
   */
  offset_2d = (bpIndex[2U] * stride[2U] + bpIndex[1U] * stride[1U]) + bpIndex[0U];
  yL_0d0 = table[offset_2d];
  yL_1d = (table[offset_2d + 1U] - yL_0d0) * frac[0U] + yL_0d0;
  offset_0d = offset_2d + stride[1U];
  yL_0d0 = table[offset_0d];
  yL_2d = (((table[offset_0d + 1U] - yL_0d0) * frac[0U] + yL_0d0) - yL_1d) *
    frac[1U] + yL_1d;
  offset_2d += stride[2U];
  yL_0d0 = table[offset_2d];
  yL_1d = (table[offset_2d + 1U] - yL_0d0) * frac[0U] + yL_0d0;
  offset_0d = offset_2d + stride[1U];
  yL_0d0 = table[offset_0d];
  return (((((table[offset_0d + 1U] - yL_0d0) * frac[0U] + yL_0d0) - yL_1d) *
           frac[1U] + yL_1d) - yL_2d) * frac[2U] + yL_2d;
}

uint32_t binsearch_u32d(double u, const double bp[], uint32_t startIndex,
  uint32_t maxIndex)
{
  uint32_t bpIdx;
  uint32_t bpIndex;
  uint32_t iRght;

  /* Binary Search */
  bpIdx = startIndex;
  bpIndex = 0U;
  iRght = maxIndex;
  while (iRght - bpIndex > 1U) {
    if (u < bp[bpIdx]) {
      iRght = bpIdx;
    } else {
      bpIndex = bpIdx;
    }

    bpIdx = (iRght + bpIndex) >> 1U;
  }

  return bpIndex;
}

/*
 *         This function updates active task flag for each subrate.
 *         The function is called at model base rate, hence the
 *         generated code self-manages all its subrates.
 */
static void rate_scheduler(void)
{
  /* Compute which subrates run during the next base time step.  Subrates
   * are an integer multiple of the base rate counter.  Therefore, the subtask
   * counter is reset when it reaches its limit (zero means run).
   *
   * Sample time offsets are handled by priming the counter with the
   * appropriate non-zero value in the model initialize function.
   */
  (hopper_6dof_M->Timing.TaskCounters.TID[2])++;
  if ((hopper_6dof_M->Timing.TaskCounters.TID[2]) > 1) {/* Sample time: [0.002s, 0.0s] */
    hopper_6dof_M->Timing.TaskCounters.TID[2] = 0;
  }

  (hopper_6dof_M->Timing.TaskCounters.TID[3])++;
  if ((hopper_6dof_M->Timing.TaskCounters.TID[3]) > 9) {/* Sample time: [0.01s, 0.001s] */
    hopper_6dof_M->Timing.TaskCounters.TID[3] = 0;
  }

  (hopper_6dof_M->Timing.TaskCounters.TID[4])++;
  if ((hopper_6dof_M->Timing.TaskCounters.TID[4]) > 99) {/* Sample time: [0.1s, 0.0s] */
    hopper_6dof_M->Timing.TaskCounters.TID[4] = 0;
  }

  (hopper_6dof_M->Timing.TaskCounters.TID[5])++;
  if ((hopper_6dof_M->Timing.TaskCounters.TID[5]) > 999) {/* Sample time: [1.0s, 0.0s] */
    hopper_6dof_M->Timing.TaskCounters.TID[5] = 0;
  }
}

/* Projection for root system: '<Root>' */
void hopper_6dof_projection(void)
{
  double uDOFQuaternion_CSTATE_tmp;

  /* Projection for EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)' */
  uDOFQuaternion_CSTATE_tmp = 1.0 / sqrt(((hopper_6dof_X.uDOFQuaternion_CSTATE[9]
    * hopper_6dof_X.uDOFQuaternion_CSTATE[9] +
    hopper_6dof_X.uDOFQuaternion_CSTATE[10] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[10]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[11] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[11]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[12] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[12]);
  hopper_6dof_X.uDOFQuaternion_CSTATE[9] *= uDOFQuaternion_CSTATE_tmp;
  hopper_6dof_X.uDOFQuaternion_CSTATE[10] *= uDOFQuaternion_CSTATE_tmp;
  hopper_6dof_X.uDOFQuaternion_CSTATE[11] *= uDOFQuaternion_CSTATE_tmp;
  hopper_6dof_X.uDOFQuaternion_CSTATE[12] *= uDOFQuaternion_CSTATE_tmp;
}

/*
 * This function updates continuous states using the ODE3 fixed-step
 * solver algorithm
 */
static void rt_ertODEUpdateContinuousStates(RTWSolverInfo *si )
{
  /* Solver Matrices */
  static const double rt_ODE3_A[3] = {
    1.0/2.0, 3.0/4.0, 1.0
  };

  static const double rt_ODE3_B[3][3] = {
    { 1.0/2.0, 0.0, 0.0 },

    { 0.0, 3.0/4.0, 0.0 },

    { 2.0/9.0, 1.0/3.0, 4.0/9.0 }
  };

  double t = rtsiGetT(si);
  double tnew = rtsiGetSolverStopTime(si);
  double h = rtsiGetStepSize(si);
  double *x = rtsiGetContStates(si);
  ODE3_IntgData *id = (ODE3_IntgData *)rtsiGetSolverData(si);
  double *y = id->y;
  double *f0 = id->f[0];
  double *f1 = id->f[1];
  double *f2 = id->f[2];
  double hB[3];
  int i;
  int nXc = 35;
  rtsiSetSimTimeStep(si,MINOR_TIME_STEP);

  /* Save the state values at time t in y, we'll use x as ynew. */
  (void) memcpy(y, x,
                (unsigned int)nXc*sizeof(double));

  /* Assumes that rtsiSetT and ModelOutputs are up-to-date */
  /* f0 = f(t,y) */
  rtsiSetdX(si, f0);
  hopper_6dof_derivatives();

  /* f(:,2) = feval(odefile, t + hA(1), y + f*hB(:,1), args(:)(*)); */
  hB[0] = h * rt_ODE3_B[0][0];
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0]);
  }

  rtsiSetT(si, t + h*rt_ODE3_A[0]);
  rtsiSetdX(si, f1);
  hopper_6dof_output();
  hopper_6dof_derivatives();

  /* f(:,3) = feval(odefile, t + hA(2), y + f*hB(:,2), args(:)(*)); */
  for (i = 0; i <= 1; i++) {
    hB[i] = h * rt_ODE3_B[1][i];
  }

  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0] + f1[i]*hB[1]);
  }

  rtsiSetT(si, t + h*rt_ODE3_A[1]);
  rtsiSetdX(si, f2);
  hopper_6dof_output();
  hopper_6dof_derivatives();

  /* tnew = t + hA(3);
     ynew = y + f*hB(:,3); */
  for (i = 0; i <= 2; i++) {
    hB[i] = h * rt_ODE3_B[2][i];
  }

  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0] + f1[i]*hB[1] + f2[i]*hB[2]);
  }

  rtsiSetT(si, tnew);
  hopper_6dof_output();
  hopper_6dof_projection();
  rtsiSetSimTimeStep(si,MAJOR_TIME_STEP);
}

/* Function for MATLAB Function: '<S65>/Sensor_Frame' */
static void hopper_6dof_cross(const double a[3], const double b[3], double c[3])
{
  c[0] = a[1] * b[2] - b[1] * a[2];
  c[1] = b[0] * a[2] - a[0] * b[2];
  c[2] = a[0] * b[1] - b[0] * a[1];
}

/* Function for MATLAB Function: '<S65>/Sensor_Frame' */
static void hopper_6dof_nav_quat_from_dcm(const double A[9], double q[4])
{
  double b_x[4];
  double absxk;
  double b_x_0;
  double t;
  double z;
  int32_t b_k;
  int32_t c_k;
  int32_t idx;
  t = (A[0] + A[4]) + A[8];
  b_x[0] = t;
  b_x[1] = A[0];
  b_x[2] = A[4];
  b_x[3] = A[8];
  if (!rtIsNaN(t)) {
    idx = 1;
  } else {
    idx = 0;
    b_k = 2;
    while (b_k < 5) {
      if (!rtIsNaN(b_x[b_k - 1])) {
        idx = b_k;
        break;
      } else {
        b_k++;
      }
    }
  }

  if (idx == 0) {
    b_k = 1;
  } else {
    z = b_x[idx - 1];
    b_k = idx;
    for (c_k = idx + 1; c_k < 5; c_k++) {
      b_x_0 = b_x[c_k - 1];
      if (z < b_x_0) {
        z = b_x_0;
        b_k = c_k;
      }
    }
  }

  switch (b_k) {
   case 1:
    t = sqrt(t + 1.0) * 0.5;
    q[0] = t;
    t *= 4.0;
    q[1] = (A[7] - A[5]) / t;
    q[2] = (A[2] - A[6]) / t;
    q[3] = (A[3] - A[1]) / t;
    break;

   case 2:
    z = sqrt((2.0 * A[0] + 1.0) - t) * 0.5;
    t = 4.0 * z;
    q[0] = (A[7] - A[5]) / t;
    q[1] = z;
    q[2] = (A[1] + A[3]) / t;
    q[3] = (A[2] + A[6]) / t;
    break;

   case 3:
    z = sqrt((2.0 * A[4] + 1.0) - t) * 0.5;
    t = 4.0 * z;
    q[0] = (A[2] - A[6]) / t;
    q[1] = (A[1] + A[3]) / t;
    q[2] = z;
    q[3] = (A[5] + A[7]) / t;
    break;

   default:
    z = sqrt((2.0 * A[8] + 1.0) - t) * 0.5;
    t = 4.0 * z;
    q[0] = (A[3] - A[1]) / t;
    q[1] = (A[2] + A[6]) / t;
    q[2] = (A[5] + A[7]) / t;
    q[3] = z;
    break;
  }

  if (q[0] < 0.0) {
    q[0] = -q[0];
    q[1] = -q[1];
    q[2] = -q[2];
    q[3] = -q[3];
  }

  t = 3.312168642111238E-170;
  if (q[0] > 3.312168642111238E-170) {
    b_x_0 = 1.0;
    t = q[0];
  } else {
    z = q[0] / 3.312168642111238E-170;
    b_x_0 = z * z;
  }

  absxk = fabs(q[1]);
  if (absxk > t) {
    z = t / absxk;
    b_x_0 = b_x_0 * z * z + 1.0;
    t = absxk;
  } else {
    z = absxk / t;
    b_x_0 += z * z;
  }

  absxk = fabs(q[2]);
  if (absxk > t) {
    z = t / absxk;
    b_x_0 = b_x_0 * z * z + 1.0;
    t = absxk;
  } else {
    z = absxk / t;
    b_x_0 += z * z;
  }

  absxk = fabs(q[3]);
  if (absxk > t) {
    z = t / absxk;
    b_x_0 = b_x_0 * z * z + 1.0;
    t = absxk;
  } else {
    z = absxk / t;
    b_x_0 += z * z;
  }

  b_x_0 = t * sqrt(b_x_0);
  if (rtIsNaN(b_x_0)) {
    idx = 0;
    int32_t exitg2;
    do {
      exitg2 = 0;
      if (idx < 4) {
        if (rtIsNaN(q[idx])) {
          exitg2 = 1;
        } else {
          idx++;
        }
      } else {
        b_x_0 = (rtInf);
        exitg2 = 1;
      }
    } while (exitg2 == 0);
  }

  q[0] /= b_x_0;
  q[1] /= b_x_0;
  q[2] /= b_x_0;
  q[3] /= b_x_0;
}

/* Function for MATLAB Function: '<S65>/Sensor_Frame' */
static double hopper_6dof_norm(const double x[3])
{
  double absxk;
  double scale;
  double t;
  double y;
  scale = 3.312168642111238E-170;
  absxk = fabs(x[0]);
  if (absxk > 3.312168642111238E-170) {
    y = 1.0;
    scale = absxk;
  } else {
    t = absxk / 3.312168642111238E-170;
    y = t * t;
  }

  absxk = fabs(x[1]);
  if (absxk > scale) {
    t = scale / absxk;
    y = y * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    y += t * t;
  }

  absxk = fabs(x[2]);
  if (absxk > scale) {
    t = scale / absxk;
    y = y * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    y += t * t;
  }

  y = scale * sqrt(y);
  if (rtIsNaN(y)) {
    int32_t b_k;
    b_k = 0;
    int32_t exitg1;
    do {
      exitg1 = 0;
      if (b_k < 3) {
        if (rtIsNaN(x[b_k])) {
          exitg1 = 1;
        } else {
          b_k++;
        }
      } else {
        y = (rtInf);
        exitg1 = 1;
      }
    } while (exitg1 == 0);
  }

  return y;
}

/* Function for MATLAB Function: '<S65>/Sensor_Frame' */
static void hopper_6dof_completeFrame(const double direction[3], double A[9])
{
  double e2[3];
  double d_idx_0;
  double d_idx_1;
  double d_idx_2;
  double e2_0;
  double tmp;
  int8_t b_idx_0;
  int8_t b_idx_1;
  tmp = hopper_6dof_norm(direction);
  d_idx_0 = direction[0] / tmp;
  b_idx_0 = 1;
  d_idx_1 = direction[1] / tmp;
  b_idx_1 = 0;
  d_idx_2 = direction[2] / tmp;
  if (fabs(d_idx_0) > 0.9) {
    b_idx_0 = 0;
    b_idx_1 = 1;
  }

  e2[0] = d_idx_1 * 0.0 - (double)b_idx_1 * d_idx_2;
  e2[1] = (double)b_idx_0 * d_idx_2 - d_idx_0 * 0.0;
  e2[2] = d_idx_0 * (double)b_idx_1 - (double)b_idx_0 * d_idx_1;
  tmp = hopper_6dof_norm(e2);
  e2_0 = e2[0] / tmp;
  e2[0] = e2_0;
  A[0] = d_idx_0;
  A[3] = e2_0;
  e2_0 = e2[1] / tmp;
  e2[1] = e2_0;
  A[1] = d_idx_1;
  A[4] = e2_0;
  e2_0 = e2[2] / tmp;
  A[2] = d_idx_2;
  A[5] = e2_0;
  A[6] = d_idx_1 * e2_0 - e2[1] * d_idx_2;
  A[7] = e2[0] * d_idx_2 - d_idx_0 * e2_0;
  A[8] = d_idx_0 * e2[1] - e2[0] * d_idx_1;
}

/* Function for MATLAB Function: '<S65>/Sensor_Frame' */
static void hopper_6dof_sensor_frame(const double x[13], const double f_b[3],
  const double dcm_be[9], const double cg[3], const double noise[26], double t,
  s32nthNZxbItXzpgMJkidMD_hoppe_T *st, double meas[26], bool valid[9], double
  stamp[9], double truth[26])
{
  double navInjectedNoise[26];
  double noisy[26];
  double noisy_tmp[26];
  double sig[26];
  double tr[26];
  double navState[20];
  double C_IB[9];
  double d_n_tmp[9];
  double lidarFrames_A1[9];
  double lidarFrames_A2[9];
  double lidarFrames_A3[9];
  double lidarFrames_A4[9];
  double tmp[9];
  double b_x[4];
  double d[3];
  double d_n[3];
  double e[3];
  double f[3];
  double g[3];
  double h[3];
  double p_cg[3];
  double r_lid[3];
  double tmp_0[3];
  double tmp_1[3];
  double baroState_idx_2;
  double d_n_0;
  double d_n_1;
  double d_n_tmp_0;
  double d_n_tmp_1;
  double d_n_tmp_2;
  double d_n_tmp_idx_0;
  double d_n_tmp_idx_1;
  double d_n_tmp_idx_2;
  double dcm_be_idx_0;
  double dcm_be_idx_1;
  double dcm_be_idx_2;
  double f_b_0;
  double f_b_1;
  double f_b_2;
  double gpsFrame_r1;
  double gpsFrame_r1_0;
  double gpsFrame_r1_1;
  double gpsFrame_r2;
  double gpsFrame_r2_0;
  double gpsFrame_r2_1;
  double lidarFrames_r4_idx_1;
  double lidarFrames_r4_idx_2;
  double nav_frame_R;
  double nav_frame_R_0;
  double noisy_tmp_0;
  double tmp_2;
  double tmp_3;
  double tmp_4;
  double tmp_5;
  double tmp_6;
  double tmp_7;
  double tmp_8;
  double tmp_9;
  double tmp_a;
  double tmp_b;
  double tmp_c;
  double tmp_d;
  int32_t i;
  int32_t k;
  int32_t noisy_tmp_1;
  static const double d_lid[12] = { -0.9396926207859084, 0.3420201433256687, 0.0,
    -0.9396926207859084, -0.0, 0.3420201433256687, -0.9396926207859084,
    -0.3420201433256687, -0.0, -0.9396926207859084, 0.0, -0.3420201433256687 };

  static const double r_lid_0[12] = { 0.1, 0.25, 0.0, 0.1, -0.0, 0.25, 0.1,
    -0.25, -0.0, 0.1, 0.0, -0.25 };

  static const double r_b[3] = { 0.54921, 0.0, 0.1 };

  static const double y[3] = { 0.0, 0.0, -0.2 };

  static const double b_b[3] = { 22.6, -2.5, 42.0 };

  static const double c[3] = { 0.0, 0.0, 9.81 };

  static const double c_b[3] = { -0.9396926207859084, 0.3420201433256687, 0.0 };

  static const double d_b[3] = { -0.9396926207859084, -0.0, 0.3420201433256687 };

  static const double e_b[3] = { -0.9396926207859084, -0.3420201433256687, -0.0
  };

  static const double g_b[3] = { -0.9396926207859084, 0.0, -0.3420201433256687 };

  static const double h_0[3] = { 0.54921, 0.0, -0.1 };

  static const double period[9] = { 0.002, 0.05, 0.01, 0.01, 0.01, 0.01, 0.2,
    0.02, 0.1 };

  static const int8_t o[26] = { 1, 1, 1, 1, 1, 1, 2, 3, 4, 5, 6, 7, 7, 7, 7, 7,
    7, 8, 8, 8, 7, 7, 7, 9, 9, 9 };

  int32_t d_n_tmp_tmp;
  p_cg[0] = x[0] - (-cg[2]);
  p_cg[1] = x[1] - (-cg[1]);
  p_cg[2] = x[2] - cg[0];
  st->sens.w_prev[0] = x[6];
  st->sens.w_prev[1] = x[7];
  st->sens.w_prev[2] = x[8];
  st->sens.t_prev = t;
  memset(&tr[0], 0, 26U * sizeof(double));
  tr[0] = f_b[0];
  tr[3] = x[6];
  tr[1] = f_b[1];
  tr[4] = x[7];
  tr[2] = f_b[2];
  tr[5] = x[8];
  tr[6] = -x[2];
  for (k = 0; k < 4; k++) {
    baroState_idx_2 = 0.0;
    for (i = 0; i < 3; i++) {
      d_n_tmp[3 * i] = dcm_be[i];
      d_n_tmp[3 * i + 1] = dcm_be[i + 3];
      d_n_tmp_tmp = 3 * i + 2;
      d_n_tmp[d_n_tmp_tmp] = dcm_be[i + 6];
      baroState_idx_2 += d_lid[3 * k + i] * d_n_tmp[d_n_tmp_tmp];
    }

    if (baroState_idx_2 > 0.001) {
      r_lid[0] = r_lid_0[3 * k] - cg[0];
      r_lid[1] = r_lid_0[3 * k + 1] - cg[1];
      r_lid[2] = r_lid_0[3 * k + 2] - cg[2];
      d_n_tmp_idx_2 = 0.0;
      for (i = 0; i < 3; i++) {
        d_n_tmp_idx_2 += d_n_tmp[3 * i + 2] * r_lid[i];
      }

      tr[k + 7] = fmax(0.0, -(p_cg[2] + d_n_tmp_idx_2)) / baroState_idx_2;
    } else {
      tr[k + 7] = 41.0;
    }
  }

  for (i = 0; i < 3; i++) {
    d_n_tmp[3 * i] = dcm_be[i];
    d_n_tmp[3 * i + 1] = dcm_be[i + 3];
    d_n_tmp[3 * i + 2] = dcm_be[i + 6];
    d_n[i] = r_b[i] - cg[i];
  }

  hopper_6dof_cross(&x[6], d_n, r_lid);
  d_n_tmp_idx_0 = 0.0;
  d_n_tmp_idx_1 = 0.0;
  d_n_tmp_idx_2 = 0.0;
  dcm_be_idx_0 = 0.0;
  dcm_be_idx_1 = 0.0;
  dcm_be_idx_2 = 0.0;
  baroState_idx_2 = d_n[1];
  d_n_0 = d_n[0];
  d_n_1 = d_n[2];
  noisy_tmp_0 = r_lid[1];
  tmp_6 = r_lid[0];
  tmp_7 = r_lid[2];
  for (i = 0; i < 3; i++) {
    d_n_tmp_0 = d_n_tmp[i + 3];
    d_n_tmp_1 = d_n_tmp[i];
    d_n_tmp_2 = d_n_tmp[i + 6];
    tr[i + 11] = ((d_n_tmp_0 * baroState_idx_2 + d_n_tmp_1 * d_n_0) + d_n_tmp_2 *
                  d_n_1) + p_cg[i];
    tr[i + 20] = ((d_n_tmp_0 * noisy_tmp_0 + d_n_tmp_1 * tmp_6) + d_n_tmp_2 *
                  tmp_7) + x[i + 3];
    tmp_8 = y[i];
    d_n_tmp_idx_0 += d_n_tmp[3 * i] * tmp_8;
    k = 3 * i + 1;
    d_n_tmp_idx_1 += d_n_tmp[k] * tmp_8;
    d_n_tmp_tmp = 3 * i + 2;
    d_n_tmp_idx_2 += d_n_tmp[d_n_tmp_tmp] * tmp_8;
    tmp_8 = b_b[i];
    dcm_be_idx_0 += dcm_be[3 * i] * tmp_8;
    dcm_be_idx_1 += dcm_be[k] * tmp_8;
    dcm_be_idx_2 += dcm_be[d_n_tmp_tmp] * tmp_8;
  }

  tr[14] = 3.0;
  tr[15] = 12.0;
  tr[16] = 0.0;
  tr[23] = d_n_tmp_idx_0;
  tr[24] = d_n_tmp_idx_1;
  tr[25] = d_n_tmp_idx_2;
  tr[17] = dcm_be_idx_0;
  tr[18] = dcm_be_idx_1;
  tr[19] = dcm_be_idx_2;
  memset(&navState[0], 0, 20U * sizeof(double));
  navState[0] = p_cg[0];
  navState[3] = x[3];
  navState[1] = p_cg[1];
  navState[4] = x[4];
  navState[2] = p_cg[2];
  navState[5] = x[5];
  noisy_tmp_0 = 0.0;
  tmp_6 = 0.0;
  tmp_7 = 0.0;
  for (i = 0; i < 3; i++) {
    tmp_8 = x[i + 6];
    noisy_tmp_0 += hopper_6dof_DW.nav_frame_R[3 * i] * tmp_8;
    tmp_6 += hopper_6dof_DW.nav_frame_R[3 * i + 1] * tmp_8;
    tmp_7 += hopper_6dof_DW.nav_frame_R[3 * i + 2] * tmp_8;
  }

  r_lid[2] = tmp_7;
  r_lid[1] = tmp_6;
  r_lid[0] = noisy_tmp_0;
  for (i = 0; i < 3; i++) {
    navState[i + 6] = r_lid[i];
    noisy_tmp_0 = 0.0;
    tmp_6 = 0.0;
    tmp_7 = 0.0;
    for (k = 0; k < 3; k++) {
      tmp_8 = dcm_be[3 * i + k];
      noisy_tmp_0 += hopper_6dof_DW.nav_frame_R[3 * k] * tmp_8;
      tmp_6 += hopper_6dof_DW.nav_frame_R[3 * k + 1] * tmp_8;
      tmp_7 += hopper_6dof_DW.nav_frame_R[3 * k + 2] * tmp_8;
    }

    tmp[3 * i + 2] = tmp_7;
    tmp[3 * i + 1] = tmp_6;
    tmp[3 * i] = noisy_tmp_0;
  }

  hopper_6dof_nav_quat_from_dcm(tmp, b_x);
  navState[9] = b_x[0];
  navState[10] = b_x[1];
  navState[11] = b_x[2];
  navState[12] = b_x[3];
  baroState_idx_2 = x[2];
  f_b_0 = f_b[1];
  f_b_1 = f_b[0];
  f_b_2 = f_b[2];
  d[0] = 0.1 - cg[0];
  d_n_tmp_idx_0 = 0.0;
  d[1] = 0.25 - cg[1];
  d_n_tmp_idx_1 = 0.0;
  d[2] = 0.0 - cg[2];
  dcm_be_idx_0 = 0.0;
  e[0] = 0.1 - cg[0];
  dcm_be_idx_1 = 0.0;
  e[1] = -0.0 - cg[1];
  dcm_be_idx_2 = 0.0;
  e[2] = 0.25 - cg[2];
  d_n_0 = 0.0;
  f[0] = 0.1 - cg[0];
  d_n_1 = 0.0;
  f[1] = -0.25 - cg[1];
  d_n_tmp_0 = 0.0;
  f[2] = -0.0 - cg[2];
  d_n_tmp_1 = 0.0;
  g[0] = 0.1 - cg[0];
  d_n_tmp_2 = 0.0;
  g[1] = 0.0 - cg[1];
  lidarFrames_r4_idx_1 = 0.0;
  g[2] = -0.25 - cg[2];
  lidarFrames_r4_idx_2 = 0.0;
  noisy_tmp_0 = 0.0;
  tmp_6 = 0.0;
  tmp_7 = 0.0;
  tmp_8 = 0.0;
  tmp_3 = 0.0;
  tmp_4 = 0.0;
  tmp_5 = 0.0;
  tmp_9 = 0.0;
  tmp_a = 0.0;
  tmp_b = 0.0;
  tmp_c = 0.0;
  tmp_d = 0.0;
  gpsFrame_r1 = 0.0;
  gpsFrame_r1_0 = 0.0;
  gpsFrame_r1_1 = 0.0;
  gpsFrame_r2 = 0.0;
  gpsFrame_r2_0 = 0.0;
  gpsFrame_r2_1 = 0.0;
  for (i = 0; i < 3; i++) {
    p_cg[i] = ((d_n_tmp[i + 3] * f_b_0 + d_n_tmp[i] * f_b_1) + d_n_tmp[i + 6] *
               f_b_2) + c[i];
    tmp_2 = c_b[i];
    d_n_tmp_idx_2 = hopper_6dof_DW.nav_frame_R[3 * i];
    noisy_tmp_0 += d_n_tmp_idx_2 * tmp_2;
    nav_frame_R = hopper_6dof_DW.nav_frame_R[3 * i + 1];
    tmp_6 += nav_frame_R * tmp_2;
    nav_frame_R_0 = hopper_6dof_DW.nav_frame_R[3 * i + 2];
    tmp_7 += nav_frame_R_0 * tmp_2;
    tmp_2 = d_b[i];
    tmp_8 += d_n_tmp_idx_2 * tmp_2;
    tmp_3 += nav_frame_R * tmp_2;
    tmp_4 += nav_frame_R_0 * tmp_2;
    tmp_2 = e_b[i];
    tmp_5 += d_n_tmp_idx_2 * tmp_2;
    tmp_9 += nav_frame_R * tmp_2;
    tmp_a += nav_frame_R_0 * tmp_2;
    tmp_2 = g_b[i];
    tmp_b += d_n_tmp_idx_2 * tmp_2;
    tmp_c += nav_frame_R * tmp_2;
    tmp_d += nav_frame_R_0 * tmp_2;
    tmp_2 = d[i];
    d_n_tmp_idx_0 += d_n_tmp_idx_2 * tmp_2;
    d_n_tmp_idx_1 += nav_frame_R * tmp_2;
    dcm_be_idx_0 += nav_frame_R_0 * tmp_2;
    tmp_2 = e[i];
    dcm_be_idx_1 += d_n_tmp_idx_2 * tmp_2;
    dcm_be_idx_2 += nav_frame_R * tmp_2;
    d_n_0 += nav_frame_R_0 * tmp_2;
    tmp_2 = f[i];
    d_n_1 += d_n_tmp_idx_2 * tmp_2;
    d_n_tmp_0 += nav_frame_R * tmp_2;
    d_n_tmp_1 += nav_frame_R_0 * tmp_2;
    tmp_2 = g[i];
    d_n_tmp_2 += d_n_tmp_idx_2 * tmp_2;
    lidarFrames_r4_idx_1 += nav_frame_R * tmp_2;
    lidarFrames_r4_idx_2 += nav_frame_R_0 * tmp_2;
    tmp_2 = d_n[i];
    gpsFrame_r1 += d_n_tmp_idx_2 * tmp_2;
    gpsFrame_r1_0 += nav_frame_R * tmp_2;
    gpsFrame_r1_1 += nav_frame_R_0 * tmp_2;
    h[i] = h_0[i] - cg[i];
    tmp_2 = h[i];
    gpsFrame_r2 += d_n_tmp_idx_2 * tmp_2;
    gpsFrame_r2_0 += nav_frame_R * tmp_2;
    gpsFrame_r2_1 += nav_frame_R_0 * tmp_2;
  }

  d[2] = gpsFrame_r1_1;
  d[1] = gpsFrame_r1_0;
  d[0] = gpsFrame_r1;
  tmp_1[2] = tmp_d;
  tmp_1[1] = tmp_c;
  tmp_1[0] = tmp_b;
  tmp_0[2] = tmp_a;
  tmp_0[1] = tmp_9;
  tmp_0[0] = tmp_5;
  d_n[2] = tmp_4;
  d_n[1] = tmp_3;
  d_n[0] = tmp_8;
  r_lid[2] = tmp_7;
  r_lid[1] = tmp_6;
  r_lid[0] = noisy_tmp_0;
  hopper_6dof_completeFrame(r_lid, lidarFrames_A1);
  hopper_6dof_completeFrame(d_n, lidarFrames_A2);
  hopper_6dof_completeFrame(tmp_0, lidarFrames_A3);
  hopper_6dof_completeFrame(tmp_1, lidarFrames_A4);
  memset(&sig[0], 0, 26U * sizeof(double));
  sig[0] = 0.00759;
  sig[3] = 0.00137;
  sig[1] = 0.00843;
  sig[4] = 0.00126;
  sig[2] = 0.0119;
  sig[5] = 0.000918;
  sig[6] = 0.1;
  sig[7] = 0.02;
  sig[8] = 0.02;
  sig[9] = 0.02;
  sig[10] = 0.02;
  sig[11] = 1.5;
  sig[17] = 0.5;
  sig[20] = 0.029;
  sig[23] = 0.007;
  sig[12] = 1.61;
  sig[18] = 0.5;
  sig[21] = 0.032;
  sig[24] = 0.007;
  sig[13] = 4.42;
  sig[19] = 0.5;
  sig[22] = 0.023;
  sig[25] = 0.012;
  for (i = 0; i < 26; i++) {
    noisy_tmp_0 = sig[i] * noise[i];
    noisy_tmp[i] = noisy_tmp_0;
    noisy[i] = tr[i] + noisy_tmp_0;
    navInjectedNoise[i] = noisy_tmp_0;
  }

  noisy[0] = fmin(fmax(noisy[0], -156.9064), 156.9064);
  noisy[3] = fmin(fmax(noisy[3], -34.90658503988659), 34.90658503988659);
  noisy[1] = fmin(fmax(noisy[1], -156.9064), 156.9064);
  noisy[4] = fmin(fmax(noisy[4], -34.90658503988659), 34.90658503988659);
  noisy[2] = fmin(fmax(noisy[2], -156.9064), 156.9064);
  noisy[5] = fmin(fmax(noisy[5], -34.90658503988659), 34.90658503988659);
  noisy[7] = fmax(noisy[7], 0.0);
  noisy[8] = fmax(noisy[8], 0.0);
  noisy[9] = fmax(noisy[9], 0.0);
  noisy[10] = fmax(noisy[10], 0.0);
  tmp_6 = 0.0;
  tmp_7 = 0.0;
  tmp_8 = 0.0;
  f_b_0 = 0.0;
  f_b_1 = 0.0;
  f_b_2 = 0.0;
  tmp_3 = 0.0;
  tmp_4 = 0.0;
  tmp_5 = 0.0;
  for (i = 0; i < 3; i++) {
    noisy_tmp_0 = noisy_tmp[i];
    d_n_tmp_idx_2 = hopper_6dof_DW.nav_frame_R[3 * i];
    tmp_6 += d_n_tmp_idx_2 * noisy_tmp_0;
    nav_frame_R = hopper_6dof_DW.nav_frame_R[3 * i + 1];
    tmp_7 += nav_frame_R * noisy_tmp_0;
    nav_frame_R_0 = hopper_6dof_DW.nav_frame_R[3 * i + 2];
    tmp_8 += nav_frame_R_0 * noisy_tmp_0;
    noisy_tmp_0 = navInjectedNoise[i + 3];
    f_b_0 += d_n_tmp_idx_2 * noisy_tmp_0;
    f_b_1 += nav_frame_R * noisy_tmp_0;
    f_b_2 += nav_frame_R_0 * noisy_tmp_0;
    noisy_tmp_0 = navInjectedNoise[i + 17];
    tmp_3 += d_n_tmp_idx_2 * noisy_tmp_0;
    tmp_4 += nav_frame_R * noisy_tmp_0;
    tmp_5 += nav_frame_R_0 * noisy_tmp_0;
  }

  navInjectedNoise[0] = tmp_6;
  navInjectedNoise[1] = tmp_7;
  navInjectedNoise[2] = tmp_8;
  navInjectedNoise[3] = f_b_0;
  navInjectedNoise[4] = f_b_1;
  navInjectedNoise[5] = f_b_2;
  navInjectedNoise[17] = tmp_3;
  navInjectedNoise[18] = tmp_4;
  navInjectedNoise[19] = tmp_5;
  for (k = 0; k < 9; k++) {
    noisy_tmp_0 = st->sens.stamp[k];
    if ((t - noisy_tmp_0 >= period[k] - 1.0E-9) || (noisy_tmp_0 < 0.0)) {
      switch (k + 1) {
       case 1:
        noisy_tmp_0 = navState[12] * navState[12];
        tmp_6 = navState[11] * navState[11];
        tmp[0] = 1.0 - (tmp_6 + noisy_tmp_0) * 2.0;
        tmp_7 = navState[10] * navState[11];
        tmp_8 = navState[9] * navState[12];
        tmp[3] = (tmp_7 + tmp_8) * 2.0;
        tmp_3 = navState[10] * navState[12];
        tmp_4 = navState[9] * navState[11];
        tmp[6] = (tmp_3 - tmp_4) * 2.0;
        tmp[1] = (tmp_7 - tmp_8) * 2.0;
        tmp_7 = navState[10] * navState[10];
        tmp[4] = 1.0 - (tmp_7 + noisy_tmp_0) * 2.0;
        noisy_tmp_0 = navState[11] * navState[12];
        tmp_8 = navState[9] * navState[10];
        tmp[7] = (noisy_tmp_0 + tmp_8) * 2.0;
        tmp[2] = (tmp_3 + tmp_4) * 2.0;
        tmp[5] = (noisy_tmp_0 - tmp_8) * 2.0;
        tmp[8] = 1.0 - (tmp_7 + tmp_6) * 2.0;
        for (i = 0; i < 3; i++) {
          C_IB[3 * i] = hopper_6dof_DW.nav_frame_R[i];
          C_IB[3 * i + 1] = hopper_6dof_DW.nav_frame_R[i + 3];
          C_IB[3 * i + 2] = hopper_6dof_DW.nav_frame_R[i + 6];
          r_lid[i] = p_cg[i] - c[i];
        }

        tmp_6 = r_lid[1];
        tmp_7 = r_lid[0];
        nav_frame_R_0 = r_lid[2];
        h[0] = navInjectedNoise[(int32_t)hopper_6dof_DW.L.GYRO[0] - 1] +
          navState[6];
        f_b_0 = 0.0;
        h[1] = navInjectedNoise[(int32_t)hopper_6dof_DW.L.GYRO[1] - 1] +
          navState[7];
        f_b_1 = 0.0;
        h[2] = navInjectedNoise[(int32_t)hopper_6dof_DW.L.GYRO[2] - 1] +
          navState[8];
        f_b_2 = 0.0;
        tmp_8 = 0.0;
        d_n_tmp_idx_2 = 0.0;
        nav_frame_R = 0.0;
        for (i = 0; i < 3; i++) {
          r_lid[i] = ((tmp[i + 3] * tmp_6 + tmp[i] * tmp_7) + tmp[i + 6] *
                      nav_frame_R_0) + navInjectedNoise[(int32_t)
            hopper_6dof_DW.L.ACCEL[i] - 1];
          noisy_tmp_0 = r_lid[i];
          tmp_3 = C_IB[3 * i];
          tmp_8 += tmp_3 * noisy_tmp_0;
          tmp_4 = C_IB[3 * i + 1];
          d_n_tmp_idx_2 += tmp_4 * noisy_tmp_0;
          tmp_5 = C_IB[3 * i + 2];
          nav_frame_R += tmp_5 * noisy_tmp_0;
          noisy_tmp_0 = h[i];
          f_b_0 += tmp_3 * noisy_tmp_0;
          f_b_1 += tmp_4 * noisy_tmp_0;
          f_b_2 += tmp_5 * noisy_tmp_0;
        }

        noisy[0] = fmin(fmax(tmp_8, -156.9064), 156.9064);
        noisy[1] = fmin(fmax(d_n_tmp_idx_2, -156.9064), 156.9064);
        noisy[2] = fmin(fmax(nav_frame_R, -156.9064), 156.9064);
        noisy[3] = fmin(fmax(f_b_0, -34.90658503988659), 34.90658503988659);
        noisy[4] = fmin(fmax(f_b_1, -34.90658503988659), 34.90658503988659);
        noisy[5] = fmin(fmax(f_b_2, -34.90658503988659), 34.90658503988659);
        break;

       case 2:
        noisy[6] = 0.1 * noise[6] - baroState_idx_2;
        break;

       case 3:
        tmp_8 = (navState[10] * navState[12] - navState[9] * navState[11]) * 2.0;
        d_n_tmp_idx_2 = (navState[11] * navState[12] + navState[9] * navState[10])
          * 2.0;
        nav_frame_R = 1.0 - (navState[10] * navState[10] + navState[11] *
                             navState[11]) * 2.0;
        b_x[0] = -(((tmp_8 * d_n_tmp_idx_0 + d_n_tmp_idx_2 * d_n_tmp_idx_1) +
                    nav_frame_R * dcm_be_idx_0) + navState[2]) / ((tmp_8 *
          lidarFrames_A1[0] + d_n_tmp_idx_2 * lidarFrames_A1[1]) + nav_frame_R *
          lidarFrames_A1[2]);
        b_x[1] = -(((tmp_8 * dcm_be_idx_1 + d_n_tmp_idx_2 * dcm_be_idx_2) +
                    nav_frame_R * d_n_0) + navState[2]) / ((tmp_8 *
          lidarFrames_A2[0] + d_n_tmp_idx_2 * lidarFrames_A2[1]) + nav_frame_R *
          lidarFrames_A2[2]);
        b_x[2] = -(((tmp_8 * d_n_1 + d_n_tmp_idx_2 * d_n_tmp_0) + nav_frame_R *
                    d_n_tmp_1) + navState[2]) / ((tmp_8 * lidarFrames_A3[0] +
          d_n_tmp_idx_2 * lidarFrames_A3[1]) + nav_frame_R * lidarFrames_A3[2]);
        b_x[3] = -(((tmp_8 * d_n_tmp_2 + d_n_tmp_idx_2 * lidarFrames_r4_idx_1) +
                    nav_frame_R * lidarFrames_r4_idx_2) + navState[2]) / ((tmp_8
          * lidarFrames_A4[0] + d_n_tmp_idx_2 * lidarFrames_A4[1]) + nav_frame_R
          * lidarFrames_A4[2]);
        for (d_n_tmp_tmp = 0; d_n_tmp_tmp < 4; d_n_tmp_tmp++) {
          noisy_tmp_1 = (int32_t)hopper_6dof_DW.L_g.LIDAR[d_n_tmp_tmp] - 1;
          noisy[d_n_tmp_tmp + 7] = fmax(sig[noisy_tmp_1] * noise[noisy_tmp_1] +
            b_x[d_n_tmp_tmp], 0.0);
          d_n_tmp_idx_2 = 0.0;
          for (i = 0; i < 3; i++) {
            d_n_tmp_idx_2 += d_n_tmp[3 * i + 2] * d_lid[3 * d_n_tmp_tmp + i];
          }

          if (d_n_tmp_idx_2 <= 0.001) {
            noisy[d_n_tmp_tmp + 7] = fmax(sig[d_n_tmp_tmp + 7] *
              noise[d_n_tmp_tmp + 7] + tr[d_n_tmp_tmp + 7], 0.0);
          }
        }
        break;

       case 7:
        noisy_tmp_0 = navState[12] * navState[12];
        tmp_6 = navState[11] * navState[11];
        C_IB[0] = 1.0 - (tmp_6 + noisy_tmp_0) * 2.0;
        tmp_7 = navState[10] * navState[11];
        tmp_8 = navState[9] * navState[12];
        C_IB[1] = (tmp_7 + tmp_8) * 2.0;
        d_n_tmp_idx_2 = navState[10] * navState[12];
        nav_frame_R = navState[9] * navState[11];
        C_IB[2] = (d_n_tmp_idx_2 - nav_frame_R) * 2.0;
        C_IB[3] = (tmp_7 - tmp_8) * 2.0;
        tmp_7 = navState[10] * navState[10];
        C_IB[4] = 1.0 - (tmp_7 + noisy_tmp_0) * 2.0;
        noisy_tmp_0 = navState[11] * navState[12];
        tmp_8 = navState[9] * navState[10];
        C_IB[5] = (noisy_tmp_0 + tmp_8) * 2.0;
        C_IB[6] = (d_n_tmp_idx_2 + nav_frame_R) * 2.0;
        C_IB[7] = (noisy_tmp_0 - tmp_8) * 2.0;
        C_IB[8] = 1.0 - (tmp_7 + tmp_6) * 2.0;
        hopper_6dof_cross(&navState[6], d, r_lid);
        noisy_tmp_0 = r_lid[0];
        tmp_6 = r_lid[1];
        tmp_7 = r_lid[2];
        for (i = 0; i < 3; i++) {
          tmp_8 = C_IB[i];
          d_n_tmp_idx_2 = C_IB[i + 3];
          nav_frame_R = C_IB[i + 6];
          noisy[i + 11] = (((tmp_8 * gpsFrame_r1 + d_n_tmp_idx_2 * gpsFrame_r1_0)
                            + nav_frame_R * gpsFrame_r1_1) + navState[i]) +
            noisy_tmp[(int32_t)hopper_6dof_DW.L_p.GPS_POS[i] - 1];
          noisy[i + 20] = (((tmp_8 * noisy_tmp_0 + d_n_tmp_idx_2 * tmp_6) +
                            nav_frame_R * tmp_7) + navState[i + 3]) + noisy_tmp
            [(int32_t)hopper_6dof_DW.L_p.GPS_VEL[i] - 1];
        }
        break;

       case 8:
        noisy_tmp_0 = navState[12] * navState[12];
        tmp_6 = navState[11] * navState[11];
        tmp[0] = 1.0 - (tmp_6 + noisy_tmp_0) * 2.0;
        tmp_7 = navState[10] * navState[11];
        tmp_8 = navState[9] * navState[12];
        tmp[3] = (tmp_7 + tmp_8) * 2.0;
        tmp_3 = navState[10] * navState[12];
        tmp_4 = navState[9] * navState[11];
        tmp[6] = (tmp_3 - tmp_4) * 2.0;
        tmp[1] = (tmp_7 - tmp_8) * 2.0;
        tmp_7 = navState[10] * navState[10];
        tmp[4] = 1.0 - (tmp_7 + noisy_tmp_0) * 2.0;
        noisy_tmp_0 = navState[11] * navState[12];
        tmp_8 = navState[9] * navState[10];
        tmp[7] = (noisy_tmp_0 + tmp_8) * 2.0;
        tmp[2] = (tmp_3 + tmp_4) * 2.0;
        tmp[5] = (noisy_tmp_0 - tmp_8) * 2.0;
        tmp[8] = 1.0 - (tmp_7 + tmp_6) * 2.0;
        for (i = 0; i < 3; i++) {
          r_lid[i] = ((tmp[i + 3] * -25.0 + tmp[i] * 226.0) + tmp[i + 6] * 420.0)
            + navInjectedNoise[(int32_t)hopper_6dof_DW.L_d.MAG[i] - 1] * 10.0;
        }

        noisy_tmp_0 = r_lid[1];
        tmp_6 = r_lid[0];
        tmp_7 = r_lid[2];
        for (i = 0; i < 3; i++) {
          noisy[i + 17] = ((hopper_6dof_DW.nav_frame_R[3 * i + 1] * noisy_tmp_0
                            + hopper_6dof_DW.nav_frame_R[3 * i] * tmp_6) +
                           hopper_6dof_DW.nav_frame_R[3 * i + 2] * tmp_7) * 0.1;
        }
        break;

       case 9:
        noisy_tmp_0 = navState[12] * navState[12];
        tmp_6 = navState[11] * navState[11];
        tmp[0] = 1.0 - (tmp_6 + noisy_tmp_0) * 2.0;
        tmp_7 = navState[10] * navState[11];
        tmp_8 = navState[9] * navState[12];
        tmp[1] = (tmp_7 + tmp_8) * 2.0;
        tmp_3 = navState[10] * navState[12];
        tmp_4 = navState[9] * navState[11];
        tmp[2] = (tmp_3 - tmp_4) * 2.0;
        tmp[3] = (tmp_7 - tmp_8) * 2.0;
        tmp_7 = navState[10] * navState[10];
        tmp[4] = 1.0 - (tmp_7 + noisy_tmp_0) * 2.0;
        noisy_tmp_0 = navState[11] * navState[12];
        tmp_8 = navState[9] * navState[10];
        tmp[5] = (noisy_tmp_0 + tmp_8) * 2.0;
        tmp[6] = (tmp_3 + tmp_4) * 2.0;
        tmp[7] = (noisy_tmp_0 - tmp_8) * 2.0;
        tmp[8] = 1.0 - (tmp_7 + tmp_6) * 2.0;
        noisy_tmp_0 = gpsFrame_r2 - gpsFrame_r1;
        tmp_6 = gpsFrame_r2_0 - gpsFrame_r1_0;
        tmp_7 = gpsFrame_r2_1 - gpsFrame_r1_1;
        for (i = 0; i < 3; i++) {
          noisy_tmp_1 = (int32_t)hopper_6dof_DW.L_gq.DGPS[i] - 1;
          noisy[i + 23] = ((tmp[i + 3] * tmp_6 + tmp[i] * noisy_tmp_0) + tmp[i +
                           6] * tmp_7) + sig[noisy_tmp_1] * noise[noisy_tmp_1];
        }
        break;
      }

      for (i = 0; i < 26; i++) {
        if (k + 1 == o[i]) {
          st->sens.meas[i] = noisy[i];
          st->sens.truth[i] = tr[i];
        }
      }

      st->sens.stamp[k] = t;
    }
  }

  memcpy(&meas[0], &st->sens.meas[0], 26U * sizeof(double));
  memcpy(&truth[0], &st->sens.truth[0], 26U * sizeof(double));
  meas[16] = t - st->sens.stamp[6];
  truth[16] = meas[16];
  for (i = 0; i < 9; i++) {
    stamp[i] = st->sens.stamp[i];
    valid[i] = true;
  }

  valid[2] = ((meas[7] >= 0.05) && (meas[7] <= 40.0));
  valid[3] = ((meas[8] >= 0.05) && (meas[8] <= 40.0));
  valid[4] = ((meas[9] >= 0.05) && (meas[9] <= 40.0));
  valid[5] = ((meas[10] >= 0.05) && (meas[10] <= 40.0));
}

double rt_roundd_snf(double u)
{
  double y;
  if (fabs(u) < 4.503599627370496E+15) {
    if (u >= 0.5) {
      y = floor(u + 0.5);
    } else if (u > -0.5) {
      y = u * 0.0;
    } else {
      y = ceil(u - 0.5);
    }
  } else {
    y = u;
  }

  return y;
}

static void hopper_6dof_mt19937ar_reset(coder_internal_mt19937ar_hopp_T *obj,
  uint32_t varargin_1)
{
  int32_t b_statei;
  uint32_t r;

  /* Start for MATLABSystem: '<S2>/Bernoulli Binary Generator' */
  if (varargin_1 == 0U) {
    obj->Seed = 5489U;
  } else {
    obj->Seed = varargin_1;
  }

  r = obj->Seed;
  obj->State[0] = obj->Seed;
  for (b_statei = 0; b_statei < 623; b_statei++) {
    /* Start for MATLABSystem: '<S2>/Bernoulli Binary Generator' */
    r = ((r >> 30U ^ r) * 1812433253U + (uint32_t)b_statei) + 1U;
    obj->State[b_statei + 1] = r;
  }

  /* Start for MATLABSystem: '<S2>/Bernoulli Binary Generator' */
  obj->State[624] = 624U;
}

static double hopper_6dof_RandStream_rand(coder_internal_RandStream_hop_T *s)
{
  coder_internal_mt19937ar_hopp_T *obj;
  int32_t b_kk;
  int32_t exitg1;
  int32_t i;
  uint32_t mt[625];
  uint32_t u_0[2];
  uint32_t statei;
  uint32_t y;
  bool b_isvalid;
  obj = s->Generator;

  /* ========================= COPYRIGHT NOTICE ============================ */
  /*  This is a uniform (0,1) pseudorandom number generator based on: */
  /*  */
  /*  A C-program for MT19937, with initialization improved 2002/1/26. */
  /*  Coded by Takuji Nishimura and Makoto Matsumoto. */
  /*  */
  /*  Copyright (C) 1997 - 2002, Makoto Matsumoto and Takuji Nishimura, */
  /*  All rights reserved. */
  /*  */
  /*  Redistribution and use in source and binary forms, with or without */
  /*  modification, are permitted provided that the following conditions */
  /*  are met: */
  /*  */
  /*    1. Redistributions of source code must retain the above copyright */
  /*       notice, this list of conditions and the following disclaimer. */
  /*  */
  /*    2. Redistributions in binary form must reproduce the above copyright */
  /*       notice, this list of conditions and the following disclaimer */
  /*       in the documentation and/or other materials provided with the */
  /*       distribution. */
  /*  */
  /*    3. The names of its contributors may not be used to endorse or */
  /*       promote products derived from this software without specific */
  /*       prior written permission. */
  /*  */
  /*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS */
  /*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT */
  /*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR */
  /*  A PARTICULAR PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT */
  /*  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, */
  /*  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT */
  /*  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, */
  /*  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY */
  /*  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT */
  /*  (INCLUDING  NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE */
  /*  OF THIS  SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE. */
  /*  */
  /* =============================   END   ================================= */
  do {
    exitg1 = 0;
    for (i = 0; i < 2; i++) {
      statei = obj->State[624] + 1U;
      if (statei >= 625U) {
        for (b_kk = 0; b_kk < 227; b_kk++) {
          y = (obj->State[b_kk + 1] & 2147483647U) | (obj->State[b_kk] &
            2147483648U);
          if ((y & 1U) == 0U) {
            statei = y >> 1U;
          } else {
            statei = y >> 1U ^ 2567483615U;
          }

          obj->State[b_kk] = obj->State[b_kk + 397] ^ statei;
        }

        for (b_kk = 0; b_kk < 396; b_kk++) {
          y = (obj->State[b_kk + 227] & 2147483648U) | (obj->State[b_kk + 228] &
            2147483647U);
          if ((y & 1U) == 0U) {
            statei = y >> 1U;
          } else {
            statei = y >> 1U ^ 2567483615U;
          }

          obj->State[b_kk + 227] = obj->State[b_kk] ^ statei;
        }

        y = (obj->State[623] & 2147483648U) | (obj->State[0] & 2147483647U);
        if ((y & 1U) == 0U) {
          statei = y >> 1U;
        } else {
          statei = y >> 1U ^ 2567483615U;
        }

        obj->State[623] = obj->State[396] ^ statei;
        statei = 1U;
      }

      y = obj->State[(int32_t)statei - 1];
      obj->State[624] = statei;
      y ^= y >> 11U;
      y ^= y << 7U & 2636928640U;
      y ^= y << 15U & 4022730752U;
      u_0[i] = y >> 18U ^ y;
    }

    u_0[0] >>= 5U;
    u_0[1] >>= 6U;
    if ((u_0[0] == 0U) && (u_0[1] == 0U)) {
      for (i = 0; i < 625; i++) {
        mt[i] = obj->State[i];
      }

      if ((mt[624] >= 1U) && (mt[624] < 625U)) {
        b_isvalid = true;
      } else {
        b_isvalid = false;
      }

      if (b_isvalid) {
        b_isvalid = false;
        i = 0;
        while (i + 1 < 625) {
          if (mt[i] == 0U) {
            i++;
          } else {
            b_isvalid = true;
            break;
          }
        }
      }

      if (!b_isvalid) {
        hopper_6dof_mt19937ar_reset(obj, 5489U);
      }
    } else {
      exitg1 = 1;
    }
  } while (exitg1 == 0);

  /* Start for MATLABSystem: '<S2>/Bernoulli Binary Generator' */
  return ((double)u_0[0] * 6.7108864E+7 + (double)u_0[1]) *
    1.1102230246251565E-16;
}

static void hopper_6d_genrand_uint32_vector(uint32_t mt[625], uint32_t u[2])
{
  int32_t b_j;
  int32_t b_kk;

  /* Start for MATLABSystem: '<S2>/Random Source' */
  for (b_j = 0; b_j < 2; b_j++) {
    uint32_t mti;
    uint32_t y;
    mti = mt[624] + 1U;
    if (mt[624] + 1U >= 625U) {
      for (b_kk = 0; b_kk < 227; b_kk++) {
        y = (mt[b_kk + 1] & 2147483647U) | (mt[b_kk] & 2147483648U);
        if ((y & 1U) == 0U) {
          mti = y >> 1U;
        } else {
          mti = y >> 1U ^ 2567483615U;
        }

        mt[b_kk] = mt[b_kk + 397] ^ mti;
      }

      for (b_kk = 0; b_kk < 396; b_kk++) {
        y = (mt[b_kk + 227] & 2147483648U) | (mt[b_kk + 228] & 2147483647U);
        if ((y & 1U) == 0U) {
          mti = y >> 1U;
        } else {
          mti = y >> 1U ^ 2567483615U;
        }

        mt[b_kk + 227] = mt[b_kk] ^ mti;
      }

      y = (mt[623] & 2147483648U) | (mt[0] & 2147483647U);
      if ((y & 1U) == 0U) {
        mti = y >> 1U;
      } else {
        mti = y >> 1U ^ 2567483615U;
      }

      mt[623] = mt[396] ^ mti;
      mti = 1U;
    }

    y = mt[(int32_t)mti - 1];
    mt[624] = mti;
    y ^= y >> 11U;
    y ^= y << 7U & 2636928640U;
    y ^= y << 15U & 4022730752U;
    u[b_j] = y >> 18U ^ y;
  }

  /* End of Start for MATLABSystem: '<S2>/Random Source' */
}

static double hopper_6dof_genrandu(uint32_t mt[625])
{
  double r;
  int32_t exitg1;
  int32_t k;
  uint32_t b_u[2];
  uint32_t u_idx_0;
  uint32_t u_idx_1;
  bool b_isvalid;

  /* ========================= COPYRIGHT NOTICE ============================ */
  /*  This is a uniform (0,1) pseudorandom number generator based on: */
  /*  */
  /*  A C-program for MT19937, with initialization improved 2002/1/26. */
  /*  Coded by Takuji Nishimura and Makoto Matsumoto. */
  /*  */
  /*  Copyright (C) 1997 - 2002, Makoto Matsumoto and Takuji Nishimura, */
  /*  All rights reserved. */
  /*  */
  /*  Redistribution and use in source and binary forms, with or without */
  /*  modification, are permitted provided that the following conditions */
  /*  are met: */
  /*  */
  /*    1. Redistributions of source code must retain the above copyright */
  /*       notice, this list of conditions and the following disclaimer. */
  /*  */
  /*    2. Redistributions in binary form must reproduce the above copyright */
  /*       notice, this list of conditions and the following disclaimer */
  /*       in the documentation and/or other materials provided with the */
  /*       distribution. */
  /*  */
  /*    3. The names of its contributors may not be used to endorse or */
  /*       promote products derived from this software without specific */
  /*       prior written permission. */
  /*  */
  /*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS */
  /*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT */
  /*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR */
  /*  A PARTICULAR PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT */
  /*  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, */
  /*  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT */
  /*  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, */
  /*  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY */
  /*  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT */
  /*  (INCLUDING  NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE */
  /*  OF THIS  SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE. */
  /*  */
  /* =============================   END   ================================= */
  do {
    exitg1 = 0;
    hopper_6d_genrand_uint32_vector(mt, b_u);
    u_idx_0 = b_u[0] >> 5U;
    u_idx_1 = b_u[1] >> 6U;
    if ((u_idx_0 == 0U) && (u_idx_1 == 0U)) {
      if ((mt[624] >= 1U) && (mt[624] < 625U)) {
        b_isvalid = true;
      } else {
        b_isvalid = false;
      }

      if (b_isvalid) {
        b_isvalid = false;
        k = 0;
        while (k + 1 < 625) {
          if (mt[k] == 0U) {
            k++;
          } else {
            b_isvalid = true;
            break;
          }
        }
      }

      if (!b_isvalid) {
        u_idx_0 = 5489U;
        mt[0] = 5489U;
        for (k = 0; k < 623; k++) {
          u_idx_0 = ((u_idx_0 >> 30U ^ u_idx_0) * 1812433253U + (uint32_t)k) +
            1U;
          mt[k + 1] = u_idx_0;
        }

        mt[624] = 624U;
      }
    } else {
      exitg1 = 1;
    }
  } while (exitg1 == 0);

  /* Start for MATLABSystem: '<S2>/Random Source' */
  r = ((double)u_idx_0 * 6.7108864E+7 + (double)u_idx_1) *
    1.1102230246251565E-16;
  return r;
}

double rt_urand_Upu32_Yd_f_pw_snf(uint32_t *u)
{
  uint32_t hi;
  uint32_t lo;

  /* Uniform random number generator (random number between 0 and 1)

     #define IA      16807                      magic multiplier = 7^5
     #define IM      2147483647                 modulus = 2^31-1
     #define IQ      127773                     IM div IA
     #define IR      2836                       IM modulo IA
     #define S       4.656612875245797e-10      reciprocal of 2^31-1
     test = IA * (seed % IQ) - IR * (seed/IQ)
     seed = test < 0 ? (test + IM) : test
     return (seed*S)
   */
  lo = *u % 127773U * 16807U;
  hi = *u / 127773U * 2836U;
  if (lo < hi) {
    *u = 2147483647U - (hi - lo);
  } else {
    *u = lo - hi;
  }

  return (double)*u * 4.656612875245797E-10;
}

double rt_nrand_Upu32_Yd_f_pw_snf(uint32_t *u)
{
  double si;
  double sr;
  double y;

  /* Normal (Gaussian) random number generator */
  do {
    sr = 2.0 * rt_urand_Upu32_Yd_f_pw_snf(u) - 1.0;
    si = 2.0 * rt_urand_Upu32_Yd_f_pw_snf(u) - 1.0;
    si = sr * sr + si * si;
  } while (si > 1.0);

  y = sqrt(-2.0 * log(si) / si) * sr;
  return y;
}

/* Model output function */
void hopper_6dof_output(void)
{
  coder_internal_RandStream_hop_T noiseStreamObj;
  coder_internal_mt19937ar_hopp_T noiseStreamObj_MtGenerator;
  double a__1[26];
  double Sum10_g[13];
  double rtb_ArrayVectorAdd[12];
  double rtb_y_c[12];
  double rtb_Product10[9];
  double rtb_Product11[9];
  double rtb_Product12[9];
  double rtb_Product13[9];
  double rtb_Product6_i[9];
  double rtb_Product7_g[9];
  double stamp[9];
  double rtb_Select_Command[4];
  double Sum10[3];
  double Warmup_Accel_Model[3];
  double rtb_Ground_Force_Cutoff[3];
  double rtb_Sum6_p[3];
  double uTmp[3];
  double IC3;
  double IC3_0;
  double IC3_1;
  double Sum10_idx_0;
  double Sum10_idx_1;
  double Sum10_idx_2;
  double Sum12;
  double Sum13;
  double rtb_I_m_ox_0;
  double rtb_MatrixMultiply_d_idx_0;
  double rtb_MatrixMultiply_d_idx_1;
  double rtb_MatrixMultiply_d_idx_2;
  double rtb_MatrixMultiply_idx_0;
  double rtb_MatrixMultiply_idx_1;
  double rtb_MatrixMultiply_idx_2;
  double rtb_Product4;
  double rtb_Sum2_n;
  double rtb_Sum3_h;
  double rtb_Sum3_i_tmp_tmp;
  double rtb_Sum5;
  double rtb_Sum8;
  int32_t i_0;
  int32_t k;
  int32_t rtb_BernoulliBinaryGenerator;
  int32_t rtb_y_i_tmp;
  uint32_t bpIndices[3];
  uint32_t bpIndices_0[3];
  uint32_t u32[2];
  uint32_t i;
  int8_t rtAction;
  int8_t rtPrevAction;
  bool v[9];
  bool flag[4];
  bool limitedCache;
  bool propChanged;
  bool rtb_Off_Pad;
  bool tmp;
  static const double tmp_0[257] = { 0.0, 0.215241895984875, 0.286174591792068,
    0.335737519214422, 0.375121332878378, 0.408389134611989, 0.43751840220787,
    0.46363433679088, 0.487443966139235, 0.50942332960209, 0.529909720661557,
    0.549151702327164, 0.567338257053817, 0.584616766106378, 0.601104617755991,
    0.61689699000775, 0.63207223638606, 0.646695714894993, 0.660822574244419,
    0.674499822837293, 0.687767892795788, 0.700661841106814, 0.713212285190975,
    0.725446140909999, 0.737387211434295, 0.749056662017815, 0.760473406430107,
    0.771654424224568, 0.782615023307232, 0.793369058840623, 0.80392911698997,
    0.814306670135215, 0.824512208752291, 0.834555354086381, 0.844444954909153,
    0.854189171008163, 0.863795545553308, 0.87327106808886, 0.882622229585165,
    0.891855070732941, 0.900975224461221, 0.909987953496718, 0.91889818364959,
    0.927710533401999, 0.936429340286575, 0.945058684468165, 0.953602409881086,
    0.96206414322304, 0.970447311064224, 0.978755155294224, 0.986990747099062,
    0.99515699963509, 1.00325667954467, 1.01129241744, 1.01926671746548,
    1.02718196603564, 1.03504043983344, 1.04284431314415, 1.05059566459093,
    1.05829648333067, 1.06594867476212, 1.07355406579244, 1.0811144097034,
    1.08863139065398, 1.09610662785202, 1.10354167942464, 1.11093804601357,
    1.11829717411934, 1.12562045921553, 1.13290924865253, 1.14016484436815,
    1.14738850542085, 1.15458145035993, 1.16174485944561, 1.16887987673083,
    1.17598761201545, 1.18306914268269, 1.19012551542669, 1.19715774787944,
    1.20416683014438, 1.2111537262437, 1.21811937548548, 1.22506469375653,
    1.23199057474614, 1.23889789110569, 1.24578749554863, 1.2526602218949,
    1.25951688606371, 1.26635828701823, 1.27318520766536, 1.27999841571382,
    1.28679866449324, 1.29358669373695, 1.30036323033084, 1.30712898903073,
    1.31388467315022, 1.32063097522106, 1.32736857762793, 1.33409815321936,
    1.3408203658964, 1.34753587118059, 1.35424531676263, 1.36094934303328,
    1.36764858359748, 1.37434366577317, 1.38103521107586, 1.38772383568998,
    1.39441015092814, 1.40109476367925, 1.4077782768464, 1.41446128977547,
    1.42114439867531, 1.42782819703026, 1.43451327600589, 1.44120022484872,
    1.44788963128058, 1.45458208188841, 1.46127816251028, 1.46797845861808,
    1.47468355569786, 1.48139403962819, 1.48811049705745, 1.49483351578049,
    1.50156368511546, 1.50830159628131, 1.51504784277671, 1.521803020761,
    1.52856772943771, 1.53534257144151, 1.542128153229, 1.54892508547417,
    1.55573398346918, 1.56255546753104, 1.56939016341512, 1.57623870273591,
    1.58310172339603, 1.58997987002419, 1.59687379442279, 1.60378415602609,
    1.61071162236983, 1.61765686957301, 1.62462058283303, 1.63160345693487,
    1.63860619677555, 1.64562951790478, 1.65267414708306, 1.65974082285818,
    1.66683029616166, 1.67394333092612, 1.68108070472517, 1.68824320943719,
    1.69543165193456, 1.70264685479992, 1.7098896570713, 1.71716091501782,
    1.72446150294804, 1.73179231405296, 1.73915426128591, 1.74654827828172,
    1.75397532031767, 1.76143636531891, 1.76893241491127, 1.77646449552452,
    1.78403365954944, 1.79164098655216, 1.79928758454972, 1.80697459135082,
    1.81470317596628, 1.82247454009388, 1.83028991968276, 1.83815058658281,
    1.84605785028518, 1.8540130597602, 1.86201760539967, 1.87007292107127,
    1.878180486293, 1.88634182853678, 1.8945585256707, 1.90283220855043,
    1.91116456377125, 1.91955733659319, 1.92801233405266, 1.93653142827569,
    1.94511656000868, 1.95376974238465, 1.96249306494436, 1.97128869793366,
    1.98015889690048, 1.98910600761744, 1.99813247135842, 2.00724083056053,
    2.0164337349062, 2.02571394786385, 2.03508435372962, 2.04454796521753,
    2.05410793165065, 2.06376754781173, 2.07353026351874, 2.0833996939983,
    2.09337963113879, 2.10347405571488, 2.11368715068665, 2.12402331568952,
    2.13448718284602, 2.14508363404789, 2.15581781987674, 2.16669518035431,
    2.17772146774029, 2.18890277162636, 2.20024554661128, 2.21175664288416,
    2.22344334009251, 2.23531338492992, 2.24737503294739, 2.25963709517379,
    2.27210899022838, 2.28480080272449, 2.29772334890286, 2.31088825060137,
    2.32430801887113, 2.33799614879653, 2.35196722737914, 2.36623705671729,
    2.38082279517208, 2.39574311978193, 2.41101841390112, 2.42667098493715,
    2.44272531820036, 2.4592083743347, 2.47614993967052, 2.49358304127105,
    2.51154444162669, 2.53007523215985, 2.54922155032478, 2.56903545268184,
    2.58957598670829, 2.61091051848882, 2.63311639363158, 2.65628303757674,
    2.68051464328574, 2.70593365612306, 2.73268535904401, 2.76094400527999,
    2.79092117400193, 2.82287739682644, 2.85713873087322, 2.89412105361341,
    2.93436686720889, 2.97860327988184, 3.02783779176959, 3.08352613200214,
    3.147889289518, 3.2245750520478, 3.32024473383983, 3.44927829856143,
    3.65415288536101, 3.91075795952492 };

  static const double tmp_1[257] = { 1.0, 0.977101701267673, 0.959879091800108,
    0.9451989534423, 0.932060075959231, 0.919991505039348, 0.908726440052131,
    0.898095921898344, 0.887984660755834, 0.878309655808918, 0.869008688036857,
    0.860033621196332, 0.851346258458678, 0.842915653112205, 0.834716292986884,
    0.826726833946222, 0.818929191603703, 0.811307874312656, 0.803849483170964,
    0.796542330422959, 0.789376143566025, 0.782341832654803, 0.775431304981187,
    0.768637315798486, 0.761953346836795, 0.755373506507096, 0.748892447219157,
    0.742505296340151, 0.736207598126863, 0.729995264561476, 0.72386453346863,
    0.717811932630722, 0.711834248878248, 0.705928501332754, 0.700091918136512,
    0.694321916126117, 0.688616083004672, 0.682972161644995, 0.677388036218774,
    0.671861719897082, 0.66639134390875, 0.660975147776663, 0.655611470579697,
    0.650298743110817, 0.645035480820822, 0.639820277453057, 0.634651799287624,
    0.629528779924837, 0.624450015547027, 0.619414360605834, 0.614420723888914,
    0.609468064925773, 0.604555390697468, 0.599681752619125, 0.594846243767987,
    0.590047996332826, 0.585286179263371, 0.580559996100791, 0.575868682972354,
    0.571211506735253, 0.566587763256165, 0.561996775814525, 0.557437893618766,
    0.552910490425833, 0.548413963255266, 0.543947731190026, 0.539511234256952,
    0.535103932380458, 0.530725304403662, 0.526374847171684, 0.522052074672322,
    0.517756517229756, 0.513487720747327, 0.509245245995748, 0.505028667943468,
    0.500837575126149, 0.49667156905249, 0.492530263643869, 0.488413284705458,
    0.484320269426683, 0.480250865909047, 0.476204732719506, 0.47218153846773,
    0.468180961405694, 0.464202689048174, 0.460246417812843, 0.456311852678716,
    0.452398706861849, 0.448506701507203, 0.444635565395739, 0.440785034665804,
    0.436954852547985, 0.433144769112652, 0.429354541029442, 0.425583931338022,
    0.421832709229496, 0.418100649837848, 0.414387534040891, 0.410693148270188,
    0.407017284329473, 0.403359739221114, 0.399720314980197, 0.396098818515832,
    0.392495061459315, 0.388908860018789, 0.385340034840077, 0.381788410873393,
    0.378253817245619, 0.374736087137891, 0.371235057668239, 0.367750569779032,
    0.364282468129004, 0.360830600989648, 0.357394820145781, 0.353974980800077,
    0.350570941481406, 0.347182563956794, 0.343809713146851, 0.340452257044522,
    0.337110066637006, 0.333783015830718, 0.330470981379163, 0.327173842813601,
    0.323891482376391, 0.320623784956905, 0.317370638029914, 0.314131931596337,
    0.310907558126286, 0.307697412504292, 0.30450139197665, 0.301319396100803,
    0.298151326696685, 0.294997087799962, 0.291856585617095, 0.288729728482183,
    0.285616426815502, 0.282516593083708, 0.279430141761638, 0.276356989295668,
    0.273297054068577, 0.270250256365875, 0.267216518343561, 0.264195763997261,
    0.261187919132721, 0.258192911337619, 0.255210669954662, 0.252241126055942,
    0.249284212418529, 0.246339863501264, 0.24340801542275, 0.240488605940501,
    0.237581574431238, 0.23468686187233, 0.231804410824339, 0.228934165414681,
    0.226076071322381, 0.223230075763918, 0.220396127480152, 0.217574176724331,
    0.214764175251174, 0.211966076307031, 0.209179834621125, 0.206405406397881,
    0.203642749310335, 0.200891822494657, 0.198152586545776, 0.195425003514135,
    0.192709036903589, 0.190004651670465, 0.187311814223801, 0.1846304924268,
    0.181960655599523, 0.179302274522848, 0.176655321443735, 0.174019770081839,
    0.171395595637506, 0.168782774801212, 0.166181285764482, 0.163591108232366,
    0.161012223437511, 0.158444614155925, 0.15588826472448, 0.153343161060263,
    0.150809290681846, 0.148286642732575, 0.145775208005994, 0.143274978973514,
    0.140785949814445, 0.138308116448551, 0.135841476571254, 0.133386029691669,
    0.130941777173644, 0.12850872228, 0.126086870220186, 0.123676228201597,
    0.12127680548479, 0.11888861344291, 0.116511665625611, 0.114145977827839,
    0.111791568163838, 0.109448457146812, 0.107116667774684, 0.104796225622487,
    0.102487158941935, 0.10018949876881, 0.0979032790388625, 0.095628536713009,
    0.093365311912691, 0.0911136480663738, 0.0888735920682759,
    0.0866451944505581, 0.0844285095703535, 0.082223595813203,
    0.0800305158146631, 0.0778493367020961, 0.0756801303589272,
    0.0735229737139814, 0.0713779490588905, 0.0692451443970068,
    0.0671246538277886, 0.065016577971243, 0.0629210244377582, 0.06083810834954,
    0.0587679529209339, 0.0567106901062031, 0.0546664613248891,
    0.0526354182767924, 0.0506177238609479, 0.0486135532158687,
    0.0466230949019305, 0.0446465522512946, 0.0426841449164746,
    0.0407361106559411, 0.0388027074045262, 0.0368842156885674,
    0.0349809414617162, 0.0330932194585786, 0.0312214171919203,
    0.0293659397581334, 0.0275272356696031, 0.0257058040085489,
    0.0239022033057959, 0.0221170627073089, 0.0203510962300445,
    0.0186051212757247, 0.0168800831525432, 0.0151770883079353,
    0.0134974506017399, 0.0118427578579079, 0.0102149714397015,
    0.00861658276939875, 0.00705087547137324, 0.00552240329925101,
    0.00403797259336304, 0.00260907274610216, 0.0012602859304986,
    0.000477467764609386 };

  double rtb_Sum1_idx_0;
  double rtb_Sum1_idx_1;
  double rtb_Sum1_idx_2;
  double rtb_Sum1_idx_3;
  int32_t exitg2;
  if (rtmIsMajorTimeStep(hopper_6dof_M)) {
    /* set solver stop time */
    rtsiSetSolverStopTime(&hopper_6dof_M->solverInfo,
                          ((hopper_6dof_M->Timing.clockTick0+1)*
      hopper_6dof_M->Timing.stepSize0));
  }                                    /* end MajorTimeStep */

  /* Update absolute time of base rate at minor time step */
  if (rtmIsMinorTimeStep(hopper_6dof_M)) {
    hopper_6dof_M->Timing.t[0] = rtsiGetT(&hopper_6dof_M->solverInfo);
  }

  /* TransferFcn: '<S17>/Transfer Fcn' */
  hopper_6dof_DW.TransferFcn = 0.0;
  hopper_6dof_DW.TransferFcn += 0.0 * hopper_6dof_X.TransferFcn_CSTATE[0];
  hopper_6dof_DW.TransferFcn += 1296.0 * hopper_6dof_X.TransferFcn_CSTATE[1];

  /* TransportDelay: '<S8>/Transport Delay2' incorporates:
   *  Clock: '<S7>/Warmup_Clock'
   *  TransportDelay: '<S8>/Transport Delay3'
   */
  rtb_Sum3_i_tmp_tmp = hopper_6dof_M->Timing.t[0];
  rtb_Sum3_h = rt_TDelayInterpolate(rtb_Sum3_i_tmp_tmp - 0.01,
    hopper_6dof_DW.TransportDelay2_RWORK[0], (double *)
    hopper_6dof_DW.TransportDelay2_PWORK[0],
    hopper_6dof_DW.TransportDelay2_IWORK[3],
    &hopper_6dof_DW.TransportDelay2_IWORK[2],
    hopper_6dof_DW.TransportDelay2_IWORK[0],
    hopper_6dof_DW.TransportDelay2_IWORK[1], 0.0, false, rtmIsMinorTimeStep
    (hopper_6dof_M) && (((double *)hopper_6dof_DW.TransportDelay2_PWORK[0])
                        [hopper_6dof_DW.TransportDelay2_IWORK[1] +
                        hopper_6dof_DW.TransportDelay2_IWORK[3]] ==
                        rtb_Sum3_i_tmp_tmp));

  /* Sum: '<S8>/Sum5' */
  rtb_Sum5 = hopper_6dof_DW.TransferFcn - rtb_Sum3_h;

  /* TransferFcn: '<S17>/Transfer Fcn1' */
  hopper_6dof_DW.TransferFcn1 = 0.0;
  hopper_6dof_DW.TransferFcn1 += 0.0 * hopper_6dof_X.TransferFcn1_CSTATE[0];
  hopper_6dof_DW.TransferFcn1 += 1296.0 * hopper_6dof_X.TransferFcn1_CSTATE[1];

  /* TransportDelay: '<S8>/Transport Delay3' */
  rtb_Sum3_h = rt_TDelayInterpolate(rtb_Sum3_i_tmp_tmp - 0.01,
    hopper_6dof_DW.TransportDelay3_RWORK[0], (double *)
    hopper_6dof_DW.TransportDelay3_PWORK[0],
    hopper_6dof_DW.TransportDelay3_IWORK[3],
    &hopper_6dof_DW.TransportDelay3_IWORK[2],
    hopper_6dof_DW.TransportDelay3_IWORK[0],
    hopper_6dof_DW.TransportDelay3_IWORK[1], 0.0, false, rtmIsMinorTimeStep
    (hopper_6dof_M) && (((double *)hopper_6dof_DW.TransportDelay3_PWORK[0])
                        [hopper_6dof_DW.TransportDelay3_IWORK[1] +
                        hopper_6dof_DW.TransportDelay3_IWORK[3]] ==
                        rtb_Sum3_i_tmp_tmp));

  /* Sum: '<S8>/Sum8' */
  rtb_Sum8 = hopper_6dof_DW.TransferFcn1 - rtb_Sum3_h;

  /* MATLAB Function: '<S43>/TVC_Skew_Matrix' */
  stamp[0] = 0.0;
  stamp[3] = -rtb_Sum8;
  stamp[6] = rtb_Sum5;
  stamp[1] = rtb_Sum8;
  stamp[4] = 0.0;
  stamp[7] = 0.0;
  stamp[2] = -rtb_Sum5;
  stamp[5] = 0.0;
  stamp[8] = 0.0;

  /* Product: '<S43>/MatrixMultiply' */
  rtb_MatrixMultiply_idx_0 = 0.0;
  rtb_MatrixMultiply_idx_1 = 0.0;
  rtb_MatrixMultiply_idx_2 = 0.0;

  /* Saturate: '<S5>/Saturation1' incorporates:
   *  Constant: '<S5>/Mass'
   *  Integrator: '<S5>/Integrator'
   *  Sum: '<S5>/Sum1'
   */
  if (2.6148800000000003 - hopper_6dof_X.Integrator_CSTATE > 2.6148800000000003)
  {
    /* Saturate: '<S5>/Saturation1' */
    hopper_6dof_DW.Saturation1 = 2.6148800000000003;
  } else if (2.6148800000000003 - hopper_6dof_X.Integrator_CSTATE <
             2.6128800000000005) {
    /* Saturate: '<S5>/Saturation1' */
    hopper_6dof_DW.Saturation1 = 2.6128800000000005;
  } else {
    /* Saturate: '<S5>/Saturation1' */
    hopper_6dof_DW.Saturation1 = 2.6148800000000003 -
      hopper_6dof_X.Integrator_CSTATE;
  }

  /* End of Saturate: '<S5>/Saturation1' */

  /* EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)' */
  rtb_Ground_Force_Cutoff[2] = hopper_6dof_X.uDOFQuaternion_CSTATE[5];
  hopper_6dof_DW.uDOFQuaternion_o7[0] = hopper_6dof_X.uDOFQuaternion_CSTATE[6];
  hopper_6dof_DW.uDOFQuaternion_o7[1] = hopper_6dof_X.uDOFQuaternion_CSTATE[7];
  hopper_6dof_DW.uDOFQuaternion_o7[2] = hopper_6dof_X.uDOFQuaternion_CSTATE[8];
  hopper_6dof_DW.uDOFQuaternion_o4[0] = hopper_6dof_X.uDOFQuaternion_CSTATE[9];
  hopper_6dof_DW.uDOFQuaternion_o4[1] = hopper_6dof_X.uDOFQuaternion_CSTATE[10];
  hopper_6dof_DW.uDOFQuaternion_o4[2] = hopper_6dof_X.uDOFQuaternion_CSTATE[11];
  hopper_6dof_DW.uDOFQuaternion_o4[3] = hopper_6dof_X.uDOFQuaternion_CSTATE[12];
  rtb_Sum1_idx_0 = 1.0 / sqrt(((hopper_6dof_X.uDOFQuaternion_CSTATE[9] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[9] +
    hopper_6dof_X.uDOFQuaternion_CSTATE[10] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[10]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[11] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[11]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[12] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[12]) *
    hopper_6dof_X.uDOFQuaternion_CSTATE[9];
  rtb_Sum1_idx_1 = 1.0 / sqrt(((hopper_6dof_X.uDOFQuaternion_CSTATE[9] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[9] +
    hopper_6dof_X.uDOFQuaternion_CSTATE[10] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[10]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[11] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[11]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[12] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[12]) *
    hopper_6dof_X.uDOFQuaternion_CSTATE[10];
  rtb_Sum1_idx_2 = 1.0 / sqrt(((hopper_6dof_X.uDOFQuaternion_CSTATE[9] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[9] +
    hopper_6dof_X.uDOFQuaternion_CSTATE[10] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[10]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[11] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[11]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[12] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[12]) *
    hopper_6dof_X.uDOFQuaternion_CSTATE[11];
  rtb_Sum1_idx_3 = 1.0 / sqrt(((hopper_6dof_X.uDOFQuaternion_CSTATE[9] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[9] +
    hopper_6dof_X.uDOFQuaternion_CSTATE[10] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[10]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[11] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[11]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[12] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[12]) *
    hopper_6dof_X.uDOFQuaternion_CSTATE[12];
  Sum12 = rtb_Sum1_idx_0 * rtb_Sum1_idx_0;
  rtb_Sum2_n = rtb_Sum1_idx_1 * rtb_Sum1_idx_1;
  Sum13 = rtb_Sum1_idx_2 * rtb_Sum1_idx_2;
  Sum10_idx_0 = rtb_Sum1_idx_3 * rtb_Sum1_idx_3;
  rtb_MatrixMultiply_d_idx_0 = ((Sum12 + rtb_Sum2_n) - Sum13) - Sum10_idx_0;
  Sum10_idx_1 = rtb_Sum1_idx_1 * rtb_Sum1_idx_2;
  rtb_Product4 = rtb_Sum1_idx_0 * rtb_Sum1_idx_3;
  rtb_MatrixMultiply_d_idx_1 = (Sum10_idx_1 + rtb_Product4) * 2.0;
  Sum10_idx_2 = rtb_Sum1_idx_1 * rtb_Sum1_idx_3;
  rtb_Sum3_h = rtb_Sum1_idx_0 * rtb_Sum1_idx_2;
  rtb_MatrixMultiply_d_idx_2 = (Sum10_idx_2 - rtb_Sum3_h) * 2.0;
  Sum10_idx_1 = (Sum10_idx_1 - rtb_Product4) * 2.0;
  rtb_Product4 = Sum12 - rtb_Sum2_n;
  Sum12 = (rtb_Product4 + Sum13) - Sum10_idx_0;
  rtb_Sum1_idx_2 *= rtb_Sum1_idx_3;
  rtb_Sum1_idx_0 *= rtb_Sum1_idx_1;
  rtb_Sum2_n = (rtb_Sum1_idx_2 + rtb_Sum1_idx_0) * 2.0;
  Sum10_idx_2 = (Sum10_idx_2 + rtb_Sum3_h) * 2.0;
  rtb_Sum3_h = (rtb_Sum1_idx_2 - rtb_Sum1_idx_0) * 2.0;
  Sum13 = (rtb_Product4 - Sum13) + Sum10_idx_0;
  hopper_6dof_DW.uDOFQuaternion_o1[0] = (rtb_MatrixMultiply_d_idx_0 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[0] + Sum10_idx_1 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[1]) + Sum10_idx_2 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[2];
  hopper_6dof_DW.uDOFQuaternion_o1[1] = (rtb_MatrixMultiply_d_idx_1 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[0] + Sum12 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[1]) + rtb_Sum3_h *
    hopper_6dof_X.uDOFQuaternion_CSTATE[2];
  hopper_6dof_DW.uDOFQuaternion_o1[2] = (rtb_MatrixMultiply_d_idx_2 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[0] + rtb_Sum2_n *
    hopper_6dof_X.uDOFQuaternion_CSTATE[1]) + Sum13 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[2];
  hopper_6dof_DW.uDOFQuaternion_o5[0] = rtb_MatrixMultiply_d_idx_0;
  hopper_6dof_DW.uDOFQuaternion_o5[1] = Sum10_idx_1;
  hopper_6dof_DW.uDOFQuaternion_o5[2] = Sum10_idx_2;
  hopper_6dof_DW.uDOFQuaternion_o5[3] = rtb_MatrixMultiply_d_idx_1;
  hopper_6dof_DW.uDOFQuaternion_o5[4] = Sum12;
  hopper_6dof_DW.uDOFQuaternion_o5[5] = rtb_Sum3_h;
  hopper_6dof_DW.uDOFQuaternion_o5[6] = rtb_MatrixMultiply_d_idx_2;
  hopper_6dof_DW.uDOFQuaternion_o5[7] = rtb_Sum2_n;
  hopper_6dof_DW.uDOFQuaternion_o5[8] = Sum13;
  for (i_0 = 0; i_0 < 3; i_0++) {
    /* Product: '<S43>/MatrixMultiply' incorporates:
     *  Sum: '<S43>/Sum8'
     */
    rtb_Sum2_n = hopper_6dof_ConstB.Sum8[i_0];
    rtb_MatrixMultiply_idx_0 += stamp[3 * i_0] * rtb_Sum2_n;
    rtb_MatrixMultiply_idx_1 += stamp[3 * i_0 + 1] * rtb_Sum2_n;
    rtb_MatrixMultiply_idx_2 += stamp[3 * i_0 + 2] * rtb_Sum2_n;

    /* Outport: '<Root>/x_fsw' */
    hopper_6dof_Y.x_fsw[i_0 + 3] = hopper_6dof_DW.uDOFQuaternion_o1[i_0];
    hopper_6dof_Y.x_fsw[i_0 + 6] = hopper_6dof_DW.uDOFQuaternion_o7[i_0];
  }

  /* Sum: '<S43>/Sum10' incorporates:
   *  Constant: '<S43>/Constant'
   *  Constant: '<S43>/Constant3'
   *  Integrator: '<S43>/Integrator'
   *  Product: '<S43>/Divide2'
   *  Product: '<S43>/Product8'
   *  Sum: '<S43>/Sum3'
   *
   * Block description for '<S43>/Product8':
   *  Engine moment change from gimballing: m_engine * displacement. cg_init
   *  already contains the engine at its nominal position.
   */
  Sum10_idx_0 = rtb_MatrixMultiply_idx_0 * 0.35 / hopper_6dof_DW.Saturation1 +
    (0.3498263441694766 - hopper_6dof_X.Integrator_CSTATE_k);
  Sum10_idx_1 = rtb_MatrixMultiply_idx_1 * 0.35 / hopper_6dof_DW.Saturation1;
  Sum10_idx_2 = rtb_MatrixMultiply_idx_2 * 0.35 / hopper_6dof_DW.Saturation1;

  /* Saturate: '<S43>/Saturation1' */
  if (Sum10_idx_2 > 0.10794999999999999) {
    /* Saturate: '<S43>/Saturation1' */
    Sum10_idx_2 = 0.10794999999999999;
  } else if (Sum10_idx_2 < -0.10794999999999999) {
    /* Saturate: '<S43>/Saturation1' */
    Sum10_idx_2 = -0.10794999999999999;
  }

  /* End of Saturate: '<S43>/Saturation1' */

  /* Sum: '<S7>/Sum10' incorporates:
   *  EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)'
   */
  rtb_Sum3_h = hopper_6dof_X.uDOFQuaternion_CSTATE[3] - Sum10_idx_2;

  /* Saturate: '<S43>/Saturation' */
  if (Sum10_idx_1 > 0.10794999999999999) {
    /* Saturate: '<S43>/Saturation' */
    Sum10_idx_1 = 0.10794999999999999;
  } else if (Sum10_idx_1 < -0.10794999999999999) {
    /* Saturate: '<S43>/Saturation' */
    Sum10_idx_1 = -0.10794999999999999;
  }

  /* End of Saturate: '<S43>/Saturation' */

  /* Sum: '<S7>/Sum12' incorporates:
   *  EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)'
   */
  Sum12 = hopper_6dof_X.uDOFQuaternion_CSTATE[4] - Sum10_idx_1;

  /* Sum: '<S7>/Sum13' incorporates:
   *  EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)'
   */
  Sum13 = Sum10_idx_0 + hopper_6dof_X.uDOFQuaternion_CSTATE[5];

  /* Outport: '<Root>/x_fsw' */
  hopper_6dof_Y.x_fsw[0] = rtb_Sum3_h;
  hopper_6dof_Y.x_fsw[1] = Sum12;
  hopper_6dof_Y.x_fsw[2] = Sum13;
  hopper_6dof_Y.x_fsw[9] = hopper_6dof_DW.uDOFQuaternion_o4[0];
  hopper_6dof_Y.x_fsw[10] = hopper_6dof_DW.uDOFQuaternion_o4[1];
  hopper_6dof_Y.x_fsw[11] = hopper_6dof_DW.uDOFQuaternion_o4[2];
  hopper_6dof_Y.x_fsw[12] = hopper_6dof_DW.uDOFQuaternion_o4[3];
  limitedCache = (rtmIsMajorTimeStep(hopper_6dof_M) &&
                  hopper_6dof_M->Timing.TaskCounters.TID[2] == 0);
  if (limitedCache) {
    /* RandomNumber: '<S65>/Sensor_Noise' */
    memcpy(&hopper_6dof_DW.Sensor_Noise[0], &hopper_6dof_DW.NextOutput[0], 26U *
           sizeof(double));
  }

  tmp = (rtmIsMajorTimeStep(hopper_6dof_M) &&
         hopper_6dof_M->Timing.TaskCounters.TID[1] == 0);
  if (tmp) {
    /* UnitDelay: '<S7>/Unit Delay' */
    hopper_6dof_DW.UnitDelay[0] = hopper_6dof_DW.UnitDelay_DSTATE[0];
    hopper_6dof_DW.UnitDelay[1] = hopper_6dof_DW.UnitDelay_DSTATE[1];
    hopper_6dof_DW.UnitDelay[2] = hopper_6dof_DW.UnitDelay_DSTATE[2];
  }

  /* Product: '<S7>/MatrixMultiply' incorporates:
   *  EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)'
   */
  rtb_MatrixMultiply_d_idx_0 = 0.0;
  rtb_MatrixMultiply_d_idx_1 = 0.0;
  rtb_MatrixMultiply_d_idx_2 = 0.0;
  for (k = 0; k < 3; k++) {
    rtb_Sum2_n = hopper_6dof_ConstP.g_Value[k];
    rtb_MatrixMultiply_d_idx_0 += hopper_6dof_DW.uDOFQuaternion_o5[3 * k] *
      rtb_Sum2_n;
    rtb_MatrixMultiply_d_idx_1 += hopper_6dof_DW.uDOFQuaternion_o5[3 * k + 1] *
      rtb_Sum2_n;
    rtb_MatrixMultiply_d_idx_2 += hopper_6dof_DW.uDOFQuaternion_o5[3 * k + 2] *
      rtb_Sum2_n;
  }

  /* End of Product: '<S7>/MatrixMultiply' */
  if (tmp) {
    /* Memory: '<S7>/Airborne_Latch_Memory' */
    hopper_6dof_DW.Airborne_Latch_Memory =
      hopper_6dof_DW.Airborne_Latch_Memory_PreviousI;
  }

  /* Logic: '<S7>/Airborne_Latch' incorporates:
   *  Constant: '<S7>/Liftoff_Climb_Rate_Threshold'
   *  Constant: '<S7>/Pad_Clearance_Threshold'
   *  Constant: '<S7>/Warmup_Start_Time'
   *  EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)'
   *  Logic: '<S7>/Confirmed_Liftoff'
   *  RelationalOperator: '<S7>/Airborne_Threshold'
   *  RelationalOperator: '<S7>/Liftoff_Climb_Rate'
   *  RelationalOperator: '<S7>/Warmup_Complete'
   *  Sum: '<S7>/Sum15'
   */
  hopper_6dof_DW.Airborne_Latch = (((Sum10_idx_0 +
    hopper_6dof_X.uDOFQuaternion_CSTATE[5] < -0.01) &&
    (hopper_6dof_DW.uDOFQuaternion_o1[2] < -0.1) && (rtb_Sum3_i_tmp_tmp >= 0.0))
    || hopper_6dof_DW.Airborne_Latch_Memory);

  /* Logic: '<S7>/Off_Pad' */
  rtb_Off_Pad = (hopper_6dof_DW.Airborne_Latch ||
                 hopper_6dof_ConstB.Pad_Logic_Off);

  /* Switch: '<S7>/Warmup_Accel_Model' */
  if (rtb_Off_Pad) {
    /* Switch: '<S7>/Warmup_Accel_Model' incorporates:
     *  Product: '<S7>/Divide'
     *  Sum: '<S7>/Slosh Specific Force'
     *  UnitDelay: '<S7>/Unit Delay'
     *
     * Block description for '<S7>/Slosh Specific Force':
     *  (F_total/m) - g_body = non-gravitational specific force at the CG;
     *  drives the slosh pendulums.
     */
    Warmup_Accel_Model[0] = hopper_6dof_DW.UnitDelay[0] /
      hopper_6dof_DW.Saturation1 - rtb_MatrixMultiply_d_idx_0;
    Warmup_Accel_Model[1] = hopper_6dof_DW.UnitDelay[1] /
      hopper_6dof_DW.Saturation1 - rtb_MatrixMultiply_d_idx_1;
    Warmup_Accel_Model[2] = hopper_6dof_DW.UnitDelay[2] /
      hopper_6dof_DW.Saturation1 - rtb_MatrixMultiply_d_idx_2;
  } else {
    /* Switch: '<S7>/Warmup_Accel_Model' incorporates:
     *  Gain: '<S7>/Warmup_Stationary_Accel'
     */
    Warmup_Accel_Model[0] = -rtb_MatrixMultiply_d_idx_0;
    Warmup_Accel_Model[1] = -rtb_MatrixMultiply_d_idx_1;
    Warmup_Accel_Model[2] = -rtb_MatrixMultiply_d_idx_2;
  }

  /* End of Switch: '<S7>/Warmup_Accel_Model' */
  if (limitedCache) {
    /* SignalConversion generated from: '<S66>/ SFunction ' incorporates:
     *  MATLAB Function: '<S65>/Sensor_Frame'
     */
    Sum10_g[0] = rtb_Sum3_h;
    Sum10_g[1] = Sum12;
    Sum10_g[2] = Sum13;
    Sum10_g[3] = hopper_6dof_DW.uDOFQuaternion_o1[0];
    Sum10_g[6] = hopper_6dof_DW.uDOFQuaternion_o7[0];
    Sum10_g[4] = hopper_6dof_DW.uDOFQuaternion_o1[1];
    Sum10_g[7] = hopper_6dof_DW.uDOFQuaternion_o7[1];
    Sum10_g[5] = hopper_6dof_DW.uDOFQuaternion_o1[2];
    Sum10_g[8] = hopper_6dof_DW.uDOFQuaternion_o7[2];
    Sum10_g[9] = hopper_6dof_DW.uDOFQuaternion_o4[0];
    Sum10_g[10] = hopper_6dof_DW.uDOFQuaternion_o4[1];
    Sum10_g[11] = hopper_6dof_DW.uDOFQuaternion_o4[2];
    Sum10_g[12] = hopper_6dof_DW.uDOFQuaternion_o4[3];

    /* SignalConversion generated from: '<S66>/ SFunction ' incorporates:
     *  MATLAB Function: '<S65>/Sensor_Frame'
     */
    Sum10[0] = Sum10_idx_0;
    Sum10[1] = Sum10_idx_1;
    Sum10[2] = Sum10_idx_2;

    /* MATLAB Function: '<S65>/Sensor_Frame' incorporates:
     *  EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)'
     */
    hopper_6dof_sensor_frame(Sum10_g, Warmup_Accel_Model,
      hopper_6dof_DW.uDOFQuaternion_o5, Sum10, hopper_6dof_DW.Sensor_Noise,
      rtb_Sum3_i_tmp_tmp, &hopper_6dof_DW.st, hopper_6dof_Y.sens_meas, v, stamp,
      a__1);
    for (i_0 = 0; i_0 < 9; i_0++) {
      /* Outport: '<Root>/sens_valid' incorporates:
       *  MATLAB Function: '<S65>/Sensor_Frame'
       */
      hopper_6dof_Y.sens_valid[i_0] = v[i_0];

      /* Outport: '<Root>/sens_stamp' */
      hopper_6dof_Y.sens_stamp[i_0] = stamp[i_0];
    }
  }

  /* Trigonometry: '<S8>/Cos1' */
  rtb_Sum3_h = cos(rtb_Sum5);

  /* Saturate: '<S46>/Saturation' incorporates:
   *  Constant: '<S46>/Ox Mass1'
   *  Integrator: '<S46>/Integrator'
   *  Sum: '<S46>/Sum'
   */
  if (0.001 - hopper_6dof_X.Integrator_CSTATE_g > 0.001) {
    rtb_Sum1_idx_2 = 0.001;
  } else if (0.001 - hopper_6dof_X.Integrator_CSTATE_g < 0.0) {
    rtb_Sum1_idx_2 = 0.0;
  } else {
    rtb_Sum1_idx_2 = 0.001 - hopper_6dof_X.Integrator_CSTATE_g;
  }

  /* End of Saturate: '<S46>/Saturation' */

  /* Saturate: '<S46>/Saturation1' incorporates:
   *  Constant: '<S46>/Ox Mass2'
   *  Integrator: '<S46>/Integrator1'
   *  Sum: '<S46>/Sum1'
   */
  if (0.001 - hopper_6dof_X.Integrator1_CSTATE > 0.001) {
    rtb_Product4 = 0.001;
  } else if (0.001 - hopper_6dof_X.Integrator1_CSTATE < 0.0) {
    rtb_Product4 = 0.0;
  } else {
    rtb_Product4 = 0.001 - hopper_6dof_X.Integrator1_CSTATE;
  }

  /* End of Saturate: '<S46>/Saturation1' */
  if (tmp) {
    /* Memory: '<S42>/Airborne_Latch_Memory' */
    hopper_6dof_DW.Airborne_Latch_Memory_p =
      hopper_6dof_DW.Airborne_Latch_Memory_Previou_l;
  }

  /* Logic: '<S42>/Airborne_Latch' incorporates:
   *  Constant: '<S42>/Cutoff_Altitude'
   *  Constant: '<S42>/Zero_Altitude'
   *  RelationalOperator: '<S42>/Above_Cutoff_Altitude'
   *  Sum: '<S42>/Height_Above_Cutoff'
   */
  hopper_6dof_DW.Airborne_Latch_a = ((Sum13 + 0.005 < 0.0) ||
    hopper_6dof_DW.Airborne_Latch_Memory_p);

  /* TransportDelay: '<S1>/Transport Delay2' */
  Sum12 = rt_TDelayInterpolate(rtb_Sum3_i_tmp_tmp - 0.01,
    hopper_6dof_DW.TransportDelay2_RWORK_a[0], (double *)
    hopper_6dof_DW.TransportDelay2_PWORK_p[0],
    hopper_6dof_DW.TransportDelay2_IWORK_l[3],
    &hopper_6dof_DW.TransportDelay2_IWORK_l[2],
    hopper_6dof_DW.TransportDelay2_IWORK_l[0],
    hopper_6dof_DW.TransportDelay2_IWORK_l[1], 0.0, true, rtmIsMinorTimeStep
    (hopper_6dof_M) && (((double *)hopper_6dof_DW.TransportDelay2_PWORK_p[0])
                        [hopper_6dof_DW.TransportDelay2_IWORK_l[1] +
                        hopper_6dof_DW.TransportDelay2_IWORK_l[3]] ==
                        rtb_Sum3_i_tmp_tmp));

  /* If: '<S42>/If' incorporates:
   *  Switch: '<S42>/Armed_Cutoff_Altitude'
   */
  rtPrevAction = hopper_6dof_DW.If_ActiveSubsystem;
  if (rtsiIsModeUpdateTimeStep(&hopper_6dof_M->solverInfo)) {
    /* Switch: '<S42>/Armed_Cutoff_Altitude' incorporates:
     *  Constant: '<S42>/Cutoff_Altitude'
     *  Constant: '<S42>/Prelaunch_Altitude'
     *  Sum: '<S42>/Height_Above_Cutoff'
     */
    if (hopper_6dof_DW.Airborne_Latch_a) {
      rtb_Sum2_n = Sum13 + 0.005;
    } else {
      rtb_Sum2_n = -1.0;
    }

    rtAction = (int8_t)(!(rtb_Sum2_n > 0.0) ||
                        !(hopper_6dof_DW.uDOFQuaternion_o1[2] > 0.0));
    hopper_6dof_DW.If_ActiveSubsystem = rtAction;
  } else {
    rtAction = hopper_6dof_DW.If_ActiveSubsystem;
  }

  if (rtPrevAction != rtAction) {
    rtsiSetBlockStateForSolverChangedAtMajorStep(&hopper_6dof_M->solverInfo,
      true);
  }

  if (rtAction == 0) {
    /* Outputs for IfAction SubSystem: '<S42>/If Action Subsystem1' incorporates:
     *  ActionPort: '<S49>/Action Port'
     */
    /* Product: '<S49>/Product' incorporates:
     *  Constant: '<S50>/Constant'
     *  Quantizer: '<S1>/Quantizer'
     *  RelationalOperator: '<S50>/Compare'
     */
    Sum12 = rt_roundd_snf(Sum12 / 0.05) * 0.05 * (double)(rtb_Sum3_i_tmp_tmp <=
      5.0);

    /* End of Outputs for SubSystem: '<S42>/If Action Subsystem1' */
  } else {
    /* Outputs for IfAction SubSystem: '<S42>/If Action Subsystem' incorporates:
     *  ActionPort: '<S48>/Action Port'
     */
    /* SignalConversion generated from: '<S48>/Thrust' incorporates:
     *  Quantizer: '<S1>/Quantizer'
     */
    Sum12 = rt_roundd_snf(Sum12 / 0.05) * 0.05;

    /* End of Outputs for SubSystem: '<S42>/If Action Subsystem' */
  }

  /* End of If: '<S42>/If' */

  /* If: '<S44>/If' */
  rtPrevAction = hopper_6dof_DW.If_ActiveSubsystem_c;
  if (rtsiIsModeUpdateTimeStep(&hopper_6dof_M->solverInfo)) {
    rtAction = (int8_t)(!(rtb_Sum1_idx_2 > 0.0) || !(rtb_Product4 > 0.0));
    hopper_6dof_DW.If_ActiveSubsystem_c = rtAction;
  } else {
    rtAction = hopper_6dof_DW.If_ActiveSubsystem_c;
  }

  if (rtPrevAction != rtAction) {
    rtsiSetBlockStateForSolverChangedAtMajorStep(&hopper_6dof_M->solverInfo,
      true);
  }

  if (rtAction != 0) {
    /* Outputs for IfAction SubSystem: '<S44>/Out_Of_Propellant' incorporates:
     *  ActionPort: '<S56>/Action Port'
     */
    /* Gain: '<S56>/Gain' */
    Sum12 *= 0.0;

    /* End of Outputs for SubSystem: '<S44>/Out_Of_Propellant' */
  }

  /* End of If: '<S44>/If' */

  /* Switch: '<S5>/Warmup_Engine_Enable' incorporates:
   *  Constant: '<S5>/Engine_Off_Command'
   *  Constant: '<S5>/Warmup_Start_Time'
   *  RelationalOperator: '<S5>/Warmup_Complete'
   */
  if (!(rtb_Sum3_i_tmp_tmp >= 0.0)) {
    Sum12 = 0.0;
  }

  /* End of Switch: '<S5>/Warmup_Engine_Enable' */

  /* Product: '<S8>/Fx' incorporates:
   *  Product: '<S8>/Product'
   *  Trigonometry: '<S8>/Cos'
   */
  Sum13 = rtb_Sum3_h * cos(rtb_Sum8) * Sum12;

  /* Product: '<S8>/Divide' incorporates:
   *  Constant: '<S8>/Constant'
   *  Gain: '<S8>/Gain5'
   *  Product: '<S8>/Product2'
   */
  rtb_Sum2_n = Sum12 * 0.0 / (0.3 * hopper_6dof_DW.Saturation1);

  /* Product: '<S8>/Product3' incorporates:
   *  Constant: '<S8>/Constant'
   *  Product: '<S8>/Product7'
   *  TransferFcn: '<S8>/Transfer Fcn2'
   */
  hopper_6dof_DW.Product3 = (0.0 * hopper_6dof_X.TransferFcn2_CSTATE[0] +
    hopper_6dof_X.TransferFcn2_CSTATE[1]) * 0.0 * rtb_Sum2_n;

  /* Sum: '<S8>/Sum7' incorporates:
   *  Gain: '<S8>/Gain'
   *  Product: '<S8>/Fz'
   *  Product: '<S8>/Product5'
   *  Trigonometry: '<S8>/Sin1'
   */
  rtb_Sum5 = -(Sum12 * sin(rtb_Sum5)) + hopper_6dof_DW.Product3 * Sum12;

  /* Product: '<S8>/Product4' incorporates:
   *  Constant: '<S8>/Constant'
   *  Product: '<S8>/Product8'
   *  TransferFcn: '<S8>/Transfer Fcn3'
   */
  hopper_6dof_DW.Product4 = (0.0 * hopper_6dof_X.TransferFcn3_CSTATE[0] +
    hopper_6dof_X.TransferFcn3_CSTATE[1]) * 0.0 * rtb_Sum2_n;

  /* Sum: '<S8>/Sum6' incorporates:
   *  Gain: '<S8>/Gain1'
   *  Product: '<S8>/Fy'
   *  Product: '<S8>/Product1'
   *  Product: '<S8>/Product6'
   *  Trigonometry: '<S8>/Sin'
   */
  rtb_Sum8 = -(rtb_Sum3_h * sin(rtb_Sum8) * Sum12) + hopper_6dof_DW.Product4 *
    Sum12;
  if (tmp) {
    /* Switch: '<S9>/Select_Command' incorporates:
     *  Constant: '<S9>/Hold_Command'
     *  Constant: '<S9>/Start_Time'
     *  DigitalClock: '<S9>/Clock_FSW'
     *  Inport: '<Root>/u_fsw'
     *  RelationalOperator: '<S9>/After_Warmup'
     */
    if (((hopper_6dof_M->Timing.clockTick1) * 0.001) >= 0.0) {
      rtb_Select_Command[0] = hopper_6dof_U.u_fsw[0];
      rtb_Select_Command[1] = hopper_6dof_U.u_fsw[1];
      rtb_Select_Command[2] = hopper_6dof_U.u_fsw[2];
      rtb_Select_Command[3] = hopper_6dof_U.u_fsw[3];
    } else {
      rtb_Select_Command[0] = 0.0;
      rtb_Select_Command[1] = 0.0;
      rtb_Select_Command[2] = 0.0;
      rtb_Select_Command[3] = 0.0;
    }

    /* End of Switch: '<S9>/Select_Command' */

    /* Product: '<S11>/Divide' */
    hopper_6dof_DW.Divide = rtb_Select_Command[3] / hopper_6dof_ConstB.Product;
  }

  /* Quantizer: '<S11>/Quantizer2' incorporates:
   *  Product: '<S11>/Product1'
   *  TransferFcn: '<S11>/Transfer Fcn'
   */
  hopper_6dof_DW.RateLimiter = rt_roundd_snf(10.0 *
    hopper_6dof_X.TransferFcn_CSTATE_p * hopper_6dof_ConstB.Product / 0.001) *
    0.001;

  /* RateLimiter: '<S11>/Rate Limiter' */
  if (!(hopper_6dof_DW.LastMajorTime == (rtMinusInf))) {
    Sum12 = hopper_6dof_M->Timing.t[0];
    rtb_Sum3_h = Sum12 - hopper_6dof_DW.LastMajorTime;
    if (hopper_6dof_DW.LastMajorTime == Sum12) {
      if (hopper_6dof_DW.PrevLimited) {
        /* RateLimiter: '<S11>/Rate Limiter' */
        hopper_6dof_DW.RateLimiter = hopper_6dof_DW.PrevY;
      }
    } else {
      rtb_Sum2_n = rtb_Sum3_h * 25.0;
      Sum12 = hopper_6dof_DW.RateLimiter - hopper_6dof_DW.PrevY;
      if (Sum12 > rtb_Sum2_n) {
        /* RateLimiter: '<S11>/Rate Limiter' */
        hopper_6dof_DW.RateLimiter = hopper_6dof_DW.PrevY + rtb_Sum2_n;
        limitedCache = true;
      } else {
        rtb_Sum3_h *= -25.0;
        if (Sum12 < rtb_Sum3_h) {
          /* RateLimiter: '<S11>/Rate Limiter' */
          hopper_6dof_DW.RateLimiter = hopper_6dof_DW.PrevY + rtb_Sum3_h;
          limitedCache = true;
        } else {
          limitedCache = false;
        }
      }

      if (rtsiIsModeUpdateTimeStep(&hopper_6dof_M->solverInfo)) {
        hopper_6dof_DW.PrevLimited = limitedCache;
      }
    }
  }

  /* End of RateLimiter: '<S11>/Rate Limiter' */

  /* TransportDelay: '<S17>/Transport Delay' */
  rtb_Sum3_h = rt_TDelayInterpolate(rtb_Sum3_i_tmp_tmp - 0.01,
    hopper_6dof_DW.TransportDelay_RWORK[0], (double *)
    hopper_6dof_DW.TransportDelay_PWORK[0], hopper_6dof_DW.TransportDelay_IWORK
    [3], &hopper_6dof_DW.TransportDelay_IWORK[2],
    hopper_6dof_DW.TransportDelay_IWORK[0], hopper_6dof_DW.TransportDelay_IWORK
    [1], 0.0, true, rtmIsMinorTimeStep(hopper_6dof_M) && (((double *)
    hopper_6dof_DW.TransportDelay_PWORK[0])[hopper_6dof_DW.TransportDelay_IWORK
    [1] + hopper_6dof_DW.TransportDelay_IWORK[3]] == rtb_Sum3_i_tmp_tmp));

  /* Quantizer: '<S17>/Quantizer' */
  hopper_6dof_DW.RateLimiter_l = rt_roundd_snf(rtb_Sum3_h /
    0.0017453292519943296) * 0.0017453292519943296;

  /* RateLimiter: '<S17>/Rate Limiter' */
  if (!(hopper_6dof_DW.LastMajorTime_p == (rtMinusInf))) {
    Sum12 = hopper_6dof_M->Timing.t[0];
    rtb_Sum3_h = Sum12 - hopper_6dof_DW.LastMajorTime_p;
    if (hopper_6dof_DW.LastMajorTime_p == Sum12) {
      if (hopper_6dof_DW.PrevLimited_h) {
        /* RateLimiter: '<S17>/Rate Limiter' */
        hopper_6dof_DW.RateLimiter_l = hopper_6dof_DW.PrevY_m;
      }
    } else {
      rtb_Sum2_n = rtb_Sum3_h * 3.490658503988659;
      Sum12 = hopper_6dof_DW.RateLimiter_l - hopper_6dof_DW.PrevY_m;
      if (Sum12 > rtb_Sum2_n) {
        /* RateLimiter: '<S17>/Rate Limiter' */
        hopper_6dof_DW.RateLimiter_l = hopper_6dof_DW.PrevY_m + rtb_Sum2_n;
        limitedCache = true;
      } else {
        rtb_Sum3_h *= -3.490658503988659;
        if (Sum12 < rtb_Sum3_h) {
          /* RateLimiter: '<S17>/Rate Limiter' */
          hopper_6dof_DW.RateLimiter_l = hopper_6dof_DW.PrevY_m + rtb_Sum3_h;
          limitedCache = true;
        } else {
          limitedCache = false;
        }
      }

      if (rtsiIsModeUpdateTimeStep(&hopper_6dof_M->solverInfo)) {
        hopper_6dof_DW.PrevLimited_h = limitedCache;
      }
    }
  }

  /* End of RateLimiter: '<S17>/Rate Limiter' */
  if (tmp) {
    /* Saturate: '<S17>/Saturation' */
    if (rtb_Select_Command[1] > 0.13962634015954636) {
      /* Saturate: '<S17>/Saturation' */
      hopper_6dof_DW.Saturation_m = 0.13962634015954636;
    } else if (rtb_Select_Command[1] < -0.13962634015954636) {
      /* Saturate: '<S17>/Saturation' */
      hopper_6dof_DW.Saturation_m = -0.13962634015954636;
    } else {
      /* Saturate: '<S17>/Saturation' */
      hopper_6dof_DW.Saturation_m = rtb_Select_Command[1];
    }

    /* End of Saturate: '<S17>/Saturation' */
  }

  /* TransportDelay: '<S17>/Transport Delay1' */
  rtb_Sum3_h = rt_TDelayInterpolate(rtb_Sum3_i_tmp_tmp - 0.01,
    hopper_6dof_DW.TransportDelay1_RWORK[0], (double *)
    hopper_6dof_DW.TransportDelay1_PWORK[0],
    hopper_6dof_DW.TransportDelay1_IWORK[3],
    &hopper_6dof_DW.TransportDelay1_IWORK[2],
    hopper_6dof_DW.TransportDelay1_IWORK[0],
    hopper_6dof_DW.TransportDelay1_IWORK[1], 0.0, true, rtmIsMinorTimeStep
    (hopper_6dof_M) && (((double *)hopper_6dof_DW.TransportDelay1_PWORK[0])
                        [hopper_6dof_DW.TransportDelay1_IWORK[1] +
                        hopper_6dof_DW.TransportDelay1_IWORK[3]] ==
                        rtb_Sum3_i_tmp_tmp));

  /* Quantizer: '<S17>/Quantizer1' */
  hopper_6dof_DW.RateLimiter1 = rt_roundd_snf(rtb_Sum3_h / 0.0017453292519943296)
    * 0.0017453292519943296;

  /* RateLimiter: '<S17>/Rate Limiter1' */
  if (!(hopper_6dof_DW.LastMajorTime_k == (rtMinusInf))) {
    Sum12 = hopper_6dof_M->Timing.t[0];
    rtb_Sum3_h = Sum12 - hopper_6dof_DW.LastMajorTime_k;
    if (hopper_6dof_DW.LastMajorTime_k == Sum12) {
      if (hopper_6dof_DW.PrevLimited_o) {
        /* RateLimiter: '<S17>/Rate Limiter1' */
        hopper_6dof_DW.RateLimiter1 = hopper_6dof_DW.PrevY_c;
      }
    } else {
      rtb_Sum2_n = rtb_Sum3_h * 3.490658503988659;
      Sum12 = hopper_6dof_DW.RateLimiter1 - hopper_6dof_DW.PrevY_c;
      if (Sum12 > rtb_Sum2_n) {
        /* RateLimiter: '<S17>/Rate Limiter1' */
        hopper_6dof_DW.RateLimiter1 = hopper_6dof_DW.PrevY_c + rtb_Sum2_n;
        limitedCache = true;
      } else {
        rtb_Sum3_h *= -3.490658503988659;
        if (Sum12 < rtb_Sum3_h) {
          /* RateLimiter: '<S17>/Rate Limiter1' */
          hopper_6dof_DW.RateLimiter1 = hopper_6dof_DW.PrevY_c + rtb_Sum3_h;
          limitedCache = true;
        } else {
          limitedCache = false;
        }
      }

      if (rtsiIsModeUpdateTimeStep(&hopper_6dof_M->solverInfo)) {
        hopper_6dof_DW.PrevLimited_o = limitedCache;
      }
    }
  }

  /* End of RateLimiter: '<S17>/Rate Limiter1' */
  if (tmp) {
    /* Saturate: '<S17>/Saturation1' */
    if (rtb_Select_Command[2] > 0.13962634015954636) {
      /* Saturate: '<S17>/Saturation1' */
      hopper_6dof_DW.Saturation1_k = 0.13962634015954636;
    } else if (rtb_Select_Command[2] < -0.13962634015954636) {
      /* Saturate: '<S17>/Saturation1' */
      hopper_6dof_DW.Saturation1_k = -0.13962634015954636;
    } else {
      /* Saturate: '<S17>/Saturation1' */
      hopper_6dof_DW.Saturation1_k = rtb_Select_Command[2];
    }

    /* End of Saturate: '<S17>/Saturation1' */

    /* InitialCondition: '<S1>/IC' */
    if (hopper_6dof_DW.IC_FirstOutputTime) {
      hopper_6dof_DW.IC_FirstOutputTime = false;

      /* Saturate: '<S1>/Saturation2' */
      hopper_6dof_DW.RateLimiter1_l = 25.651972800000003;
    } else {
      /* Saturate: '<S1>/Saturation2' */
      hopper_6dof_DW.RateLimiter1_l = rtb_Select_Command[0];
    }

    /* End of InitialCondition: '<S1>/IC' */

    /* Saturate: '<S1>/Saturation2' */
    if (hopper_6dof_DW.RateLimiter1_l > 35.0297325) {
      /* Saturate: '<S1>/Saturation2' */
      hopper_6dof_DW.RateLimiter1_l = 35.0297325;
    } else if (hopper_6dof_DW.RateLimiter1_l < 7.0059465) {
      /* Saturate: '<S1>/Saturation2' */
      hopper_6dof_DW.RateLimiter1_l = 7.0059465;
    }

    /* End of Saturate: '<S1>/Saturation2' */

    /* RateLimiter: '<S1>/Rate Limiter1' */
    Sum12 = hopper_6dof_DW.RateLimiter1_l - hopper_6dof_DW.PrevY_n;
    if (Sum12 > 0.8006796) {
      /* Saturate: '<S1>/Saturation2' incorporates:
       *  RateLimiter: '<S1>/Rate Limiter1'
       */
      hopper_6dof_DW.RateLimiter1_l = hopper_6dof_DW.PrevY_n + 0.8006796;
    } else if (Sum12 < -0.8006796) {
      /* Saturate: '<S1>/Saturation2' incorporates:
       *  RateLimiter: '<S1>/Rate Limiter1'
       */
      hopper_6dof_DW.RateLimiter1_l = hopper_6dof_DW.PrevY_n - 0.8006796;
    }

    hopper_6dof_DW.PrevY_n = hopper_6dof_DW.RateLimiter1_l;

    /* End of RateLimiter: '<S1>/Rate Limiter1' */
  }

  limitedCache = (rtmIsMajorTimeStep(hopper_6dof_M) &&
                  hopper_6dof_M->Timing.TaskCounters.TID[4] == 0);
  if (limitedCache) {
    /* MATLABSystem: '<S2>/Bernoulli Binary Generator' */
    if (hopper_6dof_DW.obj_k.Seed != 0.0) {
      if (hopper_6dof_DW.obj_k.isInitialized == 1) {
        hopper_6dof_DW.obj_k.TunablePropsChanged = true;
      }

      hopper_6dof_DW.obj_k.Seed = 0.0;
    }

    if (hopper_6dof_DW.obj_k.TunablePropsChanged) {
      hopper_6dof_DW.obj_k.TunablePropsChanged = false;
      if (hopper_6dof_DW.obj_k.pSeedPrevious != hopper_6dof_DW.obj_k.Seed) {
        hopper_6dof_mt19937ar_reset(&noiseStreamObj_MtGenerator, (uint32_t)
          hopper_6dof_DW.obj_k.Seed);
        memcpy(&hopper_6dof_DW.obj_k.pStreamState[0],
               &noiseStreamObj_MtGenerator.State[0], 625U * sizeof(uint32_t));
        hopper_6dof_DW.obj_k.pSeedPrevious = hopper_6dof_DW.obj_k.Seed;
      }
    }

    hopper_6dof_mt19937ar_reset(&noiseStreamObj.MtGenerator, (uint32_t)
      hopper_6dof_DW.obj_k.Seed);
    noiseStreamObj.Generator = &noiseStreamObj.MtGenerator;
    memcpy(&noiseStreamObj.Generator->State[0],
           &hopper_6dof_DW.obj_k.pStreamState[0], 625U * sizeof(uint32_t));
    rtb_Sum3_h = hopper_6dof_RandStream_rand(&noiseStreamObj);
    for (k = 0; k < 625; k++) {
      hopper_6dof_DW.obj_k.pStreamState[k] = noiseStreamObj.Generator->State[k];
    }

    rtb_BernoulliBinaryGenerator = (rtb_Sum3_h > 0.95);

    /* End of MATLABSystem: '<S2>/Bernoulli Binary Generator' */
  }

  if (tmp) {
    /* If: '<S18>/If' */
    if (rtsiIsModeUpdateTimeStep(&hopper_6dof_M->solverInfo)) {
      rtAction = 1;
      hopper_6dof_DW.If_ActiveSubsystem_e = 1;
    } else {
      rtAction = hopper_6dof_DW.If_ActiveSubsystem_e;
    }

    switch (rtAction) {
     case 0:
      /* Outputs for IfAction SubSystem: '<S18>/If Action Subsystem' incorporates:
       *  ActionPort: '<S19>/Action Port'
       */
      /* Merge: '<S18>/Merge' incorporates:
       *  Constant: '<S19>/Constant'
       *  Constant: '<S19>/Constant1'
       *  SignalConversion generated from: '<S19>/Out1'
       */
      hopper_6dof_DW.Merge[0] = 0.0;
      hopper_6dof_DW.Merge[1] = 0.0;

      /* End of Outputs for SubSystem: '<S18>/If Action Subsystem' */
      break;

     case 1:
      /* Outputs for IfAction SubSystem: '<S18>/If Action Subsystem1' incorporates:
       *  ActionPort: '<S20>/Action Port'
       */
      /* Merge: '<S18>/Merge' incorporates:
       *  Constant: '<S20>/Constant'
       *  Constant: '<S20>/Constant1'
       *  SignalConversion generated from: '<S20>/Out2'
       */
      hopper_6dof_DW.Merge[0] = 0.0;
      hopper_6dof_DW.Merge[1] = 0.0;

      /* End of Outputs for SubSystem: '<S18>/If Action Subsystem1' */
      break;

     default:
      /* Outputs for IfAction SubSystem: '<S18>/If Action Subsystem2' incorporates:
       *  ActionPort: '<S21>/Action Port'
       */
      /* Merge: '<S18>/Merge' incorporates:
       *  SignalConversion generated from: '<S21>/Out1'
       */
      hopper_6dof_DW.Merge[0] = hopper_6dof_ConstB.nDLookupTable;
      hopper_6dof_DW.Merge[1] = hopper_6dof_ConstB.nDLookupTable1;

      /* End of Outputs for SubSystem: '<S18>/If Action Subsystem2' */
      break;
    }

    /* End of If: '<S18>/If' */
  }

  /* Sum: '<S18>/Subtract' */
  rtb_Sum3_h = hopper_6dof_DW.uDOFQuaternion_o1[0] - hopper_6dof_DW.Merge[0];

  /* Sum: '<S18>/Subtract1' */
  Sum12 = hopper_6dof_DW.uDOFQuaternion_o1[1] - hopper_6dof_DW.Merge[1];

  /* Sqrt: '<S18>/Sqrt' incorporates:
   *  Math: '<S18>/Square'
   *  Math: '<S18>/Square1'
   *  Math: '<S18>/Square2'
   *  Sum: '<S18>/Add'
   */
  rtb_Sum2_n = sqrt((rtb_Sum3_h * rtb_Sum3_h + Sum12 * Sum12) +
                    hopper_6dof_DW.uDOFQuaternion_o1[2] *
                    hopper_6dof_DW.uDOFQuaternion_o1[2]);

  /* Saturate: '<S18>/Airspeed Floor'
   *
   * Block description for '<S18>/Airspeed Floor':
   *  Avoids 0/0 in the drag direction when the air-relative speed is zero
   *  (e.g. no wind at lift-off).
   */
  if (rtb_Sum2_n <= 1.0E-6) {
    rtb_Sum1_idx_0 = 1.0E-6;
  } else {
    rtb_Sum1_idx_0 = rtb_Sum2_n;
  }

  /* End of Saturate: '<S18>/Airspeed Floor' */

  /* Gain: '<S18>/Gain' incorporates:
   *  Constant: '<S18>/Area'
   *  Constant: '<S18>/Cd'
   *  Constant: '<S18>/Constant'
   *  Constant: '<S18>/Density (rho)'
   *  Product: '<S18>/Product'
   */
  rtb_Sum2_n = -(0.11007 * rtb_Sum2_n);

  /* Product: '<S18>/Product1' incorporates:
   *  Product: '<S18>/Divide'
   */
  rtb_Sum3_h = rtb_Sum3_h / rtb_Sum1_idx_0 * rtb_Sum2_n;

  /* Product: '<S18>/Product2' incorporates:
   *  Product: '<S18>/Divide1'
   */
  Sum12 = Sum12 / rtb_Sum1_idx_0 * rtb_Sum2_n;

  /* MATLAB Function: '<S18>/Wind_Moment' incorporates:
   *  Constant: '<S18>/cp'
   *  EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)'
   *  SignalConversion generated from: '<S22>/ SFunction '
   */
  for (k = 0; k < 3; k++) {
    Warmup_Accel_Model[k] = (hopper_6dof_DW.uDOFQuaternion_o5[3 * k + 1] * 0.0 +
      hopper_6dof_DW.uDOFQuaternion_o5[3 * k] * (0.35 - Sum10_idx_0)) +
      hopper_6dof_DW.uDOFQuaternion_o5[3 * k + 2] * 0.0;
  }

  if (rtmIsMajorTimeStep(hopper_6dof_M) &&
      hopper_6dof_M->Timing.TaskCounters.TID[5] == 0) {
    /* MATLABSystem: '<S2>/Random Source' */
    if (hopper_6dof_DW.obj.MeanVal != 0.0) {
      if (hopper_6dof_DW.obj.isInitialized == 1) {
        hopper_6dof_DW.obj.TunablePropsChanged = true;
        hopper_6dof_DW.obj.tunablePropertyChanged[2] = true;
      }

      hopper_6dof_DW.obj.MeanVal = 0.0;
    }

    if (hopper_6dof_DW.obj.VarVal != 1.886E-5) {
      if (hopper_6dof_DW.obj.isInitialized == 1) {
        hopper_6dof_DW.obj.TunablePropsChanged = true;
        hopper_6dof_DW.obj.tunablePropertyChanged[3] = true;
      }

      hopper_6dof_DW.obj.VarVal = 1.886E-5;
    }

    if (hopper_6dof_DW.obj.TunablePropsChanged) {
      hopper_6dof_DW.obj.TunablePropsChanged = false;
      flag[0] = hopper_6dof_DW.obj.tunablePropertyChanged[1];
      flag[1] = hopper_6dof_DW.obj.tunablePropertyChanged[0];
      flag[2] = hopper_6dof_DW.obj.tunablePropertyChanged[2];
      flag[3] = hopper_6dof_DW.obj.tunablePropertyChanged[3];
      propChanged = false;
      k = 0;
      while (k < 4) {
        if (flag[k]) {
          propChanged = true;
          break;
        } else {
          k++;
        }
      }

      if (propChanged) {
        hopper_6dof_DW.obj.pB = hopper_6dof_DW.obj.MeanVal;
        hopper_6dof_DW.obj.pA = sqrt(hopper_6dof_DW.obj.VarVal);
      }

      hopper_6dof_DW.obj.tunablePropertyChanged[0] = false;
      hopper_6dof_DW.obj.tunablePropertyChanged[1] = false;
      hopper_6dof_DW.obj.tunablePropertyChanged[2] = false;
      hopper_6dof_DW.obj.tunablePropertyChanged[3] = false;
    }

    do {
      exitg2 = 0;
      hopper_6d_genrand_uint32_vector(hopper_6dof_DW.obj.pRandStream, u32);
      i = (u32[1] >> 24U) + 1U;
      rtb_Sum1_idx_0 = (((double)(u32[0] >> 3U) * 1.6777216E+7 + (double)(u32[1]
        & 16777215U)) * 2.220446049250313E-16 - 1.0) * tmp_0[(int32_t)i];
      if (fabs(rtb_Sum1_idx_0) <= tmp_0[(int32_t)i - 1]) {
        exitg2 = 1;
      } else if (i < 256U) {
        rtb_Sum1_idx_1 = hopper_6dof_genrandu(hopper_6dof_DW.obj.pRandStream);
        rtb_Sum2_n = tmp_1[(int32_t)i];
        if ((tmp_1[(int32_t)i - 1] - rtb_Sum2_n) * rtb_Sum1_idx_1 + rtb_Sum2_n <
            exp(-0.5 * rtb_Sum1_idx_0 * rtb_Sum1_idx_0)) {
          exitg2 = 1;
        }
      } else {
        do {
          rtb_Sum2_n = hopper_6dof_genrandu(hopper_6dof_DW.obj.pRandStream);
          rtb_Sum2_n = log(rtb_Sum2_n) * 0.273661237329758;
          rtb_Sum1_idx_1 = hopper_6dof_genrandu(hopper_6dof_DW.obj.pRandStream);
        } while (!(-2.0 * log(rtb_Sum1_idx_1) > rtb_Sum2_n * rtb_Sum2_n));

        if (rtb_Sum1_idx_0 < 0.0) {
          rtb_Sum1_idx_0 = rtb_Sum2_n - 3.65415288536101;
        } else {
          rtb_Sum1_idx_0 = 3.65415288536101 - rtb_Sum2_n;
        }

        exitg2 = 1;
      }
    } while (exitg2 == 0);

    /* MATLABSystem: '<S2>/Random Source' */
    hopper_6dof_DW.RandomSource = rtb_Sum1_idx_0 * hopper_6dof_DW.obj.pA +
      hopper_6dof_DW.obj.pB;
  }

  if (limitedCache) {
    /* Product: '<S2>/Product1' */
    hopper_6dof_DW.Product1 = (double)rtb_BernoulliBinaryGenerator *
      hopper_6dof_DW.RandomSource;
  }

  if (tmp) {
    /* InitialCondition: '<S43>/IC2' */
    hopper_6dof_DW.IC2_FirstOutputTime = false;
  }

  /* Saturate: '<S43>/Saturation2' */
  if (rtb_Sum1_idx_2 <= 0.01) {
    rtb_Sum2_n = 0.01;
  } else {
    rtb_Sum2_n = (rtNaN);
  }

  /* End of Saturate: '<S43>/Saturation2' */

  /* Saturate: '<S43>/Saturation3' */
  if (rtb_Product4 <= 0.01) {
    rtb_Product4 = 0.01;
  } else {
    rtb_Product4 = (rtNaN);
  }

  /* End of Saturate: '<S43>/Saturation3' */

  /* Lookup_n-D: '<S43>/dI_dMox' incorporates:
   *  Constant: '<S43>/Constant2'
   *  Saturate: '<S43>/Saturation2'
   *  Saturate: '<S43>/Saturation3'
   */
  bpIndices[0U] = plook_binx(rtb_Sum2_n, hopper_6dof_ConstP.pooled24, 99U,
    &rtb_Sum1_idx_2);
  rtb_Sum6_p[0U] = rtb_Sum1_idx_2;
  bpIndices[1U] = plook_binx(rtb_Product4, hopper_6dof_ConstP.pooled24, 99U,
    &rtb_Sum1_idx_2);
  rtb_Sum6_p[1U] = rtb_Sum1_idx_2;
  for (k = 0; k < 9; k++) {
    bpIndices[2U] = plook_binx(hopper_6dof_ConstP.pooled25[k],
      hopper_6dof_ConstP.pooled25, 8U, &rtb_Sum1_idx_2);
    rtb_Sum6_p[2U] = rtb_Sum1_idx_2;
    stamp[k] = intrp3d_l_pw(bpIndices, rtb_Sum6_p,
      hopper_6dof_ConstP.dI_dMox_tableData, hopper_6dof_ConstP.pooled29);
  }

  /* End of Lookup_n-D: '<S43>/dI_dMox' */

  /* Product: '<S43>/Product2' incorporates:
   *  Constant: '<S57>/Zero1'
   *  Reshape: '<S80>/Reshape'
   */
  for (i_0 = 0; i_0 < 9; i_0++) {
    hopper_6dof_DW.Sum1[i_0] = stamp[i_0] * 0.0;
  }

  /* End of Product: '<S43>/Product2' */

  /* Lookup_n-D: '<S43>/dI_dMfu' incorporates:
   *  Constant: '<S43>/Constant2'
   *  Saturate: '<S43>/Saturation2'
   *  Saturate: '<S43>/Saturation3'
   */
  bpIndices_0[0U] = plook_binx(rtb_Sum2_n, hopper_6dof_ConstP.pooled24, 99U,
    &rtb_Sum1_idx_2);
  uTmp[0] = rtb_Sum1_idx_2;
  bpIndices_0[1U] = plook_binx(rtb_Product4, hopper_6dof_ConstP.pooled24, 99U,
    &rtb_Sum1_idx_2);
  uTmp[1] = rtb_Sum1_idx_2;
  for (k = 0; k < 9; k++) {
    bpIndices_0[2U] = plook_binx(hopper_6dof_ConstP.pooled25[k],
      hopper_6dof_ConstP.pooled25, 8U, &rtb_Sum1_idx_2);
    uTmp[2] = rtb_Sum1_idx_2;
    stamp[k] = intrp3d_l_pw(bpIndices_0, uTmp,
      hopper_6dof_ConstP.dI_dMfu_tableData, hopper_6dof_ConstP.pooled29);
  }

  /* End of Lookup_n-D: '<S43>/dI_dMfu' */
  for (i_0 = 0; i_0 < 9; i_0++) {
    /* Sum: '<S43>/Sum1' incorporates:
     *  Constant: '<S57>/Zero2'
     *  Product: '<S43>/Product2'
     *  Product: '<S43>/Product3'
     *  Reshape: '<S80>/Reshape'
     */
    rtb_Sum1_idx_2 = stamp[i_0] * 0.0 + hopper_6dof_DW.Sum1[i_0];
    hopper_6dof_DW.Sum1[i_0] = rtb_Sum1_idx_2;

    /* Gain: '<S43>/Gain' incorporates:
     *  Sum: '<S43>/Sum1'
     */
    hopper_6dof_DW.Gain[i_0] = -rtb_Sum1_idx_2;
  }

  if (tmp) {
    /* InitialCondition: '<S43>/IC' */
    if (hopper_6dof_DW.IC_FirstOutputTime_k) {
      hopper_6dof_DW.IC_FirstOutputTime_k = false;

      /* InitialCondition: '<S43>/IC' */
      hopper_6dof_DW.IC[0] = 0.0;
      hopper_6dof_DW.IC[1] = 0.0;
      hopper_6dof_DW.IC[2] = 0.0;
    } else {
      /* InitialCondition: '<S43>/IC' incorporates:
       *  Constant: '<S81>/Zero3'
       */
      hopper_6dof_DW.IC[0] = 0.0;
      hopper_6dof_DW.IC[1] = 0.0;
      hopper_6dof_DW.IC[2] = 0.0;
    }

    /* End of InitialCondition: '<S43>/IC' */

    /* InitialCondition: '<S43>/IC1' */
    if (hopper_6dof_DW.IC1_FirstOutputTime) {
      hopper_6dof_DW.IC1_FirstOutputTime = false;

      /* InitialCondition: '<S43>/IC1' */
      hopper_6dof_DW.IC1[0] = 0.0;
      hopper_6dof_DW.IC1[1] = 0.0;
      hopper_6dof_DW.IC1[2] = 0.0;
    } else {
      /* InitialCondition: '<S43>/IC1' incorporates:
       *  Constant: '<S81>/Zero4'
       */
      hopper_6dof_DW.IC1[0] = 0.0;
      hopper_6dof_DW.IC1[1] = 0.0;
      hopper_6dof_DW.IC1[2] = 0.0;
    }

    /* End of InitialCondition: '<S43>/IC1' */

    /* InitialCondition: '<S43>/IC3' */
    if (hopper_6dof_DW.IC3_FirstOutputTime) {
      hopper_6dof_DW.IC3_FirstOutputTime = false;

      /* InitialCondition: '<S43>/IC3' */
      hopper_6dof_DW.IC3[0] = 0.0;
      hopper_6dof_DW.IC3[1] = 0.0;
      hopper_6dof_DW.IC3[2] = 0.0;
    } else {
      /* InitialCondition: '<S43>/IC3' incorporates:
       *  Constant: '<S81>/Zero6'
       */
      hopper_6dof_DW.IC3[0] = 0.0;
      hopper_6dof_DW.IC3[1] = 0.0;
      hopper_6dof_DW.IC3[2] = 0.0;
    }

    /* End of InitialCondition: '<S43>/IC3' */

    /* MATLAB Function: '<S43>/Ox_Slosh_Inertia' incorporates:
     *  Constant: '<S43>/r_ox_tank'
     *  Sum: '<S43>/Sum6'
     */
    rtb_Sum1_idx_2 = hopper_6dof_DW.IC[0] + 1.4834140000000002;

    /* Product: '<S43>/Product10' */
    rtb_Sum1_idx_0 = hopper_6dof_DW.IC1[0];

    /* Product: '<S43>/Product6' */
    rtb_Sum1_idx_1 = hopper_6dof_DW.IC1[1];

    /* Product: '<S43>/Product7' */
    rtb_Sum1_idx_3 = hopper_6dof_DW.IC1[2];

    /* Product: '<S43>/Product11' */
    IC3 = hopper_6dof_DW.IC3[0];

    /* Product: '<S43>/Product12' */
    IC3_0 = hopper_6dof_DW.IC3[1];

    /* Product: '<S43>/Product13' */
    IC3_1 = hopper_6dof_DW.IC3[2];
    for (i_0 = 0; i_0 < 9; i_0++) {
      /* MATLAB Function: '<S43>/Ox_Slosh_Inertia' */
      rtb_I_m_ox_0 = 0.0 * rtb_Sum1_idx_2;

      /* Product: '<S43>/Product10' */
      rtb_Product10[i_0] = rtb_Sum1_idx_0 * rtb_I_m_ox_0;

      /* Product: '<S43>/Product11' */
      rtb_Product11[i_0] = IC3 * 0.0;

      /* Product: '<S43>/Product12' */
      rtb_Product12[i_0] = IC3_0 * 0.0;

      /* Product: '<S43>/Product13' */
      rtb_Product13[i_0] = IC3_1 * 0.0;

      /* Product: '<S43>/Product6' incorporates:
       *  Product: '<S43>/Product10'
       */
      rtb_Product6_i[i_0] = rtb_Sum1_idx_1 * rtb_I_m_ox_0;

      /* Product: '<S43>/Product7' incorporates:
       *  Product: '<S43>/Product10'
       */
      rtb_Product7_g[i_0] = rtb_Sum1_idx_3 * rtb_I_m_ox_0;
    }
  }

  /* TransportDelay: '<S43>/Transport Delay1' incorporates:
   *  Reshape: '<S80>/Reshape'
   */
  for (i_0 = 0; i_0 < 9; i_0++) {
    stamp[i_0] = rt_TDelayInterpolate(rtb_Sum3_i_tmp_tmp - 0.01,
      hopper_6dof_DW.TransportDelay1_RWORK_a[0], (double *)
      hopper_6dof_DW.TransportDelay1_PWORK_f[i_0],
      hopper_6dof_DW.TransportDelay1_IWORK_c[i_0 + 27],
      &hopper_6dof_DW.TransportDelay1_IWORK_c[i_0 + 18],
      hopper_6dof_DW.TransportDelay1_IWORK_c[i_0],
      hopper_6dof_DW.TransportDelay1_IWORK_c[i_0 + 9], 0.0, true,
      rtmIsMinorTimeStep(hopper_6dof_M) && (((double *)
      hopper_6dof_DW.TransportDelay1_PWORK_f[0])
      [hopper_6dof_DW.TransportDelay1_IWORK_c[9] +
      hopper_6dof_DW.TransportDelay1_IWORK_c[27]] == rtb_Sum3_i_tmp_tmp));
  }

  /* End of TransportDelay: '<S43>/Transport Delay1' */

  /* Sum: '<S43>/Sum' incorporates:
   *  Constant: '<S57>/Zero1'
   *  Constant: '<S57>/Zero2'
   *  Lookup_n-D: '<S43>/dcg_dMfu'
   *  Lookup_n-D: '<S43>/dcg_dMox'
   *  Product: '<S43>/Product'
   *  Product: '<S43>/Product1'
   *  Saturate: '<S43>/Saturation2'
   *  Saturate: '<S43>/Saturation3'
   */
  hopper_6dof_DW.Sum = look2_binlxpw(rtb_Sum2_n, rtb_Product4,
    hopper_6dof_ConstP.pooled24, hopper_6dof_ConstP.pooled24,
    hopper_6dof_ConstP.dcg_dMfu_tableData, hopper_6dof_ConstP.pooled30, 100U) *
    0.0 + look2_binlxpw(rtb_Sum2_n, rtb_Product4, hopper_6dof_ConstP.pooled24,
                        hopper_6dof_ConstP.pooled24,
                        hopper_6dof_ConstP.dcg_dMox_tableData,
                        hopper_6dof_ConstP.pooled30, 100U) * 0.0;
  for (i_0 = 0; i_0 < 9; i_0++) {
    /* Sum: '<S43>/Sum11' incorporates:
     *  Constant: '<S43>/Constant1'
     *  Integrator: '<S43>/Integrator1'
     *  Reshape: '<S80>/Reshape'
     *  Sum: '<S43>/Sum2'
     */
    hopper_6dof_DW.Sum11[i_0] = (hopper_6dof_ConstP.Constant1_Value[i_0] -
      hopper_6dof_X.Integrator1_CSTATE_g[i_0]) + stamp[i_0];
    if (tmp) {
      /* Sum: '<S43>/Sum16' incorporates:
       *  Product: '<S43>/Product10'
       *  Product: '<S43>/Product11'
       *  Product: '<S43>/Product12'
       *  Product: '<S43>/Product13'
       *  Product: '<S43>/Product6'
       *  Product: '<S43>/Product7'
       *  Sum: '<S43>/Sum12'
       *  Sum: '<S43>/Sum13'
       *  Sum: '<S43>/Sum14'
       *  Sum: '<S43>/Sum15'
       */
      hopper_6dof_DW.Sum16[i_0] = ((rtb_Product10[i_0] + rtb_Product6_i[i_0]) +
        rtb_Product7_g[i_0]) + ((rtb_Product11[i_0] + rtb_Product12[i_0]) +
        rtb_Product13[i_0]);
    }
  }

  /* Math: '<S73>/Transpose' incorporates:
   *  EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)'
   *  Reshape: '<S80>/Reshape'
   */
  for (k = 0; k < 3; k++) {
    stamp[3 * k] = hopper_6dof_DW.uDOFQuaternion_o5[k];
    stamp[3 * k + 1] = hopper_6dof_DW.uDOFQuaternion_o5[k + 3];
    stamp[3 * k + 2] = hopper_6dof_DW.uDOFQuaternion_o5[k + 6];
  }

  /* End of Math: '<S73>/Transpose' */

  /* Reshape: '<S75>/Reshape' incorporates:
   *  MATLAB Function: '<S75>/MATLAB Function'
   */
  rtb_Sum3_i_tmp_tmp = hopper_6dof_DW.uDOFQuaternion_o7[0];
  rtb_Sum2_n = hopper_6dof_DW.uDOFQuaternion_o7[1];
  rtb_Product4 = hopper_6dof_DW.uDOFQuaternion_o7[2];

  /* MATLAB Function: '<S75>/MATLAB Function' incorporates:
   *  Assignment: '<S73>/Assignment'
   *  Reshape: '<S75>/Reshape'
   */
  for (k = 0; k < 4; k++) {
    rtb_ArrayVectorAdd[3 * k] = rtb_Sum3_i_tmp_tmp;
    rtb_ArrayVectorAdd[3 * k + 1] = rtb_Sum2_n;
    rtb_ArrayVectorAdd[3 * k + 2] = rtb_Product4;
  }

  for (k = 0; k <= 9; k += 3) {
    for (rtb_BernoulliBinaryGenerator = k + 1; rtb_BernoulliBinaryGenerator <= k
         + 1; rtb_BernoulliBinaryGenerator++) {
      rtb_Sum3_i_tmp_tmp = rtb_ArrayVectorAdd[rtb_BernoulliBinaryGenerator];
      rtb_Product4 = rtb_ArrayVectorAdd[rtb_BernoulliBinaryGenerator + 1];

      /* Assignment: '<S73>/Assignment' */
      rtb_Sum2_n = hopper_6dof_ConstB.Assignment[rtb_BernoulliBinaryGenerator +
        1];
      rtb_Sum1_idx_0 =
        hopper_6dof_ConstB.Assignment[rtb_BernoulliBinaryGenerator];
      rtb_y_c[rtb_BernoulliBinaryGenerator - 1] = rtb_Sum3_i_tmp_tmp *
        rtb_Sum2_n - rtb_Product4 * rtb_Sum1_idx_0;
      rtb_Sum1_idx_2 = rtb_ArrayVectorAdd[rtb_BernoulliBinaryGenerator - 1];

      /* Assignment: '<S73>/Assignment' */
      rtb_Sum1_idx_1 =
        hopper_6dof_ConstB.Assignment[rtb_BernoulliBinaryGenerator - 1];
      rtb_y_c[rtb_BernoulliBinaryGenerator] = rtb_Product4 * rtb_Sum1_idx_1 -
        rtb_Sum1_idx_2 * rtb_Sum2_n;
      rtb_y_c[rtb_BernoulliBinaryGenerator + 1] = rtb_Sum1_idx_2 *
        rtb_Sum1_idx_0 - rtb_Sum3_i_tmp_tmp * rtb_Sum1_idx_1;
    }
  }

  /* Sum: '<S76>/Sum1' */
  rtb_Sum1_idx_0 = rtb_Ground_Force_Cutoff[2];
  for (i_0 = 0; i_0 < 4; i_0++) {
    /* Product: '<S75>/Product' incorporates:
     *  S-Function (sdspdmult2): '<S75>/Array-Vector Add'
     */
    rtb_Sum3_i_tmp_tmp = 0.0;
    rtb_Product4 = 0.0;
    rtb_Sum1_idx_2 = 0.0;

    /* Product: '<S76>/Matrix Multiply1' */
    rtb_Sum1_idx_1 = 0.0;
    for (k = 0; k < 3; k++) {
      /* Product: '<S75>/Product' incorporates:
       *  Product: '<S76>/Matrix Multiply1'
       *  Reshape: '<S80>/Reshape'
       *  S-Function (sdspdmult2): '<S75>/Array-Vector Add'
       */
      rtb_BernoulliBinaryGenerator = 3 * i_0 + k;
      rtb_Sum2_n = rtb_y_c[rtb_BernoulliBinaryGenerator];
      rtb_Sum3_i_tmp_tmp += stamp[3 * k] * rtb_Sum2_n;
      rtb_Product4 += stamp[3 * k + 1] * rtb_Sum2_n;
      rtb_Sum1_idx_3 = stamp[3 * k + 2];
      rtb_Sum1_idx_2 += rtb_Sum1_idx_3 * rtb_Sum2_n;

      /* Product: '<S76>/Matrix Multiply1' incorporates:
       *  Assignment: '<S73>/Assignment'
       */
      rtb_Sum1_idx_1 += rtb_Sum1_idx_3 *
        hopper_6dof_ConstB.Assignment[rtb_BernoulliBinaryGenerator];
    }

    /* S-Function (sdspdmult2): '<S75>/Array-Vector Add' incorporates:
     *  Product: '<S75>/Product'
     */
    rtb_Sum3_i_tmp_tmp += hopper_6dof_DW.uDOFQuaternion_o1[0];
    rtb_Product4 += hopper_6dof_DW.uDOFQuaternion_o1[1];

    /* S-Function (sdsp2norm2): '<S74>/Normalization' incorporates:
     *  Selector: '<S74>/Pick X&Y'
     *
     * Block description for '<S74>/Normalization':
     *  u / (|u| + IN.legs.friction_v0): Coulomb friction above v0, viscous
     *  below it (was 1e-10: full mu N in a random direction at rest)
     */
    rtb_Sum2_n = 1.0 / (sqrt(rtb_Sum3_i_tmp_tmp * rtb_Sum3_i_tmp_tmp +
      rtb_Product4 * rtb_Product4) + 0.1);

    /* Sum: '<S76>/Sum1' incorporates:
     *  Product: '<S76>/Matrix Multiply1'
     *  Selector: '<S76>/Selector'
     */
    rtb_Sum1_idx_1 += rtb_Sum1_idx_0;

    /* Saturate: '<S74>/Saturation' incorporates:
     *  Constant: '<S74>/k'
     *  DataTypeConversion: '<S74>/Cast To Double'
     *  Product: '<S74>/Product'
     *  Product: '<S74>/Product2'
     *  Product: '<S75>/Product'
     *  S-Function (sdspdmult2): '<S75>/Array-Vector Add'
     *  Sum: '<S74>/Sum'
     *  Sum: '<S76>/Sum1'
     */
    rtb_Sum1_idx_2 = (rtb_Sum1_idx_2 + hopper_6dof_DW.uDOFQuaternion_o1[2]) *
      hopper_6dof_ConstB.Product1 + rtb_Sum1_idx_1 * 2.186514357649803E+6;
    if (rtb_Sum1_idx_2 <= 0.0) {
      rtb_Sum1_idx_2 = 0.0;
    }

    /* End of Saturate: '<S74>/Saturation' */

    /* Concatenate: '<S74>/Matrix Concatenate' incorporates:
     *  DataTypeConversion: '<S74>/Cast To Double'
     *  Gain: '<S74>/Gain'
     *  Gain: '<S74>/Gain1'
     *  Gain: '<S74>/mu'
     *  S-Function (sdsp2norm2): '<S74>/Normalization'
     *  S-Function (sdspdmult2): '<S74>/Array-Vector Multiply'
     *  S-Function (sdspdmult2): '<S74>/Array-Vector Multiply1'
     *  Selector: '<S74>/Pick X&Y'
     *
     * Block description for '<S74>/Normalization':
     *  u / (|u| + IN.legs.friction_v0): Coulomb friction above v0, viscous
     *  below it (was 1e-10: full mu N in a random direction at rest)
     */
    rtb_ArrayVectorAdd[3 * i_0] = -(rtb_Sum3_i_tmp_tmp * rtb_Sum2_n *
      rtb_Sum1_idx_2 * 0.6);
    rtb_ArrayVectorAdd[3 * i_0 + 1] = -(rtb_Product4 * rtb_Sum2_n *
      rtb_Sum1_idx_2 * 0.6);
    rtb_ArrayVectorAdd[3 * i_0 + 2] = -rtb_Sum1_idx_2;

    /* DataTypeConversion: '<S74>/Cast To Double' incorporates:
     *  Constant: '<S78>/Constant'
     *  RelationalOperator: '<S78>/Compare'
     *  Sum: '<S76>/Sum1'
     */
    rtb_Select_Command[i_0] = (rtb_Sum1_idx_1 >= 0.0);
  }

  for (k = 0; k < 4; k++) {
    /* S-Function (sdspdmult2): '<S74>/Array-Vector Multiply' incorporates:
     *  DataTypeConversion: '<S74>/Cast To Double'
     */
    rtb_BernoulliBinaryGenerator = (int32_t)rtb_Select_Command[k];
    rtb_ArrayVectorAdd[k * 3] *= (double)rtb_BernoulliBinaryGenerator;

    /* Product: '<S73>/Matrix Multiply4' incorporates:
     *  S-Function (sdspdmult2): '<S74>/Array-Vector Multiply'
     */
    rtb_y_c[3 * k] = 0.0;
    i_0 = k * 3 + 1;

    /* S-Function (sdspdmult2): '<S74>/Array-Vector Multiply' incorporates:
     *  DataTypeConversion: '<S74>/Cast To Double'
     */
    rtb_ArrayVectorAdd[i_0] *= (double)rtb_BernoulliBinaryGenerator;

    /* Product: '<S73>/Matrix Multiply4' incorporates:
     *  S-Function (sdspdmult2): '<S74>/Array-Vector Multiply'
     */
    rtb_y_c[i_0] = 0.0;
    i_0 = k * 3 + 2;

    /* S-Function (sdspdmult2): '<S74>/Array-Vector Multiply' incorporates:
     *  DataTypeConversion: '<S74>/Cast To Double'
     */
    rtb_ArrayVectorAdd[i_0] *= (double)rtb_BernoulliBinaryGenerator;

    /* Product: '<S73>/Matrix Multiply4' */
    rtb_y_c[i_0] = 0.0;
  }

  /* Product: '<S73>/Matrix Multiply4' incorporates:
   *  EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)'
   *  S-Function (sdspdmult2): '<S74>/Array-Vector Multiply'
   */
  for (k = 0; k < 4; k++) {
    rtb_Sum3_i_tmp_tmp = rtb_y_c[3 * k];
    i_0 = 3 * k + 1;
    rtb_Product4 = rtb_y_c[i_0];
    rtb_y_i_tmp = 3 * k + 2;
    rtb_Sum1_idx_2 = rtb_y_c[rtb_y_i_tmp];
    for (rtb_BernoulliBinaryGenerator = 0; rtb_BernoulliBinaryGenerator < 3;
         rtb_BernoulliBinaryGenerator++) {
      rtb_Sum2_n = rtb_ArrayVectorAdd[3 * k + rtb_BernoulliBinaryGenerator];
      rtb_Sum3_i_tmp_tmp += hopper_6dof_DW.uDOFQuaternion_o5[3 *
        rtb_BernoulliBinaryGenerator] * rtb_Sum2_n;
      rtb_Product4 += hopper_6dof_DW.uDOFQuaternion_o5[3 *
        rtb_BernoulliBinaryGenerator + 1] * rtb_Sum2_n;
      rtb_Sum1_idx_2 += hopper_6dof_DW.uDOFQuaternion_o5[3 *
        rtb_BernoulliBinaryGenerator + 2] * rtb_Sum2_n;
    }

    rtb_y_c[rtb_y_i_tmp] = rtb_Sum1_idx_2;
    rtb_y_c[i_0] = rtb_Product4;
    rtb_y_c[3 * k] = rtb_Sum3_i_tmp_tmp;
  }

  /* MATLAB Function: '<S73>/MATLAB Function' incorporates:
   *  Assignment: '<S73>/Assignment'
   *  Product: '<S73>/Matrix Multiply4'
   */
  for (k = 0; k <= 9; k += 3) {
    for (rtb_BernoulliBinaryGenerator = k + 1; rtb_BernoulliBinaryGenerator <= k
         + 1; rtb_BernoulliBinaryGenerator++) {
      /* Assignment: '<S73>/Assignment' */
      rtb_Sum2_n = hopper_6dof_ConstB.Assignment[rtb_BernoulliBinaryGenerator];
      rtb_Sum1_idx_0 =
        hopper_6dof_ConstB.Assignment[rtb_BernoulliBinaryGenerator + 1];

      /* Product: '<S73>/Matrix Multiply4' */
      rtb_Sum3_i_tmp_tmp = rtb_y_c[rtb_BernoulliBinaryGenerator + 1];
      rtb_Product4 = rtb_y_c[rtb_BernoulliBinaryGenerator];
      rtb_ArrayVectorAdd[rtb_BernoulliBinaryGenerator - 1] = rtb_Sum2_n *
        rtb_Sum3_i_tmp_tmp - rtb_Sum1_idx_0 * rtb_Product4;

      /* Assignment: '<S73>/Assignment' incorporates:
       *  Product: '<S73>/Matrix Multiply4'
       */
      rtb_Sum1_idx_1 =
        hopper_6dof_ConstB.Assignment[rtb_BernoulliBinaryGenerator - 1];

      /* Product: '<S73>/Matrix Multiply4' */
      rtb_Sum1_idx_2 = rtb_y_c[rtb_BernoulliBinaryGenerator - 1];
      rtb_ArrayVectorAdd[rtb_BernoulliBinaryGenerator] = rtb_Sum1_idx_0 *
        rtb_Sum1_idx_2 - rtb_Sum1_idx_1 * rtb_Sum3_i_tmp_tmp;
      rtb_ArrayVectorAdd[rtb_BernoulliBinaryGenerator + 1] = rtb_Sum1_idx_1 *
        rtb_Product4 - rtb_Sum2_n * rtb_Sum1_idx_2;
    }
  }

  /* End of MATLAB Function: '<S73>/MATLAB Function' */
  for (k = 0; k < 3; k++) {
    /* Sum: '<S73>/Sum of Elements1' incorporates:
     *  Product: '<S73>/Matrix Multiply4'
     *  Switch: '<S7>/Ground_Force_Cutoff'
     */
    rtb_Ground_Force_Cutoff[k] = ((rtb_y_c[k + 3] + rtb_y_c[k]) + rtb_y_c[k + 6])
      + rtb_y_c[k + 9];

    /* Sum: '<S73>/Sum of Elements' incorporates:
     *  Switch: '<S7>/Ground_Moment_Cutoff'
     */
    rtb_Sum6_p[k] = ((rtb_ArrayVectorAdd[k + 3] + rtb_ArrayVectorAdd[k]) +
                     rtb_ArrayVectorAdd[k + 6]) + rtb_ArrayVectorAdd[k + 9];
  }

  if (tmp) {
    /* Assertion: '<S69>/Assertion' incorporates:
     *  EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)'
     *  Product: '<S80>/Product'
     *  Product: '<S80>/Product1'
     *  Product: '<S80>/Product2'
     *  Product: '<S80>/Product3'
     *  Product: '<S80>/Product4'
     *  Product: '<S80>/Product5'
     *  Reshape: '<S80>/Reshape'
     *  Sum: '<S80>/Sum'
     */
    utAssert(((((hopper_6dof_DW.uDOFQuaternion_o5[0] *
                 hopper_6dof_DW.uDOFQuaternion_o5[4] *
                 hopper_6dof_DW.uDOFQuaternion_o5[8] -
                 hopper_6dof_DW.uDOFQuaternion_o5[0] *
                 hopper_6dof_DW.uDOFQuaternion_o5[5] *
                 hopper_6dof_DW.uDOFQuaternion_o5[7]) -
                hopper_6dof_DW.uDOFQuaternion_o5[1] *
                hopper_6dof_DW.uDOFQuaternion_o5[3] *
                hopper_6dof_DW.uDOFQuaternion_o5[8]) +
               hopper_6dof_DW.uDOFQuaternion_o5[2] *
               hopper_6dof_DW.uDOFQuaternion_o5[3] *
               hopper_6dof_DW.uDOFQuaternion_o5[7]) +
              hopper_6dof_DW.uDOFQuaternion_o5[1] *
              hopper_6dof_DW.uDOFQuaternion_o5[5] *
              hopper_6dof_DW.uDOFQuaternion_o5[6]) -
             hopper_6dof_DW.uDOFQuaternion_o5[2] *
             hopper_6dof_DW.uDOFQuaternion_o5[4] *
             hopper_6dof_DW.uDOFQuaternion_o5[6] != 0.0);
  }

  /* Switch: '<S7>/Pad_Moment_Lock' incorporates:
   *  Constant: '<S7>/Pad_Moment_Zero'
   *  Product: '<S10>/Element Product'
   *  Saturate: '<S11>/Saturation1'
   *  Sum: '<S10>/Sum'
   *  Sum: '<S8>/Sum4'
   */
  if (rtb_Off_Pad) {
    /* Gain: '<S8>/Gain3' incorporates:
     *  Constant: '<S43>/Initial Engine CG'
     *  Gain: '<S8>/Gain2'
     *  Gain: '<S8>/Gain4'
     *  Sum: '<S43>/Sum9'
     *  Sum: '<S8>/Sum'
     *
     * Block description for '<S43>/Sum9':
     *  Gimballed engine CG = engine CG + small-angle rotation of (engine -
     *  mount) about the mount. Lies on the thrust line.
     */
    rtb_MatrixMultiply_idx_0 = -(-(rtb_MatrixMultiply_idx_0 + 0.08) -
      (-Sum10_idx_0));
    rtb_MatrixMultiply_idx_1 = -(rtb_MatrixMultiply_idx_1 - Sum10_idx_1);
    rtb_MatrixMultiply_idx_2 = -(rtb_MatrixMultiply_idx_2 - Sum10_idx_2);

    /* Sum: '<S10>/Sum' incorporates:
     *  Product: '<S10>/Element Product'
     */
    Sum10_idx_1 = rtb_MatrixMultiply_idx_2 * Sum13 - rtb_MatrixMultiply_idx_0 *
      rtb_Sum5;
    Sum10_idx_2 = rtb_MatrixMultiply_idx_0 * rtb_Sum8 - rtb_MatrixMultiply_idx_1
      * Sum13;

    /* Saturate: '<S11>/Saturation1' */
    if (hopper_6dof_DW.RateLimiter > 1.7271999999999998) {
      rtb_Sum2_n = 1.7271999999999998;
    } else if (hopper_6dof_DW.RateLimiter < -1.7271999999999998) {
      rtb_Sum2_n = -1.7271999999999998;
    } else {
      rtb_Sum2_n = hopper_6dof_DW.RateLimiter;
    }

    rtb_MatrixMultiply_idx_0 = (rtb_MatrixMultiply_idx_1 * rtb_Sum5 -
      rtb_MatrixMultiply_idx_2 * rtb_Sum8) + rtb_Sum2_n;
    rtb_MatrixMultiply_idx_1 = Sum10_idx_1;
    rtb_MatrixMultiply_idx_2 = Sum10_idx_2;
  } else {
    rtb_MatrixMultiply_idx_0 = 0.0;
    rtb_MatrixMultiply_idx_1 = 0.0;
    rtb_MatrixMultiply_idx_2 = 0.0;
  }

  /* End of Switch: '<S7>/Pad_Moment_Lock' */

  /* SignalConversion generated from: '<S2>/MatrixMultiply1' incorporates:
   *  Constant: '<S18>/Constant1'
   */
  uTmp[0] = rtb_Sum3_h;
  uTmp[1] = Sum12;
  uTmp[2] = 0.0;

  /* Sum: '<S7>/Sum5' incorporates:
   *  Constant: '<S81>/Zero2'
   *  Sum: '<S7>/Sum3'
   */
  rtb_Sum6_p[0] += rtb_MatrixMultiply_idx_0;

  /* Product: '<S2>/MatrixMultiply1' */
  rtb_MatrixMultiply_idx_0 = 0.0;

  /* Sum: '<S7>/Sum5' incorporates:
   *  Constant: '<S81>/Zero2'
   *  Sum: '<S7>/Sum3'
   */
  rtb_Sum6_p[1] += rtb_MatrixMultiply_idx_1;

  /* Product: '<S2>/MatrixMultiply1' */
  rtb_MatrixMultiply_idx_1 = 0.0;

  /* Sum: '<S7>/Sum5' incorporates:
   *  Constant: '<S81>/Zero2'
   *  Sum: '<S7>/Sum3'
   */
  rtb_Sum6_p[2] += rtb_MatrixMultiply_idx_2;

  /* Product: '<S2>/MatrixMultiply1' */
  rtb_MatrixMultiply_idx_2 = 0.0;

  /* MATLAB Function: '<S18>/Wind_Moment' incorporates:
   *  SignalConversion generated from: '<S22>/ SFunction '
   */
  Sum10[0] = Warmup_Accel_Model[1] * 0.0 - Sum12 * Warmup_Accel_Model[2];
  Sum10[1] = rtb_Sum3_h * Warmup_Accel_Model[2] - Warmup_Accel_Model[0] * 0.0;
  Sum10[2] = Warmup_Accel_Model[0] * Sum12 - rtb_Sum3_h * Warmup_Accel_Model[1];

  /* Product: '<S2>/MatrixMultiply2' */
  rtb_Sum3_i_tmp_tmp = 0.0;
  Sum10_idx_0 = 0.0;
  Sum10_idx_1 = 0.0;
  for (k = 0; k < 3; k++) {
    /* Product: '<S2>/MatrixMultiply1' incorporates:
     *  EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)'
     */
    rtb_Sum2_n = uTmp[k];
    Sum10_idx_2 = hopper_6dof_DW.uDOFQuaternion_o5[3 * k];
    rtb_MatrixMultiply_idx_0 += Sum10_idx_2 * rtb_Sum2_n;
    rtb_Sum3_h = hopper_6dof_DW.uDOFQuaternion_o5[3 * k + 1];
    rtb_MatrixMultiply_idx_1 += rtb_Sum3_h * rtb_Sum2_n;
    Sum12 = hopper_6dof_DW.uDOFQuaternion_o5[3 * k + 2];
    rtb_MatrixMultiply_idx_2 += Sum12 * rtb_Sum2_n;

    /* Product: '<S2>/MatrixMultiply2' */
    rtb_Sum2_n = Sum10[k];
    rtb_Sum3_i_tmp_tmp += Sum10_idx_2 * rtb_Sum2_n;
    Sum10_idx_0 += rtb_Sum3_h * rtb_Sum2_n;
    Sum10_idx_1 += Sum12 * rtb_Sum2_n;
  }

  /* Sum: '<S7>/Sum8' incorporates:
   *  Product: '<S1>/Product'
   *  Sum: '<S7>/Sum4'
   *  Sum: '<S8>/Sum1'
   *  Sum: '<S8>/Sum2'
   *  Sum: '<S8>/Sum3'
   *  Switch: '<S7>/Ground_Force_Cutoff'
   */
  hopper_6dof_DW.Sum8[0] = ((rtb_MatrixMultiply_d_idx_0 *
    hopper_6dof_DW.Saturation1 + Sum13) + rtb_Ground_Force_Cutoff[0]) +
    rtb_MatrixMultiply_idx_0;
  hopper_6dof_DW.Sum8[1] = ((rtb_MatrixMultiply_d_idx_1 *
    hopper_6dof_DW.Saturation1 + rtb_Sum8) + rtb_Ground_Force_Cutoff[1]) +
    rtb_MatrixMultiply_idx_1;
  hopper_6dof_DW.Sum8[2] = ((rtb_MatrixMultiply_d_idx_2 *
    hopper_6dof_DW.Saturation1 + rtb_Sum5) + rtb_Ground_Force_Cutoff[2]) +
    rtb_MatrixMultiply_idx_2;

  /* Sum: '<S7>/Sum9' incorporates:
   *  Sum: '<S7>/Sum7'
   */
  hopper_6dof_DW.Sum9[0] = (rtb_Sum6_p[0] + hopper_6dof_DW.Product1) +
    rtb_Sum3_i_tmp_tmp;
  hopper_6dof_DW.Sum9[1] = rtb_Sum6_p[1] + Sum10_idx_0;
  hopper_6dof_DW.Sum9[2] = rtb_Sum6_p[2] + Sum10_idx_1;
}

/* Model update function */
void hopper_6dof_update(void)
{
  double tmp;
  int TransportDelay1_IWORK_c;
  int TransportDelay1_IWORK_c_0;
  int TransportDelay1_IWORK_c_1;
  int32_t iU;

  /* Update for TransportDelay: '<S8>/Transport Delay2' incorporates:
   *  TransportDelay: '<S17>/Transport Delay'
   *  TransportDelay: '<S17>/Transport Delay1'
   *  TransportDelay: '<S1>/Transport Delay2'
   *  TransportDelay: '<S43>/Transport Delay1'
   *  TransportDelay: '<S8>/Transport Delay3'
   */
  if (hopper_6dof_DW.TransportDelay2_IWORK[1] <
      hopper_6dof_DW.TransportDelay2_IWORK[3] - 1) {
    hopper_6dof_DW.TransportDelay2_IWORK[1]++;
  } else {
    hopper_6dof_DW.TransportDelay2_IWORK[1] = 0;
  }

  if (hopper_6dof_DW.TransportDelay2_IWORK[0] ==
      hopper_6dof_DW.TransportDelay2_IWORK[1]) {
    if (hopper_6dof_DW.TransportDelay2_IWORK[0] <
        hopper_6dof_DW.TransportDelay2_IWORK[3] - 1) {
      hopper_6dof_DW.TransportDelay2_IWORK[0]++;
    } else {
      hopper_6dof_DW.TransportDelay2_IWORK[0] = 0;
    }
  }

  ((double *)hopper_6dof_DW.TransportDelay2_PWORK[0])
    [hopper_6dof_DW.TransportDelay2_IWORK[1]] = hopper_6dof_DW.Product3;
  tmp = hopper_6dof_M->Timing.t[0];
  ((double *)hopper_6dof_DW.TransportDelay2_PWORK[0])
    [hopper_6dof_DW.TransportDelay2_IWORK[1] +
    hopper_6dof_DW.TransportDelay2_IWORK[3]] = tmp;

  /* End of Update for TransportDelay: '<S8>/Transport Delay2' */

  /* Update for TransportDelay: '<S8>/Transport Delay3' */
  if (hopper_6dof_DW.TransportDelay3_IWORK[1] <
      hopper_6dof_DW.TransportDelay3_IWORK[3] - 1) {
    hopper_6dof_DW.TransportDelay3_IWORK[1]++;
  } else {
    hopper_6dof_DW.TransportDelay3_IWORK[1] = 0;
  }

  if (hopper_6dof_DW.TransportDelay3_IWORK[0] ==
      hopper_6dof_DW.TransportDelay3_IWORK[1]) {
    if (hopper_6dof_DW.TransportDelay3_IWORK[0] <
        hopper_6dof_DW.TransportDelay3_IWORK[3] - 1) {
      hopper_6dof_DW.TransportDelay3_IWORK[0]++;
    } else {
      hopper_6dof_DW.TransportDelay3_IWORK[0] = 0;
    }
  }

  ((double *)hopper_6dof_DW.TransportDelay3_PWORK[0])
    [hopper_6dof_DW.TransportDelay3_IWORK[1]] = hopper_6dof_DW.Product4;
  ((double *)hopper_6dof_DW.TransportDelay3_PWORK[0])
    [hopper_6dof_DW.TransportDelay3_IWORK[1] +
    hopper_6dof_DW.TransportDelay3_IWORK[3]] = tmp;
  if (rtmIsMajorTimeStep(hopper_6dof_M) &&
      hopper_6dof_M->Timing.TaskCounters.TID[2] == 0) {
    /* Update for RandomNumber: '<S65>/Sensor_Noise' */
    for (iU = 0; iU < 26; iU++) {
      hopper_6dof_DW.NextOutput[iU] = rt_nrand_Upu32_Yd_f_pw_snf
        (&hopper_6dof_DW.RandSeed[iU]);
    }

    /* End of Update for RandomNumber: '<S65>/Sensor_Noise' */
  }

  if (rtmIsMajorTimeStep(hopper_6dof_M) &&
      hopper_6dof_M->Timing.TaskCounters.TID[1] == 0) {
    /* Update for UnitDelay: '<S7>/Unit Delay' incorporates:
     *  Sum: '<S7>/Sum8'
     */
    hopper_6dof_DW.UnitDelay_DSTATE[0] = hopper_6dof_DW.Sum8[0];
    hopper_6dof_DW.UnitDelay_DSTATE[1] = hopper_6dof_DW.Sum8[1];
    hopper_6dof_DW.UnitDelay_DSTATE[2] = hopper_6dof_DW.Sum8[2];

    /* Update for Memory: '<S7>/Airborne_Latch_Memory' */
    hopper_6dof_DW.Airborne_Latch_Memory_PreviousI =
      hopper_6dof_DW.Airborne_Latch;

    /* Update for Memory: '<S42>/Airborne_Latch_Memory' */
    hopper_6dof_DW.Airborne_Latch_Memory_Previou_l =
      hopper_6dof_DW.Airborne_Latch_a;
  }

  /* Update for TransportDelay: '<S1>/Transport Delay2' */
  if (hopper_6dof_DW.TransportDelay2_IWORK_l[1] <
      hopper_6dof_DW.TransportDelay2_IWORK_l[3] - 1) {
    hopper_6dof_DW.TransportDelay2_IWORK_l[1]++;
  } else {
    hopper_6dof_DW.TransportDelay2_IWORK_l[1] = 0;
  }

  if (hopper_6dof_DW.TransportDelay2_IWORK_l[0] ==
      hopper_6dof_DW.TransportDelay2_IWORK_l[1]) {
    if (hopper_6dof_DW.TransportDelay2_IWORK_l[0] <
        hopper_6dof_DW.TransportDelay2_IWORK_l[3] - 1) {
      hopper_6dof_DW.TransportDelay2_IWORK_l[0]++;
    } else {
      hopper_6dof_DW.TransportDelay2_IWORK_l[0] = 0;
    }
  }

  ((double *)hopper_6dof_DW.TransportDelay2_PWORK_p[0])
    [hopper_6dof_DW.TransportDelay2_IWORK_l[1]] = hopper_6dof_DW.RateLimiter1_l;
  ((double *)hopper_6dof_DW.TransportDelay2_PWORK_p[0])
    [hopper_6dof_DW.TransportDelay2_IWORK_l[1] +
    hopper_6dof_DW.TransportDelay2_IWORK_l[3]] = tmp;

  /* Update for RateLimiter: '<S11>/Rate Limiter' incorporates:
   *  RateLimiter: '<S17>/Rate Limiter'
   *  RateLimiter: '<S17>/Rate Limiter1'
   */
  hopper_6dof_DW.PrevY = hopper_6dof_DW.RateLimiter;
  hopper_6dof_DW.LastMajorTime = hopper_6dof_M->Timing.t[0];

  /* Update for TransportDelay: '<S17>/Transport Delay' */
  if (hopper_6dof_DW.TransportDelay_IWORK[1] <
      hopper_6dof_DW.TransportDelay_IWORK[3] - 1) {
    hopper_6dof_DW.TransportDelay_IWORK[1]++;
  } else {
    hopper_6dof_DW.TransportDelay_IWORK[1] = 0;
  }

  if (hopper_6dof_DW.TransportDelay_IWORK[0] ==
      hopper_6dof_DW.TransportDelay_IWORK[1]) {
    if (hopper_6dof_DW.TransportDelay_IWORK[0] <
        hopper_6dof_DW.TransportDelay_IWORK[3] - 1) {
      hopper_6dof_DW.TransportDelay_IWORK[0]++;
    } else {
      hopper_6dof_DW.TransportDelay_IWORK[0] = 0;
    }
  }

  ((double *)hopper_6dof_DW.TransportDelay_PWORK[0])
    [hopper_6dof_DW.TransportDelay_IWORK[1]] = hopper_6dof_DW.Saturation_m;
  ((double *)hopper_6dof_DW.TransportDelay_PWORK[0])
    [hopper_6dof_DW.TransportDelay_IWORK[1] +
    hopper_6dof_DW.TransportDelay_IWORK[3]] = tmp;

  /* Update for RateLimiter: '<S17>/Rate Limiter' */
  hopper_6dof_DW.PrevY_m = hopper_6dof_DW.RateLimiter_l;
  hopper_6dof_DW.LastMajorTime_p = hopper_6dof_DW.LastMajorTime;

  /* Update for TransportDelay: '<S17>/Transport Delay1' */
  if (hopper_6dof_DW.TransportDelay1_IWORK[1] <
      hopper_6dof_DW.TransportDelay1_IWORK[3] - 1) {
    hopper_6dof_DW.TransportDelay1_IWORK[1]++;
  } else {
    hopper_6dof_DW.TransportDelay1_IWORK[1] = 0;
  }

  if (hopper_6dof_DW.TransportDelay1_IWORK[0] ==
      hopper_6dof_DW.TransportDelay1_IWORK[1]) {
    if (hopper_6dof_DW.TransportDelay1_IWORK[0] <
        hopper_6dof_DW.TransportDelay1_IWORK[3] - 1) {
      hopper_6dof_DW.TransportDelay1_IWORK[0]++;
    } else {
      hopper_6dof_DW.TransportDelay1_IWORK[0] = 0;
    }
  }

  ((double *)hopper_6dof_DW.TransportDelay1_PWORK[0])
    [hopper_6dof_DW.TransportDelay1_IWORK[1]] = hopper_6dof_DW.Saturation1_k;
  ((double *)hopper_6dof_DW.TransportDelay1_PWORK[0])
    [hopper_6dof_DW.TransportDelay1_IWORK[1] +
    hopper_6dof_DW.TransportDelay1_IWORK[3]] = tmp;

  /* Update for RateLimiter: '<S17>/Rate Limiter1' */
  hopper_6dof_DW.PrevY_c = hopper_6dof_DW.RateLimiter1;
  hopper_6dof_DW.LastMajorTime_k = hopper_6dof_DW.LastMajorTime;

  /* Update for TransportDelay: '<S43>/Transport Delay1' incorporates:
   *  Sum: '<S43>/Sum16'
   */
  for (iU = 0; iU < 9; iU++) {
    TransportDelay1_IWORK_c = hopper_6dof_DW.TransportDelay1_IWORK_c[iU + 9];
    TransportDelay1_IWORK_c_0 = hopper_6dof_DW.TransportDelay1_IWORK_c[iU + 27];
    if (TransportDelay1_IWORK_c < TransportDelay1_IWORK_c_0 - 1) {
      TransportDelay1_IWORK_c++;
      hopper_6dof_DW.TransportDelay1_IWORK_c[iU + 9] = TransportDelay1_IWORK_c;
    } else {
      TransportDelay1_IWORK_c = 0;
      hopper_6dof_DW.TransportDelay1_IWORK_c[iU + 9] = 0;
    }

    TransportDelay1_IWORK_c_1 = hopper_6dof_DW.TransportDelay1_IWORK_c[iU];
    if (TransportDelay1_IWORK_c == TransportDelay1_IWORK_c_1) {
      if (TransportDelay1_IWORK_c_1 < TransportDelay1_IWORK_c_0 - 1) {
        hopper_6dof_DW.TransportDelay1_IWORK_c[iU] = TransportDelay1_IWORK_c_1 +
          1;
      } else {
        hopper_6dof_DW.TransportDelay1_IWORK_c[iU] = 0;
      }
    }

    ((double *)hopper_6dof_DW.TransportDelay1_PWORK_f[iU])
      [TransportDelay1_IWORK_c] = hopper_6dof_DW.Sum16[iU];
    ((double *)hopper_6dof_DW.TransportDelay1_PWORK_f[iU])
      [TransportDelay1_IWORK_c_0 + TransportDelay1_IWORK_c] = tmp;
  }

  if (rtmIsMajorTimeStep(hopper_6dof_M)) {
    rt_ertODEUpdateContinuousStates(&hopper_6dof_M->solverInfo);
  }

  /* Update absolute time for base rate */
  /* The "clockTick0" counts the number of times the code of this task has
   * been executed. The absolute time is the multiplication of "clockTick0"
   * and "Timing.stepSize0". Size of "clockTick0" ensures timer will not
   * overflow during the application lifespan selected.
   */
  ++hopper_6dof_M->Timing.clockTick0;
  hopper_6dof_M->Timing.t[0] = rtsiGetSolverStopTime(&hopper_6dof_M->solverInfo);

  {
    /* Update absolute timer for sample time: [0.001s, 0.0s] */
    /* The "clockTick1" counts the number of times the code of this task has
     * been executed. The resolution of this integer timer is 0.001, which is the step size
     * of the task. Size of "clockTick1" ensures timer will not overflow during the
     * application lifespan selected.
     */
    hopper_6dof_M->Timing.clockTick1++;
  }

  rate_scheduler();
}

/* Derivatives for root system: '<Root>' */
void hopper_6dof_derivatives(void)
{
  XDot_hopper_6dof_T *_rtXdot;
  double pData_idx_0;
  double pData_idx_0_tmp;
  double pData_idx_1;
  double pData_idx_2;
  double pData_idx_3;
  double uDOFQuaternion_CSTATE_tmp;
  double uDOFQuaternion_CSTATE_tmp_0;
  double uDOFQuaternion_CSTATE_tmp_1;
  double uDOFQuaternion_CSTATE_tmp_2;
  double uDOFQuaternion_CSTATE_tmp_3;
  double uDOFQuaternion_CSTATE_tmp_4;
  double uDOFQuaternion_CSTATE_tmp_5;
  _rtXdot = ((XDot_hopper_6dof_T *) hopper_6dof_M->derivs);

  /* Derivatives for TransferFcn: '<S17>/Transfer Fcn' */
  _rtXdot->TransferFcn_CSTATE[0] = -36.0 * hopper_6dof_X.TransferFcn_CSTATE[0];

  /* Derivatives for TransferFcn: '<S17>/Transfer Fcn1' */
  _rtXdot->TransferFcn1_CSTATE[0] = -36.0 * hopper_6dof_X.TransferFcn1_CSTATE[0];

  /* Derivatives for TransferFcn: '<S17>/Transfer Fcn' */
  _rtXdot->TransferFcn_CSTATE[0] += -1296.0 * hopper_6dof_X.TransferFcn_CSTATE[1];

  /* Derivatives for TransferFcn: '<S17>/Transfer Fcn1' */
  _rtXdot->TransferFcn1_CSTATE[0] += -1296.0 *
    hopper_6dof_X.TransferFcn1_CSTATE[1];

  /* Derivatives for TransferFcn: '<S17>/Transfer Fcn' */
  _rtXdot->TransferFcn_CSTATE[1] = hopper_6dof_X.TransferFcn_CSTATE[0];
  _rtXdot->TransferFcn_CSTATE[0] += hopper_6dof_DW.RateLimiter_l;

  /* Derivatives for TransferFcn: '<S17>/Transfer Fcn1' */
  _rtXdot->TransferFcn1_CSTATE[1] = hopper_6dof_X.TransferFcn1_CSTATE[0];
  _rtXdot->TransferFcn1_CSTATE[0] += hopper_6dof_DW.RateLimiter1;

  /* Derivatives for Integrator: '<S5>/Integrator' */
  _rtXdot->Integrator_CSTATE = hopper_6dof_ConstB.Sum;

  /* Derivatives for Integrator: '<S43>/Integrator' */
  _rtXdot->Integrator_CSTATE_k = hopper_6dof_DW.Sum;

  /* Derivatives for EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)' incorporates:
   *  Gain: '<S43>/Gain'
   *  Sum: '<S43>/Sum11'
   */
  _rtXdot->uDOFQuaternion_CSTATE[0] = hopper_6dof_DW.Sum8[0] /
    hopper_6dof_DW.Saturation1 - (hopper_6dof_X.uDOFQuaternion_CSTATE[2] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[7] -
    hopper_6dof_X.uDOFQuaternion_CSTATE[1] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[8]);
  _rtXdot->uDOFQuaternion_CSTATE[1] = hopper_6dof_DW.Sum8[1] /
    hopper_6dof_DW.Saturation1 - (hopper_6dof_X.uDOFQuaternion_CSTATE[0] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[8] -
    hopper_6dof_X.uDOFQuaternion_CSTATE[2] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[6]);
  _rtXdot->uDOFQuaternion_CSTATE[2] = hopper_6dof_DW.Sum8[2] /
    hopper_6dof_DW.Saturation1 - (hopper_6dof_X.uDOFQuaternion_CSTATE[1] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[6] -
    hopper_6dof_X.uDOFQuaternion_CSTATE[0] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[7]);
  pData_idx_0_tmp = 1.0 / sqrt(((hopper_6dof_X.uDOFQuaternion_CSTATE[9] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[9] +
    hopper_6dof_X.uDOFQuaternion_CSTATE[10] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[10]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[11] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[11]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[12] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[12]);
  pData_idx_0 = pData_idx_0_tmp * hopper_6dof_X.uDOFQuaternion_CSTATE[9];
  pData_idx_1 = pData_idx_0_tmp * hopper_6dof_X.uDOFQuaternion_CSTATE[10];
  pData_idx_2 = pData_idx_0_tmp * hopper_6dof_X.uDOFQuaternion_CSTATE[11];
  pData_idx_3 = pData_idx_0_tmp * hopper_6dof_X.uDOFQuaternion_CSTATE[12];
  pData_idx_0_tmp = pData_idx_0 * pData_idx_0;
  uDOFQuaternion_CSTATE_tmp = pData_idx_1 * pData_idx_1;
  uDOFQuaternion_CSTATE_tmp_0 = pData_idx_2 * pData_idx_2;
  uDOFQuaternion_CSTATE_tmp_1 = pData_idx_3 * pData_idx_3;
  uDOFQuaternion_CSTATE_tmp_2 = pData_idx_1 * pData_idx_2;
  uDOFQuaternion_CSTATE_tmp_3 = pData_idx_0 * pData_idx_3;
  uDOFQuaternion_CSTATE_tmp_4 = pData_idx_1 * pData_idx_3;
  uDOFQuaternion_CSTATE_tmp_5 = pData_idx_0 * pData_idx_2;
  _rtXdot->uDOFQuaternion_CSTATE[3] = ((((pData_idx_0_tmp +
    uDOFQuaternion_CSTATE_tmp) - uDOFQuaternion_CSTATE_tmp_0) -
    uDOFQuaternion_CSTATE_tmp_1) * hopper_6dof_X.uDOFQuaternion_CSTATE[0] +
    (uDOFQuaternion_CSTATE_tmp_2 - uDOFQuaternion_CSTATE_tmp_3) * 2.0 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[1]) + (uDOFQuaternion_CSTATE_tmp_4 +
    uDOFQuaternion_CSTATE_tmp_5) * 2.0 * hopper_6dof_X.uDOFQuaternion_CSTATE[2];
  pData_idx_2 *= pData_idx_3;
  pData_idx_0 *= pData_idx_1;
  pData_idx_0_tmp -= uDOFQuaternion_CSTATE_tmp;
  _rtXdot->uDOFQuaternion_CSTATE[4] = (((pData_idx_0_tmp +
    uDOFQuaternion_CSTATE_tmp_0) - uDOFQuaternion_CSTATE_tmp_1) *
    hopper_6dof_X.uDOFQuaternion_CSTATE[1] + (uDOFQuaternion_CSTATE_tmp_2 +
    uDOFQuaternion_CSTATE_tmp_3) * 2.0 * hopper_6dof_X.uDOFQuaternion_CSTATE[0])
    + (pData_idx_2 - pData_idx_0) * 2.0 * hopper_6dof_X.uDOFQuaternion_CSTATE[2];
  _rtXdot->uDOFQuaternion_CSTATE[5] = ((uDOFQuaternion_CSTATE_tmp_4 -
    uDOFQuaternion_CSTATE_tmp_5) * 2.0 * hopper_6dof_X.uDOFQuaternion_CSTATE[0]
    + (pData_idx_2 + pData_idx_0) * 2.0 * hopper_6dof_X.uDOFQuaternion_CSTATE[1])
    + ((pData_idx_0_tmp - uDOFQuaternion_CSTATE_tmp_0) +
       uDOFQuaternion_CSTATE_tmp_1) * hopper_6dof_X.uDOFQuaternion_CSTATE[2];
  pData_idx_0 = (hopper_6dof_DW.Sum11[0] * hopper_6dof_X.uDOFQuaternion_CSTATE[6]
                 + hopper_6dof_DW.Sum11[3] *
                 hopper_6dof_X.uDOFQuaternion_CSTATE[7]) + hopper_6dof_DW.Sum11
    [6] * hopper_6dof_X.uDOFQuaternion_CSTATE[8];
  pData_idx_1 = (hopper_6dof_DW.Sum11[1] * hopper_6dof_X.uDOFQuaternion_CSTATE[6]
                 + hopper_6dof_DW.Sum11[4] *
                 hopper_6dof_X.uDOFQuaternion_CSTATE[7]) + hopper_6dof_DW.Sum11
    [7] * hopper_6dof_X.uDOFQuaternion_CSTATE[8];
  pData_idx_2 = (hopper_6dof_DW.Sum11[2] * hopper_6dof_X.uDOFQuaternion_CSTATE[6]
                 + hopper_6dof_DW.Sum11[5] *
                 hopper_6dof_X.uDOFQuaternion_CSTATE[7]) + hopper_6dof_DW.Sum11
    [8] * hopper_6dof_X.uDOFQuaternion_CSTATE[8];
  uDOFQuaternion_CSTATE_tmp = hopper_6dof_DW.Sum11[4] * hopper_6dof_DW.Sum11[8]
    - hopper_6dof_DW.Sum11[5] * hopper_6dof_DW.Sum11[7];
  uDOFQuaternion_CSTATE_tmp_0 = hopper_6dof_DW.Sum11[1] * hopper_6dof_DW.Sum11[8]
    - hopper_6dof_DW.Sum11[2] * hopper_6dof_DW.Sum11[7];
  uDOFQuaternion_CSTATE_tmp_1 = hopper_6dof_DW.Sum11[1] * hopper_6dof_DW.Sum11[5]
    - hopper_6dof_DW.Sum11[2] * hopper_6dof_DW.Sum11[4];
  uDOFQuaternion_CSTATE_tmp_2 = (hopper_6dof_DW.Sum9[0] -
    (hopper_6dof_X.uDOFQuaternion_CSTATE[7] * pData_idx_2 -
     hopper_6dof_X.uDOFQuaternion_CSTATE[8] * pData_idx_1)) -
    ((hopper_6dof_DW.Gain[0] * hopper_6dof_X.uDOFQuaternion_CSTATE[6] +
      hopper_6dof_DW.Gain[3] * hopper_6dof_X.uDOFQuaternion_CSTATE[7]) +
     hopper_6dof_DW.Gain[6] * hopper_6dof_X.uDOFQuaternion_CSTATE[8]);
  uDOFQuaternion_CSTATE_tmp_3 = (hopper_6dof_DW.Sum9[1] -
    (hopper_6dof_X.uDOFQuaternion_CSTATE[8] * pData_idx_0 -
     hopper_6dof_X.uDOFQuaternion_CSTATE[6] * pData_idx_2)) -
    ((hopper_6dof_DW.Gain[1] * hopper_6dof_X.uDOFQuaternion_CSTATE[6] +
      hopper_6dof_DW.Gain[4] * hopper_6dof_X.uDOFQuaternion_CSTATE[7]) +
     hopper_6dof_DW.Gain[7] * hopper_6dof_X.uDOFQuaternion_CSTATE[8]);
  pData_idx_2 = (hopper_6dof_DW.Sum9[2] - (hopper_6dof_X.uDOFQuaternion_CSTATE[6]
    * pData_idx_1 - hopper_6dof_X.uDOFQuaternion_CSTATE[7] * pData_idx_0)) -
    ((hopper_6dof_DW.Gain[2] * hopper_6dof_X.uDOFQuaternion_CSTATE[6] +
      hopper_6dof_DW.Gain[5] * hopper_6dof_X.uDOFQuaternion_CSTATE[7]) +
     hopper_6dof_DW.Gain[8] * hopper_6dof_X.uDOFQuaternion_CSTATE[8]);
  pData_idx_0_tmp = 1.0 / ((uDOFQuaternion_CSTATE_tmp * hopper_6dof_DW.Sum11[0]
    - uDOFQuaternion_CSTATE_tmp_0 * hopper_6dof_DW.Sum11[3]) +
    uDOFQuaternion_CSTATE_tmp_1 * hopper_6dof_DW.Sum11[6]);
  _rtXdot->uDOFQuaternion_CSTATE[6] = (-(hopper_6dof_DW.Sum11[3] *
    hopper_6dof_DW.Sum11[8] - hopper_6dof_DW.Sum11[5] * hopper_6dof_DW.Sum11[6])
    * pData_idx_0_tmp * uDOFQuaternion_CSTATE_tmp_3 + uDOFQuaternion_CSTATE_tmp *
    pData_idx_0_tmp * uDOFQuaternion_CSTATE_tmp_2) + (hopper_6dof_DW.Sum11[3] *
    hopper_6dof_DW.Sum11[7] - hopper_6dof_DW.Sum11[4] * hopper_6dof_DW.Sum11[6])
    * pData_idx_0_tmp * pData_idx_2;
  _rtXdot->uDOFQuaternion_CSTATE[7] = ((hopper_6dof_DW.Sum11[0] *
    hopper_6dof_DW.Sum11[8] - hopper_6dof_DW.Sum11[2] * hopper_6dof_DW.Sum11[6])
    * pData_idx_0_tmp * uDOFQuaternion_CSTATE_tmp_3 +
    -uDOFQuaternion_CSTATE_tmp_0 * pData_idx_0_tmp * uDOFQuaternion_CSTATE_tmp_2)
    + -(hopper_6dof_DW.Sum11[0] * hopper_6dof_DW.Sum11[7] -
        hopper_6dof_DW.Sum11[1] * hopper_6dof_DW.Sum11[6]) * pData_idx_0_tmp *
    pData_idx_2;
  _rtXdot->uDOFQuaternion_CSTATE[8] = (-(hopper_6dof_DW.Sum11[0] *
    hopper_6dof_DW.Sum11[5] - hopper_6dof_DW.Sum11[2] * hopper_6dof_DW.Sum11[3])
    * pData_idx_0_tmp * uDOFQuaternion_CSTATE_tmp_3 +
    uDOFQuaternion_CSTATE_tmp_1 * pData_idx_0_tmp * uDOFQuaternion_CSTATE_tmp_2)
    + (hopper_6dof_DW.Sum11[0] * hopper_6dof_DW.Sum11[4] - hopper_6dof_DW.Sum11
       [1] * hopper_6dof_DW.Sum11[3]) * pData_idx_0_tmp * pData_idx_2;
  _rtXdot->uDOFQuaternion_CSTATE[9] = (((0.0 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[9] +
    -hopper_6dof_X.uDOFQuaternion_CSTATE[6] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[10]) +
    -hopper_6dof_X.uDOFQuaternion_CSTATE[7] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[11]) +
    -hopper_6dof_X.uDOFQuaternion_CSTATE[8] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[12]) * 0.5;
  _rtXdot->uDOFQuaternion_CSTATE[10] = (((hopper_6dof_X.uDOFQuaternion_CSTATE[6]
    * hopper_6dof_X.uDOFQuaternion_CSTATE[9] + 0.0 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[10]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[8] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[11]) +
    -hopper_6dof_X.uDOFQuaternion_CSTATE[7] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[12]) * 0.5;
  _rtXdot->uDOFQuaternion_CSTATE[11] = (((hopper_6dof_X.uDOFQuaternion_CSTATE[7]
    * hopper_6dof_X.uDOFQuaternion_CSTATE[9] +
    -hopper_6dof_X.uDOFQuaternion_CSTATE[8] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[10]) + 0.0 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[11]) +
    hopper_6dof_X.uDOFQuaternion_CSTATE[6] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[12]) * 0.5;
  _rtXdot->uDOFQuaternion_CSTATE[12] = (((hopper_6dof_X.uDOFQuaternion_CSTATE[8]
    * hopper_6dof_X.uDOFQuaternion_CSTATE[9] +
    hopper_6dof_X.uDOFQuaternion_CSTATE[7] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[10]) +
    -hopper_6dof_X.uDOFQuaternion_CSTATE[6] *
    hopper_6dof_X.uDOFQuaternion_CSTATE[11]) + 0.0 *
    hopper_6dof_X.uDOFQuaternion_CSTATE[12]) * 0.5;

  /* Derivatives for Integrator: '<S46>/Integrator' incorporates:
   *  Constant: '<S57>/Zero1'
   */
  _rtXdot->Integrator_CSTATE_g = 0.0;

  /* Derivatives for Integrator: '<S46>/Integrator1' incorporates:
   *  Constant: '<S57>/Zero2'
   */
  _rtXdot->Integrator1_CSTATE = 0.0;

  /* Derivatives for TransferFcn: '<S8>/Transfer Fcn2' */
  _rtXdot->TransferFcn2_CSTATE[0] = -0.2 * hopper_6dof_X.TransferFcn2_CSTATE[0];

  /* Derivatives for TransferFcn: '<S8>/Transfer Fcn3' */
  _rtXdot->TransferFcn3_CSTATE[0] = -0.2 * hopper_6dof_X.TransferFcn3_CSTATE[0];

  /* Derivatives for TransferFcn: '<S8>/Transfer Fcn2' */
  _rtXdot->TransferFcn2_CSTATE[0] += -100.0 * hopper_6dof_X.TransferFcn2_CSTATE
    [1];

  /* Derivatives for TransferFcn: '<S8>/Transfer Fcn3' */
  _rtXdot->TransferFcn3_CSTATE[0] += -100.0 * hopper_6dof_X.TransferFcn3_CSTATE
    [1];

  /* Derivatives for TransferFcn: '<S8>/Transfer Fcn2' */
  _rtXdot->TransferFcn2_CSTATE[1] = hopper_6dof_X.TransferFcn2_CSTATE[0];
  _rtXdot->TransferFcn2_CSTATE[0] += hopper_6dof_DW.TransferFcn;

  /* Derivatives for TransferFcn: '<S8>/Transfer Fcn3' */
  _rtXdot->TransferFcn3_CSTATE[1] = hopper_6dof_X.TransferFcn3_CSTATE[0];
  _rtXdot->TransferFcn3_CSTATE[0] += hopper_6dof_DW.TransferFcn1;

  /* Derivatives for TransferFcn: '<S11>/Transfer Fcn' */
  _rtXdot->TransferFcn_CSTATE_p = -10.0 * hopper_6dof_X.TransferFcn_CSTATE_p;
  _rtXdot->TransferFcn_CSTATE_p += hopper_6dof_DW.Divide;

  /* Derivatives for Integrator: '<S43>/Integrator1' incorporates:
   *  Sum: '<S43>/Sum1'
   */
  memcpy(&_rtXdot->Integrator1_CSTATE_g[0], &hopper_6dof_DW.Sum1[0], 9U * sizeof
         (double));
}

/* Model initialize function */
void hopper_6dof_initialize(void)
{
  /* Registration code */
  {
    /* Setup solver object */
    rtsiSetSimTimeStepPtr(&hopper_6dof_M->solverInfo,
                          &hopper_6dof_M->Timing.simTimeStep);
    rtsiSetTPtr(&hopper_6dof_M->solverInfo, &rtmGetTPtr(hopper_6dof_M));
    rtsiSetStepSizePtr(&hopper_6dof_M->solverInfo,
                       &hopper_6dof_M->Timing.stepSize0);
    rtsiSetdXPtr(&hopper_6dof_M->solverInfo, &hopper_6dof_M->derivs);
    rtsiSetContStatesPtr(&hopper_6dof_M->solverInfo, (double **)
                         &hopper_6dof_M->contStates);
    rtsiSetNumContStatesPtr(&hopper_6dof_M->solverInfo,
      &hopper_6dof_M->Sizes.numContStates);
    rtsiSetNumPeriodicContStatesPtr(&hopper_6dof_M->solverInfo,
      &hopper_6dof_M->Sizes.numPeriodicContStates);
    rtsiSetPeriodicContStateIndicesPtr(&hopper_6dof_M->solverInfo,
      &hopper_6dof_M->periodicContStateIndices);
    rtsiSetPeriodicContStateRangesPtr(&hopper_6dof_M->solverInfo,
      &hopper_6dof_M->periodicContStateRanges);
    rtsiSetContStateDisabledPtr(&hopper_6dof_M->solverInfo, (bool**)
      &hopper_6dof_M->contStateDisabled);
    rtsiSetErrorStatusPtr(&hopper_6dof_M->solverInfo, (&rtmGetErrorStatus
      (hopper_6dof_M)));
    rtsiSetRTModelPtr(&hopper_6dof_M->solverInfo, hopper_6dof_M);
  }

  rtsiSetSimTimeStep(&hopper_6dof_M->solverInfo, MAJOR_TIME_STEP);
  rtsiSetIsMinorTimeStepWithModeChange(&hopper_6dof_M->solverInfo, false);
  rtsiSetIsContModeFrozen(&hopper_6dof_M->solverInfo, false);
  hopper_6dof_M->intgData.y = hopper_6dof_M->odeY;
  hopper_6dof_M->intgData.f[0] = hopper_6dof_M->odeF[0];
  hopper_6dof_M->intgData.f[1] = hopper_6dof_M->odeF[1];
  hopper_6dof_M->intgData.f[2] = hopper_6dof_M->odeF[2];
  hopper_6dof_M->contStates = ((X_hopper_6dof_T *) &hopper_6dof_X);
  hopper_6dof_M->contStateDisabled = ((XDis_hopper_6dof_T *) &hopper_6dof_XDis);
  hopper_6dof_M->Timing.tStart = (0.0);
  rtsiSetSolverData(&hopper_6dof_M->solverInfo, (void *)&hopper_6dof_M->intgData);
  rtsiSetSolverName(&hopper_6dof_M->solverInfo,"ode3");
  rtmSetTPtr(hopper_6dof_M, &hopper_6dof_M->Timing.tArray[0]);
  hopper_6dof_M->Timing.stepSize0 = 0.001;

  /* initialize sample time offsets */
  hopper_6dof_M->Timing.TaskCounters.TID[3] = 9;/* Sample time: [0.01s, 0.001s] */

  {
    coder_internal_mt19937ar_hopp_T noiseStreamObj_MtGenerator;
    coder_internal_mt19937ar_hopp_T noiseStreamObj_MtGenerator_0;
    double tmp;
    double tmp_0;
    int32_t i;
    int32_t startIdx;
    uint32_t r;
    uint32_t t;
    uint32_t tseed;
    static const double tmp_1[9] = { 6.123233995736766E-17, 0.0, -1.0, 0.0, 1.0,
      0.0, 1.0, 0.0, 6.123233995736766E-17 };

    static const sERDoa86qOyQxR6HEhN14YC_hoppe_T tmp_2 = { { 1.0, 2.0, 3.0 },/* ACCEL */

      { 4.0, 5.0, 6.0 },               /* GYRO */
      7.0,                             /* BARO */

      { 8.0, 9.0, 10.0, 11.0 },        /* LIDAR */

      { 12.0, 13.0, 14.0 },            /* GPS_POS */
      15.0,                            /* GPS_FIX */
      16.0,                            /* GPS_SATS */
      17.0,                            /* GPS_AGE */

      { 18.0, 19.0, 20.0 },            /* MAG */

      { 21.0, 22.0, 23.0 },            /* GPS_VEL */

      { 24.0, 25.0, 26.0 },            /* DGPS */
      26.0,                            /* N_MEAS */
      1.0,                             /* S_IMU */
      2.0,                             /* S_BARO */

      { 3.0, 4.0, 5.0, 6.0 },          /* S_LIDAR */
      7.0,                             /* S_GPS */
      8.0,                             /* S_MAG */
      9.0,                             /* S_DGPS */
      9.0,                             /* N_SENSORS */

      { 1U, 1U, 1U, 1U, 1U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 7U, 7U, 7U, 7U, 7U, 8U,
        8U, 8U, 7U, 7U, 7U, 9U, 9U, 9U }/* CHANNEL_SENSOR */
    };

    static const s32nthNZxbItXzpgMJkidMD_hoppe_T tmp_3 = { { { 0.0, 0.0, 0.0,
          0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
          0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },/* meas */

        { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
          0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },/* truth */

        { -1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0 },/* stamp */

        { 0.0, 0.0, 0.0 },             /* w_prev */
        -1.0                           /* t_prev */
      },                               /* sens */

      { false,                         /* held */
        { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
          0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },/* b_value */

        { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },/* stamp */
        false,                         /* held_u */
        0.0,                           /* u_value */
        0.0,                           /* u_last */
        0.002                          /* dt */
      }                                /* gate */
    };

    static const uint32_t tmp_4[625] = { 1U, 1812433254U, 3713160357U,
      3109174145U, 64984499U, 3392658084U, 446538473U, 2629760756U, 2453345558U,
      1394803949U, 1021787430U, 2063496713U, 1304877364U, 1713639158U,
      889001601U, 1651239412U, 1450863289U, 745575081U, 361057727U, 2288771950U,
      1463387568U, 2249488362U, 26637982U, 204036717U, 1655702041U, 1329048465U,
      2092351466U, 1681619666U, 3220660315U, 1301783610U, 626286181U, 294669048U,
      3537128440U, 3259518248U, 2550101273U, 1160881866U, 308703547U, 295714668U,
      35508674U, 1599247281U, 376272024U, 3166459937U, 1852735737U, 3680868867U,
      612352556U, 2760189833U, 3816750341U, 699140493U, 1087846865U, 394927937U,
      2063539671U, 645417889U, 2337669049U, 3773167612U, 678121169U, 3006984620U,
      1163491294U, 2559287860U, 543155592U, 3194181347U, 2463543297U,
      3875146860U, 475483913U, 3707568076U, 3881808875U, 1264657097U, 208126250U,
      1802809301U, 367907560U, 2433375693U, 2851326449U, 2380707878U,
      2911758972U, 4243386879U, 2229228726U, 828161871U, 2871116151U, 990638198U,
      178193628U, 1012573979U, 1223581943U, 3333023583U, 1901888414U,
      3913876750U, 3168662389U, 656194888U, 1553610174U, 466840498U, 686407570U,
      280737523U, 2476489017U, 1272981410U, 3189431979U, 3294710282U,
      1564477163U, 4133221553U, 823708826U, 880616227U, 1730254897U, 335723347U,
      2123911971U, 344194767U, 119099153U, 2915257116U, 3339825470U, 2524942970U,
      1191117250U, 3403812186U, 3988972937U, 2575395295U, 4072737183U,
      663832315U, 808080503U, 724042340U, 2966189542U, 2499643239U, 3309205581U,
      1915303227U, 72616536U, 387525935U, 2791701251U, 2190905566U, 3740328774U,
      831297460U, 3750964864U, 2190112044U, 899144100U, 2346558003U, 3851695829U,
      2896963823U, 1548614403U, 3676707405U, 2050891594U, 4165893148U,
      1883017153U, 2668787527U, 50330561U, 2063572142U, 1853585557U, 1716111087U,
      2937248370U, 1650859709U, 2682305722U, 565243175U, 3922227187U,
      3482032705U, 2809081500U, 2099376873U, 230358556U, 1065827745U, 196966939U,
      3268845630U, 3625508265U, 1477799595U, 4149453740U, 2757835686U,
      3032697936U, 2200108791U, 3421680711U, 4145382259U, 3605253072U,
      1186485728U, 3520482151U, 3080733463U, 3887314157U, 4030447755U,
      1699987022U, 1393253586U, 1710066407U, 710337383U, 3754612557U,
      2741088369U, 337455371U, 1304761604U, 3592681639U, 3099385187U,
      4003676405U, 317081535U, 997754381U, 480565460U, 3806265432U, 1068029852U,
      776179010U, 470617537U, 3653875421U, 2273571919U, 1055365147U, 1317172834U,
      3414733003U, 2835400613U, 28845217U, 631741764U, 2334552212U, 3565466095U,
      1225096926U, 1277781438U, 2416008223U, 1268768054U, 2750789241U,
      267768398U, 2175383438U, 268654341U, 2550530755U, 2971623408U, 1666669894U,
      1934871760U, 509782083U, 2798468670U, 2834016892U, 2494149255U,
      1965005899U, 2653045765U, 2317194903U, 1297426078U, 916214929U,
      2967861004U, 2236807006U, 2476725285U, 128488253U, 4277714156U,
      3016192551U, 1690883702U, 1329810641U, 593010415U, 2341313579U,
      1754238478U, 1242698701U, 2152594527U, 2103269013U, 926178633U, 647225267U,
      4243787142U, 1489208161U, 3188798921U, 1327553793U, 3644600811U,
      684513652U, 2606555057U, 2705329549U, 2557469018U, 1294205096U, 70104222U,
      3020083528U, 2015571237U, 2768573480U, 401698695U, 2812362809U, 328919870U,
      984940142U, 1653817439U, 471643152U, 538942283U, 2040555667U, 1211982999U,
      1663497772U, 2941793728U, 3001026698U, 313271977U, 3644502703U,
      2423950047U, 2629046069U, 3450826936U, 44600781U, 2633869288U, 4267014746U,
      4204914470U, 1955987363U, 2590608885U, 2120168063U, 1460034243U,
      258056600U, 3693550087U, 779446436U, 902696389U, 4228701387U, 3165791227U,
      3478614865U, 1500865135U, 905884796U, 3682046467U, 2437847832U,
      2595888219U, 4144484663U, 1299603103U, 648536946U, 1762836247U,
      4265749196U, 950840266U, 2928992722U, 2051369009U, 2071186450U,
      1164619682U, 210405235U, 1296628868U, 2425474719U, 4083386904U,
      1978331343U, 3190898799U, 602128683U, 2003319330U, 1043377147U, 756690484U,
      24776626U, 1835824233U, 1156421176U, 2125448878U, 1333136189U, 607751135U,
      4255614767U, 4238533009U, 2583175632U, 230472465U, 3037259757U,
      1546348932U, 2537279411U, 110471952U, 520621708U, 63613561U, 2843673595U,
      775036U, 1899744556U, 1168115970U, 2685086321U, 3410250658U, 3151102153U,
      634647644U, 3639125394U, 3344624764U, 1525171811U, 1878800371U,
      3356530116U, 3676542926U, 602053165U, 2686708238U, 3703555082U,
      3754961372U, 3970030923U, 1749014201U, 3391107050U, 2478152000U,
      2121779806U, 2636689360U, 769835312U, 4230539591U, 1909812524U, 417081626U,
      3096519324U, 387659697U, 3764499249U, 3452925463U, 3818277698U,
      3008920324U, 15253694U, 1479260759U, 2421328720U, 2220743357U, 38831551U,
      1032912064U, 3400956198U, 2362808832U, 3988706866U, 1950464958U,
      3248573125U, 1225815945U, 1211036180U, 346407094U, 3867176764U,
      1257086026U, 2725236231U, 2843735658U, 4147241082U, 1729974832U,
      1256499145U, 3765975901U, 784776076U, 4288277427U, 3903532520U,
      3431522864U, 2792589977U, 2935989154U, 3536596892U, 3512984120U,
      605476293U, 1774961976U, 981422589U, 822525778U, 3343539932U, 422954622U,
      1323482938U, 2523465420U, 2746609356U, 1664448205U, 272567300U, 711582493U,
      3625722107U, 3615865699U, 950619756U, 2864168489U, 108006277U, 3976313352U,
      680217319U, 173747636U, 291134870U, 198587329U, 595310009U, 941470866U,
      2438488368U, 1681923153U, 1654783272U, 3531789254U, 4149541715U,
      2922706987U, 684907209U, 3116688362U, 3288142886U, 3953377592U,
      3332428007U, 1400401813U, 3745921798U, 1701705628U, 3744511893U,
      1838265811U, 3314032512U, 3894840150U, 3810031409U, 181324387U, 983160249U,
      1444959400U, 3836664153U, 3032673327U, 310789231U, 3701565562U,
      1407580781U, 2511575629U, 3113822685U, 1777261998U, 2208898751U,
      106383174U, 2961020500U, 995776421U, 3306087121U, 2181030035U, 2300064751U,
      1909543740U, 4023156173U, 1671619075U, 2151956104U, 237668401U,
      3204511253U, 1303668692U, 3868259787U, 2737897899U, 4091026033U,
      2877780671U, 134376279U, 398912026U, 863520778U, 3712468923U, 3443213666U,
      2183809552U, 2597379302U, 349776833U, 274697715U, 4266593710U, 4282186769U,
      3530757867U, 520237914U, 3369037397U, 2285670338U, 387086485U, 618942879U,
      219892882U, 2008897906U, 2293749560U, 2907436476U, 3853296593U, 327550390U,
      1558751403U, 2125694704U, 1822570484U, 2409968265U, 436622776U,
      2691124090U, 1080819771U, 2958107334U, 2667158841U, 2117901613U,
      440045635U, 3861104471U, 3574962701U, 3210299248U, 1368601573U,
      2434039520U, 86704919U, 3628108033U, 1909858745U, 227461000U, 2530509465U,
      838433817U, 730224848U, 1060658180U, 1318482825U, 233266846U, 2352800845U,
      2086493219U, 3826355555U, 3174377690U, 1455208243U, 1356597942U,
      663563056U, 2501819374U, 4213535259U, 1585241464U, 873997246U, 2597898744U,
      427064229U, 1587746589U, 259660817U, 1688808891U, 4165834345U, 1359025114U,
      2013923952U, 2963511711U, 2903220732U, 356112706U, 501549847U, 1609412897U,
      1685128111U, 2639303606U, 700554261U, 914150235U, 2010650618U, 2029243163U,
      3046509911U, 715702687U, 2206956754U, 3045298216U, 2922667179U,
      2497577415U, 3001819604U, 706666890U, 2275923855U, 3094184383U,
      2781697712U, 3292952666U, 4238614078U, 278500659U, 1440033346U,
      1552714131U, 336554687U, 2842580609U, 2255044310U, 2180071372U, 99970159U,
      2078552309U, 1172694639U, 1359399314U, 546452524U, 349053834U, 3072254369U,
      3043246719U, 3314426498U, 1594992663U, 3582269665U, 2114045278U,
      585873328U, 840739494U, 3475778485U, 1506518790U, 4008486652U, 229989333U,
      3582278212U, 363921215U, 3592842520U, 1833533669U, 708173875U, 564248927U,
      853943228U, 2282731374U, 2874158047U, 3978663285U, 2332696531U,
      1354524859U, 58121641U, 1445193461U, 1936635021U, 3374328198U, 3465253060U,
      385589199U, 1819596280U, 912895627U, 1877426726U, 733280947U, 2004202992U,
      3311780711U, 3732053191U, 309903272U, 97290141U, 2945419335U, 3916477072U,
      1326195031U, 3740938055U, 3604745262U, 3633308956U, 3392929431U,
      1257547457U, 251825182U, 3318700085U, 847033774U, 137350663U, 1716455973U,
      546850455U, 4227574519U, 3044214953U, 2259874013U, 2442748258U,
      2956971336U, 2198772379U, 1269686727U, 2648116105U, 1339159363U,
      1473334647U, 2386671612U, 2069268389U, 624U };

    /* Start for TransportDelay: '<S8>/Transport Delay2' incorporates:
     *  TransportDelay: '<S17>/Transport Delay'
     *  TransportDelay: '<S17>/Transport Delay1'
     *  TransportDelay: '<S1>/Transport Delay2'
     *  TransportDelay: '<S43>/Transport Delay1'
     *  TransportDelay: '<S8>/Transport Delay3'
     * */
    hopper_6dof_DW.TransportDelay2_RWORK[0] = 0.0;
    hopper_6dof_DW.TransportDelay2_IWORK[3] = 1024;
    hopper_6dof_DW.TransportDelay2_PWORK[0] =
      &hopper_6dof_DW.TransportDelay2_RWORK[1];
    ((double *)hopper_6dof_DW.TransportDelay2_PWORK[0])[0] = 0.0;
    tmp_0 = hopper_6dof_M->Timing.t[0];
    ((double *)hopper_6dof_DW.TransportDelay2_PWORK[0])[1024] = tmp_0;

    /* Start for TransportDelay: '<S8>/Transport Delay3' */
    hopper_6dof_DW.TransportDelay3_RWORK[0] = 0.0;
    hopper_6dof_DW.TransportDelay3_IWORK[3] = 1024;
    hopper_6dof_DW.TransportDelay3_PWORK[0] =
      &hopper_6dof_DW.TransportDelay3_RWORK[1];
    ((double *)hopper_6dof_DW.TransportDelay3_PWORK[0])[0] = 0.0;
    ((double *)hopper_6dof_DW.TransportDelay3_PWORK[0])[1024] = tmp_0;

    /* Start for TransportDelay: '<S1>/Transport Delay2' */
    hopper_6dof_DW.TransportDelay2_RWORK_a[0] = 0.0;
    hopper_6dof_DW.TransportDelay2_IWORK_l[3] = 1024;
    hopper_6dof_DW.TransportDelay2_PWORK_p[0] =
      &hopper_6dof_DW.TransportDelay2_RWORK_a[1];
    ((double *)hopper_6dof_DW.TransportDelay2_PWORK_p[0])[0] = 0.0;
    ((double *)hopper_6dof_DW.TransportDelay2_PWORK_p[0])[1024] = tmp_0;

    /* Start for If: '<S42>/If' */
    hopper_6dof_DW.If_ActiveSubsystem = -1;

    /* Start for If: '<S44>/If' */
    hopper_6dof_DW.If_ActiveSubsystem_c = -1;

    /* Start for TransportDelay: '<S17>/Transport Delay' */
    hopper_6dof_DW.TransportDelay_RWORK[0] = 0.0;
    hopper_6dof_DW.TransportDelay_IWORK[3] = 1024;
    hopper_6dof_DW.TransportDelay_PWORK[0] =
      &hopper_6dof_DW.TransportDelay_RWORK[1];
    ((double *)hopper_6dof_DW.TransportDelay_PWORK[0])[0] = 0.0;
    ((double *)hopper_6dof_DW.TransportDelay_PWORK[0])[1024] = tmp_0;

    /* Start for TransportDelay: '<S17>/Transport Delay1' */
    hopper_6dof_DW.TransportDelay1_RWORK[0] = 0.0;
    hopper_6dof_DW.TransportDelay1_IWORK[3] = 1024;
    hopper_6dof_DW.TransportDelay1_PWORK[0] =
      &hopper_6dof_DW.TransportDelay1_RWORK[1];
    ((double *)hopper_6dof_DW.TransportDelay1_PWORK[0])[0] = 0.0;
    ((double *)hopper_6dof_DW.TransportDelay1_PWORK[0])[1024] = tmp_0;

    /* Start for InitialCondition: '<S1>/IC' */
    hopper_6dof_DW.IC_FirstOutputTime = true;

    /* Start for If: '<S18>/If' */
    hopper_6dof_DW.If_ActiveSubsystem_e = -1;

    /* Start for InitialCondition: '<S43>/IC2' */
    hopper_6dof_DW.IC2_FirstOutputTime = true;

    /* Start for InitialCondition: '<S43>/IC' */
    hopper_6dof_DW.IC_FirstOutputTime_k = true;

    /* Start for InitialCondition: '<S43>/IC1' */
    hopper_6dof_DW.IC1_FirstOutputTime = true;

    /* Start for InitialCondition: '<S43>/IC3' */
    hopper_6dof_DW.IC3_FirstOutputTime = true;

    /* Start for TransportDelay: '<S43>/Transport Delay1' */
    hopper_6dof_DW.TransportDelay1_RWORK_a[0] = 0.0;
    startIdx = 1;
    for (i = 0; i < 9; i++) {
      hopper_6dof_DW.TransportDelay1_IWORK_c[i] = 0;
      hopper_6dof_DW.TransportDelay1_IWORK_c[i + 9] = 0;
      hopper_6dof_DW.TransportDelay1_IWORK_c[i + 18] = 0;
      hopper_6dof_DW.TransportDelay1_IWORK_c[i + 27] = 1024;
      hopper_6dof_DW.TransportDelay1_PWORK_f[i] =
        &hopper_6dof_DW.TransportDelay1_RWORK_a[startIdx];
      startIdx += 2048;
      ((double *)hopper_6dof_DW.TransportDelay1_PWORK_f[i])[0] = 0.0;
      ((double *)hopper_6dof_DW.TransportDelay1_PWORK_f[i])[1024] = tmp_0;
    }

    /* InitializeConditions for TransferFcn: '<S17>/Transfer Fcn' */
    hopper_6dof_X.TransferFcn_CSTATE[0] = 0.0;
    hopper_6dof_X.TransferFcn_CSTATE[1] = 0.0;

    /* InitializeConditions for TransportDelay: '<S8>/Transport Delay2' */
    hopper_6dof_DW.TransportDelay2_IWORK[0] = 0;
    hopper_6dof_DW.TransportDelay2_IWORK[1] = 0;
    hopper_6dof_DW.TransportDelay2_IWORK[2] = 0;
    ((double *)hopper_6dof_DW.TransportDelay2_PWORK[0])[0] = 0.0;
    ((double *)hopper_6dof_DW.TransportDelay2_PWORK[0])[1024] = tmp_0;

    /* InitializeConditions for TransferFcn: '<S17>/Transfer Fcn1' */
    hopper_6dof_X.TransferFcn1_CSTATE[0] = 0.0;
    hopper_6dof_X.TransferFcn1_CSTATE[1] = 0.0;

    /* InitializeConditions for TransportDelay: '<S8>/Transport Delay3' */
    hopper_6dof_DW.TransportDelay3_IWORK[0] = 0;
    hopper_6dof_DW.TransportDelay3_IWORK[1] = 0;
    hopper_6dof_DW.TransportDelay3_IWORK[2] = 0;
    ((double *)hopper_6dof_DW.TransportDelay3_PWORK[0])[0] = 0.0;
    ((double *)hopper_6dof_DW.TransportDelay3_PWORK[0])[1024] = tmp_0;

    /* InitializeConditions for Integrator: '<S5>/Integrator' */
    hopper_6dof_X.Integrator_CSTATE = 0.0;

    /* InitializeConditions for Integrator: '<S43>/Integrator' */
    hopper_6dof_X.Integrator_CSTATE_k = 0.0;

    /* InitializeConditions for EOM6DOFBodyQuat: '<S7>/6DOF (Quaternion)' */
    hopper_6dof_X.uDOFQuaternion_CSTATE[0] = 0.0;
    hopper_6dof_X.uDOFQuaternion_CSTATE[3] = 0.0;
    hopper_6dof_X.uDOFQuaternion_CSTATE[6] = 0.0;
    hopper_6dof_X.uDOFQuaternion_CSTATE[1] = 0.0;
    hopper_6dof_X.uDOFQuaternion_CSTATE[4] = 0.0;
    hopper_6dof_X.uDOFQuaternion_CSTATE[7] = 0.0;
    hopper_6dof_X.uDOFQuaternion_CSTATE[2] = 0.0;
    hopper_6dof_X.uDOFQuaternion_CSTATE[5] = -0.3498263441694766;
    hopper_6dof_X.uDOFQuaternion_CSTATE[8] = 0.0;
    hopper_6dof_X.uDOFQuaternion_CSTATE[9] = 0.7071067811865476;
    hopper_6dof_X.uDOFQuaternion_CSTATE[10] = 0.0;
    hopper_6dof_X.uDOFQuaternion_CSTATE[11] = 0.7071067811865475;
    hopper_6dof_X.uDOFQuaternion_CSTATE[12] = 0.0;

    /* InitializeConditions for RandomNumber: '<S65>/Sensor_Noise' */
    for (startIdx = 0; startIdx < 26; startIdx++) {
      tmp = floor(hopper_6dof_ConstP.Sensor_Noise_Seed[startIdx]);
      if (rtIsNaN(tmp) || rtIsInf(tmp)) {
        tmp = 0.0;
      } else {
        tmp = fmod(tmp, 4.294967296E+9);
      }

      tseed = tmp < 0.0 ? (uint32_t)-(int32_t)(uint32_t)-tmp : (uint32_t)tmp;
      r = tseed >> 16U;
      t = tseed & 32768U;
      tseed = ((((tseed - (r << 16U)) + t) << 16U) + t) + r;
      if (tseed < 1U) {
        tseed = 1144108930U;
      } else if (tseed > 2147483646U) {
        tseed = 2147483646U;
      }

      hopper_6dof_DW.RandSeed[startIdx] = tseed;
      hopper_6dof_DW.NextOutput[startIdx] = rt_nrand_Upu32_Yd_f_pw_snf
        (&hopper_6dof_DW.RandSeed[startIdx]);
    }

    /* End of InitializeConditions for RandomNumber: '<S65>/Sensor_Noise' */

    /* InitializeConditions for Integrator: '<S46>/Integrator' */
    hopper_6dof_X.Integrator_CSTATE_g = 0.0;

    /* InitializeConditions for Integrator: '<S46>/Integrator1' */
    hopper_6dof_X.Integrator1_CSTATE = 0.0;

    /* InitializeConditions for TransportDelay: '<S1>/Transport Delay2' */
    hopper_6dof_DW.TransportDelay2_IWORK_l[0] = 0;
    hopper_6dof_DW.TransportDelay2_IWORK_l[1] = 0;
    hopper_6dof_DW.TransportDelay2_IWORK_l[2] = 0;
    ((double *)hopper_6dof_DW.TransportDelay2_PWORK_p[0])[0] = 0.0;
    ((double *)hopper_6dof_DW.TransportDelay2_PWORK_p[0])[1024] = tmp_0;

    /* InitializeConditions for TransferFcn: '<S8>/Transfer Fcn2' */
    hopper_6dof_X.TransferFcn2_CSTATE[0] = 0.0;

    /* InitializeConditions for TransferFcn: '<S8>/Transfer Fcn3' */
    hopper_6dof_X.TransferFcn3_CSTATE[0] = 0.0;

    /* InitializeConditions for TransferFcn: '<S8>/Transfer Fcn2' */
    hopper_6dof_X.TransferFcn2_CSTATE[1] = 0.0;

    /* InitializeConditions for TransferFcn: '<S8>/Transfer Fcn3' */
    hopper_6dof_X.TransferFcn3_CSTATE[1] = 0.0;

    /* InitializeConditions for TransferFcn: '<S11>/Transfer Fcn' */
    hopper_6dof_X.TransferFcn_CSTATE_p = 0.0;

    /* InitializeConditions for RateLimiter: '<S11>/Rate Limiter' */
    hopper_6dof_DW.LastMajorTime = (rtMinusInf);

    /* InitializeConditions for TransportDelay: '<S17>/Transport Delay' */
    hopper_6dof_DW.TransportDelay_IWORK[0] = 0;
    hopper_6dof_DW.TransportDelay_IWORK[1] = 0;
    hopper_6dof_DW.TransportDelay_IWORK[2] = 0;
    ((double *)hopper_6dof_DW.TransportDelay_PWORK[0])[0] = 0.0;
    ((double *)hopper_6dof_DW.TransportDelay_PWORK[0])[1024] = tmp_0;

    /* InitializeConditions for RateLimiter: '<S17>/Rate Limiter' */
    hopper_6dof_DW.LastMajorTime_p = (rtMinusInf);

    /* InitializeConditions for TransportDelay: '<S17>/Transport Delay1' */
    hopper_6dof_DW.TransportDelay1_IWORK[0] = 0;
    hopper_6dof_DW.TransportDelay1_IWORK[1] = 0;
    hopper_6dof_DW.TransportDelay1_IWORK[2] = 0;
    ((double *)hopper_6dof_DW.TransportDelay1_PWORK[0])[0] = 0.0;
    ((double *)hopper_6dof_DW.TransportDelay1_PWORK[0])[1024] = tmp_0;

    /* InitializeConditions for RateLimiter: '<S17>/Rate Limiter1' */
    hopper_6dof_DW.LastMajorTime_k = (rtMinusInf);

    /* InitializeConditions for Integrator: '<S43>/Integrator1' */
    memset(&hopper_6dof_X.Integrator1_CSTATE_g[0], 0, 9U * sizeof(double));

    /* InitializeConditions for TransportDelay: '<S43>/Transport Delay1' */
    for (i = 0; i < 9; i++) {
      hopper_6dof_DW.TransportDelay1_IWORK_c[i] = 0;
      hopper_6dof_DW.TransportDelay1_IWORK_c[i + 9] = 0;
      hopper_6dof_DW.TransportDelay1_IWORK_c[i + 18] = 0;
      ((double *)hopper_6dof_DW.TransportDelay1_PWORK_f[i])[0] = 0.0;
      ((double *)hopper_6dof_DW.TransportDelay1_PWORK_f[i])
        [hopper_6dof_DW.TransportDelay1_IWORK_c[i + 27]] = tmp_0;
    }

    /* SystemInitialize for MATLAB Function: '<S65>/Sensor_Frame' */
    memcpy(&hopper_6dof_DW.nav_frame_R[0], &tmp_1[0], 9U * sizeof(double));
    hopper_6dof_DW.L = tmp_2;
    hopper_6dof_DW.st = tmp_3;
    hopper_6dof_DW.L_g = hopper_6dof_DW.L;
    hopper_6dof_DW.L_p = hopper_6dof_DW.L;
    hopper_6dof_DW.L_d = hopper_6dof_DW.L;
    hopper_6dof_DW.L_gq = hopper_6dof_DW.L;

    /* Start for MATLABSystem: '<S2>/Bernoulli Binary Generator' */
    hopper_6dof_DW.obj_k.Seed = 0.0;
    hopper_6dof_DW.obj_k.isInitialized = 1;
    hopper_6dof_mt19937ar_reset(&noiseStreamObj_MtGenerator, 0U);
    hopper_6dof_DW.obj_k.pSeedPrevious = 0.0;
    hopper_6dof_DW.obj_k.TunablePropsChanged = false;

    /* InitializeConditions for MATLABSystem: '<S2>/Bernoulli Binary Generator' */
    hopper_6dof_mt19937ar_reset(&noiseStreamObj_MtGenerator_0, 0U);

    /* Start for MATLABSystem: '<S2>/Random Source' */
    hopper_6dof_DW.obj.tunablePropertyChanged[0] = false;
    hopper_6dof_DW.obj.tunablePropertyChanged[1] = false;
    hopper_6dof_DW.obj.tunablePropertyChanged[2] = false;
    hopper_6dof_DW.obj.tunablePropertyChanged[3] = false;
    hopper_6dof_DW.obj.MeanVal = 0.0;
    hopper_6dof_DW.obj.VarVal = 1.886E-5;
    hopper_6dof_DW.obj.isInitialized = 1;
    hopper_6dof_DW.obj.pRandomDrawFunc.__dummy = 0;
    hopper_6dof_DW.obj.pB = 0.0;
    hopper_6dof_DW.obj.pA = 0.004342810150121693;
    hopper_6dof_DW.obj.TunablePropsChanged = false;

    /* InitializeConditions for MATLABSystem: '<S2>/Bernoulli Binary Generator' */
    memcpy(&hopper_6dof_DW.obj_k.pStreamState[0],
           &noiseStreamObj_MtGenerator_0.State[0], 625U * sizeof(uint32_t));

    /* InitializeConditions for MATLABSystem: '<S2>/Random Source' */
    memcpy(&hopper_6dof_DW.obj.pRandStream[0], &tmp_4[0], 625U * sizeof(uint32_t));
  }
}

/* Model terminate function */
void hopper_6dof_terminate(void)
{
  /* (no terminate code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
