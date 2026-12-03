/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: hopper_6dof_types.h
 *
 * Code generated for Simulink model 'hopper_6dof'.
 *
 * Model version                  : 4.17
 * Simulink Coder version         : 26.2 (R2026b) 22-May-2026
 * C/C++ source code generated on : Mon Nov 23 17:50:39 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM 64-bit (LP64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef hopper_6dof_types_h_
#define hopper_6dof_types_h_
#include <stdint.h>
#include <stdbool.h>
#ifndef struct_tag_hpYUdGYBNi01vowcHmspVE
#define struct_tag_hpYUdGYBNi01vowcHmspVE

struct tag_hpYUdGYBNi01vowcHmspVE
{
  int32_t isInitialized;
  bool TunablePropsChanged;
  double Seed;
  uint32_t pStreamState[625];
  double pSeedPrevious;
};

#endif                                 /* struct_tag_hpYUdGYBNi01vowcHmspVE */

#ifndef typedef_comm_internal_BernoulliBinary_T
#define typedef_comm_internal_BernoulliBinary_T

typedef struct tag_hpYUdGYBNi01vowcHmspVE comm_internal_BernoulliBinary_T;

#endif                             /* typedef_comm_internal_BernoulliBinary_T */

#ifndef struct_tag_zQkiZMP7LYfDS8oGxXApSG
#define struct_tag_zQkiZMP7LYfDS8oGxXApSG

struct tag_zQkiZMP7LYfDS8oGxXApSG
{
  uint32_t Seed;
  uint32_t State[625];
};

#endif                                 /* struct_tag_zQkiZMP7LYfDS8oGxXApSG */

#ifndef typedef_coder_internal_mt19937ar_hopp_T
#define typedef_coder_internal_mt19937ar_hopp_T

typedef struct tag_zQkiZMP7LYfDS8oGxXApSG coder_internal_mt19937ar_hopp_T;

#endif                             /* typedef_coder_internal_mt19937ar_hopp_T */

#ifndef struct_tag_lY2wVs0X3pc9xcrJpim4VE
#define struct_tag_lY2wVs0X3pc9xcrJpim4VE

struct tag_lY2wVs0X3pc9xcrJpim4VE
{
  coder_internal_mt19937ar_hopp_T *Generator;
  coder_internal_mt19937ar_hopp_T MtGenerator;
};

#endif                                 /* struct_tag_lY2wVs0X3pc9xcrJpim4VE */

#ifndef typedef_coder_internal_RandStream_hop_T
#define typedef_coder_internal_RandStream_hop_T

typedef struct tag_lY2wVs0X3pc9xcrJpim4VE coder_internal_RandStream_hop_T;

#endif                             /* typedef_coder_internal_RandStream_hop_T */

#ifndef struct_tag_yTBFYkT2EaObzyUWgpfxlD
#define struct_tag_yTBFYkT2EaObzyUWgpfxlD

struct tag_yTBFYkT2EaObzyUWgpfxlD
{
  int32_t __dummy;
};

#endif                                 /* struct_tag_yTBFYkT2EaObzyUWgpfxlD */

#ifndef typedef_b_anonymous_function_hopper_6_T
#define typedef_b_anonymous_function_hopper_6_T

typedef struct tag_yTBFYkT2EaObzyUWgpfxlD b_anonymous_function_hopper_6_T;

#endif                             /* typedef_b_anonymous_function_hopper_6_T */

/* Custom Type definition for MATLAB Function: '<S65>/Sensor_Frame' */
#ifndef struct_tag_sa6EGEKYIFl4otBX8buUYuC
#define struct_tag_sa6EGEKYIFl4otBX8buUYuC

struct tag_sa6EGEKYIFl4otBX8buUYuC
{
  double meas[26];
  double truth[26];
  double stamp[9];
  double w_prev[3];
  double t_prev;
};

#endif                                 /* struct_tag_sa6EGEKYIFl4otBX8buUYuC */

#ifndef typedef_sa6EGEKYIFl4otBX8buUYuC_hoppe_T
#define typedef_sa6EGEKYIFl4otBX8buUYuC_hoppe_T

typedef struct tag_sa6EGEKYIFl4otBX8buUYuC sa6EGEKYIFl4otBX8buUYuC_hoppe_T;

#endif                             /* typedef_sa6EGEKYIFl4otBX8buUYuC_hoppe_T */

#ifndef struct_tag_sCb1cjevR88y2Bz0YEN3YJE
#define struct_tag_sCb1cjevR88y2Bz0YEN3YJE

struct tag_sCb1cjevR88y2Bz0YEN3YJE
{
  double noise_std;
  double covariance;
  double packet_invalid_prob;
  double bias;
};

#endif                                 /* struct_tag_sCb1cjevR88y2Bz0YEN3YJE */

#ifndef typedef_sCb1cjevR88y2Bz0YEN3YJE_hoppe_T
#define typedef_sCb1cjevR88y2Bz0YEN3YJE_hoppe_T

typedef struct tag_sCb1cjevR88y2Bz0YEN3YJE sCb1cjevR88y2Bz0YEN3YJE_hoppe_T;

#endif                             /* typedef_sCb1cjevR88y2Bz0YEN3YJE_hoppe_T */

#ifndef struct_tag_s6EXofdBxSxwdwwUPQL1VXD
#define struct_tag_s6EXofdBxSxwdwwUPQL1VXD

struct tag_s6EXofdBxSxwdwwUPQL1VXD
{
  double noise_std_1;
  double noise_std_2;
  double packet_invalid_prob;
};

#endif                                 /* struct_tag_s6EXofdBxSxwdwwUPQL1VXD */

#ifndef typedef_s6EXofdBxSxwdwwUPQL1VXD_hoppe_T
#define typedef_s6EXofdBxSxwdwwUPQL1VXD_hoppe_T

typedef struct tag_s6EXofdBxSxwdwwUPQL1VXD s6EXofdBxSxwdwwUPQL1VXD_hoppe_T;

#endif                             /* typedef_s6EXofdBxSxwdwwUPQL1VXD_hoppe_T */

#ifndef struct_tag_sZrtoK8tg4d3hkPvCLgJ8xB
#define struct_tag_sZrtoK8tg4d3hkPvCLgJ8xB

struct tag_sZrtoK8tg4d3hkPvCLgJ8xB
{
  double noise_std;
  double covariance;
  double packet_invalid_prob;
  double bfield_E[3];
};

#endif                                 /* struct_tag_sZrtoK8tg4d3hkPvCLgJ8xB */

#ifndef typedef_sZrtoK8tg4d3hkPvCLgJ8xB_hoppe_T
#define typedef_sZrtoK8tg4d3hkPvCLgJ8xB_hoppe_T

typedef struct tag_sZrtoK8tg4d3hkPvCLgJ8xB sZrtoK8tg4d3hkPvCLgJ8xB_hoppe_T;

#endif                             /* typedef_sZrtoK8tg4d3hkPvCLgJ8xB_hoppe_T */

#ifndef struct_tag_se7Ukcfsj1BZKE4cxSp6o4F
#define struct_tag_se7Ukcfsj1BZKE4cxSp6o4F

struct tag_se7Ukcfsj1BZKE4cxSp6o4F
{
  bool held;
  double b_value[26];
  double stamp[9];
  bool held_u;
  double u_value;
  double u_last;
  double dt;
};

#endif                                 /* struct_tag_se7Ukcfsj1BZKE4cxSp6o4F */

#ifndef typedef_se7Ukcfsj1BZKE4cxSp6o4F_hoppe_T
#define typedef_se7Ukcfsj1BZKE4cxSp6o4F_hoppe_T

typedef struct tag_se7Ukcfsj1BZKE4cxSp6o4F se7Ukcfsj1BZKE4cxSp6o4F_hoppe_T;

#endif                             /* typedef_se7Ukcfsj1BZKE4cxSp6o4F_hoppe_T */

#ifndef struct_tag_s32nthNZxbItXzpgMJkidMD
#define struct_tag_s32nthNZxbItXzpgMJkidMD

struct tag_s32nthNZxbItXzpgMJkidMD
{
  sa6EGEKYIFl4otBX8buUYuC_hoppe_T sens;
  se7Ukcfsj1BZKE4cxSp6o4F_hoppe_T gate;
};

#endif                                 /* struct_tag_s32nthNZxbItXzpgMJkidMD */

#ifndef typedef_s32nthNZxbItXzpgMJkidMD_hoppe_T
#define typedef_s32nthNZxbItXzpgMJkidMD_hoppe_T

typedef struct tag_s32nthNZxbItXzpgMJkidMD s32nthNZxbItXzpgMJkidMD_hoppe_T;

#endif                             /* typedef_s32nthNZxbItXzpgMJkidMD_hoppe_T */

#ifndef struct_tag_hq2LsjlfQ4eK27IzuQHHQ
#define struct_tag_hq2LsjlfQ4eK27IzuQHHQ

struct tag_hq2LsjlfQ4eK27IzuQHHQ
{
  bool tunablePropertyChanged[4];
  int32_t isInitialized;
  bool TunablePropsChanged;
  double MeanVal;
  double VarVal;
  double pA;
  double pB;
  uint32_t pRandStream[625];
  b_anonymous_function_hopper_6_T pRandomDrawFunc;
};

#endif                                 /* struct_tag_hq2LsjlfQ4eK27IzuQHHQ */

#ifndef typedef_dsp_simulink_RandomSource_hop_T
#define typedef_dsp_simulink_RandomSource_hop_T

typedef struct tag_hq2LsjlfQ4eK27IzuQHHQ dsp_simulink_RandomSource_hop_T;

#endif                             /* typedef_dsp_simulink_RandomSource_hop_T */

#ifndef struct_tag_sERDoa86qOyQxR6HEhN14YC
#define struct_tag_sERDoa86qOyQxR6HEhN14YC

struct tag_sERDoa86qOyQxR6HEhN14YC
{
  double ACCEL[3];
  double GYRO[3];
  double BARO;
  double LIDAR[4];
  double GPS_POS[3];
  double GPS_FIX;
  double GPS_SATS;
  double GPS_AGE;
  double MAG[3];
  double GPS_VEL[3];
  double DGPS[3];
  double N_MEAS;
  double S_IMU;
  double S_BARO;
  double S_LIDAR[4];
  double S_GPS;
  double S_MAG;
  double S_DGPS;
  double N_SENSORS;
  uint8_t CHANNEL_SENSOR[26];
};

#endif                                 /* struct_tag_sERDoa86qOyQxR6HEhN14YC */

#ifndef typedef_sERDoa86qOyQxR6HEhN14YC_hoppe_T
#define typedef_sERDoa86qOyQxR6HEhN14YC_hoppe_T

typedef struct tag_sERDoa86qOyQxR6HEhN14YC sERDoa86qOyQxR6HEhN14YC_hoppe_T;

#endif                             /* typedef_sERDoa86qOyQxR6HEhN14YC_hoppe_T */

#ifndef struct_tag_stoiKLP54nLnEvoxKudYuAH
#define struct_tag_stoiKLP54nLnEvoxKudYuAH

struct tag_stoiKLP54nLnEvoxKudYuAH
{
  double r1[3];
  double r2[3];
  double bias[3];
  double multipath[3];
  double pos_noise_std[3];
  double pos_covariance[9];
  double vel_covariance[9];
  double packet_invalid_prob;
  double vel_noise_std[3];
};

#endif                                 /* struct_tag_stoiKLP54nLnEvoxKudYuAH */

#ifndef typedef_stoiKLP54nLnEvoxKudYuAH_hoppe_T
#define typedef_stoiKLP54nLnEvoxKudYuAH_hoppe_T

typedef struct tag_stoiKLP54nLnEvoxKudYuAH stoiKLP54nLnEvoxKudYuAH_hoppe_T;

#endif                             /* typedef_stoiKLP54nLnEvoxKudYuAH_hoppe_T */

#ifndef struct_tag_sSo4iPPw7d2hBpYeQu9tszC
#define struct_tag_sSo4iPPw7d2hBpYeQu9tszC

struct tag_sSo4iPPw7d2hBpYeQu9tszC
{
  double accel_noise_std[3];
  double acovariance[9];
  double gyro_noise_std[3];
  double gcovariance[9];
  double accel_bias_rw_psd[3];
  double gyro_bias_rw_psd[3];
  double gravity_scalar;
  double packet_invalid_prob;
};

#endif                                 /* struct_tag_sSo4iPPw7d2hBpYeQu9tszC */

#ifndef typedef_sSo4iPPw7d2hBpYeQu9tszC_hoppe_T
#define typedef_sSo4iPPw7d2hBpYeQu9tszC_hoppe_T

typedef struct tag_sSo4iPPw7d2hBpYeQu9tszC sSo4iPPw7d2hBpYeQu9tszC_hoppe_T;

#endif                             /* typedef_sSo4iPPw7d2hBpYeQu9tszC_hoppe_T */

#ifndef struct_tag_sw9TX4In9HU97ZfJAVP5DgF
#define struct_tag_sw9TX4In9HU97ZfJAVP5DgF

struct tag_sw9TX4In9HU97ZfJAVP5DgF
{
  double noise_std[3];
  double covariance[9];
  double packet_invalid_prob;
};

#endif                                 /* struct_tag_sw9TX4In9HU97ZfJAVP5DgF */

#ifndef typedef_sw9TX4In9HU97ZfJAVP5DgF_hoppe_T
#define typedef_sw9TX4In9HU97ZfJAVP5DgF_hoppe_T

typedef struct tag_sw9TX4In9HU97ZfJAVP5DgF sw9TX4In9HU97ZfJAVP5DgF_hoppe_T;

#endif                             /* typedef_sw9TX4In9HU97ZfJAVP5DgF_hoppe_T */

#ifndef struct_tag_sa26ncAx84tHGwgnSfSE07C
#define struct_tag_sa26ncAx84tHGwgnSfSE07C

struct tag_sa26ncAx84tHGwgnSfSE07C
{
  stoiKLP54nLnEvoxKudYuAH_hoppe_T gps;
  sSo4iPPw7d2hBpYeQu9tszC_hoppe_T imu;
  sCb1cjevR88y2Bz0YEN3YJE_hoppe_T baro;
  s6EXofdBxSxwdwwUPQL1VXD_hoppe_T lidar;
  sw9TX4In9HU97ZfJAVP5DgF_hoppe_T diffGps;
  sZrtoK8tg4d3hkPvCLgJ8xB_hoppe_T mag;
};

#endif                                 /* struct_tag_sa26ncAx84tHGwgnSfSE07C */

#ifndef typedef_sa26ncAx84tHGwgnSfSE07C_hoppe_T
#define typedef_sa26ncAx84tHGwgnSfSE07C_hoppe_T

typedef struct tag_sa26ncAx84tHGwgnSfSE07C sa26ncAx84tHGwgnSfSE07C_hoppe_T;

#endif                             /* typedef_sa26ncAx84tHGwgnSfSE07C_hoppe_T */

/* Forward declaration for rtModel */
typedef struct tag_RTM_hopper_6dof_T RT_MODEL_hopper_6dof_T;

#endif                                 /* hopper_6dof_types_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
