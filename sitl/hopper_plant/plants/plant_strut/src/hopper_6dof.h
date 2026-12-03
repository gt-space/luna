/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: hopper_6dof.h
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

#ifndef hopper_6dof_h_
#define hopper_6dof_h_
#ifndef hopper_6dof_COMMON_INCLUDES_
#define hopper_6dof_COMMON_INCLUDES_
#include <stdbool.h>
#include <stdint.h>
#include "complex_types.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include "rt_nonfinite.h"
#include "math.h"
#endif                                 /* hopper_6dof_COMMON_INCLUDES_ */

#include "hopper_6dof_types.h"
#include "rtGetInf.h"
#include "rtGetNaN.h"
#include <math.h>
#include <string.h>

/* Macros for accessing real-time model data structure */
#ifndef rtmGetContStateDisabled
#define rtmGetContStateDisabled(rtm)   ((rtm)->contStateDisabled)
#endif

#ifndef rtmSetContStateDisabled
#define rtmSetContStateDisabled(rtm, val) ((rtm)->contStateDisabled = (val))
#endif

#ifndef rtmGetContStates
#define rtmGetContStates(rtm)          ((rtm)->contStates)
#endif

#ifndef rtmSetContStates
#define rtmSetContStates(rtm, val)     ((rtm)->contStates = (val))
#endif

#ifndef rtmGetContTimeOutputInconsistentWithStateAtMajorStepFlag
#define rtmGetContTimeOutputInconsistentWithStateAtMajorStepFlag(rtm) ((rtm)->CTOutputIncnstWithState)
#endif

#ifndef rtmSetContTimeOutputInconsistentWithStateAtMajorStepFlag
#define rtmSetContTimeOutputInconsistentWithStateAtMajorStepFlag(rtm, val) ((rtm)->CTOutputIncnstWithState = (val))
#endif

#ifndef rtmGetDerivCacheNeedsReset
#define rtmGetDerivCacheNeedsReset(rtm) ((rtm)->derivCacheNeedsReset)
#endif

#ifndef rtmSetDerivCacheNeedsReset
#define rtmSetDerivCacheNeedsReset(rtm, val) ((rtm)->derivCacheNeedsReset = (val))
#endif

#ifndef rtmGetIntgData
#define rtmGetIntgData(rtm)            ((rtm)->intgData)
#endif

#ifndef rtmSetIntgData
#define rtmSetIntgData(rtm, val)       ((rtm)->intgData = (val))
#endif

#ifndef rtmGetOdeF
#define rtmGetOdeF(rtm)                ((rtm)->odeF)
#endif

#ifndef rtmSetOdeF
#define rtmSetOdeF(rtm, val)           ((rtm)->odeF = (val))
#endif

#ifndef rtmGetOdeY
#define rtmGetOdeY(rtm)                ((rtm)->odeY)
#endif

#ifndef rtmSetOdeY
#define rtmSetOdeY(rtm, val)           ((rtm)->odeY = (val))
#endif

#ifndef rtmGetPeriodicContStateIndices
#define rtmGetPeriodicContStateIndices(rtm) ((rtm)->periodicContStateIndices)
#endif

#ifndef rtmSetPeriodicContStateIndices
#define rtmSetPeriodicContStateIndices(rtm, val) ((rtm)->periodicContStateIndices = (val))
#endif

#ifndef rtmGetPeriodicContStateRanges
#define rtmGetPeriodicContStateRanges(rtm) ((rtm)->periodicContStateRanges)
#endif

#ifndef rtmSetPeriodicContStateRanges
#define rtmSetPeriodicContStateRanges(rtm, val) ((rtm)->periodicContStateRanges = (val))
#endif

#ifndef rtmGetZCCacheNeedsReset
#define rtmGetZCCacheNeedsReset(rtm)   ((rtm)->zCCacheNeedsReset)
#endif

#ifndef rtmSetZCCacheNeedsReset
#define rtmSetZCCacheNeedsReset(rtm, val) ((rtm)->zCCacheNeedsReset = (val))
#endif

#ifndef rtmGetdX
#define rtmGetdX(rtm)                  ((rtm)->derivs)
#endif

#ifndef rtmSetdX
#define rtmSetdX(rtm, val)             ((rtm)->derivs = (val))
#endif

#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

#ifndef rtmGetStopRequested
#define rtmGetStopRequested(rtm)       ((rtm)->Timing.stopRequestedFlag)
#endif

#ifndef rtmSetStopRequested
#define rtmSetStopRequested(rtm, val)  ((rtm)->Timing.stopRequestedFlag = (val))
#endif

#ifndef rtmGetStopRequestedPtr
#define rtmGetStopRequestedPtr(rtm)    (&((rtm)->Timing.stopRequestedFlag))
#endif

#ifndef rtmGetT
#define rtmGetT(rtm)                   (rtmGetTPtr((rtm))[0])
#endif

#ifndef rtmGetTPtr
#define rtmGetTPtr(rtm)                ((rtm)->Timing.t)
#endif

#ifndef rtmGetTStart
#define rtmGetTStart(rtm)              ((rtm)->Timing.tStart)
#endif

/* Block signals and states (default storage) for system '<Root>' */
typedef struct {
  dsp_simulink_RandomSource_hop_T obj; /* '<S2>/Random Source' */
  comm_internal_BernoulliBinary_T obj_k;/* '<S2>/Bernoulli Binary Generator' */
  s32nthNZxbItXzpgMJkidMD_hoppe_T st;  /* '<S65>/Sensor_Frame' */
  sERDoa86qOyQxR6HEhN14YC_hoppe_T L;   /* '<S65>/Sensor_Frame' */
  sERDoa86qOyQxR6HEhN14YC_hoppe_T L_g; /* '<S65>/Sensor_Frame' */
  sERDoa86qOyQxR6HEhN14YC_hoppe_T L_p; /* '<S65>/Sensor_Frame' */
  sERDoa86qOyQxR6HEhN14YC_hoppe_T L_d; /* '<S65>/Sensor_Frame' */
  sERDoa86qOyQxR6HEhN14YC_hoppe_T L_gq;/* '<S65>/Sensor_Frame' */
  double uDOFQuaternion_o1[3];         /* '<S7>/6DOF (Quaternion)' */
  double uDOFQuaternion_o4[4];         /* '<S7>/6DOF (Quaternion)' */
  double uDOFQuaternion_o5[9];         /* '<S7>/6DOF (Quaternion)' */
  double uDOFQuaternion_o7[3];         /* '<S7>/6DOF (Quaternion)' */
  double Sensor_Noise[26];             /* '<S65>/Sensor_Noise' */
  double UnitDelay[3];                 /* '<S7>/Unit Delay' */
  double Merge[2];                     /* '<S18>/Merge' */
  double Sum1[9];                      /* '<S43>/Sum1' */
  double Gain[9];                      /* '<S43>/Gain' */
  double IC[3];                        /* '<S43>/IC' */
  double IC1[3];                       /* '<S43>/IC1' */
  double IC3[3];                       /* '<S43>/IC3' */
  double Sum11[9];                     /* '<S43>/Sum11' */
  double Sum16[9];                     /* '<S43>/Sum16' */
  double Sum8[3];                      /* '<S7>/Sum8' */
  double Sum9[3];                      /* '<S7>/Sum9' */
  double UnitDelay_DSTATE[3];          /* '<S7>/Unit Delay' */
  double NextOutput[26];               /* '<S65>/Sensor_Noise' */
  double nav_frame_R[9];               /* '<S65>/Sensor_Frame' */
  double TransportDelay2_RWORK[2049];  /* '<S8>/Transport Delay2' */
  double TransportDelay3_RWORK[2049];  /* '<S8>/Transport Delay3' */
  double TransportDelay2_RWORK_a[2049];/* '<S1>/Transport Delay2' */
  double TransportDelay_RWORK[2049];   /* '<S17>/Transport Delay' */
  double TransportDelay1_RWORK[2049];  /* '<S17>/Transport Delay1' */
  double TransportDelay1_RWORK_a[18433];/* '<S43>/Transport Delay1' */
  double TransferFcn;                  /* '<S17>/Transfer Fcn' */
  double TransferFcn1;                 /* '<S17>/Transfer Fcn1' */
  double Saturation1;                  /* '<S5>/Saturation1' */
  double Product3;                     /* '<S8>/Product3' */
  double Product4;                     /* '<S8>/Product4' */
  double Divide;                       /* '<S11>/Divide' */
  double RateLimiter;                  /* '<S11>/Rate Limiter' */
  double RateLimiter_l;                /* '<S17>/Rate Limiter' */
  double Saturation_m;                 /* '<S17>/Saturation' */
  double RateLimiter1;                 /* '<S17>/Rate Limiter1' */
  double Saturation1_k;                /* '<S17>/Saturation1' */
  double RateLimiter1_l;               /* '<S1>/Rate Limiter1' */
  double Product1;                     /* '<S2>/Product1' */
  double Sum;                          /* '<S43>/Sum' */
  double RandomSource;                 /* '<S2>/Random Source' */
  double PrevY;                        /* '<S11>/Rate Limiter' */
  double LastMajorTime;                /* '<S11>/Rate Limiter' */
  double PrevY_m;                      /* '<S17>/Rate Limiter' */
  double LastMajorTime_p;              /* '<S17>/Rate Limiter' */
  double PrevY_c;                      /* '<S17>/Rate Limiter1' */
  double LastMajorTime_k;              /* '<S17>/Rate Limiter1' */
  double PrevY_n;                      /* '<S1>/Rate Limiter1' */
  void *TransportDelay2_PWORK[2];      /* '<S8>/Transport Delay2' */
  void *TransportDelay3_PWORK[2];      /* '<S8>/Transport Delay3' */
  void *TransportDelay2_PWORK_p[2];    /* '<S1>/Transport Delay2' */
  void *TransportDelay_PWORK[2];       /* '<S17>/Transport Delay' */
  void *TransportDelay1_PWORK[2];      /* '<S17>/Transport Delay1' */
  void *TransportDelay1_PWORK_f[18];   /* '<S43>/Transport Delay1' */
  int TransportDelay2_IWORK[4];        /* '<S8>/Transport Delay2' */
  int TransportDelay3_IWORK[4];        /* '<S8>/Transport Delay3' */
  int TransportDelay2_IWORK_l[4];      /* '<S1>/Transport Delay2' */
  int TransportDelay_IWORK[4];         /* '<S17>/Transport Delay' */
  int TransportDelay1_IWORK[4];        /* '<S17>/Transport Delay1' */
  int TransportDelay1_IWORK_c[36];     /* '<S43>/Transport Delay1' */
  uint32_t RandSeed[26];               /* '<S65>/Sensor_Noise' */
  int8_t If_ActiveSubsystem;           /* '<S42>/If' */
  int8_t If_ActiveSubsystem_c;         /* '<S44>/If' */
  int8_t If_ActiveSubsystem_e;         /* '<S18>/If' */
  bool Airborne_Latch_Memory;          /* '<S7>/Airborne_Latch_Memory' */
  bool Airborne_Latch;                 /* '<S7>/Airborne_Latch' */
  bool Airborne_Latch_Memory_p;        /* '<S42>/Airborne_Latch_Memory' */
  bool Airborne_Latch_a;               /* '<S42>/Airborne_Latch' */
  bool Airborne_Latch_Memory_PreviousI;/* '<S7>/Airborne_Latch_Memory' */
  bool Airborne_Latch_Memory_Previou_l;/* '<S42>/Airborne_Latch_Memory' */
  bool PrevLimited;                    /* '<S11>/Rate Limiter' */
  bool PrevLimited_h;                  /* '<S17>/Rate Limiter' */
  bool PrevLimited_o;                  /* '<S17>/Rate Limiter1' */
  bool IC_FirstOutputTime;             /* '<S1>/IC' */
  bool IC2_FirstOutputTime;            /* '<S43>/IC2' */
  bool IC_FirstOutputTime_k;           /* '<S43>/IC' */
  bool IC1_FirstOutputTime;            /* '<S43>/IC1' */
  bool IC3_FirstOutputTime;            /* '<S43>/IC3' */
} DW_hopper_6dof_T;

/* Continuous states (default storage) */
typedef struct {
  double TransferFcn_CSTATE[2];        /* '<S17>/Transfer Fcn' */
  double TransferFcn1_CSTATE[2];       /* '<S17>/Transfer Fcn1' */
  double Integrator_CSTATE;            /* '<S5>/Integrator' */
  double Integrator_CSTATE_k;          /* '<S43>/Integrator' */
  double uDOFQuaternion_CSTATE[13];    /* '<S7>/6DOF (Quaternion)' */
  double Integrator_CSTATE_g;          /* '<S46>/Integrator' */
  double Integrator1_CSTATE;           /* '<S46>/Integrator1' */
  double TransferFcn2_CSTATE[2];       /* '<S8>/Transfer Fcn2' */
  double TransferFcn3_CSTATE[2];       /* '<S8>/Transfer Fcn3' */
  double TransferFcn_CSTATE_p;         /* '<S11>/Transfer Fcn' */
  double Integrator1_CSTATE_g[9];      /* '<S43>/Integrator1' */
} X_hopper_6dof_T;

/* State derivatives (default storage) */
typedef struct {
  double TransferFcn_CSTATE[2];        /* '<S17>/Transfer Fcn' */
  double TransferFcn1_CSTATE[2];       /* '<S17>/Transfer Fcn1' */
  double Integrator_CSTATE;            /* '<S5>/Integrator' */
  double Integrator_CSTATE_k;          /* '<S43>/Integrator' */
  double uDOFQuaternion_CSTATE[13];    /* '<S7>/6DOF (Quaternion)' */
  double Integrator_CSTATE_g;          /* '<S46>/Integrator' */
  double Integrator1_CSTATE;           /* '<S46>/Integrator1' */
  double TransferFcn2_CSTATE[2];       /* '<S8>/Transfer Fcn2' */
  double TransferFcn3_CSTATE[2];       /* '<S8>/Transfer Fcn3' */
  double TransferFcn_CSTATE_p;         /* '<S11>/Transfer Fcn' */
  double Integrator1_CSTATE_g[9];      /* '<S43>/Integrator1' */
} XDot_hopper_6dof_T;

/* State disabled  */
typedef struct {
  bool TransferFcn_CSTATE[2];          /* '<S17>/Transfer Fcn' */
  bool TransferFcn1_CSTATE[2];         /* '<S17>/Transfer Fcn1' */
  bool Integrator_CSTATE;              /* '<S5>/Integrator' */
  bool Integrator_CSTATE_k;            /* '<S43>/Integrator' */
  bool uDOFQuaternion_CSTATE[13];      /* '<S7>/6DOF (Quaternion)' */
  bool Integrator_CSTATE_g;            /* '<S46>/Integrator' */
  bool Integrator1_CSTATE;             /* '<S46>/Integrator1' */
  bool TransferFcn2_CSTATE[2];         /* '<S8>/Transfer Fcn2' */
  bool TransferFcn3_CSTATE[2];         /* '<S8>/Transfer Fcn3' */
  bool TransferFcn_CSTATE_p;           /* '<S11>/Transfer Fcn' */
  bool Integrator1_CSTATE_g[9];        /* '<S43>/Integrator1' */
} XDis_hopper_6dof_T;

/* Invariant block signals (default storage) */
typedef struct {
  const double Product;                /* '<S11>/Product' */
  const double Sum8[3];                /* '<S43>/Sum8' */
  const double Sum;                    /* '<S5>/Sum' */
  const double Assignment[12];         /* '<S73>/Assignment' */
  const double Sqrt;                   /* '<S74>/Sqrt' */
  const double Product1;               /* '<S74>/Product1' */
  const double nDLookupTable;          /* '<S21>/n-D Lookup Table' */
  const double nDLookupTable1;         /* '<S21>/n-D Lookup Table1' */
  const bool Pad_Logic_Off;            /* '<S7>/Pad_Logic_Off' */
} ConstB_hopper_6dof_T;

#ifndef ODE3_INTG
#define ODE3_INTG

/* ODE3 Integration Data */
typedef struct {
  double *y;                           /* output */
  double *f[3];                        /* derivatives */
} ODE3_IntgData;

#endif

/* Constant parameters (default storage) */
typedef struct {
  /* Expression: MoI_init
   * Referenced by: '<S43>/Constant1'
   */
  double Constant1_Value[9];

  /* Expression: [0 0 9.81]
   * Referenced by: '<S7>/g'
   */
  double g_Value[3];

  /* Expression: sensor_params.S.seed + (0:25)'
   * Referenced by: '<S65>/Sensor_Noise'
   */
  double Sensor_Noise_Seed[26];

  /* Expression: dI_dMox_table
   * Referenced by: '<S43>/dI_dMox'
   */
  double dI_dMox_tableData[90000];

  /* Pooled Parameter (Mixed Expressions)
   * Referenced by:
   *   '<S43>/dI_dMfu'
   *   '<S43>/dI_dMox'
   *   '<S43>/dcg_dMfu'
   *   '<S43>/dcg_dMox'
   */
  double pooled24[100];

  /* Pooled Parameter (Expression: 1:9)
   * Referenced by:
   *   '<S43>/Constant2'
   *   '<S43>/dI_dMfu'
   *   '<S43>/dI_dMox'
   */
  double pooled25[9];

  /* Expression: dI_dMfu_table
   * Referenced by: '<S43>/dI_dMfu'
   */
  double dI_dMfu_tableData[90000];

  /* Expression: dcg_dMfu_table
   * Referenced by: '<S43>/dcg_dMfu'
   */
  double dcg_dMfu_tableData[10000];

  /* Expression: dcg_dMox_table
   * Referenced by: '<S43>/dcg_dMox'
   */
  double dcg_dMox_tableData[10000];

  /* Pooled Parameter (Expression: )
   * Referenced by:
   *   '<S43>/dI_dMfu'
   *   '<S43>/dI_dMox'
   */
  uint32_t pooled29[3];

  /* Pooled Parameter (Expression: )
   * Referenced by:
   *   '<S43>/dcg_dMfu'
   *   '<S43>/dcg_dMox'
   */
  uint32_t pooled30[2];
} ConstP_hopper_6dof_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  double u_fsw[4];                     /* '<Root>/u_fsw' */
} ExtU_hopper_6dof_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  double x_fsw[13];                    /* '<Root>/x_fsw' */
  double sens_meas[26];                /* '<Root>/sens_meas' */
  double sens_valid[9];                /* '<Root>/sens_valid' */
  double sens_stamp[9];                /* '<Root>/sens_stamp' */
} ExtY_hopper_6dof_T;

/* Real-time Model Data Structure */
struct tag_RTM_hopper_6dof_T {
  const char *errorStatus;
  RTWSolverInfo solverInfo;
  X_hopper_6dof_T *contStates;
  int *periodicContStateIndices;
  double *periodicContStateRanges;
  double *derivs;
  XDis_hopper_6dof_T *contStateDisabled;
  bool zCCacheNeedsReset;
  bool derivCacheNeedsReset;
  bool CTOutputIncnstWithState;
  double odeY[35];
  double odeF[3][35];
  ODE3_IntgData intgData;

  /*
   * Sizes:
   * The following substructure contains sizes information
   * for many of the model attributes such as inputs, outputs,
   * dwork, sample times, etc.
   */
  struct {
    int numContStates;
    int numPeriodicContStates;
    int numSampTimes;
  } Sizes;

  /*
   * Timing:
   * The following substructure contains information regarding
   * the timing information for the model.
   */
  struct {
    uint32_t clockTick0;
    double stepSize0;
    uint32_t clockTick1;
    struct {
      uint16_t TID[6];
    } TaskCounters;

    double tStart;
    SimTimeStep simTimeStep;
    bool stopRequestedFlag;
    double *t;
    double tArray[6];
  } Timing;
};

/* Continuous states (default storage) */
extern X_hopper_6dof_T hopper_6dof_X;

/* Disabled states (default storage) */
extern XDis_hopper_6dof_T hopper_6dof_XDis;

/* Block signals and states (default storage) */
extern DW_hopper_6dof_T hopper_6dof_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_hopper_6dof_T hopper_6dof_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_hopper_6dof_T hopper_6dof_Y;
extern const ConstB_hopper_6dof_T hopper_6dof_ConstB;/* constant block i/o */

/* Constant parameters (default storage) */
extern const ConstP_hopper_6dof_T hopper_6dof_ConstP;

/* Model entry point functions */
extern void hopper_6dof_initialize(void);
extern void hopper_6dof_output(void);
extern void hopper_6dof_update(void);
extern void hopper_6dof_terminate(void);

/* Real-time Model object */
extern RT_MODEL_hopper_6dof_T *const hopper_6dof_M;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S8>/Pitch Angle' : Unused code path elimination
 * Block '<S12>/Gain' : Unused code path elimination
 * Block '<S13>/Gain' : Unused code path elimination
 * Block '<S14>/Gain' : Unused code path elimination
 * Block '<S15>/Gain' : Unused code path elimination
 * Block '<S18>/Constant2' : Unused code path elimination
 * Block '<S20>/Constant3' : Unused code path elimination
 * Block '<S21>/Display' : Unused code path elimination
 * Block '<S21>/Display1' : Unused code path elimination
 * Block '<S18>/Scope4' : Unused code path elimination
 * Block '<S28>/No_Mask' : Unused code path elimination
 * Block '<S28>/No_R_Scale' : Unused code path elimination
 * Block '<S29>/Gain' : Unused code path elimination
 * Block '<S30>/Gain' : Unused code path elimination
 * Block '<S43>/ ' : Unused code path elimination
 * Block '<S43>/ 1' : Unused code path elimination
 * Block '<S59>/Fuel mdot' : Unused code path elimination
 * Block '<S59>/Ox mdot' : Unused code path elimination
 * Block '<S64>/No_Covariance' : Unused code path elimination
 * Block '<S64>/No_Diagnostics' : Unused code path elimination
 * Block '<S64>/No_Estimate' : Unused code path elimination
 * Block '<S64>/No_Shadow' : Unused code path elimination
 * Block '<S67>/Element Product' : Unused code path elimination
 * Block '<S67>/Sum' : Unused code path elimination
 * Block '<S7>/Derivative3' : Unused code path elimination
 * Block '<S73>/Display' : Unused code path elimination
 * Block '<S69>/Product' : Unused code path elimination
 * Block '<S7>/Sum11' : Unused code path elimination
 * Block '<S7>/Sum14' : Unused code path elimination
 * Block '<S7>/Sum6' : Unused code path elimination
 * Block '<S7>/Unit Delay1' : Unused code path elimination
 * Block '<S27>/FSW_Period_Hold' : Eliminated since input and output rates are identical
 */

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Use the MATLAB hilite_system command to trace the generated code back
 * to the model.  For example,
 *
 * hilite_system('<S3>')    - opens system 3
 * hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'hopper_6dof'
 * '<S1>'   : 'hopper_6dof/Actuation'
 * '<S2>'   : 'hopper_6dof/Environment'
 * '<S3>'   : 'hopper_6dof/GNC'
 * '<S4>'   : 'hopper_6dof/Logging'
 * '<S5>'   : 'hopper_6dof/Mass_Propulsion'
 * '<S6>'   : 'hopper_6dof/Navigation_Sensors'
 * '<S7>'   : 'hopper_6dof/Vehicle_Dynamics'
 * '<S8>'   : 'hopper_6dof/Actuation/Actuators_TVC_RCS'
 * '<S9>'   : 'hopper_6dof/Actuation/Warmup_Control_Gate'
 * '<S10>'  : 'hopper_6dof/Actuation/Actuators_TVC_RCS/Cross Product'
 * '<S11>'  : 'hopper_6dof/Actuation/Actuators_TVC_RCS/EDF_Dynamics'
 * '<S12>'  : 'hopper_6dof/Actuation/Actuators_TVC_RCS/Radians to Degrees'
 * '<S13>'  : 'hopper_6dof/Actuation/Actuators_TVC_RCS/Radians to Degrees1'
 * '<S14>'  : 'hopper_6dof/Actuation/Actuators_TVC_RCS/Radians to Degrees2'
 * '<S15>'  : 'hopper_6dof/Actuation/Actuators_TVC_RCS/Radians to Degrees3'
 * '<S16>'  : 'hopper_6dof/Actuation/Actuators_TVC_RCS/TVC_Actuator'
 * '<S17>'  : 'hopper_6dof/Actuation/Actuators_TVC_RCS/TVC_Actuator/Second_Order'
 * '<S18>'  : 'hopper_6dof/Environment/Wind_Forces'
 * '<S19>'  : 'hopper_6dof/Environment/Wind_Forces/If Action Subsystem'
 * '<S20>'  : 'hopper_6dof/Environment/Wind_Forces/If Action Subsystem1'
 * '<S21>'  : 'hopper_6dof/Environment/Wind_Forces/If Action Subsystem2'
 * '<S22>'  : 'hopper_6dof/Environment/Wind_Forces/Wind_Moment'
 * '<S23>'  : 'hopper_6dof/GNC/Actuator_Faults'
 * '<S24>'  : 'hopper_6dof/GNC/Controller'
 * '<S25>'  : 'hopper_6dof/GNC/FDIR'
 * '<S26>'  : 'hopper_6dof/GNC/Actuator_Faults/Actuator_Faults_Off'
 * '<S27>'  : 'hopper_6dof/GNC/Controller/Controller_FSW'
 * '<S28>'  : 'hopper_6dof/GNC/FDIR/FDIR_Off'
 * '<S29>'  : 'hopper_6dof/Logging/Radians to Degrees'
 * '<S30>'  : 'hopper_6dof/Logging/Radians to Degrees2'
 * '<S31>'  : 'hopper_6dof/Logging/Scopes_actuation'
 * '<S32>'  : 'hopper_6dof/Logging/Scopes_attitude'
 * '<S33>'  : 'hopper_6dof/Logging/Scopes_environment'
 * '<S34>'  : 'hopper_6dof/Logging/Scopes_fdir'
 * '<S35>'  : 'hopper_6dof/Logging/Scopes_mass_props'
 * '<S36>'  : 'hopper_6dof/Logging/Scopes_nav_attitude'
 * '<S37>'  : 'hopper_6dof/Logging/Scopes_navigation'
 * '<S38>'  : 'hopper_6dof/Logging/Scopes_propulsion'
 * '<S39>'  : 'hopper_6dof/Logging/Scopes_slosh'
 * '<S40>'  : 'hopper_6dof/Logging/Scopes_trajectory'
 * '<S41>'  : 'hopper_6dof/Logging/Signal_Dump'
 * '<S42>'  : 'hopper_6dof/Mass_Propulsion/Landing_Engine_Cutoff'
 * '<S43>'  : 'hopper_6dof/Mass_Propulsion/Mass_Properties'
 * '<S44>'  : 'hopper_6dof/Mass_Propulsion/Propellant_Depletion_Cutoff'
 * '<S45>'  : 'hopper_6dof/Mass_Propulsion/Propellant_Flow'
 * '<S46>'  : 'hopper_6dof/Mass_Propulsion/Propellant_Mass_Integration'
 * '<S47>'  : 'hopper_6dof/Mass_Propulsion/Propulsion'
 * '<S48>'  : 'hopper_6dof/Mass_Propulsion/Landing_Engine_Cutoff/If Action Subsystem'
 * '<S49>'  : 'hopper_6dof/Mass_Propulsion/Landing_Engine_Cutoff/If Action Subsystem1'
 * '<S50>'  : 'hopper_6dof/Mass_Propulsion/Landing_Engine_Cutoff/If Action Subsystem1/Compare To Constant'
 * '<S51>'  : 'hopper_6dof/Mass_Propulsion/Mass_Properties/Fu_Slosh_Inertia'
 * '<S52>'  : 'hopper_6dof/Mass_Propulsion/Mass_Properties/Ox_Slosh_Inertia'
 * '<S53>'  : 'hopper_6dof/Mass_Propulsion/Mass_Properties/Slosh Diagnostics'
 * '<S54>'  : 'hopper_6dof/Mass_Propulsion/Mass_Properties/TVC_Skew_Matrix'
 * '<S55>'  : 'hopper_6dof/Mass_Propulsion/Propellant_Depletion_Cutoff/Has_Propellant'
 * '<S56>'  : 'hopper_6dof/Mass_Propulsion/Propellant_Depletion_Cutoff/Out_Of_Propellant'
 * '<S57>'  : 'hopper_6dof/Mass_Propulsion/Propellant_Flow/Flow_Constant'
 * '<S58>'  : 'hopper_6dof/Mass_Propulsion/Propulsion/Propulsion_LUT'
 * '<S59>'  : 'hopper_6dof/Mass_Propulsion/Propulsion/Propulsion_LUT/Thrust_to_Mdot_LUT'
 * '<S60>'  : 'hopper_6dof/Navigation_Sensors/FSW_Sensor_Ports'
 * '<S61>'  : 'hopper_6dof/Navigation_Sensors/Navigation'
 * '<S62>'  : 'hopper_6dof/Navigation_Sensors/Sensors'
 * '<S63>'  : 'hopper_6dof/Navigation_Sensors/FSW_Sensor_Ports/FSW_Sensor_Ports_On'
 * '<S64>'  : 'hopper_6dof/Navigation_Sensors/Navigation/Navigation_None'
 * '<S65>'  : 'hopper_6dof/Navigation_Sensors/Sensors/Sensors_On'
 * '<S66>'  : 'hopper_6dof/Navigation_Sensors/Sensors/Sensors_On/Sensor_Frame'
 * '<S67>'  : 'hopper_6dof/Vehicle_Dynamics/Cross Product'
 * '<S68>'  : 'hopper_6dof/Vehicle_Dynamics/Ground_Contact'
 * '<S69>'  : 'hopper_6dof/Vehicle_Dynamics/Invert  3x3 Matrix'
 * '<S70>'  : 'hopper_6dof/Vehicle_Dynamics/Slosh'
 * '<S71>'  : 'hopper_6dof/Vehicle_Dynamics/Touchdown_Stop'
 * '<S72>'  : 'hopper_6dof/Vehicle_Dynamics/Ground_Contact/Ground_Strut'
 * '<S73>'  : 'hopper_6dof/Vehicle_Dynamics/Ground_Contact/Ground_Strut/Ground_Contact'
 * '<S74>'  : 'hopper_6dof/Vehicle_Dynamics/Ground_Contact/Ground_Strut/Ground_Contact/Ground Interaction'
 * '<S75>'  : 'hopper_6dof/Vehicle_Dynamics/Ground_Contact/Ground_Strut/Ground_Contact/Inertial Leg Velocity'
 * '<S76>'  : 'hopper_6dof/Vehicle_Dynamics/Ground_Contact/Ground_Strut/Ground_Contact/Intertial Leg Position'
 * '<S77>'  : 'hopper_6dof/Vehicle_Dynamics/Ground_Contact/Ground_Strut/Ground_Contact/MATLAB Function'
 * '<S78>'  : 'hopper_6dof/Vehicle_Dynamics/Ground_Contact/Ground_Strut/Ground_Contact/Ground Interaction/Thru Ground'
 * '<S79>'  : 'hopper_6dof/Vehicle_Dynamics/Ground_Contact/Ground_Strut/Ground_Contact/Inertial Leg Velocity/MATLAB Function'
 * '<S80>'  : 'hopper_6dof/Vehicle_Dynamics/Invert  3x3 Matrix/Determinant of 3x3 Matrix'
 * '<S81>'  : 'hopper_6dof/Vehicle_Dynamics/Slosh/Slosh_Off'
 */
#endif                                 /* hopper_6dof_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
