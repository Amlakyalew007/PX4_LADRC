/****************************************************************************
 * LADRC Autotune Parameters
 ****************************************************************************/

/**
 * Autotune start
 *
 * @boolean
 * @group Autotune
 */
PARAM_DEFINE_INT32(MC_AT_START, 0);

/**
 * Autotune apply method
 *
 * @value 0 Apply after disarm
 * @value 1 Apply immediately
 * @min 0
 * @max 1
 * @group Autotune
 */
PARAM_DEFINE_INT32(MC_AT_APPLY, 0);

/**
 * Autotune axes bitmask
 *
 * @bit 0 Roll
 * @bit 1 Pitch
 * @bit 2 Yaw
 * @min 0
 * @max 7
 * @group Autotune
 */
PARAM_DEFINE_INT32(MC_AT_AXES, 3);

/**
 * LADRC Autotune: Target controller bandwidth
 *
 * Initial target bandwidth for the controller.
 * The autotune will adjust this based on system response.
 *
 * @min 5.0
 * @max 100.0
 * @decimal 1
 * @unit rad/s
 * @group Autotune
 */
PARAM_DEFINE_FLOAT(MC_AT_LADRC_WC, 20.0f);

/**
 * LADRC Autotune: Observer bandwidth ratio
 *
 * Ratio of observer bandwidth to controller bandwidth (ωo/ωc).
 * Higher values = faster disturbance rejection but more noise sensitivity.
 *
 * @min 2.0
 * @max 10.0
 * @decimal 1
 * @group Autotune
 */
PARAM_DEFINE_FLOAT(MC_AT_ESO_RATIO, 5.0f);

/**
 * LADRC Autotune: Excitation amplitude
 *
 * Amplitude of the test signal for system identification.
 *
 * @min 0.05
 * @max 0.5
 * @decimal 2
 * @group Autotune
 */
PARAM_DEFINE_FLOAT(MC_AT_SYSID_AMP, 0.15f);
