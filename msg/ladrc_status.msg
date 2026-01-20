# LADRC controller status for a single axis
# Published as multi-instance: instance 0=roll, 1=pitch, 2=yaw

uint64 timestamp                # time since system start (microseconds)

uint8 axis                      # Axis identifier
uint8 AXIS_ROLL = 0
uint8 AXIS_PITCH = 1
uint8 AXIS_YAW = 2

# Tracking Differentiator (TD) states
float32 v                       # Input signal (setpoint)
float32 v1                      # Tracking signal (smoothed setpoint)
float32 v2                      # Differential signal (derivative estimate)

# Error Combiner (EC) states
float32 e1                      # Position error (v1 - z1)
float32 e2                      # Velocity error (v2 - z2)
float32 u0                      # Error combination before disturbance rejection
float32 u                       # Final control output (torque command)

# Extended State Observer (ESO) states
float32 y                       # Measurement (actual rate)
float32 z1                      # Estimated output
float32 z2                      # Estimated derivative
float32 z3                      # Estimated disturbance × b0
float32 disturb                 # Estimated total disturbance (z3/b0)
