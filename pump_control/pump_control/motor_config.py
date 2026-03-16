# Motor and hardware constants shared across all nodes

# Stepper motor parameters (all three motors are identical)
STEPS_PER_REV = 200
MICROSTEPS_PER_STEP = 256
LEAD_PITCH_MM = 2.0

# Syringe geometry
SYRINGE_DIAMETER_MM = 6.52

# Speed profiles for /motor_speed_params topic [vmax, amax, dmax]
SLOW_SPEED   = dict(vmax=15000, amax=3000,  dmax=3000)
NORMAL_SPEED = dict(vmax=50000, amax=10000, dmax=10000)
