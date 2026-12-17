APPLICATION = motors_encoders_test

BOARD ?= cogip-board-h5

# Motor board: drv8838 (PAMI board, cogip-board-h5 only) or drv8873
ifeq (cogip-board-h5,$(BOARD))
  MOTOR_BOARD ?= drv8838
endif
MOTOR_BOARD ?= drv8873

# The motors parameters are the ones of the motion control platform
INCLUDES += -I$(CURDIR)/../../platforms/pf-robot-motion-control/include
PSEUDOMODULES += pf_motion_motor_board_drv8838
ifeq (drv8838,$(MOTOR_BOARD))
  USEMODULE += pf_motion_motor_board_drv8838
endif

# Motors and encoders
USEMODULE += motor
USEMODULE += motor_driver
USEMODULE += ztimer_msec
USEMODULE += ztimer_usec
FEATURES_REQUIRED += periph_pwm
FEATURES_REQUIRED += periph_qdec

# Shell
USEMODULE += shell
USEMODULE += shell_cmds_default

CFLAGS += -DCONFIG_MOTOR_DRIVER_MAX=2

include ../../Makefile.include
