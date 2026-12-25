APPLICATION = robot-motion-control

# Display a warning message in case of default value
ifeq ($(ROBOT_ID),)
..build-message: ..build-message-robot-id-warning
else
..build-message: ..build-message-robot-id
endif
ROBOT_ID ?= 1

# Robots 2 and up: cogip-board-h5 + DRV8838 shield, OTOS by default
ifneq (,$(filter-out 1,$(ROBOT_ID)))
  BOARD ?= cogip-board-h5
  LOCALIZATION ?= otos
  ifneq (cogip-native,$(BOARD))
    MOTOR_SHIELD ?= drv8838
  endif
else
  BOARD ?= cogip-board
  LOCALIZATION ?= encoder
endif
#BOARD ?= cogip-native
MOTOR_SHIELD ?= drv8873

# Motion motors: motors_<MOTOR_SHIELD>.cpp provides the motor driver of the shield
ifeq (,$(wildcard $(CURDIR)/motors_$(MOTOR_SHIELD).cpp))
  $(error MOTOR_SHIELD "$(MOTOR_SHIELD)" has no motors_$(MOTOR_SHIELD).cpp)
endif
SRCXXEXCLUDE += $(filter-out motors_$(MOTOR_SHIELD).cpp,$(notdir $(wildcard $(CURDIR)/motors_*.cpp)))

# DRV8838 shield: OTOS on the J5 I2C (soft_i2c)
ifeq (drv8838,$(MOTOR_SHIELD))
  CFLAGS += -DSOFT_I2C_PARAM_SCL="GPIO_PIN(PORT_B,10)" -DSOFT_I2C_PARAM_SDA="GPIO_PIN(PORT_B,3)"
endif

# LOCALIZATION=encoder for bench tests with the wheels off the ground
ifeq (,$(filter otos encoder,$(LOCALIZATION)))
  $(error LOCALIZATION must be otos or encoder, not "$(LOCALIZATION)")
endif

# Platform
USEMODULE += pf-robot-motion-control

# Lib
USEMODULE += parameter

# Update maximum number of motors for actuators
CFLAGS += -DCONFIG_MOTOR_DRIVER_MAX=2
CFLAGS += -DROBOT_ID=$(ROBOT_ID)

# Board address on the robot private link 192.168.3.(10 + BOARD_INSTANCE),
# TFTP via the robot host on port 90(10 + BOARD_INSTANCE)
FW_UPDATE_IP_BASE ?= 10

include ../../Makefile.include

..build-message-robot-id:
	@$(COLOR_ECHO) '$(COLOR_GREEN)Using ROBOT_ID = "$(ROBOT_ID)", LOCALIZATION = "$(LOCALIZATION)".$(COLOR_RESET)'
	@$(COLOR_ECHO)

..build-message-robot-id-warning:
	@$(COLOR_ECHO) '$(COLOR_YELLOW)Using default ROBOT_ID = "$(ROBOT_ID)".$(COLOR_RESET)'
	@$(COLOR_ECHO)
