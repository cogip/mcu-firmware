# Network firmware update: build a fresh slot image and push it into the
# robot's inactive riotboot slot over TFTP (see lib/fw_update_tftp).
#
# The device serves its inactive slot number as the virtual file "slot", so
# flash-net always pushes the image matching that slot (no guessing, no
# wrong-slot writes). On success the robot reboots into the new image.
#
# The board is 192.168.3.<FW_UPDATE_IP_ADDR> on the robot private link, with
# FW_UPDATE_IP_ADDR = FW_UPDATE_IP_BASE (per application, robot-motion-control
# 10) + BOARD_INSTANCE (0..9, identical boards on one robot). Through the robot
# host (NET_GATEWAY=<host IP>), which forwards UDP port 90<FW_UPDATE_IP_ADDR>
# (9010) to it, so several robots can be flashed from one network. To flash a
# board currently running another firmware (reassigned to another use), aim at
# its current port with NET_TARGET_PORT=<90xx>.
NET_TFTP_PORT_PREFIX ?= 90
ifneq (,$(NET_GATEWAY))
  NET_TARGET_IP ?= $(NET_GATEWAY)
  NET_TARGET_PORT ?= $(NET_TFTP_PORT_PREFIX)$(FW_UPDATE_IP_ADDR)
else
  NET_TARGET_IP ?= 192.168.3.$(FW_UPDATE_IP_ADDR)
  NET_TARGET_PORT ?= 69
endif
NET_TARGET_URL = tftp://$(NET_TARGET_IP):$(NET_TARGET_PORT)

.PHONY: flash-net
flash-net: riotboot
	@[ -n "$(FW_UPDATE_IP_ADDR)" ] || { echo "flash-net: FW_UPDATE_IP_BASE is not set by the application"; exit 1; }
	@command -v curl >/dev/null 2>&1 || { echo "flash-net: curl is required"; exit 1; }
	@echo "flash-net: querying inactive slot on $(NET_TARGET_URL)"
	@slot=$$(curl -s --max-time 5 $(NET_TARGET_URL)/slot); \
	case "$$slot" in \
	  0) bin="$(SLOT0_RIOT_BIN)";; \
	  1) bin="$(SLOT1_RIOT_BIN)";; \
	  *) echo "flash-net: unexpected slot reply '$$slot' (is $(NET_TARGET_URL) reachable?)"; exit 1;; \
	esac; \
	echo "flash-net: pushing $$(basename $$bin) into slot $$slot"; \
	curl -s --max-time 120 -T $$bin $(NET_TARGET_URL)/fw.bin; \
	echo "flash-net: image sent, robot rebooting into slot $$slot"
