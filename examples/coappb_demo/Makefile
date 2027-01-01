APPLICATION = coappb_demo

BOARD ?= cogip-native

USEMODULE += coappb

# Network stack and interface of the CoAP server, with ping
USEMODULE += netdev_default
USEMODULE += auto_init_gnrc_netif
USEMODULE += gnrc_ipv6_default
USEMODULE += gnrc_icmpv6_echo

# Shell, to read the IPv6 address of the board (ifconfig) and ping the host
USEMODULE += shell
USEMODULE += shell_cmds_default

include ../../Makefile.include
