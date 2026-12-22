# SPDX-License-Identifier: GPL-2.0

obj-$(CONFIG_USB_ROLE_SWITCH)		+= roles.o
roles-y					:= class.o
obj-$(CONFIG_USB_ROLES_INTEL_XHCI)	+= intel-xhci-usb-role-switch.o
obj-$(CONFIG_USB_ROLES_APPLE_S8000)	+= apple-s8000-usb-role.o
obj-$(CONFIG_USB_ROLES_APPLE_T8020)	+= apple-t8020.o
apple-t8020-y				:= apple-t8020-usb-role.o apple-tristar-cbtl1612.o
