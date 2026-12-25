.. SPDX-License-Identifier: GPL-2.0-only

==============================
T8020 Lightning Camera Adapter
==============================

The switch is opt-in. It starts in device mode and uses the USB role
class. It supports one Camera Adapter with Digital ID ``11 f0`` on a
port wired to a CBTL1612 and FAN53740, with or without external power.
Without external power the adapter runs from the phone's battery and the
port reports the Tristar status ``a0`` or ``e0`` instead of ``a3`` or
``e3``. It cannot supply VBUS to a bare peripheral. The driver leaves
charging policy to the SMC.

The driver is the ``apple-t8020`` module. Load it before the first
session: it binds the CBTL1612 and FAN53740 I2C clients and then
registers ``apple-t8020-role-switch``. Until it is loaded the port stays
in device mode and no role switch exists.

Use an independent console. Save the gadget's UDC name and network
configuration. Check that the UDC is idle (state ``not attached``)
and unbind the gadget by writing an empty line to its configfs UDC file.
Leave the DWC2 platform driver bound. Plug the accessory directly into
the adapter's USB socket, and keep the adapter powered if it has a power
input.

Write ``host`` to ``/sys/class/usb_role/apple-t8020-role-switch/role``.
The operation is synchronous up to host controller binding. External
enumeration is asynchronous. Check the USB devices and the input event
node separately. In particular, seeing two root hubs alone says nothing
about the accessory. Avoid direct controller register reads. Late EHCI
accesses have caused an SError on the XS.

Write ``device`` to end the session early. The switch also ends a session
on a failed check. There is no time limit: every passed check renews a
five second watchdog, and the watchdog cuts the accessory supply when the
checks stop. A stalled start is cut after 20 seconds. Another host write
does not renew a session. A kernel lockup can prevent software recovery.
System sleep is refused while the session is active.

On return to ``device`` confirm that the original UDC exists, bind the
saved configfs gadget to it and restore its network settings. If the
controller could not be restored, the switch reads ``none``. Check the
kernel log for recovery errors before any further use. Leave the adapter
disconnected if power shutdown failed.

The on-device evidence is for an XS RAM payload. XS Max wiring is
described by the same device tree include and has no board run.
Automatic attach policy, charging negotiation and suspend in host mode
remain separate validation work.
