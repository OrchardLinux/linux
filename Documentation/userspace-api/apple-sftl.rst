.. SPDX-License-Identifier: GPL-2.0

================================
Apple SFTL LwVM table update ABI
================================

The Apple SFTL block driver provides a protected LwVM table updater for the
qualified 64 GB P105 recovery path.  The ioctls are issued on the whole parent
``/dev/applesftlN`` device.  Partitions and the read-only LwVM view return
``ENOTTY``.

The updater does not bypass the ordinary block write fence.  LwVM header LBAs
0 and 16383 remain read-only through the block write path.

Capability query
================

``APPLE_SFTL_IOC_GET_LWVM_UPDATE_CAPS`` is side-effect free and may be called
on an ``O_RDONLY`` parent descriptor.  ABI version 1 returns these fixed
sizes and locations:

=========================  =====
Field                      Value
=========================  =====
``struct_bytes``           64
``header_bytes``           4096
``request_bytes``          8192
``logical_block_bytes``    4096
``primary_lba``            0
``backup_lba``             16383
=========================  =====

``request_bytes`` describes the pointed before-and-after header payload, not
the 16-byte ioctl envelope.  All reserved words are zero in ABI version 1.

The flags have these meanings:

==========================================  ================================
Flag                                        Meaning
==========================================  ================================
``APPLE_SFTL_LWVM_CAP_PROGRAM_READY``       Provider programming is present
``APPLE_SFTL_LWVM_CAP_JOURNAL_READY``       The recovered journal can append
``APPLE_SFTL_LWVM_CAP_HEADERS_READABLE``    Both header LBAs were read
``APPLE_SFTL_LWVM_CAP_HEADERS_IDENTICAL``   Both headers have equal bytes
``APPLE_SFTL_LWVM_CAP_HEADERS_VALID``       Both headers decode separately
``APPLE_SFTL_LWVM_CAP_UPDATE_AVAILABLE``    This boot may attempt one update
``APPLE_SFTL_LWVM_CAP_HEADERS_SAME_MEDIA``  Both headers name the same media
``APPLE_SFTL_LWVM_CAP_UPDATE_CONSUMED``     This boot attempted publication
==========================================  ================================

A healthy pre-update state has the known flag value ``0x7f``.  A successful
update followed by another capability query has ``0xdf``: AVAILABLE is clear
and CONSUMED is set.  Userspace must reject unknown ABI versions, sizes,
transition bits, flags, or nonzero reserved fields.

Update request
==============

``APPLE_SFTL_IOC_UPDATE_LWVM`` takes this 16-byte envelope::

    struct apple_sftl_lwvm_update {
            __aligned_u64 headers_ptr;
            __u32 headers_bytes;
            __u32 reserved;
    };

``headers_ptr`` names one 8192-byte userspace buffer.  Its first 4096 bytes are
the exact expected live header and its last 4096 bytes are the exact requested
header.  ``headers_bytes`` must be 8192 and ``reserved`` must be zero.  The
driver takes one copy of the complete payload before it locks the device.

The descriptor must be opened ``O_RDONLY | O_EXCL``.  The caller needs
``CAP_SYS_ADMIN``.  The whole parent and every current child must be block
read-only.  The parent must retain its local ``BD_READ_ONLY`` latch, and
``bdev_read_only()`` must report the effective device state as read-only.

The request accepts only two complete P105 transformations.  Transition bit 0
shrinks iOS Data and assigns the entire released tail to Linux partition 3.
Transition bit 1 splits that exact Linux partition into the qualified root and
sole XBOOTLDR partition 4.  Descriptor identities, media identity, attributes,
names, boundaries, chunk ownership, map entries, padding, CRC, and all
unchanged bytes must match the expected transformation.

One-shot and recovery rules
===========================

The live primary and backup pair must be before/before, before/after, or
after/after.  These states cover a fresh update, backup-first recovery, and
idempotent completion.  Any other pair returns ``EUCLEAN`` before publication.

After request validation and live-pair classification, the driver consumes the
one update attempt immediately before the first provider write or flush.  A
failure before that point leaves the updater available.  Every later result
keeps it consumed until reboot, including an ``EIO`` or ``EUCLEAN`` result.
The driver disables ordinary writes and restores ``GD_READ_ONLY`` for every
consumed error.  A second call returns ``EALREADY``.

Publication follows this order:

1. Program and read back the backup header.
2. Flush, then read back the backup again.
3. Program and read back the primary header.
4. Flush, then read back the complete pair.

A provider error whose immediate readback contains the exact requested header
counts as a completed stage.  The ioctl returns zero only after the final
flush, an exact after/after readback, and installation of the new immutable
write fence.

Any nonzero result after CONSUMED becomes set requires inspection.  Userspace
must not retry UPDATE in the same boot.  A fresh recovery boot may classify
the live pair and resume a before/after or after/after state.

Read-only handoff
=================

Success clears the driver's disk-wide ``GD_READ_ONLY`` state.  It preserves
the parent bdev's local ``BD_READ_ONLY`` latch, so ``BLKROGET`` still reports
read-only.  UPDATE does not rescan partitions.

Userspace may issue one checked ``BLKRRPART`` on the same exclusive descriptor.
It must give every recreated child its own local read-only latch before it
clears the parent latch.  A later authorized operation may clear only the
chosen Linux or XBOOTLDR child.  The immutable fence continues to reject iOS,
unowned, padding, and header ranges.

Errors
======

``EPERM`` reports missing privilege.  ``EBADF`` reports an open mode other
than read-only.  ``EBUSY`` reports missing exclusivity or read-only latches.
``EROFS`` reports missing provider mutation support.  ``EOPNOTSUPP`` reports
an unsupported provider policy or table transformation.  ``ENODEV`` reports
the wrong geometry or a removed device.  ``EINVAL`` reports malformed envelope
or header data.  ``EFAULT`` reports a userspace copy failure.  ``EUCLEAN``
reports an unexpected live pair, torn write, or failed post-write proof.
``EIO`` reports a provider or durability failure that readback did not prove
as landed.  ``EALREADY`` reports the consumed per-boot latch.  ``ENOMEM``
reports a failed kernel allocation.

Other SFTL or provider errors may pass through.  Userspace must query CONSUMED
after every nonzero UPDATE result before it chooses a recovery action.
