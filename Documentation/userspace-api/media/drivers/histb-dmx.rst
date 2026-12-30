.. SPDX-License-Identifier: GPL-2.0

HiSTB transport stream replay
=============================

A GK6323V100C with an enabled demultiplexer and no connected external TS
input exposes a memory-fed DVB adapter. Its input comes from userspace,
so no tuner or frontend device is needed. Boards with physical TS inputs
retain their existing adapters and DVB software replay path.

Open ``/dev/dvb/adapterN/demux0`` and configure a filter before writing.
For transport packets, use ``DMX_SET_PES_FILTER`` with ``DMX_IN_DVR``,
``DMX_OUT_TSDEMUX_TAP``, ``DMX_PES_OTHER`` and ``DMX_IMMEDIATE_START``.
Write the 188-byte MPEG transport stream to ``dvr0`` opened for writing.
Read matching packets from the demux file descriptor. For live feeds,
drain output concurrently. A write can split a packet or contain multiple
packets. Closing the writer discards an incomplete packet and leaves
already submitted packets available to running filters.

Hardware selects the requested PIDs before writing the recording queue.
A wildcard PID of ``0x2000`` selects the entire multiplex. Linux DVB core
dispatches the resulting packets to individual filters and assembles
sections for ``DMX_SET_FILTER``. Stop the old filters before switching
streams. Network reception, RTP depayloading and service selection
remain with the application.
