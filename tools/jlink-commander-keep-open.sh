#!/bin/sh
#
# Run J-Link Commander with a standard input that never reaches its end.
#
# The RTT terminal of RIOT (dist/tools/jlink/jlink.sh term-rtt) starts J-Link
# Commander in the background as RTT server, hence without standard input.
# Recent J-Link versions exit as soon as their input ends, which closes the
# RTT server before the terminal connects to it.
#
# Usage: jlink-commander-keep-open.sh <J-Link Commander arguments>

# A FIFO opened for both reading and writing never returns an end of file
fifo=$(mktemp -u "${TMPDIR:-/tmp}/jlink_stdin.XXXXXX")
mkfifo "${fifo}"
exec 3<>"${fifo}"
rm "${fifo}"

# Keep the PID of this script, which the caller kills to stop the server
exec JLinkExe "$@" <&3
