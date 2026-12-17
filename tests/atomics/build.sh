#!/bin/sh
# Sourcing keeps $0 in this directory, so the common SMP builder embeds
# our cpu0.S and payload.c and accepts the same optional output directory.
. "$(dirname "$0")/../smp/build.sh"
