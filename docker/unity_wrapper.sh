#!/bin/bash
# Installed in place of /UniLace/UniLace/Build/<Scene>.x86_64 (the real player is <Scene>.real with a
# <Scene>.real_Data -> <Scene>_Data symlink). Adds headless/low-cost player options, because the upstream
# Python scripts start the players without arguments. Override with UNITY_ARGS.
SELF=$(readlink -f "$0"); DIR=$(dirname "$SELF"); NAME=$(basename "$SELF" .x86_64)
RES=${DEMO_RES:-640x360}
DEFAULT_ARGS="-force-vulkan -screen-fullscreen 0 -screen-width ${RES%x*} -screen-height ${RES#*x} -screen-quality Low -job-worker-count 2"
LOG=${UNITY_LOG_DIR:-/tmp/unity_logs}/${NAME}.log
mkdir -p "$(dirname "$LOG")"
echo "[unity_wrapper] $NAME ${UNITY_ARGS:-$DEFAULT_ARGS} -logFile $LOG" >&2
# The player's log file is block-buffered (lines appear minutes late or only at exit), so log to stdout
# through a pseudo-terminal (line-buffered) and tee it into $LOG.
ARGS="${UNITY_ARGS:-$DEFAULT_ARGS} -logFile - $*"
script -qfec "$DIR/$NAME.real $ARGS" /dev/null 2>&1 | sed -u "s/\r$//" > "$LOG"
