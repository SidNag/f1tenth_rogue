#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
lock_jobs && setup_ros || exit 1
if job_running bringup; then
  echo "bringup already running"
  exit 0
fi
start_bringup
