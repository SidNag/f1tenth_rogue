#!/usr/bin/env bash
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
if (($# == 0)); then
  set -- pp ppbag imuodom bringup
fi
for name in "$@"; do
  case "$name" in pp|ppbag|imuodom|bringup) ;; *) echo "Unknown drive job: $name" >&2; exit 1;; esac
done
lock_jobs || exit 1
status=0
for name in "$@"; do stop_job "$name" || status=1; done
exit "$status"
