#!/usr/bin/env bash
# rsync's "remote shell" at the lab host itself (scripts/ops/local_mode.sh): rsync calls it as `<this> <host> <command ...>`;
# the command is run here, as the lab account in its home. A user@host destination comes as `-l <user> <host> ...`.
while [ $# -gt 0 ]; do case "$1" in -l|-p|-o) shift 2;; -*) shift;; *) break;; esac; done
shift   # the host
if [ "$(id -un)" = "${LAB_ACCOUNT:-dev}" ] && [ "${TELEOP_LOCAL_SUDO:-}" != 1 ]; then cd && exec "$@"; fi
exec sudo -n -u "${LAB_ACCOUNT:-dev}" -H -- bash -c 'cd; exec "$@"' _ "$@"
