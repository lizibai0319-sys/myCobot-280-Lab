#!/bin/bash
set -eu
cd "$(dirname "$0")"
if [ "$#" -eq 0 ]; then set -- --gui; fi
exec /bin/bash macos/run.sh "$@"
