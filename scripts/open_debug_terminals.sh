#!/usr/bin/env bash
set -e
script_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
source "$script_dir/env.sh"
# Each bash wrapper receives paths as positional args; no eval or path interpolation.
gnome-terminal --title='Cablebot mock' -- bash -c '"$1/cablebot.sh" mock; exec bash' _ "$script_dir"
gnome-terminal --title='Cablebot status' -- bash -c '"$1/cablebot.sh" status; exec bash' _ "$script_dir"
gnome-terminal --title='Cablebot step controls' -- bash -c 'source "$1/env.sh" || exit 1; cd "$CABLEBOT_ROOT"; echo "Use scripts/cablebot.sh next (one stage), run, stop, reset"; exec bash' _ "$script_dir"
