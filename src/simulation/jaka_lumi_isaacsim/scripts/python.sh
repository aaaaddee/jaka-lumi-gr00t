#!/bin/bash
# Script to call the Isaac Sim Python interpreter.
#
# Searches for Isaac Sim in the following locations (in order):
#   1. $ISAAC_SIM_PATH environment variable
#   2. $HOME/isaac-sim (dash-separated)
#   3. $HOME/isaacsim (underscore-less, sometimes used)
#   4. $HOME/.local/share/ov/pkg/isaac-sim-*
#   5. $HOME/.local/share/ov/pkg/isaac_sim-*
#
# Usage: python.sh <script_path> [args...]
#   If <script_path> is relative, it's resolved relative to this script's directory.

CUR_SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

# Prepend CUR_SCRIPT_DIR to any relative argument path
NEW_ARGS=""
for arg in "$@"; do
    if [[ "$arg" != /* ]] && [[ -f "$CUR_SCRIPT_DIR/$arg" ]]; then
        NEW_ARGS="${NEW_ARGS} ${CUR_SCRIPT_DIR}/${arg}"
    else
        NEW_ARGS="${NEW_ARGS} ${arg}"
    fi
done

# 1. Respect ISAAC_SIM_PATH env var
if [[ -n "$ISAAC_SIM_PATH" && -f "$ISAAC_SIM_PATH/python.sh" ]]; then
    pushd "$ISAAC_SIM_PATH" > /dev/null
    ./python.sh $NEW_ARGS
    EXIT=$?
    popd > /dev/null
    exit $EXIT
fi

# 2. $HOME/isaac-sim (most common)
if [[ -f $HOME/isaac-sim/python.sh ]]; then
    pushd $HOME/isaac-sim > /dev/null
    ./python.sh $NEW_ARGS
    EXIT=$?
    popd > /dev/null
    exit $EXIT
fi

# 3. $HOME/isaacsim
if [[ -f $HOME/isaacsim/python.sh ]]; then
    pushd $HOME/isaacsim > /dev/null
    ./python.sh $NEW_ARGS
    EXIT=$?
    popd > /dev/null
    exit $EXIT
fi

# 4. ~/.local/share/ov/pkg/isaac-sim-* (dash-separated)
ISAAC_SIM_DIR=""
for d in $(ls -d $HOME/.local/share/ov/pkg/isaac-sim-* 2>/dev/null | sort -V); do
    ISAAC_SIM_DIR="$d"
    break
done

# 5. ~/.local/share/ov/pkg/isaac_sim-* (underscore-separated, old)
if [[ -z "$ISAAC_SIM_DIR" ]]; then
    for d in $(ls -d $HOME/.local/share/ov/pkg/isaac_sim-* 2>/dev/null | sort -V); do
        ISAAC_SIM_DIR="$d"
        break
    done
fi

if [[ -n "$ISAAC_SIM_DIR" && -f "$ISAAC_SIM_DIR/python.sh" ]]; then
    pushd "$ISAAC_SIM_DIR" > /dev/null
    ./python.sh $NEW_ARGS
    EXIT=$?
    popd > /dev/null
    exit $EXIT
fi

echo "No valid Isaac Sim installation found." >&2
echo "Please install Isaac Sim to one of the following locations:" >&2
echo "  - Set ISAAC_SIM_PATH env var, e.g. export ISAAC_SIM_PATH=\$HOME/isaac-sim" >&2
echo "  - Install to $HOME/isaac-sim" >&2
echo "  - Install to $HOME/.local/share/ov/pkg/isaac-sim-*" >&2
exit 1
