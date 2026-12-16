# Sourced by run.sh and build.sh with WORKSPACE set to the workspace root.
# If the workspace has a pixi environment (the native macOS setup, see
# README.md next to this file), enter it; otherwise do nothing, so Linux
# machines keep using their system ROS.
#
# The environment comes from `pixi shell-hook --json` (the variables after
# running the environment's activation scripts) rather than the bash hook,
# which also sources completion scripts that macOS's bash 3.2 can't parse.

if [[ -f "$WORKSPACE/pixi.toml" && -z "${PIXI_PROJECT_ROOT:-}" ]]; then
    PIXI="$(command -v pixi || echo "$HOME/.pixi/bin/pixi")"
    PIXI_PYTHON="$WORKSPACE/.pixi/envs/default/bin/python3"
    if [[ ! -x "$PIXI" || ! -x "$PIXI_PYTHON" ]]; then
        echo "[ERROR] $WORKSPACE/pixi.toml exists but pixi or its environment"
        echo "        isn't installed. See src/project/pixi/README.md."
        exit 1
    fi
    PIXI_EXPORTS="$("$PIXI" shell-hook --manifest-path "$WORKSPACE/pixi.toml" \
        --json | "$PIXI_PYTHON" -c '
import json, shlex, sys
variables = json.load(sys.stdin)["environment_variables"]
for name, value in variables.items():
    print("export %s=%s" % (name, shlex.quote(value)))')" || exit 1
    eval "$PIXI_EXPORTS"
    unset PIXI_EXPORTS PIXI_PYTHON
fi
