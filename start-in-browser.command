#!/bin/bash
# The same as start-simulator.command, without the Webots window: the control panel with its 3D view opens in the browser.
exec "$(dirname "$0")/start-simulator.command" --browser "$@"
