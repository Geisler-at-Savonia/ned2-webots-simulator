#!/bin/bash
# The same as start-simulator.command, with the conveyor belt and IR sensor on the table.
exec "$(dirname "$0")/start-simulator.command" ned2_conveyor.wbt
