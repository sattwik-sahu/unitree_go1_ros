#!/bin/bash
# Isaac Sim's python.sh, minus the wrapper process: exec hands the container's
# stop signal to Python, so `go1_sim run --record` can save on shutdown.
set -e
ISAAC=/isaac-sim
export CARB_APP_PATH=$ISAAC/kit ISAAC_PATH=$ISAAC EXP_PATH=$ISAAC/apps RESOURCE_NAME=IsaacSim
source $ISAAC/setup_python_env.sh
export LD_PRELOAD=$ISAAC/kit/libcarb.so${LD_PRELOAD:+:$LD_PRELOAD}
exec $ISAAC/kit/python/bin/python3 -m go1_sim "$@"
