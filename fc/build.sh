#!/bin/bash
# Builds and runs every test. Run from anywhere:  ~/drone_cube/fc/build.sh
set -e
cd "$(dirname "$0")"
FLAGS="-Wall -Wextra -Werror -Ilibs -Isim/quadsim -Ihal -Ivehicle/quad -Itests"

# Rule: flight code must never mention the simulator.
if grep -rn "quadsim\|hal_sim\|QuadSim" vehicle/ ; then echo "RULE BROKEN: flight code touches the simulator"; exit 1; fi
echo "rule check: flight code does not mention the simulator"

g++ $FLAGS tests/test_math.cpp -o test_math
g++ $FLAGS -DCFG_PATH='"derived.cfg"' tests/test_quadsim_openloop.cpp sim/quadsim/quadsim.cpp -o test_quadsim_openloop
g++ $FLAGS -DCFG_PATH='"derived.cfg"' tests/test_lockstep.cpp hal/hal_sim.cpp vehicle/quad/flight.cpp vehicle/quad/est.cpp sim/quadsim/quadsim.cpp -o test_lockstep
g++ $FLAGS -DCFG_PATH='"derived.cfg"' tests/test_sensors.cpp hal/hal_sim.cpp sim/quadsim/quadsim.cpp -o test_sensors
g++ $FLAGS -DCFG_PATH='"derived.cfg"' tests/test_estimator.cpp hal/hal_sim.cpp vehicle/quad/flight.cpp vehicle/quad/est.cpp sim/quadsim/quadsim.cpp -o test_estimator
g++ $FLAGS tools/demo_estimator.cpp hal/hal_sim.cpp vehicle/quad/flight.cpp vehicle/quad/est.cpp sim/quadsim/quadsim.cpp -o demo_estimator
g++ $FLAGS tools/demo_sensors.cpp hal/hal_sim.cpp sim/quadsim/quadsim.cpp -o demo_sensors
./test_math | tail -1
./test_quadsim_openloop | tail -1
./test_lockstep | tail -1
./test_sensors | tail -1
./test_estimator
