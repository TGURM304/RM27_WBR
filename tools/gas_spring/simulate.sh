#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../.."
p=app/task/chassis
mkdir -p build/gas-sim
g++ -std=c++23 -Wall -Wextra -Werror -Wno-missing-field-initializers -O2 \
    -I"$p" -I"$p/controller" -I"$p/observer" -Icomponents/controller/include \
    tools/gas_spring/simulate.cc "$p/gas_spring_test.cc" "$p/alg/gas_spring.cc" "$p/controller/leg_vmc.cc" \
    "$p/observer/leg_data_observer.cc" components/controller/src/lowpass_filter.cc \
    -o build/gas-sim/simulate
build/gas-sim/simulate build/gas-sim/simulated.bin
