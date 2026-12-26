#!/bin/sh
# Simulates the logic analyzer. Needs a C++ compiler and yosys (see build.sh)
set -e
cd "$(dirname "$0")"
YOSYS=$(command -v yosys || command -v yowasp-yosys)
mkdir -p build
$YOSYS -q -p "read_verilog la.v; hierarchy -top la; write_cxxrtl -header build/la_sim.cc"
# CXXRTL is the folder with cxxrtl/cxxrtl.h of yosys
[ -n "$CXXRTL" ] || CXXRTL=$(yosys-config --datdir)/include/backends/cxxrtl/runtime
${CXX:-g++} -std=c++17 -O2 -w -I. -I"$CXXRTL" la_test.cpp build/la_sim.cc -o build/la_test
./build/la_test
