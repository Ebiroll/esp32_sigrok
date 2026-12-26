# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS components/libscpi)
# Only build what main needs (components/emul_ip is for the old QEMU setup)
set(COMPONENTS main)
# PlatformIO reads its build flags from its own __pio_env component, which it
# adds to its copy of ESP-IDF, so it must not be trimmed away
if(EXISTS "$ENV{IDF_PATH}/components/__pio_env")
    list(APPEND COMPONENTS __pio_env)
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(sigrok)
