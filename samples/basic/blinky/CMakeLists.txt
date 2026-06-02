# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

list(APPEND ZEPHYR_EXTRA_MODULES
	${CMAKE_CURRENT_SOURCE_DIR}/modules/lib/tflite-micro)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(blinky)

# TFLM uses C++, so compile app sources as a mixed C/C++ target.
target_sources(app PRIVATE
	src/main.c
	src/ml_inference.cpp
	src/path_b_model_data.cpp
)
