# 以下配置必须保持正确顺序，以便 CMake 正常构建工程。
cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(butterfly)
