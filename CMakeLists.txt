cmake_minimum_required(VERSION 3.25)

project(rov_control LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(CMAKE_CROSSCOMPILING)
    enable_language(ASM)
    set(CMAKE_C_EXTENSIONS ON)
    add_subdirectory(firmware)
else()
    include(CTest)
    add_subdirectory(tests)
endif()
