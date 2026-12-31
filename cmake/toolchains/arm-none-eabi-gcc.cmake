# Portable Arm GNU Toolchain file for STM32F405RGTx (Cortex-M4F)

set(CMAKE_SYSTEM_NAME               Generic)
set(CMAKE_SYSTEM_PROCESSOR          arm)

set(CMAKE_TRY_COMPILE_TARGET_TYPE   STATIC_LIBRARY)

set(TOOLCHAIN_PREFIX arm-none-eabi-)

set(_toolchain_hints)
if(DEFINED ENV{ARM_GCC_TOOLCHAIN_DIR} AND NOT "$ENV{ARM_GCC_TOOLCHAIN_DIR}" STREQUAL "")
    list(APPEND _toolchain_hints "$ENV{ARM_GCC_TOOLCHAIN_DIR}/bin")
endif()

find_program(ARM_GCC_EXECUTABLE
    NAMES ${TOOLCHAIN_PREFIX}gcc
    HINTS ${_toolchain_hints}
    REQUIRED
)
find_program(ARM_GXX_EXECUTABLE
    NAMES ${TOOLCHAIN_PREFIX}g++
    HINTS ${_toolchain_hints}
    REQUIRED
)
find_program(ARM_OBJCOPY_EXECUTABLE
    NAMES ${TOOLCHAIN_PREFIX}objcopy
    HINTS ${_toolchain_hints}
    REQUIRED
)
find_program(ARM_SIZE_EXECUTABLE
    NAMES ${TOOLCHAIN_PREFIX}size
    HINTS ${_toolchain_hints}
    REQUIRED
)

set(CMAKE_C_COMPILER   "${ARM_GCC_EXECUTABLE}")
set(CMAKE_ASM_COMPILER "${ARM_GCC_EXECUTABLE}")
set(CMAKE_CXX_COMPILER "${ARM_GXX_EXECUTABLE}")
set(CMAKE_OBJCOPY      "${ARM_OBJCOPY_EXECUTABLE}" CACHE FILEPATH "Arm objcopy")
set(CMAKE_SIZE         "${ARM_SIZE_EXECUTABLE}" CACHE FILEPATH "Arm size")

set(CMAKE_C_COMPILER_ID   GNU)
set(CMAKE_CXX_COMPILER_ID GNU)

set(CMAKE_EXECUTABLE_SUFFIX_ASM ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_C   ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_CXX ".elf")

# MCU-specific flags for STM32F405RGTx (Cortex-M4 with single-precision FPU)
set(TARGET_FLAGS "-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard")

set(CMAKE_C_FLAGS_INIT   "${TARGET_FLAGS} -Wall -fdata-sections -ffunction-sections")
set(CMAKE_ASM_FLAGS_INIT "${TARGET_FLAGS} -x assembler-with-cpp -MMD -MP")
set(CMAKE_CXX_FLAGS_INIT "${TARGET_FLAGS} -Wall -fdata-sections -ffunction-sections -fno-rtti -fno-exceptions -fno-threadsafe-statics")

set(CMAKE_C_FLAGS_DEBUG_INIT     "-O0 -g3")
set(CMAKE_C_FLAGS_RELEASE_INIT   "-Os -g0")
set(CMAKE_CXX_FLAGS_DEBUG_INIT   "-O0 -g3")
set(CMAKE_CXX_FLAGS_RELEASE_INIT "-Os -g0")

set(_exe_linker_flags "${TARGET_FLAGS} --specs=nano.specs -Wl,--gc-sections -Wl,--print-memory-usage")
if(DEFINED STM32_LINKER_SCRIPT AND NOT "${STM32_LINKER_SCRIPT}" STREQUAL "")
    string(APPEND _exe_linker_flags " -T \"${STM32_LINKER_SCRIPT}\"")
endif()
set(CMAKE_EXE_LINKER_FLAGS_INIT "${_exe_linker_flags}")
