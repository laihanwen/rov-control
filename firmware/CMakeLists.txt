set(STM32_HAL_SOURCES
    core/Src/system_stm32f4xx.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_iwdg.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
    drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
)

add_library(stm32f4_hal OBJECT ${STM32_HAL_SOURCES})
target_compile_definitions(stm32f4_hal PUBLIC
    USE_HAL_DRIVER
    STM32F405xx
    $<$<CONFIG:Debug>:DEBUG>
)
target_include_directories(stm32f4_hal PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/core/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/STM32F4xx_HAL_Driver/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/STM32F4xx_HAL_Driver/Inc/Legacy
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/CMSIS/Device/ST/STM32F4xx/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/CMSIS/Include
)

set(CORE_SOURCES
    core/Src/main.c
    core/Src/gpio.c
    core/Src/iwdg.c
    core/Src/tim.c
    core/Src/usart.c
    core/Src/stm32f4xx_it.c
    core/Src/stm32f4xx_hal_msp.c
    core/Src/syscalls.c
    core/Src/sysmem.c
)

set(APP_SOURCES
    app/Src/Mate.c
    app/Src/Move.c
    app/Src/PID.c
    app/Src/RC.c
    app/Src/imu.c
    app/Src/telemetry.c
)

add_executable(rov_firmware
    ${CORE_SOURCES}
    ${APP_SOURCES}
    startup/startup_stm32f405xx.s
)
target_include_directories(rov_firmware PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/app/Inc
)
target_link_libraries(rov_firmware PRIVATE stm32f4_hal m)

set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/linker/STM32F405XX_FLASH.ld")
set(MAP_FILE "${CMAKE_CURRENT_BINARY_DIR}/rov_firmware.map")
target_link_options(rov_firmware PRIVATE
    "-T${LINKER_SCRIPT}"
    "-Wl,-Map=${MAP_FILE}"
)
set_target_properties(rov_firmware PROPERTIES
    SUFFIX ".elf"
    ADDITIONAL_CLEAN_FILES "${MAP_FILE}"
)

add_custom_command(TARGET rov_firmware POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex "$<TARGET_FILE:rov_firmware>" "${CMAKE_CURRENT_BINARY_DIR}/rov_firmware.hex"
    COMMAND ${CMAKE_OBJCOPY} -O binary "$<TARGET_FILE:rov_firmware>" "${CMAKE_CURRENT_BINARY_DIR}/rov_firmware.bin"
    COMMAND ${CMAKE_SIZE} "$<TARGET_FILE:rov_firmware>"
    COMMENT "Generating rov_firmware.hex / rov_firmware.bin and printing size"
)
