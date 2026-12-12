cmake_minimum_required(VERSION 3.28)

set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake")

project(perabots_stm32h7 LANGUAGES C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_SCAN_FOR_MODULES ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(TARGET_NAME ${PROJECT_NAME})
option(PB_COMPETITION_MODE "Competition autonomous mode: 2s power-on auto-start + OLED/K2 launches full run A" ON)

# App sources & C++23 module units
file(GLOB_RECURSE APP_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/app/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/*.cpp"
)
file(GLOB_RECURSE APP_MODULES
    "${CMAKE_CURRENT_SOURCE_DIR}/app/*.cppm"
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/stm32cubemx/CMakeLists.txt")
    add_executable(${TARGET_NAME} ${APP_SOURCES})
    add_subdirectory(cmake/stm32cubemx)
    target_link_libraries(${TARGET_NAME} stm32cubemx)
    target_link_options(${TARGET_NAME} PRIVATE
        "--specs=nano.specs"
        "--specs=nosys.specs"
        "-T${CMAKE_CURRENT_SOURCE_DIR}/STM32H743xx_FLASH.ld"
        "-Wl,-Map=${CMAKE_BINARY_DIR}/${TARGET_NAME}.map,--cref"
        "-Wl,--print-memory-usage"
    )
else()
    add_executable(${TARGET_NAME}
        "${CMAKE_CURRENT_SOURCE_DIR}/bsp/startup_stm32h743xx.s"
        ${APP_SOURCES}
    )
    target_compile_options(${TARGET_NAME} PRIVATE -ffreestanding)
    target_link_options(${TARGET_NAME} PRIVATE
        "-nostdlib"
        "-T${CMAKE_CURRENT_SOURCE_DIR}/linker/STM32H743VITX_FLASH.ld"
        "-Wl,-Map=${CMAKE_BINARY_DIR}/${TARGET_NAME}.map,--cref"
    )
endif()

if(APP_MODULES)
    target_sources(${TARGET_NAME}
        PUBLIC FILE_SET CXX_MODULES FILES ${APP_MODULES}
    )
endif()

target_compile_definitions(${TARGET_NAME} PRIVATE
    PB_COMPETITION_MODE=$<BOOL:${PB_COMPETITION_MODE}>
)

target_include_directories(${TARGET_NAME} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/app"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/drivers"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/control"
    "${CMAKE_CURRENT_SOURCE_DIR}/app/third_party/fatfs"
)

# microSD logger: SDMMC1 HAL driver (not part of the CubeMX-generated source list)
target_sources(${TARGET_NAME} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_sd.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_sd_ex.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_sdmmc.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_delayblock.c"
)

# Generate .bin and .hex + print flash/RAM usage
add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${TARGET_NAME}> ${CMAKE_BINARY_DIR}/${TARGET_NAME}.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${TARGET_NAME}> ${CMAKE_BINARY_DIR}/${TARGET_NAME}.hex
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${TARGET_NAME}>
    COMMENT "Generating .bin/.hex and printing firmware size"
)
