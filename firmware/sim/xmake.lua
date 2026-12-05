-- PeraBots SIL: real firmware compiled for macOS against the hardware shim (sim/shim)
set_project("perabots-sim")
set_languages("c++20")
add_rules("mode.release")
-- Always output to sim/bin, wherever `xmake build -P sim` is run from (simrun.py reads sim/bin)
set_targetdir("$(scriptdir)/bin")

local function board(name, defs)
    target(name)
        set_kind("binary")
        add_files("shim/sim_core.cpp")
        add_includedirs("shim", "../common")
        add_frameworks("CoreFoundation", "CoreGraphics", "ImageIO")
        add_cxflags("-Wno-unused-parameter", "-Wno-deprecated-declarations")
        defs()
end

board("cam_sim", function ()
    add_files("../esp32cam/src/camera_app.cpp", "../esp32cam/src/espnow_ota.cpp", "../esp32cam/src/vision_cv.cpp")
    add_includedirs("../esp32cam/src")
end)

board("dongle_sim", function ()
    add_files("../espnow-dongle/src/dongle_app.cpp")
end)

-- STM32H743 app (C++23 modules) on the register/HAL model in stm32shim/
target("stm32_sim")
    set_kind("binary")
    set_languages("c11", "c++23")
    set_toolchains("llvm", { sdkdir = "/opt/homebrew/opt/llvm" })
    set_policy("build.c++.modules", true)
    add_defines("PB_SIM")
    add_files("stm32shim/stm32_core.cpp",
              "../stm32h7/app/app_main.cpp",
              "../stm32h7/app/drivers/*.cppm",
              "../stm32h7/app/third_party/fatfs/ff.c")
    add_includedirs("stm32shim", "../stm32h7/app", "../stm32h7/app/drivers", "../stm32h7/app/third_party/fatfs")
    add_cxflags("-Wno-unused-parameter", "-Wno-deprecated-volatile", "-Wno-unused-function")

target("sd_tool")
    set_kind("binary")
    set_languages("c11", "c++20")
    add_defines("PB_SIM")
    add_files("stm32shim/sd_tool.cpp", "../stm32h7/app/third_party/fatfs/ff.c")
    add_includedirs("../stm32h7/app/third_party/fatfs")
