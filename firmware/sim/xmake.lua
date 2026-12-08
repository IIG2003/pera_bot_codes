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
-- stm32_sim = KATI, Design 4 "Pocket" (PB_DESIGN=4, robot_geometry.hpp); stm32_sim_d4 = the same build (old name)
for _, v in ipairs({{"stm32_sim", 4}, {"stm32_sim_d4", 4}}) do
target(v[1])
    add_defines("PB_DESIGN=" .. v[2])
    set_kind("binary")
    set_languages("c11", "c++23")
    if is_host("macosx") then
        set_toolchains("llvm", { sdkdir = "/opt/homebrew/opt/llvm" })
    else   -- Linux (sim/cloud/modal_regress.py): the image's LLVM
        set_toolchains("llvm", { sdkdir = os.getenv("LLVM_DIR") or "/usr/lib/llvm-19" })
    end
    set_policy("build.c++.modules", true)
    add_defines("PB_SIM", "PB_T1_TRACE")
    add_files("stm32shim/stm32_core.cpp",
              "../stm32h7/app/app_main.cpp",
              "../stm32h7/app/drivers/*.cppm",
              "../stm32h7/app/third_party/fatfs/ff.c")
    add_includedirs("stm32shim", "../stm32h7/app", "../stm32h7/app/drivers", "../stm32h7/app/control", "../stm32h7/app/third_party/fatfs")
    add_cxflags("-Wno-unused-parameter", "-Wno-deprecated-volatile", "-Wno-unused-function")
    -- MuJoCo physics (SIM_PHYS=1): linked in when the framework is installed (brew install --cask mujoco)
    add_files("stm32shim/phys_mujoco.cpp")
    on_load(function (target)
        local fw = "/Applications/MuJoCo.app/Contents/Frameworks"
        local libs = os.files(fw .. "/mujoco.framework/Versions/A/libmujoco.*.dylib")
        if #libs > 0 then
            target:add("defines", "PB_MUJOCO")
            target:add("cxflags", "-F" .. fw, {force = true})              -- <mujoco/mujoco.h>
            target:add("ldflags", libs[1], "-Wl,-rpath," .. fw, {force = true})   -- install name: @rpath/mujoco.framework/...
        end
        -- Linux / cloud: MUJOCO_DIR = the mujoco Python package (it ships include/ and libmujoco.so.*)
        local md = os.getenv("MUJOCO_DIR")
        if md then
            local so = os.files(md .. "/libmujoco.so*")
            if #so > 0 then
                target:add("defines", "PB_MUJOCO")
                target:add("cxflags", "-I" .. md .. "/include", {force = true})
                target:add("ldflags", so[1], "-Wl,-rpath," .. md, {force = true})
            end
        end
    end)
end

-- Drive-train check: kinematic model vs MuJoCo on identical pin-level commands
target("phys_check")
    set_kind("binary")
    set_languages("c++20")
    add_files("stm32shim/phys_check.cpp", "stm32shim/phys_mujoco.cpp")
    add_includedirs("stm32shim")
    on_load(function (target)
        local fw = "/Applications/MuJoCo.app/Contents/Frameworks"
        local libs = os.files(fw .. "/mujoco.framework/Versions/A/libmujoco.*.dylib")
        if #libs > 0 then
            target:add("defines", "PB_MUJOCO")
            target:add("cxflags", "-F" .. fw, {force = true})
            target:add("ldflags", libs[1], "-Wl,-rpath," .. fw, {force = true})
        end
    end)

target("sd_tool")
    set_kind("binary")
    set_languages("c11", "c++20")
    add_defines("PB_SIM")
    add_files("stm32shim/sd_tool.cpp", "../stm32h7/app/third_party/fatfs/ff.c")
    add_includedirs("../stm32h7/app/third_party/fatfs")

-- Motion-control trainer: the firmware's controller (stm32h7/app/control/motion_ctrl.hpp) on 1000s of
-- randomised MuJoCo scenarios. Driven by sim/train/tune.py; records runs for preview_3d.py --replay
target("motion_bench")
    set_kind("binary")
    set_languages("c++20")
    add_files("train/motion_bench.cpp")
    add_includedirs("../stm32h7/app/control")
    on_load(function (target)
        local fw = "/Applications/MuJoCo.app/Contents/Frameworks"
        local libs = os.files(fw .. "/mujoco.framework/Versions/A/libmujoco.*.dylib")
        target:add("cxflags", "-F" .. fw, {force = true})
        if #libs > 0 then target:add("ldflags", libs[1], "-Wl,-rpath," .. fw, {force = true}) end
    end)
