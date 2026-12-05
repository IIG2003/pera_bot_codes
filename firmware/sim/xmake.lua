-- PeraBots SIL: real firmware compiled for macOS against the hardware shim (sim/shim)
set_project("perabots-sim")
set_languages("c++20")
add_rules("mode.release")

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
