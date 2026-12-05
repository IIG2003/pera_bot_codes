set_project("perabots_espnow_dongle")

local fqbn    = "esp32:esp32:esp32"
local inc_dir = path.absolute("../common")
local cflags  = "compiler.cpp.extra_flags=-I" .. inc_dir

target("espnow_dongle")
    set_kind("phony")
    on_build(function ()
        os.execv("arduino-cli", {"compile", "--fqbn", fqbn, "--build-property", cflags, "."})
    end)

task("flash")
    on_run(function ()
        import("core.base.option")
        local port = option.get("port") or "/dev/cu.usbserial-0001"
        os.execv("arduino-cli", {"compile", "--upload", "-p", port, "--fqbn", fqbn, "--build-property", cflags, "."})
    end)
    set_menu {
        usage = "xmake flash [options]",
        description = "Compile and flash ESP32U wireless dongle over USB",
        options = {
            {'p', "port", "kv", "/dev/cu.usbserial-0001", "Serial port for ESP32U dongle"}
        }
    }
