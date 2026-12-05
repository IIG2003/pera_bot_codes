set_project("perabots_esp32cam")

local fqbn    = "esp32:esp32:esp32cam:PartitionScheme=min_spiffs"
local inc_dir = path.absolute("../common")
local cflags  = "compiler.cpp.extra_flags=-I" .. inc_dir

target("esp32cam")
    set_kind("phony")
    on_build(function ()
        os.execv("arduino-cli", {"compile", "--fqbn", fqbn, "--build-property", cflags, "."})
    end)

task("flash")
    on_run(function ()
        import("core.base.option")
        local port = option.get("port") or "/dev/cu.usbserial-110"
        os.execv("arduino-cli", {"compile", "--upload", "-p", port, "--fqbn", fqbn, "--build-property", cflags, "."})
    end)
    set_menu {
        usage = "xmake flash [options]",
        description = "Compile and flash ESP32-CAM over USB",
        options = {
            {'p', "port", "kv", "/dev/cu.usbserial-110", "Serial port for ESP32-CAM"}
        }
    }

task("ota")
    on_run(function ()
        os.execv("python3", {"../ota_flash.py", "esp"})
    end)
    set_menu {
        usage = "xmake ota",
        description = "Compile and wirelessly OTA-flash ESP32-CAM via ESP32U dongle"
    }
