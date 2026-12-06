set_project("perabots")

-- Unified xmake workspace for PeraBots 2026 (zero nested xmake calls)
local common_inc = path.absolute("common")
local esp_cflags = "compiler.cpp.extra_flags=-I" .. common_inc

target("stm32h7")
    set_kind("phony")
    on_build(function ()
        os.execv("cmake", {"-S", "stm32h7", "-B", "stm32h7/build", "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release"})
        os.execv("cmake", {"--build", "stm32h7/build"})
    end)

target("esp32cam")
    set_kind("phony")
    on_build(function ()
        os.execv("arduino-cli", {"compile", "--fqbn", "esp32:esp32:esp32cam:PartitionScheme=min_spiffs",
                                 "--output-dir", "esp32cam/build",
                                 "--build-property", esp_cflags, "esp32cam"})
    end)

target("espnow_dongle")
    set_kind("phony")
    on_build(function ()
        os.execv("arduino-cli", {"compile", "--fqbn", "esp32:esp32:esp32",
                                 "--output-dir", "espnow-dongle/build",
                                 "--build-property", esp_cflags, "espnow-dongle"})
    end)

task("flash")
    on_run(function ()
        import("core.base.option")
        local which = option.get("target") or "stm32h7"
        local port  = option.get("port")
        if which == "stm32h7" or which == "stm32" then
            os.execv("cmake", {"-S", "stm32h7", "-B", "stm32h7/build", "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release"})
            os.execv("cmake", {"--build", "stm32h7/build"})
            os.execv("openocd", {"-f", "interface/stlink.cfg", "-f", "target/stm32h7x.cfg",
                                 "-c", "program stm32h7/build/perabots_stm32h7.elf verify reset exit"})
        elseif which == "esp32cam" or which == "esp" then
            os.execv("arduino-cli", {"compile", "--upload", "-p", port or "/dev/cu.usbserial-110",
                                     "--fqbn", "esp32:esp32:esp32cam:PartitionScheme=min_spiffs", "--build-property", esp_cflags, "esp32cam"})
        elseif which == "espnow_dongle" or which == "dongle" then
            os.execv("arduino-cli", {"compile", "--upload", "-p", port or "/dev/cu.usbserial-0001",
                                     "--fqbn", "esp32:esp32:esp32", "--build-property", esp_cflags, "espnow-dongle"})
        else
            raise("Unknown target: " .. which .. " (use stm32h7, esp32cam, or dongle)")
        end
    end)
    set_menu {
        usage = "xmake flash [options] <stm32h7|esp32cam|dongle>",
        description = "Build and flash STM32H743, ESP32-CAM, or ESP32U dongle",
        options = {
            {'p', "port", "kv", nil, "Optional serial port override"},
            {nil, "target", "v", "stm32h7", "Target: stm32h7, esp32cam, or dongle"}
        }
    }

task("ota")
    on_run(function ()
        import("core.base.option")
        os.execv("python3", {"ota_flash.py", option.get("target") or "stm32"})
    end)
    set_menu {
        usage = "xmake ota <stm32|esp>",
        description = "Wirelessly OTA-flash STM32H743 or ESP32-CAM over AES-128 ESP-NOW",
        options = {
            {nil, "target", "v", "stm32", "Target: stm32 or esp"}
        }
    }

task("studio")
    on_run(function ()
        os.execv("xmake", {"run", "-P", "studio"})
    end)
    set_menu {
        usage = "xmake studio",
        description = "Build and launch PeraBots Studio GUI"
    }

task("sim")
    on_run(function ()
        import("core.base.option")
        os.execv("xmake", {"build", "-P", "sim"})
        local args = {"sim/simrun.py"}
        for _, a in ipairs(option.get("args") or {}) do table.insert(args, a) end
        os.execv("python3", args)
    end)
    set_menu {
        usage = "xmake sim [-- simrun options]",
        description = "Software-in-the-loop: run the real ESP32-CAM + dongle firmware on this Mac with fault injection",
        options = {
            {nil, "args", "vs", nil, "Options for sim/simrun.py, e.g. --duration 3600 --rssi -83 --studio"}
        }
    }
