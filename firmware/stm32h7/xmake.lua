set_project("perabots_stm32h7")

target("stm32h7")
    set_kind("phony")
    on_build(function ()
        os.execv("cmake", {"-B", "build", "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release"})
        os.execv("cmake", {"--build", "build"})
    end)
    on_clean(function ()
        os.rm("build")
    end)

task("flash")
    on_run(function ()
        os.execv("cmake", {"-B", "build", "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release"})
        os.execv("cmake", {"--build", "build"})
        os.execv("openocd", {
            "-f", "interface/stlink.cfg",
            "-f", "target/stm32h7x.cfg",
            "-c", "program build/perabots_stm32h7.elf verify reset exit"
        })
    end)
    set_menu {
        usage = "xmake flash",
        description = "Build and flash STM32H743 via ST-Link V2"
    }

task("ota")
    on_run(function ()
        os.execv("python3", {"../ota_flash.py", "stm32"})
    end)
    set_menu {
        usage = "xmake ota",
        description = "Build and wirelessly OTA-flash STM32H743 via ESP-NOW"
    }

task("test")
    on_run(function ()
        os.execv("./test_board.sh", {})
    end)
    set_menu {
        usage = "xmake test",
        description = "Run live STM32H743 hardware verification test"
    }
