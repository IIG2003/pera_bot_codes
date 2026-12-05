set_project("perabots-studio")
set_version("0.1.0")
set_languages("c++23")
add_rules("mode.debug", "mode.release")

-- Use Homebrew LLVM for full C++23 module support (clang-scan-deps)
set_toolchains("llvm", { sdkdir = "/opt/homebrew/opt/llvm" })

target("perabots_studio")
    set_kind("binary")
    set_policy("build.c++.modules", true)

    add_files("src/*.cppm", "src/*.cpp")

    -- Homebrew raylib 6.0 + macOS system frameworks
    add_includedirs("/opt/homebrew/include")
    add_linkdirs("/opt/homebrew/lib")
    add_links("raylib")
    add_frameworks("Cocoa", "IOKit", "CoreVideo", "OpenGL", "ImageIO", "CoreGraphics")
    add_cxflags("-Wall", "-Wextra")
