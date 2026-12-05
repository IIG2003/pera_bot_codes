module;

#include <CoreGraphics/CoreGraphics.h>
#include <ImageIO/ImageIO.h>
#include <cstdint>
#include <vector>

export module perabots.jpeg;

export namespace perabots {

struct DecodedImage {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> rgba; // 4 bytes per pixel (R,G,B,A)
};

// Hardware-accelerated macOS ImageIO JPEG -> RGBA8888 decoder
DecodedImage decode_jpeg_rgba(const uint8_t *data, size_t size) {
    DecodedImage out;
    if (!data || size < 4) return out;

    CFDataRef cf_data = CFDataCreateWithBytesNoCopy(
        kCFAllocatorDefault, data, static_cast<CFIndex>(size), kCFAllocatorNull);
    if (!cf_data) return out;

    CGImageSourceRef src = CGImageSourceCreateWithData(cf_data, nullptr);
    CFRelease(cf_data);
    if (!src) return out;

    CGImageRef cg_img = CGImageSourceCreateImageAtIndex(src, 0, nullptr);
    CFRelease(src);
    if (!cg_img) return out;

    out.width  = static_cast<int>(CGImageGetWidth(cg_img));
    out.height = static_cast<int>(CGImageGetHeight(cg_img));
    if (out.width > 0 && out.height > 0) {
        out.rgba.resize(static_cast<size_t>(out.width) * out.height * 4u);
        CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
        CGContextRef ctx = CGBitmapContextCreate(
            out.rgba.data(), out.width, out.height, 8, out.width * 4, cs,
            static_cast<uint32_t>(kCGImageAlphaPremultipliedLast) |
            static_cast<uint32_t>(kCGBitmapByteOrder32Big));
        if (ctx) {
            CGContextDrawImage(ctx, CGRectMake(0, 0, out.width, out.height), cg_img);
            CGContextRelease(ctx);
        } else {
            out.rgba.clear();
        }
        CGColorSpaceRelease(cs);
    }

    CGImageRelease(cg_img);
    return out;
}

} // namespace perabots
