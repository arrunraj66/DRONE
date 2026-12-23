// tileimg.h: read one tile picture (PNG, JPEG or PNM) into plain RGBA bytes (piece M6b). Uses stb_image (public domain,
// third_party/stb/stb_image.h). Include this header from ONE source file of a program: it holds the stb code itself.
#pragma once
#include <cstring>
#include <string>
#include <vector>
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#define STBI_ONLY_JPEG
#define STBI_ONLY_PNM
#include "stb_image.h"

namespace tiles {

struct Image { int w = 0, h = 0;  std::vector<unsigned char> rgba; };

// false when the file is missing, not a picture, or absurdly large (a tile is 256 or 512 pixels; we accept up to 2048)
inline bool decode_file(const std::string& path, Image& out) {
    int w = 0, h = 0, n = 0;
    unsigned char* px = stbi_load(path.c_str(), &w, &h, &n, 4);
    if (!px) return false;
    const bool ok = w > 0 && h > 0 && w <= 2048 && h <= 2048;
    if (ok) { out.w = w;  out.h = h;  out.rgba.assign(px, px + (size_t)w * h * 4); }
    stbi_image_free(px);
    return ok;
}

}  // namespace tiles
