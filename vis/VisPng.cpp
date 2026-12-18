#include "VisPng.h"

#include <cstdio>
#include <cstring>
#include <cerrno>
#include <png.h>

bool visLoadPngRGBA(const std::string& path, int* width, int* height,
                    std::vector<uint8_t>* rgba, std::string* error) {

    *width = 0;
    *height = 0;
    rgba->clear();

    FILE* fp = fopen(path.c_str(), "rb");
    if (fp == nullptr) {
        if (error != nullptr) *error = "cannot open " + path + ": " + strerror(errno);
        return false;
    }

    png_structp png = png_create_read_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    png_infop info = png == nullptr ? nullptr : png_create_info_struct(png);
    if (info == nullptr) {
        if (png != nullptr) png_destroy_read_struct(&png, nullptr, nullptr);
        fclose(fp);
        if (error != nullptr) *error = "libpng setup failed for " + path;
        return false;
    }

    // libpng reports decode errors by longjmp.  Everything the error path has to release is
    // declared before the jump target and is either null or fully constructed at that point.
    std::vector<png_bytep> row_pointers;
    if (setjmp(png_jmpbuf(png))) {
        png_destroy_read_struct(&png, &info, nullptr);
        fclose(fp);
        rgba->clear();
        if (error != nullptr) *error = "cannot decode " + path;
        return false;
    }

    png_init_io(png, fp);
    png_read_info(png, info);

    int image_width = (int)png_get_image_width(png, info);
    int image_height = (int)png_get_image_height(png, info);
    png_byte color_type = png_get_color_type(png, info);
    png_byte bit_depth = png_get_bit_depth(png, info);

    // Normalise whatever the file holds to 8-bit RGBA.
    if (bit_depth == 16) png_set_strip_16(png);
    if (color_type == PNG_COLOR_TYPE_PALETTE) png_set_palette_to_rgb(png);
    if (color_type == PNG_COLOR_TYPE_GRAY && bit_depth < 8) png_set_expand_gray_1_2_4_to_8(png);
    if (png_get_valid(png, info, PNG_INFO_tRNS)) png_set_tRNS_to_alpha(png);
    if (color_type == PNG_COLOR_TYPE_RGB
     || color_type == PNG_COLOR_TYPE_GRAY
     || color_type == PNG_COLOR_TYPE_PALETTE) {
        png_set_filler(png, 0xFF, PNG_FILLER_AFTER);
    }
    if (color_type == PNG_COLOR_TYPE_GRAY || color_type == PNG_COLOR_TYPE_GRAY_ALPHA) {
        png_set_gray_to_rgb(png);
    }
    png_read_update_info(png, info);

    bool ok = image_width > 0 && image_height > 0
           && png_get_rowbytes(png, info) == (png_size_t)image_width * 4;
    if (ok) {
        rgba->resize((size_t)image_width * image_height * 4);
        row_pointers.resize((size_t)image_height);
        for (int y = 0; y < image_height; y++) {
            row_pointers[(size_t)y] = rgba->data() + (size_t)y * image_width * 4;
        }
        png_read_image(png, row_pointers.data());
        *width = image_width;
        *height = image_height;
    }
    else if (error != nullptr) {
        *error = path + " did not convert to 8-bit RGBA";
    }

    png_destroy_read_struct(&png, &info, nullptr);
    fclose(fp);
    return ok;
}
