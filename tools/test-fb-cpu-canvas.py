#!/usr/bin/env python3
"""Exercise the real CPU framebuffer row presenter on the Socrates panel geometry."""
import os
from pathlib import Path
import subprocess
import tempfile

KERNEL = Path(__file__).resolve().parents[1] / "xnu/files/iokit/Kernel"

SOURCE = r"""
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "MiniFramebufferScale.h"

#define __unused [[maybe_unused]]
#define NSEC_PER_MSEC 1000000
#define IONew(type, count) (new type[count])
#define IODelete(ptr, type, count) (delete[] ptr)
#define IOLockLock(...) ((void)0)
#define IOLockUnlock(...) ((void)0)
#define IOLockSleep(...) ((void)0)
#define IOLockWakeup(...) ((void)0)

using wait_result_t = int;
static uint32_t gFilter = 1;
static bool gRows = true;
static constexpr unsigned width = 1440, height = 3200, stride = width * 4;
static constexpr uint32_t untouched = 0xaabbccdd;

static uint64_t mach_absolute_time() { return 100 * NSEC_PER_MSEC; }
static void absolutetime_to_nanoseconds(uint64_t abs, uint64_t *ns) { *ns = abs; }
static struct {
    bool ready, drew;
    int32_t stale0, stale1, band0, band1;
} flip{};
#include "ActualFlipBand.inc"

struct MiniIOSurface {
    struct { uint32_t width, height, bytesPerRow; } info;
    std::vector<uint32_t> buffer;
    const uint8_t *pixels() { return reinterpret_cast<const uint8_t *>(buffer.data()); }
};

struct RowJob;
struct IOMobileFramebuffer {
    uint32_t fPanelWidth = width, fPanelHeight = height, fWidth = width, fHeight = height;
    uint32_t fRowBytes = stride, fThreads = 1, fHelpersStarted = 0, fHelpersBusy = 0;
    uint32_t fBlendRowSize = 0, *fBlendRow = nullptr, *fHelperBlend[7]{};
    uint32_t fColumn[width]{};
    uint16_t fColumnWeight[width]{};
    uint8_t *fBase;
    bool fSettling = false, fFilterFrame = false, fDiff = false, fDrewNearest = false, fSingleLayer = true;
    uint64_t fDiffPixels = 0, fStatBandRows = 0, fBandAt = 0, fHelperGeneration = 0;
    uint32_t fDiffLeft = ~0u, fDiffTop = ~0u, fDiffRight = 0, fDiffBottom = 0;
    uint32_t fRowHashSize = 0, fRowHashRows = 0, fWholeFrames = 0, fUnhashed = 0;
    uint32_t fStatUnchanged = 0, fStatUnhashed = 0;
    int32_t fRowHashGeometry[8]{}, fStatRowsFrom = -1, fStatRowsTo = -1;
    uint64_t *fRowHash = nullptr;
    const RowJob *fHelperJob = nullptr;

    explicit IOMobileFramebuffer(uint32_t *panel) : fBase(reinterpret_cast<uint8_t *>(panel)) {}
    ~IOMobileFramebuffer() { delete[] fBlendRow; delete[] fRowHash; }
    void drawRows(const RowJob *, int32_t, int32_t, uint32_t *);
    void drawLayer(MiniIOSurface *, const int32_t *, const int32_t *);
    static void helperMain(void *, wait_result_t);
    bool dirtyBand(RowJob *);
};

#include "MiniFramebufferRows.inc"

static MiniIOSurface picture(uint32_t w, uint32_t h, uint32_t bytesPerRow)
{
    MiniIOSurface surface{{w, h, bytesPerRow}, std::vector<uint32_t>(bytesPerRow / 4 * h, untouched)};
    for (uint32_t y = 0; y < h; y++)
        for (uint32_t x = 0; x < w; x++)
            surface.buffer[y * (bytesPerRow / 4) + x] = 0xff000000 | ((x * 3 & 255) << 16) |
                ((y * 5 & 255) << 8) | ((x + y) & 255);
    return surface;
}

static uint32_t interpolate(uint32_t from, uint32_t to, unsigned weight)
{
    uint32_t result = 0;
    for (unsigned shift = 0; shift < 32; shift += 8) {
        unsigned first = (from >> shift) & 255, second = (to >> shift) & 255;
        result |= ((first * (256 - weight) + second * weight) / 256) << shift;
    }
    return result;
}

static unsigned map256(int p, int source, int target)
{
    return std::clamp<int64_t>(((p * 2LL + 1) * source - target) * 128 / target, 0, (source - 1) * 256);
}

int main()
{
    std::vector<uint32_t> panel(width * height, untouched);
    IOMobileFramebuffer fb(panel.data());
    auto full = picture(width, height, stride + 64);
    int32_t defaultRect[4]{};
    fb.drawLayer(&full, defaultRect, defaultRect);
    for (unsigned y = 0; y < height; y++)
        assert(memcmp(&panel[y * width], &full.buffer[y * (width + 16)], stride) == 0);
    fb.drawLayer(&full, defaultRect, defaultRect);
    assert(fb.fStatUnchanged == 1);
    full.buffer[1800 * (width + 16) + 720] ^= 0x00ffffff;
    fb.drawLayer(&full, defaultRect, defaultRect);
    assert(panel[1800 * width + 720] == full.buffer[1800 * (width + 16) + 720]);
    assert(fb.fStatBandRows == height + 6);

    auto v57 = picture(1206, 2622, 4864);
    fb.fWidth = v57.info.width;
    fb.fHeight = v57.info.height;
    fb.drawLayer(&v57, defaultRect, defaultRect);
    for (int y = 0; y < (int)height; y++) {
        const unsigned srcY = map256(y, 2622, height);
        const auto top = &v57.buffer[(srcY / 256) * 1216];
        const auto bottom = &v57.buffer[std::min(srcY / 256 + 1, 2621u) * 1216];
        for (int x = 0; x < (int)width; x++) {
            const unsigned srcX = map256(x, 1206, width);
            const unsigned left = srcX / 256, right = std::min(left + 1, 1205u);
            const auto a = interpolate(top[left], bottom[left], srcY % 256);
            const auto b = interpolate(top[right], bottom[right], srcY % 256);
            assert(panel[y * width + x] == interpolate(a, b, srcX % 256));
        }
    }

    fb.fWidth = width;
    fb.fHeight = height;
    std::fill(panel.begin(), panel.end(), untouched);
    auto small = picture(8, 8, 64);
    const int32_t clipped[4]{-3, -2, 8, 8};
    fb.drawLayer(&small, defaultRect, clipped);
    for (unsigned y = 0; y < height; y++)
        for (unsigned x = 0; x < width; x++)
            assert(panel[y * width + x] == (y < 6 && x < 5 ? small.buffer[(y + 2) * 16 + x + 3] : untouched));

    const int32_t outside[][4]{{-24, 0, 16, 16}, {1450, 0, 16, 16},
        {0, -24, 16, 16}, {0, 3210, 16, 16}, {1440, 0, 16, 16}, {-16, 0, 16, 16}};
    const auto previous = panel;
    for (const auto &rect : outside)
        fb.drawLayer(&small, defaultRect, rect);
    assert(panel == previous);

    std::fill(panel.begin(), panel.end(), untouched);
    auto shifted = picture(30, 64, 128);
    const int32_t shiftedRect[4]{-3, -2, 30, 64};
    fb.drawLayer(&shifted, defaultRect, shiftedRect);
    assert(!flip.drew);
    shifted.buffer[30 * 32 + 5] ^= 0x00ffffff;
    std::fill(panel.begin(), panel.end(), untouched);
    flip = {true, false, 0, 100, INT32_MAX, INT32_MIN};
    const auto before = fb.fStatBandRows;
    fb.drawLayer(&shifted, defaultRect, shiftedRect);
    assert(flip.drew && flip.band0 == 26 && flip.band1 == 32);
    assert(fb.fStatBandRows - before == 62);
    for (unsigned y = 0; y < height; y++)
        for (unsigned x = 0; x < width; x++)
            assert(panel[y * width + x] == (y < 62 && x < 27 ? shifted.buffer[(y + 2) * 32 + x + 3] : untouched));

    puts("PASS Socrates CPU BGRA: padded 1:1, dirty rows, V57 scaling, clipping, and stale flip bands");
}
"""

with tempfile.TemporaryDirectory() as temporary:
    path = Path(temporary)
    source = path / "fb-cpu-canvas.cpp"
    source.write_text(SOURCE)
    flip = (KERNEL / "MiniFramebufferFlip.inc").read_text()
    start = flip.index("static void\nflip_band(")
    end = flip.index("\n}\n", start) + len("\n}\n")
    (path / "ActualFlipBand.inc").write_text(flip[start:end])
    binary = path / "fb-cpu-canvas"
    subprocess.run(
        [os.environ.get("CXX", "clang++"), "-std=c++17", "-O1", "-g", "-Wall",
         "-Wextra", "-Werror", "-Wno-sign-compare",
         "-fsanitize=address,undefined", "-I", str(path), "-I", str(KERNEL), str(source), "-o", str(binary)],
        check=True,
    )
    subprocess.run([str(binary)], check=True)
