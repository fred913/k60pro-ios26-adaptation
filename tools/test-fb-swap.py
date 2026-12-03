#!/usr/bin/env python3
"""Check swap wire offsets and recovery after an unfinished frame."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "xnu/files/iokit/Kernel/MiniFramebufferSwap.h"

SOURCE = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "MiniFramebufferSwap.h"

struct WireLayout {
    unsigned size, id, surface, source, enabled, dest, set, cleared;
};

/* Independent wire positions from each system's SwapBegin/SetLayer/SwapEnd. */
static const WireLayout layouts[] = {
    {0x46c, 0x50, 0x54, 0x64, 0xa4, 0xc4, 0x104, 0x108},
    {0x588, 0x98, 0x9c, 0xac, 0xec, 0x10c, 0x14c, 0x150},
};

static void put(uint8_t *bytes, unsigned offset, uint32_t value)
{
    memcpy(bytes + offset, &value, sizeof(value));
}

static uint32_t word(const uint8_t *bytes, unsigned offset)
{
    uint32_t value;
    memcpy(&value, bytes + offset, sizeof(value));
    return value;
}

static void check_layout(const WireLayout &wire)
{
    uint8_t *allocation = (uint8_t *)malloc(wire.size + 1);
    assert(allocation);
    uint8_t *request = allocation + 1; /* The kernel also accepts unaligned input. */
    memset(request, 0xa7, wire.size);
    put(request, wire.id, 0x1234abcd);
    put(request, wire.set, 0xb);
    put(request, wire.cleared, 0x4);
    for (unsigned layer = 0; layer < 4; ++layer) {
        put(request, wire.surface + 4 * layer, layer == 2 ? 0 : 71 + layer);
        put(request, wire.enabled + 4 * layer, layer != 2);
        for (unsigned component = 0; component < 4; ++component) {
            put(request, wire.source + 16 * layer + 4 * component,
                (uint32_t)(-19 + (int)(100 * layer + 7 * component)));
            put(request, wire.dest + 16 * layer + 4 * component,
                (uint32_t)(-31 + (int)(200 * layer + 11 * component)));
        }
    }
    const uint8_t *payload = miniFramebufferSwapPayload(request, wire.size);
    assert(payload);
    assert(payload >= request && payload + SWAP_SIZE <= request + wire.size);
    uint8_t queued[SWAP_SIZE];
    memcpy(queued, payload, sizeof(queued)); /* Same copy size as present(). */
    assert(word(queued, SWAP_ID) == 0x1234abcd);
    assert(word(queued, SWAP_LAYERS_SET) == 0xb);
    assert(word(queued, SWAP_LAYERS_CLEARED) == 0x4);
    assert(SWAP_LAYERS == 4);
    for (unsigned layer = 0; layer < 4; ++layer) {
        assert(word(queued, SWAP_SURFACE(layer)) == (layer == 2 ? 0 : 71 + layer));
        assert(word(queued, SWAP_ENABLED(layer)) == (layer != 2));
        for (unsigned component = 0; component < 4; ++component) {
            assert(word(queued, SWAP_SOURCE(layer) + 4 * component) ==
                (uint32_t)(-19 + (int)(100 * layer + 7 * component)));
            assert(word(queued, SWAP_DEST(layer) + 4 * component) ==
                (uint32_t)(-31 + (int)(200 * layer + 11 * component)));
        }
    }
    free(allocation);
}

int main(void)
{
    for (const WireLayout &wire : layouts)
        check_layout(wire);
    uint8_t request[0x589] = {};
    for (uint32_t size = 0; size <= sizeof(request); ++size) {
        assert(miniFramebufferSwapPayload(NULL, size) == NULL);
        if (size != 0x46c && size != 0x588)
            assert(miniFramebufferSwapPayload(request, size) == NULL);
    }
    assert(miniFramebufferSwapPayload(request, UINT32_MAX) == NULL);
    puts("fb swap: both layouts, four layers, copy bounds and invalid inputs passed");
}
'''

QUEUE_SOURCE = r'''
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include "MiniFramebufferSwap.h"

#define __unused [[maybe_unused]]
#define NSEC_PER_MSEC 1000000
#define kMillisecondScale NSEC_PER_MSEC
#define SWAP_QUEUE 2
#define SWAP_GPU_MS 500

using AbsoluteTime = uint64_t;
using wait_result_t = int;
enum { THREAD_UNINT, THREAD_TIMED_OUT };
struct Finished {};
struct MiniIOSurface { uint32_t drawn; };
struct IOMobileFramebuffer {
    bool *fSwapLock;
    uint8_t fSwap[SWAP_QUEUE][SWAP_SIZE]{};
    MiniIOSurface *fSwapSurfaces[SWAP_QUEUE][SWAP_LAYERS]{};
    unsigned fSwapFirst = 0, fSwapsWaiting = 0, fStatLost = 0;
    uint64_t fStatWaiting = 0;
    bool fDrewNearest = false;
    void presenter();
    static void presenterMain(void *, wait_result_t);
    void show(const uint8_t *, MiniIOSurface **);
    void settle(const uint8_t *, MiniIOSurface **);
};

static IOMobileFramebuffer *framebuffer;
static unsigned gFilter, queueDepth, submitted, wakeups;
static uint64_t now;
static std::vector<uint32_t> shown, settled, dropped;

static uint32_t swapWord(const uint8_t *swap, unsigned offset)
{
    uint32_t word;
    memcpy(&word, swap + offset, sizeof(word));
    return word;
}

static void queue(uint32_t id)
{
    auto &fb = *framebuffer;
    assert(*fb.fSwapLock && fb.fSwapsWaiting < SWAP_QUEUE);
    unsigned slot = (fb.fSwapFirst + fb.fSwapsWaiting++) % SWAP_QUEUE;
    assert(fb.fSwapSurfaces[slot][0] == nullptr);
    memcpy(fb.fSwap[slot] + SWAP_ID, &id, sizeof(id));
    fb.fSwapSurfaces[slot][0] = new MiniIOSurface{id};
    submitted++;
}

static void IOLockLock(bool *lock) { assert(!*lock); *lock = true; }
static void IOLockUnlock(bool *lock) { assert(*lock); *lock = false; }
static void IOLockWakeup(bool *lock, void *, bool) { assert(*lock); wakeups++; }
static void IOLockSleep(bool *lock, void *, int)
{
    assert(*lock);
    if (submitted == 5)
        throw Finished{};
    queue(submitted + 1);
    if (queueDepth == 2 && submitted < 5)
        queue(submitted + 1);
}
static int IOLockSleepDeadline(bool *lock, void *, AbsoluteTime deadline, int)
{
    assert(*lock);
    if (submitted == 3) {
        queue(4);
        return THREAD_UNINT;
    }
    now = std::max(now, deadline);
    return THREAD_TIMED_OUT;
}

static uint64_t mach_absolute_time() { return now; }
static void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *time) { *time = ns; }
static void clock_interval_to_deadline(uint64_t count, uint64_t scale, AbsoluteTime *deadline)
{
    *deadline = now + count * scale;
}
static void redwood_tl(const char *, ...) {}
static void MiniIOSurfaceClearKept() {}
static void MiniIOSurfaceDrop(MiniIOSurface *surface)
{
    assert(!*framebuffer->fSwapLock);
    dropped.push_back(surface->drawn);
    delete surface;
}
static bool MiniIOSurfaceDrawn(MiniIOSurface *surface, unsigned milliseconds)
{
    assert(!*framebuffer->fSwapLock && framebuffer->fSwapsWaiting);
    if (surface->drawn != 4)
        return true;
    now += milliseconds * NSEC_PER_MSEC;
    return false;
}

#include "Presenter.inc"

void IOMobileFramebuffer::show(const uint8_t *swap, MiniIOSurface **surfaces)
{
    uint32_t id = swapWord(swap, SWAP_ID);
    assert(id != 4 && id == surfaces[0]->drawn && fSwapsWaiting && !*fSwapLock);
    shown.push_back(id);
    fDrewNearest = gFilter == 2 && !fFilterFrame;
    now += NSEC_PER_MSEC;
}

void IOMobileFramebuffer::settle(const uint8_t *swap, MiniIOSurface **surfaces)
{
    uint32_t id = swapWord(swap, SWAP_ID);
    assert(id == surfaces[0]->drawn && !*fSwapLock);
    settled.push_back(id);
}

int main(int argc, char **)
{
    gFilter = argc == 1 ? 1 : 2;
    queueDepth = argc == 3 ? 2 : 1;
    now = NSEC_PER_MSEC;
    bool locked = false;
    IOMobileFramebuffer fb{&locked};
    framebuffer = &fb;
    try {
        fb.presenter();
        assert(false);
    } catch (const Finished &) {}
    assert((shown == std::vector<uint32_t>{1, 2, 3, 5}));
    assert((settled == (gFilter == 2 ? std::vector<uint32_t>{3} : std::vector<uint32_t>{})));
    std::sort(dropped.begin(), dropped.end());
    assert((dropped == std::vector<uint32_t>{1, 2, 3, 4, 5}));
    assert(!fb.fSwapsWaiting && fb.fSwapFirst == 1 && wakeups == 5);
    assert(fb.fStatLost == 1 && fb.fStatWaiting == 500 * NSEC_PER_MSEC);
    printf("fb queue depth=%u filter=%u: timeout retires the frame and allows later frames\n", queueDepth, gFilter);
}
'''


def main():
    with tempfile.TemporaryDirectory() as temporary:
        directory = Path(temporary)
        pacing = (HEADER.parent / "MiniFramebufferPacing.inc").read_text()
        start = pacing.index("#define SETTLE_MS")
        end = pacing.index("/*\n * The frame on the panel once more", start)
        (directory / "Presenter.inc").write_text(pacing[start:end])
        for name, body, cases in (
            ("swap", SOURCE, [()]),
            ("queue", QUEUE_SOURCE, [(), ("filter=2",), ("filter=2", "depth=2")]),
        ):
            source = directory / f"{name}.cc"
            executable = directory / name
            source.write_text(body)
            subprocess.run([
                "clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-O1",
                "-fsanitize=address,undefined", "-I", str(HEADER.parent),
                str(source), "-o", str(executable),
            ], check=True)
            for args in cases:
                subprocess.run([str(executable), *args], check=True, timeout=5)


if __name__ == "__main__":
    main()
