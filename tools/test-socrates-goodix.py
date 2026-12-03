#!/usr/bin/env python3
"""Feed controller frames through the Goodix decoder and observe touch events."""
from pathlib import Path
import subprocess
import tempfile


source = (Path(__file__).resolve().parents[1] / "xnu/files/bsd/dev/redwood_goodix.c").read_text()
definitions = "\n".join(line for line in source.splitlines()
                        if line.startswith(("#define GOODIX_MAX_TOUCHES", "#define GOODIX_STATUS_",
                                            "#define GOODIX_REQUEST_RESET")))
checksum = source[source.index("static bool\ngoodix_checksum_ok"):source.index("static uint32_t\nle32")]
decoder = source[source.index("/* What has been seen so far"):source.index('#include "redwood_focaltech_private.h"')]
preamble = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum { REDWOOD_TOUCH_DOWN, REDWOOD_TOUCH_MOVE, REDWOOD_TOUCH_UP };
static bool board_socrates = true;
static uint32_t max_x = 14400, max_y = 32000, touch_address = 0x10308;
static uint8_t frame[8 + 8 * 10 + 2];
static unsigned resets, acknowledgements, events;
static bool bus_responds = true, body_responds = true;
static struct { uint32_t type, id, x, y; } last[16];
static void touch_reset(void) { resets++; }
static bool goodix_coordinate_mode(void) { return true; }

static void redwood_touch_post(uint32_t type, uint32_t id, uint32_t x, uint32_t y)
{
    assert(events < sizeof(last) / sizeof(last[0]));
    last[events].type = type;
    last[events].id = id;
    last[events].x = x;
    last[events++].y = y;
}

static bool goodix_read(uint32_t address, uint8_t *data, uint32_t size)
{
    assert(address == touch_address || address == touch_address + 8);
    if (!bus_responds || (address != touch_address && !body_responds)) {
        return false;
    }
    memcpy(data, frame + (address - touch_address), size);
    return true;
}

static bool goodix_write(uint32_t address, const uint8_t *data, uint32_t size)
{
    assert(address == touch_address && size == 1 && data[0] == 0);
    acknowledgements++;
    frame[0] = 0;
    return true;
}
"""
cases = r"""
static void stamp(uint8_t *data, unsigned size)
{
    unsigned sum = 0;
    for (unsigned i = 0; i < size - 2; i++) {
        sum += data[i];
    }
    data[size - 2] = sum & 255;
    data[size - 1] = sum >> 8;
}

static void send(unsigned status, unsigned count)
{
    frame[0] = status;
    frame[2] = count;
    stamp(frame, 8);
    if (status == GOODIX_STATUS_TOUCH && count && count <= GOODIX_MAX_TOUCHES) {
        stamp(frame + 8, count * 8 + 2);
    }
    goodix_poll();
}

static void finger(unsigned slot, unsigned id, unsigned x, unsigned y)
{
    uint8_t *item = frame + 8 + 8 * slot;
    item[0] = id << 4;
    item[2] = x & 255; item[3] = x >> 8;
    item[4] = y & 255; item[5] = y >> 8;
}

int main(void)
{
    finger(0, 0, 7200, 16000);
    finger(1, 9, 14400, 32000);
    send(GOODIX_STATUS_TOUCH, 2);
    assert(events == 2 && goodix_touching());
    assert(last[0].type == REDWOOD_TOUCH_DOWN && last[0].x == 32767 && last[0].y == 32767);
    assert(last[1].id == 9 && last[1].x == 65535 && last[1].y == 65535);
    goodix_poll(); /* Silence is neither a frame nor a lift. */
    assert(events == 2 && acknowledgements == 1 && goodix_touching());

    finger(1, 0, 350, 650); /* Neither record may change state on duplicate IDs. */
    send(GOODIX_STATUS_TOUCH, 2);
    assert(events == 2 && seen.bad == 1 && contact[9].down && contact[0].x == 32767);
    finger(1, 10, 60, 100);
    send(GOODIX_STATUS_TOUCH, 2);
    assert(events == 2 && seen.bad == 2 && contact[9].down);
    body_responds = false;
    send(GOODIX_STATUS_TOUCH, 3);
    assert(events == 2 && seen.bad == 2 && acknowledgements == 3);
    bus_responds = false;
    goodix_poll();
    assert(events == 2 && acknowledgements == 3);
    bus_responds = body_responds = true;

    finger(0, 9, 14200, 32000);
    send(GOODIX_STATUS_TOUCH, 1);
    assert(events == 4 && last[2].type == REDWOOD_TOUCH_MOVE && last[2].id == 9);
    assert(last[3].type == REDWOOD_TOUCH_UP && last[3].id == 0 && last[3].x == 32767);
    send(GOODIX_STATUS_TOUCH, 0);
    assert(events == 5 && last[4].type == REDWOOD_TOUCH_UP && last[4].id == 9 && !goodix_touching());
    goodix_poll();
    assert(events == 5);

    finger(0, 1, 123, 456);
    send(GOODIX_STATUS_TOUCH, 1);
    send(GOODIX_STATUS_REQUEST, GOODIX_REQUEST_RESET);
    assert(events == 7 && resets == 1 && !goodix_touching() && last[6].id == 1);

    board_socrates = false;
    send(GOODIX_STATUS_TOUCH, 1);
    send(GOODIX_STATUS_TOUCH, 0);
    assert(events == 8 && goodix_touching());
    send(GOODIX_STATUS_TOUCH, 0);
    assert(events == 9 && !goodix_touching());
    puts("PASS Socrates Goodix: moving and lifting, malformed frames, silence, reset, and legacy debounce");
}
"""

with tempfile.TemporaryDirectory(prefix="socrates-goodix-") as directory:
    src, binary = Path(directory) / "check.c", Path(directory) / "check"
    src.write_text("\n".join((preamble, definitions, checksum, decoder, cases)))
    subprocess.run(["clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    str(src), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
