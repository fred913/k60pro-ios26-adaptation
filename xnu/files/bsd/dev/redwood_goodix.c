/*
 * The touch screen of the POCO X5 Pro (redwood): either a Goodix GT9916 ("Berlin-D") or a
 * FocalTech FT3680 on the SPI bus of the SoC's serial engine 13, as a source of touches for
 * /dev/redwood-touch (sys/redwood_input.h). Only with the boot-arg touchscreen=1 for this phone,
 * or touchscreen=2 for the REDMI K90 (annibale), whose numbers are all in the table near the end.
 *
 * There is no clock, pin, regulator or SPI framework in this kernel, so the driver does all of
 * it itself, in the order the vendor's Linux drivers do:
 *   power    the chip's I/O supply is LDO2 of the PM8350C, switched through RPMh (one request
 *            written into the "always on" processor's command slots); the analog supply is
 *            behind a GPIO
 *   clocks   the serial engine's three clocks, by vote in the global clock controller
 *   pins     four GPIOs to the serial engine, plus reset, interrupt and the analog supply switch
 *   SPI      the serial engine ("GENI") in FIFO mode, polled; or, if the engine cannot be used,
 *            the same four pins driven by hand
 *   panel    GPIO96=1 and GPIO68=0 identify the FocalTech variant; everything else is Goodix,
 *            the same discriminator the vendor sm8350-kernel-OKX uses
 *   chip     Goodix: find where it keeps the touch report, then read it when the IRQ line signals;
 *            FocalTech: read the report at register 0x01 with FTS 5.x SPI framing (cmd 0xC1 for
 *            read, 0xC0 for write, two-byte CRC-16/Kermit)
 * No interrupt is used: a thread looks at the interrupt line 125 times a second (boot-arg
 * touch_poll_us=N: every N microseconds instead of 8000), and on the K90 at the edge the TLMM
 * latched for it (int_latch_on). With touch_lat=1 a line for every report
 * read ("tl: c before US seen US read US": the look before, the look that found the line low, the
 * report read), for measuring how long a touch takes to show (tools/latency.py).
 *
 * Register layouts: Linux drivers/spi/spi-geni-qcom.c, drivers/soc/qcom/{qcom-geni-se,rpmh-rsc,
 * cmd-db}.c, drivers/clk/qcom/gcc-sc7280.c, drivers/pinctrl/qcom/pinctrl-sc7280.c,
 * drivers/input/touchscreen/{goodix_berlin_*,focaltech_touch/focaltech_core}.c, and the phone's
 * own device tree.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/redwood_input.h>
#include <sys/systm.h>

extern void redwood_tl(const char *format, ...) __printflike(1, 2);

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);

#include "redwood_touch_bus_private.h"

/* ---- the Goodix chip ------------------------------------------------------------------------------- */

#define GOODIX_FW_VERSION       0x10014         /* 28 bytes */
#define GOODIX_IC_INFO          0x10070         /* a 16-bit length, then that many bytes */
#define GOODIX_MAX_READ         1024
#define GOODIX_MAX_TOUCHES      10
#define GOODIX_STATUS_TOUCH     0x80
#define GOODIX_STATUS_REQUEST   0x40
#define GOODIX_REQUEST_RESET    3

static uint8_t spi_tx[8 + GOODIX_MAX_READ], spi_rx[8 + GOODIX_MAX_READ];
static uint32_t touch_address, command_address;
static const char *report_rate = "240";        /* what the status line says (touch_rate=480) */
static uint32_t max_x = 10800, max_y = 24000;   /* the device tree's; the chip may say otherwise */

static bool
goodix_read(uint32_t address, uint8_t *data, uint32_t length)
{
	if (length > GOODIX_MAX_READ) {
		return false;
	}
	spi_tx[0] = 0xf1;
	spi_tx[1] = (uint8_t)(address >> 24);
	spi_tx[2] = (uint8_t)(address >> 16);
	spi_tx[3] = (uint8_t)(address >> 8);
	spi_tx[4] = (uint8_t)address;
	spi_tx[5] = spi_tx[6] = spi_tx[7] = 0xff;
	memset(spi_tx + 8, 0, length);
	if (!spi_transfer(spi_tx, spi_rx, 8 + length)) {
		return false;
	}
	memcpy(data, spi_rx + 8, length);
	return true;
}

static bool
goodix_write(uint32_t address, const uint8_t *data, uint32_t length)
{
	if (length > GOODIX_MAX_READ) {
		return false;
	}
	spi_tx[0] = 0xf0;
	spi_tx[1] = (uint8_t)(address >> 24);
	spi_tx[2] = (uint8_t)(address >> 16);
	spi_tx[3] = (uint8_t)(address >> 8);
	spi_tx[4] = (uint8_t)address;
	memcpy(spi_tx + 5, data, length);
	return spi_transfer(spi_tx, NULL, 5 + length);
}

/* The chip's blocks end in the 16-bit sum of their bytes; all zeros or all ones is no answer at all. */
static bool
goodix_checksum_ok(const uint8_t *data, uint32_t length)
{
	uint32_t sum = 0;
	bool blank = true;

	if (length < 2) {
		return false;
	}
	for (uint32_t i = 0; i < length - 2; i++) {
		sum += data[i];
		blank &= data[i] == 0 || data[i] == 0xff;
	}
	return !blank && (uint16_t)sum == (uint16_t)(data[length - 2] | data[length - 1] << 8);
}

static uint16_t
le16(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

static uint32_t
le32(const uint8_t *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

static void
touch_reset(void)
{
	gpio_set(PIN_RESET, false);
	sleep_ms(2);
	gpio_set(PIN_RESET, true);
	sleep_ms(100);
}

/* Is the chip there and running its firmware? Finds where it keeps the touch report. */
static bool
goodix_probe(bool verbose)
{
	static uint8_t info[GOODIX_MAX_READ];
	uint8_t version[28];
	uint32_t length, offset;

	if (!goodix_read(GOODIX_FW_VERSION, version, sizeof(version))) {
		return false;
	}
	if (!goodix_checksum_ok(version, sizeof(version))) {
		if (verbose) {
			printf("goodix: no valid firmware version: %02x %02x %02x %02x %02x %02x %02x %02x ... %02x %02x\n",
			    version[0], version[1], version[2], version[3], version[4], version[5], version[6], version[7],
			    version[26], version[27]);
		}
		return false;
	}
	printf("goodix: chip \"%.6s\", firmware \"%.8s\" %02x.%02x.%02x.%02x, sensor %u\n", (const char *)version,
	    (const char *)version + 10, version[18], version[19], version[20], version[21], version[23]);

	if (!goodix_read(GOODIX_IC_INFO, info, 2)) {
		return false;
	}
	length = le16(info);
	if (length < 40 || length >= GOODIX_MAX_READ || !goodix_read(GOODIX_IC_INFO, info, length) ||
	    !goodix_checksum_ok(info, length)) {
		printf("goodix: bad chip description (length %u)\n", length);
		return false;
	}
	/* the length, the version (16 bytes), the features (10), four counts, then five lists of 16-bit numbers */
	offset = 2 + 16 + 10 + 4;
	for (int i = 0; i < 5; i++) {
		if (offset >= length) {
			return false;
		}
		offset += 1 + 2u * info[offset];
	}
	if (offset + 48 + 2 > length) {
		printf("goodix: chip description too short (%u, lists end at %u)\n", length, offset);
		return false;
	}
	touch_address = le32(info + offset + 44);
	command_address = le32(info + offset + 0);      /* (the "misc" part: the command buffer comes first) */
	if (offset + 122 + 20 + 2 <= length) {
		uint16_t x = le16(info + offset + 122 + 16), y = le16(info + offset + 122 + 18);

		if (x && y) {
			max_x = x;
			max_y = y;
		}
	}
	printf("goodix: touch report at %#x, coordinates up to %u x %u\n", touch_address, max_x, max_y);
	return touch_address != 0;
}

/*
 * A command to the chip (Android's brl_send_cmd(): goodix_brl_hw.c of the phone's kernel): sixteen
 * bytes at the command address -- state, acknowledgement, length, command, its data, and the sum of
 * the bytes from the length on -- then the acknowledgement looked for, 0x80 when done.
 */
#define GOODIX_CMD_HIGH_RATE    0xc0            /* data 1: report 480 times a second instead of 240 (Xiaomi's game mode) */
#define GOODIX_ACK_OK           0x80
#define GOODIX_ACK_BUSY         0x02

static bool
goodix_command(uint8_t command, uint16_t data, unsigned data_bytes)
{
	uint8_t buffer[16], answer[16];
	uint32_t sum;

	if (command_address == 0 || data_bytes < 1 || data_bytes > 2) {
		return false;
	}
	memset(buffer, 0, sizeof(buffer));
	buffer[2] = 4 + data_bytes;
	buffer[3] = command;
	buffer[4] = (uint8_t)data;
	buffer[5] = (uint8_t)(data >> 8);
	sum = buffer[2] + buffer[3] + buffer[4] + (data_bytes == 2 ? buffer[5] : 0);
	buffer[4 + data_bytes] = (uint8_t)sum;
	buffer[5 + data_bytes] = (uint8_t)(sum >> 8);
	for (int attempt = 0; attempt < 6; attempt++) {
		if (!goodix_write(command_address, buffer, sizeof(buffer))) {
			return false;
		}
		for (int look = 0; look < 6; look++) {
			if (!goodix_read(command_address, answer, sizeof(answer))) {
				return false;
			}
			if (answer[1] == GOODIX_ACK_OK) {
				return true;
			}
			sleep_ms(1);
			if (answer[1] != GOODIX_ACK_BUSY && answer[1] != 0) {
				break;
			}
		}
	}
	return false;
}

/* Xiaomi GT9916K THP firmware needs raw frames disabled before coordinates are enabled. */
static bool
goodix_coordinate_mode(void)
{
	return !board_annibale || (goodix_command(0x90, 0x0002, 2) && goodix_command(0x91, 0x01, 1));
}

/* What has been seen so far: said once a minute, so that the end of the log always tells. */
static struct {
	uint32_t polls, reports, touches, bad, last_x, last_y;
} seen;

/* Which fingers were down in the last report, and where. */
static struct {
	bool down, seen;
	uint32_t missed;
	uint32_t x, y;
} contact[GOODIX_MAX_TOUCHES];
static uint32_t flip;           /* boot-arg touch_flip: 1 = mirror left-right, 2 = mirror top-bottom */

static bool
goodix_report(const uint8_t *touches, uint32_t count)
{
	static unsigned shown;

	if (board_socrates) {
		uint32_t ids = 0;
		for (uint32_t i = 0; i < count; i++) {
			uint8_t status = touches[8 * i];
			uint32_t id = status >> 4, kind = status & 0xf;
			if (kind == 1 || kind == 3) { /* stylus */
				continue;
			}
			if (id >= GOODIX_MAX_TOUCHES || (ids & (1u << id))) {
				return false;
			}
			ids |= 1u << id;
		}
	}
	for (int i = 0; i < GOODIX_MAX_TOUCHES; i++) {
		contact[i].seen = false;
	}
	for (uint32_t i = 0; i < count; i++) {
		const uint8_t *t = touches + 8 * i;
		uint32_t id = t[0] >> 4, kind = t[0] & 0xf;
		uint32_t x = le16(t + 2), y = le16(t + 4);

		if (id >= GOODIX_MAX_TOUCHES || kind == 1 || kind == 3) {       /* 1 and 3: a stylus */
			continue;
		}
		if (shown < 40) {
			shown++;
			printf("goodix: finger %u at %u, %u (of %u x %u)\n", id, x, y, max_x, max_y);
		}
		seen.touches++;
		seen.last_x = x;
		seen.last_y = y;
		x = x >= max_x ? 65535 : x * 65535 / max_x;
		y = y >= max_y ? 65535 : y * 65535 / max_y;
		if (flip & 1) {
			x = 65535 - x;
		}
		if (flip & 2) {
			y = 65535 - y;
		}
		contact[id].seen = true;
		contact[id].missed = 0;
		if (!contact[id].down) {
			redwood_touch_post(REDWOOD_TOUCH_DOWN, id, x, y);
		} else if (contact[id].x != x || contact[id].y != y) {
			redwood_touch_post(REDWOOD_TOUCH_MOVE, id, x, y);
		}
		contact[id].down = true;
		contact[id].x = x;
		contact[id].y = y;
	}
	/* Socrates sends complete contact frames. Legacy boards keep their debounce. */
	for (uint32_t id = 0; id < GOODIX_MAX_TOUCHES; id++) {
		if (contact[id].down && !contact[id].seen) {
			if (board_socrates || ++contact[id].missed >= 2) {
				contact[id].down = false;
				contact[id].missed = 0;
				redwood_touch_post(REDWOOD_TOUCH_UP, id, contact[id].x, contact[id].y);
			}
		}
	}
	return true;
}

static bool
goodix_touching(void)
{
	for (uint32_t i = 0; i < GOODIX_MAX_TOUCHES; i++) {
		if (contact[i].down) {
			return true;
		}
	}
	return false;
}


/* Read the report if there is one, and tell the chip it has been read. */
static void
goodix_poll(void)
{
	static uint8_t report[8 + 8 * GOODIX_MAX_TOUCHES + 2];
	static unsigned bad;
	const uint8_t zero = 0;
	const uint32_t first = 8 + 8 * 2 + 2;           /* the header and two fingers: all there is, most of the time */
	uint32_t count;

	seen.polls++;
	if (!goodix_read(touch_address, report, first) || report[0] == 0) {
		return;
	}
	seen.reports++;
	count = report[2] & 0xf;
	if ((report[0] & GOODIX_STATUS_TOUCH) && count > 2 && count <= GOODIX_MAX_TOUCHES &&
	    !goodix_read(touch_address + 8, report + 8, 8 * count + 2)) {
		return;
	}
	goodix_write(touch_address, &zero, 1);
	if (!goodix_checksum_ok(report, 8)) {
		seen.bad++;
		if (bad++ < 8) {
			printf("goodix: bad report header: %02x %02x %02x %02x %02x %02x %02x %02x\n", report[0], report[1],
			    report[2], report[3], report[4], report[5], report[6], report[7]);
		}
		return;
	}
	if (report[0] & GOODIX_STATUS_REQUEST) {
		if ((report[2] & 0xf) == GOODIX_REQUEST_RESET || report[2] == GOODIX_REQUEST_RESET) {
			printf("goodix: the chip asks to be reset\n");
			if (board_socrates) {
				goodix_report(NULL, 0);
			}
			touch_reset();
			goodix_coordinate_mode();
		}
		return;
	}
	if (!(report[0] & GOODIX_STATUS_TOUCH)) {
		return;
	}
	if (count > GOODIX_MAX_TOUCHES || (count && !goodix_checksum_ok(report + 8, count * 8 + 2)) ||
	    !goodix_report(report + 8, count)) {
		seen.bad++;
		if (bad++ < 8) {
			printf("goodix: bad report (%u touches)\n", count);
		}
	}
}

#include "redwood_focaltech_private.h"

/* Which touch chip is on this board. */
enum touch_chip { TOUCH_GOODIX, TOUCH_FOCALTECH };
static enum touch_chip touch_chip;

static enum touch_chip
touch_chip_detect(void)
{
	if (pin_ft_id == NO_STRAP || pin_gx_id == NO_STRAP) {
		return TOUCH_GOODIX;   /* this phone has one touch chip and no way to tell: annibale's is a Goodix */
	}
	gpio_configure(PIN_FOCALTECH_ID, 0, PULL_NONE, 2, false);
	gpio_configure(PIN_GOODIX_ID, 0, PULL_NONE, 2, false);
	if (gpio_get(PIN_GOODIX_ID) && !gpio_get(PIN_FOCALTECH_ID)) {
		return TOUCH_FOCALTECH;
	}
	return TOUCH_GOODIX;
}

static bool
chip_probe(bool verbose)
{
	if (touch_chip == TOUCH_FOCALTECH) {
		return focaltech_probe(verbose);
	}
	touch_reset();
	return goodix_probe(verbose);
}

static void
chip_poll(void)
{
	if (touch_chip == TOUCH_FOCALTECH) {
		focaltech_poll();
	} else {
		goodix_poll();
	}
}

static bool
chip_touching(void)
{
	if (touch_chip == TOUCH_FOCALTECH) {
		return focaltech_touching();
	}
	return goodix_touching();
}


/* ---- all of it together ---------------------------------------------------------------------------- */

static void
show_state(const char *when)
{
	printf("goodix: %s: votes %#x, clocks %#x %#x %#x, rate cfg %#x dfs %#x; pins cs/clk/mosi/miso cfg %#x %#x %#x %#x,"
	    " reset %#x/%u, int %#x/%u, avdd %#x/%u, straps %u %u\n", when, rd(GCC_VOTE), rd(GCC_QUP1_M_AHB_CBCR),
	    rd(GCC_QUP1_S_AHB_CBCR), rd(board_annibale ? A_SE2_HALT : GCC_QUP1_SE5_CBCR), rd(board_annibale ? A_QSPI_REF_CFG : GCC_QUP1_SE5_CFG), board_annibale ? 0 : rd(GCC_QUP1_SE5_DFSR), rd(GPIO_CFG(PIN_CS)),
	    rd(GPIO_CFG(PIN_CLK)), rd(GPIO_CFG(PIN_MOSI)), rd(GPIO_CFG(PIN_MISO)), rd(GPIO_CFG(PIN_RESET)),
	    rd(GPIO_IO(PIN_RESET)), rd(GPIO_CFG(PIN_INT)), rd(GPIO_IO(PIN_INT)), rd(GPIO_CFG(PIN_AVDD)), rd(GPIO_IO(PIN_AVDD)),
	    pin_ft_id == NO_STRAP ? 0 : gpio_get(PIN_FOCALTECH_ID), pin_gx_id == NO_STRAP ? 0 : gpio_get(PIN_GOODIX_ID));
}

/* Power the chip up from nothing, in the vendor driver's order. */
static void
power_on(void)
{
	gpio_output(PIN_RESET, false, PULL_UP, 8);
	gpio_configure(PIN_INT, 0, PULL_UP, 8, false);
	io_supply_on();
	sleep_ms(3);
	if (board_socrates) {
		/* K60 Pro's analog supply is ldob14, not a GPIO switch. */
		avdd_supply_on();
	} else {
		gpio_output(PIN_AVDD, true, PULL_NONE, 2);
	}
	sleep_ms(15);
}

static void
use_engine_pins(void)
{
	gpio_configure(PIN_MISO, PIN_FUNCTION_SPI, PULL_NONE, 6, false);
	gpio_configure(PIN_MOSI, PIN_FUNCTION_SPI, PULL_NONE, 6, false);
	gpio_configure(PIN_CLK, PIN_FUNCTION_SPI, PULL_NONE, 6, false);
	gpio_configure(PIN_CS, PIN_FUNCTION_SPI, PULL_NONE, 6, false);
}

static const char *
chip_name(void)
{
	return touch_chip == TOUCH_FOCALTECH ? "focaltech" : "goodix";
}

static bool
bring_up(void)
{
	const char *problem = "its clocks cannot be turned on";
	printf("goodix: checking GPIO and clock state\n");
	show_state("as found");
	if (touch_steps < 3) { return false; }
	touch_chip = touch_chip_detect();
	printf("goodix: ID gpio96=%u gpio68=%u: selected %s\n", gpio_get(PIN_GOODIX_ID),
	    gpio_get(PIN_FOCALTECH_ID), chip_name());
	printf("goodix: enabling panel supplies\n");
	power_on();
	if (touch_steps < 4) { return false; }
	printf("goodix: enabling SPI clocks\n");
	if (clocks_on()) {
		printf("goodix: serial engine: firmware %#x, interface %#x, parameters %#x, source clock %u Hz (select %u)\n",
		    rd(GENI_FW_REVISION_RO), rd(GENI_IF_DISABLE_RO), rd(SE_HW_PARAM_0), se_source_hz, se_clock_select);
		if (touch_steps < 5) { return false; }
		uint32_t spi_hz = 1000000;

		/* boot-arg touch_spi_hz=N: the bus at N Hz (Android's device tree gives the chip 5 MHz) */
		PE_parse_boot_argn("touch_spi_hz", &spi_hz, sizeof(spi_hz));
		if (spi_hz < 100000 || spi_hz > 10000000) {
			spi_hz = 1000000;
		}
		printf("goodix: the bus at %u Hz\n", spi_hz);
		problem = geni_spi_init(spi_hz);
	}
	if (problem == NULL) {
		use_engine_pins();
		spi_transfer = geni_transfer;
		show_state("powered, on the serial engine");
		if (chip_probe(true)) {
			return true;
		}
		printf("goodix: %s did not answer through the serial engine; trying the pins by hand\n", chip_name());
	} else {
		printf("goodix: %s; driving the pins by hand\n", problem);
	}

	/* by hand; which of the two data pins is the input is not written down anywhere, so try both */
	spi_transfer = bitbang_transfer;
	for (int attempt = 0; attempt < 2; attempt++) {
		bitbang_in = attempt == 0 ? PIN_MISO : PIN_MOSI;
		bitbang_out = attempt == 0 ? PIN_MOSI : PIN_MISO;
		bitbang_init();
		if (chip_probe(true)) {
			printf("goodix: %s answers on pins driven by hand (data in on gpio%u)\n", chip_name(), bitbang_in);
			return true;
		}
	}
	show_state("no answer");
	return false;
}

static uint64_t
micros_now(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}

/* Which phone this is, from the boot-arg's value: 1 is redwood, the shape of every constant
 * above; 2 is annibale, whose every number comes from its own device tree or mainline gcc-sm8750.c;
 * 3 is socrates (K60 Pro), whose numbers come from socrates.dtb and mainline gcc-sm8550.c. */
static void
board_setup(uint32_t which)
{
	vote_qup_bus = 1u << 18 | 1u << 19 | 1u << 20 | 1u << 21;   /* both phones: core 2x, core, m_ahb, s_ahb */
	if (which == 2) {
		board_annibale = 1;
		tlmm_phys = 0x0f100000UL;  tlmm_size = 0x102000UL;   /* vendor TLMM base + 0x100000, as in sm8750.dtsi */
		se_phys = 0x00a88000UL;                             /* serial engine 6: "qup1_se2", the touch chip's SPI */
		rsc_phys = 0x16520000UL;                            /* apps_rsc "drv-2"; its slots too start at 0xd00 */
		cmd_db_phys = 0x81c60000UL;  cmd_db_size = 0x20000UL;  /* aop_cmd_db_region, qcom,cmd-db */
		supply_name = "ldob12";                             /* L12B, the goodix vdd-supply of the device tree */
		pin_miso = 40;  pin_mosi = 41;  pin_clk = 42;  pin_cs = 43;   /* mux 1 each: "qup1_se2" */
		pin_int = 162;  pin_reset = 161;  pin_avdd = 114;   /* the interrupt, reset, and avdd-switch of that tree */
		vote_se = 1u << 24;                                 /* gcc_qupv3_wrap1_s2_clk: the engine's branch */
	} else if (which == 3) {
		board_socrates = 1;
		tlmm_phys = 0x0f100000UL;  tlmm_size = 0x01000000UL;
		se_phys = 0x00a90000UL;                             /* qupv3_1 SE4, spi@a90000 */
		rsc_phys = 0x17a20000UL;                            /* apps_rsc drv-2; TCS starts at +0xd00 */
		cmd_db_phys = 0x81c60000UL;  cmd_db_size = 0x20000UL;
		supply_name = "ldob12";                             /* vdd/iovdd */
		avdd_supply_name = "ldob14";                        /* avdd, 3.2 V */
		pin_miso = 44;  pin_mosi = 45;  pin_clk = 46;  pin_cs = 47;
		pin_int = 25;  pin_reset = 24;  pin_avdd = NO_STRAP;
		vote_se = 1u << 26;                                 /* gcc_qupv3_wrap1_s4_clk */
	} else {
		tlmm_phys = 0x0f100000UL;  tlmm_size = 0x100000UL;
		se_phys = 0x00a94000UL;
		rsc_phys = 0x18220000UL;
		cmd_db_phys = 0x80860000UL;  cmd_db_size = 0x20000UL;
		pin_miso = 52;  pin_mosi = 53;  pin_clk = 54;  pin_cs = 55;
		pin_int = 81;  pin_reset = 105;  pin_avdd = 107;
		pin_ft_id = 68;  pin_gx_id = 96;
		vote_se = 1u << 27;
	}
}

/*
 * On the K90 the interrupt line does not stay low until the report is read: with the level looked at
 * every 9 ms, a moving finger's reports were taken 36 to 90 ms apart, most of them by the 80 ms
 * fallback read, which found a new position each time (kernel-12377-cmd52-bo61). The TLMM latches a
 * falling edge in the pin's interrupt status while raw status is enabled, also with the interrupt
 * disabled, so the thread reads that bit as well: an edge since the last look is a report waiting.
 * Field layout from Linux pinctrl-sm8750.c; bits 5 and up (wakeup, target) are left as they were.
 */
#define GPIO_INTR_CFG(n)        (tlmm + 0x1000UL * (n) + 8)     /* [0] enable, [1] polarity, [3:2] detection, [4] raw status */
#define GPIO_INTR_STATUS(n)     (tlmm + 0x1000UL * (n) + 0xc)   /* [0] an edge was latched */
static bool int_latched;

static void
int_latch_on(void)
{
	uint32_t before = rd(GPIO_INTR_CFG(PIN_INT));

	wr(GPIO_INTR_CFG(PIN_INT), (before & ~0x1fu) | 1u << 4 | 2u << 2 | 1u << 1);
	wr(GPIO_INTR_STATUS(PIN_INT), 0);
	int_latched = true;
	printf("goodix: interrupt pin %u: intr_cfg %#x -> %#x, falling edges latched in the status bit\n", PIN_INT, before,
	    rd(GPIO_INTR_CFG(PIN_INT)));
}

static void
goodix_thread(__unused void *parameter, __unused wait_result_t result)
{
	unsigned idle = 0, idle_looks;
	uint32_t poll_us = 8000, latency = 0, reads = 0;
	uint64_t before = 0, reading = 0;

	PE_parse_boot_argn("touch_poll_us", &poll_us, sizeof(poll_us));
	PE_parse_boot_argn("touch_lat", &latency, sizeof(latency));
	if (poll_us < 250 || poll_us > 100000) {
		poll_us = 8000;
	}
	idle_looks = 16000 / poll_us;   /* a report read every 16 ms even with the line high, in case it is missed */
	if (idle_looks == 0) {
		idle_looks = 1;
	}

	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	gcc = ml_io_map(GCC_PHYS, GCC_SIZE);
	se = ml_io_map(SE_PHYS, SE_SIZE);
	rsc = ml_io_map(RSC_PHYS, RSC_SIZE);
	rsc_version = (rd(rsc) >> 16) & 0xff;
	printf("goodix: command database at %#llx (%#llx bytes)\n", CMD_DB_PHYS, CMD_DB_SIZE);
	cmd_db = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);      /* memory, not registers: no alignment rules */
	printf("goodix: command database resource %s = %#x\n", supply_name, rpmh_address(supply_name));
	if (touch_steps == 1) { thread_terminate(current_thread()); return; }
	if (!bring_up()) {
		printf("goodix: no %s touch screen\n", chip_name());
		thread_terminate(current_thread());
		return;
	}
	if (touch_chip == TOUCH_GOODIX && !goodix_coordinate_mode()) {
		printf("goodix: coordinate mode was not acknowledged\n");
		thread_terminate(current_thread());
		return;
	}
	if (board_annibale) {
		int_latch_on();
	}
	printf("goodix: %s touch screen ready; the interrupt line is looked at every %u us\n", chip_name(), poll_us);
	{
		uint32_t rate = 0;

		/* boot-arg touch_rate=480: the chip reports twice as often (Xiaomi's game mode; 240 otherwise) */
		if (PE_parse_boot_argn("touch_rate", &rate, sizeof(rate)) && rate == 480 && touch_chip == TOUCH_GOODIX) {
			bool done = goodix_command(GOODIX_CMD_HIGH_RATE, 1, 1);

			report_rate = done ? "480 (acknowledged)" : "240 (480 NOT ACKNOWLEDGED)";
			printf("goodix: reports 480 times a second (command %#x at %#x): %s\n", GOODIX_CMD_HIGH_RATE, command_address,
			    done ? "acknowledged" : "NOT ACKNOWLEDGED");
		}
	}
	for (unsigned tick = 1;; tick++) {
		uint64_t looked = micros_now(), read_at;

		/* the interrupt line is low while a report waits, or an edge was latched since the last look.
		 * do not blindly read SPI on touching==true every 4ms; read only when !gpio_get(PIN_INT)
		 * or interrupt status is set, falling back to idle_looks (16ms). */
		bool waiting = !gpio_get(PIN_INT);

		if (int_latched && (rd(GPIO_INTR_STATUS(PIN_INT)) & 1)) {
			wr(GPIO_INTR_STATUS(PIN_INT), 0);       /* before the read, so an edge during it is kept */
			waiting = true;
		}
		if (waiting) {
			idle = 0;
			chip_poll();
			read_at = micros_now();
			reads++;
			reading += read_at - looked;
			if (latency) {
				redwood_tl("tl: c before %llu seen %llu read %llu\n", before, looked, read_at);
			}
		} else if (++idle >= idle_looks) {
			idle = 0;
			chip_poll();
			reads++;
			reading += micros_now() - looked;
		}
		before = looked;
		if (tick % (60 * (1000000 / poll_us)) == 0) {
			printf("%s: so far %u reports in %u looks (%u bad), %u finger positions, the last at %u, %u; "
			    "interrupt line %s; a report takes %llu us to read; the line looked at every %u us, reports %s a second\n",
			    chip_name(), seen.reports, seen.polls, seen.bad, seen.touches, seen.last_x, seen.last_y,
			    gpio_get(PIN_INT) ? "high" : "low", reads ? reading / reads : 0, poll_us, report_rate);
		}
		sleep_us(poll_us);
	}
}

void
redwood_goodix_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	if (enabled != 2 && enabled != 3 && redwood_platform_blocks_legacy_drivers()) {
		printf("goodix: legacy panel initialization skipped; touchscreen=2 selects the annibale driver\n");
		return;
	}
	if (enabled == 3 && !redwood_platform_is_socrates()) {
		printf("goodix: touchscreen=3 requested, but the loader does not describe K60 Pro\n");
		return;
	}
	board_setup(enabled);
	PE_parse_boot_argn("touch_hv_steps", &touch_steps, sizeof(touch_steps));
	if (touch_steps < 1 || touch_steps > 5) { touch_steps = 1; }
	PE_parse_boot_argn("touch_flip", &flip, sizeof(flip));
	if (kernel_thread_start(goodix_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
