#!/usr/bin/env bash
# Exercise the real open/write/close methods with NuttX's per-open reader rule.
set -euo pipefail
cd "$(dirname "$0")"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cat > "$work/test.cpp" <<'CPP'
#include "CANSimple.hpp"
#include <cassert>
#include <cerrno>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#define PX4_OK 0
#define PX4_ERR(...) ((void)0)
#define CANIOC_GET_BITTIMING 1
#define CAN_MSGLEN(n) (3u+(n))
struct canioc_bittiming_s { unsigned bt_baud; };
struct can_msg_s {
	struct { unsigned ch_id, ch_dlc, ch_rtr; } cm_hdr;
	uint8_t cm_data[8];
};
static int opens, closes, writes;
static bool fail_open, has_reader;
static int can_devinit() { return 0; }
static int test_open(const char *, int flags) {
	assert(flags & O_NONBLOCK);
	if (fail_open) { return -1; }
	++opens;
	has_reader = (flags & O_ACCMODE) == O_RDWR;
	return 11;
}
static int test_close(int fd) { assert(fd == 11); ++closes; return 0; }
static int test_ioctl(int, int, unsigned long) { return -1; }
static ssize_t test_write(int fd, const void *buf, size_t n) {
	assert(fd == 11 && has_reader);
	const auto &h = static_cast<const can_msg_s *>(buf)->cm_hdr;
	assert(n == CAN_MSGLEN(h.ch_rtr ? 0 : h.ch_dlc));
	if (h.ch_rtr) { assert(h.ch_dlc == 4 || h.ch_dlc == 8); }
	++writes;
	return n;
}
struct ODriveCAN {
	int _fd{-1}, _can_baud{}, _last_tx_errno{}, _tx_error_count{}, _tx_write_error_count{};
	ssize_t _last_write_result{};
	bool open_can();
	void close_can();
	bool transmit(const odrive_can::Frame &);
};
#define open test_open
#define close test_close
#define ioctl test_ioctl
#define write test_write
CPP
sed -n '/^bool ODriveCAN::open_can()/,/^}/p; /^void ODriveCAN::close_can()/,/^}/p; /^bool ODriveCAN::transmit(/,/^}/p' ODriveCAN.cpp >> "$work/test.cpp"
cat >> "$work/test.cpp" <<'CPP'
int main() {
	ODriveCAN driver;
	auto frame = odrive_can::set_input_torque(0, 0.f);
	fail_open = true;
	assert(!driver.open_can() && !driver.transmit(frame));
	fail_open = false;
	for (int i = 0; i < 2; ++i) {
		assert(driver.open_can());
		assert(driver.transmit(frame));
		auto rtr = odrive_can::get_bus_voltage_current(0);
		assert(driver.transmit(rtr));
		rtr.length = 8;
		assert(driver.transmit(rtr));
		driver.close_can();
		driver.close_can();
		assert(!driver.transmit(frame));
	}
	assert(opens == 2 && closes == 2 && writes == 6);
}
CPP
g++ -std=c++17 -Wall -Wextra -Werror -I. "$work/test.cpp" -o "$work/test"
"$work/test"
