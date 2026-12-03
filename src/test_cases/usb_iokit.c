// Exercises the macOS usb transport (../driver_vive.iokit.c) against whatever happens to be plugged in. By default
// nothing here claims an interface, so no device is actually opened for I/O and the tests pass on a machine with no
// USB devices. UsbIOKit.Probe additionally reads from one interface of a device you name; see its comment.
#include "test_case.h"

#include "../driver_vive.iokit.h"

#include <stdlib.h>
#include <string.h>

// ASSERT_EQ evaluates its arguments again to print them, which is no good for calls that do something.
#define ASSERT_RETURNS(expected, call)                                                                                 \
	{                                                                                                                  \
		int rc_ = (call);                                                                                              \
		if (rc_ != (expected)) {                                                                                       \
			fprintf(stderr, "Assert failed: " #call " returned %d (%s), expected " #expected "\n", rc_,                \
					libusb_error_name(rc_));                                                                           \
			return survive_test_assert();                                                                              \
		}                                                                                                              \
	}

// ... and prints both sides as integers, which reads badly (and miscasts) for conditions.
#define ASSERT_TRUE(cond)                                                                                              \
	if (!(cond)) {                                                                                                     \
		fprintf(stderr, "Assert failed: " #cond "\n");                                                                 \
		return survive_test_assert();                                                                                  \
	}

static int hotplug_arrivals;
static int count_arrivals(libusb_context *ctx, libusb_device *device, libusb_hotplug_event event, void *user_data) {
	if (event == LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED)
		hotplug_arrivals++;
	return 0;
}

TEST(UsbIOKit, Enumerate) {
	libusb_context *ctx = 0;
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_init(&ctx));

	libusb_device **list = 0;
	ssize_t cnt = libusb_get_device_list(ctx, &list);
	ASSERT_TRUE(cnt >= 0);

	for (ssize_t i = 0; i < cnt; i++) {
		struct libusb_device_descriptor desc;
		ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_get_device_descriptor(list[i], &desc));

		struct libusb_config_descriptor *conf = 0;
		ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_get_config_descriptor(list[i], 0, &conf));
		TEST_PRINTF("%04x:%04x class %d, %d interfaces\n", desc.idVendor, desc.idProduct, desc.bDeviceClass,
					conf->bNumInterfaces);
		for (int j = 0; j < conf->bNumInterfaces; j++) {
			ASSERT_TRUE(conf->interface[j].num_altsetting >= 1);
			for (int k = 0; k < conf->interface[j].num_altsetting; k++) {
				const struct libusb_interface_descriptor *alt = &conf->interface[j].altsetting[k];
				ASSERT_EQ(alt->bInterfaceNumber, conf->interface[j].altsetting[0].bInterfaceNumber);
				for (int e = 0; e < alt->bNumEndpoints; e++)
					ASSERT_TRUE(alt->endpoint[e].bEndpointAddress != 0);
			}
		}
		libusb_free_config_descriptor(conf);
	}
	ASSERT_TRUE(list[cnt] == 0);
	libusb_free_device_list(list, 1);

	// LIBUSB_HOTPLUG_ENUMERATE reports everything already attached before the call returns.
	libusb_hotplug_callback_handle handle = 0;
	hotplug_arrivals = 0;
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_hotplug_register_callback(
									   ctx, LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED | LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT,
									   LIBUSB_HOTPLUG_ENUMERATE, LIBUSB_HOTPLUG_MATCH_ANY, LIBUSB_HOTPLUG_MATCH_ANY,
									   LIBUSB_HOTPLUG_MATCH_ANY, count_arrivals, 0, &handle));
	ASSERT_EQ(hotplug_arrivals, cnt);

	struct timeval tv = {.tv_usec = 20 * 1000};
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_handle_events_timeout(ctx, &tv));
	libusb_hotplug_deregister_callback(ctx, handle);
	libusb_exit(ctx);
	return 0;
}

static int completions;
static enum libusb_transfer_status last_status;
static void on_transfer(struct libusb_transfer *transfer) {
	completions++;
	last_status = transfer->status;
}

static int wait_for_completion(libusb_context *ctx) {
	for (int i = 0; i < 100 && completions == 0; i++) {
		struct timeval tv = {.tv_usec = 10 * 1000};
		libusb_handle_events_timeout(ctx, &tv);
	}
	return completions;
}

TEST(UsbIOKit, TransferLifecycle) {
	libusb_context *ctx = 0;
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_init(&ctx));

	libusb_device **list = 0;
	ssize_t cnt = libusb_get_device_list(ctx, &list);
	if (cnt > 0) {
		libusb_device_handle *handle = 0;
		ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_open(list[0], &handle));
		ASSERT_TRUE(libusb_get_device(handle) == list[0]);

		// Interrupt transfers need a claimed HID interface.
		uint8_t report[64];
		struct libusb_transfer *tx = libusb_alloc_transfer(0);
		libusb_fill_interrupt_transfer(tx, handle, 0x81, report, sizeof(report), on_transfer, 0, 0);
		ASSERT_RETURNS(LIBUSB_ERROR_NOT_FOUND, libusb_submit_transfer(tx));
		ASSERT_RETURNS(LIBUSB_ERROR_NOT_FOUND, libusb_cancel_transfer(tx));

		// A GET_REPORT for an interface we never claimed is still a proper asynchronous transfer: it is accepted, and
		// fails through its callback, on our thread, from libusb_handle_events.
		uint8_t control[LIBUSB_CONTROL_SETUP_SIZE + 64] = {0};
		libusb_fill_control_setup(control, LIBUSB_REQUEST_TYPE_CLASS | LIBUSB_RECIPIENT_INTERFACE | LIBUSB_ENDPOINT_IN,
								  0x01, 0x300 | 0x10, 0, 64);
		libusb_fill_control_transfer(tx, handle, control, on_transfer, 0, 1000);
		ASSERT_EQ(tx->length, (int)sizeof(control));

		completions = 0;
		ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_submit_transfer(tx));
		ASSERT_RETURNS(LIBUSB_ERROR_BUSY, libusb_submit_transfer(tx));
		ASSERT_EQ(wait_for_completion(ctx), 1);
		ASSERT_EQ(last_status, LIBUSB_TRANSFER_ERROR);

		// Cancelling wins over whatever the request would have returned, and still delivers exactly one callback.
		completions = 0;
		ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_submit_transfer(tx));
		ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_cancel_transfer(tx));
		ASSERT_EQ(wait_for_completion(ctx), 1);
		ASSERT_EQ(last_status, LIBUSB_TRANSFER_CANCELLED);

		// Closing the handle under an outstanding transfer drops it without a callback, and it can then be freed. The
		// transport warns about that; it is what we are here to do.
		libusb_set_option(ctx, LIBUSB_OPTION_LOG_LEVEL, LIBUSB_LOG_LEVEL_ERROR);
		completions = 0;
		ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_submit_transfer(tx));
		libusb_close(handle);
		struct timeval tv = {.tv_usec = 20 * 1000};
		libusb_handle_events_timeout(ctx, &tv);
		ASSERT_EQ(completions, 0);
		libusb_free_transfer(tx);
		libusb_set_option(ctx, LIBUSB_OPTION_LOG_LEVEL, LIBUSB_LOG_LEVEL_WARNING);
	}
	libusb_free_device_list(list, 1);
	libusb_exit(ctx);
	return 0;
}

static int probe_reports;
static void on_probe_report(struct libusb_transfer *transfer) {
	completions++;
	last_status = transfer->status;
	if (transfer->status == LIBUSB_TRANSFER_COMPLETED) {
		probe_reports++;
		libusb_submit_transfer(transfer);
	}
}

/**
 * Hardware probe, skipped unless asked for:
 *
 *   SURVIVE_TEST_USB_DEVICE=28de:2000 [SURVIVE_TEST_USB_INTERFACE=0] [SURVIVE_TEST_USB_REPORT=0x10] test-usb_iokit
 * Probe
 *
 * Claims that one interface, counts the input reports it sends for a second and reads one feature report. It only
 * reads: nothing is written to the device.
 */
TEST(UsbIOKit, Probe) {
	const char *spec = getenv("SURVIVE_TEST_USB_DEVICE");
	if (spec == 0)
		return 0;

	unsigned vid = 0, pid = 0;
	if (sscanf(spec, "%x:%x", &vid, &pid) != 2) {
		fprintf(stderr, "SURVIVE_TEST_USB_DEVICE should look like 28de:2000\n");
		return -1;
	}
	int ifnum = getenv("SURVIVE_TEST_USB_INTERFACE") ? (int)strtol(getenv("SURVIVE_TEST_USB_INTERFACE"), 0, 0) : 0;
	int report_id = getenv("SURVIVE_TEST_USB_REPORT") ? (int)strtol(getenv("SURVIVE_TEST_USB_REPORT"), 0, 0) : 0;

	libusb_context *ctx = 0;
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_init(&ctx));
	libusb_set_option(ctx, LIBUSB_OPTION_LOG_LEVEL, LIBUSB_LOG_LEVEL_DEBUG);

	libusb_device **list = 0, *dev = 0;
	ssize_t cnt = libusb_get_device_list(ctx, &list);
	for (ssize_t i = 0; i < cnt && dev == 0; i++) {
		struct libusb_device_descriptor desc;
		libusb_get_device_descriptor(list[i], &desc);
		if (desc.idVendor == vid && desc.idProduct == pid)
			dev = list[i];
	}
	if (dev == 0) {
		fprintf(stderr, "%04x:%04x is not attached\n", vid, pid);
		return -1;
	}

	uint8_t endpoint = 0;
	struct libusb_config_descriptor *conf = 0;
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_get_config_descriptor(dev, 0, &conf));
	for (int j = 0; j < conf->bNumInterfaces; j++) {
		const struct libusb_interface_descriptor *alt = &conf->interface[j].altsetting[0];
		fprintf(stderr, "interface %d: class %d, %d endpoints", alt->bInterfaceNumber, alt->bInterfaceClass,
				alt->bNumEndpoints);
		for (int e = 0; e < alt->bNumEndpoints; e++) {
			fprintf(stderr, " 0x%02x", alt->endpoint[e].bEndpointAddress);
			if (alt->bInterfaceNumber == ifnum && endpoint == 0 && (alt->endpoint[e].bEndpointAddress & 0x80))
				endpoint = alt->endpoint[e].bEndpointAddress;
		}
		fprintf(stderr, "\n");
	}
	libusb_free_config_descriptor(conf);
	ASSERT_TRUE(endpoint != 0);

	libusb_device_handle *handle = 0;
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_open(dev, &handle));
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_claim_interface(handle, ifnum));

	// Input reports, resubmitting from the callback the way the driver does. A quiet device times out instead.
	uint8_t report[256];
	struct libusb_transfer *tx = libusb_alloc_transfer(0);
	libusb_fill_interrupt_transfer(tx, handle, endpoint, report, sizeof(report), on_probe_report, 0, 500);
	completions = probe_reports = 0;
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_submit_transfer(tx));
	double listen_until = OGGetAbsoluteTime() + 1.;
	while (OGGetAbsoluteTime() < listen_until && (completions == 0 || last_status == LIBUSB_TRANSFER_COMPLETED)) {
		struct timeval tv = {.tv_usec = 10 * 1000};
		libusb_handle_events_timeout(ctx, &tv);
	}
	if (last_status == LIBUSB_TRANSFER_COMPLETED && completions) {
		// Still queued from the last resubmission.
		completions = 0;
		ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_cancel_transfer(tx));
		ASSERT_EQ(wait_for_completion(ctx), 1);
		ASSERT_EQ(last_status, LIBUSB_TRANSFER_CANCELLED);
	} else {
		ASSERT_EQ(last_status, LIBUSB_TRANSFER_TIMED_OUT);
	}
	fprintf(stderr, "endpoint 0x%02x: %d input reports in about a second\n", endpoint, probe_reports);

	// Shutting a device down relies on a cancelled read reporting back, whether or not the device is sending.
	tx->timeout = 0;
	tx->callback = on_transfer;
	libusb_clear_halt(handle, endpoint);
	completions = 0;
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_submit_transfer(tx));
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_cancel_transfer(tx));
	ASSERT_EQ(wait_for_completion(ctx), 1);
	ASSERT_EQ(last_status, LIBUSB_TRANSFER_CANCELLED);

	// The driver asks for 256 bytes no matter how long the feature report really is.
	uint8_t control[LIBUSB_CONTROL_SETUP_SIZE + 256] = {0};
	libusb_fill_control_setup(control, LIBUSB_REQUEST_TYPE_CLASS | LIBUSB_RECIPIENT_INTERFACE | LIBUSB_ENDPOINT_IN,
							  0x01, 0x300 | report_id, ifnum, 256);
	libusb_fill_control_transfer(tx, handle, control, on_transfer, 0, 1000);
	completions = 0;
	ASSERT_RETURNS(LIBUSB_SUCCESS, libusb_submit_transfer(tx));
	ASSERT_EQ(wait_for_completion(ctx), 1);
	fprintf(stderr, "GET_REPORT(feature 0x%02x, 256 bytes): status %d, %d bytes\n", report_id, last_status,
			tx->actual_length);

	libusb_free_transfer(tx);
	libusb_close(handle);
	libusb_free_device_list(list, 1);
	libusb_exit(ctx);
	return 0;
}
