#pragma once

/**
 * macOS USB transport for the vive driver.
 *
 * This is NOT libusb. It is the subset of the libusb-1.0 API that driver_vive.c / driver_vive.libusb.h use,
 * implemented in driver_vive.iokit.c on top of IOKit's HID layer.
 *
 * Why: every lighthouse-tracked device (HMD, watchman dongle, tracker, wired controller) is a USB HID device. On macOS
 * the system HID driver owns those interfaces, and real libusb can only take them away by re-enumerating the device
 * as root. The HID layer itself is reachable from an unprivileged process though, and carries everything the driver
 * needs:
 *
 *   interrupt IN transfer on endpoint 0x8N   <->  input reports of the IOHIDDevice sitting on that USB interface
 *   control GET_REPORT / SET_REPORT          <->  IOHIDDeviceGetReport / IOHIDDeviceSetReport
 *   hotplug                                  <->  IOKit matching notifications on IOUSBHostDevice
 *
 * Emulating the transport rather than writing a third backend keeps the driver's state machine (config download,
 * timeouts, reopen on power cycle) identical to the Linux one. As with libusb, transfer and hotplug callbacks only
 * ever run inside libusb_handle_events*(), on the thread that calls it.
 *
 * Constants and struct layouts follow libusb.h so the two stay source compatible. Nothing here is exported from the
 * plugin, so it cannot shadow a real libusb loaded into the same process.
 */

#include <stdint.h>
#include <sys/time.h>
#include <sys/types.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LIBUSB_API_VERSION 0x01000106
#define LIBUSB_CONTROL_SETUP_SIZE 8
#define LIBUSB_HOTPLUG_MATCH_ANY -1

enum libusb_error {
	LIBUSB_SUCCESS = 0,
	LIBUSB_ERROR_IO = -1,
	LIBUSB_ERROR_INVALID_PARAM = -2,
	LIBUSB_ERROR_ACCESS = -3,
	LIBUSB_ERROR_NO_DEVICE = -4,
	LIBUSB_ERROR_NOT_FOUND = -5,
	LIBUSB_ERROR_BUSY = -6,
	LIBUSB_ERROR_TIMEOUT = -7,
	LIBUSB_ERROR_OVERFLOW = -8,
	LIBUSB_ERROR_PIPE = -9,
	LIBUSB_ERROR_INTERRUPTED = -10,
	LIBUSB_ERROR_NO_MEM = -11,
	LIBUSB_ERROR_NOT_SUPPORTED = -12,
	LIBUSB_ERROR_OTHER = -99
};

enum libusb_transfer_status {
	LIBUSB_TRANSFER_COMPLETED = 0,
	LIBUSB_TRANSFER_ERROR,
	LIBUSB_TRANSFER_TIMED_OUT,
	LIBUSB_TRANSFER_CANCELLED,
	LIBUSB_TRANSFER_STALL,
	LIBUSB_TRANSFER_NO_DEVICE,
	LIBUSB_TRANSFER_OVERFLOW
};

enum libusb_transfer_type {
	LIBUSB_TRANSFER_TYPE_CONTROL = 0,
	LIBUSB_TRANSFER_TYPE_ISOCHRONOUS = 1,
	LIBUSB_TRANSFER_TYPE_BULK = 2,
	LIBUSB_TRANSFER_TYPE_INTERRUPT = 3
};

enum libusb_transfer_flags {
	LIBUSB_TRANSFER_SHORT_NOT_OK = 1 << 0,
	LIBUSB_TRANSFER_FREE_BUFFER = 1 << 1,
	LIBUSB_TRANSFER_FREE_TRANSFER = 1 << 2
};

enum libusb_endpoint_direction { LIBUSB_ENDPOINT_OUT = 0x00, LIBUSB_ENDPOINT_IN = 0x80 };
#define LIBUSB_ENDPOINT_DIR_MASK 0x80

enum libusb_request_type {
	LIBUSB_REQUEST_TYPE_STANDARD = 0x00 << 5,
	LIBUSB_REQUEST_TYPE_CLASS = 0x01 << 5,
	LIBUSB_REQUEST_TYPE_VENDOR = 0x02 << 5
};

enum libusb_request_recipient {
	LIBUSB_RECIPIENT_DEVICE = 0x00,
	LIBUSB_RECIPIENT_INTERFACE = 0x01,
	LIBUSB_RECIPIENT_ENDPOINT = 0x02
};

enum libusb_class_code { LIBUSB_CLASS_AUDIO = 0x01, LIBUSB_CLASS_HID = 0x03, LIBUSB_CLASS_HUB = 0x09 };

enum libusb_log_level {
	LIBUSB_LOG_LEVEL_NONE = 0,
	LIBUSB_LOG_LEVEL_ERROR,
	LIBUSB_LOG_LEVEL_WARNING,
	LIBUSB_LOG_LEVEL_INFO,
	LIBUSB_LOG_LEVEL_DEBUG
};

enum libusb_option { LIBUSB_OPTION_LOG_LEVEL = 0 };
enum libusb_capability { LIBUSB_CAP_HAS_CAPABILITY = 0x0000, LIBUSB_CAP_HAS_HOTPLUG = 0x0001 };

typedef enum {
	LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED = 1 << 0,
	LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT = 1 << 1
} libusb_hotplug_event;

typedef enum { LIBUSB_HOTPLUG_ENUMERATE = 1 << 0 } libusb_hotplug_flag;

typedef struct libusb_context libusb_context;
typedef struct libusb_device libusb_device;
typedef struct libusb_device_handle libusb_device_handle;
typedef int libusb_hotplug_callback_handle;

struct libusb_version {
	uint16_t major, minor, micro, nano;
	const char *rc;
	const char *describe;
};

struct libusb_device_descriptor {
	uint8_t bLength;
	uint8_t bDescriptorType;
	uint16_t bcdUSB;
	uint8_t bDeviceClass;
	uint8_t bDeviceSubClass;
	uint8_t bDeviceProtocol;
	uint8_t bMaxPacketSize0;
	uint16_t idVendor;
	uint16_t idProduct;
	uint16_t bcdDevice;
	uint8_t iManufacturer;
	uint8_t iProduct;
	uint8_t iSerialNumber;
	uint8_t bNumConfigurations;
};

struct libusb_endpoint_descriptor {
	uint8_t bEndpointAddress;
	uint8_t bmAttributes;
	uint16_t wMaxPacketSize;
	uint8_t bInterval;
};

struct libusb_interface_descriptor {
	uint8_t bInterfaceNumber;
	uint8_t bAlternateSetting;
	uint8_t bNumEndpoints;
	uint8_t bInterfaceClass;
	uint8_t bInterfaceSubClass;
	uint8_t bInterfaceProtocol;
	const struct libusb_endpoint_descriptor *endpoint;
};

struct libusb_interface {
	const struct libusb_interface_descriptor *altsetting;
	int num_altsetting;
};

struct libusb_config_descriptor {
	uint8_t bConfigurationValue;
	uint8_t bNumInterfaces;
	const struct libusb_interface *interface;
};

struct libusb_transfer;
typedef void (*libusb_transfer_cb_fn)(struct libusb_transfer *transfer);
typedef int (*libusb_hotplug_callback_fn)(libusb_context *ctx, libusb_device *device, libusb_hotplug_event event,
										  void *user_data);

struct libusb_transfer {
	libusb_device_handle *dev_handle;
	uint8_t flags;
	unsigned char endpoint;
	unsigned char type;
	unsigned int timeout;
	enum libusb_transfer_status status;
	int length;
	int actual_length;
	libusb_transfer_cb_fn callback;
	void *user_data;
	unsigned char *buffer;
};

int libusb_init(libusb_context **ctx);
void libusb_exit(libusb_context *ctx);
int libusb_set_option(libusb_context *ctx, enum libusb_option option, ...);
const struct libusb_version *libusb_get_version(void);
int libusb_has_capability(uint32_t capability);
const char *libusb_error_name(int error_code);

ssize_t libusb_get_device_list(libusb_context *ctx, libusb_device ***list);
void libusb_free_device_list(libusb_device **list, int unref_devices);
int libusb_get_device_descriptor(libusb_device *dev, struct libusb_device_descriptor *desc);
int libusb_get_config_descriptor(libusb_device *dev, uint8_t config_index, struct libusb_config_descriptor **config);
void libusb_free_config_descriptor(struct libusb_config_descriptor *config);

int libusb_open(libusb_device *dev, libusb_device_handle **dev_handle);
void libusb_close(libusb_device_handle *dev_handle);
libusb_device *libusb_get_device(libusb_device_handle *dev_handle);
int libusb_set_auto_detach_kernel_driver(libusb_device_handle *dev_handle, int enable);
int libusb_claim_interface(libusb_device_handle *dev_handle, int interface_number);
int libusb_release_interface(libusb_device_handle *dev_handle, int interface_number);
int libusb_clear_halt(libusb_device_handle *dev_handle, unsigned char endpoint);

struct libusb_transfer *libusb_alloc_transfer(int iso_packets);
void libusb_free_transfer(struct libusb_transfer *transfer);
int libusb_submit_transfer(struct libusb_transfer *transfer);
int libusb_cancel_transfer(struct libusb_transfer *transfer);

int libusb_hotplug_register_callback(libusb_context *ctx, int events, int flags, int vendor_id, int product_id,
									 int dev_class, libusb_hotplug_callback_fn cb_fn, void *user_data,
									 libusb_hotplug_callback_handle *callback_handle);
void libusb_hotplug_deregister_callback(libusb_context *ctx, libusb_hotplug_callback_handle callback_handle);

int libusb_handle_events(libusb_context *ctx);
int libusb_handle_events_timeout(libusb_context *ctx, struct timeval *tv);

/** The setup packet is little endian on the wire, as is every CPU this file is built for. */
static inline void libusb_fill_control_setup(unsigned char *buffer, uint8_t bmRequestType, uint8_t bRequest,
											 uint16_t wValue, uint16_t wIndex, uint16_t wLength) {
	buffer[0] = bmRequestType;
	buffer[1] = bRequest;
	buffer[2] = (uint8_t)(wValue & 0xff);
	buffer[3] = (uint8_t)(wValue >> 8);
	buffer[4] = (uint8_t)(wIndex & 0xff);
	buffer[5] = (uint8_t)(wIndex >> 8);
	buffer[6] = (uint8_t)(wLength & 0xff);
	buffer[7] = (uint8_t)(wLength >> 8);
}

static inline void libusb_fill_control_transfer(struct libusb_transfer *transfer, libusb_device_handle *dev_handle,
												unsigned char *buffer, libusb_transfer_cb_fn callback, void *user_data,
												unsigned int timeout) {
	transfer->dev_handle = dev_handle;
	transfer->endpoint = 0;
	transfer->type = LIBUSB_TRANSFER_TYPE_CONTROL;
	transfer->timeout = timeout;
	transfer->buffer = buffer;
	if (buffer)
		transfer->length = LIBUSB_CONTROL_SETUP_SIZE + (buffer[6] | (buffer[7] << 8));
	transfer->user_data = user_data;
	transfer->callback = callback;
}

static inline void libusb_fill_interrupt_transfer(struct libusb_transfer *transfer, libusb_device_handle *dev_handle,
												  unsigned char endpoint, unsigned char *buffer, int length,
												  libusb_transfer_cb_fn callback, void *user_data,
												  unsigned int timeout) {
	transfer->dev_handle = dev_handle;
	transfer->endpoint = endpoint;
	transfer->type = LIBUSB_TRANSFER_TYPE_INTERRUPT;
	transfer->timeout = timeout;
	transfer->buffer = buffer;
	transfer->length = length;
	transfer->user_data = user_data;
	transfer->callback = callback;
}

#ifdef __cplusplus
}
#endif
