/**
 * libusb-1.0 API subset on top of IOKit HID -- see driver_vive.iokit.h for the why.
 *
 * Threads:
 *  - IOKit delivers input reports and device arrival / removal on `hid_queue`. Those handlers only copy data into
 *    queues under `lock` and signal `cond`; they never call out.
 *  - GET_REPORT / SET_REPORT block on the device, so they run on `ctrl_queue` and never hold up input reports.
 *  - libusb_handle_events*() runs on the caller's thread; it is the only place user callbacks are invoked, and `lock`
 *    is not held while they run.
 */

#if !defined(__APPLE__) || !(defined(__arm64__) || defined(__aarch64__))
#error "The IOKit USB backend only supports macOS on Apple Silicon (arm64)."
#endif

#include "driver_vive.iokit.h"

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDDevice.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <IOKit/usb/IOUSBLib.h>
#include <dispatch/dispatch.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define USBI_MAX_IFACES 8
#define USBI_MAX_ALTSETTINGS 32
#define USBI_MAX_ENDPOINTS 8
/** Reports buffered per interface while the application is not polling; the oldest are dropped beyond this. */
#define USBI_RING_LEN 256
#define USBI_MIN_REPORT_CAP 64
/** How long a freshly plugged device gets for the system HID driver to attach to its interfaces. */
#define USBI_SETTLE_TIMEOUT_NS (2000ull * 1000 * 1000)
#define USBI_CANCEL_TIMEOUT_NS (2000ull * 1000 * 1000)
#define USBI_DEFAULT_EVENT_TIMEOUT_NS (100ull * 1000 * 1000)
#define USBI_MAX_EVENTS_PER_CALL 64

#define USBI_USB_DT_INTERFACE 4
#define USBI_USB_DT_ENDPOINT 5
#define USBI_HID_GET_REPORT 0x01
#define USBI_HID_SET_REPORT 0x09

struct usbi_altsetting {
	struct libusb_interface_descriptor desc;
	struct libusb_endpoint_descriptor endpoints[USBI_MAX_ENDPOINTS];
};

struct usbi_report {
	uint64_t seq;
	uint32_t len;
	uint8_t data[];
};

/** One HID interface of an open device; stands in for the interface's interrupt IN endpoint. */
struct usbi_iface {
	struct libusb_device_handle *handle;
	IOHIDDeviceRef hid;
	int number;		  // bInterfaceNumber
	uint8_t endpoint; // interrupt IN endpoint address; 0 until known
	bool claimed, armed, removed;

	size_t report_cap;
	uint8_t *hid_buffer; // scratch buffer IOKit assembles incoming reports in
	uint8_t *ring;
	size_t ring_stride;
	unsigned ring_head, ring_count;
	uint64_t received, dropped;

	dispatch_semaphore_t cancel_done;
};

struct libusb_device {
	libusb_context *ctx;
	struct libusb_device *next;
	io_service_t service; // the IOUSBHostDevice
	uint64_t entry_id;
	uint16_t vid, pid;
	uint8_t dev_class;
	bool gone;

	bool prepared;
	bool have_config; // alts came from the device's real configuration descriptor
	struct usbi_altsetting *alts;
	int alt_cnt;
};

struct libusb_device_handle {
	libusb_device *dev;
	struct libusb_device_handle *next;
	struct usbi_iface ifaces[USBI_MAX_IFACES];
	int iface_cnt;
};

enum usbi_transfer_state {
	USBI_IDLE = 0,
	USBI_PENDING,	// interrupt transfer waiting for a report
	USBI_EXECUTING, // control transfer queued or running on ctrl_queue
	USBI_DONE		// control transfer finished, callback not yet delivered
};

struct usbi_transfer {
	struct usbi_transfer *next;
	libusb_context *ctx;
	struct usbi_iface *iface;
	uint64_t deadline_ns; // 0: no timeout
	enum usbi_transfer_state state;
	bool cancelled;
	bool handle_closed;	 // the handle went away while a control request was executing; drop the result
	bool free_when_done; // freed while a control request was executing
	struct libusb_transfer pub;
};
#define USBI_TRANSFER(pub_ptr) ((struct usbi_transfer *)((char *)(pub_ptr) - offsetof(struct usbi_transfer, pub)))

struct usbi_hotplug_event {
	struct usbi_hotplug_event *next;
	libusb_device *dev;
	libusb_hotplug_event event;
};

struct libusb_context {
	pthread_mutex_t lock;
	pthread_cond_t cond;
	dispatch_queue_t hid_queue, ctrl_queue;
	IONotificationPortRef notify;
	io_iterator_t arrived_iter, left_iter;

	libusb_device *devices; // never shrinks before libusb_exit, so device pointers held by callers stay valid
	libusb_device_handle *handles;
	struct usbi_transfer *pending;
	uint64_t next_seq;

	libusb_hotplug_callback_fn hotplug_cb;
	void *hotplug_user;
	int hotplug_events;
	struct usbi_hotplug_event *hotplug_head, *hotplug_tail;
};

static int usbi_log_level = LIBUSB_LOG_LEVEL_WARNING;

static void usbi_log(int level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void usbi_log(int level, const char *fmt, ...) {
	if (level > usbi_log_level)
		return;
	static const char *names[] = {"", "error", "warning", "info", "debug"};
	char msg[512];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(msg, sizeof(msg), fmt, ap);
	va_end(ap);
	fprintf(stderr, "usb(iokit) %s: %s\n", names[level], msg);
}

static uint64_t usbi_now_ns(void) { return clock_gettime_nsec_np(CLOCK_UPTIME_RAW); }

static void usbi_sleep_ms(unsigned ms) { usleep(ms * 1000); }

static bool usbi_registry_int(io_registry_entry_t entry, CFStringRef key, long *out) {
	bool ok = false;
	CFTypeRef value = IORegistryEntryCreateCFProperty(entry, key, kCFAllocatorDefault, 0);
	if (value) {
		if (CFGetTypeID(value) == CFNumberGetTypeID())
			ok = CFNumberGetValue((CFNumberRef)value, kCFNumberLongType, out);
		CFRelease(value);
	}
	return ok;
}

static enum libusb_transfer_status usbi_status_from_ioreturn(IOReturn ret) {
	switch (ret) {
	case kIOReturnSuccess:
		return LIBUSB_TRANSFER_COMPLETED;
	case kIOReturnNoDevice:
	case kIOReturnNotAttached:
	case kIOReturnOffline:
	case kIOReturnNotOpen:
	case kIOReturnNotResponding:
		return LIBUSB_TRANSFER_NO_DEVICE;
	case kIOReturnTimeout:
	case kIOUSBTransactionTimeout:
		return LIBUSB_TRANSFER_TIMED_OUT;
	// A STALL handshake from the device comes back through the HID stack unchanged. For these devices it means "not
	// ready" -- a dongle whose controller is off stalls its feature reports -- and the driver retries on it.
	case kUSBHostReturnPipeStalled:
	case kIOUSBPipeStalled:
		return LIBUSB_TRANSFER_STALL;
	default:
		return LIBUSB_TRANSFER_ERROR;
	}
}

static int usbi_error_from_ioreturn(IOReturn ret) {
	switch (ret) {
	case kIOReturnSuccess:
		return LIBUSB_SUCCESS;
	case kIOReturnNotPermitted:
	case kIOReturnNotPrivileged:
		return LIBUSB_ERROR_ACCESS;
	case kIOReturnExclusiveAccess:
	case kIOReturnBusy:
		return LIBUSB_ERROR_BUSY;
	case kIOReturnNoDevice:
	case kIOReturnNotAttached:
		return LIBUSB_ERROR_NO_DEVICE;
	case kIOReturnNoMemory:
		return LIBUSB_ERROR_NO_MEM;
	default:
		return LIBUSB_ERROR_IO;
	}
}

/***************************************************************************************************************
 * Configuration descriptors
 ***************************************************************************************************************/

/** Fetches configuration 0 through IOUSBLib. This reads the copy the kernel cached; the device is not opened. */
static uint8_t *usbi_read_config_descriptor(io_service_t service, size_t *len) {
	IOCFPlugInInterface **plugin = NULL;
	IOUSBDeviceInterface **usb = NULL;
	SInt32 score = 0;
	uint8_t *rtn = NULL;

	if (IOCreatePlugInInterfaceForService(service, kIOUSBDeviceUserClientTypeID, kIOCFPlugInInterfaceID, &plugin,
										  &score) != kIOReturnSuccess ||
		plugin == NULL)
		return NULL;

	(*plugin)->QueryInterface(plugin, CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID), (LPVOID *)&usb);
	(*plugin)->Release(plugin);
	if (usb == NULL)
		return NULL;

	IOUSBConfigurationDescriptorPtr desc = NULL;
	if ((*usb)->GetConfigurationDescriptorPtr(usb, 0, &desc) == kIOReturnSuccess && desc) {
		*len = USBToHostWord(desc->wTotalLength);
		rtn = malloc(*len);
		if (rtn)
			memcpy(rtn, desc, *len);
	}
	(*usb)->Release(usb);
	return rtn;
}

static int usbi_parse_config(const uint8_t *raw, size_t len, struct usbi_altsetting *alts) {
	int cnt = 0;
	struct usbi_altsetting *current = NULL;
	for (size_t off = 0; off + 2 <= len && raw[off] >= 2 && off + raw[off] <= len; off += raw[off]) {
		const uint8_t *d = raw + off;
		if (d[1] == USBI_USB_DT_INTERFACE && d[0] >= 9) {
			if (cnt == USBI_MAX_ALTSETTINGS)
				break;
			current = &alts[cnt++];
			memset(current, 0, sizeof(*current));
			current->desc.bInterfaceNumber = d[2];
			current->desc.bAlternateSetting = d[3];
			current->desc.bInterfaceClass = d[5];
			current->desc.bInterfaceSubClass = d[6];
			current->desc.bInterfaceProtocol = d[7];
		} else if (d[1] == USBI_USB_DT_ENDPOINT && d[0] >= 7 && current &&
				   current->desc.bNumEndpoints < USBI_MAX_ENDPOINTS) {
			struct libusb_endpoint_descriptor *ep = &current->endpoints[current->desc.bNumEndpoints++];
			ep->bEndpointAddress = d[2];
			ep->bmAttributes = d[3];
			ep->wMaxPacketSize = (uint16_t)(d[4] | (d[5] << 8));
			ep->bInterval = d[6];
		}
	}
	return cnt;
}

static void usbi_collect_hid(io_registry_entry_t entry, int ifnum, int depth, libusb_device_handle *h);
static void usbi_release_hid(libusb_device_handle *h);

/**
 * Loads what we need to know about the device's layout, once. Called without `lock` from API entry points; like
 * libusb_open itself it may block briefly for a device that was only just plugged in.
 */
static void usbi_device_prepare(libusb_device *dev) {
	if (dev->prepared)
		return;

	struct usbi_altsetting *alts = calloc(USBI_MAX_ALTSETTINGS, sizeof(struct usbi_altsetting));
	int alt_cnt = 0;
	bool have_config = false;
	if (alts == NULL)
		return;

	// Creating the user client can fail transiently right after the device shows up.
	for (int attempt = 0; attempt < 5 && !have_config && !dev->gone; attempt++) {
		size_t len = 0;
		uint8_t *raw = usbi_read_config_descriptor(dev->service, &len);
		if (raw) {
			alt_cnt = usbi_parse_config(raw, len, alts);
			have_config = alt_cnt > 0;
			free(raw);
		}
		if (!have_config)
			usbi_sleep_ms(20);
	}

	if (!have_config && !dev->gone) {
		// Without the descriptor all we can know is which interfaces the HID driver attached to. Let driver matching
		// finish, then describe those; endpoint addresses get assigned in order on first use.
		usbi_log(
			LIBUSB_LOG_LEVEL_WARNING,
			"could not read the configuration descriptor of %04x:%04x; guessing its layout from its HID interfaces",
			dev->vid, dev->pid);
		mach_timespec_t wait = {.tv_sec = (unsigned)(USBI_SETTLE_TIMEOUT_NS / 1000000000ull), .tv_nsec = 0};
		IOServiceWaitQuiet(dev->service, &wait);

		libusb_device_handle tmp = {.dev = dev};
		usbi_collect_hid(dev->service, -1, 0, &tmp);
		for (int i = 0; i < tmp.iface_cnt; i++) {
			alts[alt_cnt].desc.bInterfaceNumber = (uint8_t)tmp.ifaces[i].number;
			alts[alt_cnt].desc.bInterfaceClass = LIBUSB_CLASS_HID;
			alt_cnt++;
		}
		usbi_release_hid(&tmp);
	}

	pthread_mutex_lock(&dev->ctx->lock);
	if (!dev->prepared) {
		dev->alts = alts;
		dev->alt_cnt = alt_cnt;
		dev->have_config = have_config;
		dev->prepared = true;
		alts = NULL;
	}
	pthread_mutex_unlock(&dev->ctx->lock);
	free(alts);
}

static int usbi_expected_hid_ifaces(const libusb_device *dev) {
	int cnt = 0;
	for (int i = 0; i < dev->alt_cnt; i++) {
		if (dev->alts[i].desc.bInterfaceClass == LIBUSB_CLASS_HID && dev->alts[i].desc.bAlternateSetting == 0)
			cnt++;
	}
	return cnt;
}

static uint8_t usbi_interrupt_in_endpoint(const libusb_device *dev, int ifnum) {
	for (int i = 0; i < dev->alt_cnt; i++) {
		const struct usbi_altsetting *alt = &dev->alts[i];
		if (alt->desc.bInterfaceNumber != ifnum || alt->desc.bAlternateSetting != 0)
			continue;
		for (int j = 0; j < alt->desc.bNumEndpoints; j++) {
			const struct libusb_endpoint_descriptor *ep = &alt->endpoints[j];
			if ((ep->bEndpointAddress & LIBUSB_ENDPOINT_IN) && (ep->bmAttributes & 3) == LIBUSB_TRANSFER_TYPE_INTERRUPT)
				return ep->bEndpointAddress;
		}
	}
	return 0;
}

int libusb_get_device_descriptor(libusb_device *dev, struct libusb_device_descriptor *desc) {
	memset(desc, 0, sizeof(*desc));
	desc->bLength = 18;
	desc->bDescriptorType = 1;
	desc->bDeviceClass = dev->dev_class;
	desc->idVendor = dev->vid;
	desc->idProduct = dev->pid;
	desc->bNumConfigurations = 1;
	return LIBUSB_SUCCESS;
}

int libusb_get_config_descriptor(libusb_device *dev, uint8_t config_index, struct libusb_config_descriptor **config) {
	*config = NULL;
	if (config_index != 0)
		return LIBUSB_ERROR_NOT_FOUND;
	if (dev->gone)
		return LIBUSB_ERROR_NO_DEVICE;
	usbi_device_prepare(dev);
	if (!dev->prepared)
		return LIBUSB_ERROR_NO_MEM;

	// Alternate settings of one interface are adjacent in the descriptor; each run becomes one libusb_interface.
	int iface_cnt = 0, ep_cnt = 0;
	for (int i = 0; i < dev->alt_cnt; i++) {
		if (i == 0 || dev->alts[i].desc.bInterfaceNumber != dev->alts[i - 1].desc.bInterfaceNumber)
			iface_cnt++;
		ep_cnt += dev->alts[i].desc.bNumEndpoints;
	}

	size_t size = sizeof(struct libusb_config_descriptor) + iface_cnt * sizeof(struct libusb_interface) +
				  dev->alt_cnt * sizeof(struct libusb_interface_descriptor) +
				  ep_cnt * sizeof(struct libusb_endpoint_descriptor);
	struct libusb_config_descriptor *cfg = calloc(1, size);
	if (cfg == NULL)
		return LIBUSB_ERROR_NO_MEM;

	struct libusb_interface *ifaces = (struct libusb_interface *)(cfg + 1);
	struct libusb_interface_descriptor *descs = (struct libusb_interface_descriptor *)(ifaces + iface_cnt);
	struct libusb_endpoint_descriptor *eps = (struct libusb_endpoint_descriptor *)(descs + dev->alt_cnt);

	int iface_idx = -1;
	for (int i = 0; i < dev->alt_cnt; i++) {
		const struct usbi_altsetting *alt = &dev->alts[i];
		if (i == 0 || alt->desc.bInterfaceNumber != dev->alts[i - 1].desc.bInterfaceNumber)
			ifaces[++iface_idx].altsetting = &descs[i];
		ifaces[iface_idx].num_altsetting++;

		descs[i] = alt->desc;
		descs[i].endpoint = eps;
		memcpy(eps, alt->endpoints, alt->desc.bNumEndpoints * sizeof(*eps));
		eps += alt->desc.bNumEndpoints;
	}

	cfg->bConfigurationValue = 1;
	cfg->bNumInterfaces = (uint8_t)iface_cnt;
	cfg->interface = ifaces;
	*config = cfg;
	return LIBUSB_SUCCESS;
}

void libusb_free_config_descriptor(struct libusb_config_descriptor *config) { free(config); }

/***************************************************************************************************************
 * Device arrival / removal
 ***************************************************************************************************************/

static void usbi_queue_hotplug(libusb_context *ctx, libusb_device *dev, libusb_hotplug_event event) {
	if (ctx->hotplug_cb == NULL || !(ctx->hotplug_events & event))
		return;
	struct usbi_hotplug_event *e = calloc(1, sizeof(*e));
	if (e == NULL)
		return;
	e->dev = dev;
	e->event = event;
	if (ctx->hotplug_tail)
		ctx->hotplug_tail->next = e;
	else
		ctx->hotplug_head = e;
	ctx->hotplug_tail = e;
}

static void usbi_devices_arrived(void *refcon, io_iterator_t iterator) {
	libusb_context *ctx = refcon;
	io_service_t service;
	while ((service = IOIteratorNext(iterator))) {
		libusb_device *dev = calloc(1, sizeof(*dev));
		if (dev == NULL) {
			IOObjectRelease(service);
			continue;
		}
		long v = 0;
		dev->ctx = ctx;
		dev->service = service; // keeps the iterator's reference
		IORegistryEntryGetRegistryEntryID(service, &dev->entry_id);
		if (usbi_registry_int(service, CFSTR("idVendor"), &v))
			dev->vid = (uint16_t)v;
		if (usbi_registry_int(service, CFSTR("idProduct"), &v))
			dev->pid = (uint16_t)v;
		if (usbi_registry_int(service, CFSTR("bDeviceClass"), &v))
			dev->dev_class = (uint8_t)v;
		usbi_log(LIBUSB_LOG_LEVEL_DEBUG, "device %04x:%04x arrived (class %d, registry id 0x%llx)", dev->vid, dev->pid,
				 dev->dev_class, dev->entry_id);

		pthread_mutex_lock(&ctx->lock);
		libusb_device **tail = &ctx->devices;
		while (*tail)
			tail = &(*tail)->next;
		*tail = dev;
		usbi_queue_hotplug(ctx, dev, LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED);
		pthread_cond_broadcast(&ctx->cond);
		pthread_mutex_unlock(&ctx->lock);
	}
}

static void usbi_devices_left(void *refcon, io_iterator_t iterator) {
	libusb_context *ctx = refcon;
	io_service_t service;
	while ((service = IOIteratorNext(iterator))) {
		uint64_t entry_id = 0;
		IORegistryEntryGetRegistryEntryID(service, &entry_id);
		IOObjectRelease(service);

		pthread_mutex_lock(&ctx->lock);
		for (libusb_device *dev = ctx->devices; dev; dev = dev->next) {
			if (dev->gone || dev->entry_id != entry_id)
				continue;
			usbi_log(LIBUSB_LOG_LEVEL_DEBUG, "device %04x:%04x left", dev->vid, dev->pid);
			dev->gone = true;
			usbi_queue_hotplug(ctx, dev, LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT);
		}
		pthread_cond_broadcast(&ctx->cond);
		pthread_mutex_unlock(&ctx->lock);
	}
}

/***************************************************************************************************************
 * Context
 ***************************************************************************************************************/

int libusb_init(libusb_context **out) {
	libusb_context *ctx = calloc(1, sizeof(*ctx));
	if (ctx == NULL)
		return LIBUSB_ERROR_NO_MEM;

	pthread_mutex_init(&ctx->lock, NULL);
	pthread_cond_init(&ctx->cond, NULL);
	ctx->next_seq = 1;
	ctx->hid_queue = dispatch_queue_create(
		"libsurvive.usb.hid",
		dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INTERACTIVE, 0));
	ctx->ctrl_queue = dispatch_queue_create("libsurvive.usb.control", DISPATCH_QUEUE_SERIAL);
	ctx->notify = IONotificationPortCreate(MACH_PORT_NULL);

	// Adding a notification hands back an iterator of what already matches; draining it both lists the devices
	// attached right now and arms the notification.
	kern_return_t kr_arrived =
		IOServiceAddMatchingNotification(ctx->notify, kIOFirstMatchNotification, IOServiceMatching("IOUSBHostDevice"),
										 usbi_devices_arrived, ctx, &ctx->arrived_iter);
	if (kr_arrived == KERN_SUCCESS)
		usbi_devices_arrived(ctx, ctx->arrived_iter);

	kern_return_t kr_left =
		IOServiceAddMatchingNotification(ctx->notify, kIOTerminatedNotification, IOServiceMatching("IOUSBHostDevice"),
										 usbi_devices_left, ctx, &ctx->left_iter);
	if (kr_left == KERN_SUCCESS)
		usbi_devices_left(ctx, ctx->left_iter);

	if (kr_arrived != KERN_SUCCESS || kr_left != KERN_SUCCESS) {
		usbi_log(LIBUSB_LOG_LEVEL_ERROR, "could not register for USB device notifications (0x%x / 0x%x)", kr_arrived,
				 kr_left);
		libusb_exit(ctx);
		return LIBUSB_ERROR_OTHER;
	}

	IONotificationPortSetDispatchQueue(ctx->notify, ctx->hid_queue);
	if (out)
		*out = ctx;
	return LIBUSB_SUCCESS;
}

static void usbi_noop(void *unused) { (void)unused; }

void libusb_exit(libusb_context *ctx) {
	if (ctx == NULL)
		return;

	while (ctx->handles)
		libusb_close(ctx->handles);

	if (ctx->arrived_iter)
		IOObjectRelease(ctx->arrived_iter);
	if (ctx->left_iter)
		IOObjectRelease(ctx->left_iter);
	IONotificationPortDestroy(ctx->notify);
	// Both queues are serial: once these return nothing of ours is running on them or will be again.
	dispatch_sync_f(ctx->hid_queue, NULL, usbi_noop);
	dispatch_sync_f(ctx->ctrl_queue, NULL, usbi_noop);

	while (ctx->hotplug_head) {
		struct usbi_hotplug_event *e = ctx->hotplug_head;
		ctx->hotplug_head = e->next;
		free(e);
	}
	while (ctx->devices) {
		libusb_device *dev = ctx->devices;
		ctx->devices = dev->next;
		IOObjectRelease(dev->service);
		free(dev->alts);
		free(dev);
	}

	dispatch_release(ctx->hid_queue);
	dispatch_release(ctx->ctrl_queue);
	pthread_cond_destroy(&ctx->cond);
	pthread_mutex_destroy(&ctx->lock);
	free(ctx);
}

int libusb_set_option(libusb_context *ctx, enum libusb_option option, ...) {
	(void)ctx;
	if (option != LIBUSB_OPTION_LOG_LEVEL)
		return LIBUSB_ERROR_NOT_SUPPORTED;
	va_list ap;
	va_start(ap, option);
	int level = va_arg(ap, int);
	va_end(ap);
	usbi_log_level = level < LIBUSB_LOG_LEVEL_NONE	  ? LIBUSB_LOG_LEVEL_NONE
					 : level > LIBUSB_LOG_LEVEL_DEBUG ? LIBUSB_LOG_LEVEL_DEBUG
													  : level;
	return LIBUSB_SUCCESS;
}

const struct libusb_version *libusb_get_version(void) {
	static const struct libusb_version version = {1, 0, 0, 0, "", "libsurvive IOKit HID backend"};
	return &version;
}

int libusb_has_capability(uint32_t capability) {
	return capability == LIBUSB_CAP_HAS_CAPABILITY || capability == LIBUSB_CAP_HAS_HOTPLUG;
}

const char *libusb_error_name(int error_code) {
	switch (error_code) {
	case LIBUSB_SUCCESS:
		return "LIBUSB_SUCCESS";
	case LIBUSB_ERROR_IO:
		return "LIBUSB_ERROR_IO";
	case LIBUSB_ERROR_INVALID_PARAM:
		return "LIBUSB_ERROR_INVALID_PARAM";
	case LIBUSB_ERROR_ACCESS:
		return "LIBUSB_ERROR_ACCESS";
	case LIBUSB_ERROR_NO_DEVICE:
		return "LIBUSB_ERROR_NO_DEVICE";
	case LIBUSB_ERROR_NOT_FOUND:
		return "LIBUSB_ERROR_NOT_FOUND";
	case LIBUSB_ERROR_BUSY:
		return "LIBUSB_ERROR_BUSY";
	case LIBUSB_ERROR_TIMEOUT:
		return "LIBUSB_ERROR_TIMEOUT";
	case LIBUSB_ERROR_OVERFLOW:
		return "LIBUSB_ERROR_OVERFLOW";
	case LIBUSB_ERROR_PIPE:
		return "LIBUSB_ERROR_PIPE";
	case LIBUSB_ERROR_INTERRUPTED:
		return "LIBUSB_ERROR_INTERRUPTED";
	case LIBUSB_ERROR_NO_MEM:
		return "LIBUSB_ERROR_NO_MEM";
	case LIBUSB_ERROR_NOT_SUPPORTED:
		return "LIBUSB_ERROR_NOT_SUPPORTED";
	case LIBUSB_ERROR_OTHER:
		return "LIBUSB_ERROR_OTHER";
	}
	return "**UNKNOWN**";
}

ssize_t libusb_get_device_list(libusb_context *ctx, libusb_device ***list) {
	pthread_mutex_lock(&ctx->lock);
	size_t cnt = 0;
	for (libusb_device *dev = ctx->devices; dev; dev = dev->next)
		cnt += !dev->gone;

	libusb_device **rtn = calloc(cnt + 1, sizeof(libusb_device *));
	if (rtn) {
		size_t i = 0;
		for (libusb_device *dev = ctx->devices; dev; dev = dev->next) {
			if (!dev->gone)
				rtn[i++] = dev;
		}
	}
	pthread_mutex_unlock(&ctx->lock);

	*list = rtn;
	return rtn ? (ssize_t)cnt : LIBUSB_ERROR_NO_MEM;
}

void libusb_free_device_list(libusb_device **list, int unref_devices) {
	(void)unref_devices;
	free(list);
}

int libusb_hotplug_register_callback(libusb_context *ctx, int events, int flags, int vendor_id, int product_id,
									 int dev_class, libusb_hotplug_callback_fn cb_fn, void *user_data,
									 libusb_hotplug_callback_handle *callback_handle) {
	// One unfiltered callback is all the driver registers.
	if (cb_fn == NULL || vendor_id != LIBUSB_HOTPLUG_MATCH_ANY || product_id != LIBUSB_HOTPLUG_MATCH_ANY ||
		dev_class != LIBUSB_HOTPLUG_MATCH_ANY)
		return LIBUSB_ERROR_NOT_SUPPORTED;

	libusb_device **present = NULL;
	size_t present_cnt = 0;

	pthread_mutex_lock(&ctx->lock);
	if (ctx->hotplug_cb) {
		pthread_mutex_unlock(&ctx->lock);
		return LIBUSB_ERROR_BUSY;
	}
	// Taking the snapshot and installing the callback under one lock means every device is reported exactly once:
	// either from the snapshot below or as a queued arrival.
	if ((flags & LIBUSB_HOTPLUG_ENUMERATE) && (events & LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED)) {
		for (libusb_device *dev = ctx->devices; dev; dev = dev->next)
			present_cnt += !dev->gone;
		present = calloc(present_cnt + 1, sizeof(libusb_device *));
		present_cnt = 0;
		for (libusb_device *dev = ctx->devices; dev && present; dev = dev->next) {
			if (!dev->gone)
				present[present_cnt++] = dev;
		}
	}
	ctx->hotplug_cb = cb_fn;
	ctx->hotplug_user = user_data;
	ctx->hotplug_events = events;
	pthread_mutex_unlock(&ctx->lock);

	if (callback_handle)
		*callback_handle = 1;

	for (size_t i = 0; present && i < present_cnt; i++) {
		if (cb_fn(ctx, present[i], LIBUSB_HOTPLUG_EVENT_DEVICE_ARRIVED, user_data)) {
			libusb_hotplug_deregister_callback(ctx, 1);
			break;
		}
	}
	free(present);
	return LIBUSB_SUCCESS;
}

void libusb_hotplug_deregister_callback(libusb_context *ctx, libusb_hotplug_callback_handle callback_handle) {
	(void)callback_handle;
	pthread_mutex_lock(&ctx->lock);
	ctx->hotplug_cb = NULL;
	ctx->hotplug_events = 0;
	pthread_mutex_unlock(&ctx->lock);
}

/***************************************************************************************************************
 * HID interfaces
 ***************************************************************************************************************/

static struct usbi_report *usbi_ring_entry(struct usbi_iface *iface, unsigned idx) {
	return (struct usbi_report *)(iface->ring + (size_t)(idx % USBI_RING_LEN) * iface->ring_stride);
}

static void usbi_hid_report(void *context, IOReturn result, void *sender, IOHIDReportType type, uint32_t report_id,
							uint8_t *report, CFIndex report_length) {
	(void)sender, (void)type, (void)report_id;
	struct usbi_iface *iface = context;
	libusb_context *ctx = iface->handle->dev->ctx;
	if (result != kIOReturnSuccess || report_length <= 0)
		return;

	pthread_mutex_lock(&ctx->lock);
	iface->received++;
	// Like a real endpoint with no transfer queued, nothing is kept until someone has asked for data.
	if (iface->armed) {
		if (iface->ring_count == USBI_RING_LEN) {
			iface->ring_head = (iface->ring_head + 1) % USBI_RING_LEN;
			iface->ring_count--;
			iface->dropped++;
		}
		struct usbi_report *r = usbi_ring_entry(iface, iface->ring_head + iface->ring_count);
		r->seq = ctx->next_seq++;
		r->len = (uint32_t)((size_t)report_length < iface->report_cap ? (size_t)report_length : iface->report_cap);
		memcpy(r->data, report, r->len);
		iface->ring_count++;
		pthread_cond_broadcast(&ctx->cond);
	}
	pthread_mutex_unlock(&ctx->lock);
}

static void usbi_hid_removed(void *context, IOReturn result, void *sender) {
	(void)result, (void)sender;
	struct usbi_iface *iface = context;
	libusb_context *ctx = iface->handle->dev->ctx;
	pthread_mutex_lock(&ctx->lock);
	iface->removed = true;
	pthread_cond_broadcast(&ctx->cond);
	pthread_mutex_unlock(&ctx->lock);
}

/**
 * Finds the IOHIDDevices below a USB device. `ifnum` is the bInterfaceNumber of the IOUSBHostInterface we are
 * underneath, once we have passed one. A hub's downstream devices also hang below it in the service plane; those are
 * separate libusb_devices and are not descended into.
 */
static void usbi_collect_hid(io_registry_entry_t entry, int ifnum, int depth, libusb_device_handle *h) {
	io_iterator_t children = IO_OBJECT_NULL;
	if (depth > 8 || IORegistryEntryGetChildIterator(entry, kIOServicePlane, &children) != KERN_SUCCESS)
		return;

	io_registry_entry_t child;
	while ((child = IOIteratorNext(children))) {
		if (IOObjectConformsTo(child, "IOUSBHostDevice")) {
			// someone else's device
		} else if (IOObjectConformsTo(child, "IOHIDDevice")) {
			IOHIDDeviceRef hid = h->iface_cnt < USBI_MAX_IFACES ? IOHIDDeviceCreate(kCFAllocatorDefault, child) : NULL;
			if (hid) {
				struct usbi_iface *iface = &h->ifaces[h->iface_cnt++];
				memset(iface, 0, sizeof(*iface));
				iface->handle = h;
				iface->hid = hid;
				iface->number = ifnum < 0 ? 0 : ifnum;
			}
		} else {
			long v = 0;
			int child_ifnum = ifnum;
			if (IOObjectConformsTo(child, "IOUSBHostInterface") &&
				usbi_registry_int(child, CFSTR("bInterfaceNumber"), &v))
				child_ifnum = (int)v;
			usbi_collect_hid(child, child_ifnum, depth + 1, h);
		}
		IOObjectRelease(child);
	}
	IOObjectRelease(children);
}

static void usbi_release_hid(libusb_device_handle *h) {
	for (int i = 0; i < h->iface_cnt; i++)
		CFRelease(h->ifaces[i].hid);
	h->iface_cnt = 0;
}

static struct usbi_iface *usbi_iface_by_number(libusb_device_handle *h, int number) {
	for (int i = 0; i < h->iface_cnt; i++) {
		if (h->ifaces[i].number == number)
			return &h->ifaces[i];
	}
	return NULL;
}

static struct usbi_iface *usbi_iface_by_endpoint(libusb_device_handle *h, uint8_t endpoint) {
	for (int i = 0; i < h->iface_cnt; i++) {
		if (h->ifaces[i].endpoint == endpoint)
			return &h->ifaces[i];
	}
	if (h->dev->have_config)
		return NULL;

	// Layout was guessed (see usbi_device_prepare): hand endpoints out in interface order as they are first asked for.
	// That matches every known lighthouse device, whose HID interfaces carry ascending endpoint addresses.
	for (int i = 0; i < h->iface_cnt; i++) {
		if (h->ifaces[i].endpoint == 0 && h->ifaces[i].claimed) {
			usbi_log(LIBUSB_LOG_LEVEL_INFO, "assuming endpoint 0x%02x of %04x:%04x is on interface %d", endpoint,
					 h->dev->vid, h->dev->pid, h->ifaces[i].number);
			h->ifaces[i].endpoint = endpoint;
			return &h->ifaces[i];
		}
	}
	return NULL;
}

int libusb_open(libusb_device *dev, libusb_device_handle **dev_handle) {
	*dev_handle = NULL;
	if (dev->gone)
		return LIBUSB_ERROR_NO_DEVICE;
	usbi_device_prepare(dev);

	libusb_device_handle *h = calloc(1, sizeof(*h));
	if (h == NULL)
		return LIBUSB_ERROR_NO_MEM;
	h->dev = dev;

	// The HID driver attaches to a new device's interfaces a moment after the device itself is announced.
	int expected = dev->have_config ? usbi_expected_hid_ifaces(dev) : 0;
	uint64_t give_up = usbi_now_ns() + USBI_SETTLE_TIMEOUT_NS;
	for (;;) {
		usbi_collect_hid(dev->service, -1, 0, h);
		if (h->iface_cnt >= expected || dev->gone || usbi_now_ns() >= give_up)
			break;
		usbi_release_hid(h);
		usbi_sleep_ms(50);
	}
	if (h->iface_cnt < expected) {
		usbi_log(LIBUSB_LOG_LEVEL_WARNING,
				 "%04x:%04x has %d HID interfaces but macOS only attached a HID driver to %d of them", dev->vid,
				 dev->pid, expected, h->iface_cnt);
	}

	for (int i = 0; i < h->iface_cnt; i++) {
		struct usbi_iface *iface = &h->ifaces[i];
		iface->endpoint = usbi_interrupt_in_endpoint(dev, iface->number);
		usbi_log(LIBUSB_LOG_LEVEL_DEBUG, "%04x:%04x interface %d: HID device found, interrupt IN endpoint 0x%02x",
				 dev->vid, dev->pid, iface->number, iface->endpoint);
	}

	pthread_mutex_lock(&dev->ctx->lock);
	h->next = dev->ctx->handles;
	dev->ctx->handles = h;
	pthread_mutex_unlock(&dev->ctx->lock);

	*dev_handle = h;
	return LIBUSB_SUCCESS;
}

libusb_device *libusb_get_device(libusb_device_handle *dev_handle) { return dev_handle ? dev_handle->dev : NULL; }

int libusb_set_auto_detach_kernel_driver(libusb_device_handle *dev_handle, int enable) {
	// Nothing to detach: we talk to the devices through the system's HID driver rather than instead of it.
	(void)dev_handle, (void)enable;
	return LIBUSB_SUCCESS;
}

int libusb_claim_interface(libusb_device_handle *h, int interface_number) {
	libusb_context *ctx = h->dev->ctx;
	struct usbi_iface *iface = usbi_iface_by_number(h, interface_number);
	// Interfaces without a HID driver (audio, cameras, ...) carry nothing the driver wants; claiming them is a no-op.
	if (iface == NULL || iface->claimed)
		return LIBUSB_SUCCESS;
	if (h->dev->gone)
		return LIBUSB_ERROR_NO_DEVICE;

	IOReturn ret = IOHIDDeviceOpen(iface->hid, kIOHIDOptionsTypeNone);
	if (ret != kIOReturnSuccess) {
		// macOS only lets applications the user has approved read keyboards and pointing devices. Lighthouse hardware
		// is neither (its HID interfaces are vendor defined), so this is not expected for it.
		usbi_log(LIBUSB_LOG_LEVEL_WARNING, "IOHIDDeviceOpen failed for %04x:%04x interface %d: 0x%08x%s", h->dev->vid,
				 h->dev->pid, interface_number, ret,
				 ret == kIOReturnNotPermitted
					 ? " (not permitted; if this interface is a keyboard or pointing device, macOS wants Input "
					   "Monitoring approval for the application under System Settings > Privacy & Security)"
					 : "");
		return usbi_error_from_ioreturn(ret);
	}

	long max_input = 0;
	CFTypeRef prop = IOHIDDeviceGetProperty(iface->hid, CFSTR(kIOHIDMaxInputReportSizeKey));
	if (prop && CFGetTypeID(prop) == CFNumberGetTypeID())
		CFNumberGetValue((CFNumberRef)prop, kCFNumberLongType, &max_input);

	size_t report_cap = max_input > USBI_MIN_REPORT_CAP ? (size_t)max_input : USBI_MIN_REPORT_CAP;
	size_t stride = (sizeof(struct usbi_report) + report_cap + 7) & ~(size_t)7;
	uint8_t *hid_buffer = malloc(report_cap);
	uint8_t *ring = malloc(stride * USBI_RING_LEN);
	dispatch_semaphore_t cancel_done = dispatch_semaphore_create(0);
	if (hid_buffer == NULL || ring == NULL || cancel_done == NULL) {
		free(hid_buffer);
		free(ring);
		if (cancel_done)
			dispatch_release(cancel_done);
		IOHIDDeviceClose(iface->hid, kIOHIDOptionsTypeNone);
		return LIBUSB_ERROR_NO_MEM;
	}

	pthread_mutex_lock(&ctx->lock);
	iface->report_cap = report_cap;
	iface->ring_stride = stride;
	iface->hid_buffer = hid_buffer;
	iface->ring = ring;
	iface->cancel_done = cancel_done;
	iface->claimed = true;
	pthread_mutex_unlock(&ctx->lock);

	IOHIDDeviceRegisterInputReportCallback(iface->hid, hid_buffer, (CFIndex)report_cap, usbi_hid_report, iface);
	IOHIDDeviceRegisterRemovalCallback(iface->hid, usbi_hid_removed, iface);
	IOHIDDeviceSetDispatchQueue(iface->hid, ctx->hid_queue);
	IOHIDDeviceSetCancelHandler(iface->hid, ^{
	  dispatch_semaphore_signal(cancel_done);
	});
	IOHIDDeviceActivate(iface->hid);

	usbi_log(LIBUSB_LOG_LEVEL_DEBUG, "claimed %04x:%04x interface %d (max input report %ld bytes)", h->dev->vid,
			 h->dev->pid, interface_number, max_input);
	return LIBUSB_SUCCESS;
}

int libusb_release_interface(libusb_device_handle *h, int interface_number) {
	// Interfaces stay open until libusb_close; there is no other client to hand them to in the meantime.
	return usbi_iface_by_number(h, interface_number) ? LIBUSB_SUCCESS : LIBUSB_ERROR_NOT_FOUND;
}

int libusb_clear_halt(libusb_device_handle *h, unsigned char endpoint) {
	libusb_context *ctx = h->dev->ctx;
	pthread_mutex_lock(&ctx->lock);
	struct usbi_iface *iface = usbi_iface_by_endpoint(h, endpoint);
	if (iface)
		iface->ring_head = iface->ring_count = 0;
	pthread_mutex_unlock(&ctx->lock);
	return iface ? LIBUSB_SUCCESS : LIBUSB_ERROR_NOT_FOUND;
}

static void usbi_pending_remove(libusb_context *ctx, struct usbi_transfer *t) {
	for (struct usbi_transfer **p = &ctx->pending; *p; p = &(*p)->next) {
		if (*p == t) {
			*p = t->next;
			t->next = NULL;
			return;
		}
	}
}

void libusb_close(libusb_device_handle *h) {
	if (h == NULL)
		return;
	libusb_context *ctx = h->dev->ctx;

	pthread_mutex_lock(&ctx->lock);
	for (libusb_device_handle **p = &ctx->handles; *p; p = &(*p)->next) {
		if (*p == h) {
			*p = h->next;
			break;
		}
	}

	// As in libusb, transfers still outstanding on a handle that gets closed are dropped without a callback.
	int abandoned = 0;
	for (struct usbi_transfer *t = ctx->pending, *next; t; t = next) {
		next = t->next;
		if (t->pub.dev_handle != h)
			continue;
		usbi_pending_remove(ctx, t);
		if (t->state == USBI_EXECUTING)
			t->handle_closed = true; // usbi_control_execute finishes the bookkeeping
		else
			t->state = USBI_IDLE;
		abandoned++;
	}
	for (int i = 0; i < h->iface_cnt; i++)
		h->ifaces[i].armed = false;
	pthread_mutex_unlock(&ctx->lock);

	if (abandoned)
		usbi_log(LIBUSB_LOG_LEVEL_WARNING, "%04x:%04x closed with %d transfers still pending", h->dev->vid, h->dev->pid,
				 abandoned);

	// Input reports reference the interface until its cancel handler has run, so wait for that before freeing. `lock`
	// must not be held here: a report handler blocked on it would keep the cancel handler from ever running.
	bool leak = false;
	for (int i = 0; i < h->iface_cnt; i++) {
		struct usbi_iface *iface = &h->ifaces[i];
		if (iface->claimed) {
			usbi_log(LIBUSB_LOG_LEVEL_DEBUG, "closing %04x:%04x interface %d: %llu reports received, %llu dropped",
					 h->dev->vid, h->dev->pid, iface->number, iface->received, iface->dropped);
			IOHIDDeviceCancel(iface->hid);
			if (dispatch_semaphore_wait(iface->cancel_done, dispatch_time(DISPATCH_TIME_NOW, USBI_CANCEL_TIMEOUT_NS))) {
				usbi_log(LIBUSB_LOG_LEVEL_ERROR, "timed out shutting down %04x:%04x interface %d", h->dev->vid,
						 h->dev->pid, iface->number);
				leak = true;
				continue;
			}
			IOHIDDeviceClose(iface->hid, kIOHIDOptionsTypeNone);
			dispatch_release(iface->cancel_done);
			free(iface->hid_buffer);
			free(iface->ring);
		}
		CFRelease(iface->hid);
	}
	// If a cancel handler never came back something may still call into the handle; leaking it beats a use after free.
	if (!leak)
		free(h);
}

/***************************************************************************************************************
 * Transfers
 ***************************************************************************************************************/

struct libusb_transfer *libusb_alloc_transfer(int iso_packets) {
	(void)iso_packets;
	struct usbi_transfer *t = calloc(1, sizeof(*t));
	return t ? &t->pub : NULL;
}

static void usbi_transfer_destroy(struct usbi_transfer *t) {
	if (t->pub.flags & LIBUSB_TRANSFER_FREE_BUFFER)
		free(t->pub.buffer);
	free(t);
}

void libusb_free_transfer(struct libusb_transfer *transfer) {
	if (transfer == NULL)
		return;
	struct usbi_transfer *t = USBI_TRANSFER(transfer);
	if (t->ctx) {
		pthread_mutex_lock(&t->ctx->lock);
		bool executing = t->state == USBI_EXECUTING;
		if (t->state != USBI_IDLE)
			usbi_pending_remove(t->ctx, t);
		if (executing)
			t->free_when_done = true;
		pthread_mutex_unlock(&t->ctx->lock);
		if (executing)
			return;
	}
	usbi_transfer_destroy(t);
}

/** Runs one GET_REPORT / SET_REPORT on ctrl_queue. */
static void usbi_control_execute(void *arg) {
	struct usbi_transfer *t = arg;
	libusb_context *ctx = t->ctx;
	const unsigned char *setup = t->pub.buffer;
	unsigned char *data = t->pub.buffer + LIBUSB_CONTROL_SETUP_SIZE;
	uint8_t bmRequestType = setup[0], bRequest = setup[1];
	uint16_t wValue = (uint16_t)(setup[2] | (setup[3] << 8));
	uint16_t wIndex = (uint16_t)(setup[4] | (setup[5] << 8));
	uint16_t wLength = (uint16_t)(setup[6] | (setup[7] << 8));

	enum libusb_transfer_status status = LIBUSB_TRANSFER_ERROR;
	int actual = 0;
	IOHIDDeviceRef hid = NULL;

	pthread_mutex_lock(&ctx->lock);
	if (t->cancelled) {
		status = LIBUSB_TRANSFER_CANCELLED;
	} else if (t->handle_closed) {
		status = LIBUSB_TRANSFER_NO_DEVICE;
	} else {
		libusb_device_handle *h = t->pub.dev_handle;
		struct usbi_iface *iface = usbi_iface_by_number(h, wIndex & 0xff);
		if (h->dev->gone || (iface && iface->removed))
			status = LIBUSB_TRANSFER_NO_DEVICE;
		else if (iface && iface->claimed)
			hid = (IOHIDDeviceRef)CFRetain(iface->hid);
	}
	pthread_mutex_unlock(&ctx->lock);

	if (hid) {
		// The only control requests a HID device can be sent through the HID stack are its class requests; conveniently
		// those are also the only ones the driver uses. wValue is (report type << 8 | report id), with HID's report
		// types being IOKit's plus one. The data stage is passed through untouched in both directions.
		IOReturn ret = kIOReturnUnsupported;
		int report_type = (wValue >> 8) - 1;
		uint8_t report_id = wValue & 0xff;
		bool class_to_interface = (bmRequestType & 0x7f) == (LIBUSB_REQUEST_TYPE_CLASS | LIBUSB_RECIPIENT_INTERFACE);
		bool device_to_host = bmRequestType & LIBUSB_ENDPOINT_IN;

		if (class_to_interface && report_type >= kIOHIDReportTypeInput && report_type <= kIOHIDReportTypeFeature) {
			if (bRequest == USBI_HID_SET_REPORT && !device_to_host) {
				ret = IOHIDDeviceSetReport(hid, (IOHIDReportType)report_type, report_id, data, wLength);
				if (ret == kIOReturnSuccess)
					actual = wLength;
			} else if (bRequest == USBI_HID_GET_REPORT && device_to_host) {
				// Read into a buffer of our own so that only the bytes the device actually sent reach the caller's.
				CFIndex len = wLength;
				uint8_t *reply = calloc(1, (size_t)wLength + 1);
				if (reply) {
					reply[0] = report_id;
					ret = IOHIDDeviceGetReport(hid, (IOHIDReportType)report_type, report_id, reply, &len);
					if (ret == kIOReturnSuccess) {
						actual = (int)(len < 0 ? 0 : len > wLength ? wLength : len);
						memcpy(data, reply, (size_t)actual);
					}
					free(reply);
				}
			}
		}
		status = usbi_status_from_ioreturn(ret);
		if (ret != kIOReturnSuccess) {
			// Stalls are routine and get retried; anything else is worth seeing without having to ask for it.
			usbi_log(status == LIBUSB_TRANSFER_STALL ? LIBUSB_LOG_LEVEL_INFO : LIBUSB_LOG_LEVEL_WARNING,
					 "control request failed: bmRequestType 0x%02x bRequest 0x%02x wValue 0x%04x wIndex %d wLength %d "
					 "-> 0x%08x",
					 bmRequestType, bRequest, wValue, wIndex, wLength, ret);
		}
		CFRelease(hid);
	}

	pthread_mutex_lock(&ctx->lock);
	bool destroy = t->free_when_done;
	if (destroy || t->handle_closed) {
		t->state = USBI_IDLE;
	} else {
		t->pub.status = status;
		t->pub.actual_length = actual;
		t->state = USBI_DONE;
		pthread_cond_broadcast(&ctx->cond);
	}
	pthread_mutex_unlock(&ctx->lock);
	if (destroy)
		usbi_transfer_destroy(t);
}

int libusb_submit_transfer(struct libusb_transfer *transfer) {
	struct usbi_transfer *t = USBI_TRANSFER(transfer);
	libusb_device_handle *h = transfer->dev_handle;
	if (h == NULL || transfer->buffer == NULL)
		return LIBUSB_ERROR_INVALID_PARAM;
	if (transfer->type != LIBUSB_TRANSFER_TYPE_CONTROL &&
		!(transfer->type == LIBUSB_TRANSFER_TYPE_INTERRUPT && (transfer->endpoint & LIBUSB_ENDPOINT_IN)))
		return LIBUSB_ERROR_NOT_SUPPORTED;

	libusb_context *ctx = h->dev->ctx;
	int rtn = LIBUSB_SUCCESS;

	pthread_mutex_lock(&ctx->lock);
	struct usbi_iface *iface = NULL;
	if (t->state != USBI_IDLE) {
		rtn = LIBUSB_ERROR_BUSY;
	} else if (h->dev->gone) {
		rtn = LIBUSB_ERROR_NO_DEVICE;
	} else if (transfer->type == LIBUSB_TRANSFER_TYPE_INTERRUPT) {
		iface = usbi_iface_by_endpoint(h, transfer->endpoint);
		if (iface == NULL || !iface->claimed)
			rtn = LIBUSB_ERROR_NOT_FOUND;
		else if (iface->removed)
			rtn = LIBUSB_ERROR_NO_DEVICE;
	}

	if (rtn == LIBUSB_SUCCESS) {
		t->ctx = ctx;
		t->iface = iface;
		t->cancelled = t->handle_closed = t->free_when_done = false;
		t->deadline_ns = transfer->timeout ? usbi_now_ns() + transfer->timeout * 1000000ull : 0;
		transfer->status = LIBUSB_TRANSFER_COMPLETED;
		transfer->actual_length = 0;

		struct usbi_transfer **tail = &ctx->pending;
		while (*tail)
			tail = &(*tail)->next;
		*tail = t;
		t->next = NULL;

		if (iface) {
			t->state = USBI_PENDING;
			iface->armed = true;
			// A report may already be waiting; make sure a concurrent libusb_handle_events takes another look.
			pthread_cond_broadcast(&ctx->cond);
		} else {
			t->state = USBI_EXECUTING;
			dispatch_async_f(ctx->ctrl_queue, t, usbi_control_execute);
		}
	}
	pthread_mutex_unlock(&ctx->lock);
	return rtn;
}

int libusb_cancel_transfer(struct libusb_transfer *transfer) {
	struct usbi_transfer *t = USBI_TRANSFER(transfer);
	if (t->ctx == NULL)
		return LIBUSB_ERROR_NOT_FOUND;

	int rtn = LIBUSB_ERROR_NOT_FOUND;
	pthread_mutex_lock(&t->ctx->lock);
	if (t->state != USBI_IDLE) {
		// The callback still runs, with LIBUSB_TRANSFER_CANCELLED, from the next libusb_handle_events.
		t->cancelled = true;
		rtn = LIBUSB_SUCCESS;
		pthread_cond_broadcast(&t->ctx->cond);
	}
	pthread_mutex_unlock(&t->ctx->lock);
	return rtn;
}

/**
 * Picks the next transfer whose callback is due, takes it off the pending list and fills in its result. Among
 * interrupt transfers with a report waiting the oldest report wins, so reports reach the driver in the order they
 * arrived even across interfaces. Call with `lock` held.
 */
static struct usbi_transfer *usbi_next_completed(libusb_context *ctx, uint64_t now) {
	struct usbi_transfer *chosen = NULL, *with_data = NULL;
	uint64_t oldest = UINT64_MAX;

	for (struct usbi_transfer *t = ctx->pending; t && !chosen; t = t->next) {
		if (t->state == USBI_DONE) {
			if (t->cancelled)
				t->pub.status = LIBUSB_TRANSFER_CANCELLED;
			chosen = t;
		} else if (t->state == USBI_PENDING) {
			struct usbi_iface *iface = t->iface;
			if (t->cancelled) {
				t->pub.status = LIBUSB_TRANSFER_CANCELLED;
				chosen = t;
			} else if (iface->ring_count) {
				uint64_t seq = usbi_ring_entry(iface, iface->ring_head)->seq;
				if (seq < oldest) {
					oldest = seq;
					with_data = t;
				}
			} else if (iface->removed || iface->handle->dev->gone) {
				t->pub.status = LIBUSB_TRANSFER_NO_DEVICE;
				chosen = t;
			} else if (t->deadline_ns && now >= t->deadline_ns) {
				t->pub.status = LIBUSB_TRANSFER_TIMED_OUT;
				chosen = t;
			}
		}
	}

	if (chosen == NULL && with_data) {
		struct usbi_iface *iface = with_data->iface;
		struct usbi_report *r = usbi_ring_entry(iface, iface->ring_head);
		int len = (int)r->len < with_data->pub.length ? (int)r->len : with_data->pub.length;
		memcpy(with_data->pub.buffer, r->data, (size_t)len);
		with_data->pub.actual_length = len;
		with_data->pub.status = LIBUSB_TRANSFER_COMPLETED;
		iface->ring_head = (iface->ring_head + 1) % USBI_RING_LEN;
		iface->ring_count--;
		chosen = with_data;
	}

	if (chosen) {
		usbi_pending_remove(ctx, chosen);
		chosen->state = USBI_IDLE;
	}
	return chosen;
}

static int usbi_handle_events(libusb_context *ctx, uint64_t timeout_ns) {
	uint64_t give_up = usbi_now_ns() + timeout_ns;
	int handled = 0;

	pthread_mutex_lock(&ctx->lock);
	for (;;) {
		while (ctx->hotplug_head) {
			struct usbi_hotplug_event *e = ctx->hotplug_head;
			ctx->hotplug_head = e->next;
			if (ctx->hotplug_head == NULL)
				ctx->hotplug_tail = NULL;

			libusb_hotplug_callback_fn cb = ctx->hotplug_cb;
			void *user = ctx->hotplug_user;
			if (cb && (ctx->hotplug_events & e->event)) {
				pthread_mutex_unlock(&ctx->lock);
				int deregister = cb(ctx, e->dev, e->event, user);
				pthread_mutex_lock(&ctx->lock);
				if (deregister)
					ctx->hotplug_cb = NULL;
			}
			free(e);
			handled++;
		}

		// One at a time: a callback is free to resubmit, cancel or free any transfer, including ones that were also
		// ready, so nothing about the pending list can be assumed once the lock has been dropped.
		struct usbi_transfer *t;
		while (handled < USBI_MAX_EVENTS_PER_CALL && (t = usbi_next_completed(ctx, usbi_now_ns()))) {
			libusb_transfer_cb_fn cb = t->pub.callback;
			pthread_mutex_unlock(&ctx->lock);
			if (cb)
				cb(&t->pub);
			pthread_mutex_lock(&ctx->lock);
			handled++;
		}

		uint64_t now = usbi_now_ns();
		if (handled || now >= give_up)
			break;

		uint64_t wake = give_up;
		for (struct usbi_transfer *p = ctx->pending; p; p = p->next) {
			if (p->state == USBI_PENDING && p->deadline_ns && p->deadline_ns < wake)
				wake = p->deadline_ns;
		}
		if (wake > now) {
			struct timespec rel = {.tv_sec = (time_t)((wake - now) / 1000000000ull),
								   .tv_nsec = (long)((wake - now) % 1000000000ull)};
			pthread_cond_timedwait_relative_np(&ctx->cond, &ctx->lock, &rel);
		}
	}
	pthread_mutex_unlock(&ctx->lock);
	return LIBUSB_SUCCESS;
}

int libusb_handle_events_timeout(libusb_context *ctx, struct timeval *tv) {
	return usbi_handle_events(ctx, tv ? (uint64_t)tv->tv_sec * 1000000000ull + (uint64_t)tv->tv_usec * 1000ull : 0);
}

int libusb_handle_events(libusb_context *ctx) { return usbi_handle_events(ctx, USBI_DEFAULT_EVENT_TIMEOUT_NS); }
