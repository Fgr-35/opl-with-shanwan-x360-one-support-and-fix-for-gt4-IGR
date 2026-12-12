#include "types.h"
#include "loadcore.h"
#include "stdio.h"
#include "sifrpc.h"
#include "sysclib.h"
#include "usbd.h"
#include "usbd_macro.h"
#include "thbase.h"
#include "thsemap.h"
#include "ds34usb.h"
#include "sys_utils.h"
#include "padmacro.h"

// #define DPRINTF(x...) printf(x)
#define DPRINTF(x...)

#define REQ_USB_OUT (USB_DIR_OUT | USB_TYPE_CLASS | USB_RECIP_INTERFACE)
#define REQ_USB_IN  (USB_DIR_IN | USB_TYPE_CLASS | USB_RECIP_INTERFACE)

#define MAX_PADS 4

#define SHANWAN_VID     0x2563
#define SHANWAN_PS3_PID 0x0575

static u8 output_01_report[] =
    {
        0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x02,
        0xff, 0x27, 0x10, 0x00, 0x32,
        0xff, 0x27, 0x10, 0x00, 0x32,
        0xff, 0x27, 0x10, 0x00, 0x32,
        0xff, 0x27, 0x10, 0x00, 0x32,
        0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00};

static u8 led_patterns[][2] =
    {
        {0x1C, 0x02},
        {0x1A, 0x04},
        {0x16, 0x08},
        {0x0E, 0x10},
};

static u8 power_level[] =
    {
        0x00, 0x00, 0x02, 0x06, 0x0E, 0x1E};

static u8 rgbled_patterns[][2][3] =
    {
        {{0x00, 0x00, 0x10}, {0x00, 0x00, 0x7F}}, // light blue/blue
        {{0x00, 0x10, 0x00}, {0x00, 0x7F, 0x00}}, // light green/green
        {{0x10, 0x10, 0x00}, {0x7F, 0x7F, 0x00}}, // light yellow/yellow
        {{0x00, 0x10, 0x10}, {0x00, 0x7F, 0x7F}}, // light cyan/cyan
};

static u8 usb_buf[MAX_BUFFER_SIZE + 32] __attribute((aligned(16))) = {0};
// Per-port isolated DMA buffers & async transfer tracking (avoids modifying ds34usb.h)
static u8 port_data_buf[MAX_PADS][MAX_BUFFER_SIZE + 32] __attribute((aligned(16)));
static volatile int port_data_pending[MAX_PADS] = {0};
static volatile int port_data_result[MAX_PADS] = {-1};
static u8 port_is_shanwan[MAX_PADS] = {0};
enum {
    SUBTYPE_SONY = 0,
    SUBTYPE_SHANWAN,
    SUBTYPE_XBOX360,
    SUBTYPE_XBOXONE
};

static u8 xbox_init_buf[0x10] __attribute((aligned(16))) = {0};
static u8 xone_pkt_on[0x10]   __attribute((aligned(16))) = { 0x05, 0x20, 0x00, 0x01, 0x00 };
static u8 xone_pkt_led[0x10]  __attribute((aligned(16))) = { 0x0A, 0x20, 0x00, 0x03, 0x00, 0x01, 0x14 };
static u8 xone_pkt_auth[0x10] __attribute((aligned(16))) = { 0x06, 0x20, 0x00, 0x02, 0x01, 0x00 };
static u8 xone_ack_buf[0x10]  __attribute((aligned(16))) = {
    0x01, 0x20, 0x00, 0x09, 0x00, 0x07, 0x20, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static u8 port_subtype[MAX_PADS] = {0};
static u8 xone_seq[MAX_PADS] = {0};
static u8 xone_inited[MAX_PADS] = {0};
static u8 xone_active[MAX_PADS] = {0};
static volatile u8 port_cmd_pending[MAX_PADS] = {0};
static u8 last_lrum[MAX_PADS] = {0};
static u8 last_rrum[MAX_PADS] = {0};
static u8 rum_skip_cnt[MAX_PADS] = {0};
static u8 xbox_rum_buf[MAX_PADS][16] __attribute((aligned(16)));

static u8 xbox_axis_to_u8(u8 lo, u8 hi, int invert)
{
    s16 val = (s16)((u16)lo | ((u16)hi << 8));
    int scaled = ((int)val + 32768) >> 8;
    if (invert)
        scaled = 255 - scaled;
    if (scaled >= 124 && scaled <= 132)
        return 0x80;
    return (u8)scaled;
}

static int port_data_sema[MAX_PADS];
static u16 port_ep_size[MAX_PADS] = {0};

static u8 shape_shanwan_axis(u8 raw, u8 center, u8 mid_point)
{
    int val = (int)raw - (int)center;
    if (val >= -2 && val <= 2) {
        return 0x80;
    }

    int sign = (val < 0) ? -1 : 1;
    int abs_val = (val < 0) ? -val : val;
    int max_span = (sign < 0) ? (int)center : (255 - (int)center);
    if (max_span < 1) max_span = 127;
    if (abs_val > max_span) abs_val = max_span;

    // Check if this direction is the hyper-sensitive side (mid_point != center)
    int mid_delta = (int)mid_point - (int)center;
    int out_mag;

    if ((sign < 0 && mid_delta < -4) || (sign > 0 && mid_delta > 4)) {
        int knee = (mid_delta < 0) ? -mid_delta : mid_delta;
        if (abs_val <= knee) {
            // 0..50% physical stick tilt -> smoothly maps to 0..64 (0..50% steering)
            out_mag = (abs_val * 64) / knee;
        } else {
            // 50..100% physical stick tilt -> smoothly maps to 64..127 (50..100% steering)
            int rem_span = max_span - knee;
            if (rem_span < 1) rem_span = 1;
            out_mag = 64 + ((abs_val - knee) * 63) / rem_span;
        }
    } else {
        // Deadzone side: immediate 1:1 linear response as soon as raw leaves center
        out_mag = (abs_val * 127) / max_span;
    }

    if (out_mag > 127) out_mag = 127;
    int result = 128 + (sign * out_mag);
    if (result < 0) result = 0;
    if (result > 255) result = 255;

    return (u8)result;
}

int usb_probe(int devId);
int usb_connect(int devId);
int usb_disconnect(int devId);

static void usb_release(int pad);
static void usb_config_set(int result, int count, void *arg);

UsbDriver usb_driver = {NULL, NULL, "ds34usb", usb_probe, usb_connect, usb_disconnect};

static void DS3USB_init(int pad);
static void readReport(u8 *data, int pad);
static int LEDRumble(u8 *led, u8 lrum, u8 rrum, int pad);

ds34usb_device ds34pad[MAX_PADS];

static void send_xone_init(int pad, int allow_delay)
{
    if (ds34pad[pad].outEndp < 0 || ds34pad[pad].devId == -1)
        return;

    xone_pkt_on[0x02] = xone_seq[pad]++;
    UsbInterruptTransfer(ds34pad[pad].outEndp, xone_pkt_on, 5, NULL, NULL);
    if (allow_delay) DelayThread(100000);

    // PDP (0x0E6F) LED On
    xone_pkt_led[0x02] = xone_seq[pad]++;
    UsbInterruptTransfer(ds34pad[pad].outEndp, xone_pkt_led, 7, NULL, NULL);
    if (allow_delay) DelayThread(20000);

    // PDP (0x0E6F) Authenticate / Enable 0x20 input reports
    xone_pkt_auth[0x02] = xone_seq[pad]++;
    if (UsbInterruptTransfer(ds34pad[pad].outEndp, xone_pkt_auth, 6, NULL, NULL) == USB_RC_OK) {
        xone_inited[pad] = 1;
    }
}

int usb_probe(int devId)
{
    UsbDeviceDescriptor *device = NULL;

    DPRINTF("DS34USB: probe: devId=%i\n", devId);

    device = (UsbDeviceDescriptor *)UsbGetDeviceStaticDescriptor(devId, NULL, USB_DT_DEVICE);
    if (device == NULL) {
        DPRINTF("DS34USB: Error - Couldn't get device descriptor\n");
        return 0;
    }

    if (device->idVendor == SONY_VID && (device->idProduct == GUITAR_HERO_PS3_PID || device->idProduct == ROCK_BAND_PS3_PID)) {
        return 1;
    }

    if (device->idVendor == DS34_VID && (device->idProduct == DS3_PID || device->idProduct == DS4_PID || device->idProduct == DS4_PID_SLIM)) {
        return 1;
    }

    if (device->idVendor == SHANWAN_VID && device->idProduct == SHANWAN_PS3_PID) {
        return 1;
    }

    UsbConfigDescriptor *config = (UsbConfigDescriptor *)UsbGetDeviceStaticDescriptor(devId, device, USB_DT_CONFIG);
    if (config != NULL) {
        UsbInterfaceDescriptor *intf = (UsbInterfaceDescriptor *)((char *)config + config->bLength);
        if (intf->bInterfaceClass == 0xFF && intf->bInterfaceSubClass == 0x5D && intf->bInterfaceProtocol == 0x01)
            return 1;
        if (intf->bInterfaceClass == 0xFF && intf->bInterfaceSubClass == 0x47 && intf->bInterfaceProtocol == 0xD0)
            return 1;
    }

    return 0;
}

int usb_connect(int devId)
{
    int pad, epCount;
    UsbDeviceDescriptor *device;
    UsbConfigDescriptor *config;
    UsbInterfaceDescriptor *interface;
    UsbEndpointDescriptor *endpoint;

    DPRINTF("DS34USB: connect: devId=%i\n", devId);

    for (pad = 0; pad < MAX_PADS; pad++) {
        if (ds34pad[pad].devId == -1 && ds34pad[pad].enabled)
            break;
    }

    if (pad >= MAX_PADS) {
        DPRINTF("DS34USB: Error - only %d device allowed !\n", MAX_PADS);
        return 1;
    }

    WaitSema(ds34pad[pad].sema);

    ds34pad[pad].devId = devId;
    ds34pad[pad].status = DS34USB_STATE_AUTHORIZED;
    ds34pad[pad].controlEndp = UsbOpenEndpoint(devId, NULL);

    device = (UsbDeviceDescriptor *)UsbGetDeviceStaticDescriptor(devId, NULL, USB_DT_DEVICE);
    config = (UsbConfigDescriptor *)UsbGetDeviceStaticDescriptor(devId, device, USB_DT_CONFIG);
    interface = (UsbInterfaceDescriptor *)((char *)config + config->bLength);

    port_is_shanwan[pad] = 0;
    port_subtype[pad] = SUBTYPE_SONY;
    xone_seq[pad] = 0;
    xone_inited[pad] = 0;
	xone_active[pad] = 0;
    port_cmd_pending[pad] = 0;
    last_lrum[pad] = 0;
    last_rrum[pad] = 0;
    rum_skip_cnt[pad] = 0;

    if (device->idVendor == SHANWAN_VID && device->idProduct == SHANWAN_PS3_PID) {
        ds34pad[pad].type = DS3;
        port_is_shanwan[pad] = 1;
        port_subtype[pad] = SUBTYPE_SHANWAN;
        epCount = interface->bNumEndpoints - 1;
    } else if (interface->bInterfaceClass == 0xFF && interface->bInterfaceSubClass == 0x5D && interface->bInterfaceProtocol == 0x01) {
        ds34pad[pad].type = DS4;
        port_subtype[pad] = SUBTYPE_XBOX360;
        epCount = 0;
    } else if (interface->bInterfaceClass == 0xFF && interface->bInterfaceSubClass == 0x47 && interface->bInterfaceProtocol == 0xD0) {
        ds34pad[pad].type = DS4;
        port_subtype[pad] = SUBTYPE_XBOXONE;
        epCount = 0;
    } else if (device->idProduct == DS3_PID) {
        ds34pad[pad].type = DS3;
        epCount = interface->bNumEndpoints - 1;
    } else if (device->idProduct == GUITAR_HERO_PS3_PID) {
        ds34pad[pad].type = GUITAR_GH;
        epCount = interface->bNumEndpoints - 1;
    } else if (device->idProduct == ROCK_BAND_PS3_PID) {
        ds34pad[pad].type = GUITAR_RB;
        epCount = interface->bNumEndpoints - 1;
    } else {
        ds34pad[pad].type = DS4;
        epCount = 20; // ds4 v2 returns interface->bNumEndpoints as 0
    }

    if (port_subtype[pad] == SUBTYPE_XBOX360 || port_subtype[pad] == SUBTYPE_XBOXONE) {
        u8 *desc = (u8 *)interface + interface->bLength;
        u8 *end  = (u8 *)config + config->wTotalLength;

        while (desc < end) {
            u8 len  = desc[0x00];
            u8 type = desc[0x01];
            if (len == 0)
                break;

            if (type == USB_DT_INTERFACE) {
UsbInterfaceDescriptor *next_intf = (UsbInterfaceDescriptor *)desc;
if (next_intf->bInterfaceNumber != 0)
break;
}
if (type == USB_DT_ENDPOINT) {
UsbEndpointDescriptor *ep = (UsbEndpointDescriptor *)desc;
if ((ep->bmAttributes & USB_ENDPOINT_XFERTYPE_MASK) == USB_ENDPOINT_XFER_INT) {
if ((ep->bEndpointAddress & USB_ENDPOINT_DIR_MASK) == USB_DIR_IN && ds34pad[pad].interruptEndp < 0) {
ds34pad[pad].interruptEndp = UsbOpenEndpointAligned(devId, ep);
port_ep_size[pad] = ((u16)ep->wMaxPacketSizeHB << 8) | ep->wMaxPacketSizeLB;
if (port_ep_size[pad] == 0 || port_ep_size[pad] > MAX_BUFFER_SIZE)
port_ep_size[pad] = MAX_BUFFER_SIZE;
}
if ((ep->bEndpointAddress & USB_ENDPOINT_DIR_MASK) == USB_DIR_OUT && ds34pad[pad].outEndp < 0) {
ds34pad[pad].outEndp = UsbOpenEndpointAligned(devId, ep);
}
}
}
desc += len;
}
} else {
if (epCount < 0) {
usb_release(pad);
SignalSema(ds34pad[pad].sema);
return 1;
}
endpoint = (UsbEndpointDescriptor *)UsbGetDeviceStaticDescriptor(devId, NULL, USB_DT_ENDPOINT);
do {
if (endpoint->bmAttributes == USB_ENDPOINT_XFER_INT) {
if ((endpoint->bEndpointAddress & USB_ENDPOINT_DIR_MASK) == USB_DIR_IN && ds34pad[pad].interruptEndp < 0) {
ds34pad[pad].interruptEndp = UsbOpenEndpointAligned(devId, endpoint);
port_ep_size[pad] = ((u16)endpoint->wMaxPacketSizeHB << 8) | endpoint->wMaxPacketSizeLB;
if (port_ep_size[pad] == 0 || port_ep_size[pad] > MAX_BUFFER_SIZE) {
port_ep_size[pad] = MAX_BUFFER_SIZE;
}
}
if ((endpoint->bEndpointAddress & USB_ENDPOINT_DIR_MASK) == USB_DIR_OUT && ds34pad[pad].outEndp < 0) {
ds34pad[pad].outEndp = UsbOpenEndpointAligned(devId, endpoint);
}
}
endpoint = (UsbEndpointDescriptor *)((char *)endpoint + endpoint->bLength);
} while (epCount--);
}
// ShanWan is input-only on some revisions, so only require interruptEndp for it
if (ds34pad[pad].interruptEndp < 0 || (ds34pad[pad].outEndp < 0 && !port_is_shanwan[pad])) {
usb_release(pad);
SignalSema(ds34pad[pad].sema);
return 1;
}
port_data_pending[pad] = 0;
port_data_result[pad] = -1;
ds34pad[pad].status |= DS34USB_STATE_CONNECTED;
UsbSetDeviceConfiguration(ds34pad[pad].controlEndp, config->bConfigurationValue, usb_config_set, (void *)pad);
SignalSema(ds34pad[pad].sema);
return 0;
}
int usb_disconnect(int devId)
{
u8 pad;
DPRINTF("DS34USB: disconnect: devId=%i\n", devId);
for (pad = 0; pad < MAX_PADS; pad++) {
if (ds34pad[pad].devId == devId)
break;
}
if (pad < MAX_PADS) {
WaitSema(ds34pad[pad].sema);
usb_release(pad);
SignalSema(ds34pad[pad].sema);
}
return 0;
}
static void usb_release(int pad)
{
if (ds34pad[pad].interruptEndp >= 0)
UsbCloseEndpoint(ds34pad[pad].interruptEndp);
if (ds34pad[pad].outEndp >= 0)
UsbCloseEndpoint(ds34pad[pad].outEndp);
ds34pad[pad].controlEndp = -1;
ds34pad[pad].interruptEndp = -1;
ds34pad[pad].outEndp = -1;
ds34pad[pad].devId = -1;
ds34pad[pad].status = DS34USB_STATE_DISCONNECTED;
port_data_pending[pad] = 0;
port_data_result[pad] = -1;
port_is_shanwan[pad] = 0;
port_ep_size[pad] = 0;
port_subtype[pad] = SUBTYPE_SONY;
xone_seq[pad] = 0;
xone_inited[pad] = 0;
xone_active[pad] = 0;
port_cmd_pending[pad] = 0;
last_lrum[pad] = 0;
last_rrum[pad] = 0;
rum_skip_cnt[pad] = 0;
while (PollSema(port_data_sema[pad]) == 0);
}
static void usb_data_cb(int resultCode, int bytes, void *arg)
{
int pad = (int)arg;
if (pad < 0 || pad >= MAX_PADS)
return;
if (resultCode != USB_RC_OK && resultCode != USB_RC_DATAOVER && resultCode != USB_RC_DATAUNDER) {
port_data_result[pad] = resultCode;
port_data_pending[pad] = 0;
if (ds34pad[pad].devId != -1) {
SignalSema(port_data_sema[pad]);
}
return;
}
if (port_subtype[pad] == SUBTYPE_XBOXONE) {
u8 pkt_type = port_data_buf[pad][0];
if (pkt_type == 0x20) {
// Valid controller input report: mark ready and wake ds34usb_get_data()
port_data_result[pad] = USB_RC_OK;
port_data_pending[pad] = 0;
if (ds34pad[pad].devId != -1) {
SignalSema(port_data_sema[pad]);
}
} else {
// Non-input GIP packet (0x02 arrival, 0x03 heartbeat, 0x07 guide):
// Process arrival/guide inline, then immediately re-arm so 0x20 input isn't missed
readReport(port_data_buf[pad], pad);
if ((ds34pad[pad].status & DS34USB_STATE_RUNNING) && ds34pad[pad].interruptEndp >= 0 && ds34pad[pad].devId != -1) {
int ret = UsbInterruptTransfer(ds34pad[pad].interruptEndp, port_data_buf[pad], port_ep_size[pad], usb_data_cb, (void *)pad);
if (ret != USB_RC_OK) {
port_data_result[pad] = ret;
port_data_pending[pad] = 0;
SignalSema(port_data_sema[pad]);
}
} else {
port_data_pending[pad] = 0;
}
}
return;
}
// Standard path for DS3 / DS4 / ShanWan / Xbox 360
port_data_result[pad] = resultCode;
port_data_pending[pad] = 0;
if (ds34pad[pad].devId != -1) {
SignalSema(port_data_sema[pad]);
}
}
static void usb_cmd_cb(int resultCode, int bytes, void *arg)
{
int pad = (int)arg;
if (pad >= 0 && pad < MAX_PADS) {
port_cmd_pending[pad] = 0;
SignalSema(ds34pad[pad].cmd_sema);
}
}
static void usb_config_set(int result, int count, void *arg)
{
int pad = (int)arg;
u8 led[4];
WaitSema(ds34pad[pad].sema);
ds34pad[pad].status |= DS34USB_STATE_CONFIGURED;
// ShanWan answers neither DS3 enable report nor LED/rumble; skipping avoids stalling USB storage on same bus
if (port_is_shanwan[pad]) {
ds34pad[pad].status |= DS34USB_STATE_RUNNING;
SignalSema(ds34pad[pad].sema);
return;
}
if (port_subtype[pad] == SUBTYPE_XBOX360) {
xbox_init_buf[0x00] = 0x01;
xbox_init_buf[0x01] = 0x03;
xbox_init_buf[0x02] = 0x06 + pad;
UsbInterruptTransfer(ds34pad[pad].outEndp, xbox_init_buf, 3, NULL, NULL);
DelayThread(10000);
ds34pad[pad].status |= DS34USB_STATE_RUNNING;
SignalSema(ds34pad[pad].sema);
return;
}
if (port_subtype[pad] == SUBTYPE_XBOXONE) {
DelayThread(50000);
send_xone_init(pad, 1);
DelayThread(20000);
ds34pad[pad].status |= DS34USB_STATE_RUNNING;
SignalSema(ds34pad[pad].sema);
return;
}
if (ds34pad[pad].type == DS3) {
DS3USB_init(pad);
DelayThread(10000);
led[0] = led_patterns[pad][1];
led[3] = 0;
} else if (ds34pad[pad].type == DS4) {
led[0] = rgbled_patterns[pad][1][0];
led[1] = rgbled_patterns[pad][1][1];
led[2] = rgbled_patterns[pad][1][2];
led[3] = 0;
}
LEDRumble(led, 0, 0, pad);
ds34pad[pad].status |= DS34USB_STATE_RUNNING;
SignalSema(ds34pad[pad].sema);
}
static u8 ds3_enable_report[] __attribute((aligned(16))) = {0x42, 0x0c, 0x00, 0x00};
static void DS3USB_init(int pad)
{
if (port_is_shanwan[pad])
return;
UsbControlTransfer(ds34pad[pad].controlEndp, REQ_USB_OUT, USB_REQ_SET_REPORT, (HID_USB_GET_REPORT_FEATURE << 8) | 0xF4, 0, 4, ds3_enable_report, NULL, NULL);
}
#define MAX_DELAY 10
static void readReport(u8 *data, int pad_idx)
{
ds34usb_device *pad = &ds34pad[pad_idx];
if (!data)
return;
if (pad->type == GUITAR_GH || pad->type == GUITAR_RB) {
struct ds3guitarreport *report = (struct ds3guitarreport *)data;
translate_pad_guitar(report, &pad->ds2, pad->type == GUITAR_GH);
padMacroPerform(&pad->ds2, report->PSButton);
return;
}
if (port_subtype[pad_idx] == SUBTYPE_XBOX360) {
if (data[0x00] != 0x00 || data[0x01] != 0x14)
return;
u8 b1 = data[0x02];
u8 b2 = data[0x03];
u8 ps_btn = (b2 & 0x04) ? 1 : 0;
pad->data[0x00] = 0xFF;
pad->data[0x01] = 0xFF;
mips_memset(&pad->data[0x06], 0x00, 12);
if (b1 & 0x01) { pad->data[0x00] &= ~0x10; pad->data[0x08] = 0xFF; }
if (b1 & 0x02) { pad->data[0x00] &= ~0x40; pad->data[0x09] = 0xFF; }
if (b1 & 0x04) { pad->data[0x00] &= ~0x80; pad->data[0x07] = 0xFF; }
if (b1 & 0x08) { pad->data[0x00] &= ~0x20; pad->data[0x06] = 0xFF; }
if (b1 & 0x10) pad->data[0x00] &= ~0x08;
if (b1 & 0x20) pad->data[0x00] &= ~0x01;
if (b1 & 0x40) pad->data[0x00] &= ~0x02;
if (b1 & 0x80) pad->data[0x00] &= ~0x04;
if (data[0x04] > 0x20) pad->data[0x01] &= ~0x01;
if (data[0x05] > 0x20) pad->data[0x01] &= ~0x02;
pad->data[0x10] = data[0x04];
pad->data[0x11] = data[0x05];
if (b2 & 0x01) { pad->data[0x01] &= ~0x04; pad->data[0x0E] = 0xFF; }
if (b2 & 0x02) { pad->data[0x01] &= ~0x08; pad->data[0x0F] = 0xFF; }
if (b2 & 0x80) { pad->data[0x01] &= ~0x10; pad->data[0x0A] = 0xFF; }
if (b2 & 0x20) { pad->data[0x01] &= ~0x20; pad->data[0x0B] = 0xFF; }
if (b2 & 0x10) { pad->data[0x01] &= ~0x40; pad->data[0x0C] = 0xFF; }
if (b2 & 0x40) { pad->data[0x01] &= ~0x80; pad->data[0x0D] = 0xFF; }
pad->data[0x04] = xbox_axis_to_u8(data[0x06], data[0x07], 0);
pad->data[0x05] = xbox_axis_to_u8(data[0x08], data[0x09], 1);
pad->data[0x02] = xbox_axis_to_u8(data[0x0A], data[0x0B], 0);
pad->data[0x03] = xbox_axis_to_u8(data[0x0C], data[0x0D], 1);
padMacroPerform(&pad->ds2, ps_btn);
return;
}
    if (port_subtype[pad_idx] == SUBTYPE_XBOXONE) {
        // Initialize on 0x02 arrival, OR retry on 0x03 heartbeat ONLY if controller hasn't started sending 0x20 yet
        if (data[0x00] == 0x02 || (data[0x00] == 0x03 && !xone_active[pad_idx])) {
            send_xone_init(pad_idx, 0);
            return;
        }

        if (data[0x00] == 0x07) {
            if ((data[0x01] & 0x30) == 0x30) {
                xone_ack_buf[0x02] = data[0x02];
                UsbInterruptTransfer(pad->outEndp, xone_ack_buf, 13, NULL, NULL);
            }
            padMacroPerform(&pad->ds2, (data[0x04] & 0x01) ? 1 : 0);
            return;
        }

        if (data[0x00] != 0x20)
            return;

        // Mark active once first 0x20 input report arrives so future 0x03 heartbeats never re-init
        xone_active[pad_idx] = 1;

        u8 b1 = data[0x04];
        u8 b2 = data[0x05];

        // 10-bit unsigned triggers (0..1023) at 0x06 (LT) and 0x08 (RT)
        u16 lt_raw = (u16)data[0x06] | ((u16)data[0x07] << 8);
        u16 rt_raw = (u16)data[0x08] | ((u16)data[0x09] << 8);
        if (lt_raw > 1023) lt_raw = 1023;
        if (rt_raw > 1023) rt_raw = 1023;

        // Two-stage linear scale:
        // 45..970 (0-95% pull) -> 1..115 (even, 1:1 modulation for GT4)
        // 970..1023 (last 5% squeeze) -> 115..255 (full 255 for MGS, GTA, Ace Combat, etc.)
        u8 lt = 0;
        if (lt_raw > 45) {
            if (lt_raw <= 970)
                lt = (u8)(1 + ((u32)(lt_raw - 45) * 114) / (970 - 45));
            else
                lt = (u8)(115 + ((u32)(lt_raw - 970) * 140) / (1023 - 970));
        }

        u8 rt = 0;
        if (rt_raw > 45) {
            if (rt_raw <= 970)
                rt = (u8)(1 + ((u32)(rt_raw - 45) * 114) / (970 - 45));
            else
                rt = (u8)(115 + ((u32)(rt_raw - 970) * 140) / (1023 - 970));
        }

        pad->data[0x00] = 0xFF;
        pad->data[0x01] = 0xFF;
        mips_memset(&pad->data[0x06], 0x00, 12);

        if (b2 & 0x01) { pad->data[0x00] &= ~0x10; pad->data[0x08] = 0xFF; }
        if (b2 & 0x02) { pad->data[0x00] &= ~0x40; pad->data[0x09] = 0xFF; }
        if (b2 & 0x04) { pad->data[0x00] &= ~0x80; pad->data[0x07] = 0xFF; }
        if (b2 & 0x08) { pad->data[0x00] &= ~0x20; pad->data[0x06] = 0xFF; }
        if (b1 & 0x04) pad->data[0x00] &= ~0x08;
        if ((b1 & 0x08) || (data[0x12] & 0x01)) pad->data[0x00] &= ~0x01;
        if (b2 & 0x40) pad->data[0x00] &= ~0x02;
        if (b2 & 0x80) pad->data[0x00] &= ~0x04;

        if (lt > 0x01) pad->data[0x01] &= ~0x01;
        if (rt > 0x01) pad->data[0x01] &= ~0x02;
        pad->data[0x10] = lt;
        pad->data[0x11] = rt;

        if (b2 & 0x10) { pad->data[0x01] &= ~0x04; pad->data[0x0E] = 0xFF; }
        if (b2 & 0x20) { pad->data[0x01] &= ~0x08; pad->data[0x0F] = 0xFF; }
        if (b1 & 0x80) { pad->data[0x01] &= ~0x10; pad->data[0x0A] = 0xFF; }
        if (b1 & 0x20) { pad->data[0x01] &= ~0x20; pad->data[0x0B] = 0xFF; }
        if (b1 & 0x10) { pad->data[0x01] &= ~0x40; pad->data[0x0C] = 0xFF; }
        if (b1 & 0x40) { pad->data[0x01] &= ~0x80; pad->data[0x0D] = 0xFF; }

        pad->data[0x04] = xbox_axis_to_u8(data[0x0A], data[0x0B], 0);
        pad->data[0x05] = xbox_axis_to_u8(data[0x0C], data[0x0D], 1);
        pad->data[0x02] = xbox_axis_to_u8(data[0x0E], data[0x0F], 0);
        pad->data[0x03] = xbox_axis_to_u8(data[0x10], data[0x11], 1);

        padMacroPerform(&pad->ds2, 0);
        return;
    }

if (port_is_shanwan[pad_idx]) {
u8 raw_buttons1 = data[0];
u8 raw_buttons2 = data[1];
u8 hat_switch   = data[2] & 0x0F;
pad->data[0] = 0xFF;
pad->data[1] = 0xFF;
if (raw_buttons1 & 0x01) { pad->data[1] &= ~0x10; pad->data[10] = 0xFF; } else { pad->data[10] = 0x00; }
if (raw_buttons1 & 0x02) { pad->data[1] &= ~0x20; pad->data[11] = 0xFF; } else { pad->data[11] = 0x00; }
if (raw_buttons1 & 0x04) { pad->data[1] &= ~0x40; pad->data[12] = 0xFF; } else { pad->data[12] = 0x00; }
if (raw_buttons1 & 0x08) { pad->data[1] &= ~0x80; pad->data[13] = 0xFF; } else { pad->data[13] = 0x00; }
if (raw_buttons1 & 0x10) { pad->data[1] &= ~0x04; pad->data[14] = 0xFF; } else { pad->data[14] = 0x00; }
if (raw_buttons1 & 0x20) { pad->data[1] &= ~0x08; pad->data[15] = 0xFF; } else { pad->data[15] = 0x00; }
if (raw_buttons1 & 0x40) { pad->data[1] &= ~0x01; pad->data[16] = 0xFF; } else { pad->data[16] = 0x00; }
if (raw_buttons1 & 0x80) { pad->data[1] &= ~0x02; pad->data[17] = 0xFF; } else { pad->data[17] = 0x00; }
if (raw_buttons2 & 0x01) pad->data[0] &= ~0x01; // Select
if (raw_buttons2 & 0x02) pad->data[0] &= ~0x08; // Start
if (raw_buttons2 & 0x04) pad->data[0] &= ~0x02; // L3 Click
if (raw_buttons2 & 0x08) pad->data[0] &= ~0x04; // R3 Click
pad->data[6] = 0x00; pad->data[7] = 0x00; pad->data[8] = 0x00; pad->data[9] = 0x00;
switch (hat_switch) {
case 0: pad->data[0] &= ~0x10; pad->data[8] = 0xFF; break;
case 1: pad->data[0] &= ~(0x10 | 0x20); pad->data[8] = 0xFF; pad->data[6] = 0xFF; break;
case 2: pad->data[0] &= ~0x20; pad->data[6] = 0xFF; break;
case 3: pad->data[0] &= ~(0x40 | 0x20); pad->data[9] = 0xFF; pad->data[6] = 0xFF; break;
case 4: pad->data[0] &= ~0x40; pad->data[9] = 0xFF; break;
case 5: pad->data[0] &= ~(0x40 | 0x80); pad->data[9] = 0xFF; pad->data[7] = 0xFF; break;
case 6: pad->data[0] &= ~0x80; pad->data[7] = 0xFF; break;
case 7: pad->data[0] &= ~(0x10 | 0x80); pad->data[8] = 0xFF; pad->data[7] = 0xFF; break;
default: break;
}
pad->data[4] = shape_shanwan_axis(data[3], 0x80, 0x2E); // Left Stick X  (50% left = 0x2E)
pad->data[5] = shape_shanwan_axis(data[4], 0x7F, 0xCB); // Left Stick Y  (50% down = 0xCB)
pad->data[2] = shape_shanwan_axis(data[5], 0x80, 0x6C); // Right Stick X (50% left = 0x6C)
pad->data[3] = shape_shanwan_axis(data[6], 0x7F, 0x38); // Right Stick Y (50% up   = 0x38)
pad->oldled[0] = led_patterns[pad_idx][1];
padMacroPerform(&pad->ds2, 0);
return;
}
if (data[0]) {
if (pad->type == DS3) {
struct ds3report *report = (struct ds3report *)&data[2];
if (report->RightStickX == 0 && report->RightStickY == 0)
return;
pad->data[0] = ~report->ButtonStateL;
pad->data[1] = ~report->ButtonStateH;
translate_pad_ds3(report, &pad->ds2, 0);
padMacroPerform(&pad->ds2, report->PSButton);
if (report->PSButton) {
if (report->Select && (pad->btn_delay == MAX_DELAY)) {
if (pad->analog_btn < 2)
pad->analog_btn = !pad->analog_btn;
pad->oldled[0] = led_patterns[pad_idx][(pad->analog_btn & 1)];
pad->btn_delay = 1;
} else {
if (report->Power <= 0x05)
pad->oldled[0] = power_level[report->Power];
if (pad->btn_delay < MAX_DELAY)
pad->btn_delay++;
}
} else {
pad->oldled[0] = led_patterns[pad_idx][(pad->analog_btn & 1)];
if (pad->btn_delay > 0)
pad->btn_delay--;
}
if (report->Power == 0xEE)
pad->oldled[3] = 1;
else
pad->oldled[3] = 0;
} else if (pad->type == DS4) {
struct ds4report *report = (struct ds4report *)data;
translate_pad_ds4(report, &pad->ds2, 1);
padMacroPerform(&pad->ds2, report->PSButton);
if (report->PSButton) {
if (report->Share && (pad->btn_delay == MAX_DELAY)) {
if (pad->analog_btn < 2)
pad->analog_btn = !pad->analog_btn;
pad->oldled[0] = rgbled_patterns[pad_idx][(pad->analog_btn & 1)][0];
pad->oldled[1] = rgbled_patterns[pad_idx][(pad->analog_btn & 1)][1];
pad->oldled[2] = rgbled_patterns[pad_idx][(pad->analog_btn & 1)][2];
pad->btn_delay = 1;
} else {
pad->oldled[0] = report->Battery;
pad->oldled[1] = 0;
pad->oldled[2] = 0;
if (pad->btn_delay < MAX_DELAY)
pad->btn_delay++;
}
} else {
pad->oldled[0] = rgbled_patterns[pad_idx][(pad->analog_btn & 1)][0];
pad->oldled[1] = rgbled_patterns[pad_idx][(pad->analog_btn & 1)][1];
pad->oldled[2] = rgbled_patterns[pad_idx][(pad->analog_btn & 1)][2];
if (pad->btn_delay > 0)
pad->btn_delay--;
}
if (report->Power != 0xB && report->Usb_plugged)
pad->oldled[3] = 1;
else
pad->oldled[3] = 0;
}
if (pad->btn_delay > 0) {
pad->update_rum = 1;
}
}
}
static int LEDRumble(u8 *led, u8 lrum, u8 rrum, int pad)
{
if (port_is_shanwan[pad]) {
return 0;
}
// Non-blocking, rate-limited & deduplicated rumble for Xbox 360 & Xbox One
if (port_subtype[pad] == SUBTYPE_XBOX360 || port_subtype[pad] == SUBTYPE_XBOXONE) {
if (ds34pad[pad].outEndp < 0 || ds34pad[pad].devId == -1)
return 0;
if (port_cmd_pending[pad])
return 0;
if (lrum == last_lrum[pad] && rrum == last_rrum[pad])
return 0;
// Rate-limit non-zero updates to every 3rd call (~50 ms), while letting 0,0 stop commands pass immediately
if ((lrum != 0 || rrum != 0) && (++rum_skip_cnt[pad] < 3))
return 0;
rum_skip_cnt[pad] = 0;
int ret = -1;
if (port_subtype[pad] == SUBTYPE_XBOX360) {
mips_memset(xbox_rum_buf[pad], 0, 16);
xbox_rum_buf[pad][0x00] = 0x00;
xbox_rum_buf[pad][0x01] = 0x08;
xbox_rum_buf[pad][0x02] = 0x00;
xbox_rum_buf[pad][0x03] = lrum;
xbox_rum_buf[pad][0x04] = rrum;
port_cmd_pending[pad] = 1;
ret = UsbInterruptTransfer(ds34pad[pad].outEndp, xbox_rum_buf[pad], 8, usb_cmd_cb, (void *)pad);
} else {
mips_memset(xbox_rum_buf[pad], 0, 16);
xbox_rum_buf[pad][0x00] = 0x09;
xbox_rum_buf[pad][0x01] = 0x00;
xbox_rum_buf[pad][0x02] = xone_seq[pad]++;
xbox_rum_buf[pad][0x03] = 0x09;
xbox_rum_buf[pad][0x04] = 0x00;
xbox_rum_buf[pad][0x05] = 0x0F;
xbox_rum_buf[pad][0x06] = (lrum * 35) / 255;  // Left trigger impulse
xbox_rum_buf[pad][0x07] = (rrum * 35) / 255;  // Right trigger impulse
xbox_rum_buf[pad][0x08] = (lrum * 100) / 255; // Left grip motor
xbox_rum_buf[pad][0x09] = (rrum * 100) / 255; // Right grip motor
xbox_rum_buf[pad][0x0A] = 0xFF;
xbox_rum_buf[pad][0x0B] = 0x00;
xbox_rum_buf[pad][0x0C] = 0x00;
port_cmd_pending[pad] = 1;
ret = UsbInterruptTransfer(ds34pad[pad].outEndp, xbox_rum_buf[pad], 13, usb_cmd_cb, (void *)pad);
}
if (ret == USB_RC_OK) {
last_lrum[pad] = lrum;
last_rrum[pad] = rrum;
} else {
port_cmd_pending[pad] = 0;
}
return 0;
}
int ret = 0;
PollSema(ds34pad[pad].cmd_sema);
mips_memset(usb_buf, 0, sizeof(usb_buf));
if (ds34pad[pad].type == DS3) {
mips_memcpy(usb_buf, output_01_report, sizeof(output_01_report));
usb_buf[1] = 0xFE;
usb_buf[2] = rrum;
usb_buf[3] = 0xFE;
usb_buf[4] = lrum;
usb_buf[9] = led[0] & 0x7F;
if (led[3]) {
usb_buf[10] = 0x32;
usb_buf[15] = 0x32;
usb_buf[20] = 0x32;
usb_buf[25] = 0x32;
}
ret = UsbControlTransfer(ds34pad[pad].controlEndp, REQ_USB_OUT, USB_REQ_SET_REPORT, (HID_USB_SET_REPORT_OUTPUT << 8) | 0x01, 0, sizeof(output_01_report), usb_buf, usb_cmd_cb, (void *)pad);
} else if (ds34pad[pad].type == DS4) {
usb_buf[0] = 0x05;
usb_buf[1] = 0xFF;
usb_buf[4] = rrum * 255;
usb_buf[5] = lrum;
usb_buf[6] = led[0];
usb_buf[7] = led[1];
usb_buf[8] = led[2];
if (led[3]) {
usb_buf[9] = 0x80;
usb_buf[10] = 0x80;
}
ret = UsbInterruptTransfer(ds34pad[pad].outEndp, usb_buf, 32, usb_cmd_cb, (void *)pad);
}
ds34pad[pad].oldled[0] = led[0];
ds34pad[pad].oldled[1] = led[1];
ds34pad[pad].oldled[2] = led[2];
ds34pad[pad].oldled[3] = led[3];
return ret;
}
static unsigned int timeout(void *arg)
{
int sema = (int)arg;
iSignalSema(sema);
return 0;
}
static int TransferWait(int sema)
{
iop_sys_clock_t cmd_timeout;
cmd_timeout.lo = 200000; // ~27 ms (less than one 20 ms PAL frame so VBlank never stalls)
cmd_timeout.hi = 0;
if (SetAlarm(&cmd_timeout, timeout, (void *)sema) == 0) {
WaitSema(sema);
return CancelAlarm(timeout, (void *)sema);
}
return -1;
}
void ds34usb_set_rumble(u8 lrum, u8 rrum, int port)
{
WaitSema(ds34pad[port].sema);
ds34pad[port].update_rum = 1;
ds34pad[port].lrum = lrum;
ds34pad[port].rrum = rrum;
SignalSema(ds34pad[port].sema);
}
int ds34usb_get_data(u8 *dst, int size, int port)
{
int ret = 0;
WaitSema(ds34pad[port].sema);
if ((ds34pad[port].status & DS34USB_STATE_RUNNING) && ds34pad[port].interruptEndp >= 0) {
if (!port_data_pending[port]) {
if (port_data_result[port] == USB_RC_OK) {
readReport(port_data_buf[port], port);
port_data_result[port] = -1;
}
// Drain any stale semaphore signals (e.g., from a prior timeout alarm) before queueing a new URB
while (PollSema(port_data_sema[port]) == 0)
;
port_data_pending[port] = 1;
ret = UsbInterruptTransfer(ds34pad[port].interruptEndp, port_data_buf[port], port_ep_size[port], usb_data_cb, (void *)port);
if (ret != USB_RC_OK) {
port_data_pending[port] = 0;
DPRINTF("DS34USB: ds34usb_get_data usb transfer error %d\n", ret);
}
}
// Non-blocking during GT4 boot/intro (digital mode) -> preserves Mode 6 / replug fix!
// Blocking wait once in-game (analog mode) -> syncs latest report safely
if (port_data_pending[port] && ds34pad[port].analog_btn) {
TransferWait(port_data_sema[port]);
if (!port_data_pending[port] && port_data_result[port] == USB_RC_OK) {
readReport(port_data_buf[port], port);
port_data_result[port] = -1;
}
}
}
mips_memcpy(dst, ds34pad[port].data, size);
ret = ds34pad[port].analog_btn & 1;
if (port_is_shanwan[port]) {
ds34pad[port].update_rum = 0;
} else if (ds34pad[port].update_rum && (ds34pad[port].status & DS34USB_STATE_RUNNING)) {
int rum_ret = LEDRumble(ds34pad[port].oldled, ds34pad[port].lrum, ds34pad[port].rrum, port);
if (port_subtype[port] == SUBTYPE_SONY) {
if (rum_ret == USB_RC_OK)
TransferWait(ds34pad[port].cmd_sema);
else
DPRINTF("DS34USB: LEDRumble usb transfer error %d\n", rum_ret);
}
ds34pad[port].update_rum = 0;
}
SignalSema(ds34pad[port].sema);
return ret;
}
void ds34usb_set_mode(int mode, int lock, int port)
{
if (lock == 3)
ds34pad[port].analog_btn = 3;
else
ds34pad[port].analog_btn = mode;
}
void ds34usb_reset()
{
int pad;
for (pad = 0; pad < MAX_PADS; pad++) {
WaitSema(ds34pad[pad].sema);
usb_release(pad);
SignalSema(ds34pad[pad].sema);
}
}
int ds34usb_get_status(int port)
{
int ret;
WaitSema(ds34pad[port].sema);
ret = ds34pad[port].status;
SignalSema(ds34pad[port].sema);
return ret;
}
int ds34usb_get_model(int port)
{
int ret;
WaitSema(ds34pad[port].sema);
if (ds34pad[port].type == GUITAR_GH || ds34pad[port].type == GUITAR_RB) {
ret = MODEL_GUITAR;
} else {
ret = MODEL_PS2;
}
SignalSema(ds34pad[port].sema);
return ret;
}
int ds34usb_init(u8 pads, u8 options)
{
int pad;
for (pad = 0; pad < MAX_PADS; pad++) {
ds34pad[pad].status = 0;
ds34pad[pad].devId = -1;
ds34pad[pad].oldled[0] = 0;
ds34pad[pad].oldled[1] = 0;
ds34pad[pad].oldled[2] = 0;
ds34pad[pad].oldled[3] = 0;
ds34pad[pad].lrum = 0;
ds34pad[pad].rrum = 0;
ds34pad[pad].update_rum = 1;
ds34pad[pad].sema = -1;
ds34pad[pad].cmd_sema = -1;
ds34pad[pad].controlEndp = -1;
ds34pad[pad].interruptEndp = -1;
ds34pad[pad].outEndp = -1;
ds34pad[pad].enabled = (pads >> pad) & 1;
ds34pad[pad].type = 0;
port_data_pending[pad] = 0;
port_data_result[pad] = -1;
port_is_shanwan[pad] = 0;
port_subtype[pad] = SUBTYPE_SONY;
xone_seq[pad] = 0;
xone_inited[pad] = 0;
xone_active[pad] = 0;
port_cmd_pending[pad] = 0;
last_lrum[pad] = 0;
last_rrum[pad] = 0;
rum_skip_cnt[pad] = 0;
port_ep_size[pad] = 0;
ds34pad[pad].data[0] = 0xFF;
ds34pad[pad].data[1] = 0xFF;
ds34pad[pad].analog_btn = 0;
mips_memset(&ds34pad[pad].data[2], 0x7F, 4);
mips_memset(&ds34pad[pad].data[6], 0x00, 12);
ds34pad[pad].sema = CreateMutex(IOP_MUTEX_UNLOCKED);
ds34pad[pad].cmd_sema = CreateMutex(IOP_MUTEX_UNLOCKED);
port_data_sema[pad] = CreateMutex(IOP_MUTEX_LOCKED);
if (ds34pad[pad].sema < 0 || ds34pad[pad].cmd_sema < 0 || port_data_sema[pad] < 0) {
DPRINTF("DS34USB: Failed to allocate I/O semaphore.\n");
return 0;
}
}
if (UsbRegisterDriver(&usb_driver) != USB_RC_OK) {
DPRINTF("DS34USB: Error registering USB devices\n");
return 0;
}
return 1;
}