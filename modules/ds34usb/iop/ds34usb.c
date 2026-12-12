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

IRX_ID("ds34usb", 1, 1);

//#define DPRINTF(x...) printf(x)
#define DPRINTF(x...)

#define REQ_USB_OUT (USB_DIR_OUT | USB_TYPE_CLASS | USB_RECIP_INTERFACE)
#define REQ_USB_IN  (USB_DIR_IN | USB_TYPE_CLASS | USB_RECIP_INTERFACE)

#define MAX_PADS 2

#define SHANWAN_VID     0x2563
#define SHANWAN_PS3_PID 0x0575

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
static u8 xone_in_buf[MAX_BUFFER_SIZE + 32] __attribute((aligned(16))) = {0};


static u8 port_subtype[MAX_PADS] = {0};
static u8 xone_seq[MAX_PADS] = {0};
static volatile int port_data_pending[MAX_PADS] = {0};
static u16 port_ep_size[MAX_PADS] = {0};

ds34usb_device ds34pad[MAX_PADS];

static void send_xone_init(int pad, int allow_delay)
{
    xone_pkt_on[0x02] = xone_seq[pad]++;
    UsbInterruptTransfer(ds34pad[pad].outEndp, xone_pkt_on, 5, NULL, NULL);
    if (allow_delay) DelayThread(20000);

    // PDP (0x0E6F) LED On
    xone_pkt_led[0x02] = xone_seq[pad]++;
    UsbInterruptTransfer(ds34pad[pad].outEndp, xone_pkt_led, 7, NULL, NULL);
    if (allow_delay) DelayThread(20000);

    // PDP (0x0E6F) Authenticate / Enable 0x20 input reports
    xone_pkt_auth[0x02] = xone_seq[pad]++;
    UsbInterruptTransfer(ds34pad[pad].outEndp, xone_pkt_auth, 6, NULL, NULL);
}

static void reset_pad_data(int pad)
{
    ds34pad[pad].data[0] = 0x00;
    ds34pad[pad].data[1] = 0x00;
    ds34pad[pad].data[2] = 0xFF; // All buttons released (Active Low)
    ds34pad[pad].data[3] = 0xFF; // All buttons released (Active Low)
    ds34pad[pad].data[4] = 0x80; // LX center
    ds34pad[pad].data[5] = 0x80; // LY center
    ds34pad[pad].data[6] = 0x80; // RX center
    ds34pad[pad].data[7] = 0x80; // RY center
    mips_memset(&ds34pad[pad].data[8], 0x00, 10);
}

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
        {{0x00, 0x10, 0x00}, {0x00, 0x7F, 0x00}}, // light green/green/
        {{0x10, 0x10, 0x00}, {0x7F, 0x7F, 0x00}}, // light yellow/yellow
        {{0x00, 0x10, 0x10}, {0x00, 0x7F, 0x7F}}, // light cyan/cyan
};

static u8 link_key[] = // for ds4 authorisation
    {
        0x56, 0xE8, 0x81, 0x38, 0x08, 0x06, 0x51, 0x41,
        0xC0, 0x7F, 0x12, 0xAA, 0xD9, 0x66, 0x3C, 0xCE};

static u8 usb_buf[MAX_BUFFER_SIZE + 32] __attribute((aligned(16))) = {0};

int usb_probe(int devId);
int usb_connect(int devId);
int usb_disconnect(int devId);

static void usb_release(int pad);
static void usb_config_set(int result, int count, void *arg);

UsbDriver usb_driver = {NULL, NULL, "ds34usb", usb_probe, usb_connect, usb_disconnect};

static void DS3USB_init(int pad);
static void readReport(u8 *data, int pad);
static int LEDRumble(u8 *led, u8 lrum, u8 rrum, int pad);
static int Rumble(u8 lrum, u8 rrum, int pad);

int usb_probe(int devId)
{
    UsbDeviceDescriptor *device = NULL;

    DPRINTF("DS34USB: probe: devId=%i\n", devId);

    device = (UsbDeviceDescriptor *)UsbGetDeviceStaticDescriptor(devId, NULL, USB_DT_DEVICE);
    if (device == NULL) {
        DPRINTF("DS34USB: Error - Couldn't get device descriptor\n");
        return 0;
    }

    // Προσθήκη αναγνώρισης του ShanWan VID/PID (0x2563 / 0x0575)
    if ((device->idVendor == DS34_VID && (device->idProduct == DS3_PID || device->idProduct == DS4_PID || device->idProduct == DS4_PID_SLIM)) ||
        (device->idVendor == 0x2563 && device->idProduct == 0x0575))
        return 1;
		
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

    PollSema(ds34pad[pad].sema);

    ds34pad[pad].devId = devId;

    ds34pad[pad].status = DS34USB_STATE_AUTHORIZED;

    ds34pad[pad].controlEndp = UsbOpenEndpoint(devId, NULL);

    device = (UsbDeviceDescriptor *)UsbGetDeviceStaticDescriptor(devId, NULL, USB_DT_DEVICE);
    config = (UsbConfigDescriptor *)UsbGetDeviceStaticDescriptor(devId, device, USB_DT_CONFIG);
    interface = (UsbInterfaceDescriptor *)((char *)config + config->bLength);

        port_subtype[pad] = SUBTYPE_SONY;
    xone_seq[pad] = 0;

    if (device->idVendor == SHANWAN_VID && device->idProduct == SHANWAN_PS3_PID) {
        ds34pad[pad].type = DS3;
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
                    if ((ep->bEndpointAddress & USB_ENDPOINT_DIR_MASK) == USB_DIR_OUT && ds34pad[pad].outEndp < 0)
                        ds34pad[pad].outEndp = UsbOpenEndpointAligned(devId, ep);
                }
            }
            desc += len;
        }
    } else {
        endpoint = (UsbEndpointDescriptor *)UsbGetDeviceStaticDescriptor(devId, NULL, USB_DT_ENDPOINT);

        do {
            if (endpoint->bmAttributes == USB_ENDPOINT_XFER_INT) {
                if ((endpoint->bEndpointAddress & USB_ENDPOINT_DIR_MASK) == USB_DIR_IN && ds34pad[pad].interruptEndp < 0) {
                    ds34pad[pad].interruptEndp = UsbOpenEndpointAligned(devId, endpoint);
                }
                if ((endpoint->bEndpointAddress & USB_ENDPOINT_DIR_MASK) == USB_DIR_OUT && ds34pad[pad].outEndp < 0) {
                    ds34pad[pad].outEndp = UsbOpenEndpointAligned(devId, endpoint);
                }
            }

            endpoint = (UsbEndpointDescriptor *)((char *)endpoint + endpoint->bLength);

        } while (epCount--);
    }


    if (ds34pad[pad].interruptEndp < 0 || ds34pad[pad].outEndp < 0) {
        usb_release(pad);
		SignalSema(ds34pad[pad].sema);
        return 1;
    }

    ds34pad[pad].status |= DS34USB_STATE_CONNECTED;

    port_data_pending[pad] = 0;
    reset_pad_data(pad);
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

    if (pad < MAX_PADS)
        usb_release(pad);

    return 0;
}

static void usb_release(int pad)
{
    PollSema(ds34pad[pad].sema);

    if (ds34pad[pad].interruptEndp >= 0)
        UsbCloseEndpoint(ds34pad[pad].interruptEndp);

    if (ds34pad[pad].outEndp >= 0)
        UsbCloseEndpoint(ds34pad[pad].outEndp);

    ds34pad[pad].controlEndp = -1;
    ds34pad[pad].interruptEndp = -1;
    ds34pad[pad].outEndp = -1;
    ds34pad[pad].devId = -1;
    ds34pad[pad].status = DS34USB_STATE_DISCONNECTED;
	port_subtype[pad] = SUBTYPE_SONY;
	xone_seq[pad] = 0;
	port_data_pending[pad] = 0;
    port_ep_size[pad] = 0;
    reset_pad_data(pad);

    SignalSema(ds34pad[pad].sema);
}

static int usb_resulCode;

static void usb_data_cb(int resultCode, int bytes, void *arg)
{
    int pad = (int)arg;
    usb_resulCode = resultCode;
    if (port_subtype[pad] == SUBTYPE_XBOXONE) {
        if (resultCode == USB_RC_OK) {
            readReport(xone_in_buf, pad);
            if ((ds34pad[pad].status & DS34USB_STATE_RUNNING) && ds34pad[pad].interruptEndp >= 0) {
                if (UsbInterruptTransfer(ds34pad[pad].interruptEndp, xone_in_buf, port_ep_size[pad], usb_data_cb, (void *)pad) == USB_RC_OK)
                    return;
            }
        }
        port_data_pending[pad] = 0;
        return;
    }
    port_data_pending[pad] = 0;
    SignalSema(ds34pad[pad].sema);
}

static void usb_cmd_cb(int resultCode, int bytes, void *arg)
{
    int pad = (int)arg;

    // DPRINTF("DS34USB: usb_cmd_cb: res %d, bytes %d, arg %p \n", resultCode, bytes, arg);

    SignalSema(ds34pad[pad].cmd_sema);
}

static void usb_config_set(int result, int count, void *arg)
{
    int pad = (int)arg;
    u8 led[4];

    PollSema(ds34pad[pad].sema);

    ds34pad[pad].status |= DS34USB_STATE_CONFIGURED;
	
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
        // Μπλοκάρουμε το Init αν η συσκευή είναι το ShanWan για να μην κολλήσει
        UsbDeviceDescriptor *device = (UsbDeviceDescriptor *)UsbGetDeviceStaticDescriptor(ds34pad[pad].devId, NULL, USB_DT_DEVICE);
        if (device && !(device->idVendor == 0x2563 && device->idProduct == 0x0575)) {
            DS3USB_init(pad);
            DelayThread(10000);
            led[0] = led_patterns[pad][1];
            led[3] = 0;
            LEDRumble(led, 0, 0, pad);
            DelayThread(20000);
        }
    } else if (ds34pad[pad].type == DS4) {
        led[0] = rgbled_patterns[pad][1][0];
        led[1] = rgbled_patterns[pad][1][1];
        led[2] = rgbled_patterns[pad][1][2];
        led[3] = 0;
        LEDRumble(led, 0, 0, pad);
        DelayThread(20000);
    }

    ds34pad[pad].status |= DS34USB_STATE_RUNNING;

    SignalSema(ds34pad[pad].sema);
}

static void DS3USB_init(int pad)
{
    usb_buf[0] = 0x42;
    usb_buf[1] = 0x0c;
    usb_buf[2] = 0x00;
    usb_buf[3] = 0x00;

    UsbControlTransfer(ds34pad[pad].controlEndp, REQ_USB_OUT, USB_REQ_SET_REPORT, (HID_USB_GET_REPORT_FEATURE << 8) | 0xF4, 0, 4, usb_buf, NULL, NULL);
}

static void readReport(u8 *data, int pad)
{
    if (data) {

            if (port_subtype[pad] == SUBTYPE_XBOX360) {
        if (data[0x00] != 0x00 || data[0x01] != 0x14)
            return;

        u8 b1 = data[0x02];
        u8 b2 = data[0x03];

        ds34pad[pad].data[0x00] = 0x00;
        ds34pad[pad].data[0x01] = 0x00;
        ds34pad[pad].data[0x02] = 0xFF;
        ds34pad[pad].data[0x03] = 0xFF;

        if (b1 & 0x01) ds34pad[pad].data[0x02] &= ~0x10;
        if (b1 & 0x02) ds34pad[pad].data[0x02] &= ~0x40;
        if (b1 & 0x04) ds34pad[pad].data[0x02] &= ~0x80;
        if (b1 & 0x08) ds34pad[pad].data[0x02] &= ~0x20;
        if (b1 & 0x10) ds34pad[pad].data[0x02] &= ~0x08;
        if (b1 & 0x20) ds34pad[pad].data[0x02] &= ~0x01;
        if (b1 & 0x40) ds34pad[pad].data[0x02] &= ~0x02;
        if (b1 & 0x80) ds34pad[pad].data[0x02] &= ~0x04;

        if (data[0x04] > 0x20) ds34pad[pad].data[0x03] &= ~0x01;
        if (data[0x05] > 0x20) ds34pad[pad].data[0x03] &= ~0x02;
        if (b2 & 0x01) ds34pad[pad].data[0x03] &= ~0x04;
        if (b2 & 0x02) ds34pad[pad].data[0x03] &= ~0x08;
        if (b2 & 0x80) ds34pad[pad].data[0x03] &= ~0x10;
        if (b2 & 0x20) ds34pad[pad].data[0x03] &= ~0x20;
        if (b2 & 0x10) ds34pad[pad].data[0x03] &= ~0x40;
        if (b2 & 0x40) ds34pad[pad].data[0x03] &= ~0x80;

        ds34pad[pad].data[0x04] = xbox_axis_to_u8(data[0x06], data[0x07], 0);
        ds34pad[pad].data[0x05] = xbox_axis_to_u8(data[0x08], data[0x09], 1);
        ds34pad[pad].data[0x06] = xbox_axis_to_u8(data[0x0A], data[0x0B], 0);
        ds34pad[pad].data[0x07] = xbox_axis_to_u8(data[0x0C], data[0x0D], 1);
        return;
    }

        if (port_subtype[pad] == SUBTYPE_XBOXONE) {
        if (data[0x00] == 0x02 || (data[0x00] == 0x03 && (data[0x04] & 0x01) == 0)) {
    send_xone_init(pad, 0);
    return;
}
        if (data[0x00] == 0x07) {
            if ((data[0x01] & 0x30) == 0x30) {
                xone_ack_buf[0x02] = data[0x02];
                UsbInterruptTransfer(ds34pad[pad].outEndp, xone_ack_buf, 13, NULL, NULL);
            }
            return;
        }
        if (data[0x00] != 0x20)
            return;

        u8 b1 = data[0x04];
        u8 b2 = data[0x05];
        u16 lt = ((u16)data[0x06] | ((u16)data[0x07] << 8)) >> 2;
        u16 rt = ((u16)data[0x08] | ((u16)data[0x09] << 8)) >> 2;

        ds34pad[pad].data[0x00] = 0x00;
        ds34pad[pad].data[0x01] = 0x00;
        ds34pad[pad].data[0x02] = 0xFF;
        ds34pad[pad].data[0x03] = 0xFF;

        if (b2 & 0x01) ds34pad[pad].data[0x02] &= ~0x10;
        if (b2 & 0x02) ds34pad[pad].data[0x02] &= ~0x40;
        if (b2 & 0x04) ds34pad[pad].data[0x02] &= ~0x80;
        if (b2 & 0x08) ds34pad[pad].data[0x02] &= ~0x20;
        if (b1 & 0x04) ds34pad[pad].data[0x02] &= ~0x08;
        if ((b1 & 0x08) || (data[0x12] & 0x01)) ds34pad[pad].data[0x02] &= ~0x01;
        if (b2 & 0x40) ds34pad[pad].data[0x02] &= ~0x02;
        if (b2 & 0x80) ds34pad[pad].data[0x02] &= ~0x04;

                if (lt > 0x04) ds34pad[pad].data[0x03] &= ~0x01;
        if (rt > 0x04) ds34pad[pad].data[0x03] &= ~0x02;
        if (b2 & 0x10) ds34pad[pad].data[0x03] &= ~0x04;
        if (b2 & 0x20) ds34pad[pad].data[0x03] &= ~0x08;
        if (b1 & 0x80) ds34pad[pad].data[0x03] &= ~0x10;
        if (b1 & 0x20) ds34pad[pad].data[0x03] &= ~0x20;
        if (b1 & 0x10) ds34pad[pad].data[0x03] &= ~0x40;
        if (b1 & 0x40) ds34pad[pad].data[0x03] &= ~0x80;

        ds34pad[pad].data[0x04] = xbox_axis_to_u8(data[0x0E], data[0x0F], 0);
        ds34pad[pad].data[0x05] = xbox_axis_to_u8(data[0x10], data[0x11], 1);
        ds34pad[pad].data[0x06] = xbox_axis_to_u8(data[0x0A], data[0x0B], 0);
        ds34pad[pad].data[0x07] = xbox_axis_to_u8(data[0x0C], data[0x0D], 1);
        return;
    }

		
		if (ds34pad[pad].type == DS3) {
            UsbDeviceDescriptor *device = (UsbDeviceDescriptor *)UsbGetDeviceStaticDescriptor(ds34pad[pad].devId, NULL, USB_DT_DEVICE);
            
            // --- CUSTOM SHANWAN MAPPING (ΕΥΘΥΓΡΑΜΜΙΣΗ ΜΕ SONY RPC HEADERS) ---
            if (device && device->idVendor == 0x2563 && device->idProduct == 0x0575) {
                u8 raw_buttons1 = data[0]; 
                u8 raw_buttons2 = data[1]; 
                u8 hat_switch   = data[2] & 0x0F; 
                
                // Κρατάμε τα 2 πρώτα bytes ως κενά Headers για ευθυγράμμιση με το libds34usb
                ds34pad[pad].data[0] = 0x00;
                ds34pad[pad].data[1] = 0x00;

                // Αρχικοποίηση των θέσεων 2 και 3 σε Active Low (0xFF = idle)
                ds34pad[pad].data[2] = 0xFF;
                ds34pad[pad].data[3] = 0xFF;
                
                // Χαρτογράφηση Κυρίων Κουμπιών στη θέση data[3] (Active Low: &= ~BIT)
                if (raw_buttons1 & 0x01) ds34pad[pad].data[3] &= ~0x10; // Triangle
                if (raw_buttons1 & 0x02) ds34pad[pad].data[3] &= ~0x20; // Circle
                if (raw_buttons1 & 0x04) ds34pad[pad].data[3] &= ~0x40; // Cross (X)
                if (raw_buttons1 & 0x08) ds34pad[pad].data[3] &= ~0x80; // Square
                
                // Triggers & Bumpers στη θέση data[3]
                if (raw_buttons1 & 0x10) ds34pad[pad].data[3] &= ~0x04; // L1
                if (raw_buttons1 & 0x20) ds34pad[pad].data[3] &= ~0x08; // R1
                if (raw_buttons1 & 0x40) ds34pad[pad].data[3] &= ~0x01; // L2
                if (raw_buttons1 & 0x80) ds34pad[pad].data[3] &= ~0x02; // R2

                // Select, Start, L3, R3 στη θέση data[2]
                if (raw_buttons2 & 0x01) ds34pad[pad].data[2] &= ~0x01; // Select
                if (raw_buttons2 & 0x02) ds34pad[pad].data[2] &= ~0x08; // Start
                if (raw_buttons2 & 0x04) ds34pad[pad].data[2] &= ~0x02; // L3
                if (raw_buttons2 & 0x08) ds34pad[pad].data[2] &= ~0x04; // R3
                
                // D-pad (Hat Switch) στη θέση data[2]
                if (hat_switch < 8) {
                    if (hat_switch == 0 || hat_switch == 1 || hat_switch == 7) ds34pad[pad].data[2] &= ~0x10; // Up
                    if (hat_switch == 3 || hat_switch == 4 || hat_switch == 5) ds34pad[pad].data[2] &= ~0x40; // Down
                    if (hat_switch == 5 || hat_switch == 6 || hat_switch == 7) ds34pad[pad].data[2] &= ~0x80; // Left
                    if (hat_switch == 1 || hat_switch == 2 || hat_switch == 3) ds34pad[pad].data[2] &= ~0x20; // Right
                }
                
                // Αναλογικοί Μοχλοί (Θέσεις 4, 5, 6, 7)
                ds34pad[pad].data[4] = data[5]; // LX
                ds34pad[pad].data[5] = data[6]; // LY
                ds34pad[pad].data[6] = data[3]; // RX
                ds34pad[pad].data[7] = data[4]; // RY
                
                ds34pad[pad].oldled[0] = led_patterns[pad][0];
                return; 
            }

            // --- ORIGINAL SONY DUALSHOCK 3 CODE ---
            struct ds3report *report;
            report = (struct ds3report *)&data[2];
            ds34pad[pad].data[0] = 0x00; 
            ds34pad[pad].data[1] = 0x00;
            ds34pad[pad].data[2] = ~report->ButtonStateL;
            ds34pad[pad].data[3] = ~report->ButtonStateH;
            ds34pad[pad].data[4] = report->LeftStickX;  
            ds34pad[pad].data[5] = report->LeftStickY;  
            ds34pad[pad].data[6] = report->RightStickX; 
            ds34pad[pad].data[7] = report->RightStickY; 
            ds34pad[pad].data[8] = report->PressureRight; 
            ds34pad[pad].data[9] = report->PressureLeft;  
            ds34pad[pad].data[10] = report->PressureUp;    
            ds34pad[pad].data[11] = report->PressureDown;  
            ds34pad[pad].data[12] = report->PressureTriangle; 
            ds34pad[pad].data[13] = report->PressureCircle;   
            ds34pad[pad].data[14] = report->PressureCross;    
            ds34pad[pad].data[15] = report->PressureSquare;   
            ds34pad[pad].data[16] = report->PressureL1; 
            ds34pad[pad].data[17] = report->PressureR1; 
            
            if (report->PSButton && report->Power != 0xEE) 
                ds34pad[pad].oldled[0] = power_level[report->Power];
            else
                ds34pad[pad].oldled[0] = led_patterns[pad][1];

            if (report->Power == 0xEE) 
                ds34pad[pad].oldled[3] = 1;
            else
                ds34pad[pad].oldled[3] = 0;

        } else if (ds34pad[pad].type == DS4) {
            struct ds4report *report;
            u8 up = 0, down = 0, left = 0, right = 0;
            report = (struct ds4report *)data;
            switch (report->Dpad) {
                case 0: up = 1; break;
                case 1: up = 1; right = 1; break;
                case 2: right = 1; break;
                case 3: down = 1; right = 1; break;
                case 4: down = 1; break;
                case 5: down = 1; left = 1; break;
                case 6: left = 1; break;
                case 7: up = 1; left = 1; break;
                case 8: up = 0; down = 0; left = 0; right = 0; break;
            }
            if (report->TPad) {
                if (!report->nFinger1Active) {
                    if (report->Finger1X < 960) report->Share = 1;
                    else report->Option = 1;
                }
                if (!report->nFinger2Active) {
                    if (report->Finger2X < 960) report->Share = 1;
                    else report->Option = 1;
                }
            }
            ds34pad[pad].data[0] = 0x00;
            ds34pad[pad].data[1] = 0x00;
            ds34pad[pad].data[2] = ~(report->Share | report->L3 << 1 | report->R3 << 2 | report->Option << 3 | up << 4 | right << 5 | down << 6 | left << 7);
            ds34pad[pad].data[3] = ~(report->L2 | report->R2 << 1 | report->L1 << 2 | report->R1 << 3 | report->Triangle << 4 | report->Circle << 5 | report->Cross << 6 | report->Square << 7);
            ds34pad[pad].data[4] = report->LeftStickX;  
            ds34pad[pad].data[5] = report->LeftStickY;  
            ds34pad[pad].data[6] = report->RightStickX; 
            ds34pad[pad].data[7] = report->RightStickY; 
            ds34pad[pad].data[8] = right * 255; 
            ds34pad[pad].data[9] = left * 255;  
            ds34pad[pad].data[10] = up * 255;    
            ds34pad[pad].data[11] = down * 255;  
            ds34pad[pad].data[12] = report->Triangle * 255; 
            ds34pad[pad].data[13] = report->Circle * 255;   
            ds34pad[pad].data[14] = report->Cross * 255;    
            ds34pad[pad].data[15] = report->Square * 255;   
            ds34pad[pad].data[16] = report->L1 * 255;   
            ds34pad[pad].data[17] = report->R1 * 255;   
            
            if (report->PSButton) { 
                ds34pad[pad].oldled[0] = report->Battery;
                ds34pad[pad].oldled[1] = 0;
                ds34pad[pad].oldled[2] = 0;
            } else {
                ds34pad[pad].oldled[0] = rgbled_patterns[pad][1][0];
                ds34pad[pad].oldled[1] = rgbled_patterns[pad][1][1];
                ds34pad[pad].oldled[2] = rgbled_patterns[pad][1][2];
            }
            if (report->Power != 0xB && report->Usb_plugged) 
                ds34pad[pad].oldled[3] = 1;
            else
                ds34pad[pad].oldled[3] = 0;
        }
    }
}


static int LEDRumble(u8 *led, u8 lrum, u8 rrum, int pad)
{
// Μπλοκάρουμε το LED/Rumble για το ShanWan για να μην κρασάρει το firmware του Dongle
UsbDeviceDescriptor *device = (UsbDeviceDescriptor *)UsbGetDeviceStaticDescriptor(ds34pad[pad].devId, NULL, USB_DT_DEVICE);
if (device && device->idVendor == 0x2563 && device->idProduct == 0x0575) {
return 0;
}
int ret = 0;
PollSema(ds34pad[pad].cmd_sema);
mips_memset(usb_buf, 0, sizeof(usb_buf));
    if (port_subtype[pad] == SUBTYPE_XBOX360) {
        usb_buf[0x00] = 0x00;
        usb_buf[0x01] = 0x08;
        usb_buf[0x02] = 0x00;
        usb_buf[0x03] = lrum;
        usb_buf[0x04] = rrum;
        ret = UsbInterruptTransfer(ds34pad[pad].outEndp, usb_buf, 8, usb_cmd_cb, (void *)pad);
        ds34pad[pad].lrum = lrum;
        ds34pad[pad].rrum = rrum;
        return ret;
    }

    if (port_subtype[pad] == SUBTYPE_XBOXONE) {
        usb_buf[0x00] = 0x09;
        usb_buf[0x01] = 0x00;
        usb_buf[0x02] = xone_seq[pad]++;
        usb_buf[0x03] = 0x09;
        usb_buf[0x04] = 0x00;
        usb_buf[0x05] = 0x0F;
        usb_buf[0x06] = 0x00;
        usb_buf[0x07] = 0x00;
        usb_buf[0x08] = (lrum * 70) / 255;
        usb_buf[0x09] = (rrum * 70) / 255;
        usb_buf[0x0A] = 0xFF;
        usb_buf[0x0B] = 0x00;
        usb_buf[0x0C] = 0x00;
        ret = UsbInterruptTransfer(ds34pad[pad].outEndp, usb_buf, 13, usb_cmd_cb, (void *)pad);
        ds34pad[pad].lrum = lrum;
        ds34pad[pad].rrum = rrum;
        return ret;
    }

if (ds34pad[pad].type == DS3) {
mips_memcpy(usb_buf, output_01_report, sizeof(output_01_report));
usb_buf[1] = 0xFE; // rt
usb_buf[2] = rrum; // rp
usb_buf[3] = 0xFE; // lt
usb_buf[4] = lrum; // lp
usb_buf[9] = led[0] & 0x7F; // LED Conf
if (led[3]) { // means charging, so blink
usb_buf[13] = 0x32;
usb_buf[18] = 0x32;
usb_buf[23] = 0x32;
usb_buf[28] = 0x32;
}
ret = UsbControlTransfer(ds34pad[pad].controlEndp, REQ_USB_OUT, USB_REQ_SET_REPORT, (HID_USB_SET_REPORT_OUTPUT << 8) | 0x01, 0, sizeof(output_01_report), usb_buf, usb_cmd_cb, (void *)pad);
} else if (ds34pad[pad].type == DS4) {
usb_buf[0] = 0x05;
usb_buf[1] = 0xFF;
usb_buf[4] = rrum; // ds4 has full control
usb_buf[5] = lrum;
usb_buf[6] = led[0]; // r
usb_buf[7] = led[1]; // g
usb_buf[8] = led[2]; // b
if (led[3]) {           // means charging, so blink
usb_buf[9] = 0x80;  // Time to flash bright (255 = 2.5 seconds)
usb_buf[10] = 0x80; // Time to flash dark (255 = 2.5 seconds)
}
ret = UsbInterruptTransfer(ds34pad[pad].outEndp, usb_buf, 32, usb_cmd_cb, (void *)pad);
}
ds34pad[pad].oldled[0] = led[0];
ds34pad[pad].oldled[1] = led[1];
ds34pad[pad].oldled[2] = led[2];
ds34pad[pad].oldled[3] = led[3];
ds34pad[pad].lrum = lrum;
ds34pad[pad].rrum = rrum;
return ret;
}
static unsigned int timeout(void *arg)
{
int sema = (int)arg;
iSignalSema(sema);
return 0;
}
static void TransferWait(int sema)
{
iop_sys_clock_t cmd_timeout;
cmd_timeout.lo = 200000;
cmd_timeout.hi = 0;
if (SetAlarm(&cmd_timeout, timeout, (void *)sema) == 0) {
WaitSema(sema);
CancelAlarm(timeout, NULL);
}
}
static int LEDRUM(u8 *led, u8 lrum, u8 rrum, int pad)
{
int ret = 0;
WaitSema(ds34pad[pad].sema);
if (ds34pad[pad].update_rum) {
ret = LEDRumble(led, lrum, rrum, pad);
if (ret == USB_RC_OK)
TransferWait(ds34pad[pad].cmd_sema);
else
DPRINTF("DS34USB: LEDRUM usb transfer error 0x%02X\n", ret);
}
SignalSema(ds34pad[pad].sema);
return ret;
}
static int LED(u8 *led, int pad)
{
return LEDRUM(led, ds34pad[pad].lrum, ds34pad[pad].rrum, pad);
}
static int Rumble(u8 lrum, u8 rrum, int pad)
{
return LEDRUM(ds34pad[pad].oldled, lrum, rrum, pad);
}
void ds34usb_set_rumble(u8 lrum, u8 rrum, int port)
{
if (port >= MAX_PADS)
return;
Rumble(lrum, rrum, port);
}
void ds34usb_set_led(u8 *led, int port)
{
if (port >= MAX_PADS)
return;
LED(led, port);
}
void ds34usb_get_data(char *dst, int size, int port)
{
    if (port >= MAX_PADS)
        return;

    int ret;

    WaitSema(ds34pad[port].sema);

        if (port_subtype[port] == SUBTYPE_XBOXONE) {
        if ((ds34pad[port].status & DS34USB_STATE_RUNNING) && ds34pad[port].interruptEndp >= 0 && !port_data_pending[port]) {
            port_data_pending[port] = 1;
            ret = UsbInterruptTransfer(ds34pad[port].interruptEndp, xone_in_buf, port_ep_size[port], usb_data_cb, (void *)port);
            if (ret != USB_RC_OK)
                port_data_pending[port] = 0;
        }
        mips_memcpy(dst, ds34pad[port].data, size);
        if (ds34pad[port].update_rum) {
            ret = LEDRumble(ds34pad[port].oldled, ds34pad[port].lrum, ds34pad[port].rrum, port);
            if (ret == USB_RC_OK)
                TransferWait(ds34pad[port].cmd_sema);
            ds34pad[port].update_rum = 0;
        }
        SignalSema(ds34pad[port].sema);
        return;
    }

    PollSema(ds34pad[port].sema);
    // ... keep your existing ShanWan / Xbox 360 / DS3 / DS4 code untouched below here ...


    // Εκτελούμε τη μεταφορά δεδομένων
    ret = UsbInterruptTransfer(ds34pad[port].interruptEndp, usb_buf, MAX_BUFFER_SIZE, usb_data_cb, (void *)port);

    if (ret == USB_RC_OK) {
        // Περιμένουμε με ασφάλεια να ολοκληρωθεί η USB μεταφορά (Timeout/Signal)
        TransferWait(ds34pad[port].sema);
        
        // Αν η μεταφορά πέτυχε χωρίς σφάλμα USB, επεξεργαζόμαστε το report
        if (!usb_resulCode) {
            readReport(usb_buf, port);
        }
        usb_resulCode = 1;
    } else {
        DPRINTF("DS34USB: ds34usb_get_data usb transfer error %d\n", ret);
    }

    // Αντιγράφουμε τα έτοιμα, ευθυγραμμισμένα Sony δεδομένα στο GUI/RPC buffer
    mips_memcpy(dst, ds34pad[port].data, size);

    // Διαχείριση Rumble/LED αν ζητηθεί, χωρίς να μπλοκάρει την εκκίνηση παιχνιδιού
    if (ds34pad[port].update_rum) {
        // Για το ShanWan επιστρέφει αμέσως 0 λόγω του check που έβαλες
        ret = LEDRumble(ds34pad[port].oldled, ds34pad[port].lrum, ds34pad[port].rrum, port); 
        if (ret == USB_RC_OK)
            TransferWait(ds34pad[port].cmd_sema);

        ds34pad[port].update_rum = 0;
    }

    // Απελευθέρωση
    SignalSema(ds34pad[port].sema);
}


int ds34usb_get_bdaddr(u8 *data, int port)
{
int i, ret;
if (port >= MAX_PADS || port_subtype[port] != SUBTYPE_SONY)
return 0;
if (ds34pad[port].update_rum) {
ds34pad[port].update_rum = 0;
return 0;
}
WaitSema(ds34pad[port].sema);
PollSema(ds34pad[port].cmd_sema);
if (ds34pad[port].type == DS3) {
ret = UsbControlTransfer(ds34pad[port].controlEndp, REQ_USB_IN, USB_REQ_GET_REPORT, (HID_USB_GET_REPORT_FEATURE << 8) | 0xF5, 0, 8, usb_buf, usb_cmd_cb, (void *)port);
if (ret == USB_RC_OK) {
TransferWait(ds34pad[port].cmd_sema);
for (i = 0; i < 6; i++)
data[5 - i] = usb_buf[2 + i];
ret = 1;
} else {
DPRINTF("DS34USB: ds3usb_get_bdaddr usb transfer error %d\n", ret);
ret = 0;
}
} else {
ret = UsbControlTransfer(ds34pad[port].controlEndp, REQ_USB_IN, USB_REQ_SET_REPORT, (HID_USB_GET_REPORT_FEATURE << 8) | 0x12, 0, 16, usb_buf, usb_cmd_cb, (void *)port);
if (ret == USB_RC_OK) {
TransferWait(ds34pad[port].cmd_sema);
for (i = 0; i < 6; i++)
data[5 - i] = usb_buf[15 - i];
ret = 1;
} else {
DPRINTF("DS34USB: ds3usb_get_bdaddr usb transfer error %d\n", ret);
ret = 0;
}
}
ds34pad[port].update_rum = 1;
SignalSema(ds34pad[port].sema);
return ret;
}
void ds34usb_set_bdaddr(u8 *data, int port)
{
int i, ret;
if (port >= MAX_PADS || port_subtype[port] != SUBTYPE_SONY)
return;
WaitSema(ds34pad[port].sema);
PollSema(ds34pad[port].cmd_sema);
if (ds34pad[port].type == DS3) {
usb_buf[0] = 0x01;
usb_buf[1] = 0x00;
for (i = 0; i < 6; i++)
usb_buf[i + 2] = data[5 - i];
ret = UsbControlTransfer(ds34pad[port].controlEndp, REQ_USB_OUT, USB_REQ_SET_REPORT, (HID_USB_GET_REPORT_FEATURE << 8) | 0xF5, 0, 8, usb_buf, usb_cmd_cb, (void *)port);
} else {
usb_buf[0] = 0x13;
for (i = 0; i < 6; i++)
usb_buf[i + 1] = data[i];
for (i = 0; i < sizeof(link_key); i++)
usb_buf[i + 7] = link_key[i];
ret = UsbControlTransfer(ds34pad[port].controlEndp, REQ_USB_OUT, USB_REQ_SET_REPORT, (HID_USB_GET_REPORT_FEATURE << 8) | 0x13, 0, 24, usb_buf, usb_cmd_cb, (void *)port);
}
if (ret == USB_RC_OK)
TransferWait(ds34pad[port].cmd_sema);
else
DPRINTF("DS34USB: ds3usb_set_bdaddr usb transfer error %d\n", ret);
SignalSema(ds34pad[port].sema);
}
void ds34usb_reset()
{
int pad;
for (pad = 0; pad < MAX_PADS; pad++)
usb_release(pad);
}
int ds34usb_get_status(int port)
{
int ret;
if (port >= MAX_PADS)
return 0;
WaitSema(ds34pad[port].sema);
ret = ds34pad[port].status;
SignalSema(ds34pad[port].sema);
return ret;
}
void ds34usb_init(u8 pads)
{
u8 pad;
for (pad = 0; pad < MAX_PADS; pad++) {
WaitSema(ds34pad[pad].sema);
ds34pad[pad].enabled = (pads >> pad) & 1;
SignalSema(ds34pad[pad].sema);
}
}
static void rpc_thread(void *data);
static void *rpc_sf(int cmd, void *data, int size);
static SifRpcDataQueue_t rpc_que __attribute((aligned(16)));
static SifRpcServerData_t rpc_svr __attribute((aligned(16)));
static int rpc_buf[64] __attribute((aligned(16)));
#define DS34USB_INIT       1
#define DS34USB_GET_STATUS 2
#define DS34USB_GET_BDADDR 3
#define DS34USB_SET_BDADDR 4
#define DS34USB_SET_RUMBLE 5
#define DS34USB_SET_LED    6
#define DS34USB_GET_DATA   7
#define DS34USB_RESET      8
#define DS34USB_BIND_RPC_ID 0x18E3878E
void rpc_thread(void *data)
{
SifInitRpc(0);
SifSetRpcQueue(&rpc_que, GetThreadId());
SifRegisterRpc(&rpc_svr, DS34USB_BIND_RPC_ID, rpc_sf, rpc_buf, NULL, NULL, &rpc_que);
SifRpcLoop(&rpc_que);
}
void *rpc_sf(int cmd, void *data, int size)
{
    switch (cmd) {
        case DS34USB_INIT:
            // Ξεπακετάρουμε την τιμή pads από τον δείκτη data
            ds34usb_init(*(u8 *)data);
            break;

        case DS34USB_GET_STATUS:
            // Διορθώθηκε το cast και περνάμε σωστά το port ως int
            *(u8 *)data = ds34usb_get_status(*(u8 *)data);
            break;

        case DS34USB_GET_BDADDR:
            *(u8 *)data = ds34usb_get_bdaddr(((u8 *)data + 1), *(u8 *)data);
            break;

        case DS34USB_SET_BDADDR:
            // Διορθώθηκε το cast στο δεύτερο όρισμα
            ds34usb_set_bdaddr(((u8 *)data + 1), *(u8 *)data);
            break;

        case DS34USB_SET_RUMBLE:
            // Διορθώθηκε η σειρά των ορισμάτων: (lrum, rrum, port)
            // Στο RPC data έρχονται με τη σειρά: [0]=port, [1]=lrum, [2]=rrum
            ds34usb_set_rumble(*((u8 *)data + 1), *((u8 *)data + 2), *(u8 *)data);
            break;

        case DS34USB_SET_LED:
            ds34usb_set_led(((u8 *)data + 1), *(u8 *)data);
            break;

        case DS34USB_GET_DATA:
            ds34usb_get_data((char *)data, 18, *(u8 *)data);
            break;

        case DS34USB_RESET:
            ds34usb_reset();
            break;

        default:
            break;
    }
    return data;
}


int _start(int argc, char *argv[])
{
int pad;
u8 enable = 0xFF;
if (argc > 1) {
enable = argv[1][0];
}
for (pad = 0; pad < MAX_PADS; pad++) {
ds34pad[pad].status = 0;
port_subtype[pad] = SUBTYPE_SONY;
port_subtype[pad] = SUBTYPE_SONY;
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
ds34pad[pad].enabled = (enable >> pad) & 1;
ds34pad[pad].type = 0;
reset_pad_data(pad);
ds34pad[pad].sema = CreateMutex(IOP_MUTEX_UNLOCKED);
ds34pad[pad].cmd_sema = CreateMutex(IOP_MUTEX_UNLOCKED);
if (ds34pad[pad].sema < 0 || ds34pad[pad].cmd_sema < 0) {
DPRINTF("DS34USB: Failed to allocate I/O semaphore.\n");
return MODULE_NO_RESIDENT_END;
}
}
if (UsbRegisterDriver(&usb_driver) != USB_RC_OK) {
DPRINTF("DS34USB: Error registering USB devices\n");
return MODULE_NO_RESIDENT_END;
}
iop_thread_t rpc_th;
rpc_th.attr = TH_C;
rpc_th.thread = rpc_thread;
rpc_th.priority = 40;
rpc_th.stacksize = 0x800;
rpc_th.option = 0;
int thid = CreateThread(&rpc_th);
if (thid > 0) {
StartThread(thid, NULL);
return MODULE_RESIDENT_END;
}
return MODULE_NO_RESIDENT_END;
}