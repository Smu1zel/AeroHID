#ifndef _AERO_HID_H_
#define _AERO_HID_H_

#include <ntddk.h>
#include <wdf.h>
#include <hidport.h>
#include "aeroio_client.h"
#include "hid_descriptors.h"

#define AERO_HID_POOL_TAG 'diHA'

#define AeroHidPrint(fmt, ...) \
    DbgPrint("[AeroHID] " fmt "\n", ##__VA_ARGS__)

struct _AERO_HID_CONTEXT;
typedef struct _AERO_HID_CONTEXT AERO_HID_CONTEXT, *PAERO_HID_CONTEXT;

//
// Pluggable hardware backend interface (Cypress Cyapa, Generic HIDI2C, etc.)
//
typedef struct _AERO_BACKEND {
    const char* Name;
    NTSTATUS (*ProbeAndInit)(_In_ PAERO_HID_CONTEXT Context);
    VOID (*Poll)(_In_ PAERO_HID_CONTEXT Context);
} AERO_BACKEND, *PAERO_BACKEND;

//
// Device extension context
//
struct _AERO_HID_CONTEXT {
    WDFDEVICE           Device;
    WDFIOTARGET         AeroIoTarget;
    WDFQUEUE            ReportQueue;       // Manual queue for pending IOCTL_HID_READ_REPORT requests
    WDFTIMER            PollTimer;         // 10ms periodic timer
    WDFWORKITEM         PollWorkItem;      // Passive-level polling worker

    PAERO_BACKEND       Backend;           // Active hardware backend

    // Common tracking state
    BOOLEAN             FingerDown;
    UCHAR               LastTouchId;
    int                 LastFingerX;
    int                 LastFingerY;
    int                 AccumX;
    int                 AccumY;

    BOOLEAN             ScrollDown;
    int                 LastScrollY;

    UCHAR               LastButtons;

    // Backend private storage
    USHORT              I2cAddress;
    USHORT              MaxX;
    USHORT              MaxY;
    BOOLEAN             HardwareReady;
};

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(AERO_HID_CONTEXT, AeroHidGetContext)

//
// HID Queue Routines (hid_queue.c)
//
EVT_WDF_IO_QUEUE_IO_INTERNAL_DEVICE_CONTROL AeroHidEvtInternalDeviceControl;

VOID AeroHidDispatchMouseReport(
    _In_ PAERO_HID_CONTEXT Context,
    _In_ PAERO_MOUSE_REPORT Report
    );

//
// Cypress Gen3 APA Backend (backend_cyapa.c)
//
extern AERO_BACKEND g_CyapaBackend;

//
// Generic HID-over-I2C Backend (backend_hidi2c.c, hidi2c_*.c).  Owns the whole
// device (its own context, queues, PnP/power callbacks) for non-Cypress
// panels; AeroHidEvtDeviceAdd hands those over to it.
//
NTSTATUS AeroHidHidi2cDeviceAdd(_Inout_ PWDFDEVICE_INIT DeviceInit);

#endif // _AERO_HID_H_
