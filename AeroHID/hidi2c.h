/*++

    hidi2c.h

    Generic HID-over-I2C backend (ACPI\PNP0C50 panels)
    (and some weird ACPI\MSFT0001 ones...)

    Device stack:

        HIDCLASS.sys            (class FDO, enumerates top-level collections)
        mshidkmdf.sys           (HID miniport shim / function driver)
        AeroHID.sys             (KMDF lower filter, this backend)   <--
        ACPI PDO for PNP0C50

    mshidkmdf turns the HIDCLASS requests into IRP_MJ_INTERNAL_DEVICE_CONTROL
    IOCTL_HID_* requests that arrive at our default queue (hidi2c_hid.c).  We
    satisfy them by speaking HIDI2C to the panel (hidi2c_protocol.c) through
    an AeroIO I2C controller (hidi2c_transport.c).  Touchpads are presented to
    Windows 7 as a plain mouse (hidi2c_ptp.c).

    Cypress (CYAP*) panels keep the original Cyapa backend; driver.c chooses.

--*/

#ifndef _AERO_HIDI2C_H_
#define _AERO_HIDI2C_H_

#include <ntddk.h>
#include <wdf.h>
#include <hidport.h>

#include "aeroio_client.h"
#include "hidi2c_spec.h"

//
// Input servicing (backend_hidi2c.c): a PASSIVE_LEVEL worker thread polls the
// input register, fast while a finger is active and slowly while idle.
//
#define HI2C_POLL_INTERVAL_MS     8       // polling while active (~125 Hz)
#define HI2C_IDLE_POLL_MS         40      // polling while idle
#define HI2C_ACTIVE_HOLD_MS       1000    // stay "active" this long after the last report

#define HI2C_POOL_TAG             'iHAe'
#define HI2C_VENDOR_ID_ALPS       0x044E

//
// Debug output.  Uses the IHV component at ERROR level so it is visible on
// Win7 without editing the "Debug Print Filter" registry key.
//
#define Hi2cPrint(fmt, ...) \
    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL, \
               "[AeroHID] HIDI2C: " fmt "\n", ##__VA_ARGS__)

//
// Timeout for synchronous ACPI / I2C requests, in 100ns units.
//
#define HI2C_I2C_TIMEOUT          WDF_REL_TIMEOUT_IN_SEC(2)

//
// Touchpad -> mouse translator state (hidi2c_ptp.c).  Opaque outside it.
//
typedef struct _HI2C_TRANSLATOR HI2C_TRANSLATOR, *PHI2C_TRANSLATOR;

typedef struct _HI2C_DEVICE_CONTEXT {

    WDFDEVICE           Device;

    //
    // AeroIO I2C controller the panel answers on, and the connection from the
    // panel's ACPI I2cSerialBus resource (hidi2c_transport.c).
    //
    WDFIOTARGET         I2cTarget;
    USHORT              SlaveAddress;
    ULONG               ConnectionSpeed;    // Hz
    BOOLEAN             AddressMode10Bit;

    //
    // HIDI2C register map, read from the panel at start.
    //
    USHORT              HidDescRegister;    // from ACPI _DSM
    HIDI2C_DESCRIPTOR   HidDescriptor;

    //
    // Cached HID report descriptor (wReportDescLength bytes).
    //
    PUCHAR              ReportDescriptor;
    USHORT              ReportDescriptorLength;

    //
    // The 9-byte HID class descriptor for IOCTL_HID_GET_DEVICE_DESCRIPTOR.
    //
    HID_DESCRIPTOR      HidClassDescriptor;

    //
    // Manual queue holding the pending IOCTL_HID_READ_REPORT requests.
    //
    WDFQUEUE            ReadReportQueue;

    //
    // Input-servicing worker thread.  I2C transfers block, so they run at
    // PASSIVE_LEVEL on this thread, not in a timer/DPC.  It exits on StopEvent.
    //
    PKTHREAD            PollThread;
    KEVENT              WakeEvent;
    KEVENT              StopEvent;

    BOOLEAN             TimerResolutionRaised;
    ULONGLONG           LastActivityTime;   // KeQueryInterruptTime of last fresh report
    BOOLEAN             LastPassHadData;

    //
    // Scratch buffer for an input report read (wMaxInputLength bytes,
    // non-paged).  Touched only by the worker thread (and during start-up).
    //
    PUCHAR              InputBuffer;
    USHORT              InputBufferLength;

    //
    // Non-NULL when the panel's reports are translated into our own mouse
    // reports (hidi2c_ptp.c); NULL = pass the panel's reports through.
    //
    PHI2C_TRANSLATOR    Translator;

    BOOLEAN             Started;

} HI2C_DEVICE_CONTEXT, *PHI2C_DEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(HI2C_DEVICE_CONTEXT, Hi2cGetContext)

//
// backend_hidi2c.c  (device add, PnP / power, worker thread)
//
NTSTATUS AeroHidHidi2cDeviceAdd(_Inout_ PWDFDEVICE_INIT DeviceInit);

//
// hidi2c_hid.c  (HIDCLASS interface)
//
EVT_WDF_IO_QUEUE_IO_INTERNAL_DEVICE_CONTROL Hi2cEvtInternalDeviceControl;

//
// hidi2c_transport.c  (ACPI connection + AeroIO controller)
//
_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Hi2cTransportOpen(_In_ PHI2C_DEVICE_CONTEXT Ctx);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Hi2cTransportClose(_In_ PHI2C_DEVICE_CONTEXT Ctx);

//
// One transaction: optionally write WriteLength bytes, then optionally read
// ReadLength bytes (repeated start between them).  Buffers must be non-paged.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Hi2cI2cWriteRead(_In_ PHI2C_DEVICE_CONTEXT Ctx,
                          _In_reads_bytes_opt_(WriteLength) PVOID WriteBuf,
                          _In_ ULONG WriteLength,
                          _Out_writes_bytes_opt_(ReadLength) PVOID ReadBuf,
                          _In_ ULONG ReadLength);

#define Hi2cI2cWrite(c, b, l)       Hi2cI2cWriteRead((c), (b), (l), NULL, 0)
#define Hi2cI2cRead(c, b, l)        Hi2cI2cWriteRead((c), NULL, 0, (b), (l))

//
// hidi2c_protocol.c
//
_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Hi2cHidI2cGetDescriptorRegister(_In_ PHI2C_DEVICE_CONTEXT Ctx);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Hi2cHidI2cStart(_In_ PHI2C_DEVICE_CONTEXT Ctx);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Hi2cHidI2cResetOnResume(_In_ PHI2C_DEVICE_CONTEXT Ctx);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Hi2cHidI2cReset(_In_ PHI2C_DEVICE_CONTEXT Ctx);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Hi2cHidI2cSetPower(_In_ PHI2C_DEVICE_CONTEXT Ctx, _In_ UCHAR PowerState);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Hi2cHidI2cGetReport(_In_ PHI2C_DEVICE_CONTEXT Ctx,
                             _In_ UCHAR ReportType,
                             _In_ UCHAR ReportId,
                             _Out_writes_bytes_(BufLen) PVOID Buf,
                             _In_ ULONG BufLen,
                             _Out_ PULONG BytesReturned);

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Hi2cHidI2cSetReport(_In_ PHI2C_DEVICE_CONTEXT Ctx,
                             _In_ UCHAR ReportType,
                             _In_ UCHAR ReportId,
                             _In_reads_bytes_(BufLen) PVOID Buf,
                             _In_ ULONG BufLen);

//
// Reads pending input report(s) and hands them up.  Worker thread only.
// Returns TRUE if any fresh (non-empty, non-repeated) report was read.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
BOOLEAN Hi2cHidI2cServiceInput(_In_ PHI2C_DEVICE_CONTEXT Ctx);

//
// hidi2c_ptp.c  (touchpad -> mouse translation for Windows 7)
//
_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS Hi2cPtpCreate(_In_ PHI2C_DEVICE_CONTEXT Ctx);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Hi2cPtpDestroy(_In_ PHI2C_DEVICE_CONTEXT Ctx);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Hi2cPtpOnD0Entry(_In_ PHI2C_DEVICE_CONTEXT Ctx);

_IRQL_requires_max_(PASSIVE_LEVEL)
BOOLEAN Hi2cPtpProcessInput(_In_ PHI2C_DEVICE_CONTEXT Ctx,
                            _In_reads_bytes_(Length) const UCHAR *Report,
                            _In_ ULONG Length);

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID Hi2cPtpTick(_In_ PHI2C_DEVICE_CONTEXT Ctx);

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID Hi2cPtpDeliver(_In_ PHI2C_DEVICE_CONTEXT Ctx);

VOID Hi2cPtpGetReportDescriptor(_In_ PHI2C_DEVICE_CONTEXT Ctx,
                                _Out_ const UCHAR **Descriptor,
                                _Out_ USHORT *Length);

// TRUE while the translator has time-based work (held-back tap, undelivered
// reports), so the worker must not sleep for too long.
BOOLEAN Hi2cPtpTimerPending(_In_ PHI2C_DEVICE_CONTEXT Ctx);

// Feature reports.  Returns STATUS_NOT_SUPPORTED for report IDs we do
// not own (all of them; no status collection here).
NTSTATUS Hi2cPtpGetFeature(_In_ PHI2C_DEVICE_CONTEXT Ctx,
                           _In_ UCHAR ReportId,
                           _Out_writes_bytes_(Length) PUCHAR Buffer,
                           _In_ ULONG Length,
                           _Out_ PULONG BytesReturned);

#endif // _AERO_HIDI2C_H_
