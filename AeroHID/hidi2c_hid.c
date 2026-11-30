/*++

    hidi2c_hid.c

    HIDCLASS interface.  mshidkmdf.sys forwards HIDCLASS requests to us as
    IRP_MJ_INTERNAL_DEVICE_CONTROL / IOCTL_HID_* on the default queue.

--*/

#include "hidi2c.h"

//
// IOCTL_HID_GET_DEVICE_DESCRIPTOR: return the synthesized 9-byte HID class
// descriptor.
//
static NTSTATUS
Hi2cHidGetDeviceDescriptor(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ WDFREQUEST            Request
    )
{
    NTSTATUS status;
    PVOID    buf;
    size_t   len;

    status = WdfRequestRetrieveOutputBuffer(Request, sizeof(HID_DESCRIPTOR),
                                            &buf, &len);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (len < sizeof(HID_DESCRIPTOR)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    RtlCopyMemory(buf, &Ctx->HidClassDescriptor, sizeof(HID_DESCRIPTOR));
    WdfRequestSetInformation(Request, sizeof(HID_DESCRIPTOR));
    return STATUS_SUCCESS;
}

//
// IOCTL_HID_GET_REPORT_DESCRIPTOR: return the cached report descriptor.
//
static NTSTATUS
Hi2cHidGetReportDescriptor(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ WDFREQUEST            Request
    )
{
    NTSTATUS     status;
    PVOID        buf;
    size_t       len;
    const UCHAR *desc;
    USHORT       descLen;

    //
    // Our synthesized mouse descriptor when translating (Ptp.c), otherwise
    // the panel's own.
    //
    Hi2cPtpGetReportDescriptor(Ctx, &desc, &descLen);
    if (desc == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }

    status = WdfRequestRetrieveOutputBuffer(Request, descLen, &buf, &len);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (len < descLen) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    RtlCopyMemory(buf, desc, descLen);
    WdfRequestSetInformation(Request, descLen);
    return STATUS_SUCCESS;
}

//
// IOCTL_HID_GET_DEVICE_ATTRIBUTES: VID/PID/version from the HIDI2C descriptor.
//
static NTSTATUS
Hi2cHidGetAttributes(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ WDFREQUEST            Request
    )
{
    NTSTATUS                status;
    PHID_DEVICE_ATTRIBUTES  attr;
    size_t                  len;

    status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*attr),
                                            (PVOID *)&attr, &len);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (len < sizeof(*attr)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    RtlZeroMemory(attr, sizeof(*attr));
    attr->Size          = sizeof(*attr);
    attr->VendorID      = Ctx->HidDescriptor.wVendorID;
    attr->ProductID     = Ctx->HidDescriptor.wProductID;
    attr->VersionNumber = Ctx->HidDescriptor.wVersionID;

    WdfRequestSetInformation(Request, sizeof(*attr));
    return STATUS_SUCCESS;
}

//
// IOCTL_HID_READ_REPORT: park in the manual queue; completed by the
// poll/interrupt path when an input report arrives.
//
static NTSTATUS
Hi2cHidReadReport(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ WDFREQUEST            Request
    )
{
    return WdfRequestForwardToIoQueue(Request, Ctx->ReadReportQueue);
}

//
// Report-transfer IOCTLs (GET/SET_FEATURE, GET_INPUT_REPORT, WRITE_REPORT).
//
// On Windows 7, mshidkmdf passes HIDCLASS's IRP through unchanged: the
// HID_XFER_PACKET is in Irp->UserBuffer (a kernel buffer) and the IOCTL buffer
// length is sizeof(HID_XFER_PACKET).  These IOCTLs are not METHOD_NEITHER, so
// WDF's retrieve functions cannot return it; we escape to the IRP exactly like
// the WDK 7600 hidusbfx2 sample (HidFx2SetFeature).  reportBuffer starts with
// the report id for numbered reports.
//
static NTSTATUS
Hi2cHidGetXferPacket(
    _In_  WDFREQUEST        Request,
    _Out_ PHID_XFER_PACKET *Packet
    )
{
    WDF_REQUEST_PARAMETERS params;
    PHID_XFER_PACKET       packet;

    *Packet = NULL;

    WDF_REQUEST_PARAMETERS_INIT(&params);
    WdfRequestGetParameters(Request, &params);

    if (params.Parameters.DeviceIoControl.InputBufferLength  < sizeof(HID_XFER_PACKET) &&
        params.Parameters.DeviceIoControl.OutputBufferLength < sizeof(HID_XFER_PACKET)) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    packet = (PHID_XFER_PACKET)WdfRequestWdmGetIrp(Request)->UserBuffer;
    if (packet == NULL || packet->reportBuffer == NULL) {
        return STATUS_INVALID_DEVICE_REQUEST;
    }
    if (packet->reportBufferLen == 0) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    *Packet = packet;
    return STATUS_SUCCESS;
}

//
// IOCTL_HID_GET_FEATURE / IOCTL_HID_GET_INPUT_REPORT.
//
static NTSTATUS
Hi2cHidGetReport(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ WDFREQUEST            Request,
    _In_ UCHAR                 ReportType
    )
{
    NTSTATUS         status;
    PHID_XFER_PACKET packet;
    ULONG            returned = 0;

    status = Hi2cHidGetXferPacket(Request, &packet);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    if (Ctx->Translator != NULL) {
        //
        // HIDCLASS sees our descriptor, so only our own reports exist (the
        // vendor status feature, Ptp.c).
        //
        if (ReportType != HIDI2C_REPORT_TYPE_FEATURE) {
            return STATUS_NOT_SUPPORTED;
        }
        status = Hi2cPtpGetFeature(Ctx, packet->reportId, packet->reportBuffer,
                                    packet->reportBufferLen, &returned);
    } else {
        status = Hi2cHidI2cGetReport(Ctx, ReportType, packet->reportId,
                                      packet->reportBuffer,
                                      packet->reportBufferLen, &returned);
    }

    if (NT_SUCCESS(status)) {
        WdfRequestSetInformation(Request, returned);
    }
    return status;
}

//
// IOCTL_HID_SET_FEATURE / IOCTL_HID_WRITE_REPORT.
//
static NTSTATUS
Hi2cHidSetReport(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ WDFREQUEST            Request,
    _In_ UCHAR                 ReportType
    )
{
    NTSTATUS         status;
    PHID_XFER_PACKET packet;

    if (Ctx->Translator != NULL) {
        return STATUS_NOT_SUPPORTED;    // our collections have nothing writable yet
    }

    status = Hi2cHidGetXferPacket(Request, &packet);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = Hi2cHidI2cSetReport(Ctx, ReportType, packet->reportId,
                                  packet->reportBuffer, packet->reportBufferLen);
    if (NT_SUCCESS(status)) {
        WdfRequestSetInformation(Request, packet->reportBufferLen);
    }
    return status;
}

VOID
Hi2cEvtInternalDeviceControl(
    _In_ WDFQUEUE   Queue,
    _In_ WDFREQUEST Request,
    _In_ size_t     OutputBufferLength,
    _In_ size_t     InputBufferLength,
    _In_ ULONG      IoControlCode
    )
{
    WDFDEVICE             device = WdfIoQueueGetDevice(Queue);
    PHI2C_DEVICE_CONTEXT ctx    = Hi2cGetContext(device);
    NTSTATUS              status;
    BOOLEAN               completeNow = TRUE;

    UNREFERENCED_PARAMETER(OutputBufferLength);
    UNREFERENCED_PARAMETER(InputBufferLength);

    switch (IoControlCode) {

    case IOCTL_HID_GET_DEVICE_DESCRIPTOR:
        status = Hi2cHidGetDeviceDescriptor(ctx, Request);
        break;

    case IOCTL_HID_GET_REPORT_DESCRIPTOR:
        status = Hi2cHidGetReportDescriptor(ctx, Request);
        break;

    case IOCTL_HID_GET_DEVICE_ATTRIBUTES:
        status = Hi2cHidGetAttributes(ctx, Request);
        break;

    case IOCTL_HID_READ_REPORT:
        status = Hi2cHidReadReport(ctx, Request);
        if (NT_SUCCESS(status)) {
            completeNow = FALSE; // parked in the manual queue
        }
        break;

    case IOCTL_HID_WRITE_REPORT:
        status = Hi2cHidSetReport(ctx, Request, HIDI2C_REPORT_TYPE_OUTPUT);
        break;

    case IOCTL_HID_SET_FEATURE:
        status = Hi2cHidSetReport(ctx, Request, HIDI2C_REPORT_TYPE_FEATURE);
        break;

    case IOCTL_HID_GET_FEATURE:
        status = Hi2cHidGetReport(ctx, Request, HIDI2C_REPORT_TYPE_FEATURE);
        break;

    case IOCTL_HID_GET_INPUT_REPORT:
        status = Hi2cHidGetReport(ctx, Request, HIDI2C_REPORT_TYPE_INPUT);
        break;

    //
    // HIDCLASS sends these around start/stop; the panel's real power state is
    // managed in D0Entry/D0Exit, so just acknowledge them (as AeroHID does).
    //
    case IOCTL_HID_ACTIVATE_DEVICE:
    case IOCTL_HID_DEACTIVATE_DEVICE:
        status = STATUS_SUCCESS;
        break;

    //
    // Note: IOCTL_HID_SET_POWER / IOCTL_HID_GET_POWER do not exist in the
    // WinDDK 7600 (Win7) HID headers -- they were added in Windows 8 -- so they
    // are not handled here.  The real device power transitions are driven from
    // Hi2cEvtDeviceD0Entry / Hi2cEvtDeviceD0Exit instead.
    //

    default:
        status = STATUS_NOT_SUPPORTED;
        break;
    }

    if (completeNow) {
        WdfRequestComplete(Request, status);
    }
}
