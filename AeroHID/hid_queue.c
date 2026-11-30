#include "aero_hid.h"

//
// Internal Device Control handler for HID requests sent by HIDCLASS
//
VOID
AeroHidEvtInternalDeviceControl(
    _In_ WDFQUEUE   Queue,
    _In_ WDFREQUEST Request,
    _In_ size_t     OutputBufferLength,
    _In_ size_t     InputBufferLength,
    _In_ ULONG      IoControlCode
    )
{
    NTSTATUS status = STATUS_SUCCESS;
    WDFDEVICE device = WdfIoQueueGetDevice(Queue);
    PAERO_HID_CONTEXT devContext = AeroHidGetContext(device);
    BOOLEAN completeRequest = TRUE;
    WDFMEMORY memory;
    size_t bytesToCopy;

    UNREFERENCED_PARAMETER(OutputBufferLength);
    UNREFERENCED_PARAMETER(InputBufferLength);

    switch (IoControlCode)
    {
    case IOCTL_HID_GET_DEVICE_DESCRIPTOR:
        status = WdfRequestRetrieveOutputMemory(Request, &memory);
        if (NT_SUCCESS(status)) {
            bytesToCopy = sizeof(AeroHidDeviceDescriptor);
            status = WdfMemoryCopyFromBuffer(memory, 0, (PVOID)&AeroHidDeviceDescriptor, bytesToCopy);
            if (NT_SUCCESS(status)) {
                WdfRequestSetInformation(Request, bytesToCopy);
            }
        }
        break;

    case IOCTL_HID_GET_REPORT_DESCRIPTOR:
        status = WdfRequestRetrieveOutputMemory(Request, &memory);
        if (NT_SUCCESS(status)) {
            bytesToCopy = sizeof(AeroHidReportDescriptor);
            status = WdfMemoryCopyFromBuffer(memory, 0, (PVOID)AeroHidReportDescriptor, bytesToCopy);
            if (NT_SUCCESS(status)) {
                WdfRequestSetInformation(Request, bytesToCopy);
            }
        }
        break;

    case IOCTL_HID_GET_DEVICE_ATTRIBUTES:
        {
            PHID_DEVICE_ATTRIBUTES attributes = NULL;
            status = WdfRequestRetrieveOutputBuffer(
                Request,
                sizeof(HID_DEVICE_ATTRIBUTES),
                (PVOID*)&attributes,
                NULL);

            if (NT_SUCCESS(status) && attributes != NULL) {
                attributes->Size = sizeof(HID_DEVICE_ATTRIBUTES);
                attributes->VendorID = AERO_HID_VID;
                attributes->ProductID = AERO_HID_PID;
                attributes->VersionNumber = AERO_HID_VERSION;
                WdfRequestSetInformation(Request, sizeof(HID_DEVICE_ATTRIBUTES));
            }
        }
        break;

    case IOCTL_HID_READ_REPORT:
        //
        // Forward read request to manual ReportQueue to wait for touch events
        //
        status = WdfRequestForwardToIoQueue(Request, devContext->ReportQueue);
        if (NT_SUCCESS(status)) {
            completeRequest = FALSE;
        } else {
            AeroHidPrint("WdfRequestForwardToIoQueue failed: 0x%08X", status);
        }
        break;

    case IOCTL_HID_ACTIVATE_DEVICE:
    case IOCTL_HID_DEACTIVATE_DEVICE:
        status = STATUS_SUCCESS;
        break;

    default:
        status = STATUS_NOT_SUPPORTED;
        break;
    }

    if (completeRequest) {
        WdfRequestComplete(Request, status);
    }
}

//
// Dispatch a 5-byte mouse report to waiting HID read request
//
VOID
AeroHidDispatchMouseReport(
    _In_ PAERO_HID_CONTEXT Context,
    _In_ PAERO_MOUSE_REPORT Report
    )
{
    NTSTATUS status;
    WDFREQUEST readReq = NULL;
    PVOID outBuf = NULL;
    size_t outBufLen = 0;
    BOOLEAN hasActivity;

    //
    // Only send if there is motion, button state change, or wheel action
    //
    hasActivity = (Report->Buttons != Context->LastButtons) ||
                  (Report->dX != 0) ||
                  (Report->dY != 0) ||
                  (Report->Wheel != 0);

    if (!hasActivity) {
        return;
    }

    status = WdfIoQueueRetrieveNextRequest(Context->ReportQueue, &readReq);
    if (!NT_SUCCESS(status) || readReq == NULL) {
        // No pending read request queued by OS right now; packet will be dropped cleanly
        return;
    }

    status = WdfRequestRetrieveOutputBuffer(
        readReq,
        sizeof(AERO_MOUSE_REPORT),
        &outBuf,
        &outBufLen);

    if (NT_SUCCESS(status) && outBuf != NULL) {
        RtlCopyMemory(outBuf, Report, sizeof(AERO_MOUSE_REPORT));
        Context->LastButtons = Report->Buttons;
        WdfRequestCompleteWithInformation(readReq, STATUS_SUCCESS, sizeof(AERO_MOUSE_REPORT));

        AeroHidPrint("Mouse: btn=0x%02X dx=%d dy=%d wheel=%d",
            Report->Buttons, (int)Report->dX, (int)Report->dY, (int)Report->Wheel);
    } else {
        WdfRequestComplete(readReq, status);
        AeroHidPrint("WdfRequestRetrieveOutputBuffer failed: 0x%08X", status);
    }
}
