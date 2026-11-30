/*++

    backend_hidi2c.c

    Generic Microsoft HID-over-I2C (HIDI2C) backend.

    Windows 7 does not include Microsoft's native hidi2c.sys (introduced in
    Windows 8).  This backend drives standard I2C-HID compliant panels
    (ACPI\PNP0C50) through AeroIO:

      hidi2c_transport.c   ACPI I2cSerialBus + AeroIO controller discovery
      hidi2c_protocol.c    HIDI2C descriptors, reset, power, reports
      hidi2c_hid.c         IOCTL_HID_* from HIDCLASS (via mshidkmdf)
      hidi2c_ptp.c         touchpad -> mouse translation (taps, scrolling)

    This file holds the device add, PnP / power callbacks and the PASSIVE_LEVEL
    input-servicing thread.  All I2C transfers block, so input servicing runs
    on a dedicated system thread, not in a timer/DPC:

      Active   (a report in the last HI2C_ACTIVE_HOLD_MS)
               every HI2C_POLL_INTERVAL_MS with 1 ms timer resolution.
      Idle     every HI2C_IDLE_POLL_MS.

--*/

#include "aero_hid.h"
#include "hidi2c.h"

#ifdef ALLOC_PRAGMA
#pragma alloc_text(PAGE, AeroHidHidi2cDeviceAdd)
#endif

static EVT_WDF_DEVICE_PREPARE_HARDWARE  Hi2cEvtDevicePrepareHardware;
static EVT_WDF_DEVICE_RELEASE_HARDWARE  Hi2cEvtDeviceReleaseHardware;
static EVT_WDF_DEVICE_D0_ENTRY          Hi2cEvtDeviceD0Entry;
static EVT_WDF_DEVICE_D0_EXIT           Hi2cEvtDeviceD0Exit;

//
// Windows 7's default timer tick is 15.6 ms, which would turn the 8 ms poll into
// ~64 Hz.  Ask for 1 ms only while fast polling; it is a system-wide setting
// that keeps the CPU out of deep idle, so it is released as soon as possible.
//
static VOID
Hi2cSetFastTimer(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ BOOLEAN Fast
    )
{
    if (Fast && !Ctx->TimerResolutionRaised) {
        (VOID)ExSetTimerResolution(10000, TRUE);
        Ctx->TimerResolutionRaised = TRUE;
    } else if (!Fast && Ctx->TimerResolutionRaised) {
        (VOID)ExSetTimerResolution(0, FALSE);
        Ctx->TimerResolutionRaised = FALSE;
    }
}

//
// How long the worker may sleep before its next pass, and whether that needs
// the fast timer.
//
static ULONG
Hi2cNextWaitMs(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _Out_ PBOOLEAN Fast
    )
{
    ULONGLONG sinceActivityMs;

    sinceActivityMs = (KeQueryInterruptTime() - Ctx->LastActivityTime) / 10000;
    if (Ctx->LastPassHadData || sinceActivityMs < HI2C_ACTIVE_HOLD_MS ||
        Hi2cPtpTimerPending(Ctx)) {
        *Fast = TRUE;
        return HI2C_POLL_INTERVAL_MS;
    }

    *Fast = FALSE;
    return HI2C_IDLE_POLL_MS;
}

//
// Input-servicing worker thread.
//
static KSTART_ROUTINE Hi2cPollThread;

static VOID
Hi2cPollThread(
    _In_ PVOID StartContext
    )
{
    PHI2C_DEVICE_CONTEXT ctx = (PHI2C_DEVICE_CONTEXT)StartContext;
    PVOID         waitObjects[2];
    LARGE_INTEGER interval;
    BOOLEAN       fast;

    waitObjects[0] = &ctx->StopEvent;
    waitObjects[1] = &ctx->WakeEvent;

    for (;;) {
        NTSTATUS wait;

        interval.QuadPart = WDF_REL_TIMEOUT_IN_MS(Hi2cNextWaitMs(ctx, &fast));
        Hi2cSetFastTimer(ctx, fast);

        wait = KeWaitForMultipleObjects(2, waitObjects, WaitAny,
                                        Executive, KernelMode, FALSE,
                                        &interval, NULL);
        if (wait == STATUS_WAIT_0) {
            break;                      // StopEvent
        }

        if (ctx->Started) {
            ctx->LastPassHadData = Hi2cHidI2cServiceInput(ctx);
            if (ctx->LastPassHadData) {
                ctx->LastActivityTime = KeQueryInterruptTime();
            }
        }
    }

    Hi2cSetFastTimer(ctx, FALSE);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Hi2cStartPollThread(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    NTSTATUS          status;
    HANDLE            threadHandle;
    OBJECT_ATTRIBUTES oa;

    KeClearEvent(&Ctx->StopEvent);
    Ctx->LastPassHadData  = FALSE;
    Ctx->LastActivityTime = 0;

    InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);

    status = PsCreateSystemThread(&threadHandle, THREAD_ALL_ACCESS, &oa,
                                  NULL, NULL, Hi2cPollThread, Ctx);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    //
    // Keep a referenced pointer so we can wait on the thread at teardown.
    //
    status = ObReferenceObjectByHandle(threadHandle, THREAD_ALL_ACCESS,
                                       *PsThreadType, KernelMode,
                                       (PVOID *)&Ctx->PollThread, NULL);
    ZwClose(threadHandle);

    if (!NT_SUCCESS(status)) {
        KeSetEvent(&Ctx->StopEvent, IO_NO_INCREMENT, FALSE);
        Ctx->PollThread = NULL;
        return status;
    }

    return STATUS_SUCCESS;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Hi2cStopPollThread(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    if (Ctx->PollThread == NULL) {
        return;
    }

    KeSetEvent(&Ctx->StopEvent, IO_NO_INCREMENT, FALSE);
    KeWaitForSingleObject(Ctx->PollThread, Executive, KernelMode, FALSE, NULL);
    ObDereferenceObject(Ctx->PollThread);
    Ctx->PollThread = NULL;
}

static NTSTATUS
Hi2cEvtDevicePrepareHardware(
    _In_ WDFDEVICE    Device,
    _In_ WDFCMRESLIST ResourcesRaw,
    _In_ WDFCMRESLIST ResourcesTranslated
    )
{
    PHI2C_DEVICE_CONTEXT ctx = Hi2cGetContext(Device);
    NTSTATUS             status;

    UNREFERENCED_PARAMETER(ResourcesRaw);
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PAGED_CODE();

    //
    // The HID descriptor register (ACPI _DSM) comes first: the transport uses
    // it to find which AeroIO controller the panel answers on.
    //
    status = Hi2cHidI2cGetDescriptorRegister(ctx);
    if (!NT_SUCCESS(status)) {
        Hi2cPrint("PrepareHardware: _DSM (HID descriptor register) failed: 0x%08X", status);
        return status;
    }

    status = Hi2cTransportOpen(ctx);
    if (!NT_SUCCESS(status)) {
        Hi2cPrint("PrepareHardware: transport open failed: 0x%08X", status);
        return status;
    }

    status = Hi2cHidI2cStart(ctx);
    if (!NT_SUCCESS(status)) {
        Hi2cPrint("PrepareHardware: HIDI2C start failed: 0x%08X", status);
        Hi2cTransportClose(ctx);
        return status;
    }

    Hi2cPrint("PrepareHardware: panel ready (VID %04X PID %04X, report desc %u bytes)",
              ctx->HidDescriptor.wVendorID, ctx->HidDescriptor.wProductID,
              ctx->ReportDescriptorLength);

    //
    // Translate the touchpad into a plain mouse for Windows 7.  Not fatal:
    // without a touchpad/mouse collection, we pass reports through.
    //
    (VOID)Hi2cPtpCreate(ctx);

    return STATUS_SUCCESS;
}

static NTSTATUS
Hi2cEvtDeviceReleaseHardware(
    _In_ WDFDEVICE    Device,
    _In_ WDFCMRESLIST ResourcesTranslated
    )
{
    PHI2C_DEVICE_CONTEXT ctx = Hi2cGetContext(Device);

    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PAGED_CODE();

    Hi2cTransportClose(ctx);

    Hi2cPtpDestroy(ctx);

    if (ctx->ReportDescriptor != NULL) {
        ExFreePoolWithTag(ctx->ReportDescriptor, HI2C_POOL_TAG);
        ctx->ReportDescriptor = NULL;
    }
    if (ctx->InputBuffer != NULL) {
        ExFreePoolWithTag(ctx->InputBuffer, HI2C_POOL_TAG);
        ctx->InputBuffer = NULL;
    }

    return STATUS_SUCCESS;
}

static NTSTATUS
Hi2cEvtDeviceD0Entry(
    _In_ WDFDEVICE              Device,
    _In_ WDF_POWER_DEVICE_STATE PreviousState
    )
{
    PHI2C_DEVICE_CONTEXT ctx = Hi2cGetContext(Device);
    NTSTATUS             status;

    (VOID)Hi2cHidI2cSetPower(ctx, HIDI2C_POWER_ON);

    //
    // ALPS panels misbehave after
    // sleep unless reset again.  First start already reset in PrepareHardware.
    //
    if (PreviousState != WdfPowerDeviceD3Final &&
        ctx->HidDescriptor.wVendorID == HI2C_VENDOR_ID_ALPS) {
        Hi2cHidI2cResetOnResume(ctx);
    }

    //
    // The panel powers up in mouse mode; switch it to touchpad (PTP) mode and
    // reset the gesture state (no-op when not translating).
    //
    Hi2cPtpOnD0Entry(ctx);

    ctx->Started = TRUE;

    status = Hi2cStartPollThread(ctx);
    if (!NT_SUCCESS(status)) {
        ctx->Started = FALSE;
        return status;
    }

    return STATUS_SUCCESS;
}

static NTSTATUS
Hi2cEvtDeviceD0Exit(
    _In_ WDFDEVICE              Device,
    _In_ WDF_POWER_DEVICE_STATE TargetState
    )
{
    PHI2C_DEVICE_CONTEXT ctx = Hi2cGetContext(Device);

    ctx->Started = FALSE;

    Hi2cStopPollThread(ctx);

    if (TargetState != WdfPowerDeviceD0) {
        (VOID)Hi2cHidI2cSetPower(ctx, HIDI2C_POWER_SLEEP);
    }

    return STATUS_SUCCESS;
}

//
// Windows 7 Code 12 workaround.
//
// Win7's ACPI.sys predates ACPI 5.0 and cannot express the peripheral's
// I2cSerialBus / GpioInt descriptors as PnP resources, so the PNP0C50 node
// ends up with resource requirements that fail arbitration (Code 12).  This
// backend needs no PnP-assigned resources—it evaluates _CRS/ACRS itself and
// polls—so the resource IRPs are answered with "no resources" on the way
// down.  Same as the Cypress path's hook in driver.c, extended to the
// boot-config (QUERY_RESOURCES) and FILTER_RESOURCE_REQUIREMENTS IRPs so ACPI
// cannot reintroduce the untranslatable _CRS through either path.
//
static UCHAR g_Hi2cPnpMinorFunctions[] = {
    IRP_MN_QUERY_RESOURCES,
    IRP_MN_QUERY_RESOURCE_REQUIREMENTS,
    IRP_MN_FILTER_RESOURCE_REQUIREMENTS
};

static EVT_WDFDEVICE_WDM_IRP_PREPROCESS Hi2cPreprocessResourceIrp;

static NTSTATUS
Hi2cPreprocessResourceIrp(
    _In_    WDFDEVICE Device,
    _Inout_ PIRP      Irp
    )
{
    PIO_STACK_LOCATION irpSp = IoGetCurrentIrpStackLocation(Irp);

    switch (irpSp->MinorFunction) {

    case IRP_MN_QUERY_RESOURCES:
    case IRP_MN_QUERY_RESOURCE_REQUIREMENTS:
    case IRP_MN_FILTER_RESOURCE_REQUIREMENTS:
        Hi2cPrint("PnP minor 0x%02X intercepted - reporting no resources to avoid Code 12",
                  irpSp->MinorFunction);

        Irp->IoStatus.Information = (ULONG_PTR)NULL;
        Irp->IoStatus.Status      = STATUS_SUCCESS;
        IoCompleteRequest(Irp, IO_NO_INCREMENT);
        return STATUS_SUCCESS;

    default:
        break;
    }

    IoSkipCurrentIrpStackLocation(Irp);
    return WdfDeviceWdmDispatchPreprocessedIrp(Device, Irp);
}

//
// Called by AeroHidEvtDeviceAdd (driver.c) for every non-Cypress panel.
//
NTSTATUS
AeroHidHidi2cDeviceAdd(
    _Inout_ PWDFDEVICE_INIT DeviceInit
    )
{
    NTSTATUS                     status;
    WDFDEVICE                    device;
    WDF_OBJECT_ATTRIBUTES        attributes;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpPower;
    WDF_IO_QUEUE_CONFIG          queueConfig;
    PHI2C_DEVICE_CONTEXT         ctx;

    PAGED_CODE();

    Hi2cPrint("DeviceAdd (generic HID-over-I2C)");

    //
    // KMDF lower filter beneath mshidkmdf: unhandled requests flow down to
    // ACPI.
    //
    WdfFdoInitSetFilter(DeviceInit);

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpPower);
    pnpPower.EvtDevicePrepareHardware = Hi2cEvtDevicePrepareHardware;
    pnpPower.EvtDeviceReleaseHardware = Hi2cEvtDeviceReleaseHardware;
    pnpPower.EvtDeviceD0Entry         = Hi2cEvtDeviceD0Entry;
    pnpPower.EvtDeviceD0Exit          = Hi2cEvtDeviceD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpPower);

    status = WdfDeviceInitAssignWdmIrpPreprocessCallback(
                 DeviceInit,
                 Hi2cPreprocessResourceIrp,
                 IRP_MJ_PNP,
                 g_Hi2cPnpMinorFunctions,
                 ARRAYSIZE(g_Hi2cPnpMinorFunctions));
    if (!NT_SUCCESS(status)) {
        Hi2cPrint("WdfDeviceInitAssignWdmIrpPreprocessCallback failed: 0x%08X", status);
        return status;
    }

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attributes, HI2C_DEVICE_CONTEXT);

    status = WdfDeviceCreate(&DeviceInit, &attributes, &device);
    if (!NT_SUCCESS(status)) {
        Hi2cPrint("WdfDeviceCreate failed: 0x%08X", status);
        return status;
    }

    ctx = Hi2cGetContext(device);
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Device = device;

    //
    // Default parallel queue for IOCTL_HID_* (IRP_MJ_INTERNAL_DEVICE_CONTROL).
    //
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchParallel);
    queueConfig.EvtIoInternalDeviceControl = Hi2cEvtInternalDeviceControl;

    status = WdfIoQueueCreate(device, &queueConfig,
                              WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        Hi2cPrint("WdfIoQueueCreate (default queue) failed: 0x%08X", status);
        return status;
    }

    //
    // Manual queue that parks pending IOCTL_HID_READ_REPORTs.  Not power
    // managed: HIDCLASS keeps reads pending across D0 transitions and the
    // worker thread gates delivery.
    //
    WDF_IO_QUEUE_CONFIG_INIT(&queueConfig, WdfIoQueueDispatchManual);
    queueConfig.PowerManaged = WdfFalse;
    status = WdfIoQueueCreate(device, &queueConfig,
                              WDF_NO_OBJECT_ATTRIBUTES, &ctx->ReadReportQueue);
    if (!NT_SUCCESS(status)) {
        Hi2cPrint("WdfIoQueueCreate (read-report queue) failed: 0x%08X", status);
        return status;
    }

    KeInitializeEvent(&ctx->WakeEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&ctx->StopEvent, NotificationEvent, FALSE);

    return STATUS_SUCCESS;
}
