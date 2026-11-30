#include "aero_hid.h"

static UCHAR g_PnpMinorFunctions[] = { IRP_MN_QUERY_RESOURCE_REQUIREMENTS };

// We have to intercept this, or 7 will constantly believe there's not enough resources
//
// Preprocessor callback for IRP_MN_QUERY_RESOURCE_REQUIREMENTS
//
// Eliminates Windows 7 Code 12 arbitration conflicts on ACPI child devices.
//
static NTSTATUS
AeroHidPreprocessQueryResourceRequirements(
    _In_    WDFDEVICE   Device,
    _Inout_ PIRP        Irp
    )
{
    PIO_STACK_LOCATION irpSp = IoGetCurrentIrpStackLocation(Irp);

    if (irpSp->MinorFunction == IRP_MN_QUERY_RESOURCE_REQUIREMENTS) {
        AeroHidPrint("IRP_MN_QUERY_RESOURCE_REQUIREMENTS intercepted - bypassing Win7 arbitration conflict");

        Irp->IoStatus.Information = (ULONG_PTR)NULL;
        Irp->IoStatus.Status      = STATUS_SUCCESS;
        IoCompleteRequest(Irp, IO_NO_INCREMENT);

        return STATUS_SUCCESS;
    }

    IoSkipCurrentIrpStackLocation(Irp);
    return WdfDeviceWdmDispatchPreprocessedIrp(Device, Irp);
}

//
// Power Management: Device Power-Up (D0)
//
static NTSTATUS
AeroHidEvtDeviceD0Entry(
    _In_ WDFDEVICE               Device,
    _In_ WDF_POWER_DEVICE_STATE  PreviousState
    )
{
    PAERO_HID_CONTEXT devContext = AeroHidGetContext(Device);
    UNREFERENCED_PARAMETER(PreviousState);

    AeroHidPrint("AeroHidEvtDeviceD0Entry: device entering D0");

    if (devContext->Backend && !devContext->HardwareReady) {
        (VOID)devContext->Backend->ProbeAndInit(devContext);
    }

    if (devContext->HardwareReady && devContext->PollTimer) {
        WdfTimerStart(devContext->PollTimer, WDF_REL_TIMEOUT_IN_MS(10));
    }

    return STATUS_SUCCESS;
}

//
// Power Management: Device Power-Down / Disable / Stop (Exit D0)
//
static NTSTATUS
AeroHidEvtDeviceD0Exit(
    _In_ WDFDEVICE               Device,
    _In_ WDF_POWER_DEVICE_STATE  TargetState
    )
{
    PAERO_HID_CONTEXT devContext = AeroHidGetContext(Device);
    UNREFERENCED_PARAMETER(TargetState);

    AeroHidPrint("AeroHidEvtDeviceD0Exit: device exiting D0");

    if (devContext->PollTimer) {
        WdfTimerStop(devContext->PollTimer, TRUE);
    }

    return STATUS_SUCCESS;
}

//
// Polling WorkItem executing at PASSIVE_LEVEL
//
static VOID
AeroHidPollWorkItem(
    _In_ WDFWORKITEM WorkItem
    )
{
    WDFDEVICE device = (WDFDEVICE)WdfWorkItemGetParentObject(WorkItem);
    PAERO_HID_CONTEXT devContext = AeroHidGetContext(device);

    if (devContext->Backend && devContext->Backend->Poll) {
        devContext->Backend->Poll(devContext);
    }
}

//
// Polling Timer callback executing every 10ms at DISPATCH_LEVEL
//
static VOID
AeroHidPollTimerFunc(
    _In_ WDFTIMER Timer
    )
{
    WDFDEVICE device = (WDFDEVICE)WdfTimerGetParentObject(Timer);
    PAERO_HID_CONTEXT devContext = AeroHidGetContext(device);

    if (devContext->HardwareReady && devContext->PollWorkItem) {
        WdfWorkItemEnqueue(devContext->PollWorkItem);
    }
}

//
// Check if we're a legacy Cypress Gen3 APA panel (HP Chromebook 14 G1, Acer C720, etc.)
//
static BOOLEAN
AeroHidIsCypressPanel(
    _In_ PWDFDEVICE_INIT DeviceInit
    )
{
    WCHAR hwIds[512];
    ULONG resultLen = 0;
    PWCHAR p;

    RtlZeroMemory(hwIds, sizeof(hwIds));
    if (!NT_SUCCESS(WdfFdoInitQueryProperty(DeviceInit,
                                            DevicePropertyHardwareID,
                                            sizeof(hwIds) - 2 * sizeof(WCHAR),
                                            hwIds,
                                            &resultLen))) {
        return TRUE;    // unknown: keep the original Cypress behavior
    }

    for (p = hwIds; *p != UNICODE_NULL; p += wcslen(p) + 1) {
        if (_wcsnicmp(p, L"ACPI\\CYAP", 9) == 0) {
            return TRUE;
        }
    }
    return FALSE;
}

//
// Device Add callback
//
static NTSTATUS
AeroHidEvtDeviceAdd(
    _In_    WDFDRIVER       Driver,
    _Inout_ PWDFDEVICE_INIT DeviceInit
    )
{
    NTSTATUS status;
    WDF_OBJECT_ATTRIBUTES attributes;
    WDFDEVICE device;
    PAERO_HID_CONTEXT devContext;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_IO_QUEUE_CONFIG queueConfig;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    WDF_WORKITEM_CONFIG workItemConfig;
    WDF_TIMER_CONFIG timerConfig;
    // The thing you send IOCTLs from your driver (in our case, AeroHID) to.
    DECLARE_CONST_UNICODE_STRING(aeroIoDeviceName, L"\\DosDevices\\AeroIO_I2C0");

    UNREFERENCED_PARAMETER(Driver);
    PAGED_CODE();

    AeroHidPrint("AeroHidEvtDeviceAdd called");

    //
    // Standard HID-over-I2C panels get the generic backend, which owns the
    // device from here on (backend_hidi2c.c).
    //
    if (!AeroHidIsCypressPanel(DeviceInit)) {
        return AeroHidHidi2cDeviceAdd(DeviceInit);
    }

    WdfFdoInitSetFilter(DeviceInit);

    //
    // Set PnP and Power callbacks for clean lifecycle and disable handling
    //
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDeviceD0Entry = AeroHidEvtDeviceD0Entry;
    pnpCallbacks.EvtDeviceD0Exit  = AeroHidEvtDeviceD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    //
    // Assign preprocessor callback ONLY for IRP_MN_QUERY_RESOURCE_REQUIREMENTS
    //
    status = WdfDeviceInitAssignWdmIrpPreprocessCallback(
        DeviceInit,
        AeroHidPreprocessQueryResourceRequirements,
        IRP_MJ_PNP,
        g_PnpMinorFunctions,
        ARRAYSIZE(g_PnpMinorFunctions));

    if (!NT_SUCCESS(status)) {
        AeroHidPrint("WdfDeviceInitAssignWdmIrpPreprocessCallback failed: 0x%08X", status);
        return status;
    }

    //
    // Create framework device object
    //
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attributes, AERO_HID_CONTEXT);
    status = WdfDeviceCreate(&DeviceInit, &attributes, &device);
    if (!NT_SUCCESS(status)) {
        AeroHidPrint("WdfDeviceCreate failed: 0x%08X", status);
        return status;
    }

    devContext = AeroHidGetContext(device);
    RtlZeroMemory(devContext, sizeof(AERO_HID_CONTEXT));
    devContext->Device = device;

    //
    // Default queue for internal HID IOCTLs from HIDCLASS
    //
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchParallel);
    queueConfig.EvtIoInternalDeviceControl = AeroHidEvtInternalDeviceControl;

    status = WdfIoQueueCreate(
        device,
        &queueConfig,
        WDF_NO_OBJECT_ATTRIBUTES,
        WDF_NO_HANDLE);

    if (!NT_SUCCESS(status)) {
        AeroHidPrint("WdfIoQueueCreate for internal queue failed: 0x%08X", status);
        return status;
    }

    //
    // Manual queue to hold pending IOCTL_HID_READ_REPORT requests
    //
    WDF_IO_QUEUE_CONFIG_INIT(&queueConfig, WdfIoQueueDispatchManual);
    queueConfig.PowerManaged = WdfFalse;

    status = WdfIoQueueCreate(
        device,
        &queueConfig,
        WDF_NO_OBJECT_ATTRIBUTES,
        &devContext->ReportQueue);

    if (!NT_SUCCESS(status)) {
        AeroHidPrint("WdfIoQueueCreate for ReportQueue failed: 0x%08X", status);
        return status;
    }

    //
    // Open AeroIO Host Controller remote I/O target
    //
    status = WdfIoTargetCreate(
        device,
        WDF_NO_OBJECT_ATTRIBUTES,
        &devContext->AeroIoTarget);

    if (!NT_SUCCESS(status)) {
        AeroHidPrint("WdfIoTargetCreate failed: 0x%08X", status);
        return status;
    }

    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(
        &openParams,
        &aeroIoDeviceName,
        STANDARD_RIGHTS_ALL);

    status = WdfIoTargetOpen(devContext->AeroIoTarget, &openParams);
    if (!NT_SUCCESS(status)) {
        AeroHidPrint("Failed to open AeroIO target \\DosDevices\\AeroIO_I2C0: 0x%08X", status);
        return status;
    }
    AeroHidPrint("Successfully opened AeroIO target: \\DosDevices\\AeroIO_I2C0");

    //
    // Setup reusable PASSIVE_LEVEL polling work item
    //
    WDF_WORKITEM_CONFIG_INIT(&workItemConfig, AeroHidPollWorkItem);
    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = device;

    status = WdfWorkItemCreate(&workItemConfig, &attributes, &devContext->PollWorkItem);
    if (!NT_SUCCESS(status)) {
        AeroHidPrint("WdfWorkItemCreate failed: 0x%08X", status);
        return status;
    }

    //
    // Setup 10ms periodic timer for polling
    //
    WDF_TIMER_CONFIG_INIT_PERIODIC(&timerConfig, AeroHidPollTimerFunc, 10);
    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = device;

    status = WdfTimerCreate(&timerConfig, &attributes, &devContext->PollTimer);
    if (!NT_SUCCESS(status)) {
        AeroHidPrint("WdfTimerCreate failed: 0x%08X", status);
        return status;
    }

    //
    // Attach backend (defaults to Cypress APA)
    //
    devContext->Backend = &g_CyapaBackend;
    status = devContext->Backend->ProbeAndInit(devContext);
    if (NT_SUCCESS(status)) {
        AeroHidPrint("Backend '%s' initialized. Polling will commence on D0Entry.", devContext->Backend->Name);
    } else {
        AeroHidPrint("Backend initialization warning/deferred: 0x%08X", status);
    }

    return STATUS_SUCCESS;
}

//
// Driver Entry Point
//
NTSTATUS
DriverEntry(
    _In_ PDRIVER_OBJECT  DriverObject,
    _In_ PUNICODE_STRING RegistryPath
    )
{
    NTSTATUS status;
    WDF_DRIVER_CONFIG config;

    AeroHidPrint("AeroHID DriverEntry \"It's Alive!\"");

    WDF_DRIVER_CONFIG_INIT(&config, AeroHidEvtDeviceAdd);

    status = WdfDriverCreate(
        DriverObject,
        RegistryPath,
        WDF_NO_OBJECT_ATTRIBUTES,
        &config,
        WDF_NO_HANDLE);

    if (!NT_SUCCESS(status)) {
        AeroHidPrint("WdfDriverCreate failed: 0x%08X", status);
    }

    return status;
}
