/*++

    hidi2c_transport.c

    I2C transport for the generic HID-over-I2C backend: the panel's
    connection comes from its ACPI I2cSerialBus resource, and the bytes move
    through an AeroIO I2C host controller (IOCTL_AEROIO_I2C_EXECUTE).

    Resource discovery: the peripheral's
    I2cSerialBus (type 0x8E, I2C = subtype 1) descriptor carries the
    connection speed, slave address and 10-bit flag.  "ACRS" is evaluated
    first (AMD Win7-era BIOSes keep the real I2cSerialBus there), then the
    standard "_CRS".

    Controller choice: AeroIO publishes GUID_DEVINTERFACE_AEROIO_I2C on every
    controller it drives (Intel LPSS and AMD alike).  Win7's ACPI cannot tell
    us which one the panel's ResourceSource names, so we ask each controller
    for the panel's HID descriptor and keep the one where a valid descriptor
    comes back.

--*/

#include "hidi2c.h"
#include <acpiioct.h>

#ifdef ALLOC_PRAGMA
#pragma alloc_text(PAGE, Hi2cTransportOpen)
#pragma alloc_text(PAGE, Hi2cTransportClose)
#endif

//
// AeroIO I2C controller interface, {7B362F81-9F31-4B6A-9143-69055810CA31}
// (AeroIO ioctl.h, GUID_DEVINTERFACE_AEROIO_I2C).
//
static const GUID Hi2cAeroIoInterfaceGuid =
    { 0x7b362f81, 0x9f31, 0x4b6a, { 0x91, 0x43, 0x69, 0x05, 0x58, 0x10, 0xca, 0x31 } };

//
// AeroIO may start after us at boot: wait this long for its first interface.
//
#define HI2C_CONTROLLER_WAIT_MS      5000
#define HI2C_CONTROLLER_RETRY_MS     250

//
// ACPI resource tags we care about.
//
#define ACPI_SERIAL_BUS_DESCRIPTOR   0x8E
#define ACPI_SERIAL_BUS_TYPE_I2C     0x01
#define ACPI_END_TAG                 0x79

//
// Layout of the I2C serial-bus connection descriptor (ACPI 5.0 6.4.3.8.2.1).
//
#include <pshpack1.h>
typedef struct _ACPI_I2C_SERIALBUS {
    UCHAR  Tag;               // 0x8E
    USHORT Length;            // bytes following Tag+Length
    UCHAR  RevisionId;
    UCHAR  ResourceSourceIndex;
    UCHAR  SerialBusType;     // 0x01 = I2C
    UCHAR  Flags;
    USHORT TypeSpecificFlags; // bit0 = 10-bit address mode
    UCHAR  TypeSpecificRevId;
    USHORT TypeDataLength;
    ULONG  ConnectionSpeed;   // Hz
    USHORT SlaveAddress;
    // followed by vendor data then the ResourceSource (controller path) string
} ACPI_I2C_SERIALBUS, *PACPI_I2C_SERIALBUS;
#include <poppack.h>

//
// Evaluate an ACPI method that returns a resource buffer on the device below
// us (the PNP0C50 PDO).  Caller frees *Output with ExFreePoolWithTag.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Hi2cEvalAcpiBuffer(
    _In_  PHI2C_DEVICE_CONTEXT Ctx,
    _In_  ULONG                MethodNameAscii,
    _Out_ PACPI_EVAL_OUTPUT_BUFFER *Output
    )
{
    NTSTATUS                   status;
    WDF_MEMORY_DESCRIPTOR      inDesc, outDesc;
    ACPI_EVAL_INPUT_BUFFER     input;
    PACPI_EVAL_OUTPUT_BUFFER   output;
    ULONG                      outLen = 4096;
    WDF_REQUEST_SEND_OPTIONS   options;

    PAGED_CODE();

    *Output = NULL;

    output = (PACPI_EVAL_OUTPUT_BUFFER)
             ExAllocatePoolWithTag(NonPagedPool, outLen, HI2C_POOL_TAG);
    if (output == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    RtlZeroMemory(&input, sizeof(input));
    input.Signature = ACPI_EVAL_INPUT_BUFFER_SIGNATURE;
    *(PULONG)input.MethodName = MethodNameAscii;

    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &input, sizeof(input));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, output, outLen);
    WDF_REQUEST_SEND_OPTIONS_INIT(&options, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&options, HI2C_I2C_TIMEOUT);

    status = WdfIoTargetSendIoctlSynchronously(WdfDeviceGetIoTarget(Ctx->Device),
                                               NULL, IOCTL_ACPI_EVAL_METHOD,
                                               &inDesc, &outDesc,
                                               &options, NULL);
    if (!NT_SUCCESS(status)) {
        ExFreePoolWithTag(output, HI2C_POOL_TAG);
        return status;
    }

    if (output->Signature != ACPI_EVAL_OUTPUT_BUFFER_SIGNATURE ||
        output->Count == 0) {
        ExFreePoolWithTag(output, HI2C_POOL_TAG);
        return STATUS_ACPI_INVALID_DATA;
    }

    *Output = output;
    return STATUS_SUCCESS;
}

//
// Walk a _CRS/ACRS resource buffer for the first I2cSerialBus descriptor.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Hi2cParseI2cResource(
    _In_ PHI2C_DEVICE_CONTEXT     Ctx,
    _In_ PACPI_EVAL_OUTPUT_BUFFER Output
    )
{
    PACPI_METHOD_ARGUMENT arg;
    PUCHAR                p, end;

    PAGED_CODE();

    arg = &Output->Argument[0];
    if (arg->Type != ACPI_METHOD_ARGUMENT_BUFFER || arg->DataLength < 4) {
        return STATUS_ACPI_INVALID_DATA;
    }

    p   = (PUCHAR)arg->Data;
    end = p + arg->DataLength;

    while (p + 3 <= end) {
        UCHAR  tag = p[0];
        USHORT len;

        if (tag == ACPI_END_TAG) {
            break;
        }

        if (tag & 0x80) {
            //
            // Large item: 2-byte length follows the tag.
            //
            len = (USHORT)(p[1] | (p[2] << 8));
            if (p + 3 + len > end) {
                break;
            }

            if (tag == ACPI_SERIAL_BUS_DESCRIPTOR) {
                PACPI_I2C_SERIALBUS sb = (PACPI_I2C_SERIALBUS)p;

                if ((PUCHAR)sb + sizeof(ACPI_I2C_SERIALBUS) <= end &&
                    sb->SerialBusType == ACPI_SERIAL_BUS_TYPE_I2C) {

                    Ctx->ConnectionSpeed  = sb->ConnectionSpeed;
                    Ctx->SlaveAddress     = sb->SlaveAddress;
                    Ctx->AddressMode10Bit = (BOOLEAN)(sb->TypeSpecificFlags & 0x1);
                    return STATUS_SUCCESS;
                }
            }
            p += 3 + len;
        } else {
            //
            // Small item: low 3 bits are the length.
            //
            p += 1 + (tag & 0x07);
        }
    }

    return STATUS_NOT_FOUND;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Hi2cReadConnection(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    static const char * const methodNames[2] = { "ACRS", "_CRS" };
    PACPI_EVAL_OUTPUT_BUFFER  out;
    NTSTATUS                  status;
    ULONG                     i;

    PAGED_CODE();

    for (i = 0; i < ARRAYSIZE(methodNames); i++) {

        //
        // Built bytewise so the wire order reads "ACRS"/"_CRS".
        //
        const char *m = methodNames[i];
        ULONG name = (ULONG)(UCHAR)m[0]        | ((ULONG)(UCHAR)m[1] << 8) |
                     ((ULONG)(UCHAR)m[2] << 16) | ((ULONG)(UCHAR)m[3] << 24);

        status = Hi2cEvalAcpiBuffer(Ctx, name, &out);
        if (!NT_SUCCESS(status)) {
            Hi2cPrint("%s: evaluation failed: 0x%08X", m, status);
            continue;
        }

        status = Hi2cParseI2cResource(Ctx, out);
        ExFreePoolWithTag(out, HI2C_POOL_TAG);

        if (NT_SUCCESS(status)) {
            Hi2cPrint("%s: I2C addr 0x%02X, %lu Hz, %s-bit",
                      m, Ctx->SlaveAddress, Ctx->ConnectionSpeed,
                      Ctx->AddressMode10Bit ? "10" : "7");
            return STATUS_SUCCESS;
        }
        Hi2cPrint("%s: no I2cSerialBus descriptor found", m);
    }

    return STATUS_NOT_FOUND;
}

//
// Open a remote I/O target on one AeroIO controller interface.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Hi2cOpenTarget(
    _In_  PHI2C_DEVICE_CONTEXT Ctx,
    _In_  PCWSTR               Link,
    _Out_ WDFIOTARGET         *Target
    )
{
    NTSTATUS                  status;
    UNICODE_STRING            linkName;
    WDF_OBJECT_ATTRIBUTES     attributes;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    WDFIOTARGET               target;

    *Target = NULL;

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = Ctx->Device;
    status = WdfIoTargetCreate(Ctx->Device, &attributes, &target);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    RtlInitUnicodeString(&linkName, Link);
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, &linkName,
                                                GENERIC_READ | GENERIC_WRITE);
    status = WdfIoTargetOpen(target, &openParams);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(target);
        return status;
    }

    *Target = target;
    return STATUS_SUCCESS;
}

//
// Does the panel answer on Ctx->I2cTarget?  Reads the 30-byte HID descriptor
// from the _DSM register and checks its length and version fields.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
static BOOLEAN
Hi2cProbePanel(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    UCHAR             reg[2];
    HIDI2C_DESCRIPTOR desc;
    NTSTATUS          status;

    reg[0] = (UCHAR)(Ctx->HidDescRegister & 0xFF);
    reg[1] = (UCHAR)(Ctx->HidDescRegister >> 8);
    RtlZeroMemory(&desc, sizeof(desc));

    status = Hi2cI2cWriteRead(Ctx, reg, sizeof(reg), &desc, sizeof(desc));
    if (!NT_SUCCESS(status)) {
        Hi2cPrint("  probe: no answer (0x%08X)", status);
        return FALSE;
    }

    Hi2cPrint("  probe: wHIDDescLength %u, bcdVersion 0x%04X",
              desc.wHIDDescLength, desc.bcdVersion);

    return (BOOLEAN)(desc.wHIDDescLength == sizeof(HIDI2C_DESCRIPTOR) &&
                     desc.bcdVersion == 0x0100);
}

//
// Find the AeroIO controller the panel sits on and keep a target open on it.
// Needs Ctx->HidDescRegister (ACPI _DSM) for the probe.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Hi2cOpenController(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    NTSTATUS      status;
    PWSTR         symLinks = NULL;
    PWSTR         link;
    PWSTR         firstOpened = NULL;
    ULONG         waitedMs = 0;
    LARGE_INTEGER delay;

    PAGED_CODE();

    //
    // AeroIO is demand-start like us; at boot its controllers may still be
    // starting.  Give them a moment before giving up.
    //
    for (;;) {
        status = IoGetDeviceInterfaces((LPGUID)&Hi2cAeroIoInterfaceGuid,
                                       NULL, 0, &symLinks);
        if (NT_SUCCESS(status) && symLinks != NULL && symLinks[0] != UNICODE_NULL) {
            break;
        }
        if (symLinks != NULL) {
            ExFreePool(symLinks);
            symLinks = NULL;
        }
        if (waitedMs >= HI2C_CONTROLLER_WAIT_MS) {
            Hi2cPrint("No AeroIO I2C controller found (0x%08X)", status);
            return STATUS_DEVICE_DOES_NOT_EXIST;
        }
        delay.QuadPart = WDF_REL_TIMEOUT_IN_MS(HI2C_CONTROLLER_RETRY_MS);
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
        waitedMs += HI2C_CONTROLLER_RETRY_MS;
    }

    for (link = symLinks; *link != UNICODE_NULL; link += wcslen(link) + 1) {

        WDFIOTARGET target;

        Hi2cPrint("AeroIO controller %ws", link);

        if (!NT_SUCCESS(Hi2cOpenTarget(Ctx, link, &target))) {
            Hi2cPrint("  open failed");
            continue;
        }
        if (firstOpened == NULL) {
            firstOpened = link;
        }

        Ctx->I2cTarget = target;
        if (Hi2cProbePanel(Ctx)) {
            Hi2cPrint("  panel found on this controller");
            ExFreePool(symLinks);
            return STATUS_SUCCESS;
        }

        WdfIoTargetClose(target);
        WdfObjectDelete(target);
        Ctx->I2cTarget = NULL;
    }

    //
    // Nobody answered (panel still powering up?).  Fall back to the first
    // controller that opened; the HIDI2C start sequence reports the error if
    // the panel really is not there.
    //
    status = STATUS_DEVICE_DOES_NOT_EXIST;
    if (firstOpened != NULL) {
        Hi2cPrint("No controller answered the probe; using %ws", firstOpened);
        status = Hi2cOpenTarget(Ctx, firstOpened, &Ctx->I2cTarget);
    }

    ExFreePool(symLinks);
    return status;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS
Hi2cTransportOpen(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    NTSTATUS status;

    PAGED_CODE();

    status = Hi2cReadConnection(Ctx);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    return Hi2cOpenController(Ctx);
}

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID
Hi2cTransportClose(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    PAGED_CODE();

    if (Ctx->I2cTarget != NULL) {
        WdfIoTargetClose(Ctx->I2cTarget);
        WdfObjectDelete(Ctx->I2cTarget);
        Ctx->I2cTarget = NULL;
    }
}

//
// A write, a read, or a write-then-read (repeated start) as one AeroIO
// transaction.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS
Hi2cI2cWriteRead(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_reads_bytes_opt_(WriteLength) PVOID WriteBuf,
    _In_ ULONG WriteLength,
    _Out_writes_bytes_opt_(ReadLength) PVOID ReadBuf,
    _In_ ULONG ReadLength
    )
{
    NTSTATUS                 status;
    PAEROIO_I2C_TRANSACTION  txn;
    ULONG                    inSize;
    WDF_MEMORY_DESCRIPTOR    inDesc, outDesc;
    WDF_REQUEST_SEND_OPTIONS options;
    ULONG_PTR                bytesRead = 0;

    if (Ctx->I2cTarget == NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    if ((WriteLength == 0 && ReadLength == 0) ||
        (WriteLength != 0 && WriteBuf == NULL) ||
        (ReadLength != 0 && ReadBuf == NULL) ||
        WriteLength > 0x10000 || ReadLength > 0x10000) {
        return STATUS_INVALID_PARAMETER;
    }

    inSize = sizeof(AEROIO_I2C_TRANSACTION) + WriteLength;
    txn = (PAEROIO_I2C_TRANSACTION)ExAllocatePoolWithTag(NonPagedPool, inSize,
                                                         HI2C_POOL_TAG);
    if (txn == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    txn->SlaveAddress = Ctx->SlaveAddress;
    txn->Flags        = Ctx->AddressMode10Bit ? AEROIO_I2C_FLAG_10BIT : 0;
    txn->SpeedKhz     = (Ctx->ConnectionSpeed != 0 && Ctx->ConnectionSpeed <= 100000)
                        ? 100 : 400;
    txn->WriteLength  = WriteLength;
    txn->ReadLength   = ReadLength;
    txn->TimeoutMs    = 0;      // AeroIO default
    if (WriteLength != 0) {
        RtlCopyMemory(txn + 1, WriteBuf, WriteLength);
    }

    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, txn, inSize);
    if (ReadLength != 0) {
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, ReadBuf, ReadLength);
    }
    WDF_REQUEST_SEND_OPTIONS_INIT(&options, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&options, HI2C_I2C_TIMEOUT);

    status = WdfIoTargetSendIoctlSynchronously(Ctx->I2cTarget, NULL,
                                               IOCTL_AEROIO_I2C_EXECUTE,
                                               &inDesc,
                                               ReadLength != 0 ? &outDesc : NULL,
                                               &options, &bytesRead);

    ExFreePoolWithTag(txn, HI2C_POOL_TAG);

    if (NT_SUCCESS(status) && ReadLength != 0 && bytesRead != ReadLength) {
        status = STATUS_DEVICE_DATA_ERROR;
    }
    return status;
}
