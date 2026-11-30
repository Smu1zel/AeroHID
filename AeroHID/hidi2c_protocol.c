/*++

    hidi2c_protocol.c

    HID-over-I2C protocol on top of AeroIO's I2C transport.

--*/

#include <ntddk.h>
#include <wdf.h>
#include <hidport.h>

//
// Single definition site for HIDI2C_DSM_GUID (hidi2c_spec.h).
//
#include <initguid.h>
#include "hidi2c_spec.h"

#include "hidi2c.h"
#include <acpiioct.h>

#ifdef ALLOC_PRAGMA
#pragma alloc_text(PAGE, Hi2cHidI2cGetDescriptorRegister)
#pragma alloc_text(PAGE, Hi2cHidI2cStart)
#pragma alloc_text(PAGE, Hi2cHidI2cResetOnResume)
#pragma alloc_text(PAGE, Hi2cHidI2cReset)
#pragma alloc_text(PAGE, Hi2cHidI2cSetPower)
#endif

//
// _DSM evaluation to obtain the HID descriptor register.  The ACPI complex
// input buffer carries four arguments: the HIDI2C UUID (buffer), revision
// (integer), function index (integer) and an empty package.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS
Hi2cHidI2cGetDescriptorRegister(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    NTSTATUS                        status;
    WDFIOTARGET                     acpiTarget;
    WDF_MEMORY_DESCRIPTOR           inDesc, outDesc;
    WDF_REQUEST_SEND_OPTIONS        options;
    PACPI_EVAL_INPUT_BUFFER_COMPLEX input;
    PACPI_EVAL_OUTPUT_BUFFER        output;
    PACPI_METHOD_ARGUMENT           arg;
    ULONG                           inLen, outLen = 256;
    PUCHAR                          p;

    PAGED_CODE();

    acpiTarget = WdfDeviceGetIoTarget(Ctx->Device);

    //
    // Build: _DSM(Buffer(UUID,16), Integer(rev), Integer(func), Package(){}).
    // ACPI_METHOD_ARGUMENT entries are packed; size them generously.
    //
    inLen = sizeof(ACPI_EVAL_INPUT_BUFFER_COMPLEX) + 64;
    input = (PACPI_EVAL_INPUT_BUFFER_COMPLEX)
            ExAllocatePoolWithTag(NonPagedPool, inLen, HI2C_POOL_TAG);
    if (input == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlZeroMemory(input, inLen);

    input->Signature = ACPI_EVAL_INPUT_BUFFER_COMPLEX_SIGNATURE;
    *(PULONG)input->MethodName = ('_') | ('D' << 8) | ('S' << 16) | ((ULONG)'M' << 24);
    input->ArgumentCount = 4;

    arg = input->Argument;

    // Arg0: UUID buffer (16 bytes).
    ACPI_METHOD_SET_ARGUMENT_BUFFER(arg, (PVOID)&HIDI2C_DSM_GUID, sizeof(GUID));
    arg = ACPI_METHOD_NEXT_ARGUMENT(arg);

    // Arg1: revision.
    ACPI_METHOD_SET_ARGUMENT_INTEGER(arg, HIDI2C_DSM_REVISION);
    arg = ACPI_METHOD_NEXT_ARGUMENT(arg);

    // Arg2: function index.
    ACPI_METHOD_SET_ARGUMENT_INTEGER(arg, HIDI2C_DSM_FUNC_HIDREG);
    arg = ACPI_METHOD_NEXT_ARGUMENT(arg);

    // Arg3: empty package (encoded as a zero-length package argument).
    arg->Type       = ACPI_METHOD_ARGUMENT_PACKAGE;
    arg->DataLength = 0;

    input->Size = (ULONG)((PUCHAR)ACPI_METHOD_NEXT_ARGUMENT(arg) - (PUCHAR)input);

    output = (PACPI_EVAL_OUTPUT_BUFFER)
             ExAllocatePoolWithTag(NonPagedPool, outLen, HI2C_POOL_TAG);
    if (output == NULL) {
        ExFreePoolWithTag(input, HI2C_POOL_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, input, input->Size);
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, output, outLen);
    WDF_REQUEST_SEND_OPTIONS_INIT(&options, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&options, HI2C_I2C_TIMEOUT);

    status = WdfIoTargetSendIoctlSynchronously(acpiTarget, NULL,
                                               IOCTL_ACPI_EVAL_METHOD,
                                               &inDesc, &outDesc,
                                               &options, NULL);
    if (!NT_SUCCESS(status)) {
        goto done;
    }

    if (output->Signature != ACPI_EVAL_OUTPUT_BUFFER_SIGNATURE ||
        output->Count == 0) {
        status = STATUS_ACPI_INVALID_DATA;
        goto done;
    }

    arg = &output->Argument[0];
    if (arg->Type == ACPI_METHOD_ARGUMENT_INTEGER) {
        Ctx->HidDescRegister = (USHORT)arg->Argument;
        status = STATUS_SUCCESS;
    } else if (arg->Type == ACPI_METHOD_ARGUMENT_BUFFER && arg->DataLength >= 2) {
        p = (PUCHAR)arg->Data;
        Ctx->HidDescRegister = (USHORT)(p[0] | (p[1] << 8));
        status = STATUS_SUCCESS;
    } else {
        status = STATUS_ACPI_INVALID_DATA;
    }

done:
    ExFreePoolWithTag(output, HI2C_POOL_TAG);
    ExFreePoolWithTag(input, HI2C_POOL_TAG);
    return status;
}

//
// Issue a HIDI2C command through the command register.  Framing follows the
// HID-over-I2C spec exactly
//
//   plain command (RESET, SET_POWER):
//       [cmdReg LE][command bytes]
//   GET_REPORT (DataRead != NULL):
//       write [cmdReg LE][command bytes][dataReg LE], then read the response;
//       the response starts with a 2-byte total length the caller strips.
//   SET_REPORT (DataWrite != NULL):
//       [cmdReg LE][command bytes][dataReg LE][len LE][report bytes]
//       where len = 2 + DataWriteLen (covers the length field + the report,
//       and the report's first byte is the report id for numbered reports).
//
// "command bytes" = [ (reportType<<4)|reportId , opcode ] for id < 0x0F, or
// [ (reportType<<4)|0x0F , opcode , reportId ] for id >= 0x0F.
//
// All buffers are non-paged.
//
_IRQL_requires_max_(DISPATCH_LEVEL)
static NTSTATUS
Hi2cHidI2cCommand(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ UCHAR Opcode,
    _In_ UCHAR ReportType,
    _In_ UCHAR ReportId,
    _In_reads_bytes_opt_(DataWriteLen) PVOID DataWrite,
    _In_ ULONG DataWriteLen,
    _Out_writes_bytes_opt_(DataReadLen) PVOID DataRead,
    _In_ ULONG DataReadLen
    )
{
    NTSTATUS status;
    UCHAR    cmd[3];
    ULONG    cmdLen = 0;
    USHORT   cmdReg  = Ctx->HidDescriptor.wCommandRegister;
    USHORT   dataReg = Ctx->HidDescriptor.wDataRegister;
    BOOLEAN  appendDataReg = (BOOLEAN)(DataWriteLen != 0 || DataReadLen != 0);
    PUCHAR   payload;
    PUCHAR   p;
    ULONG    payloadMax;

    if (ReportId >= 0x0F) {
        cmd[cmdLen++] = (UCHAR)((ReportType << 4) | 0x0F);
        cmd[cmdLen++] = Opcode;
        cmd[cmdLen++] = ReportId;
    } else {
        cmd[cmdLen++] = (UCHAR)((ReportType << 4) | (ReportId & 0x0F));
        cmd[cmdLen++] = Opcode;
    }

    payloadMax = 2 + cmdLen
               + (appendDataReg ? 2 : 0)
               + (DataWriteLen ? (2 + DataWriteLen) : 0);

    payload = (PUCHAR)ExAllocatePoolWithTag(NonPagedPool, payloadMax, HI2C_POOL_TAG);
    if (payload == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    p = payload;

    // Command register (always first).
    *p++ = (UCHAR)(cmdReg & 0xFF);
    *p++ = (UCHAR)(cmdReg >> 8);

    // The command itself.
    RtlCopyMemory(p, cmd, cmdLen);
    p += cmdLen;

    // Data register, for both GET and SET.
    if (appendDataReg) {
        *p++ = (UCHAR)(dataReg & 0xFF);
        *p++ = (UCHAR)(dataReg >> 8);
    }

    // SET payload: 2-byte total length then the report bytes.
    if (DataWriteLen != 0) {
        USHORT total = (USHORT)(2 + DataWriteLen);
        *p++ = (UCHAR)(total & 0xFF);
        *p++ = (UCHAR)(total >> 8);
        RtlCopyMemory(p, DataWrite, DataWriteLen);
        p += DataWriteLen;
    }

    if (DataReadLen != 0) {
        status = Hi2cI2cWriteRead(Ctx, payload, (ULONG)(p - payload),
                                   DataRead, DataReadLen);
    } else {
        status = Hi2cI2cWrite(Ctx, payload, (ULONG)(p - payload));
    }

    ExFreePoolWithTag(payload, HI2C_POOL_TAG);
    return status;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS
Hi2cHidI2cReset(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    PAGED_CODE();
    //
    // Primitive: send the RESET command only.  The caller (Hi2cHidI2cStart)
    // handles the power sequencing and waits for the zero-length reset-complete
    // report via Hi2cHidI2cWaitResetComplete.
    //
    return Hi2cHidI2cCommand(Ctx, HIDI2C_OPCODE_RESET, 0, 0,
                              NULL, 0, NULL, 0);
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Hi2cStallMs(
    _In_ ULONG Ms
    );

_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS
Hi2cHidI2cSetPower(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ UCHAR PowerState
    )
{
    NTSTATUS status;
    UCHAR    dummy;
    ULONG    attempt;

    PAGED_CODE();

    if (PowerState == HIDI2C_POWER_ON) {
        //
        // Some panels need a bus transaction to
        // wake from deep sleep (STM: 400 us after the first clock edge), so
        // probe the address once and give it a moment.  The result is ignored.
        //
        (VOID)Hi2cI2cRead(Ctx, &dummy, 1);
        Hi2cStallMs(1);
    }

    //
    // SET_POWER encodes the power state in the low nibble of the first command
    // byte (report-type/id field); no data register involved.  A panel that is
    // still waking may NAK the first try.
    //
    for (attempt = 0; ; attempt++) {
        status = Hi2cHidI2cCommand(Ctx, HIDI2C_OPCODE_SET_POWER, 0, PowerState,
                                    NULL, 0, NULL, 0);
        if (NT_SUCCESS(status) || attempt >= 2) {
            break;
        }
        Hi2cStallMs(5);
    }

    //
    // Linux (and Windows' hidi2c, per Goodix): wait 60 ms after PWR_ON;
    // several panels drop commands sent sooner.
    //
    if (NT_SUCCESS(status) && PowerState == HIDI2C_POWER_ON) {
        Hi2cStallMs(60);
    }
    return status;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS
Hi2cHidI2cGetReport(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ UCHAR ReportType,
    _In_ UCHAR ReportId,
    _Out_writes_bytes_(BufLen) PVOID Buf,
    _In_ ULONG BufLen,
    _Out_ PULONG BytesReturned
    )
{
    NTSTATUS status;
    PUCHAR   raw;
    ULONG    rawLen = BufLen + 2;   // room for the 2-byte length prefix
    USHORT   reported;

    *BytesReturned = 0;

    raw = (PUCHAR)ExAllocatePoolWithTag(NonPagedPool, rawLen, HI2C_POOL_TAG);
    if (raw == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlZeroMemory(raw, rawLen);

    status = Hi2cHidI2cCommand(Ctx, HIDI2C_OPCODE_GET_REPORT,
                                ReportType, ReportId,
                                NULL, 0, raw, rawLen);
    if (!NT_SUCCESS(status)) {
        ExFreePoolWithTag(raw, HI2C_POOL_TAG);
        return status;
    }

    reported = (USHORT)(raw[0] | (raw[1] << 8));
    if (reported <= 2) {
        //
        // Empty report response (count <= the 2-byte length prefix) is valid;
        // return success with zero bytes, as the spec / Linux do.
        //
        ExFreePoolWithTag(raw, HI2C_POOL_TAG);
        return STATUS_SUCCESS;
    }
    reported -= 2; // strip length prefix
    if (reported > BufLen) {
        reported = (USHORT)BufLen;
    }

    RtlCopyMemory(Buf, raw + 2, reported);
    *BytesReturned = reported;

    ExFreePoolWithTag(raw, HI2C_POOL_TAG);
    return STATUS_SUCCESS;
}

_IRQL_requires_max_(DISPATCH_LEVEL)
NTSTATUS
Hi2cHidI2cSetReport(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ UCHAR ReportType,
    _In_ UCHAR ReportId,
    _In_reads_bytes_(BufLen) PVOID Buf,
    _In_ ULONG BufLen
    )
{
    USHORT outReg = Ctx->HidDescriptor.wOutputRegister;

    //
    // Output reports go to the output register when the panel has one
    //
    if (ReportType == HIDI2C_REPORT_TYPE_OUTPUT && outReg != 0) {
        NTSTATUS status;
        PUCHAR   p = (PUCHAR)ExAllocatePoolWithTag(NonPagedPool, BufLen + 4, HI2C_POOL_TAG);
        USHORT   total = (USHORT)(BufLen + 2);

        if (p == NULL) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        p[0] = (UCHAR)(outReg & 0xFF);
        p[1] = (UCHAR)(outReg >> 8);
        p[2] = (UCHAR)(total & 0xFF);
        p[3] = (UCHAR)(total >> 8);
        RtlCopyMemory(p + 4, Buf, BufLen);
        status = Hi2cI2cWrite(Ctx, p, BufLen + 4);
        ExFreePoolWithTag(p, HI2C_POOL_TAG);
        return status;
    }

    return Hi2cHidI2cCommand(Ctx, HIDI2C_OPCODE_SET_REPORT,
                              ReportType, ReportId,
                              Buf, BufLen, NULL, 0);
}

//
// Relative sleep at PASSIVE_LEVEL.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Hi2cStallMs(
    _In_ ULONG Ms
    )
{
    LARGE_INTEGER delay;
    delay.QuadPart = -(LONGLONG)Ms * 10000; // relative, 100ns units
    KeDelayExecutionThread(KernelMode, FALSE, &delay);
}

//
// After a RESET the device reports completion by raising its interrupt and
// returning a zero-length input report.  Poll the input register for that
// sentinel, up to ~1s.  Best-effort: a NAK while the device is still resetting
// just reads as a failure and we keep polling.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Hi2cHidI2cWaitResetComplete(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    ULONG waited;

    //
    // Without the interrupt we cannot tell "still resetting" from "idle", and
    // some panels answer 0 straight away.  Give the reset 100 ms first
    // (OpenBSD ihidev_reset).
    //
    Hi2cStallMs(100);

    for (waited = 100; waited < 1000; waited += 10) {
        NTSTATUS s = Hi2cI2cRead(Ctx, Ctx->InputBuffer, Ctx->InputBufferLength);
        if (NT_SUCCESS(s)) {
            USHORT reported = (USHORT)(Ctx->InputBuffer[0] |
                                       (Ctx->InputBuffer[1] << 8));
            if (reported == 0) {
                return STATUS_SUCCESS; // reset complete
            }
        }
        Hi2cStallMs(10);
    }

    return STATUS_IO_TIMEOUT;
}

//
// Read the HID descriptor, run the power/reset handshake and cache the report
// descriptor.  Order follows the HID-over-I2C spec's
// i2c_hid_start_hwreset / i2c_hid_finish_hwreset.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS
Hi2cHidI2cStart(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    NTSTATUS status;
    UCHAR    reg[2];
    ULONG    attempt;

    PAGED_CODE();

    //
    // 1. Read the 30-byte HID descriptor from the descriptor register.  A
    //    panel in deep sleep may NAK the first transfers.
    //
    reg[0] = (UCHAR)(Ctx->HidDescRegister & 0xFF);
    reg[1] = (UCHAR)(Ctx->HidDescRegister >> 8);

    for (attempt = 0; ; attempt++) {
        status = Hi2cI2cWriteRead(Ctx, reg, sizeof(reg),
                                   &Ctx->HidDescriptor, sizeof(Ctx->HidDescriptor));
        if (NT_SUCCESS(status) || attempt >= 2) {
            break;
        }
        Hi2cStallMs(10);
    }
    if (!NT_SUCCESS(status)) {
        Hi2cPrint("HID descriptor read @0x%04X failed: 0x%08X", Ctx->HidDescRegister, status);
        return status;
    }

    Hi2cPrint("HID desc @0x%04X: len %u, bcd %04X, rptDesc %u@0x%04X, in 0x%04X max %u, cmd 0x%04X, data 0x%04X",
               Ctx->HidDescRegister,
               Ctx->HidDescriptor.wHIDDescLength, Ctx->HidDescriptor.bcdVersion,
               Ctx->HidDescriptor.wReportDescLength, Ctx->HidDescriptor.wReportDescRegister,
               Ctx->HidDescriptor.wInputRegister, Ctx->HidDescriptor.wMaxInputLength,
               Ctx->HidDescriptor.wCommandRegister, Ctx->HidDescriptor.wDataRegister);

    if (Ctx->HidDescriptor.wHIDDescLength != sizeof(HIDI2C_DESCRIPTOR) ||
        Ctx->HidDescriptor.wReportDescLength == 0) {
        return STATUS_DEVICE_DATA_ERROR;
    }

    //
    // 2. Allocate the input scratch buffer (wMaxInputLength); it is needed for
    //    the reset-complete handshake below.
    //
    Ctx->InputBufferLength = Ctx->HidDescriptor.wMaxInputLength;
    if (Ctx->InputBufferLength < 2) {
        Ctx->InputBufferLength = 2;
    }
    Ctx->InputBuffer =
        (PUCHAR)ExAllocatePoolWithTag(NonPagedPool,
                                      Ctx->InputBufferLength, HI2C_POOL_TAG);
    if (Ctx->InputBuffer == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    //
    // 3. Power-on + reset handshake:
    //      PWR_ON (+60ms) -> RESET -> wait reset-complete -> PWR_ON (+60ms).
    //
    status = Hi2cHidI2cSetPower(Ctx, HIDI2C_POWER_ON);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = Hi2cHidI2cReset(Ctx);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    (VOID)Hi2cHidI2cWaitResetComplete(Ctx); // best-effort; continue on timeout

    status = Hi2cHidI2cSetPower(Ctx, HIDI2C_POWER_ON);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    //
    // 4. Fetch and cache the report descriptor (device is now operational).
    //
    Ctx->ReportDescriptorLength = Ctx->HidDescriptor.wReportDescLength;
    Ctx->ReportDescriptor =
        (PUCHAR)ExAllocatePoolWithTag(NonPagedPool,
                                      Ctx->ReportDescriptorLength,
                                      HI2C_POOL_TAG);
    if (Ctx->ReportDescriptor == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    reg[0] = (UCHAR)(Ctx->HidDescriptor.wReportDescRegister & 0xFF);
    reg[1] = (UCHAR)(Ctx->HidDescriptor.wReportDescRegister >> 8);

    status = Hi2cI2cWriteRead(Ctx, reg, sizeof(reg),
                               Ctx->ReportDescriptor,
                               Ctx->ReportDescriptorLength);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    //
    // 5. Synthesize the 9-byte HID class descriptor for
    //    IOCTL_HID_GET_DEVICE_DESCRIPTOR.
    //
    RtlZeroMemory(&Ctx->HidClassDescriptor, sizeof(Ctx->HidClassDescriptor));
    Ctx->HidClassDescriptor.bLength          = sizeof(HID_DESCRIPTOR);
    Ctx->HidClassDescriptor.bDescriptorType  = HID_HID_DESCRIPTOR_TYPE; // 0x21
    Ctx->HidClassDescriptor.bcdHID           = Ctx->HidDescriptor.bcdVersion;
    Ctx->HidClassDescriptor.bCountry         = 0;
    Ctx->HidClassDescriptor.bNumDescriptors  = 1;
    Ctx->HidClassDescriptor.DescriptorList[0].bReportType =
        HID_REPORT_DESCRIPTOR_TYPE; // 0x22
    Ctx->HidClassDescriptor.DescriptorList[0].wReportLength =
        Ctx->ReportDescriptorLength;

    return STATUS_SUCCESS;
}

//
// Read pending input report(s) and hand them up.  Returns TRUE if any fresh
// report was read (the worker uses that to pace itself).
//
_IRQL_requires_max_(PASSIVE_LEVEL)
BOOLEAN
Hi2cHidI2cServiceInput(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    NTSTATUS   status;
    USHORT     reported;
    WDFREQUEST request;
    PVOID      outBuf;
    size_t     outLen;

    //
    // Only the single PASSIVE_LEVEL worker thread calls this, and the input
    // buffer is freed in ReleaseHardware (which runs after the thread has been
    // stopped in D0Exit), so no additional locking is needed here -- and we
    // must not hold a spinlock across the blocking I2C read anyway.
    //

    //
    // The device places [lenLo][lenHi][report...] at the input register; a read
    // starts there with no register write (the input register is the current
    // address after a reset / between reports).
    //
    if (Ctx->Translator != NULL) {
        //
        // Translated mode (hidi2c_ptp.c).  Drain reports until an empty one
        // or an exact repeat (a latch-style panel with nothing new), a few
        // per pass.  Then hand any generated mouse reports to waiting readers.
        //
        ULONG   reads;
        ULONG   maxReads = 4;
        BOOLEAN fresh = FALSE;

        for (reads = 0; reads < maxReads; reads++) {
            status = Hi2cI2cRead(Ctx, Ctx->InputBuffer, Ctx->InputBufferLength);
            if (!NT_SUCCESS(status)) {
                break;
            }
            reported = (USHORT)(Ctx->InputBuffer[0] | (Ctx->InputBuffer[1] << 8));
            if (reported <= 2 || reported > Ctx->InputBufferLength) {
                break;
            }
            if (!Hi2cPtpProcessInput(Ctx, Ctx->InputBuffer + 2, reported - 2)) {
                break;
            }
            fresh = TRUE;
        }

        Hi2cPtpTick(Ctx);      // time-based events (held-back tap click)
        Hi2cPtpDeliver(Ctx);
        return fresh;
    }

    status = Hi2cI2cRead(Ctx, Ctx->InputBuffer, Ctx->InputBufferLength);
    if (!NT_SUCCESS(status)) {
        return FALSE;
    }

    reported = (USHORT)(Ctx->InputBuffer[0] | (Ctx->InputBuffer[1] << 8));

    //
    // A zero-length report is the reset-complete / no-data sentinel; ignore.
    //
    if (reported <= 2 || reported > Ctx->InputBufferLength) {
        return FALSE;
    }

    //
    // Hand the report (minus the 2-byte length prefix) to a waiting reader.
    //
    status = WdfIoQueueRetrieveNextRequest(Ctx->ReadReportQueue, &request);
    if (NT_SUCCESS(status)) {
        status = WdfRequestRetrieveOutputBuffer(request, 1, &outBuf, &outLen);
        if (NT_SUCCESS(status)) {
            ULONG copy = reported - 2;
            if (copy > (ULONG)outLen) {
                copy = (ULONG)outLen;
            }
            RtlCopyMemory(outBuf, Ctx->InputBuffer + 2, copy);
            WdfRequestCompleteWithInformation(request, STATUS_SUCCESS, copy);
        } else {
            WdfRequestComplete(request, status);
        }
    }
    return TRUE;
}

//
// Reset handshake again after sleep (Linux I2C_HID_QUIRK_RESET_ON_RESUME,
// used for ALPS panels).  Best-effort: the panel keeps its descriptors.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
VOID
Hi2cHidI2cResetOnResume(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    PAGED_CODE();

    Hi2cStallMs(1);
    if (!NT_SUCCESS(Hi2cHidI2cReset(Ctx))) {
        return;
    }
    (VOID)Hi2cHidI2cWaitResetComplete(Ctx);
    (VOID)Hi2cHidI2cSetPower(Ctx, HIDI2C_POWER_ON);
}
