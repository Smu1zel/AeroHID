#ifndef _AEROIO_CLIENT_H_
#define _AEROIO_CLIENT_H_

#include <ntddk.h>
#include <wdf.h>

//
// Device type and IOCTL definitions matching AeroIO Host Controller
//
#define FILE_DEVICE_AEROIO 0x8A10u

#define IOCTL_AEROIO_I2C_EXECUTE \
    ((ULONG)CTL_CODE(FILE_DEVICE_AEROIO, 0x800, METHOD_BUFFERED, FILE_ANY_ACCESS))

#define AEROIO_I2C_FLAG_10BIT       0x0001
#define AEROIO_I2C_FLAG_NO_STOP     0x0002

#pragma pack(push, 1)
typedef struct _AEROIO_I2C_TRANSACTION {
    USHORT SlaveAddress;      // 7-bit I2C target address
    USHORT Flags;             // Flags (AEROIO_I2C_FLAG_*)
    ULONG  SpeedKhz;          // Bus speed in kHz (e.g. 400)
    ULONG  WriteLength;       // Number of bytes to transmit
    ULONG  ReadLength;        // Number of bytes to receive
    ULONG  TimeoutMs;         // Operation timeout in ms (default 500)
} AEROIO_I2C_TRANSACTION, *PAEROIO_I2C_TRANSACTION;
#pragma pack(pop)

//
// Synchronously execute an I2C transaction via AeroIO target
//
static __inline NTSTATUS AeroIoExecuteTransaction(
    _In_ WDFIOTARGET Target,
    _In_ USHORT SlaveAddress,
    _In_reads_bytes_opt_(WriteLength) const void* WriteBuffer,
    _In_ ULONG WriteLength,
    _Out_writes_bytes_to_opt_(ReadLength, *BytesRead) void* ReadBuffer,
    _In_ ULONG ReadLength,
    _Out_opt_ PULONG_PTR BytesRead
    )
{
    NTSTATUS status;
    ULONG inSize = sizeof(AEROIO_I2C_TRANSACTION) + WriteLength;
    PUCHAR inBuf;
    PAEROIO_I2C_TRANSACTION txn;
    WDF_MEMORY_DESCRIPTOR inDesc;
    WDF_MEMORY_DESCRIPTOR outDesc;
    ULONG_PTR bytesReturned = 0;

    if (Target == NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    inBuf = (PUCHAR)ExAllocatePoolWithTag(NonPagedPool, inSize, 'TioA');
    if (inBuf == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    txn = (PAEROIO_I2C_TRANSACTION)inBuf;
    txn->SlaveAddress = SlaveAddress;
    txn->Flags = 0;
    txn->SpeedKhz = 400;
    txn->WriteLength = WriteLength;
    txn->ReadLength = ReadLength;
    txn->TimeoutMs = 500;

    if (WriteLength > 0 && WriteBuffer != NULL) {
        RtlCopyMemory(inBuf + sizeof(AEROIO_I2C_TRANSACTION), WriteBuffer, WriteLength);
    }

    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, inBuf, inSize);

    if (ReadLength > 0 && ReadBuffer != NULL) {
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, ReadBuffer, ReadLength);
    } else {
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, NULL, 0);
    }

    status = WdfIoTargetSendIoctlSynchronously(
        Target,
        NULL,
        IOCTL_AEROIO_I2C_EXECUTE,
        &inDesc,
        (ReadLength > 0 && ReadBuffer != NULL) ? &outDesc : NULL,
        NULL,
        &bytesReturned);

    ExFreePoolWithTag(inBuf, 'TioA');

    if (BytesRead != NULL) {
        *BytesRead = bytesReturned;
    }

    return status;
}

//
// Helper: Write register address then read data (I2C combined read)
//
static __inline NTSTATUS AeroIoReadRegister(
    _In_ WDFIOTARGET Target,
    _In_ USHORT SlaveAddress,
    _In_ UCHAR Register,
    _Out_writes_bytes_(Length) void* Data,
    _In_ ULONG Length
    )
{
    ULONG_PTR bytesRead = 0;
    NTSTATUS status = AeroIoExecuteTransaction(
        Target,
        SlaveAddress,
        &Register,
        1,
        Data,
        Length,
        &bytesRead);

    if (NT_SUCCESS(status) && bytesRead != Length) {
        return STATUS_UNEXPECTED_IO_ERROR;
    }
    return status;
}

//
// Helper: Write register address and data
//
static __inline NTSTATUS AeroIoWriteRegister(
    _In_ WDFIOTARGET Target,
    _In_ USHORT SlaveAddress,
    _In_ UCHAR Register,
    _In_reads_bytes_(Length) const void* Data,
    _In_ ULONG Length
    )
{
    PUCHAR buf = (PUCHAR)ExAllocatePoolWithTag(NonPagedPool, 1 + Length, 'WioA');
    NTSTATUS status;

    if (buf == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    buf[0] = Register;
    if (Length > 0 && Data != NULL) {
        RtlCopyMemory(buf + 1, Data, Length);
    }

    status = AeroIoExecuteTransaction(
        Target,
        SlaveAddress,
        buf,
        1 + Length,
        NULL,
        0,
        NULL);

    ExFreePoolWithTag(buf, 'WioA');
    return status;
}

#endif // _AEROIO_CLIENT_H_
