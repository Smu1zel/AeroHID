/*++

    hidi2c_spec.h

    HID-over-I2C (HIDI2C) protocol definitions, per the Microsoft/HID over I2C
    protocol specification.  These are transport-independent; hidi2c_transport.c
    moves the bytes over an AeroIO I2C controller.

--*/

#ifndef _HID_I2C_H_
#define _HID_I2C_H_

//
// ACPI _DSM used to obtain the HID descriptor register address.
// UUID {3CDFF6F7-4267-4555-AD05-B30A3D8938DE}, revision 1, function 1.
//
DEFINE_GUID(HIDI2C_DSM_GUID,
    0x3cdff6f7, 0x4267, 0x4555, 0xad, 0x05, 0xb3, 0x0a, 0x3d, 0x89, 0x38, 0xde);

#define HIDI2C_DSM_REVISION   1
#define HIDI2C_DSM_FUNC_HIDREG 1

//
// The HID descriptor returned by reading the HID descriptor register.
// Little-endian on the wire; 30 bytes.
//
#include <pshpack1.h>
typedef struct _HIDI2C_DESCRIPTOR {
    USHORT wHIDDescLength;      // should be 0x1E (30)
    USHORT bcdVersion;
    USHORT wReportDescLength;
    USHORT wReportDescRegister;
    USHORT wInputRegister;
    USHORT wMaxInputLength;
    USHORT wOutputRegister;
    USHORT wMaxOutputLength;
    USHORT wCommandRegister;
    USHORT wDataRegister;
    USHORT wVendorID;
    USHORT wProductID;
    USHORT wVersionID;
    ULONG  Reserved;
} HIDI2C_DESCRIPTOR, *PHIDI2C_DESCRIPTOR;
#include <poppack.h>

C_ASSERT(sizeof(HIDI2C_DESCRIPTOR) == 30);

//
// Command register opcodes (low nibble of the 2nd command byte).
//
#define HIDI2C_OPCODE_RESET        0x01
#define HIDI2C_OPCODE_GET_REPORT   0x02
#define HIDI2C_OPCODE_SET_REPORT   0x03
#define HIDI2C_OPCODE_GET_IDLE     0x04
#define HIDI2C_OPCODE_SET_IDLE     0x05
#define HIDI2C_OPCODE_GET_PROTOCOL 0x06
#define HIDI2C_OPCODE_SET_PROTOCOL 0x07
#define HIDI2C_OPCODE_SET_POWER    0x08

//
// Report types (bits 5:4 of the report-type/id byte).
//
#define HIDI2C_REPORT_TYPE_INPUT   0x01
#define HIDI2C_REPORT_TYPE_OUTPUT  0x02
#define HIDI2C_REPORT_TYPE_FEATURE 0x03

//
// SET_POWER power states.
//
#define HIDI2C_POWER_ON            0x00
#define HIDI2C_POWER_SLEEP         0x01

#endif // _HID_I2C_H_
