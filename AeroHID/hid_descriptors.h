#ifndef _HID_DESCRIPTORS_H_
#define _HID_DESCRIPTORS_H_

#include <ntddk.h>
#include <hidport.h>

#define AERO_HID_VID       0x00FF
#define AERO_HID_PID       0xBACC
#define AERO_HID_VERSION   0x0001

#define REPORTID_MOUSE     0x01

#pragma pack(push, 1)
typedef struct _AERO_MOUSE_REPORT {
    UCHAR ReportID;    // REPORTID_MOUSE (0x01)
    UCHAR Buttons;     // Bit 0 = Button 1 (Left), Bit 1 = Button 2 (Right), Bit 2 = Button 3 (Middle)
    CHAR  dX;          // Signed 8-bit relative X movement (-127 to +127)
    CHAR  dY;          // Signed 8-bit relative Y movement (-127 to +127)
    CHAR  Wheel;       // Signed 8-bit relative Wheel delta (-127 to +127)
} AERO_MOUSE_REPORT, *PAERO_MOUSE_REPORT;
#pragma pack(pop)

//
// Standard HID Mouse Report Descriptor (Application: Mouse, Pointer physical collection)
//
static const UCHAR AeroHidReportDescriptor[] = {
    0x05, 0x01,                    // USAGE_PAGE (Generic Desktop)
    0x09, 0x02,                    // USAGE (Mouse)
    0xa1, 0x01,                    // COLLECTION (Application)
    0x85, REPORTID_MOUSE,          //   REPORT_ID (1)
    0x09, 0x01,                    //   USAGE (Pointer)
    0xa1, 0x00,                    //   COLLECTION (Physical)
    
    // 3 Buttons (Left, Right, Middle) + 5 bits padding
    0x05, 0x09,                    //     USAGE_PAGE (Button)
    0x19, 0x01,                    //     USAGE_MINIMUM (Button 1)
    0x29, 0x03,                    //     USAGE_MAXIMUM (Button 3)
    0x15, 0x00,                    //     LOGICAL_MINIMUM (0)
    0x25, 0x01,                    //     LOGICAL_MAXIMUM (1)
    0x75, 0x01,                    //     REPORT_SIZE (1)
    0x95, 0x03,                    //     REPORT_COUNT (3)
    0x81, 0x02,                    //     INPUT (Data,Var,Abs)
    0x75, 0x05,                    //     REPORT_SIZE (5)
    0x95, 0x01,                    //     REPORT_COUNT (1)
    0x81, 0x03,                    //     INPUT (Cnst,Var,Abs) - Padding
    
    // Relative X and Y (8-bit signed)
    0x05, 0x01,                    //     USAGE_PAGE (Generic Desktop)
    0x09, 0x30,                    //     USAGE (X)
    0x09, 0x31,                    //     USAGE (Y)
    0x15, 0x81,                    //     LOGICAL_MINIMUM (-127)
    0x25, 0x7F,                    //     LOGICAL_MAXIMUM (127)
    0x75, 0x08,                    //     REPORT_SIZE (8)
    0x95, 0x02,                    //     REPORT_COUNT (2)
    0x81, 0x06,                    //     INPUT (Data,Var,Rel)
    
    // Relative Wheel (8-bit signed)
    0x09, 0x38,                    //     USAGE (Wheel)
    0x15, 0x81,                    //     LOGICAL_MINIMUM (-127)
    0x25, 0x7F,                    //     LOGICAL_MAXIMUM (127)
    0x75, 0x08,                    //     REPORT_SIZE (8)
    0x95, 0x01,                    //     REPORT_COUNT (1)
    0x81, 0x06,                    //     INPUT (Data,Var,Rel)
    
    0xc0,                          //   END_COLLECTION (Physical)
    0xc0                           // END_COLLECTION (Application)
};

static const HID_DESCRIPTOR AeroHidDeviceDescriptor = {
    sizeof(HID_DESCRIPTOR),        // bLength (9)
    0x21,                          // bDescriptorType (HID 0x21)
    0x0111,                        // bcdHID (HID Spec 1.11)
    0x00,                          // bCountryCode
    0x01,                          // bNumDescriptors
    {
        0x22,                      // bReportDescriptorType (Report 0x22)
        sizeof(AeroHidReportDescriptor) // wReportLength
    }
};

#endif // _HID_DESCRIPTORS_H_
