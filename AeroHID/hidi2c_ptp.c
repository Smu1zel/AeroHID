/*++

    hidi2c_ptp.c

    Windows 7 has no precision-touchpad (PTP) stack: nothing switches a
    HID-over-I2C touchpad out of its boot "mouse mode", and nothing turns raw
    finger data into clicks, scrolling or taps.  Left in mouse mode, the panel's
    firmware does a poor job of it (one click per tap AND per press on a
    clickpad, no two-finger gestures), and because we poll the input register
    without the attention interrupt, a panel that re-sends its last relative
    report keeps the pointer drifting.

    So, like the Cypress backend, we hide the panel's own report descriptor and present a
    plain 3-button + wheel mouse to Windows, and generate those mouse reports
    ourselves:

      1. Parse the panel's report descriptor to locate the touchpad (PTP)
         collection's fields (contact count, button, per-finger tip /
         confidence / contact id / X / Y), the Input Mode feature, the
         selective-reporting feature and, as a fallback, the mouse collection.
         Nothing is hard-coded per vendor.
      2. On every D0Entry, SET_FEATURE Input Mode = 3 (PTP) and turn surface +
         button reporting on.
      3. Assemble each finger frame (single-report and hybrid multi-report
         panels) and run the gesture engine:
           - one finger moves the pointer (relative from absolute positions, so
             a repeated report is a zero delta -- no drift);
           - two fingers scroll the wheel (AeroHID's averaged-Y scheme);
           - pressing the pad clicks: two+ fingers or the bottom-right zone =
             right button, otherwise left (latched until release);
           - a short, still tap clicks: 1 finger = left, 2 = right, 3 = middle.
      4. If the panel has no usable PTP collection, or never leaves mouse mode,
         its mouse-collection reports are re-packed into our mouse format with
         exact repeats dropped (stops the drift, gestures stay firmware-only).

    Everything here runs on the single PASSIVE_LEVEL input worker thread
    (backend_hidi2c.c), except Hi2cPtpCreate/Destroy (PrepareHardware /
    ReleaseHardware) and Hi2cPtpOnD0Entry (before that thread starts), so the
    state needs no lock.

--*/

#include "hidi2c.h"

#ifdef ALLOC_PRAGMA
#pragma alloc_text(PAGE, Hi2cPtpCreate)
#pragma alloc_text(PAGE, Hi2cPtpDestroy)
#endif

//
// Tunables.
//
#define HI2C_COUNTS_PER_MM         15      // pointer resolution (~380 dpi), before Windows' speed/acceleration
#define HI2C_SCROLL_COUNTS         24      // finger travel (in pointer counts, ~1.6 mm) per wheel notch
#define HI2C_NATURAL_SCROLL        1       // 1 = content follows the fingers (Windows 8+ PTP default)
#define HI2C_TAP_TIME_MS           180     // a tap is shorter than this ...
#define HI2C_TAP_MOVE_COUNTS       (2 * HI2C_COUNTS_PER_MM)   // ... and moves less than ~2 mm
#define HI2C_TAP_DRAG              1       // 1 = tap, then touch-and-hold drags with the left button
#define HI2C_TAP_DRAG_WINDOW_MS    180     // how long a 1-finger tap click is held back waiting for that touch
                                            // (libinput: 160 + 20 per finger = 180 ms)
#define HI2C_RIGHT_ZONE            1       // 1 = clicking in the bottom-right corner is a right click
#define HI2C_RIGHT_ZONE_X_PCT      60
#define HI2C_RIGHT_ZONE_Y_PCT      80
#define HI2C_MAX_READS_PER_POLL    4       // drain FIFO-style panels each poll
#define HI2C_LIFT_CONFIRM_MS       24      // all-fingers-up must hold this long (polled panels glitch to 0 contacts)
#define HI2C_SETTLE_FRAMES         2       // ignore a new contact's motion for its first frames (touch-down position settles)
#define HI2C_REJOIN_COUNTS         (4 * HI2C_COUNTS_PER_MM)   // a touch this far from the lifted one is a new touch
#define HI2C_JUMP_COUNTS           (12 * HI2C_COUNTS_PER_MM)  // larger per-frame moves are dropped as glitches

#define HI2C_MAX_FINGERS           5       // finger slots per report we track
#define HI2C_MAX_CONTACTS          10      // contacts per frame
#define HI2C_RING_SIZE             16

//
// HID usages (page << 16 | usage).
//
#define HUSAGE(p, u)                (((ULONG)(p) << 16) | (u))
#define USAGE_GD_MOUSE              HUSAGE(0x01, 0x02)
#define USAGE_GD_X                  HUSAGE(0x01, 0x30)
#define USAGE_GD_Y                  HUSAGE(0x01, 0x31)
#define USAGE_GD_WHEEL              HUSAGE(0x01, 0x38)
#define USAGE_BUTTON_1              HUSAGE(0x09, 0x01)
#define USAGE_DIG_TOUCHPAD          HUSAGE(0x0D, 0x05)
#define USAGE_DIG_CONFIG            HUSAGE(0x0D, 0x0E)
#define USAGE_DIG_FINGER            HUSAGE(0x0D, 0x22)
#define USAGE_DIG_TIP               HUSAGE(0x0D, 0x42)
#define USAGE_DIG_CONFIDENCE        HUSAGE(0x0D, 0x47)
#define USAGE_DIG_CONTACT_ID        HUSAGE(0x0D, 0x51)
#define USAGE_DIG_INPUT_MODE        HUSAGE(0x0D, 0x52)
#define USAGE_DIG_CONTACT_COUNT     HUSAGE(0x0D, 0x54)
#define USAGE_DIG_SURFACE_SWITCH    HUSAGE(0x0D, 0x57)
#define USAGE_DIG_BUTTON_SWITCH     HUSAGE(0x0D, 0x58)
#define USAGE_DIG_CONTACT_MAX       HUSAGE(0x0D, 0x55)
#define USAGE_VENDOR_PTP_BLOB       HUSAGE(0xFF00, 0xC5)

#define PTP_INPUT_MODE_TOUCHPAD     3

// Button bits of a PTP frame.
#define HI2C_BTN_PAD                0x01    // clickpad (usage 1)
#define HI2C_BTN_EXT_LEFT           0x02    // discrete left (usage 2)
#define HI2C_BTN_EXT_RIGHT          0x04    // discrete right (usage 3)

//
// The mouse we present to Windows (same layout as AeroHID's).
//
#define HI2C_MOUSE_REPORT_ID       0x01

#include <pshpack1.h>
typedef struct _HI2C_MOUSE_REPORT {
    UCHAR ReportId;
    UCHAR Buttons;      // bit0 left, bit1 right, bit2 middle
    CHAR  X;
    CHAR  Y;
    CHAR  Wheel;
} HI2C_MOUSE_REPORT, *PHI2C_MOUSE_REPORT;
#include <poppack.h>

static const UCHAR g_Hi2cMouseReportDescriptor[] = {
    0x05, 0x01,                 // USAGE_PAGE (Generic Desktop)
    0x09, 0x02,                 // USAGE (Mouse)
    0xA1, 0x01,                 // COLLECTION (Application)
    0x85, HI2C_MOUSE_REPORT_ID,//   REPORT_ID (1)
    0x09, 0x01,                 //   USAGE (Pointer)
    0xA1, 0x00,                 //   COLLECTION (Physical)
    0x05, 0x09,                 //     USAGE_PAGE (Button)
    0x19, 0x01,                 //     USAGE_MINIMUM (Button 1)
    0x29, 0x03,                 //     USAGE_MAXIMUM (Button 3)
    0x15, 0x00,                 //     LOGICAL_MINIMUM (0)
    0x25, 0x01,                 //     LOGICAL_MAXIMUM (1)
    0x75, 0x01,                 //     REPORT_SIZE (1)
    0x95, 0x03,                 //     REPORT_COUNT (3)
    0x81, 0x02,                 //     INPUT (Data,Var,Abs)
    0x75, 0x05,                 //     REPORT_SIZE (5)
    0x95, 0x01,                 //     REPORT_COUNT (1)
    0x81, 0x03,                 //     INPUT (Cnst,Var,Abs)
    0x05, 0x01,                 //     USAGE_PAGE (Generic Desktop)
    0x09, 0x30,                 //     USAGE (X)
    0x09, 0x31,                 //     USAGE (Y)
    0x15, 0x81,                 //     LOGICAL_MINIMUM (-127)
    0x25, 0x7F,                 //     LOGICAL_MAXIMUM (127)
    0x75, 0x08,                 //     REPORT_SIZE (8)
    0x95, 0x02,                 //     REPORT_COUNT (2)
    0x81, 0x06,                 //     INPUT (Data,Var,Rel)
    0x09, 0x38,                 //     USAGE (Wheel)
    0x15, 0x81,                 //     LOGICAL_MINIMUM (-127)
    0x25, 0x7F,                 //     LOGICAL_MAXIMUM (127)
    0x75, 0x08,                 //     REPORT_SIZE (8)
    0x95, 0x01,                 //     REPORT_COUNT (1)
    0x81, 0x06,                 //     INPUT (Data,Var,Rel)
    0xC0,                       //   END_COLLECTION
    0xC0,                       // END_COLLECTION

};

//
// One field of a report, located by the descriptor parser.
//
typedef struct _HI2C_FIELD {
    USHORT BitOffset;   // from the first byte after the report id
    USHORT BitSize;     // 0 = not present
    LONG   LogicalMin;
    LONG   LogicalMax;
} HI2C_FIELD, *PHI2C_FIELD;

typedef struct _HI2C_FINGER_FIELDS {
    HI2C_FIELD Tip;
    HI2C_FIELD Confidence;
    HI2C_FIELD ContactId;
    HI2C_FIELD X;
    HI2C_FIELD Y;
} HI2C_FINGER_FIELDS;

typedef struct _HI2C_LAYOUT {
    BOOLEAN             UsesReportIds;

    // Touchpad (PTP) collection.
    BOOLEAN             HasPtp;
    UCHAR               PtpReportId;
    ULONG               PtpFingers;
    HI2C_FIELD         ContactCount;
    HI2C_FIELD         PtpButton;
    HI2C_FIELD         PtpExtButton[2];    // discrete left / right below the pad
    HI2C_FINGER_FIELDS Finger[HI2C_MAX_FINGERS];
    LONGLONG            XSizeUm;        // physical extent, 0 if unknown
    LONGLONG            YSizeUm;

    // Configuration collection features.
    UCHAR               InputModeReportId;
    USHORT              InputModeReportBytes;
    HI2C_FIELD         InputMode;
    UCHAR               SelectiveReportId;
    USHORT              SelectiveReportBytes;
    HI2C_FIELD         SurfaceSwitch;
    HI2C_FIELD         ButtonSwitch;
    BOOLEAN             HasBlob;            // PTP certification blob (read once, like Windows)
    UCHAR               BlobReportId;
    USHORT              BlobReportBytes;
    BOOLEAN             HasContactMax;
    UCHAR               ContactMaxReportId;
    USHORT              ContactMaxReportBytes;

    // Mouse collection (fallback).
    BOOLEAN             HasMouse;
    UCHAR               MouseReportId;
    HI2C_FIELD         MouseButton[3];
    HI2C_FIELD         MouseX;
    HI2C_FIELD         MouseY;
    HI2C_FIELD         MouseWheel;
} HI2C_LAYOUT, *PHI2C_LAYOUT;

typedef struct _HI2C_CONTACT {
    ULONG Id;
    LONG  X;
    LONG  Y;
    ULONG Age;          // frames this contact has been down (set in Hi2cProcessFrame)
} HI2C_CONTACT;

struct _HI2C_TRANSLATOR {
    HI2C_LAYOUT        Layout;

    // Pointer counts per logical unit, Q16.
    LONGLONG            ScaleX;
    LONGLONG            ScaleY;

    // Frame assembly (hybrid reporting).
    ULONG               FrameExpected;
    ULONG               FrameCollected;
    UCHAR               FrameButton;        // HI2C_BTN_*
    ULONG               FrameCount;
    HI2C_CONTACT       Frame[HI2C_MAX_CONTACTS];

    // Previous processed frame.
    ULONG               PrevCount;
    HI2C_CONTACT       Prev[HI2C_MAX_CONTACTS];

    // Motion remainders (Q16 pointer counts).
    LONGLONG            AccX;
    LONGLONG            AccY;
    LONGLONG            ScrollAcc;
    LONG                LastDx;             // previous frame's pointer delta (2-frame average)
    LONG                LastDy;
    ULONG               FreezeFrames;       // frames to skip motion (count / pad-button change)
    UCHAR               PrevButton;

    // Touch session (first finger down .. last finger up), for taps.
    BOOLEAN             InSession;
    ULONGLONG           SessionStart;       // KeQueryInterruptTime units
    ULONG               SessionMaxFingers;
    LONGLONG            SessionMove;        // pointer counts
    BOOLEAN             SessionButton;
    BOOLEAN             SessionMulti;
    BOOLEAN             SessionScrolled;
    BOOLEAN             SessionPalm;        // a non-confident (palm) contact was seen

    // Physical button.
    UCHAR               ButtonLatched;      // mouse button chosen at press time
    UCHAR               LastButtons;        // last buttons sent to Windows

    // Tap-and-drag: a 1-finger tap's click is held back for
    // HI2C_TAP_DRAG_WINDOW_MS; a touch in that window becomes a drag.
    BOOLEAN             PendingTap;
    ULONGLONG           PendingTapTime;
    BOOLEAN             DragActive;

    // A 0-contact frame waiting for HI2C_LIFT_CONFIRM_MS before it ends the
    // touch; a contact frame before then cancels it.
    BOOLEAN             LiftPending;
    UCHAR               LiftButton;
    ULONGLONG           LiftTime;

    // Stale-report filter for the input register.
    USHORT              LastRawLength;
    PUCHAR              LastRaw;            // InputBufferLength bytes

    // Mouse reports waiting for an IOCTL_HID_READ_REPORT.
    ULONG               RingHead;
    ULONG               RingCount;
    HI2C_MOUSE_REPORT  Ring[HI2C_RING_SIZE];
};

// ---------------------------------------------------------------------------
// Bit-field helpers
// ---------------------------------------------------------------------------

static LONG
Hi2cGetField(
    _In_reads_bytes_(Length) const UCHAR *Data,
    _In_ ULONG Length,
    _In_ const HI2C_FIELD *Field
    )
{
    ULONG v = 0;
    ULONG i;
    ULONG bit;

    if (Field->BitSize == 0 || Field->BitSize > 32 ||
        ((ULONG)Field->BitOffset + Field->BitSize + 7) / 8 > Length) {
        return 0;
    }

    for (i = 0; i < Field->BitSize; i++) {
        bit = (ULONG)Field->BitOffset + i;
        if (Data[bit >> 3] & (1 << (bit & 7))) {
            v |= (1UL << i);
        }
    }

    if (Field->LogicalMin < 0 && Field->BitSize < 32 &&
        (v & (1UL << (Field->BitSize - 1)))) {
        v |= ~((1UL << Field->BitSize) - 1);    // sign-extend
    }

    return (LONG)v;
}

static VOID
Hi2cSetField(
    _Inout_updates_bytes_(Length) UCHAR *Data,
    _In_ ULONG Length,
    _In_ const HI2C_FIELD *Field,
    _In_ ULONG Value
    )
{
    ULONG i;
    ULONG bit;

    if (Field->BitSize == 0 || Field->BitSize > 32 ||
        ((ULONG)Field->BitOffset + Field->BitSize + 7) / 8 > Length) {
        return;
    }

    for (i = 0; i < Field->BitSize; i++) {
        bit = (ULONG)Field->BitOffset + i;
        if (Value & (1UL << i)) {
            Data[bit >> 3] |= (UCHAR)(1 << (bit & 7));
        } else {
            Data[bit >> 3] &= (UCHAR)~(1 << (bit & 7));
        }
    }
}

// ---------------------------------------------------------------------------
// Report descriptor parser
// ---------------------------------------------------------------------------

#define HI2C_MAX_USAGES        32
#define HI2C_MAX_GLOBAL_STACK  4

typedef struct _HI2C_HID_GLOBALS {
    ULONG UsagePage;
    LONG  LogicalMin;
    LONG  LogicalMax;
    LONG  PhysicalMin;
    LONG  PhysicalMax;
    LONG  UnitExponent;
    ULONG Unit;
    ULONG ReportSize;
    ULONG ReportCount;
    UCHAR ReportId;
} HI2C_HID_GLOBALS;

//
// Physical extent in micrometres from a Physical Min/Max + Unit + Unit
// Exponent (PTP requires centimetres or inches).  0 if unknown.
//
static LONGLONG
Hi2cPhysicalSizeUm(
    _In_ const HI2C_HID_GLOBALS *G
    )
{
    LONGLONG span = (LONGLONG)G->PhysicalMax - G->PhysicalMin;
    LONGLONG v;
    LONG     e = G->UnitExponent;

    if (span <= 0 || ((G->Unit >> 4) & 0xF) != 1) {
        return 0;
    }

    switch (G->Unit & 0xF) {
    case 1:  v = span * 10000; break;   // SI linear: centimetres
    case 3:  v = span * 25400; break;   // English linear: inches
    default: return 0;
    }

    while (e > 0) { v *= 10; e--; }
    while (e < 0) { v /= 10; e++; }

    // Sanity: a laptop touchpad is 20..300 mm.
    if (v < 20000 || v > 300000) {
        return 0;
    }
    return v;
}

static VOID
Hi2cRecordField(
    _Inout_ PHI2C_FIELD Dst,
    _In_ USHORT BitOffset,
    _In_ const HI2C_HID_GLOBALS *G
    )
{
    if (Dst->BitSize != 0) {
        return;     // keep the first occurrence
    }
    Dst->BitOffset  = BitOffset;
    Dst->BitSize    = (USHORT)G->ReportSize;
    Dst->LogicalMin = G->LogicalMin;
    Dst->LogicalMax = G->LogicalMax;
}

//
// Route one Input/Feature field to the layout slot it belongs to.
//
static VOID
Hi2cAssignField(
    _Inout_ PHI2C_LAYOUT L,
    _In_ BOOLEAN IsInput,
    _In_ ULONG AppUsage,
    _In_ LONG FingerIndex,          // -1 = not inside a finger collection
    _In_ ULONG Usage,
    _In_ USHORT BitOffset,
    _In_ ULONG MainFlags,
    _In_ const HI2C_HID_GLOBALS *G
    )
{
    if (!IsInput) {
        //
        // Configuration features (accepted in any collection; the PTP spec
        // puts them in the Device Configuration collection).
        //
        if (Usage == USAGE_DIG_INPUT_MODE && L->InputMode.BitSize == 0) {
            L->InputModeReportId = G->ReportId;
            Hi2cRecordField(&L->InputMode, BitOffset, G);
        } else if (Usage == USAGE_DIG_SURFACE_SWITCH && L->SurfaceSwitch.BitSize == 0) {
            L->SelectiveReportId = G->ReportId;
            Hi2cRecordField(&L->SurfaceSwitch, BitOffset, G);
        } else if (Usage == USAGE_DIG_BUTTON_SWITCH && L->ButtonSwitch.BitSize == 0) {
            L->SelectiveReportId = G->ReportId;
            Hi2cRecordField(&L->ButtonSwitch, BitOffset, G);
        } else if (Usage == USAGE_VENDOR_PTP_BLOB && !L->HasBlob) {
            L->HasBlob      = TRUE;
            L->BlobReportId = G->ReportId;
        } else if (Usage == USAGE_DIG_CONTACT_MAX && !L->HasContactMax) {
            L->HasContactMax      = TRUE;
            L->ContactMaxReportId = G->ReportId;
        }
        return;
    }

    if (AppUsage == USAGE_DIG_TOUCHPAD) {

        if (FingerIndex >= HI2C_MAX_FINGERS) {
            return;
        }

        if (FingerIndex >= 0) {
            HI2C_FINGER_FIELDS *f = &L->Finger[FingerIndex];

            switch (Usage) {
            case USAGE_DIG_TIP:        Hi2cRecordField(&f->Tip, BitOffset, G);        break;
            case USAGE_DIG_CONFIDENCE: Hi2cRecordField(&f->Confidence, BitOffset, G); break;
            case USAGE_DIG_CONTACT_ID: Hi2cRecordField(&f->ContactId, BitOffset, G);  break;
            case USAGE_GD_X:
                Hi2cRecordField(&f->X, BitOffset, G);
                if (FingerIndex == 0 && L->XSizeUm == 0) {
                    L->XSizeUm = Hi2cPhysicalSizeUm(G);
                }
                break;
            case USAGE_GD_Y:
                Hi2cRecordField(&f->Y, BitOffset, G);
                if (FingerIndex == 0 && L->YSizeUm == 0) {
                    L->YSizeUm = Hi2cPhysicalSizeUm(G);
                }
                break;
            default:
                return;
            }
            L->PtpReportId = G->ReportId;
            return;
        }

        if (Usage == USAGE_DIG_CONTACT_COUNT) {
            Hi2cRecordField(&L->ContactCount, BitOffset, G);
        } else if (Usage == USAGE_BUTTON_1) {
            Hi2cRecordField(&L->PtpButton, BitOffset, G);
        } else if (Usage == USAGE_BUTTON_1 + 1 || Usage == USAGE_BUTTON_1 + 2) {
            //
            // PTP spec: external left
            // and right buttons are usages 2 and 3.
            //
            Hi2cRecordField(&L->PtpExtButton[Usage - USAGE_BUTTON_1 - 1], BitOffset, G);
        }
        return;
    }

    if (AppUsage == USAGE_GD_MOUSE) {
        if (Usage >= USAGE_BUTTON_1 && Usage < USAGE_BUTTON_1 + 3) {
            Hi2cRecordField(&L->MouseButton[Usage - USAGE_BUTTON_1], BitOffset, G);
            L->MouseReportId = G->ReportId;
        } else if ((MainFlags & 0x04) != 0) {   // relative axes only
            if (Usage == USAGE_GD_X) {
                Hi2cRecordField(&L->MouseX, BitOffset, G);
                L->MouseReportId = G->ReportId;
            } else if (Usage == USAGE_GD_Y) {
                Hi2cRecordField(&L->MouseY, BitOffset, G);
            } else if (Usage == USAGE_GD_WHEEL) {
                Hi2cRecordField(&L->MouseWheel, BitOffset, G);
            }
        }
    }
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static NTSTATUS
Hi2cParseReportDescriptor(
    _In_reads_bytes_(Length) const UCHAR *Desc,
    _In_ ULONG Length,
    _Out_ PHI2C_LAYOUT L
    )
{
    HI2C_HID_GLOBALS g;
    HI2C_HID_GLOBALS stack[HI2C_MAX_GLOBAL_STACK];
    ULONG             sp = 0;
    ULONG             usages[HI2C_MAX_USAGES];
    ULONG             nUsages = 0;
    ULONG             usageMin = 0, usageMax = 0;
    BOOLEAN           haveRange = FALSE;
    ULONG             depth = 0;
    ULONG             appUsage = 0;
    LONG              fingerIndex = -1;
    ULONG             fingerDepth = 0;
    PUSHORT           inBits;
    PUSHORT           featBits;
    ULONG             pos = 0;

    RtlZeroMemory(L, sizeof(*L));
    RtlZeroMemory(&g, sizeof(g));

    //
    // Running bit offset per report id, for input and feature reports.
    //
    inBits = (PUSHORT)ExAllocatePoolWithTag(PagedPool, 2 * 256 * sizeof(USHORT),
                                            HI2C_POOL_TAG);
    if (inBits == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlZeroMemory(inBits, 2 * 256 * sizeof(USHORT));
    featBits = inBits + 256;

    while (pos < Length) {
        UCHAR  prefix = Desc[pos];
        ULONG  size, type, tag, i;
        ULONG  u = 0;
        LONG   s = 0;

        if (prefix == 0xFE) {
            // Long item: [FE][size][tag][data...]
            if (pos + 1 >= Length) {
                break;
            }
            pos += 3 + Desc[pos + 1];
            continue;
        }

        size = prefix & 0x3;
        if (size == 3) {
            size = 4;
        }
        type = (prefix >> 2) & 0x3;
        tag  = (prefix >> 4) & 0xF;

        if (pos + 1 + size > Length) {
            break;
        }
        for (i = 0; i < size; i++) {
            u |= (ULONG)Desc[pos + 1 + i] << (8 * i);
        }
        switch (size) {
        case 1:  s = (LONG)(CHAR)u;  break;
        case 2:  s = (LONG)(SHORT)u; break;
        case 4:  s = (LONG)u;        break;
        default: s = 0;              break;
        }
        pos += 1 + size;

        if (type == 1) {
            //
            // Global items.
            //
            switch (tag) {
            case 0x0: g.UsagePage = u; break;
            case 0x1: g.LogicalMin = s; break;
            case 0x2: g.LogicalMax = (s < g.LogicalMin) ? (LONG)u : s; break;
            case 0x3: g.PhysicalMin = s; break;
            case 0x4: g.PhysicalMax = (s < g.PhysicalMin) ? (LONG)u : s; break;
            case 0x5: g.UnitExponent = (u <= 15) ? ((u > 7) ? (LONG)u - 16 : (LONG)u) : s; break;
            case 0x6: g.Unit = u; break;
            case 0x7: g.ReportSize = u; break;
            case 0x8: g.ReportId = (UCHAR)u; L->UsesReportIds = TRUE; break;
            case 0x9: g.ReportCount = u; break;
            case 0xA:
                if (sp < HI2C_MAX_GLOBAL_STACK) {
                    stack[sp++] = g;
                }
                break;
            case 0xB:
                if (sp > 0) {
                    g = stack[--sp];
                }
                break;
            default:
                break;
            }
            continue;
        }

        if (type == 2) {
            //
            // Local items.  A 4-byte usage carries its own page.
            //
            ULONG full = (size == 4) ? u : ((g.UsagePage << 16) | (u & 0xFFFF));

            switch (tag) {
            case 0x0:
                if (nUsages < HI2C_MAX_USAGES) {
                    usages[nUsages++] = full;
                }
                break;
            case 0x1: usageMin = full; haveRange = TRUE; break;
            case 0x2: usageMax = full; haveRange = TRUE; break;
            default:  break;
            }
            continue;
        }

        if (type == 0) {
            //
            // Main items.
            //
            switch (tag) {

            case 0xA: {     // Collection
                ULONG cu = (nUsages > 0) ? usages[0] : 0;

                depth++;
                if (depth == 1) {
                    appUsage = cu;
                } else if (appUsage == USAGE_DIG_TOUCHPAD &&
                           cu == USAGE_DIG_FINGER && fingerIndex < 0) {
                    fingerIndex = (LONG)L->PtpFingers;
                    fingerDepth = depth;
                    L->PtpFingers++;
                }
                break;
            }

            case 0xC:       // End Collection
                if (fingerIndex >= 0 && depth == fingerDepth) {
                    fingerIndex = -1;
                    fingerDepth = 0;
                }
                if (depth > 0) {
                    depth--;
                }
                if (depth == 0) {
                    appUsage = 0;
                }
                break;

            case 0x8:       // Input
            case 0xB: {     // Feature
                BOOLEAN isInput = (BOOLEAN)(tag == 0x8);
                PUSHORT table   = isInput ? inBits : featBits;
                ULONG   base    = table[g.ReportId];
                ULONG   bits    = g.ReportSize * g.ReportCount;

                //
                // Skip constants and arrays; everything we want is a variable.
                //
                if ((u & 0x1) == 0 && (u & 0x2) != 0 && g.ReportSize <= 32) {
                    for (i = 0; i < g.ReportCount; i++) {
                        ULONG usage;

                        if (nUsages > 0) {
                            usage = usages[(i < nUsages) ? i : nUsages - 1];
                        } else if (haveRange) {
                            usage = usageMin + i;
                            if (usage > usageMax && usageMax >= usageMin) {
                                usage = usageMax;
                            }
                        } else {
                            usage = 0;
                        }

                        Hi2cAssignField(L, isInput, appUsage, fingerIndex, usage,
                                         (USHORT)(base + i * g.ReportSize), u, &g);
                    }
                }

                table[g.ReportId] = (USHORT)(base + bits);
                break;
            }

            default:        // Output and anything else: no offsets we need
                break;
            }

            // Locals are cleared after every main item.
            nUsages   = 0;
            haveRange = FALSE;
            usageMin  = usageMax = 0;
            continue;
        }
    }

    L->InputModeReportBytes = (USHORT)((featBits[L->InputModeReportId] + 7) / 8);
    L->SelectiveReportBytes = (USHORT)((featBits[L->SelectiveReportId] + 7) / 8);
    L->BlobReportBytes      = (USHORT)((featBits[L->BlobReportId] + 7) / 8);
    L->ContactMaxReportBytes = (USHORT)((featBits[L->ContactMaxReportId] + 7) / 8);

    ExFreePoolWithTag(inBits, HI2C_POOL_TAG);

    if (L->PtpFingers > HI2C_MAX_FINGERS) {
        L->PtpFingers = HI2C_MAX_FINGERS;
    }

    L->HasPtp = (BOOLEAN)(L->PtpFingers > 0 &&
                          L->Finger[0].Tip.BitSize != 0 &&
                          L->Finger[0].X.BitSize != 0 &&
                          L->Finger[0].Y.BitSize != 0 &&
                          L->Finger[0].X.LogicalMax > L->Finger[0].X.LogicalMin &&
                          L->Finger[0].Y.LogicalMax > L->Finger[0].Y.LogicalMin);

    L->HasMouse = (BOOLEAN)(L->MouseX.BitSize != 0 && L->MouseY.BitSize != 0);

    return (L->HasPtp || L->HasMouse) ? STATUS_SUCCESS : STATUS_NOT_SUPPORTED;
}

// ---------------------------------------------------------------------------
// Output queue
// ---------------------------------------------------------------------------

static VOID
Hi2cQueueMouse(
    _Inout_ PHI2C_TRANSLATOR T,
    _In_ UCHAR Buttons,
    _In_ LONG X,
    _In_ LONG Y,
    _In_ LONG Wheel
    )
{
    PHI2C_MOUSE_REPORT r;

    //
    // A report holds +-127 per axis: split larger moves instead of clamping
    // them away (fast flicks would fall short).
    //
    do {
        LONG x = X, y = Y, w = Wheel;

        if (T->RingCount >= HI2C_RING_SIZE) {
            return;     // HIDCLASS is not reading; drop rather than lag
        }

        if (x > 127)  x = 127;
        if (x < -127) x = -127;
        if (y > 127)  y = 127;
        if (y < -127) y = -127;
        if (w > 127)  w = 127;
        if (w < -127) w = -127;

        r = &T->Ring[(T->RingHead + T->RingCount) % HI2C_RING_SIZE];
        T->RingCount++;

        r->ReportId = HI2C_MOUSE_REPORT_ID;
        r->Buttons  = Buttons;
        r->X        = (CHAR)x;
        r->Y        = (CHAR)y;
        r->Wheel    = (CHAR)w;

        X -= x;
        Y -= y;
        Wheel -= w;
    } while (X != 0 || Y != 0 || Wheel != 0);

    T->LastButtons = Buttons;
}

//
// Queue a press + release of Button on top of whatever is currently held.
//
static VOID
Hi2cQueueClick(
    _Inout_ PHI2C_TRANSLATOR T,
    _In_ UCHAR Button
    )
{
    UCHAR held = T->LastButtons;

    Hi2cQueueMouse(T, (UCHAR)(held | Button), 0, 0, 0);
    Hi2cQueueMouse(T, held, 0, 0, 0);
}

_IRQL_requires_max_(DISPATCH_LEVEL)
VOID
Hi2cPtpDeliver(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    PHI2C_TRANSLATOR T = Ctx->Translator;
    WDFREQUEST        request;
    PVOID             outBuf;
    size_t            outLen;
    NTSTATUS          status;

    if (T == NULL) {
        return;
    }

    while (T->RingCount > 0) {
        status = WdfIoQueueRetrieveNextRequest(Ctx->ReadReportQueue, &request);
        if (!NT_SUCCESS(status)) {
            return;     // no reader right now; try again next poll
        }

        status = WdfRequestRetrieveOutputBuffer(request, sizeof(HI2C_MOUSE_REPORT),
                                                &outBuf, &outLen);
        if (!NT_SUCCESS(status)) {
            WdfRequestComplete(request, status);
            continue;
        }

        RtlCopyMemory(outBuf, &T->Ring[T->RingHead], sizeof(HI2C_MOUSE_REPORT));
        T->RingHead = (T->RingHead + 1) % HI2C_RING_SIZE;
        T->RingCount--;

        WdfRequestCompleteWithInformation(request, STATUS_SUCCESS,
                                          sizeof(HI2C_MOUSE_REPORT));
    }
}

// ---------------------------------------------------------------------------
// Gesture engine
// ---------------------------------------------------------------------------

static LONGLONG
Hi2cAbs64(
    _In_ LONGLONG v
    )
{
    return (v < 0) ? -v : v;
}

//
// Convert a logical-unit delta to whole pointer counts, keeping the sub-count
// remainder in *Acc (Q16).
//
static LONG
Hi2cScaleDelta(
    _In_ LONG Delta,
    _In_ LONGLONG ScaleQ16,
    _Inout_ LONGLONG *Acc
    )
{
    LONGLONG whole;

    *Acc += (LONGLONG)Delta * ScaleQ16;
    whole = *Acc / 65536;           // truncates toward zero
    *Acc -= whole * 65536;
    return (LONG)whole;
}

static BOOLEAN
Hi2cInRightZone(
    _In_ PHI2C_TRANSLATOR T,
    _In_ const HI2C_CONTACT *C
    )
{
#if HI2C_RIGHT_ZONE
    const HI2C_FIELD *fx = &T->Layout.Finger[0].X;
    const HI2C_FIELD *fy = &T->Layout.Finger[0].Y;
    LONGLONG xr = (LONGLONG)fx->LogicalMax - fx->LogicalMin;
    LONGLONG yr = (LONGLONG)fy->LogicalMax - fy->LogicalMin;

    return (BOOLEAN)(((LONGLONG)C->X - fx->LogicalMin) * 100 >= xr * HI2C_RIGHT_ZONE_X_PCT &&
                     ((LONGLONG)C->Y - fy->LogicalMin) * 100 >= yr * HI2C_RIGHT_ZONE_Y_PCT);
#else
    UNREFERENCED_PARAMETER(T);
    UNREFERENCED_PARAMETER(C);
    return FALSE;
#endif
}

//
// Process one complete frame: Count touching, confident contacts + the pad
// button.
//
static VOID
Hi2cProcessFrame(
    _Inout_ PHI2C_TRANSLATOR T,
    _In_reads_(Count) const HI2C_CONTACT *Cur,
    _In_ ULONG Count,
    _In_ UCHAR Button
    )
{
    ULONGLONG now = (Count == 0 && T->LiftTime != 0) ? T->LiftTime : KeQueryInterruptTime();
    UCHAR     buttons = 0;
    UCHAR     tapButton = 0;
    BOOLEAN   secondTap = FALSE;
    LONG      outX = 0, outY = 0, outWheel = 0;
    LONG      bestDx = 0, bestDy = 0;
    LONGLONG  bestMove = -1;
    LONGLONG  sumDy = 0;
    ULONG     matched = 0;
    BOOLEAN   settled = TRUE;
    ULONG     age[HI2C_MAX_CONTACTS];
    BOOLEAN   hold[HI2C_MAX_CONTACTS];
    BOOLEAN   countChanged = (BOOLEAN)(Count != T->PrevCount);
    BOOLEAN   moving = FALSE;
    ULONG     i, j;

    //
    // A finger joining/leaving or the pad clicking shifts the reported
    // position: skip the motion of the next few frames.
    //
    if (countChanged || ((Button ^ T->PrevButton) & HI2C_BTN_PAD)) {
        T->FreezeFrames = HI2C_SETTLE_FRAMES;
        T->LastDx = T->LastDy = 0;
    }
    T->PrevButton = Button;

    //
    // Session bookkeeping.
    //
    if (Count > 0 && !T->InSession) {
        T->InSession         = TRUE;
        T->SessionStart      = now;
        T->SessionMaxFingers = 0;
        T->SessionMove       = 0;
        T->SessionButton     = FALSE;
        T->SessionMulti      = FALSE;
        T->SessionScrolled   = FALSE;
        T->AccX = T->AccY = T->ScrollAcc = 0;

        if (T->PendingTap) {
            //
            // A finger came down while the previous tap's click is held
            // back: inside the window with one finger = tap-and-drag (hold the
            // left button for this whole touch); otherwise just send the click.
            //
            T->PendingTap = FALSE;
            if (Count == 1 &&
                (now - T->PendingTapTime) / 10000 < HI2C_TAP_DRAG_WINDOW_MS) {
                T->DragActive = TRUE;
            } else {
                Hi2cQueueClick(T, 0x01);
            }
        }
    }
    if (Count > T->SessionMaxFingers) {
        T->SessionMaxFingers = Count;
    }
    if (Count >= 2) {
        T->SessionMulti = TRUE;
    }

    //
    // Physical (clickpad) button: decide left/right at press time and keep it
    // until release (AeroHID: 2+ fingers = right).
    //
    if (Button & HI2C_BTN_PAD) {
        if (T->ButtonLatched == 0) {
            if (Count >= 2 || (Count == 1 && Hi2cInRightZone(T, &Cur[0]))) {
                T->ButtonLatched = 0x02;
            } else {
                T->ButtonLatched = 0x01;
            }
        }
        buttons = T->ButtonLatched;
        T->SessionButton = TRUE;
    } else {
        T->ButtonLatched = 0;
    }

    //
    // Discrete buttons map straight through.
    //
    if (Button & HI2C_BTN_EXT_LEFT) {
        buttons |= 0x01;
        T->SessionButton = TRUE;
    }
    if (Button & HI2C_BTN_EXT_RIGHT) {
        buttons |= 0x02;
        T->SessionButton = TRUE;
    }

    //
    // Per-contact motion against the previous frame (matched by contact id).
    //
    for (i = 0; i < Count; i++) {
        age[i]  = 0;
        hold[i] = FALSE;
        for (j = 0; j < T->PrevCount; j++) {
            if (T->Prev[j].Id == Cur[i].Id) {
                LONG dx = Cur[i].X - T->Prev[j].X;
                LONG dy = Cur[i].Y - T->Prev[j].Y;
                LONGLONG m;

                //
                // Jitter hysteresis: a 1-unit wobble keeps the old reference
                // point instead of being thrown away, so slow moves still add up.
                //
                if (dx >= -1 && dx <= 1 && dy >= -1 && dy <= 1) {
                    dx = dy = 0;
                    hold[i] = TRUE;
                }
                m = Hi2cAbs64(dx) + Hi2cAbs64(dy);

                age[i] = T->Prev[j].Age + 1;
                if (age[i] < HI2C_SETTLE_FRAMES) {
                    settled = FALSE;
                }
                matched++;
                sumDy += dy;
                if (m > bestMove) {
                    bestMove = m;
                    bestDx = dx;
                    bestDy = dy;
                }
                break;
            }
        }
    }

    if (T->FreezeFrames > 0 && Count > 0 && matched == Count) {
        T->FreezeFrames--;
    } else if (!countChanged && Count > 0 && matched == Count && settled) {

        if (Hi2cAbs64(((LONGLONG)bestDx * T->ScaleX) / 65536) > HI2C_JUMP_COUNTS ||
            Hi2cAbs64(((LONGLONG)bestDy * T->ScaleY) / 65536) > HI2C_JUMP_COUNTS) {
            bestDx = bestDy = 0;            // glitched coordinates
            sumDy  = 0;
        }

        if (Button || Count == 1) {
            //
            // Pointer: one finger, or the finger that moves while another
            // holds the pad down (click-and-drag with thumb + index).
            // Averaged over two frames: polling samples the panel at uneven
            // intervals, and the per-report jitter would fight Windows'
            // pointer acceleration.  The average keeps the total distance.
            //
            outX = Hi2cScaleDelta(bestDx + T->LastDx, T->ScaleX / 2, &T->AccX);
            outY = Hi2cScaleDelta(bestDy + T->LastDy, T->ScaleY / 2, &T->AccY);
            T->LastDx = bestDx;
            T->LastDy = bestDy;
            moving = TRUE;
            T->SessionMove += Hi2cAbs64(outX) + Hi2cAbs64(outY);

        } else if (Count == 2) {
            //
            // Two-finger scroll on the averaged vertical motion.
            //
            LONG avgDy = (LONG)(sumDy / 2);

            T->ScrollAcc += (LONGLONG)avgDy * T->ScaleY;
            T->SessionMove += Hi2cAbs64(((LONGLONG)avgDy * T->ScaleY) / 65536);

            while (T->ScrollAcc >= (LONGLONG)HI2C_SCROLL_COUNTS * 65536 && outWheel > -5) {
                T->ScrollAcc -= (LONGLONG)HI2C_SCROLL_COUNTS * 65536;
                outWheel--;                 // fingers moved down
            }
            while (T->ScrollAcc <= -(LONGLONG)HI2C_SCROLL_COUNTS * 65536 && outWheel < 5) {
                T->ScrollAcc += (LONGLONG)HI2C_SCROLL_COUNTS * 65536;
                outWheel++;                 // fingers moved up
            }
#if HI2C_NATURAL_SCROLL
            outWheel = -outWheel;
#endif
            if (outWheel != 0) {
                T->SessionScrolled = TRUE;
            }
        } else {
            //
            // 3+ fingers: count movement for tap rejection only.
            //
            T->SessionMove += Hi2cAbs64(((LONGLONG)bestDx * T->ScaleX) / 65536) +
                              Hi2cAbs64(((LONGLONG)bestDy * T->ScaleY) / 65536);
        }
    }

    //
    // All fingers lifted: was it a tap?
    //
    if (Count == 0 && T->InSession) {
        ULONGLONG elapsedMs = (now - T->SessionStart) / 10000;
        BOOLEAN   isTap = (BOOLEAN)(!T->SessionButton && !T->SessionScrolled &&
                                    !T->SessionPalm &&
                                    elapsedMs < HI2C_TAP_TIME_MS &&
                                    T->SessionMove < HI2C_TAP_MOVE_COUNTS);

        if (T->DragActive) {
            //
            // End of a tap-and-drag touch: release.  If this touch was itself
            // a quick tap, the user double-tapped -- add a second click.
            //
            T->DragActive = FALSE;
            secondTap = isTap;
        } else if (isTap) {
            switch (T->SessionMaxFingers) {
            case 1:
#if HI2C_TAP_DRAG
                T->PendingTap     = TRUE;       // sent by Hi2cPtpTick or the next touch
                T->PendingTapTime = now;
#else
                tapButton = 0x01;               // left
#endif
                break;
            case 2:  tapButton = 0x02; break;   // right
            case 3:  tapButton = 0x04; break;   // middle
            default: tapButton = 0;    break;
            }
        }
        T->InSession   = FALSE;
        T->SessionPalm = FALSE;
    } else if (Count == 0) {
        T->SessionPalm = FALSE;         // palm-only touch, no session to suppress
    }

    if (T->DragActive) {
        buttons |= 0x01;
    }
    if (!moving) {
        T->LastDx = T->LastDy = 0;
    }

    //
    // Remember this frame (a jittering contact keeps its reference point).
    //
    {
        HI2C_CONTACT next[HI2C_MAX_CONTACTS];

        for (i = 0; i < Count; i++) {
            next[i]     = Cur[i];
            next[i].Age = age[i];
            if (hold[i]) {
                for (j = 0; j < T->PrevCount; j++) {
                    if (T->Prev[j].Id == Cur[i].Id) {
                        next[i].X = T->Prev[j].X;
                        next[i].Y = T->Prev[j].Y;
                        break;
                    }
                }
            }
        }
        T->PrevCount = Count;
        for (i = 0; i < Count; i++) {
            T->Prev[i] = next[i];
        }
    }

    //
    // Emit only on change (AeroHID).
    //
    if (buttons != T->LastButtons || outX != 0 || outY != 0 || outWheel != 0) {
        Hi2cQueueMouse(T, buttons, outX, outY, outWheel);
    }

    if (tapButton != 0) {
        Hi2cQueueClick(T, tapButton);
    }
    if (secondTap) {
        Hi2cQueueClick(T, 0x01);
    }
}

//
// Called on every poll, report or not: sends a held-back tap click once the
// tap-and-drag window has passed without a new touch.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
VOID
Hi2cPtpTick(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    PHI2C_TRANSLATOR T = Ctx->Translator;

    if (T != NULL && T->LiftPending &&
        (KeQueryInterruptTime() - T->LiftTime) / 10000 >= HI2C_LIFT_CONFIRM_MS) {
        T->LiftPending = FALSE;
        Hi2cProcessFrame(T, T->Frame, 0, T->LiftButton);
        T->LiftTime = 0;
    }

    if (T == NULL || !T->PendingTap) {
        return;
    }
    if ((KeQueryInterruptTime() - T->PendingTapTime) / 10000 >= HI2C_TAP_DRAG_WINDOW_MS) {
        T->PendingTap = FALSE;
        Hi2cQueueClick(T, 0x01);
    }
}

// ---------------------------------------------------------------------------
// Input reports
// ---------------------------------------------------------------------------

//
// While a lift is pending: does the new frame's first contact sit away from
// where the previous touch was?  Then it is a new touch, not a glitch.
//
static BOOLEAN
Hi2cIsNewTouch(
    _In_ PHI2C_TRANSLATOR T
    )
{
    ULONG j;

    for (j = 0; j < T->PrevCount; j++) {
        if (T->Prev[j].Id == T->Frame[0].Id) {
            LONGLONG dx = ((LONGLONG)(T->Frame[0].X - T->Prev[j].X) * T->ScaleX) / 65536;
            LONGLONG dy = ((LONGLONG)(T->Frame[0].Y - T->Prev[j].Y) * T->ScaleY) / 65536;
            return (BOOLEAN)(Hi2cAbs64(dx) + Hi2cAbs64(dy) > HI2C_REJOIN_COUNTS);
        }
    }
    return TRUE;                // different contact id
}

static VOID
Hi2cHandlePtpReport(
    _Inout_ PHI2C_TRANSLATOR T,
    _In_reads_bytes_(Length) const UCHAR *Data,
    _In_ ULONG Length
    )
{
    PHI2C_LAYOUT L = &T->Layout;
    UCHAR         button = 0;
    LONG          contactCount;
    ULONG         slot;

    if (L->PtpButton.BitSize != 0 && Hi2cGetField(Data, Length, &L->PtpButton) != 0) {
        button |= HI2C_BTN_PAD;
    }
    if (L->PtpExtButton[0].BitSize != 0 && Hi2cGetField(Data, Length, &L->PtpExtButton[0]) != 0) {
        button |= HI2C_BTN_EXT_LEFT;
    }
    if (L->PtpExtButton[1].BitSize != 0 && Hi2cGetField(Data, Length, &L->PtpExtButton[1]) != 0) {
        button |= HI2C_BTN_EXT_RIGHT;
    }

    if (L->ContactCount.BitSize != 0) {
        contactCount = Hi2cGetField(Data, Length, &L->ContactCount);
    } else {
        contactCount = (LONG)L->PtpFingers;     // no count: one report = one frame
    }

    //
    // Hybrid reporting: a frame's first report carries the contact count; the
    // following reports of that frame carry 0.
    //
    if (contactCount > 0) {
        T->FrameExpected  = (ULONG)min(contactCount, HI2C_MAX_CONTACTS);
        T->FrameCollected = 0;
        T->FrameCount     = 0;
        T->FrameButton    = button;
    } else if (T->FrameCollected < T->FrameExpected) {
        T->FrameButton |= button;                               // continuation
    } else {
        // Zero contacts: every finger is up.
        T->FrameExpected = T->FrameCollected = T->FrameCount = 0;
        if (T->PrevCount == 0) {
            Hi2cProcessFrame(T, T->Frame, 0, button);
        } else if (T->LiftPending && button != T->LiftButton) {
            //
            // Buttons changed with no finger down: the lift was real.
            //
            T->LiftPending = FALSE;
            Hi2cProcessFrame(T, T->Frame, 0, T->LiftButton);
            T->LiftTime = 0;
            Hi2cProcessFrame(T, T->Frame, 0, button);
        } else if (!T->LiftPending) {
            T->LiftPending = TRUE;          // confirmed by Hi2cPtpTick
            T->LiftButton  = button;
            T->LiftTime    = KeQueryInterruptTime();
        }
        return;
    }

    for (slot = 0; slot < L->PtpFingers && T->FrameCollected < T->FrameExpected; slot++) {
        const HI2C_FINGER_FIELDS *f = &L->Finger[slot];
        BOOLEAN tip;
        BOOLEAN confident;
        ULONG   frameIndex;

        // Contact index within the whole (possibly multi-report) frame.
        frameIndex = T->FrameCollected;
        T->FrameCollected++;

        tip = (BOOLEAN)(Hi2cGetField(Data, Length, &f->Tip) != 0);
        confident = (f->Confidence.BitSize == 0) ||
                    (Hi2cGetField(Data, Length, &f->Confidence) != 0);

        if (tip && !confident) {
            T->SessionPalm = TRUE;
        }

        if (tip && confident && T->FrameCount < HI2C_MAX_CONTACTS) {
            HI2C_CONTACT *c = &T->Frame[T->FrameCount++];

            c->Id = (f->ContactId.BitSize != 0)
                  ? (ULONG)Hi2cGetField(Data, Length, &f->ContactId)
                  : frameIndex;
            c->X  = Hi2cGetField(Data, Length, &f->X);
            c->Y  = Hi2cGetField(Data, Length, &f->Y);
        }
    }

    if (T->FrameCollected >= T->FrameExpected) {
        if (T->FrameCount != 0) {
            if (T->LiftPending) {
                T->LiftPending = FALSE;
                if (Hi2cIsNewTouch(T)) {
                    // Finger came down somewhere else: the lift was real.
                    Hi2cProcessFrame(T, T->Frame, 0, T->LiftButton);
                }
                // else: the 0-contact frame was a glitch
            }
            T->LiftTime = 0;
        } else if (T->PrevCount != 0) {
            if (!T->LiftPending) {
                T->LiftPending = TRUE;
                T->LiftButton  = T->FrameButton;
                T->LiftTime    = KeQueryInterruptTime();
            }
            return;
        }
        Hi2cProcessFrame(T, T->Frame, T->FrameCount, T->FrameButton);
    }
}

static VOID
Hi2cHandleMouseReport(
    _Inout_ PHI2C_TRANSLATOR T,
    _In_reads_bytes_(Length) const UCHAR *Data,
    _In_ ULONG Length
    )
{
    PHI2C_LAYOUT L = &T->Layout;
    UCHAR         buttons = 0;
    LONG          x, y, wheel = 0;
    ULONG         i;

    for (i = 0; i < 3; i++) {
        if (L->MouseButton[i].BitSize != 0 &&
            Hi2cGetField(Data, Length, &L->MouseButton[i]) != 0) {
            buttons |= (UCHAR)(1 << i);
        }
    }
    x = Hi2cGetField(Data, Length, &L->MouseX);
    y = Hi2cGetField(Data, Length, &L->MouseY);
    if (L->MouseWheel.BitSize != 0) {
        wheel = Hi2cGetField(Data, Length, &L->MouseWheel);
    }

    if (buttons != T->LastButtons || x != 0 || y != 0 || wheel != 0) {
        Hi2cQueueMouse(T, buttons, x, y, wheel);
    }
}

//
// Called by the input worker for every non-empty report read from the input
// register.  Report = the bytes after the 2-byte length prefix.  Returns FALSE
// if the report is an exact repeat of the previous one (the panel had nothing
// new), so the caller can stop draining.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
BOOLEAN
Hi2cPtpProcessInput(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_reads_bytes_(Length) const UCHAR *Report,
    _In_ ULONG Length
    )
{
    PHI2C_TRANSLATOR T = Ctx->Translator;
    PHI2C_LAYOUT     L;
    const UCHAR      *data = Report;
    ULONG             dataLen = Length;
    UCHAR             reportId = 0;

    if (T == NULL || Length == 0) {
        return FALSE;
    }
    L = &T->Layout;

    //
    // Stale-report filter: polling without the attention interrupt, many
    // panels just hand back their last report again.
    //
    if (Length <= Ctx->InputBufferLength &&
        Length == T->LastRawLength &&
        RtlCompareMemory(Report, T->LastRaw, Length) == Length) {
        return FALSE;
    }
    if (Length <= Ctx->InputBufferLength) {
        RtlCopyMemory(T->LastRaw, Report, Length);
        T->LastRawLength = (USHORT)Length;
    }

    if (L->UsesReportIds) {
        reportId = Report[0];
        data     = Report + 1;
        dataLen  = Length - 1;
    }

    if (L->HasPtp && reportId == L->PtpReportId) {
        Hi2cHandlePtpReport(T, data, dataLen);
    } else if (L->HasMouse && reportId == L->MouseReportId) {
        Hi2cHandleMouseReport(T, data, dataLen);
    }
    // Anything else (vendor / keyboard collections) is ignored.

    return TRUE;
}

// ---------------------------------------------------------------------------
// Lifetime
// ---------------------------------------------------------------------------

static VOID
Hi2cResetState(
    _Inout_ PHI2C_TRANSLATOR T
    )
{
    T->FrameExpected = T->FrameCollected = T->FrameCount = 0;
    T->FrameButton   = 0;
    T->PrevCount     = 0;
    T->AccX = T->AccY = T->ScrollAcc = 0;
    T->LastDx = T->LastDy = 0;
    T->FreezeFrames  = 0;
    T->PrevButton    = 0;
    T->InSession     = FALSE;
    T->SessionPalm   = FALSE;
    T->PendingTap    = FALSE;
    T->DragActive    = FALSE;
    T->LiftPending   = FALSE;
    T->LiftTime      = 0;
    T->ButtonLatched = 0;
    T->LastButtons   = 0;
    T->LastRawLength = 0;
    T->RingHead      = 0;
    T->RingCount     = 0;
}

//
// Parse the panel's report descriptor; if it has a touchpad or mouse
// collection, create the translator and switch the HID class descriptor over
// to our mouse descriptor.  Failure is not fatal: the driver then passes the
// panel's reports through unchanged, as before.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
NTSTATUS
Hi2cPtpCreate(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    PHI2C_TRANSLATOR T;
    NTSTATUS          status;
    LONGLONG          xRange, yRange, xUm, yUm;

    PAGED_CODE();

    if (Ctx->Translator != NULL || Ctx->ReportDescriptor == NULL) {
        return STATUS_SUCCESS;
    }

    T = (PHI2C_TRANSLATOR)ExAllocatePoolWithTag(NonPagedPool, sizeof(*T),
                                                 HI2C_POOL_TAG);
    if (T == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlZeroMemory(T, sizeof(*T));

    status = Hi2cParseReportDescriptor(Ctx->ReportDescriptor,
                                        Ctx->ReportDescriptorLength,
                                        &T->Layout);
    if (!NT_SUCCESS(status)) {
        Hi2cPrint("Report descriptor has no touchpad or mouse collection; passing reports through");
        ExFreePoolWithTag(T, HI2C_POOL_TAG);
        return status;
    }

    T->LastRaw = (PUCHAR)ExAllocatePoolWithTag(NonPagedPool, Ctx->InputBufferLength,
                                               HI2C_POOL_TAG);
    if (T->LastRaw == NULL) {
        ExFreePoolWithTag(T, HI2C_POOL_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    //
    // Pointer scale: HI2C_COUNTS_PER_MM counts per millimetre of travel.
    // Without physical units assume a 100 x 60 mm pad.
    //
    if (T->Layout.HasPtp) {
        xRange = (LONGLONG)T->Layout.Finger[0].X.LogicalMax - T->Layout.Finger[0].X.LogicalMin;
        yRange = (LONGLONG)T->Layout.Finger[0].Y.LogicalMax - T->Layout.Finger[0].Y.LogicalMin;
        xUm    = T->Layout.XSizeUm ? T->Layout.XSizeUm : 100000;
        yUm    = T->Layout.YSizeUm ? T->Layout.YSizeUm : 60000;

        T->ScaleX = ((LONGLONG)HI2C_COUNTS_PER_MM * xUm * 65536) / (xRange * 1000);
        T->ScaleY = ((LONGLONG)HI2C_COUNTS_PER_MM * yUm * 65536) / (yRange * 1000);
        if (T->ScaleX <= 0) T->ScaleX = 65536;
        if (T->ScaleY <= 0) T->ScaleY = 65536;
    }

    Hi2cPrint("Translator: PTP=%u (report %u, %u fingers, count=%u, button=%u, mode report %u), mouse=%u (report %u), X %ld..%ld (%I64d um), Y %ld..%ld (%I64d um)",
               T->Layout.HasPtp, T->Layout.PtpReportId, T->Layout.PtpFingers,
               T->Layout.ContactCount.BitSize != 0, T->Layout.PtpButton.BitSize != 0,
               T->Layout.InputModeReportId,
               T->Layout.HasMouse, T->Layout.MouseReportId,
               T->Layout.Finger[0].X.LogicalMin, T->Layout.Finger[0].X.LogicalMax, T->Layout.XSizeUm,
               T->Layout.Finger[0].Y.LogicalMin, T->Layout.Finger[0].Y.LogicalMax, T->Layout.YSizeUm);

    Ctx->Translator = T;

    //
    // From now on HIDCLASS sees our mouse descriptor, not the panel's.
    //
    Ctx->HidClassDescriptor.DescriptorList[0].wReportLength =
        (USHORT)sizeof(g_Hi2cMouseReportDescriptor);

    return STATUS_SUCCESS;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
VOID
Hi2cPtpDestroy(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    PAGED_CODE();

    if (Ctx->Translator != NULL) {
        if (Ctx->Translator->LastRaw != NULL) {
            ExFreePoolWithTag(Ctx->Translator->LastRaw, HI2C_POOL_TAG);
        }
        ExFreePoolWithTag(Ctx->Translator, HI2C_POOL_TAG);
        Ctx->Translator = NULL;
    }
}

//
// Every time the panel powers up (start and resume) it is back in mouse mode:
// select PTP mode and enable surface + button reporting.  If that fails the
// panel keeps sending mouse reports, which the translator also handles.
//
_IRQL_requires_max_(PASSIVE_LEVEL)
VOID
Hi2cPtpOnD0Entry(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    PHI2C_TRANSLATOR T = Ctx->Translator;
    PHI2C_LAYOUT     L;
    UCHAR             buf[64];
    ULONG             hdr;
    ULONG             len;
    ULONG             attempt;
    LARGE_INTEGER     delay;
    NTSTATUS          status;

    if (T == NULL) {
        return;
    }
    L = &T->Layout;
    Hi2cResetState(T);

    if (!L->HasPtp || L->InputMode.BitSize == 0) {
        return;
    }

    hdr = L->UsesReportIds ? 1 : 0;

    //
    // Windows reads Contact Count Maximum and the certification blob before
    // selecting PTP mode
    //
    {
        UCHAR  ids[2];
        USHORT sizes[2];
        ULONG  n = 0, k;

        if (L->HasContactMax) { ids[n] = L->ContactMaxReportId; sizes[n++] = L->ContactMaxReportBytes; }
        if (L->HasBlob)       { ids[n] = L->BlobReportId;       sizes[n++] = L->BlobReportBytes; }

        for (k = 0; k < n; k++) {
            ULONG  bufLen = hdr + sizes[k] + 16;
            PUCHAR fb = (PUCHAR)ExAllocatePoolWithTag(NonPagedPool, bufLen, HI2C_POOL_TAG);
            ULONG  got;

            if (fb != NULL) {
                status = Hi2cHidI2cGetReport(Ctx, HIDI2C_REPORT_TYPE_FEATURE, ids[k],
                                              fb, bufLen, &got);
                Hi2cPrint("GET_FEATURE %u: 0x%08X (%u bytes)", ids[k], status, got);
                ExFreePoolWithTag(fb, HI2C_POOL_TAG);
            }
        }
    }

    len = hdr + L->InputModeReportBytes;
    if (len <= sizeof(buf) && L->InputModeReportBytes != 0) {
        RtlZeroMemory(buf, sizeof(buf));
        buf[0] = L->InputModeReportId;
        Hi2cSetField(buf + hdr, L->InputModeReportBytes, &L->InputMode,
                      PTP_INPUT_MODE_TOUCHPAD);
        //
        // A missed input-mode switch leaves the panel in its firmware mouse
        // mode (poor tracking), so retry a NAK.
        //
        for (attempt = 0; ; attempt++) {
            status = Hi2cHidI2cSetReport(Ctx, HIDI2C_REPORT_TYPE_FEATURE,
                                          L->InputModeReportId, buf, len);
            if (NT_SUCCESS(status) || attempt >= 2) {
                break;
            }
            delay.QuadPart = -10 * 10000;   // 10 ms
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
        Hi2cPrint("SET_FEATURE input mode = PTP: 0x%08X", status);
    }

    if (L->SurfaceSwitch.BitSize != 0 || L->ButtonSwitch.BitSize != 0) {
        len = hdr + L->SelectiveReportBytes;
        if (len <= sizeof(buf) && L->SelectiveReportBytes != 0) {
            RtlZeroMemory(buf, sizeof(buf));
            buf[0] = L->SelectiveReportId;
            Hi2cSetField(buf + hdr, L->SelectiveReportBytes, &L->SurfaceSwitch, 1);
            Hi2cSetField(buf + hdr, L->SelectiveReportBytes, &L->ButtonSwitch, 1);
            status = Hi2cHidI2cSetReport(Ctx, HIDI2C_REPORT_TYPE_FEATURE,
                                          L->SelectiveReportId, buf, len);
            Hi2cPrint("SET_FEATURE surface/button switch: 0x%08X", status);
        }
    }
}

//
// TRUE while there is time-based work: a held-back tap click, or mouse
// reports still waiting for a READ_REPORT.
//
BOOLEAN
Hi2cPtpTimerPending(
    _In_ PHI2C_DEVICE_CONTEXT Ctx
    )
{
    PHI2C_TRANSLATOR T = Ctx->Translator;

    return (BOOLEAN)(T != NULL && (T->PendingTap || T->LiftPending || T->RingCount > 0));
}

//
// IOCTL_HID_GET_FEATURE for our own reports (any IRQL: no I2C involved).
//
NTSTATUS
Hi2cPtpGetFeature(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _In_ UCHAR ReportId,
    _Out_writes_bytes_(Length) PUCHAR Buffer,
    _In_ ULONG Length,
    _Out_ PULONG BytesReturned
    )
{
    //
    // No status collection, so no feature reports of our own.
    //
    UNREFERENCED_PARAMETER(Ctx);
    UNREFERENCED_PARAMETER(ReportId);
    UNREFERENCED_PARAMETER(Buffer);
    UNREFERENCED_PARAMETER(Length);

    *BytesReturned = 0;
    return STATUS_NOT_SUPPORTED;
}

//
// The report descriptor HIDCLASS should see.
//
VOID
Hi2cPtpGetReportDescriptor(
    _In_ PHI2C_DEVICE_CONTEXT Ctx,
    _Out_ const UCHAR **Descriptor,
    _Out_ USHORT *Length
    )
{
    if (Ctx->Translator != NULL) {
        *Descriptor = g_Hi2cMouseReportDescriptor;
        *Length     = (USHORT)sizeof(g_Hi2cMouseReportDescriptor);
    } else {
        *Descriptor = Ctx->ReportDescriptor;
        *Length     = Ctx->ReportDescriptorLength;
    }
}
