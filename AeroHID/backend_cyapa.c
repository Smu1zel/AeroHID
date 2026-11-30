/*
* Copyright (c) 2014 The DragonFly Project.  All rights reserved.
*
* This code is derived from software contributed to The DragonFly Project
* by Matthew Dillon <dillon@backplane.com>
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions
* are met:
*
* 1. Redistributions of source code must retain the above copyright
*    notice, this list of conditions and the following disclaimer.
* 2. Redistributions in binary form must reproduce the above copyright
*    notice, this list of conditions and the following disclaimer in
*    the documentation and/or other materials provided with the
*    distribution.
* 3. Neither the name of The DragonFly Project nor the names of its
*    contributors may be used to endorse or promote products derived
*    from this software without specific, prior written permission.
*
* THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
* ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
* LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
* FOR A PARTICULAR PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE
* COPYRIGHT HOLDERS OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
* INCIDENTAL, SPECIAL, EXEMPLARY OR CONSEQUENTIAL DAMAGES (INCLUDING,
* BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
* LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
* AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
* OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
* OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
* SUCH DAMAGE.
*/

/*
* Portions of this file are derived from crostouchpad4 (Apache License 2.0).
* Copyright (c) 2016, CoolStar 
* Modified by Lynden Lewis for AeroHID (2026).
*/

#include "aero_hid.h"

#define CYAPA_I2C_ADDRESS           0x67

#define CYAPA_CMD_DEV_STATUS        0x00
#define CYAPA_CMD_SOFT_RESET        0x28
#define CYAPA_CMD_POWER_MODE        0x29
#define CYAPA_CMD_QUERY_CAPS        0x2A

#define CYAPA_STAT_RUNNING          0x80
#define CYAPA_ERROR_BOOTLOADER      0x20
#define CYAPA_FNGR_DATA_VALID       0x08

#define CYAPA_POWER_MODE_FULL       (0x3F << 2)

#pragma pack(push, 1)
typedef struct _CYAPA_BOOT_REGS {
    UCHAR stat;
    UCHAR boot;
    UCHAR error;
} CYAPA_BOOT_REGS;

typedef struct _CYAPA_CAPS {
    UCHAR ProdIdA[5];
    UCHAR ProdIdB[6];
    UCHAR ProdIdC[2];
    UCHAR Reserved[6];
    UCHAR Buttons;
    UCHAR Gen;
    UCHAR MaxAbsXyHigh;
    UCHAR MaxAbsXLow;
    UCHAR MaxAbsYLow;
    UCHAR PhySizXyHigh;
    UCHAR PhySizXLow;
    UCHAR PhySizYLow;
} CYAPA_CAPS;

typedef struct _CYAPA_TOUCH_RECORD {
    UCHAR xy_high;
    UCHAR x_low;
    UCHAR y_low;
    UCHAR pressure;
    UCHAR id;
} CYAPA_TOUCH_RECORD;

typedef struct _CYAPA_REGS {
    UCHAR stat;
    UCHAR fngr;
    CYAPA_TOUCH_RECORD touch[5];
} CYAPA_REGS;
#pragma pack(pop)

#define CYAPA_GET_X(t) \
    ((int)((((t).xy_high << 4) & 0x0F00) | (t).x_low))

#define CYAPA_GET_Y(t) \
    ((int)((((t).xy_high << 8) & 0x0F00) | (t).y_low))

static const UCHAR g_BlExit[] = {
    0x00, 0xff, 0xa5, 0x00, 0x01,
    0x02, 0x03, 0x04, 0x05, 0x06, 0x07
};

static const UCHAR g_BlDeactivate[] = {
    0x00, 0xff, 0x3b, 0x00, 0x01,
    0x02, 0x03, 0x04, 0x05, 0x06, 0x07
};

static NTSTATUS CyapaProbeAndInit(_In_ PAERO_HID_CONTEXT Context)
{
    NTSTATUS status;
    CYAPA_BOOT_REGS boot;
    CYAPA_CAPS caps;
    UCHAR currentPower = 0;
    UCHAR powerMode = CYAPA_POWER_MODE_FULL;

    Context->I2cAddress = CYAPA_I2C_ADDRESS;
    Context->MaxX = 870;
    Context->MaxY = 480;

    //
    // Check if trackpad is in bootloader mode and needs an exit command
    //
    RtlZeroMemory(&boot, sizeof(boot));
    status = AeroIoReadRegister(
        Context->AeroIoTarget,
        Context->I2cAddress,
        CYAPA_CMD_DEV_STATUS,
        &boot,
        sizeof(boot));

    if (NT_SUCCESS(status) && (boot.stat & CYAPA_STAT_RUNNING) == 0) {
        AeroHidPrint("Trackpad in bootloader mode (stat=0x%02X, error=0x%02X). Exiting bootloader...",
            boot.stat, boot.error);

        if (boot.error & CYAPA_ERROR_BOOTLOADER) {
            (VOID)AeroIoWriteRegister(
                Context->AeroIoTarget,
                Context->I2cAddress,
                CYAPA_CMD_DEV_STATUS,
                g_BlDeactivate,
                sizeof(g_BlDeactivate));
        } else {
            (VOID)AeroIoWriteRegister(
                Context->AeroIoTarget,
                Context->I2cAddress,
                CYAPA_CMD_DEV_STATUS,
                g_BlExit,
                sizeof(g_BlExit));
        }

        // Wait 100ms at PASSIVE_LEVEL for firmware to transition to operational mode
        LARGE_INTEGER delay;
        delay.QuadPart = -100 * 10000; // 100ms
        KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }

    //
    // Query hardware capabilities from Cypress trackpad
    //
    RtlZeroMemory(&caps, sizeof(caps));
    status = AeroIoReadRegister(
        Context->AeroIoTarget,
        Context->I2cAddress,
        CYAPA_CMD_QUERY_CAPS,
        &caps,
        sizeof(caps));

    if (!NT_SUCCESS(status)) {
        AeroHidPrint("Failed to read Cypress capabilities: 0x%08X", status);
        return status;
    }

    if (RtlCompareMemory(caps.ProdIdA, "CYTRA", 5) == 5) {
        Context->MaxX = (USHORT)(((caps.MaxAbsXyHigh << 4) & 0x0F00) | caps.MaxAbsXLow);
        Context->MaxY = (USHORT)(((caps.MaxAbsXyHigh << 8) & 0x0F00) | caps.MaxAbsYLow);

        AeroHidPrint("Cypress trackpad detected: %5.5s-%6.6s res=%dx%d",
            caps.ProdIdA, caps.ProdIdB, Context->MaxX, Context->MaxY);
    } else {
        AeroHidPrint("Unknown Cypress Product ID, using default dimensions (870x480)");
    }

    //
    // Set power mode to FULL (preserve lower 2 bits)
    //
    status = AeroIoReadRegister(
        Context->AeroIoTarget,
        Context->I2cAddress,
        CYAPA_CMD_POWER_MODE,
        &currentPower,
        1);

    if (NT_SUCCESS(status)) {
        powerMode = (currentPower & ~0xFC) | CYAPA_POWER_MODE_FULL;
    }

    status = AeroIoWriteRegister(
        Context->AeroIoTarget,
        Context->I2cAddress,
        CYAPA_CMD_POWER_MODE,
        &powerMode,
        1);

    if (!NT_SUCCESS(status)) {
        AeroHidPrint("Failed to set Cypress power mode: 0x%08X", status);
        return status;
    }

    Context->HardwareReady = TRUE;
    AeroHidPrint("Cypress APA hardware initialized successfully");
    return STATUS_SUCCESS;
}

static VOID CyapaPoll(_In_ PAERO_HID_CONTEXT Context)
{
    NTSTATUS status;
    CYAPA_REGS regs;
    AERO_MOUSE_REPORT report;
    int nfingers;
    BOOLEAN physicalButton;
    BOOLEAN dataValid;

    if (!Context->HardwareReady || Context->AeroIoTarget == NULL) {
        return;
    }

    RtlZeroMemory(&regs, sizeof(regs));
    status = AeroIoReadRegister(
        Context->AeroIoTarget,
        Context->I2cAddress,
        CYAPA_CMD_DEV_STATUS,
        &regs,
        sizeof(regs));

    if (!NT_SUCCESS(status)) {
        return;
    }

    // Verify trackpad is in operational mode (CYAPA_STAT_RUNNING)
    if ((regs.stat & CYAPA_STAT_RUNNING) == 0) {
        return;
    }

    RtlZeroMemory(&report, sizeof(report));
    report.ReportID = REPORTID_MOUSE;

    nfingers = (regs.fngr >> 4) & 0x0F;
    dataValid = ((regs.fngr & CYAPA_FNGR_DATA_VALID) != 0);
    physicalButton = ((regs.fngr & 0x01) != 0);

    //
    // Physical Button Handling
    //
    if (physicalButton) {
        if (nfingers >= 2) {
            report.Buttons |= 0x02; // Right click
        } else {
            report.Buttons |= 0x01; // Left click
        }
    }

    //
    // Touch Navigation Handling
    //
    if (nfingers == 1 && dataValid) {
        UCHAR touchId = regs.touch[0].id;
        int currX = CYAPA_GET_X(regs.touch[0]);
        int currY = CYAPA_GET_Y(regs.touch[0]);

        Context->ScrollDown = FALSE;

        if (Context->FingerDown && Context->LastTouchId == touchId) {
            int dx = currX - Context->LastFingerX;
            int dy = currY - Context->LastFingerY;

            Context->LastFingerX = currX;
            Context->LastFingerY = currY;

            // Deadband filter: suppress 1-unit noise when finger is stationary
            if (dx >= -1 && dx <= 1) dx = 0;
            if (dy >= -1 && dy <= 1) dy = 0;

            Context->AccumX += dx;
            Context->AccumY += dy;

            int sendX = Context->AccumX;
            int sendY = Context->AccumY;

            if (sendX > 127) sendX = 127;
            if (sendX < -127) sendX = -127;
            if (sendY > 127) sendY = 127;
            if (sendY < -127) sendY = -127;

            report.dX = (CHAR)sendX;
            report.dY = (CHAR)sendY;

            Context->AccumX -= sendX;
            Context->AccumY -= sendY;
        } else {
            Context->FingerDown = TRUE;
            Context->LastTouchId = touchId;
            Context->LastFingerX = currX;
            Context->LastFingerY = currY;
            Context->AccumX = 0;
            Context->AccumY = 0;

            AeroHidPrint("TouchDown: id=%u raw=[%d,%d]", (ULONG)touchId, currX, currY);
        }
    } else if (nfingers == 2 && dataValid) {
        int y0 = CYAPA_GET_Y(regs.touch[0]);
        int y1 = CYAPA_GET_Y(regs.touch[1]);
        int avgY = (y0 + y1) / 2;

        Context->FingerDown = FALSE;
        Context->AccumX = 0;
        Context->AccumY = 0;

        if (Context->ScrollDown) {
            int diffY = avgY - Context->LastScrollY;
            if (diffY > 15) {
                report.Wheel = -1; // Scroll down
                Context->LastScrollY = avgY;
            } else if (diffY < -15) {
                report.Wheel = 1;  // Scroll up
                Context->LastScrollY = avgY;
            }
        } else {
            Context->ScrollDown = TRUE;
            Context->LastScrollY = avgY;
        }
    } else {
        if (Context->FingerDown) {
            AeroHidPrint("TouchUp: last=[%d,%d]", Context->LastFingerX, Context->LastFingerY);
        }
        Context->FingerDown = FALSE;
        Context->ScrollDown = FALSE;
        Context->AccumX = 0;
        Context->AccumY = 0;
    }

    AeroHidDispatchMouseReport(Context, &report);
}

AERO_BACKEND g_CyapaBackend = {
    "Cypress APA Gen3 (C720)",
    CyapaProbeAndInit,
    CyapaPoll
};
