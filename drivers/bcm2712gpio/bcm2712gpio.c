/*
 * RasPutWin - BCM2712 SoC GPIO & Pinmux Driver (bcm2712gpio.sys)
 *
 * Drives both BCM2712 BRCMSTB UPG GPIO + Pinctrl controllers on Raspberry Pi 5:
 *   - ACPI\BRCM2710\0 (GIO0: Main 54-pin SoC GPIO @ 0x107d508500 + Pinctrl @ 0x107d504100)
 *       * GPIO 20: Power button input
 *       * GPIO 24..27: UARTA (RTS, CTS, TXD, RXD) muxed to CYW43455 Bluetooth 5.0
 *       * GPIO 28: WL_ON (active-high CYW43455 WLAN regulator enable)
 *       * GPIO 29: BT_ON / BT_SHUTDOWN (active-high CYW43455 Bluetooth enable)
 *   - ACPI\BRCM271A\0 (GIOA: Always-On SoC GPIO @ 0x107d517c00 + AON Pinctrl @ 0x107d510700)
 *       * AON GPIO 3: SD 1.8V signaling switch
 *       * AON GPIO 5: microSD card detect
 *       * AON GPIO 9: Activity LED
 *
 * Supports both BCM2712 C0/C1 and D0 silicon steppings automatically via _CRS
 * pinctrl aperture size (0x30 = C0/C1, 0x20 = D0 on GIO0; 0x20 = C0/C1, 0x1C = D0 on GIOA).
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <wdmsec.h>
#include <intrin.h>
#include "../include/rasputwin_hw.h"

/* brcmstb-gpio per-bank register layout (32 bytes per bank) */
#define GIO_BANK_STRIDE         0x20UL
#define GIO_ODEN_OFFSET         0x00UL  /* 0 = totem-pole push-pull, 1 = open-drain */
#define GIO_DATA_OFFSET         0x04UL  /* Read pin level / Write output latch */
#define GIO_IODIR_OFFSET        0x08UL  /* 0 = OUTPUT, 1 = INPUT */
#define GIO_MASK_OFFSET         0x14UL
#define GIO_STAT_OFFSET         0x1CUL

#define GIO_REG(bank, off)      (((ULONG)(bank) * GIO_BANK_STRIDE) + (off))

/* BCM2712 pinctrl pull bias values (2 bits per pin) */
#define BCM2712_PULL_NONE       0UL
#define BCM2712_PULL_UP         2UL
#define BCM2712_PULL_MASK       3UL

/* Protected GIOA microSD voltage & card-detect lines */
#define BCM2712_GIOA_PIN_SD_1V8 3UL
#define BCM2712_GIOA_PIN_SD_CD  5UL

/* BCM2712 GIO0 physical base for early BOOT_START CYW43455 POR */
#define BCM2712_GIO0_PHYS                       0x107D508500ULL
#define BCM2712_GIO0_BANK0_MAP_SIZE             0x40UL

/* BCM2712 SDIO2 host & config block (CYW43455 WLAN @ 0x1001100000 / 0x1001100400) */
#define BCM2712_SDIO2_HOST_PHYS                 0x1001100000ULL
#define BCM2712_SDIO2_HOST_SIZE                 0x40UL
#define SDIO_HOST_POWER_CONTROL_OFFSET          0x29UL
#define SDIO_HOST_CLOCK_CONTROL_OFFSET          0x2CUL
#define SDIO_HOST_SOFTWARE_RESET_OFFSET         0x2FUL
#define BCM2712_SDIO2_CFG_PHYS                  0x1001100400ULL
#define BCM2712_SDIO2_CFG_SIZE                  0x200UL
#define SDIO_CFG_CTRL_OFFSET                    0x000UL
#define  SDIO_CFG_CTRL_SDCD_N_TEST_LEV          (1UL << 30)
#define  SDIO_CFG_CTRL_SDCD_N_TEST_EN           (1UL << 31)
#define SDIO_CFG_SD_PIN_SEL_OFFSET              0x044UL
#define SDIO_CFG_CQ_CAPABILITY_OFFSET           0x04CUL
#define  SDIO_CFG_CQ_CAPABILITY_200MHZ          ((3UL << 12) | 200UL)
#define SDIO_CFG_MAX_50MHZ_MODE_OFFSET          0x1ACUL

static VOID Bcm2712GpioBootPorCyw43455(VOID);
static VOID Bcm2712GpioInitSdio2Cfg(_In_ BOOLEAN FromDriverEntry);

typedef struct _BCM2712_GPIO_CONTEXT {
    WDFSPINLOCK       HwLock;
    PUCHAR            GioBase;
    SIZE_T            GioLength;
    ULONGLONG         GioPhys;
    PUCHAR            PinctrlBase;
    SIZE_T            PinctrlLength;
    ULONGLONG         PinctrlPhys;
    BOOLEAN           IsAon;
    BOOLEAN           IsSteppingD0;
    BOOLEAN           InterfacesCreated;
    ULONG             MaxPins;
} BCM2712_GPIO_CONTEXT, *PBCM2712_GPIO_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BCM2712_GPIO_CONTEXT, Bcm2712GpioGetContext)

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD Bcm2712GpioEvtDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE Bcm2712GpioEvtPrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE Bcm2712GpioEvtReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY Bcm2712GpioEvtD0Entry;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL Bcm2712GpioEvtIoDeviceControl;

static __forceinline ULONG
GioRead32(
    _In_ PBCM2712_GPIO_CONTEXT Ctx,
    _In_ ULONG Offset
    )
{
    ULONG val = READ_REGISTER_ULONG((volatile ULONG *)(Ctx->GioBase + Offset));
    __dmb(_ARM64_BARRIER_OSH);
    return val;
}

static __forceinline VOID
GioWrite32(
    _In_ PBCM2712_GPIO_CONTEXT Ctx,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
    __dmb(_ARM64_BARRIER_OSHST);
    WRITE_REGISTER_ULONG((volatile ULONG *)(Ctx->GioBase + Offset), Value);
    __dsb(_ARM64_BARRIER_OSHST);
}

static __forceinline ULONG
PinctrlRead32(
    _In_ PBCM2712_GPIO_CONTEXT Ctx,
    _In_ ULONG Offset
    )
{
    ULONG val = READ_REGISTER_ULONG((volatile ULONG *)(Ctx->PinctrlBase + Offset));
    __dmb(_ARM64_BARRIER_OSH);
    return val;
}

static __forceinline VOID
PinctrlWrite32(
    _In_ PBCM2712_GPIO_CONTEXT Ctx,
    _In_ ULONG Offset,
    _In_ ULONG Value
    )
{
    __dmb(_ARM64_BARRIER_OSHST);
    WRITE_REGISTER_ULONG((volatile ULONG *)(Ctx->PinctrlBase + Offset), Value);
    __dsb(_ARM64_BARRIER_OSHST);
}

static VOID
Bcm2712GpioSetPinLocked(
    _In_ PBCM2712_GPIO_CONTEXT Ctx,
    _In_ ULONG Pin,
    _In_ BOOLEAN IsOutput,
    _In_ BOOLEAN High
    )
{
    ULONG bank = Pin >> 5;
    ULONG bit  = 1UL << (Pin & 31UL);
    ULONG oden, data, iodir;

    if (((SIZE_T)bank * (SIZE_T)GIO_BANK_STRIDE + (SIZE_T)GIO_STAT_OFFSET) >= (SIZE_T)Ctx->GioLength) {
        return;
    }

    oden  = GioRead32(Ctx, GIO_REG(bank, GIO_ODEN_OFFSET));
    data  = GioRead32(Ctx, GIO_REG(bank, GIO_DATA_OFFSET));
    iodir = GioRead32(Ctx, GIO_REG(bank, GIO_IODIR_OFFSET));

    if (IsOutput) {
        if (High &&
            (oden & bit) == 0UL &&
            (iodir & bit) == 0UL &&
            (data & bit) != 0UL) {
            return;
        }
        oden &= ~bit; /* totem-pole push-pull */
        if (High) {
            data |= bit;
        } else {
            data &= ~bit;
        }
        iodir &= ~bit; /* 0 = output */

        GioWrite32(Ctx, GIO_REG(bank, GIO_ODEN_OFFSET), oden);
        GioWrite32(Ctx, GIO_REG(bank, GIO_DATA_OFFSET), data);
        GioWrite32(Ctx, GIO_REG(bank, GIO_IODIR_OFFSET), iodir);
    } else {
        iodir |= bit; /* 1 = input */
        GioWrite32(Ctx, GIO_REG(bank, GIO_IODIR_OFFSET), iodir);
    }
}

static VOID
Bcm2712GpioGetPinLocked(
    _In_ PBCM2712_GPIO_CONTEXT Ctx,
    _In_ ULONG Pin,
    _Out_ PULONG IsOutput,
    _Out_ PULONG Level
    )
{
    ULONG bank = Pin >> 5;
    ULONG bit  = 1UL << (Pin & 31UL);
    ULONG data, iodir;

    if (((SIZE_T)bank * (SIZE_T)GIO_BANK_STRIDE + (SIZE_T)GIO_STAT_OFFSET) >= (SIZE_T)Ctx->GioLength) {
        *IsOutput = 0UL;
        *Level    = 0UL;
        return;
    }

    data  = GioRead32(Ctx, GIO_REG(bank, GIO_DATA_OFFSET));
    iodir = GioRead32(Ctx, GIO_REG(bank, GIO_IODIR_OFFSET));

    *IsOutput = ((iodir & bit) == 0) ? 1UL : 0UL;
    *Level    = ((data & bit) != 0) ? 1UL : 0UL;
}

/*
 * Configure GIO0 wireless pinmux & pull-ups matching bcm2712.dtsi uarta_24_pins
 * + wl_on_pins (GPIO 28) + bt_shutdown_pins (GPIO 29):
 *   - C0/C1 (PinctrlLength == 0x30):
 *       Mux reg = 3 * 4 = 0x0C, shifts 0,4,8,12,16,20:
 *         GPIO 24 (RTS): fsel = 3 (uart0), pull = NONE  (reg 9*4=0x24, shift 2)
 *         GPIO 25 (CTS): fsel = 4 (uart0), pull = UP    (reg 9*4=0x24, shift 4)
 *         GPIO 26 (TXD): fsel = 4 (uart0), pull = NONE  (reg 9*4=0x24, shift 6)
 *         GPIO 27 (RXD): fsel = 4 (uart0), pull = UP    (reg 9*4=0x24, shift 8)
 *         GPIO 28 (WL):  fsel = 0 (gpio)
 *         GPIO 29 (BT):  fsel = 0 (gpio)
 *   - D0 (PinctrlLength == 0x20):
 *       Mux reg = 2 * 4 = 0x08, shifts 0,4,8,12,16,20:
 *         GPIO 24..27:   fsel = 4 (uart0)
 *         GPIO 28..29:   fsel = 0 (gpio)
 *       Pull reg = 5 * 4 = 0x14, shifts 12,14,16,18:
 *         GPIO 24: NONE, GPIO 25: UP, GPIO 26: NONE, GPIO 27: UP
 */
static VOID
Bcm2712GpioInitWirelessPinsLocked(
    _In_ PBCM2712_GPIO_CONTEXT Ctx,
    _In_ BOOLEAN DriveWlOnHigh
    )
{
    ULONG muxRegOff;
    ULONG muxVal;
    ULONG pullRegOff;
    ULONG pullVal;

    if (Ctx->IsAon || Ctx->PinctrlBase == NULL) {
        return;
    }

    if (Ctx->IsSteppingD0) {
        muxRegOff  = 0x08UL;
        pullRegOff = 0x14UL;
        if ((pullRegOff + sizeof(ULONG)) <= Ctx->PinctrlLength) {
            pullVal = PinctrlRead32(Ctx, pullRegOff);
            pullVal &= ~((BCM2712_PULL_MASK << 12) |
                         (BCM2712_PULL_MASK << 14) |
                         (BCM2712_PULL_MASK << 16) |
                         (BCM2712_PULL_MASK << 18));
            pullVal |= ((BCM2712_PULL_NONE << 12) |
                        (BCM2712_PULL_UP   << 14) |
                        (BCM2712_PULL_NONE << 16) |
                        (BCM2712_PULL_UP   << 18));
            PinctrlWrite32(Ctx, pullRegOff, pullVal);
        }

        if ((muxRegOff + sizeof(ULONG)) <= Ctx->PinctrlLength) {
            muxVal = PinctrlRead32(Ctx, muxRegOff);
            muxVal &= ~0x00FFFFFFUL; /* Clear nibbles 0..5 (GPIO 24..29) */
            muxVal |= (4UL << 0) | (4UL << 4) | (4UL << 8) | (4UL << 12); /* 28,29 = 0 (gpio) */
            PinctrlWrite32(Ctx, muxRegOff, muxVal);
        }
    } else {
        muxRegOff  = 0x0CUL;
        pullRegOff = 0x24UL;
        if ((pullRegOff + sizeof(ULONG)) <= Ctx->PinctrlLength) {
            pullVal = PinctrlRead32(Ctx, pullRegOff);
            pullVal &= ~((BCM2712_PULL_MASK << 2) |
                         (BCM2712_PULL_MASK << 4) |
                         (BCM2712_PULL_MASK << 6) |
                         (BCM2712_PULL_MASK << 8));
            pullVal |= ((BCM2712_PULL_NONE << 2) |
                        (BCM2712_PULL_UP   << 4) |
                        (BCM2712_PULL_NONE << 6) |
                        (BCM2712_PULL_UP   << 8));
            PinctrlWrite32(Ctx, pullRegOff, pullVal);
        }

        if ((muxRegOff + sizeof(ULONG)) <= Ctx->PinctrlLength) {
            muxVal = PinctrlRead32(Ctx, muxRegOff);
            muxVal &= ~0x00FFFFFFUL; /* Clear nibbles 0..5 (GPIO 24..29) */
            muxVal |= (3UL << 0) | (4UL << 4) | (4UL << 8) | (4UL << 12); /* 28,29 = 0 (gpio) */
            PinctrlWrite32(Ctx, muxRegOff, muxVal);
        }
    }

    /* Initialize BT_ON (GPIO 29) HIGH and WL_ON (GPIO 28) per caller's POR phase */
    Bcm2712GpioSetPinLocked(Ctx, BCM2712_GIO0_PIN_WL_ON, TRUE, DriveWlOnHigh);
    Bcm2712GpioSetPinLocked(Ctx, BCM2712_GIO0_PIN_BT_ON, TRUE, TRUE);
}

_Use_decl_annotations_
NTSTATUS
DriverEntry(
    PDRIVER_OBJECT DriverObject,
    PUNICODE_STRING RegistryPath
    )
{
    WDF_DRIVER_CONFIG config;
    NTSTATUS status;

    WDF_DRIVER_CONFIG_INIT(&config, Bcm2712GpioEvtDeviceAdd);
    status = WdfDriverCreate(DriverObject,
                             RegistryPath,
                             WDF_NO_OBJECT_ATTRIBUTES,
                             &config,
                             WDF_NO_HANDLE);
    if (NT_SUCCESS(status)) {
        /*
         * Perform deterministic CYW43455 WL_ON/BT_ON hardware POR and configure
         * SDIO2 at Boot Bus Extender phase before sdbus.sys probes ACPI\BRCM5D12\1.
         */
        Bcm2712GpioBootPorCyw43455();
        Bcm2712GpioInitSdio2Cfg(TRUE);
    }
    return status;
}

_Use_decl_annotations_
NTSTATUS
Bcm2712GpioEvtDeviceAdd(
    WDFDRIVER Driver,
    PWDFDEVICE_INIT DeviceInit
    )
{
    NTSTATUS status;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_IO_QUEUE_CONFIG queueConfig;
    WDFDEVICE device;
    PBCM2712_GPIO_CONTEXT ctx;

    UNREFERENCED_PARAMETER(Driver);

    WdfDeviceInitSetDeviceType(DeviceInit, FILE_DEVICE_RASPUTWIN_BCMGPIO);
    WdfDeviceInitSetIoType(DeviceInit, WdfDeviceIoBuffered);
    WdfDeviceInitSetExclusive(DeviceInit, FALSE);
    WdfDeviceInitSetCharacteristics(DeviceInit, FILE_AUTOGENERATED_DEVICE_NAME, FALSE);
    status = WdfDeviceInitAssignSDDLString(DeviceInit, &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDevicePrepareHardware = Bcm2712GpioEvtPrepareHardware;
    pnpCallbacks.EvtDeviceReleaseHardware = Bcm2712GpioEvtReleaseHardware;
    pnpCallbacks.EvtDeviceD0Entry         = Bcm2712GpioEvtD0Entry;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, BCM2712_GPIO_CONTEXT);
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = Bcm2712GpioGetContext(device);
    RtlZeroMemory(ctx, sizeof(*ctx));

    {
        WDF_OBJECT_ATTRIBUTES lockAttrs;
        WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
        lockAttrs.ParentObject = device;
        status = WdfSpinLockCreate(&lockAttrs, &ctx->HwLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchParallel);
    queueConfig.EvtIoDeviceControl = Bcm2712GpioEvtIoDeviceControl;
    status = WdfIoQueueCreate(device, &queueConfig, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Bcm2712GpioEvtPrepareHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesRaw,
    WDFCMRESLIST ResourcesTranslated
    )
{
    PBCM2712_GPIO_CONTEXT ctx = Bcm2712GpioGetContext(Device);
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    ULONG memIndex = 0;
    ULONG i;
    NTSTATUS status;
    UNICODE_STRING symLink;

    UNREFERENCED_PARAMETER(ResourcesRaw);

    for (i = 0; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc = WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        if (desc == NULL) {
            continue;
        }

        if (desc->Type == CmResourceTypeMemory) {
            if (memIndex == 0) {
                ctx->GioPhys   = (ULONGLONG)desc->u.Memory.Start.QuadPart;
                ctx->GioLength = desc->u.Memory.Length;
                ctx->GioBase   = (PUCHAR)MmMapIoSpaceEx(desc->u.Memory.Start,
                                                        desc->u.Memory.Length,
                                                        PAGE_READWRITE | PAGE_NOCACHE);
                if (ctx->GioBase == NULL) {
                    return STATUS_INSUFFICIENT_RESOURCES;
                }
            } else if (memIndex == 1) {
                ctx->PinctrlPhys   = (ULONGLONG)desc->u.Memory.Start.QuadPart;
                ctx->PinctrlLength = desc->u.Memory.Length;
                ctx->PinctrlBase   = (PUCHAR)MmMapIoSpaceEx(desc->u.Memory.Start,
                                                            desc->u.Memory.Length,
                                                            PAGE_READWRITE | PAGE_NOCACHE);
                if (ctx->PinctrlBase == NULL) {
                    if (ctx->GioBase != NULL) {
                        MmUnmapIoSpace(ctx->GioBase, ctx->GioLength);
                        ctx->GioBase   = NULL;
                        ctx->GioLength = 0;
                    }
                    return STATUS_INSUFFICIENT_RESOURCES;
                }
            }
            memIndex++;
        }
    }

    if (ctx->GioBase == NULL || ctx->GioLength < (2UL * GIO_BANK_STRIDE)) {
        if (ctx->PinctrlBase != NULL) {
            MmUnmapIoSpace(ctx->PinctrlBase, ctx->PinctrlLength);
            ctx->PinctrlBase   = NULL;
            ctx->PinctrlLength = 0;
        }
        if (ctx->GioBase != NULL) {
            MmUnmapIoSpace(ctx->GioBase, ctx->GioLength);
            ctx->GioBase   = NULL;
            ctx->GioLength = 0;
        }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    /* Distinguish GIOA (0x107d517c00) vs GIO0 (0x107d508500) */
    ctx->IsAon = ((ctx->GioPhys & 0xFFFFFUL) == 0x17C00UL) ? TRUE : FALSE;
    if (ctx->IsAon) {
        ctx->IsSteppingD0 = (ctx->PinctrlLength == 0x1CUL) ? TRUE : FALSE;
        ctx->MaxPins      = 38UL;
        if (!ctx->InterfacesCreated) {
            RtlInitUnicodeString(&symLink, BCM2712_GPIO_AON_SYMLINK_KERNEL);
            status = WdfDeviceCreateSymbolicLink(Device, &symLink);
            if (!NT_SUCCESS(status)) {
                return status;
            }
            ctx->InterfacesCreated = TRUE;
        }
    } else {
        ctx->IsSteppingD0 = (ctx->PinctrlLength == 0x20UL) ? TRUE : FALSE;
        ctx->MaxPins      = 54UL;
        if (!ctx->InterfacesCreated) {
            RtlInitUnicodeString(&symLink, BCM2712_GPIO_SYMLINK_KERNEL);
            status = WdfDeviceCreateSymbolicLink(Device, &symLink);
            if (!NT_SUCCESS(status)) {
                return status;
            }
            status = WdfDeviceCreateDeviceInterface(Device, &GUID_DEVINTERFACE_BCM2712_GPIO, NULL);
            if (!NT_SUCCESS(status)) {
                return status;
            }
            ctx->InterfacesCreated = TRUE;
        }
    }

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Bcm2712GpioEvtReleaseHardware(
    WDFDEVICE Device,
    WDFCMRESLIST ResourcesTranslated
    )
{
    PBCM2712_GPIO_CONTEXT ctx = Bcm2712GpioGetContext(Device);
    PUCHAR oldPinctrl = NULL, oldGio = NULL;
    SIZE_T oldPinctrlLen = 0, oldGioLen = 0;

    UNREFERENCED_PARAMETER(ResourcesTranslated);

    WdfSpinLockAcquire(ctx->HwLock);
    oldPinctrl    = ctx->PinctrlBase;
    oldPinctrlLen = ctx->PinctrlLength;
    ctx->PinctrlBase   = NULL;
    ctx->PinctrlLength = 0;

    oldGio    = ctx->GioBase;
    oldGioLen = ctx->GioLength;
    ctx->GioBase   = NULL;
    ctx->GioLength = 0;
    WdfSpinLockRelease(ctx->HwLock);

    if (oldPinctrl != NULL) {
        MmUnmapIoSpace(oldPinctrl, oldPinctrlLen);
    }
    if (oldGio != NULL) {
        MmUnmapIoSpace(oldGio, oldGioLen);
    }

    return STATUS_SUCCESS;
}

static VOID
Bcm2712GpioBootPorCyw43455(
    VOID
    )
{
    PHYSICAL_ADDRESS pa, hostPa;
    PUCHAR gio0;
    PUCHAR sdioHost;
    ULONG wlBit = (1UL << BCM2712_GIO0_PIN_WL_ON);
    ULONG btBit = (1UL << BCM2712_GIO0_PIN_BT_ON);
    ULONG mask = wlBit | btBit;
    ULONG oden, data, iodir;
    BOOLEAN sdioHostActive = FALSE;
    BOOLEAN pulseBtOn = FALSE;
    ULONG pulseMask;
    LARGE_INTEGER delay;

    pa.QuadPart = (LONGLONG)BCM2712_GIO0_PHYS;
    gio0 = (PUCHAR)MmMapIoSpaceEx(pa, BCM2712_GIO0_BANK0_MAP_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (gio0 == NULL) {
        return;
    }

    hostPa.QuadPart = (LONGLONG)BCM2712_SDIO2_HOST_PHYS;
    sdioHost = (PUCHAR)MmMapIoSpaceEx(hostPa, BCM2712_SDIO2_HOST_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (sdioHost != NULL) {
        USHORT clkCtl = READ_REGISTER_USHORT((volatile USHORT *)(sdioHost + SDIO_HOST_CLOCK_CONTROL_OFFSET));
        UCHAR pwrCtl = READ_REGISTER_UCHAR((volatile UCHAR *)(sdioHost + SDIO_HOST_POWER_CONTROL_OFFSET));
        __dmb(_ARM64_BARRIER_OSH);
        if (clkCtl != 0 || pwrCtl != 0) {
            sdioHostActive = TRUE;
        }
    }

    oden  = READ_REGISTER_ULONG((volatile ULONG *)(gio0 + GIO_ODEN_OFFSET));
    data  = READ_REGISTER_ULONG((volatile ULONG *)(gio0 + GIO_DATA_OFFSET));
    iodir = READ_REGISTER_ULONG((volatile ULONG *)(gio0 + GIO_IODIR_OFFSET));
    __dmb(_ARM64_BARRIER_OSH);

    /*
     * Fast zero-sleep path: RasPutWin UEFI (RpiPlatformDxe Peripherals.c) already
     * quiesced SDIO2_HOST and pulsed WL_ON & BT_ON totem-pole LOW -> HIGH during
     * UEFI DXE seconds before winload.efi started. If pins are already push-pull
     * HIGH and SDIO2_HOST is quiescent, do NOT glitch WL_ON or stall boot.
     */
    if ((oden & mask) == 0UL && (iodir & mask) == 0UL &&
        (data & mask) == mask && !sdioHostActive) {
        if (sdioHost != NULL) {
            MmUnmapIoSpace(sdioHost, BCM2712_SDIO2_HOST_SIZE);
        }
        MmUnmapIoSpace(gio0, BCM2712_GIO0_BANK0_MAP_SIZE);
        return;
    }

    /* Quiesce SDIO2_HOST first so SD lines do not fight WL_ON bootstrap sampling */
    if (sdioHost != NULL) {
        WRITE_REGISTER_USHORT((volatile USHORT *)(sdioHost + SDIO_HOST_CLOCK_CONTROL_OFFSET), 0);
        WRITE_REGISTER_UCHAR((volatile UCHAR *)(sdioHost + SDIO_HOST_POWER_CONTROL_OFFSET), 0);
        WRITE_REGISTER_UCHAR((volatile UCHAR *)(sdioHost + SDIO_HOST_SOFTWARE_RESET_OFFSET), 0x07);
        __dsb(_ARM64_BARRIER_OSHST);
        for (ULONG poll = 0; poll < 110UL; poll++) {
            if ((READ_REGISTER_UCHAR((volatile UCHAR *)(sdioHost + SDIO_HOST_SOFTWARE_RESET_OFFSET)) & 0x07) == 0) {
                break;
            }
            if (poll < 10UL) {
                KeStallExecutionProcessor(5);
            } else {
                delay.QuadPart = -1000LL; /* 100 us */
                KeDelayExecutionThread(KernelMode, FALSE, &delay);
            }
        }
        MmUnmapIoSpace(sdioHost, BCM2712_SDIO2_HOST_SIZE);
        sdioHost = NULL;
    }

    /* Pulse WL_ON always when recovery runs; also recover BT_ON if BT_ON was not totem-pole HIGH */
    pulseBtOn = ((oden & btBit) != 0UL || (iodir & btBit) != 0UL || (data & btBit) == 0UL);
    pulseMask = wlBit | (pulseBtOn ? btBit : 0UL);

    oden  &= ~mask;
    data  &= ~pulseMask;
    data  |= (btBit & ~pulseMask);
    iodir &= ~mask;

    __dmb(_ARM64_BARRIER_OSHST);
    WRITE_REGISTER_ULONG((volatile ULONG *)(gio0 + GIO_ODEN_OFFSET), oden);
    WRITE_REGISTER_ULONG((volatile ULONG *)(gio0 + GIO_DATA_OFFSET), data);
    WRITE_REGISTER_ULONG((volatile ULONG *)(gio0 + GIO_IODIR_OFFSET), iodir);
    __dsb(_ARM64_BARRIER_OSHST);

    delay.QuadPart = -200000LL; /* 20 ms CYW43455 datasheet WL_REG_ON discharge */
    KeDelayExecutionThread(KernelMode, FALSE, &delay);

    data |= mask;
    __dmb(_ARM64_BARRIER_OSHST);
    WRITE_REGISTER_ULONG((volatile ULONG *)(gio0 + GIO_DATA_OFFSET), data);
    __dsb(_ARM64_BARRIER_OSHST);

    delay.QuadPart = -1500000LL; /* 150 ms CYW43455 datasheet POR-to-CMD52 guard */
    KeDelayExecutionThread(KernelMode, FALSE, &delay);

    MmUnmapIoSpace(gio0, BCM2712_GIO0_BANK0_MAP_SIZE);
}

static VOID
Bcm2712GpioInitSdio2Cfg(
    _In_ BOOLEAN FromDriverEntry
    )
{
    PHYSICAL_ADDRESS pa;
    PUCHAR cfgBase;
    ULONG ctrl;

    pa.QuadPart = (LONGLONG)BCM2712_SDIO2_CFG_PHYS;
    cfgBase = (PUCHAR)MmMapIoSpaceEx(pa, BCM2712_SDIO2_CFG_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (cfgBase == NULL) {
        return;
    }

    ctrl = READ_REGISTER_ULONG((volatile ULONG *)(cfgBase + SDIO_CFG_CTRL_OFFSET));
    __dmb(_ARM64_BARRIER_OSH);
    if (!FromDriverEntry &&
        (ctrl & (SDIO_CFG_CTRL_SDCD_N_TEST_EN | SDIO_CFG_CTRL_SDCD_N_TEST_LEV)) == SDIO_CFG_CTRL_SDCD_N_TEST_EN) {
        MmUnmapIoSpace(cfgBase, BCM2712_SDIO2_CFG_SIZE);
        return;
    }

    /* Non-removable SDIO2 uses PIN_SEL=0x0 (matching BrcmStbSdhciDxe.c non-removable branch). */
    __dmb(_ARM64_BARRIER_OSHST);
    WRITE_REGISTER_ULONG((volatile ULONG *)(cfgBase + SDIO_CFG_SD_PIN_SEL_OFFSET), 0x0UL);
    __dsb(_ARM64_BARRIER_OSHST);

    /* Non-tuning DDR50 SDIO2 has no LCPLL PHY DLL (per bcm2712.dtsi & sdhci_brcmstb_cfginit_2712); STRAP_OVERRIDE must be 0. */
    __dmb(_ARM64_BARRIER_OSHST);
    WRITE_REGISTER_ULONG((volatile ULONG *)(cfgBase + SDIO_CFG_MAX_50MHZ_MODE_OFFSET), 0x0UL);
    __dsb(_ARM64_BARRIER_OSHST);

    /* Configure CQ capability register for 200MHz base clock (sdhci_brcmstb_cfginit_2712) */
    WRITE_REGISTER_ULONG((volatile ULONG *)(cfgBase + SDIO_CFG_CQ_CAPABILITY_OFFSET),
                         SDIO_CFG_CQ_CAPABILITY_200MHZ);
    __dsb(_ARM64_BARRIER_OSHST);

    /* Assert software card-detect override: SDCD_N_TEST_EN=1, SDCD_N_TEST_LEV=0 (card inserted). */
    ctrl = READ_REGISTER_ULONG((volatile ULONG *)(cfgBase + SDIO_CFG_CTRL_OFFSET));
    __dmb(_ARM64_BARRIER_OSH);
    ctrl = (ctrl & ~SDIO_CFG_CTRL_SDCD_N_TEST_LEV) | SDIO_CFG_CTRL_SDCD_N_TEST_EN;
    __dmb(_ARM64_BARRIER_OSHST);
    WRITE_REGISTER_ULONG((volatile ULONG *)(cfgBase + SDIO_CFG_CTRL_OFFSET), ctrl);
    __dsb(_ARM64_BARRIER_OSHST);

    MmUnmapIoSpace(cfgBase, BCM2712_SDIO2_CFG_SIZE);
}

_Use_decl_annotations_
NTSTATUS
Bcm2712GpioEvtD0Entry(
    WDFDEVICE Device,
    WDF_POWER_DEVICE_STATE PreviousState
    )
{
    PBCM2712_GPIO_CONTEXT ctx = Bcm2712GpioGetContext(Device);
    ULONG banks = (ULONG)(ctx->GioLength / GIO_BANK_STRIDE);
    ULONG b;

    UNREFERENCED_PARAMETER(PreviousState);

    if (!ctx->IsAon) {
        Bcm2712GpioInitSdio2Cfg(FALSE);
    }

    WdfSpinLockAcquire(ctx->HwLock);

    /* Clear GIO_MASK across all banks before configuring GIO0 pins */
    for (b = 0; b < banks; b++) {
        GioWrite32(ctx, GIO_REG(b, GIO_MASK_OFFSET), 0);
    }

    /* On GIO0, configure UARTA (24..27), BT_ON (29), and keep WL_ON (28) HIGH without glitching SDC1 */
    if (!ctx->IsAon) {
        Bcm2712GpioInitWirelessPinsLocked(ctx, TRUE);
    }
    WdfSpinLockRelease(ctx->HwLock);

    return STATUS_SUCCESS;
}

_Use_decl_annotations_
VOID
Bcm2712GpioEvtIoDeviceControl(
    WDFQUEUE Queue,
    WDFREQUEST Request,
    size_t OutputBufferLength,
    size_t InputBufferLength,
    ULONG IoControlCode
    )
{
    WDFDEVICE device = WdfIoQueueGetDevice(Queue);
    PBCM2712_GPIO_CONTEXT ctx = Bcm2712GpioGetContext(device);
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t bytesReturned = 0;

    switch (IoControlCode) {
    case IOCTL_BCM2712_GPIO_GET_SUMMARY:
    {
        PBCM2712_GPIO_SUMMARY out = NULL;
        ULONG wlOut = 0, wlLvl = 0, btOut = 0, btLvl = 0;
        ULONG muxOff = ctx->IsSteppingD0 ? 0x08UL : 0x0CUL;

        if (OutputBufferLength < sizeof(BCM2712_GPIO_SUMMARY)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*out), (PVOID *)&out, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }

        RtlZeroMemory(out, sizeof(*out));
        WdfSpinLockAcquire(ctx->HwLock);
        if (ctx->GioBase == NULL) {
            WdfSpinLockRelease(ctx->HwLock);
            status = STATUS_DEVICE_NOT_READY;
            break;
        }
        out->IsAon           = ctx->IsAon ? 1UL : 0UL;
        out->IsSteppingD0    = ctx->IsSteppingD0 ? 1UL : 0UL;
        out->GioPhysBase     = ctx->GioPhys;
        out->PinctrlPhysBase = ctx->PinctrlPhys;
        out->Bank0Data       = GioRead32(ctx, GIO_REG(0, GIO_DATA_OFFSET));
        out->Bank0IoDir      = GioRead32(ctx, GIO_REG(0, GIO_IODIR_OFFSET));
        out->Bank0Oden       = GioRead32(ctx, GIO_REG(0, GIO_ODEN_OFFSET));
        if (ctx->GioLength >= (2 * GIO_BANK_STRIDE)) {
            out->Bank1Data  = GioRead32(ctx, GIO_REG(1, GIO_DATA_OFFSET));
            out->Bank1IoDir = GioRead32(ctx, GIO_REG(1, GIO_IODIR_OFFSET));
        }
        if (!ctx->IsAon && ctx->PinctrlBase != NULL && ((SIZE_T)muxOff + 4U) <= (SIZE_T)ctx->PinctrlLength) {
            out->UartMuxReg = PinctrlRead32(ctx, muxOff);
        }
        if (!ctx->IsAon) {
            Bcm2712GpioGetPinLocked(ctx, BCM2712_GIO0_PIN_WL_ON, &wlOut, &wlLvl);
            Bcm2712GpioGetPinLocked(ctx, BCM2712_GIO0_PIN_BT_ON, &btOut, &btLvl);
            out->WlOnLevel = wlLvl;
            out->BtOnLevel = btLvl;
        }
        WdfSpinLockRelease(ctx->HwLock);

        bytesReturned = sizeof(*out);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_BCM2712_GPIO_SET_PIN:
    {
        PBCM2712_GPIO_PIN_REQ req = NULL;
        if (InputBufferLength < sizeof(BCM2712_GPIO_PIN_REQ)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*req), (PVOID *)&req, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        if (req->Pin >= ctx->MaxPins) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        if (ctx->IsAon &&
            (req->Pin == BCM2712_GIOA_PIN_SD_1V8 || req->Pin == BCM2712_GIOA_PIN_SD_CD)) {
            status = STATUS_ACCESS_DENIED;
            break;
        }
        if (!ctx->IsAon &&
            req->Pin == BCM2712_GIO0_PIN_WL_ON &&
            WdfRequestGetRequestorMode(Request) != KernelMode) {
            status = STATUS_ACCESS_DENIED;
            break;
        }

        WdfSpinLockAcquire(ctx->HwLock);
        if (ctx->GioBase == NULL) {
            WdfSpinLockRelease(ctx->HwLock);
            status = STATUS_DEVICE_NOT_READY;
            break;
        }
        Bcm2712GpioSetPinLocked(ctx,
                                req->Pin,
                                req->IsOutput ? TRUE : FALSE,
                                req->Level ? TRUE : FALSE);
        WdfSpinLockRelease(ctx->HwLock);

        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_BCM2712_GPIO_GET_PIN:
    {
        PBCM2712_GPIO_PIN_REQ inReq = NULL;
        PBCM2712_GPIO_PIN_REQ outReq = NULL;
        ULONG pin;

        if (InputBufferLength < sizeof(BCM2712_GPIO_PIN_REQ) ||
            OutputBufferLength < sizeof(BCM2712_GPIO_PIN_REQ)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveInputBuffer(Request, sizeof(*inReq), (PVOID *)&inReq, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        pin = inReq->Pin;
        if (pin >= ctx->MaxPins) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*outReq), (PVOID *)&outReq, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }

        outReq->Pin = pin;
        WdfSpinLockAcquire(ctx->HwLock);
        if (ctx->GioBase == NULL) {
            WdfSpinLockRelease(ctx->HwLock);
            status = STATUS_DEVICE_NOT_READY;
            break;
        }
        Bcm2712GpioGetPinLocked(ctx, pin, &outReq->IsOutput, &outReq->Level);
        WdfSpinLockRelease(ctx->HwLock);

        bytesReturned = sizeof(*outReq);
        status = STATUS_SUCCESS;
        break;
    }

    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfRequestCompleteWithInformation(Request, status, bytesReturned);
}
