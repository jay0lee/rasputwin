/*
 * RasPutWin - CYW43455 SDIO Backplane & ARM CR4 Firmware Loader (brcmfmac_sdio.sys)
 *
 * Function driver for Raspberry Pi 5's onboard Infineon/Cypress CYW43455 802.11ac
 * SDIO card Function 1 (SD\VID_02D0&PID_4345&FN_1 - SBSDIO Backplane) and
 * Function 3 (SD\VID_02D0&PID_4345&FN_3 - unused SDIO BT stub):
 *   1. Opens SDBUS_INTERFACE_STANDARD with SDIO_FLAG_DO_NOT_MANAGE_IO_ENABLE so
 *      sdbus.sys never stalls IRP_MN_START_DEVICE waiting on unbooted F2/F3 IO_READY.
 *   2. Enables Function 1 (CCCR 0x02/0x03), configures 64-byte F1 / 512-byte F2 block
 *      sizes, and initializes ALP backplane clock (SBSDIO_FUNC1_CHIPCLKCSR).
 *   3. Reads ChipCommon (0x18000000 -> ChipID 0x4345), walks the AXI DMP EROM table
 *      to locate ChipCommon (0x800), SDIO_DEV (0x829), ARM_CR4 (0x83E), D11 (0x812),
 *      and PMU (0x827), and computes ARM_CR4 TCM RAM size @ 0x00198000.
 *   4. Places ARM_CR4 and D11 in passive reset, streams cyfmac43455-sdio-standard.bin
 *      into TCM RAM via 64-byte multi-block CMD53 (SDTT_MULTI_BLOCK_NO_CMD12), parses
 *      brcmfmac43455-sdio.txt with factory OTP Wi-Fi MAC override + NVRAM length token,
 *      writes rstvec @ 0x00000000, releases ARM_CR4 from CPUHALT, enables Function 2
 *      in CCCR 0x02, and verifies SDIO_FUNC_READY_2 (0x04) in CCCR 0x03!
 *   5. Exports \\.\BrcmFmacFn1 for diagnostics (rasputwin_diag.exe) and direct kernel
 *      backplane/IRQ coordination with brcmfmac.sys (FN_2 WifiCx driver).
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include <ntddk.h>
#include <wdf.h>
#include <wdmsec.h>
#include <initguid.h>
#include <acpiioct.h>
#include <ntddsd.h>
#include "../include/rasputwin_hw.h"

/* =========================================================================
 * SDIO CCCR & Broadcom SBSDIO / BCMA / DMP Constants
 * ========================================================================= */
#define SDIO_CCCR_IOEx                  0x02UL
#define SDIO_CCCR_IORx                  0x03UL
#define SDIO_CCCR_IENx                  0x04UL
#define SDIO_CCCR_ABORT                 0x06UL
#define SDIO_CCCR_BRCM_CARDCTRL         0xF1UL
#define  SDIO_CCCR_BRCM_WLANRESET       0x02U

#define SDIO_FBR_BLKSIZE_LO(fn)         (((ULONG)(fn) * 0x100UL) + 0x10UL)
#define SDIO_FBR_BLKSIZE_HI(fn)         (((ULONG)(fn) * 0x100UL) + 0x11UL)

#define SDIO_FUNC_ENABLE_1              0x02U
#define SDIO_FUNC_ENABLE_2              0x04U
#define SDIO_FUNC_READY_1               0x02U
#define SDIO_FUNC_READY_2               0x04U
#define SDIO_CCCR_IEN_FUNC0             0x01U
#define SDIO_CCCR_IEN_FUNC1             0x02U
#define SDIO_CCCR_IEN_FUNC2             0x04U

#define SDIO_FN1_BLOCK_SIZE             64UL
#define SDIO_FN2_BLOCK_SIZE             512UL

#define SBSDIO_WATERMARK                0x10008UL
#define SBSDIO_DEVICE_CTL               0x10009UL
#define  SBSDIO_DEVCTL_F2WM_ENAB        0x10U
#define SBSDIO_FUNC1_SBADDRLOW          0x1000AUL
#define SBSDIO_FUNC1_SBADDRMID          0x1000BUL
#define SBSDIO_FUNC1_SBADDRHIGH         0x1000CUL
#define SBSDIO_FUNC1_CHIPCLKCSR         0x1000EUL
#define SBSDIO_FUNC1_SDIOPULLUP         0x1000FUL
#define SBSDIO_FUNC1_MESBUSYCTRL        0x1001DUL
#define SBSDIO_FUNC1_SLEEPCSR           0x1001FUL
#define  SBSDIO_SLPCSR_KSO              0x01U
#define  CY_43455_F2_WATERMARK          0x60U
#define  CY_43455_MESBUSYCTRL           0xD0U /* 0x50 | 0x80 */

#define SBSDIO_FORCE_ALP                0x01U
#define SBSDIO_FORCE_HT                 0x02U
#define SBSDIO_ALP_AVAIL_REQ            0x08U
#define SBSDIO_FORCE_HW_CLKREQ_OFF      0x20U
#define SBSDIO_ALP_AVAIL                0x40U
#define SBSDIO_HT_AVAIL                 0x80U
#define SBSDIO_AVBITS                   (SBSDIO_HT_AVAIL | SBSDIO_ALP_AVAIL)

#define SBSDIO_SB_OFT_ADDR_MASK         0x07FFFUL
#define SBSDIO_SB_OFT_ADDR_LIMIT        0x08000UL
#define SBSDIO_SB_ACCESS_2_4B_FLAG      0x08000UL
#define SBSDIO_SBWINDOW_MASK            0xFFFF8000UL

/* SiliconBackplane / AXI ChipCommon & BCMA */
#define SI_ENUM_BASE_DEFAULT            0x18000000UL
#define CC_REG_CHIPID                   0x000UL
#define CC_REG_EROMPTR                  0x0FCUL
#define CC_REG_PMUCONTROL               0x600UL
#define  BCMA_CC_PMU_CTL_RES_RELOAD     0x00004000UL /* 0x2 << 13 */

#define CID_ID_MASK                     0x0000FFFFUL
#define CID_REV_MASK                    0x000F0000UL
#define CID_REV_SHIFT                   16UL
#define CID_TYPE_MASK                   0xF0000000UL
#define CID_TYPE_SHIFT                  28UL
#define SOCI_AI                         1UL

#define BCMA_CORE_CHIPCOMMON            0x800U
#define BCMA_CORE_80211                 0x812U
#define BCMA_CORE_PMU                   0x827U
#define BCMA_CORE_SDIO_DEV              0x829U
#define BCMA_CORE_ARM_CR4               0x83EU
#define BCMA_CORE_GCI                   0x840U

#define BCMA_IOCTL                      0x0408UL
#define  BCMA_IOCTL_CLK                 0x0001UL
#define  BCMA_IOCTL_FGC                 0x0002UL
#define  D11_BCMA_IOCTL_PHYCLOCKEN      0x0004UL
#define  D11_BCMA_IOCTL_PHYRESET        0x0008UL
#define  ARMCR4_BCMA_IOCTL_CPUHALT      0x0020UL
#define BCMA_RESET_CTL                  0x0800UL
#define  BCMA_RESET_CTL_RESET           0x0001UL

/* ARM CR4 TCM registers */
#define ARMCR4_CAP                      0x0004UL
#define ARMCR4_BANKIDX                  0x0040UL
#define ARMCR4_BANKINFO                 0x0044UL
#define  ARMCR4_TCBANB_MASK             0x000FUL
#define  ARMCR4_TCBBNB_MASK             0x00F0UL
#define  ARMCR4_TCBBNB_SHIFT            4UL
#define  ARMCR4_BSZ_MASK                0x007FUL
#define  ARMCR4_BSZ_MULT                8192UL
#define  ARMCR4_BLK_1K_MASK             0x0200UL
#define BCM43455_TCM_RAMBASE            0x00198000UL

/* SDIO_DEV core registers */
#define SD_REG_INTSTATUS                0x0020UL
#define SD_REG_HOSTINTMASK              0x0024UL
#define SD_REG_TOSBMAILBOXDATA          0x0048UL
#define SDPCM_PROT_VERSION_SHIFTED      (4UL << 16) /* SDPCM_PROT_VERSION << SMB_DATA_VERSION_SHIFT */

/* DMP EROM descriptors */
#define DMP_DESC_TYPE_MSK               0x0000000FUL
#define  DMP_DESC_EMPTY                 0x00000000UL
#define  DMP_DESC_VALID                 0x00000001UL
#define  DMP_DESC_COMPONENT             0x00000001UL
#define  DMP_DESC_MASTER_PORT           0x00000003UL
#define  DMP_DESC_ADDRESS               0x00000005UL
#define  DMP_DESC_ADDRSIZE_GT32         0x00000008UL
#define  DMP_DESC_EOT                   0x0000000FUL
#define DMP_COMP_PARTNUM                0x000FFF00UL
#define DMP_COMP_PARTNUM_S              8UL
#define DMP_COMP_REVISION               0xFF000000UL
#define DMP_COMP_REVISION_S             24UL
#define DMP_COMP_NUM_SWRAP              0x00F80000UL
#define DMP_COMP_NUM_SWRAP_S            19UL
#define DMP_COMP_NUM_MWRAP              0x0007C000UL
#define DMP_COMP_NUM_MWRAP_S            14UL
#define DMP_SLAVE_ADDR_BASE             0xFFFFF000UL
#define DMP_SLAVE_TYPE                  0x000000C0UL
#define DMP_SLAVE_TYPE_S                6UL
#define  DMP_SLAVE_TYPE_SLAVE           0U
#define  DMP_SLAVE_TYPE_SWRAP           2U
#define  DMP_SLAVE_TYPE_MWRAP           3U
#define DMP_SLAVE_SIZE_TYPE             0x00000030UL
#define DMP_SLAVE_SIZE_TYPE_S           4UL
#define  DMP_SLAVE_SIZE_4K              0U
#define  DMP_SLAVE_SIZE_8K              1U
#define  DMP_SLAVE_SIZE_DESC            3U

#define CYW43455_FW_BIN_NAME            L"cyfmac43455-sdio-standard.bin"
#define CYW43455_NVRAM_TXT_NAME         L"brcmfmac43455-sdio.txt"
#define CYW43455_FW_BIN_FALLBACK        L"\\SystemRoot\\System32\\drivers\\cyfmac43455-sdio-standard.bin"
#define CYW43455_NVRAM_TXT_FALLBACK     L"\\SystemRoot\\System32\\drivers\\brcmfmac43455-sdio.txt"

#define MAX_AXI_CORES                   16UL
#define RAMRW_CHUNK_BYTES               4096UL /* 64 blocks * 64 bytes */

typedef struct _AXI_CORE_INFO {
    USHORT Id;
    UCHAR  Rev;
    UCHAR  Pad;
    ULONG  Base;
    ULONG  WrapBase;
} AXI_CORE_INFO, *PAXI_CORE_INFO;

typedef struct _BRCM_SDIO_CONTEXT {
    WDFDEVICE                   Device;
    UCHAR                       FuncNum; /* 1 or 3 */
    BOOLEAN                     SdBusOpened;
    SDBUS_INTERFACE_STANDARD    SdBusIf;
    WDFWAITLOCK                 IoLock;
    PUCHAR                      Cmd53DmaBuf;
    volatile LONG               CurrentSbWindow;

    /* Discovered AXI cores */
    ULONG                       ChipId;
    ULONG                       ChipRev;
    AXI_CORE_INFO               Cores[MAX_AXI_CORES];
    ULONG                       CoreCount;
    PAXI_CORE_INFO              CcCore;
    PAXI_CORE_INFO              SdioCore;
    PAXI_CORE_INFO              Cr4Core;
    PAXI_CORE_INFO              D11Core;
    PAXI_CORE_INFO              PmuCore;
    ULONG                       TcmRamBase;
    ULONG                       TcmRamSize;

    /* Firmware & MAC state */
    ULONG                       FirmwareBytes;
    ULONG                       NvramBytes;
    BOOLEAN                     FirmwareLoaded;
    UCHAR                       WifiMac[6];

    /* Optional FN_2 IRQ callback */
    WDFSPINLOCK                 IrqCbLock;
    PFN_BRCMFMAC_FN2_IRQ_CB     Fn2IrqCallback;
    PVOID                       Fn2IrqContext;
} BRCM_SDIO_CONTEXT, *PBRCM_SDIO_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BRCM_SDIO_CONTEXT, BrcmSdioGetContext)

static WDFSPINLOCK        g_Fn1CtlLock   = NULL;
static WDFDEVICE          g_Fn1CtlDevice = NULL;
static WDFQUEUE           g_Fn1CtlQueue  = NULL;
static PBRCM_SDIO_CONTEXT g_ActiveFn1Ctx = NULL;
static WCHAR              g_DriverPkgDir[260] = { 0 };

DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_UNLOAD BrcmSdioEvtDriverUnload;
EVT_WDF_DRIVER_DEVICE_ADD BrcmSdioEvtDeviceAdd;
EVT_WDF_OBJECT_CONTEXT_CLEANUP BrcmSdioEvtDeviceCleanup;
EVT_WDF_DEVICE_RELEASE_HARDWARE BrcmSdioEvtReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY BrcmSdioEvtD0Entry;
EVT_WDF_DEVICE_D0_EXIT BrcmSdioEvtD0Exit;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL BrcmSdioCtlEvtIoDeviceControl;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL BrcmSdioFdoEvtIoDeviceControl;
SDBUS_CALLBACK_ROUTINE BrcmFn1SdioIrqCallback;

static VOID
BrcmSleepMs(
    _In_ ULONG Ms
    )
{
    LARGE_INTEGER interval;
    interval.QuadPart = -10000LL * (LONGLONG)Ms;
    KeDelayExecutionThread(KernelMode, FALSE, &interval);
}

/* =========================================================================
 * Low-level CMD52 / CMD53 SDBUS Helpers (Caller holds IoMutex or single-threaded)
 * ========================================================================= */

static NTSTATUS
BrcmSdioCmd52Locked(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _In_ UCHAR FunctionNum,
    _In_ ULONG Address,
    _In_ BOOLEAN Write,
    _Inout_ PUCHAR Data
    )
{
    SDBUS_REQUEST_PACKET sdrp;
    SD_RW_DIRECT_ARGUMENT arg;
    NTSTATUS status;

    RtlZeroMemory(&sdrp, sizeof(sdrp));
    arg.u.AsULONG = 0;
    arg.u.bits.Function      = FunctionNum;
    arg.u.bits.Address       = Address & 0x1FFFFUL;
    arg.u.bits.WriteToDevice = Write ? 1UL : 0UL;
    arg.u.bits.Data          = Write ? *Data : 0U;

    sdrp.RequestFunction = SDRF_DEVICE_COMMAND;
    sdrp.Parameters.DeviceCommand.CmdDesc.Cmd               = SDCMD_IO_RW_DIRECT;
    sdrp.Parameters.DeviceCommand.CmdDesc.CmdClass          = SDCC_STANDARD;
    sdrp.Parameters.DeviceCommand.CmdDesc.TransferDirection = Write ? SDTD_WRITE : SDTD_READ;
    sdrp.Parameters.DeviceCommand.CmdDesc.TransferType      = SDTT_CMD_ONLY;
    sdrp.Parameters.DeviceCommand.CmdDesc.ResponseType      = SDRT_5;
    sdrp.Parameters.DeviceCommand.Argument                  = arg.u.AsULONG;

    status = SdBusSubmitRequest(Ctx->SdBusIf.Context, &sdrp);
    if (NT_SUCCESS(status) && !Write) {
        *Data = sdrp.ResponseData.AsUCHAR[0];
    }
    return status;
}

static NTSTATUS
BrcmSdioCmd53Locked(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _In_ UCHAR FunctionNum,
    _In_ ULONG Address,
    _In_ BOOLEAN Write,
    _In_ BOOLEAN IncrementAddr,
    _In_ BOOLEAN BlockMode,
    _Inout_updates_bytes_(Length) PVOID Buffer,
    _In_ ULONG Length
    )
{
    SDBUS_REQUEST_PACKET sdrp;
    SD_RW_EXTENDED_ARGUMENT arg;
    PMDL mdl;
    ULONG countField;
    NTSTATUS status;

    if (BlockMode) {
        countField = Length / SDIO_FN1_BLOCK_SIZE;
    } else {
        countField = (Length == 512UL) ? 0UL : Length;
    }

    mdl = IoAllocateMdl(Buffer, Length, FALSE, FALSE, NULL);
    if (mdl == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    MmBuildMdlForNonPagedPool(mdl);

    RtlZeroMemory(&sdrp, sizeof(sdrp));
    arg.u.AsULONG = 0;
    arg.u.bits.Function      = FunctionNum;
    arg.u.bits.Address       = Address & 0x1FFFFUL;
    arg.u.bits.OpCode        = IncrementAddr ? 1UL : 0UL;
    arg.u.bits.BlockMode     = BlockMode ? 1UL : 0UL;
    arg.u.bits.Count         = countField & 0x1FFUL;
    arg.u.bits.WriteToDevice = Write ? 1UL : 0UL;

    sdrp.RequestFunction = SDRF_DEVICE_COMMAND;
    sdrp.Parameters.DeviceCommand.CmdDesc.Cmd               = SDCMD_IO_RW_EXTENDED;
    sdrp.Parameters.DeviceCommand.CmdDesc.CmdClass          = SDCC_STANDARD;
    sdrp.Parameters.DeviceCommand.CmdDesc.TransferDirection = Write ? SDTD_WRITE : SDTD_READ;
    sdrp.Parameters.DeviceCommand.CmdDesc.TransferType      =
        (BlockMode && countField > 1UL) ? SDTT_MULTI_BLOCK_NO_CMD12 : SDTT_SINGLE_BLOCK;
    sdrp.Parameters.DeviceCommand.CmdDesc.ResponseType      = SDRT_5;
    sdrp.Parameters.DeviceCommand.Argument                  = arg.u.AsULONG;
    sdrp.Parameters.DeviceCommand.Mdl                       = mdl;
    sdrp.Parameters.DeviceCommand.Length                    = Length;

    status = SdBusSubmitRequest(Ctx->SdBusIf.Context, &sdrp);
    IoFreeMdl(mdl);
    return status;
}

static NTSTATUS
BrcmSetBackplaneWindowLocked(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _In_ ULONG Addr
    )
{
    ULONG bar0 = Addr & SBSDIO_SBWINDOW_MASK;
    ULONG v;
    ULONG i;
    NTSTATUS status = STATUS_SUCCESS;

    if (bar0 == (ULONG)ReadAcquire(&Ctx->CurrentSbWindow)) {
        return STATUS_SUCCESS;
    }

    v = bar0 >> 8;
    for (i = 0; i < 3; i++, v >>= 8) {
        UCHAR b = (UCHAR)(v & 0xFFUL);
        status = BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_FUNC1_SBADDRLOW + i, TRUE, &b);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    WriteRelease(&Ctx->CurrentSbWindow, (LONG)bar0);
    return STATUS_SUCCESS;
}

static NTSTATUS
BrcmReadBackplane32Locked(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _In_ ULONG Addr,
    _Out_ PULONG OutVal
    )
{
    PULONG dmaWord = (PULONG)Ctx->Cmd53DmaBuf;
    ULONG sdAddr;
    NTSTATUS status;

    *OutVal = 0xFFFFFFFFUL;
    if (dmaWord == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    status = BrcmSetBackplaneWindowLocked(Ctx, Addr);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    *dmaWord = 0UL;
    sdAddr = (Addr & SBSDIO_SB_OFT_ADDR_MASK) | SBSDIO_SB_ACCESS_2_4B_FLAG;
    status = BrcmSdioCmd53Locked(Ctx, 1, sdAddr, FALSE, TRUE, FALSE, dmaWord, sizeof(ULONG));
    if (NT_SUCCESS(status)) {
        *OutVal = *dmaWord;
    }
    return status;
}

static NTSTATUS
BrcmWriteBackplane32Locked(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _In_ ULONG Addr,
    _In_ ULONG Val
    )
{
    PULONG dmaWord = (PULONG)Ctx->Cmd53DmaBuf;
    ULONG sdAddr;
    NTSTATUS status;

    if (dmaWord == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    status = BrcmSetBackplaneWindowLocked(Ctx, Addr);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    *dmaWord = Val;
    sdAddr = (Addr & SBSDIO_SB_OFT_ADDR_MASK) | SBSDIO_SB_ACCESS_2_4B_FLAG;
    return BrcmSdioCmd53Locked(Ctx, 1, sdAddr, TRUE, TRUE, FALSE, dmaWord, sizeof(ULONG));
}

/*
 * Fast CYW43455 SBSDIO TCM RAM read/write (ISC-licensed Broadcom SBSDIO backplane protocol):
 * Uses 64-byte block-mode CMD53 for aligned bulk chunks and byte-mode CMD53 for tails.
 */
static NTSTATUS
BrcmRamWriteLocked(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _In_ ULONG RamAddr,
    _In_reads_bytes_(Size) const UCHAR *Data,
    _In_ ULONG Size
    )
{
    PUCHAR bounce = Ctx->Cmd53DmaBuf;
    ULONG remaining = Size;
    ULONG curAddr   = RamAddr;
    const UCHAR *src = Data;
    NTSTATUS status = STATUS_SUCCESS;

    if (bounce == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    while (remaining > 0) {
        ULONG winOff   = curAddr & SBSDIO_SB_OFT_ADDR_MASK;
        ULONG winAvail = SBSDIO_SB_OFT_ADDR_LIMIT - winOff;
        ULONG step     = (remaining < winAvail) ? remaining : winAvail;
        ULONG sdAddr;

        if (step > RAMRW_CHUNK_BYTES) {
            step = RAMRW_CHUNK_BYTES;
        }

        status = BrcmSetBackplaneWindowLocked(Ctx, curAddr);
        if (!NT_SUCCESS(status)) {
            break;
        }

        sdAddr = winOff | SBSDIO_SB_ACCESS_2_4B_FLAG;

        if (step >= SDIO_FN1_BLOCK_SIZE) {
            ULONG blkBytes = step & ~(SDIO_FN1_BLOCK_SIZE - 1UL);
            if (blkBytes == 0 || blkBytes > remaining || blkBytes > RAMRW_CHUNK_BYTES) {
                status = STATUS_INVALID_PARAMETER;
                break;
            }
            RtlCopyMemory(bounce, src, blkBytes);
            status = BrcmSdioCmd53Locked(Ctx, 1, sdAddr, TRUE, TRUE, TRUE, bounce, blkBytes);
            if (!NT_SUCCESS(status)) {
                break;
            }
            curAddr   += blkBytes;
            src       += blkBytes;
            remaining -= blkBytes;
        } else {
            /* Pad byte-mode CMD53 tail up to 32-bit SBSDIO backplane word boundary */
            ULONG alignedStep = (step + 3UL) & ~3UL;
            if (step > remaining || alignedStep > RAMRW_CHUNK_BYTES) {
                status = STATUS_INVALID_PARAMETER;
                break;
            }
            RtlZeroMemory(bounce, alignedStep);
            RtlCopyMemory(bounce, src, step);
            status = BrcmSdioCmd53Locked(Ctx, 1, sdAddr, TRUE, TRUE, FALSE, bounce, alignedStep);
            if (!NT_SUCCESS(status)) {
                break;
            }
            curAddr   += step;
            src       += step;
            remaining -= step;
        }
    }

    return status;
}

/* =========================================================================
 * AXI DMP EROM Core Scanner & BCMA Core Reset Helpers
 * ========================================================================= */

static PAXI_CORE_INFO
BrcmFindCore(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _In_ USHORT CoreId
    )
{
    ULONG i;
    for (i = 0; i < Ctx->CoreCount; i++) {
        if (Ctx->Cores[i].Id == CoreId) {
            return &Ctx->Cores[i];
        }
    }
    return NULL;
}

static NTSTATUS
BrcmEromNext32Locked(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _Inout_ PULONG EromAddr,
    _Out_ PULONG Val,
    _Out_opt_ PUCHAR DescType
    )
{
    NTSTATUS status = BrcmReadBackplane32Locked(Ctx, *EromAddr, Val);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    *EromAddr += 4UL;
    if (DescType != NULL) {
        UCHAR t = (UCHAR)(*Val & DMP_DESC_TYPE_MSK);
        if ((t & ~DMP_DESC_ADDRSIZE_GT32) == DMP_DESC_ADDRESS) {
            t = DMP_DESC_ADDRESS;
        }
        *DescType = t;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS
BrcmDmpGetRegAddrLocked(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _Inout_ PULONG EromAddr,
    _Out_ PULONG RegBase,
    _Out_ PULONG WrapBase
    )
{
    UCHAR desc = 0;
    ULONG val = 0, szdesc = 0;
    UCHAR stype, sztype, wraptype;
    NTSTATUS status;

    *RegBase  = 0;
    *WrapBase = 0;

    status = BrcmEromNext32Locked(Ctx, EromAddr, &val, &desc);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    if (desc == DMP_DESC_MASTER_PORT) {
        wraptype = DMP_SLAVE_TYPE_MWRAP;
    } else if (desc == DMP_DESC_ADDRESS) {
        *EromAddr -= 4UL;
        wraptype = DMP_SLAVE_TYPE_SWRAP;
    } else {
        *EromAddr -= 4UL;
        return STATUS_DATA_ERROR;
    }

    do {
        do {
            status = BrcmEromNext32Locked(Ctx, EromAddr, &val, &desc);
            if (!NT_SUCCESS(status)) {
                return status;
            }
            if (desc == DMP_DESC_EOT) {
                *EromAddr -= 4UL;
                return STATUS_END_OF_FILE;
            }
        } while (desc != DMP_DESC_ADDRESS && desc != DMP_DESC_COMPONENT);

        if (desc == DMP_DESC_COMPONENT) {
            *EromAddr -= 4UL;
            return STATUS_SUCCESS;
        }

        if ((val & DMP_DESC_ADDRSIZE_GT32) != 0) {
            status = BrcmEromNext32Locked(Ctx, EromAddr, &szdesc, NULL);
            if (!NT_SUCCESS(status)) {
                return status;
            }
        }

        sztype = (UCHAR)((val & DMP_SLAVE_SIZE_TYPE) >> DMP_SLAVE_SIZE_TYPE_S);
        if (sztype == DMP_SLAVE_SIZE_DESC) {
            status = BrcmEromNext32Locked(Ctx, EromAddr, &szdesc, NULL);
            if (!NT_SUCCESS(status)) {
                return status;
            }
            if ((szdesc & DMP_DESC_ADDRSIZE_GT32) != 0) {
                status = BrcmEromNext32Locked(Ctx, EromAddr, &szdesc, NULL);
                if (!NT_SUCCESS(status)) {
                    return status;
                }
            }
        }

        if (sztype != DMP_SLAVE_SIZE_4K && sztype != DMP_SLAVE_SIZE_8K) {
            continue;
        }

        stype = (UCHAR)((val & DMP_SLAVE_TYPE) >> DMP_SLAVE_TYPE_S);
        if (*RegBase == 0 && stype == DMP_SLAVE_TYPE_SLAVE) {
            *RegBase = val & DMP_SLAVE_ADDR_BASE;
        }
        if (*WrapBase == 0 && stype == wraptype) {
            *WrapBase = val & DMP_SLAVE_ADDR_BASE;
        }
    } while (*RegBase == 0 || *WrapBase == 0);

    return STATUS_SUCCESS;
}

static NTSTATUS
BrcmScanAxiEromLocked(
    _In_ PBRCM_SDIO_CONTEXT Ctx
    )
{
    ULONG eromAddr = 0;
    UCHAR descType = 0;
    ULONG guard = 0;
    NTSTATUS status;

    Ctx->CoreCount = 0;
    status = BrcmReadBackplane32Locked(Ctx, SI_ENUM_BASE_DEFAULT + CC_REG_EROMPTR, &eromAddr);
    if (!NT_SUCCESS(status) || eromAddr == 0 || eromAddr == 0xFFFFFFFFUL) {
        return STATUS_DEVICE_DATA_ERROR;
    }

    while (descType != DMP_DESC_EOT && guard++ < 512UL) {
        ULONG val = 0;
        USHORT partNum;
        UCHAR nmw, nsw, rev;
        ULONG base = 0, wrap = 0;

        status = BrcmEromNext32Locked(Ctx, &eromAddr, &val, &descType);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        if ((val & DMP_DESC_VALID) == 0 || descType == DMP_DESC_EMPTY) {
            continue;
        }
        if (descType != DMP_DESC_COMPONENT) {
            continue;
        }

        partNum = (USHORT)((val & DMP_COMP_PARTNUM) >> DMP_COMP_PARTNUM_S);

        status = BrcmEromNext32Locked(Ctx, &eromAddr, &val, &descType);
        if (!NT_SUCCESS(status) || (val & DMP_DESC_TYPE_MSK) != DMP_DESC_COMPONENT) {
            return STATUS_DATA_ERROR;
        }

        nmw = (UCHAR)((val & DMP_COMP_NUM_MWRAP) >> DMP_COMP_NUM_MWRAP_S);
        nsw = (UCHAR)((val & DMP_COMP_NUM_SWRAP) >> DMP_COMP_NUM_SWRAP_S);
        rev = (UCHAR)((val & DMP_COMP_REVISION)  >> DMP_COMP_REVISION_S);

        if ((nmw + nsw) == 0 && partNum != BCMA_CORE_PMU && partNum != BCMA_CORE_GCI) {
            continue;
        }

        if (!NT_SUCCESS(BrcmDmpGetRegAddrLocked(Ctx, &eromAddr, &base, &wrap))) {
            continue;
        }

        if (Ctx->CoreCount < MAX_AXI_CORES) {
            PAXI_CORE_INFO c = &Ctx->Cores[Ctx->CoreCount++];
            c->Id       = partNum;
            c->Rev      = rev;
            c->Base     = base;
            c->WrapBase = wrap;
        }
    }

    Ctx->CcCore   = BrcmFindCore(Ctx, BCMA_CORE_CHIPCOMMON);
    Ctx->SdioCore = BrcmFindCore(Ctx, BCMA_CORE_SDIO_DEV);
    Ctx->Cr4Core  = BrcmFindCore(Ctx, BCMA_CORE_ARM_CR4);
    Ctx->D11Core  = BrcmFindCore(Ctx, BCMA_CORE_80211);
    Ctx->PmuCore  = BrcmFindCore(Ctx, BCMA_CORE_PMU);

    if (Ctx->CcCore == NULL || Ctx->SdioCore == NULL || Ctx->Cr4Core == NULL) {
        return STATUS_NOT_FOUND;
    }

    return STATUS_SUCCESS;
}

static VOID
BrcmAiCoreDisableLocked(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _In_ PAXI_CORE_INFO Core,
    _In_ ULONG PreReset,
    _In_ ULONG Reset
    )
{
    ULONG regVal = 0;
    ULONG spins;

    if (Core == NULL || Core->WrapBase == 0) {
        return;
    }

    (VOID)BrcmReadBackplane32Locked(Ctx, Core->WrapBase + BCMA_RESET_CTL, &regVal);
    if ((regVal & BCMA_RESET_CTL_RESET) == 0) {
        (VOID)BrcmWriteBackplane32Locked(Ctx,
                                         Core->WrapBase + BCMA_IOCTL,
                                         PreReset | BCMA_IOCTL_FGC | BCMA_IOCTL_CLK);
        (VOID)BrcmReadBackplane32Locked(Ctx, Core->WrapBase + BCMA_IOCTL, &regVal);

        (VOID)BrcmWriteBackplane32Locked(Ctx, Core->WrapBase + BCMA_RESET_CTL, BCMA_RESET_CTL_RESET);
        KeStallExecutionProcessor(20);

        for (spins = 0; spins < 50; spins++) {
            (VOID)BrcmReadBackplane32Locked(Ctx, Core->WrapBase + BCMA_RESET_CTL, &regVal);
            if (regVal == BCMA_RESET_CTL_RESET) {
                break;
            }
            KeStallExecutionProcessor(10);
        }
    }

    (VOID)BrcmWriteBackplane32Locked(Ctx,
                                     Core->WrapBase + BCMA_IOCTL,
                                     Reset | BCMA_IOCTL_FGC | BCMA_IOCTL_CLK);
    (VOID)BrcmReadBackplane32Locked(Ctx, Core->WrapBase + BCMA_IOCTL, &regVal);
}

static VOID
BrcmAiCoreResetLocked(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _In_ PAXI_CORE_INFO Core,
    _In_ ULONG PreReset,
    _In_ ULONG Reset,
    _In_ ULONG PostReset
    )
{
    ULONG regVal = 0;
    ULONG count;

    if (Core == NULL || Core->WrapBase == 0) {
        return;
    }

    BrcmAiCoreDisableLocked(Ctx, Core, PreReset, Reset);

    for (count = 0; count < 50; count++) {
        (VOID)BrcmReadBackplane32Locked(Ctx, Core->WrapBase + BCMA_RESET_CTL, &regVal);
        if ((regVal & BCMA_RESET_CTL_RESET) == 0) {
            break;
        }
        (VOID)BrcmWriteBackplane32Locked(Ctx, Core->WrapBase + BCMA_RESET_CTL, 0);
        KeStallExecutionProcessor(50);
    }

    (VOID)BrcmWriteBackplane32Locked(Ctx, Core->WrapBase + BCMA_IOCTL, PostReset | BCMA_IOCTL_CLK);
    (VOID)BrcmReadBackplane32Locked(Ctx, Core->WrapBase + BCMA_IOCTL, &regVal);
}

static ULONG
BrcmGetCr4TcmSizeLocked(
    _In_ PBRCM_SDIO_CONTEXT Ctx
    )
{
    ULONG coreCap = 0;
    ULONG nab, nbb, totb, idx;
    ULONG memSize = 0;

    if (!NT_SUCCESS(BrcmReadBackplane32Locked(Ctx, Ctx->Cr4Core->Base + ARMCR4_CAP, &coreCap))) {
        return 0;
    }

    nab  = coreCap & ARMCR4_TCBANB_MASK;
    nbb  = (coreCap & ARMCR4_TCBBNB_MASK) >> ARMCR4_TCBBNB_SHIFT;
    totb = nab + nbb;

    for (idx = 0; idx < totb; idx++) {
        ULONG bxInfo = 0;
        ULONG blkSize = ARMCR4_BSZ_MULT;

        if (!NT_SUCCESS(BrcmWriteBackplane32Locked(Ctx, Ctx->Cr4Core->Base + ARMCR4_BANKIDX, idx)) ||
            !NT_SUCCESS(BrcmReadBackplane32Locked(Ctx, Ctx->Cr4Core->Base + ARMCR4_BANKINFO, &bxInfo))) {
            return 0;
        }
        if ((bxInfo & ARMCR4_BLK_1K_MASK) != 0) {
            blkSize >>= 3;
        }
        memSize += ((bxInfo & ARMCR4_BSZ_MASK) + 1UL) * blkSize;
    }

    return memSize;
}

/* =========================================================================
 * File Loading & Broadcom NVRAM Multi-String Binary Formatter
 * ========================================================================= */

static VOID
BrcmInitDriverPackageDir(
    _In_ PUNICODE_STRING RegistryPath
    )
{
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    UNICODE_STRING valName;
    UCHAR infoBuf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + 520];
    PKEY_VALUE_PARTIAL_INFORMATION kvpi = (PKEY_VALUE_PARTIAL_INFORMATION)infoBuf;
    ULONG resLen = 0;

    RtlZeroMemory(g_DriverPkgDir, sizeof(g_DriverPkgDir));
    if (RegistryPath == NULL) {
        return;
    }

    InitializeObjectAttributes(&oa, RegistryPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa))) {
        return;
    }

    RtlInitUnicodeString(&valName, L"ImagePath");
    if (NT_SUCCESS(ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, kvpi, sizeof(infoBuf), &resLen)) &&
        (kvpi->Type == REG_SZ || kvpi->Type == REG_EXPAND_SZ) &&
        kvpi->DataLength >= sizeof(WCHAR)) {
        const WCHAR *src = (const WCHAR *)kvpi->Data;
        ULONG chars = kvpi->DataLength / sizeof(WCHAR);
        LONG lastSlash = -1;
        ULONG i;

        while (chars > 0 && src[chars - 1] == L'\0') {
            chars--;
        }
        for (i = 0; i < chars; i++) {
            if (src[i] == L'\\') {
                lastSlash = (LONG)i;
            }
        }

        if (lastSlash >= 0) {
            ULONG dirChars = (ULONG)lastSlash + 1UL;
            ULONG outPos = 0;
            if (src[0] != L'\\') {
                static const WCHAR sysRoot[] = L"\\SystemRoot\\";
                RtlCopyMemory(g_DriverPkgDir, sysRoot, 12 * sizeof(WCHAR));
                outPos = 12UL;
            }
            if (((SIZE_T)outPos + (SIZE_T)dirChars) < RTL_NUMBER_OF(g_DriverPkgDir)) {
                RtlCopyMemory(&g_DriverPkgDir[outPos], src, (SIZE_T)dirChars * sizeof(WCHAR));
                g_DriverPkgDir[outPos + dirChars] = L'\0';
            } else {
                g_DriverPkgDir[0] = L'\0';
            }
        }
    }

    ZwClose(hKey);
}

static NTSTATUS
BrcmLoadDriverFileByPath(
    _In_ PCWSTR FilePath,
    _Outptr_result_bytebuffer_(*OutSize) PUCHAR *OutBuf,
    _Out_ PULONG OutSize
    )
{
    UNICODE_STRING uPath;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    HANDLE hFile = NULL;
    FILE_STANDARD_INFORMATION stdInfo;
    PUCHAR buf;
    ULONG sz;
    NTSTATUS status;

    *OutBuf  = NULL;
    *OutSize = 0;

    RtlInitUnicodeString(&uPath, FilePath);
    InitializeObjectAttributes(&oa, &uPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    status = ZwCreateFile(&hFile,
                          GENERIC_READ | SYNCHRONIZE,
                          &oa,
                          &iosb,
                          NULL,
                          FILE_ATTRIBUTE_NORMAL,
                          FILE_SHARE_READ,
                          FILE_OPEN,
                          FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE,
                          NULL,
                          0);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = ZwQueryInformationFile(hFile, &iosb, &stdInfo, sizeof(stdInfo), FileStandardInformation);
    if (!NT_SUCCESS(status) || stdInfo.EndOfFile.QuadPart <= 0 || stdInfo.EndOfFile.QuadPart > (2 * 1024 * 1024)) {
        ZwClose(hFile);
        return NT_SUCCESS(status) ? STATUS_INVALID_IMAGE_FORMAT : status;
    }

    sz  = (ULONG)stdInfo.EndOfFile.QuadPart;
    buf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, sz, 'wfRB');
    if (buf == NULL) {
        ZwClose(hFile);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    status = ZwReadFile(hFile, NULL, NULL, NULL, &iosb, buf, sz, NULL, NULL);
    ZwClose(hFile);

    if (!NT_SUCCESS(status) || iosb.Information != sz) {
        ExFreePoolWithTag(buf, 'wfRB');
        return NT_SUCCESS(status) ? STATUS_END_OF_FILE : status;
    }

    *OutBuf  = buf;
    *OutSize = sz;
    return STATUS_SUCCESS;
}

static NTSTATUS
BrcmLoadDriverFile(
    _In_ PCWSTR LeafName,
    _In_ PCWSTR FallbackPath,
    _Outptr_result_bytebuffer_(*OutSize) PUCHAR *OutBuf,
    _Out_ PULONG OutSize
    )
{
    if (g_DriverPkgDir[0] != L'\0') {
        WCHAR fullPath[320];
        SIZE_T dirLen = wcslen(g_DriverPkgDir);
        SIZE_T leafLen = wcslen(LeafName);
        if (dirLen + leafLen < RTL_NUMBER_OF(fullPath)) {
            RtlCopyMemory(fullPath, g_DriverPkgDir, dirLen * sizeof(WCHAR));
            RtlCopyMemory(&fullPath[dirLen], LeafName, (leafLen + 1) * sizeof(WCHAR));
            NTSTATUS st = BrcmLoadDriverFileByPath(fullPath, OutBuf, OutSize);
            if (NT_SUCCESS(st)) {
                return st;
            }
        }
    }
    return BrcmLoadDriverFileByPath(FallbackPath, OutBuf, OutSize);
}

static VOID
BrcmComputeFactoryWifiMac(
    _In_ WDFDEVICE Device,
    _Out_writes_bytes_(6) PUCHAR WifiMac
    )
{
    UNICODE_STRING varName;
    RASPUTWIN_BOARD_MACS_VAR boardMacs;
    ULONG varLen;
    ACPI_EVAL_INPUT_BUFFER input;
    UCHAR outBuf[sizeof(ACPI_EVAL_OUTPUT_BUFFER) + 32];
    PACPI_EVAL_OUTPUT_BUFFER output = (PACPI_EVAL_OUTPUT_BUFFER)outBuf;
    WDF_MEMORY_DESCRIPTOR inDesc, outDesc;
    ULONG_PTR bytesRet = 0;
    UNICODE_STRING mboxName;
    WDFIOTARGET ioTarget = NULL;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    DECLSPEC_ALIGN(16) ULONG propBuf[8];
    WDF_MEMORY_DESCRIPTOR memDesc;
    NTSTATUS status;

    /* Default fallback Raspberry Pi 5 OUI Wi-Fi MAC */
    WifiMac[0] = 0xD8;
    WifiMac[1] = 0x3A;
    WifiMac[2] = 0xDD;
    WifiMac[3] = 0x98;
    WifiMac[4] = 0x0B;
    WifiMac[5] = 0xD7;

    /* 1. Primary zero-race source: UEFI Runtime Variable populated from VideoCore VII OTP at boot */
    RtlInitUnicodeString(&varName, RASPUTWIN_BOARD_MACS_VAR_NAME);
    RtlZeroMemory(&boardMacs, sizeof(boardMacs));
    varLen = sizeof(boardMacs);
    status = ExGetFirmwareEnvironmentVariable(
        &varName,
        (LPGUID)&GUID_RPI_PLATFORM_FORMSET,
        &boardMacs,
        &varLen,
        NULL
    );
    if (NT_SUCCESS(status) &&
        varLen >= sizeof(boardMacs) &&
        boardMacs.Magic == RASPUTWIN_BOARD_MACS_MAGIC &&
        (boardMacs.WifiMac[0] | boardMacs.WifiMac[1] | boardMacs.WifiMac[2] |
         boardMacs.WifiMac[3] | boardMacs.WifiMac[4] | boardMacs.WifiMac[5]) != 0U) {
        RtlCopyMemory(WifiMac, boardMacs.WifiMac, 6);
        return;
    }

    /* 2. ACPI source: \_SB.SDC1.WLAN.WMAC / \_SB.SDC1.WMAC integer object patched by RpiPlatformDxe */
    RtlZeroMemory(&input, sizeof(input));
    input.Signature = ACPI_EVAL_INPUT_BUFFER_SIGNATURE;
    input.MethodNameAsUlong = 'CAMW'; /* "WMAC" */
    RtlZeroMemory(outBuf, sizeof(outBuf));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &input, sizeof(input));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, outBuf, sizeof(outBuf));
    status = WdfIoTargetSendIoctlSynchronously(
        WdfDeviceGetIoTarget(Device),
        NULL,
        IOCTL_ACPI_EVAL_METHOD,
        &inDesc,
        &outDesc,
        NULL,
        &bytesRet
    );
    if (NT_SUCCESS(status) &&
        output->Signature == ACPI_EVAL_OUTPUT_BUFFER_SIGNATURE &&
        output->Count >= 1 &&
        output->Argument[0].Type == ACPI_METHOD_ARGUMENT_INTEGER) {
        ULONGLONG wmac = 0ULL;
        if (output->Argument[0].DataLength >= sizeof(ULONGLONG)) {
            RtlCopyMemory(&wmac, output->Argument[0].Data, sizeof(ULONGLONG));
        } else {
            wmac = output->Argument[0].Argument;
        }
        if ((wmac & 0xFFFFFFFFFFFFULL) != 0ULL && (wmac & 0xFFFFFFFFFFFFULL) != 0xFFFFFFFFFFFFULL) {
            WifiMac[0] = (UCHAR)((wmac >> 0)  & 0xFFU);
            WifiMac[1] = (UCHAR)((wmac >> 8)  & 0xFFU);
            WifiMac[2] = (UCHAR)((wmac >> 16) & 0xFFU);
            WifiMac[3] = (UCHAR)((wmac >> 24) & 0xFFU);
            WifiMac[4] = (UCHAR)((wmac >> 32) & 0xFFU);
            WifiMac[5] = (UCHAR)((wmac >> 40) & 0xFFU);
            return;
        }
    }

    /* 3. Secondary fallback: VideoCore VII Property Mailbox */
    RtlInitUnicodeString(&mboxName, BCM2712_MBOX_SYMLINK_KERNEL);
    status = WdfIoTargetCreate(Device, WDF_NO_OBJECT_ATTRIBUTES, &ioTarget);
    if (!NT_SUCCESS(status)) {
        return;
    }

    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, &mboxName, GENERIC_READ | GENERIC_WRITE);
    status = WdfIoTargetOpen(ioTarget, &openParams);
    if (NT_SUCCESS(status)) {
        RtlZeroMemory(propBuf, sizeof(propBuf));
        propBuf[0] = sizeof(propBuf);
        propBuf[1] = RPI_FIRMWARE_STATUS_REQUEST;
        propBuf[2] = RPI_FIRMWARE_TAG_GET_BOARD_MAC;
        propBuf[3] = 8;

        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&memDesc, propBuf, sizeof(propBuf));
        status = WdfIoTargetSendIoctlSynchronously(ioTarget,
                                                    NULL,
                                                    IOCTL_BCM2712_MBOX_PROPERTY,
                                                    &memDesc,
                                                    &memDesc,
                                                    NULL,
                                                    NULL);
        if (NT_SUCCESS(status) && propBuf[1] == RPI_FIRMWARE_STATUS_SUCCESS) {
            const UCHAR *mac = (const UCHAR *)&propBuf[5];
            /* Official Raspberry Pi firmware convention: WLAN MAC = ETH MAC ^ 00:00:00:55:55:55 */
            WifiMac[0] = mac[0];
            WifiMac[1] = mac[1];
            WifiMac[2] = mac[2];
            WifiMac[3] = mac[3] ^ 0x55U;
            WifiMac[4] = mac[4] ^ 0x55U;
            WifiMac[5] = mac[5] ^ 0x55U;
        }
        WdfIoTargetClose(ioTarget);
    }

    WdfObjectDelete(ioTarget);
}

static NTSTATUS
BrcmBuildNvramImage(
    _In_reads_bytes_(TxtLen) const UCHAR *TxtData,
    _In_ ULONG TxtLen,
    _In_reads_bytes_(6) const UCHAR *WifiMac,
    _Outptr_result_bytebuffer_(*OutNvLen) PUCHAR *OutNvBuf,
    _Out_ PULONG OutNvLen
    )
{
    ULONG allocSz = TxtLen + 128UL;
    PUCHAR out;
    ULONG outPos = 0;
    ULONG i = 0;
    ULONG paddedLen;
    ULONG words;
    ULONG token;

    *OutNvBuf = NULL;
    *OutNvLen = 0;

    if (TxtLen == 0 || TxtLen > 65536UL) {
        return STATUS_INVALID_PARAMETER;
    }

    out = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, allocSz, 'vnRB');
    if (out == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    while (i < TxtLen) {
        ULONG lineStart, lineEnd, trimEnd;

        /* Skip leading whitespace / CR / LF */
        while (i < TxtLen && (TxtData[i] == ' ' || TxtData[i] == '\t' ||
                              TxtData[i] == '\r' || TxtData[i] == '\n' || TxtData[i] == '\0')) {
            i++;
        }
        if (i >= TxtLen) {
            break;
        }

        lineStart = i;
        while (i < TxtLen) {
#pragma warning(suppress: 6385) /* i < TxtLen verified directly by loop condition */
            UCHAR ch = TxtData[i];
            if (ch == '\n' || ch == '\r' || ch == '\0') {
                break;
            }
            i++;
        }
        lineEnd = i;

        /* Strip inline '#' comments and trailing spaces */
        trimEnd = lineStart;
        while (trimEnd < lineEnd && trimEnd < TxtLen && TxtData[trimEnd] != '#') {
            trimEnd++;
        }
        while (trimEnd > lineStart && (TxtData[trimEnd - 1] == ' ' || TxtData[trimEnd - 1] == '\t')) {
            trimEnd--;
        }

        if (trimEnd > lineStart && trimEnd <= TxtLen) {
            ULONG kvLen = trimEnd - lineStart;
            /* Strip template macaddr=... so our factory OTP Wi-Fi MAC overrides it */
            if (!(kvLen >= 8UL && RtlCompareMemory(&TxtData[lineStart], "macaddr=", 8) == 8)) {
                if ((SIZE_T)outPos + (SIZE_T)kvLen + 64U <= (SIZE_T)allocSz) {
                    RtlCopyMemory(&out[outPos], &TxtData[lineStart], kvLen);
                    outPos += kvLen;
                    out[outPos++] = '\0';
                }
            }
        }
    }

    if ((SIZE_T)outPos + 64U > (SIZE_T)allocSz) {
        ExFreePoolWithTag(out, 'vnRB');
        return STATUS_BUFFER_OVERFLOW;
    }

    /* Append "macaddr=xx:xx:xx:xx:xx:xx\0" (26 bytes) directly */
    {
        static const CHAR hexDigits[] = "0123456789abcdef";
        static const CHAR prefix[]    = "macaddr=";
        ULONG m;

        RtlCopyMemory(&out[outPos], prefix, 8);
        outPos += 8;
        for (m = 0; m < 6; m++) {
            out[outPos++] = hexDigits[(WifiMac[m] >> 4) & 0x0FU];
            out[outPos++] = hexDigits[WifiMac[m] & 0x0FU];
            if (m < 5) {
                out[outPos++] = ':';
            }
        }
        out[outPos++] = '\0';
    }

    /* Extra trailing NUL + round up to 4-byte boundary + 32-bit (~words << 16 | words) token */
    paddedLen = (outPos + 1UL + 3UL) & ~3UL;
    while (outPos < paddedLen) {
        out[outPos++] = 0;
    }

    words = paddedLen / 4UL;
    token = ((~words) << 16) | (words & 0x0000FFFFUL);
    out[outPos++] = (UCHAR)(token & 0xFFUL);
    out[outPos++] = (UCHAR)((token >> 8) & 0xFFUL);
    out[outPos++] = (UCHAR)((token >> 16) & 0xFFUL);
    out[outPos++] = (UCHAR)((token >> 24) & 0xFFUL);

    *OutNvBuf = out;
    *OutNvLen = outPos;
    return STATUS_SUCCESS;
}

/* =========================================================================
 * Complete CYW43455 Backplane & ARM CR4 Bring-Up Sequence
 * ========================================================================= */

static NTSTATUS
BrcmBringUpCyw43455Locked(
    _In_ PBRCM_SDIO_CONTEXT Ctx,
    _In_reads_bytes_(FwLen) const UCHAR *FwBuf,
    _In_ ULONG FwLen,
    _In_reads_bytes_(NvLen) const UCHAR *NvBuf,
    _In_ ULONG NvLen
    )
{
    UCHAR val8 = 0;
    ULONG val32 = 0;
    ULONG spins;
    USHORT fn1Blk = (USHORT)SDIO_FN1_BLOCK_SIZE;
    SDBUS_REQUEST_PACKET sdrp;
    ULONG rstVec = 0;
    PAXI_CORE_INFO pmu;
    NTSTATUS status;

    WriteRelease(&Ctx->CurrentSbWindow, (LONG)0xFFFFFFFFUL);

    /* 1. Clear Function 2 enable, enable Function 1 in CCCR 0x02, and wait for SDIO_FUNC_READY_1 (0x02) */
    status = BrcmSdioCmd52Locked(Ctx, 0, SDIO_CCCR_IOEx, FALSE, &val8);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    val8 = (UCHAR)((val8 & ~SDIO_FUNC_ENABLE_2) | SDIO_FUNC_ENABLE_1);
    status = BrcmSdioCmd52Locked(Ctx, 0, SDIO_CCCR_IOEx, TRUE, &val8);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    for (spins = 0; spins < 100; spins++) {
        val8 = 0;
        status = BrcmSdioCmd52Locked(Ctx, 0, SDIO_CCCR_IORx, FALSE, &val8);
        if (NT_SUCCESS(status) && (val8 & SDIO_FUNC_READY_1) != 0) {
            break;
        }
        BrcmSleepMs(5);
    }
    if ((val8 & SDIO_FUNC_READY_1) == 0) {
        return STATUS_IO_TIMEOUT;
    }

    /* 2. Program Function 1 block size = 64 bytes (both sdbus property + FBR1) and FBR2 = 512 bytes */
    RtlZeroMemory(&sdrp, sizeof(sdrp));
    sdrp.RequestFunction = SDRF_SET_PROPERTY;
    sdrp.Parameters.GetSetProperty.Property = SDP_FUNCTION_BLOCK_LENGTH;
    sdrp.Parameters.GetSetProperty.Buffer   = &fn1Blk;
    sdrp.Parameters.GetSetProperty.Length   = sizeof(fn1Blk);
    (VOID)SdBusSubmitRequest(Ctx->SdBusIf.Context, &sdrp);

    val8 = (UCHAR)(SDIO_FN1_BLOCK_SIZE & 0xFFU);
    (VOID)BrcmSdioCmd52Locked(Ctx, 0, SDIO_FBR_BLKSIZE_LO(1), TRUE, &val8);
    val8 = (UCHAR)((SDIO_FN1_BLOCK_SIZE >> 8) & 0xFFU);
    (VOID)BrcmSdioCmd52Locked(Ctx, 0, SDIO_FBR_BLKSIZE_HI(1), TRUE, &val8);

    val8 = (UCHAR)(SDIO_FN2_BLOCK_SIZE & 0xFFU);
    (VOID)BrcmSdioCmd52Locked(Ctx, 0, SDIO_FBR_BLKSIZE_LO(2), TRUE, &val8);
    val8 = (UCHAR)((SDIO_FN2_BLOCK_SIZE >> 8) & 0xFFU);
    (VOID)BrcmSdioCmd52Locked(Ctx, 0, SDIO_FBR_BLKSIZE_HI(2), TRUE, &val8);

    /* 3. Request SBSDIO ALP backplane clock via Function 1 CHIPCLKCSR */
    val8 = SBSDIO_FORCE_HW_CLKREQ_OFF | SBSDIO_ALP_AVAIL_REQ;
    status = BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_FUNC1_CHIPCLKCSR, TRUE, &val8);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    for (spins = 0; spins < 50; spins++) {
        val8 = 0;
        (VOID)BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_FUNC1_CHIPCLKCSR, FALSE, &val8);
        if ((val8 & SBSDIO_AVBITS) != 0) {
            break;
        }
        BrcmSleepMs(1);
    }
    if ((val8 & SBSDIO_AVBITS) == 0) {
        return STATUS_IO_TIMEOUT;
    }

    val8 = SBSDIO_FORCE_HW_CLKREQ_OFF | SBSDIO_FORCE_ALP;
    (VOID)BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_FUNC1_CHIPCLKCSR, TRUE, &val8);
    KeStallExecutionProcessor(70);
    val8 = 0;
    (VOID)BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_FUNC1_SDIOPULLUP, TRUE, &val8);

    /* 4. Read ChipCommon chipid @ 0x18000000 and scan AXI DMP EROM */
    status = BrcmReadBackplane32Locked(Ctx, SI_ENUM_BASE_DEFAULT + CC_REG_CHIPID, &val32);
    if (!NT_SUCCESS(status) || val32 == 0xFFFFFFFFUL) {
        return STATUS_DEVICE_HARDWARE_ERROR;
    }
    Ctx->ChipId  = val32 & CID_ID_MASK;
    Ctx->ChipRev = (val32 & CID_REV_MASK) >> CID_REV_SHIFT;
    if (((val32 & CID_TYPE_MASK) >> CID_TYPE_SHIFT) != SOCI_AI) {
        return STATUS_NOT_SUPPORTED;
    }

    status = BrcmScanAxiEromLocked(Ctx);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    /* 5. Put ARM_CR4 and D11 cores into BCMA/AI passive reset */
    val32 = 0;
    (VOID)BrcmReadBackplane32Locked(Ctx, Ctx->Cr4Core->WrapBase + BCMA_IOCTL, &val32);
    val32 &= ARMCR4_BCMA_IOCTL_CPUHALT;
    BrcmAiCoreResetLocked(Ctx,
                          Ctx->Cr4Core,
                          val32,
                          ARMCR4_BCMA_IOCTL_CPUHALT,
                          ARMCR4_BCMA_IOCTL_CPUHALT);

    if (Ctx->D11Core != NULL) {
        BrcmAiCoreDisableLocked(Ctx,
                                Ctx->D11Core,
                                D11_BCMA_IOCTL_PHYRESET | D11_BCMA_IOCTL_PHYCLOCKEN,
                                D11_BCMA_IOCTL_PHYCLOCKEN);
    }

    /* 6. Determine ARM_CR4 TCM RAM base & size */
    Ctx->TcmRamBase = BCM43455_TCM_RAMBASE;
    Ctx->TcmRamSize = BrcmGetCr4TcmSizeLocked(Ctx);
    if (Ctx->TcmRamSize == 0) {
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    /* Enable KSO if SDIO core rev >= 12, set CARDCTRL_WLANRESET & PMU RES_RELOAD */
    if (Ctx->SdioCore->Rev >= 12) {
        val8 = 0;
        if (NT_SUCCESS(BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_FUNC1_SLEEPCSR, FALSE, &val8))) {
            if ((val8 & SBSDIO_SLPCSR_KSO) == 0) {
                val8 |= SBSDIO_SLPCSR_KSO;
                (VOID)BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_FUNC1_SLEEPCSR, TRUE, &val8);
            }
        }
    }

    val8 = 0;
    if (NT_SUCCESS(BrcmSdioCmd52Locked(Ctx, 0, SDIO_CCCR_BRCM_CARDCTRL, FALSE, &val8))) {
        val8 |= SDIO_CCCR_BRCM_WLANRESET;
        (VOID)BrcmSdioCmd52Locked(Ctx, 0, SDIO_CCCR_BRCM_CARDCTRL, TRUE, &val8);
    }

    pmu = (Ctx->PmuCore != NULL) ? Ctx->PmuCore : Ctx->CcCore;
    if (NT_SUCCESS(BrcmReadBackplane32Locked(Ctx, pmu->Base + CC_REG_PMUCONTROL, &val32))) {
        val32 |= BCMA_CC_PMU_CTL_RES_RELOAD;
        (VOID)BrcmWriteBackplane32Locked(Ctx, pmu->Base + CC_REG_PMUCONTROL, val32);
    }

    /* 7. Validate pre-loaded firmware & NVRAM sizes against TCM RAM */
    if ((FwLen + NvLen) > Ctx->TcmRamSize || FwLen < 4UL) {
        return STATUS_BUFFER_OVERFLOW;
    }

    rstVec = (ULONG)FwBuf[0] |
             ((ULONG)FwBuf[1] << 8) |
             ((ULONG)FwBuf[2] << 16) |
             ((ULONG)FwBuf[3] << 24);

    /* 8. Download firmware to 0x00198000 and NVRAM to top of TCM RAM */
    status = BrcmRamWriteLocked(Ctx, Ctx->TcmRamBase, FwBuf, FwLen);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = BrcmRamWriteLocked(Ctx, Ctx->TcmRamBase + Ctx->TcmRamSize - NvLen, NvBuf, NvLen);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    /* 9. Mask hostintmask, clear SDIO interrupts, write rstVec @ 0x00000000, release ARM_CR4! */
    (VOID)BrcmWriteBackplane32Locked(Ctx, Ctx->SdioCore->Base + SD_REG_HOSTINTMASK, 0);
    (VOID)BrcmWriteBackplane32Locked(Ctx, Ctx->SdioCore->Base + SD_REG_INTSTATUS, 0xFFFFFFFFUL);
    status = BrcmRamWriteLocked(Ctx, 0x00000000UL, (const UCHAR *)&rstVec, sizeof(rstVec));
    if (!NT_SUCCESS(status)) {
        return status;
    }

    BrcmAiCoreResetLocked(Ctx, Ctx->Cr4Core, ARMCR4_BCMA_IOCTL_CPUHALT, 0, 0);

    /* 10. Request HT clock on backplane and verify ARM CR4 HND-RTE sdpcm_shared boot handshake */
    val8 = SBSDIO_FORCE_HT;
    (VOID)BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_FUNC1_CHIPCLKCSR, TRUE, &val8);
    for (spins = 0; spins < 250; spins++) {
        val8 = 0;
        (VOID)BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_FUNC1_CHIPCLKCSR, FALSE, &val8);
        if ((val8 & SBSDIO_HT_AVAIL) != 0) {
            break;
        }
        BrcmSleepMs(2);
    }
    if ((val8 & SBSDIO_HT_AVAIL) == 0) {
        return STATUS_IO_TIMEOUT;
    }

    {
        UCHAR ioeAfter = 0, iorAfter = 0;
        NTSTATUS fn2EnSt;
        BOOLEAN cr4SharedReady = FALSE;
        ULONG ramTopPtrAddr = Ctx->TcmRamBase + Ctx->TcmRamSize - sizeof(ULONG);
        ULONG nvramToken = 0;

        if (NvLen >= sizeof(ULONG)) {
            RtlCopyMemory(&nvramToken, &NvBuf[NvLen - sizeof(ULONG)], sizeof(ULONG));
        }

        /*
         * Deterministic CR4 RTOS readiness proof (ISC Broadcom SDPCM shared-RAM handshake):
         * Once ARM CR4 executes from rstVec, parses NVRAM, and initializes SDPCM, it
         * overwrites the NVRAM length token at (TcmRamBase + TcmRamSize - 4) with the
         * TCM pointer to struct sdpcm_shared whose low byte is SDPCM_SHARED_VERSION (1..4).
         */
        for (spins = 0; spins < 250; spins++) {
            ULONG shAddr = 0;
            if (NT_SUCCESS(BrcmReadBackplane32Locked(Ctx, ramTopPtrAddr, &shAddr)) &&
                shAddr != nvramToken &&
                shAddr >= Ctx->TcmRamBase &&
                shAddr <= (Ctx->TcmRamBase + Ctx->TcmRamSize - 24UL) &&
                (shAddr & 3UL) == 0UL) {
                ULONG shFlags = 0;
                if (NT_SUCCESS(BrcmReadBackplane32Locked(Ctx, shAddr, &shFlags))) {
                    ULONG shVer = shFlags & 0xFFUL;
                    if (shVer >= 1UL && shVer <= 4UL) {
                        cr4SharedReady = TRUE;
                        break;
                    }
                }
            }
            BrcmSleepMs(2);
        }

        if (!cr4SharedReady) {
            return STATUS_DEVICE_NOT_READY;
        }

        /* Clear any stale boot-time SDIO core interrupt latches now that CR4 sdpcm_shared is up */
        (VOID)BrcmWriteBackplane32Locked(Ctx, Ctx->SdioCore->Base + SD_REG_HOSTINTMASK, 0);
        (VOID)BrcmWriteBackplane32Locked(Ctx, Ctx->SdioCore->Base + SD_REG_INTSTATUS, 0xFFFFFFFFUL);

        /* Inform CR4 of SDPCM protocol v4 via TOSBMAILBOXDATA BEFORE asserting CCCR IOE2 */
        (VOID)BrcmWriteBackplane32Locked(Ctx,
                                         Ctx->SdioCore->Base + SD_REG_TOSBMAILBOXDATA,
                                         SDPCM_PROT_VERSION_SHIFTED);

        (VOID)BrcmSdioCmd52Locked(Ctx, 0, SDIO_CCCR_IOEx, FALSE, &ioeAfter);
        val8 = ioeAfter | SDIO_FUNC_ENABLE_1 | SDIO_FUNC_ENABLE_2;
        fn2EnSt = BrcmSdioCmd52Locked(Ctx, 0, SDIO_CCCR_IOEx, TRUE, &val8);

        if (NT_SUCCESS(fn2EnSt)) {
            /* Check whether sdbus.sys permitted FN_1 to set IOE2 or masked it for FN_2 PDO */
            (VOID)BrcmSdioCmd52Locked(Ctx, 0, SDIO_CCCR_IOEx, FALSE, &ioeAfter);
            if ((ioeAfter & SDIO_FUNC_ENABLE_2) != 0) {
                for (spins = 0; spins < 250; spins++) {
                    iorAfter = 0;
                    (VOID)BrcmSdioCmd52Locked(Ctx, 0, SDIO_CCCR_IORx, FALSE, &iorAfter);
                    if ((iorAfter & SDIO_FUNC_READY_2) != 0) {
                        break;
                    }
                    BrcmSleepMs(2);
                }
                if ((iorAfter & SDIO_FUNC_READY_2) == 0) {
                    return STATUS_DEVICE_NOT_READY;
                }
            } else {
                (VOID)BrcmSdioCmd52Locked(Ctx, 0, SDIO_CCCR_IORx, FALSE, &iorAfter);
            }
        } else {
            /* sdbus.sys restricts Function 2 IO_ENABLE bit to the FN_2 PDO; FN_2 driver sets & verifies IOR2 */
            (VOID)BrcmSdioCmd52Locked(Ctx, 0, SDIO_CCCR_IORx, FALSE, &iorAfter);
        }

        if ((iorAfter & SDIO_FUNC_READY_2) != 0) {
            UCHAR wm = CY_43455_F2_WATERMARK;
            UCHAR devCtl = 0;
            UCHAR mesBusy = CY_43455_MESBUSYCTRL;

            (VOID)BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_WATERMARK, TRUE, &wm);
            if (NT_SUCCESS(BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_DEVICE_CTL, FALSE, &devCtl))) {
                devCtl |= SBSDIO_DEVCTL_F2WM_ENAB;
                (VOID)BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_DEVICE_CTL, TRUE, &devCtl);
            }
            (VOID)BrcmSdioCmd52Locked(Ctx, 1, SBSDIO_FUNC1_MESBUSYCTRL, TRUE, &mesBusy);
        }

        Ctx->FirmwareBytes  = FwLen;
        Ctx->NvramBytes     = NvLen;
        Ctx->FirmwareLoaded = TRUE;
    }

    return STATUS_SUCCESS;
}

/* =========================================================================
 * Exported FN_1 Bus Interface Callbacks (for brcmfmac.sys FN_2 WifiCx driver)
 * ========================================================================= */

static NTSTATUS
BrcmIfRwByte(
    _In_ PVOID Context,
    _In_ UCHAR FunctionNum,
    _In_ ULONG Address,
    _In_ BOOLEAN Write,
    _Inout_ PUCHAR Data
    )
{
    PBRCM_SDIO_CONTEXT ctx = (PBRCM_SDIO_CONTEXT)Context;
    NTSTATUS status;

    WdfWaitLockAcquire(ctx->IoLock, NULL);
    if (!ctx->SdBusOpened || !ctx->FirmwareLoaded) {
        WdfWaitLockRelease(ctx->IoLock);
        return STATUS_DEVICE_NOT_READY;
    }
    status = BrcmSdioCmd52Locked(ctx, FunctionNum, Address, Write, Data);
    WdfWaitLockRelease(ctx->IoLock);
    return status;
}

static NTSTATUS
BrcmIfRwBackplane32(
    _In_ PVOID Context,
    _In_ ULONG BackplaneAddr,
    _In_ BOOLEAN Write,
    _Inout_ PULONG Value
    )
{
    PBRCM_SDIO_CONTEXT ctx = (PBRCM_SDIO_CONTEXT)Context;
    NTSTATUS status;

    WdfWaitLockAcquire(ctx->IoLock, NULL);
    if (!ctx->SdBusOpened || !ctx->FirmwareLoaded) {
        WdfWaitLockRelease(ctx->IoLock);
        return STATUS_DEVICE_NOT_READY;
    }
    if (Write) {
        status = BrcmWriteBackplane32Locked(ctx, BackplaneAddr, *Value);
    } else {
        status = BrcmReadBackplane32Locked(ctx, BackplaneAddr, Value);
    }
    WdfWaitLockRelease(ctx->IoLock);
    return status;
}

static NTSTATUS
BrcmIfSetWindow(
    _In_ PVOID Context,
    _In_ ULONG BackplaneAddr
    )
{
    PBRCM_SDIO_CONTEXT ctx = (PBRCM_SDIO_CONTEXT)Context;
    ULONG targetWin = BackplaneAddr & SBSDIO_SBWINDOW_MASK;
    NTSTATUS status;

    if (ctx->SdBusOpened && ctx->FirmwareLoaded &&
        (ULONG)ReadAcquire(&ctx->CurrentSbWindow) == targetWin) {
        return STATUS_SUCCESS;
    }

    WdfWaitLockAcquire(ctx->IoLock, NULL);
    if (!ctx->SdBusOpened || !ctx->FirmwareLoaded) {
        WdfWaitLockRelease(ctx->IoLock);
        return STATUS_DEVICE_NOT_READY;
    }
    status = BrcmSetBackplaneWindowLocked(ctx, BackplaneAddr);
    WdfWaitLockRelease(ctx->IoLock);
    return status;
}

static VOID
BrcmIfSetIrqCallback(
    _In_ PVOID Context,
    _In_opt_ PFN_BRCMFMAC_FN2_IRQ_CB Callback,
    _In_opt_ PVOID CallbackContext
    )
{
    PBRCM_SDIO_CONTEXT ctx = (PBRCM_SDIO_CONTEXT)Context;
    SDBUS_REQUEST_PACKET sdrp;
    BOOLEAN intEn = (Callback != NULL) ? TRUE : FALSE;
    UCHAR val8;

    WdfSpinLockAcquire(ctx->IrqCbLock);
    ctx->Fn2IrqCallback = Callback;
    ctx->Fn2IrqContext  = CallbackContext;
    WdfSpinLockRelease(ctx->IrqCbLock);

    WdfWaitLockAcquire(ctx->IoLock, NULL);
    if (ctx->SdBusOpened) {
        if (intEn) {
            val8 = SDIO_CCCR_IEN_FUNC0 | SDIO_CCCR_IEN_FUNC1 | SDIO_CCCR_IEN_FUNC2;
            if (!NT_SUCCESS(BrcmSdioCmd52Locked(ctx, 0, SDIO_CCCR_IENx, TRUE, &val8))) {
                val8 = SDIO_CCCR_IEN_FUNC0 | SDIO_CCCR_IEN_FUNC1;
                (VOID)BrcmSdioCmd52Locked(ctx, 0, SDIO_CCCR_IENx, TRUE, &val8);
            }
        }
        RtlZeroMemory(&sdrp, sizeof(sdrp));
        sdrp.RequestFunction = SDRF_SET_PROPERTY;
        sdrp.Parameters.GetSetProperty.Property = SDP_FUNCTION_INT_ENABLE;
        sdrp.Parameters.GetSetProperty.Buffer   = &intEn;
        sdrp.Parameters.GetSetProperty.Length   = sizeof(intEn);
        (VOID)SdBusSubmitRequest(ctx->SdBusIf.Context, &sdrp);
    }
    WdfWaitLockRelease(ctx->IoLock);
}

static VOID
BrcmIfAckIrq(
    _In_ PVOID Context
    )
{
    PBRCM_SDIO_CONTEXT ctx = (PBRCM_SDIO_CONTEXT)Context;
    if (ctx->SdBusOpened && ctx->SdBusIf.AcknowledgeInterrupt != NULL) {
        (VOID)ctx->SdBusIf.AcknowledgeInterrupt(ctx->SdBusIf.Context);
    }
}

VOID
BrcmFn1SdioIrqCallback(
    _In_ PVOID CallbackRoutineContext,
    _In_ ULONG InterruptType
    )
{
    PBRCM_SDIO_CONTEXT ctx = (PBRCM_SDIO_CONTEXT)CallbackRoutineContext;
    PFN_BRCMFMAC_FN2_IRQ_CB cb;
    PVOID cbCtx;

    UNREFERENCED_PARAMETER(InterruptType);

    WdfSpinLockAcquire(ctx->IrqCbLock);
    cb    = ctx->Fn2IrqCallback;
    cbCtx = ctx->Fn2IrqContext;
    WdfSpinLockRelease(ctx->IrqCbLock);

    if (cb != NULL) {
        cb(cbCtx);
    } else if (ctx->SdBusIf.AcknowledgeInterrupt != NULL) {
        (VOID)ctx->SdBusIf.AcknowledgeInterrupt(ctx->SdBusIf.Context);
    }
}

/* =========================================================================
 * Companion Control Device (\\.\BrcmFmacFn1)
 * ========================================================================= */

static VOID
BrcmSdioDispatchIoctlForCtx(
    _In_opt_ PBRCM_SDIO_CONTEXT ctx,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ ULONG IoControlCode
    )
{
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t info = 0;

    if (ctx == NULL || !ctx->FirmwareLoaded) {
        WdfRequestComplete(Request, STATUS_DEVICE_NOT_READY);
        return;
    }

    switch (IoControlCode) {
    case IOCTL_BRCMFMAC_SDIO_GET_DIAG:
    {
        PBRCMFMAC_SDIO_DIAG diag = NULL;
        UCHAR ioe = 0, ior = 0, clk = 0;
        ULONG intst = 0;

        if (OutputBufferLength < sizeof(BRCMFMAC_SDIO_DIAG)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*diag), (PVOID *)&diag, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }

        RtlZeroMemory(diag, sizeof(*diag));
        WdfWaitLockAcquire(ctx->IoLock, NULL);
        (VOID)BrcmSdioCmd52Locked(ctx, 0, SDIO_CCCR_IOEx, FALSE, &ioe);
        (VOID)BrcmSdioCmd52Locked(ctx, 0, SDIO_CCCR_IORx, FALSE, &ior);
        (VOID)BrcmSdioCmd52Locked(ctx, 1, SBSDIO_FUNC1_CHIPCLKCSR, FALSE, &clk);
        if (ctx->SdioCore != NULL) {
            (VOID)BrcmReadBackplane32Locked(ctx, ctx->SdioCore->Base + SD_REG_INTSTATUS, &intst);
        }
        WdfWaitLockRelease(ctx->IoLock);

        diag->ChipId         = ctx->ChipId;
        diag->ChipRev        = ctx->ChipRev;
        diag->ChipCommonBase = (ctx->CcCore != NULL)   ? ctx->CcCore->Base   : 0;
        diag->SdioCoreBase   = (ctx->SdioCore != NULL) ? ctx->SdioCore->Base : 0;
        diag->SdioCoreRev    = (ctx->SdioCore != NULL) ? ctx->SdioCore->Rev  : 0;
        diag->ArmCr4Base     = (ctx->Cr4Core != NULL)  ? ctx->Cr4Core->Base  : 0;
        diag->ArmCr4WrapBase = (ctx->Cr4Core != NULL)  ? ctx->Cr4Core->WrapBase : 0;
        diag->D11CoreBase    = (ctx->D11Core != NULL)  ? ctx->D11Core->Base  : 0;
        diag->PmuCoreBase    = (ctx->PmuCore != NULL)  ? ctx->PmuCore->Base  : 0;
        diag->TcmRamBase     = ctx->TcmRamBase;
        diag->TcmRamSize     = ctx->TcmRamSize;
        diag->FirmwareBytes  = ctx->FirmwareBytes;
        diag->NvramBytes     = ctx->NvramBytes;
        diag->FirmwareLoaded = ctx->FirmwareLoaded ? 1UL : 0UL;
        diag->CccrIoEnable   = ioe;
        diag->CccrIoReady    = ior;
        diag->ChipClkCsr     = clk;
        diag->SdioIntStatus  = intst;
        RtlCopyMemory(diag->WifiMac, ctx->WifiMac, 6);

        info   = sizeof(*diag);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_BRCMFMAC_SDIO_QUERY_BUS_IF:
    {
        PIRP irp = WdfRequestWdmGetIrp(Request);
        PBRCMFMAC_FN1_BUS_INTERFACE busIf = NULL;

        if (irp == NULL || irp->RequestorMode != KernelMode) {
            status = STATUS_ACCESS_DENIED;
            break;
        }
        if (OutputBufferLength < sizeof(BRCMFMAC_FN1_BUS_INTERFACE)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*busIf), (PVOID *)&busIf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }

        RtlZeroMemory(busIf, sizeof(*busIf));
        busIf->Context            = ctx;
        busIf->RwByte             = BrcmIfRwByte;
        busIf->RwBackplane32      = BrcmIfRwBackplane32;
        busIf->SetBackplaneWindow = BrcmIfSetWindow;
        busIf->SetIrqCallback     = BrcmIfSetIrqCallback;
        busIf->AckIrq             = BrcmIfAckIrq;
        busIf->ChipId             = ctx->ChipId;
        busIf->ChipRev            = ctx->ChipRev;
        busIf->ChipCommonBase     = (ctx->CcCore != NULL)   ? ctx->CcCore->Base   : 0;
        busIf->SdioCoreBase       = (ctx->SdioCore != NULL) ? ctx->SdioCore->Base : 0;
        busIf->SdioCoreRev        = (ctx->SdioCore != NULL) ? ctx->SdioCore->Rev  : 0;
        RtlCopyMemory(busIf->WifiMac, ctx->WifiMac, 6);

        info   = sizeof(*busIf);
        status = STATUS_SUCCESS;
        break;
    }

    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfRequestCompleteWithInformation(Request, status, info);
}

VOID
BrcmSdioFdoEvtIoDeviceControl(
    _In_ WDFQUEUE Queue,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ size_t InputBufferLength,
    _In_ ULONG IoControlCode
    )
{
    PBRCM_SDIO_CONTEXT ctx = BrcmSdioGetContext(WdfIoQueueGetDevice(Queue));
    UNREFERENCED_PARAMETER(InputBufferLength);

    if (WdfRequestGetRequestorMode(Request) != KernelMode) {
        WdfRequestComplete(Request, STATUS_ACCESS_DENIED);
        return;
    }
    BrcmSdioDispatchIoctlForCtx(ctx, Request, OutputBufferLength, IoControlCode);
}

VOID
BrcmSdioCtlEvtIoDeviceControl(
    _In_ WDFQUEUE Queue,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ size_t InputBufferLength,
    _In_ ULONG IoControlCode
    )
{
    PBRCM_SDIO_CONTEXT ctx;
    UNREFERENCED_PARAMETER(Queue);
    UNREFERENCED_PARAMETER(InputBufferLength);

    WdfSpinLockAcquire(g_Fn1CtlLock);
    ctx = g_ActiveFn1Ctx;
    WdfSpinLockRelease(g_Fn1CtlLock);

    BrcmSdioDispatchIoctlForCtx(ctx, Request, OutputBufferLength, IoControlCode);
}

static VOID
BrcmEnsureFn1CtlDevice(
    _In_ WDFDRIVER Driver
    )
{
    PWDFDEVICE_INIT ctlInit;
    WDF_IO_QUEUE_CONFIG qCfg;
    UNICODE_STRING devName, symName;
    WDFDEVICE ctlDev = NULL;
    WDFQUEUE ctlQueue = NULL;
    NTSTATUS status;

    WdfSpinLockAcquire(g_Fn1CtlLock);
    if (g_Fn1CtlDevice != NULL) {
        WdfSpinLockRelease(g_Fn1CtlLock);
        return;
    }
    WdfSpinLockRelease(g_Fn1CtlLock);

    ctlInit = WdfControlDeviceInitAllocate(Driver, &SDDL_DEVOBJ_SYS_ALL_ADM_ALL);
    if (ctlInit == NULL) {
        return;
    }

    WdfDeviceInitSetIoType(ctlInit, WdfDeviceIoBuffered);
    RtlInitUnicodeString(&devName, BRCMFMAC_FN1_CTL_DEVICE_NAME);
    status = WdfDeviceInitAssignName(ctlInit, &devName);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(ctlInit);
        return;
    }

    status = WdfDeviceCreate(&ctlInit, WDF_NO_OBJECT_ATTRIBUTES, &ctlDev);
    if (!NT_SUCCESS(status)) {
        if (ctlInit != NULL) {
            WdfDeviceInitFree(ctlInit);
        }
        return;
    }

    RtlInitUnicodeString(&symName, BRCMFMAC_FN1_SYMLINK_KERNEL);
    status = WdfDeviceCreateSymbolicLink(ctlDev, &symName);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        return;
    }

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qCfg, WdfIoQueueDispatchParallel);
    qCfg.EvtIoDeviceControl = BrcmSdioCtlEvtIoDeviceControl;
    status = WdfIoQueueCreate(ctlDev, &qCfg, WDF_NO_OBJECT_ATTRIBUTES, &ctlQueue);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        return;
    }

    WdfControlFinishInitializing(ctlDev);

    WdfSpinLockAcquire(g_Fn1CtlLock);
    if (g_Fn1CtlDevice == NULL) {
        g_Fn1CtlDevice = ctlDev;
        g_Fn1CtlQueue  = ctlQueue;
        ctlDev = NULL;
    }
    WdfSpinLockRelease(g_Fn1CtlLock);

    if (ctlDev != NULL) {
        WdfObjectDelete(ctlDev);
    }
}

/* =========================================================================
 * WDF Driver & PnP/Power Callbacks
 * ========================================================================= */

static UCHAR
BrcmDetectSdioFuncFromHwId(
    _In_ WDFDEVICE Device
    )
{
    WDFMEMORY mem = NULL;
    NTSTATUS status;
    UCHAR fn = 1;

    status = WdfDeviceAllocAndQueryProperty(Device,
                                            DevicePropertyHardwareID,
                                            NonPagedPoolNx,
                                            WDF_NO_OBJECT_ATTRIBUTES,
                                            &mem);
    if (NT_SUCCESS(status) && mem != NULL) {
        size_t len = 0;
        PCWSTR str = (PCWSTR)WdfMemoryGetBuffer(mem, &len);
        size_t chars = len / sizeof(WCHAR);
        size_t i;

        for (i = 0; i + 4 <= chars; i++) {
            if ((str[i] == L'F' || str[i] == L'f') &&
                (str[i + 1] == L'N' || str[i + 1] == L'n') &&
                str[i + 2] == L'_') {
                if (str[i + 3] == L'3') {
                    fn = 3;
                    break;
                } else if (str[i + 3] == L'1') {
                    fn = 1;
                    break;
                }
            }
        }
        WdfObjectDelete(mem);
    }

    return fn;
}

NTSTATUS
DriverEntry(
    _In_ PDRIVER_OBJECT DriverObject,
    _In_ PUNICODE_STRING RegistryPath
    )
{
    WDF_DRIVER_CONFIG config;
    NTSTATUS status;

    WDF_DRIVER_CONFIG_INIT(&config, BrcmSdioEvtDeviceAdd);
    config.EvtDriverUnload = BrcmSdioEvtDriverUnload;

    status = WdfDriverCreate(DriverObject,
                             RegistryPath,
                             WDF_NO_OBJECT_ATTRIBUTES,
                             &config,
                             WDF_NO_HANDLE);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    BrcmInitDriverPackageDir(RegistryPath);
    return WdfSpinLockCreate(WDF_NO_OBJECT_ATTRIBUTES, &g_Fn1CtlLock);
}

VOID
BrcmSdioEvtDriverUnload(
    _In_ WDFDRIVER Driver
    )
{
    WDFSPINLOCK ctlLock     = g_Fn1CtlLock;
    WDFDEVICE   ctlToDelete = NULL;
    WDFQUEUE    qToPurge    = NULL;

    UNREFERENCED_PARAMETER(Driver);

    if (ctlLock != NULL) {
        WdfSpinLockAcquire(ctlLock);
        g_ActiveFn1Ctx = NULL;
        ctlToDelete    = g_Fn1CtlDevice;
        g_Fn1CtlDevice = NULL;
        qToPurge       = g_Fn1CtlQueue;
        g_Fn1CtlQueue  = NULL;
        WdfSpinLockRelease(ctlLock);
    } else {
        ctlToDelete    = g_Fn1CtlDevice;
        g_Fn1CtlDevice = NULL;
        qToPurge       = g_Fn1CtlQueue;
        g_Fn1CtlQueue  = NULL;
    }

    if (qToPurge != NULL) {
        WdfIoQueuePurgeSynchronously(qToPurge);
    }
    if (ctlToDelete != NULL) {
        WdfObjectDelete(ctlToDelete);
    }
}

NTSTATUS
BrcmSdioEvtDeviceAdd(
    _In_ WDFDRIVER Driver,
    _Inout_ PWDFDEVICE_INIT DeviceInit
    )
{
    WDF_PNPPOWER_EVENT_CALLBACKS pnpCallbacks;
    WDF_OBJECT_ATTRIBUTES attrs;
    WDFDEVICE device;
    PBRCM_SDIO_CONTEXT ctx;
    SDBUS_INTERFACE_PARAMETERS ifParams;
    NTSTATUS status;

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpCallbacks);
    pnpCallbacks.EvtDeviceReleaseHardware = BrcmSdioEvtReleaseHardware;
    pnpCallbacks.EvtDeviceD0Entry         = BrcmSdioEvtD0Entry;
    pnpCallbacks.EvtDeviceD0Exit          = BrcmSdioEvtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, BRCM_SDIO_CONTEXT);
    attrs.EvtCleanupCallback = BrcmSdioEvtDeviceCleanup;
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx = BrcmSdioGetContext(device);
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Device  = device;
    ctx->FuncNum = BrcmDetectSdioFuncFromHwId(device);

    if (ctx->FuncNum == 1) {
        ctx->Cmd53DmaBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, RAMRW_CHUNK_BYTES, 'mdRB');
        if (ctx->Cmd53DmaBuf == NULL) {
            return STATUS_INSUFFICIENT_RESOURCES;
        }
    }

    {
        WDF_OBJECT_ATTRIBUTES lockAttrs;
        WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
        lockAttrs.ParentObject = device;

        status = WdfWaitLockCreate(&lockAttrs, &ctx->IoLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }

        status = WdfSpinLockCreate(&lockAttrs, &ctx->IrqCbLock);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    status = SdBusOpenInterface(WdfDeviceWdmGetPhysicalDevice(device),
                                &ctx->SdBusIf,
                                sizeof(SDBUS_INTERFACE_STANDARD),
                                SDBUS_INTERFACE_VERSION);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    ctx->SdBusOpened = TRUE;

    RtlZeroMemory(&ifParams, sizeof(ifParams));
    ifParams.Size          = sizeof(SDBUS_INTERFACE_PARAMETERS);
    ifParams.SdioFlags     = SDIO_FLAG_DO_NOT_MANAGE_IO_ENABLE;
    ifParams.TargetObject  = WdfDeviceWdmGetAttachedDevice(device);
    if (ctx->FuncNum == 1) {
        ifParams.DeviceGeneratesInterrupts = TRUE;
        ifParams.CallbackAtDpcLevel        = TRUE;
        ifParams.CallbackRoutine           = BrcmFn1SdioIrqCallback;
        ifParams.CallbackRoutineContext    = ctx;
    } else {
        ifParams.DeviceGeneratesInterrupts = FALSE;
    }

    status = ctx->SdBusIf.InitializeInterface(ctx->SdBusIf.Context, &ifParams);
    if (!NT_SUCCESS(status)) {
        if (ctx->SdBusIf.InterfaceDereference != NULL) {
            ctx->SdBusIf.InterfaceDereference(ctx->SdBusIf.Context);
        }
        ctx->SdBusOpened = FALSE;
        return status;
    }

    if (ctx->FuncNum == 1) {
        WDF_IO_QUEUE_CONFIG fdoQCfg;

        WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&fdoQCfg, WdfIoQueueDispatchParallel);
        fdoQCfg.PowerManaged       = WdfFalse;
        fdoQCfg.EvtIoDeviceControl = BrcmSdioFdoEvtIoDeviceControl;
        status = WdfIoQueueCreate(device, &fdoQCfg, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
        if (!NT_SUCCESS(status)) {
            return status;
        }

        status = WdfDeviceCreateDeviceInterface(device, &GUID_DEVINTERFACE_BRCMFMAC_FN1, NULL);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        /* Keep interface disabled until CR4 firmware + sdpcm_shared are verified ready in D0Entry */
        WdfDeviceSetDeviceInterfaceStateEx(device, &GUID_DEVINTERFACE_BRCMFMAC_FN1, NULL, FALSE);

        BrcmEnsureFn1CtlDevice(Driver);
    }

    return STATUS_SUCCESS;
}

VOID
BrcmSdioEvtDeviceCleanup(
    _In_ WDFOBJECT Object
    )
{
    PBRCM_SDIO_CONTEXT ctx = BrcmSdioGetContext((WDFDEVICE)Object);

    if (ctx->FuncNum == 1 && g_Fn1CtlLock != NULL) {
        WdfSpinLockAcquire(g_Fn1CtlLock);
        if (g_ActiveFn1Ctx == ctx) {
            g_ActiveFn1Ctx = NULL;
        }
        WdfSpinLockRelease(g_Fn1CtlLock);
    }

    if (ctx->SdBusOpened) {
        if (ctx->SdBusIf.InterfaceDereference != NULL) {
            ctx->SdBusIf.InterfaceDereference(ctx->SdBusIf.Context);
        }
        ctx->SdBusOpened = FALSE;
    }

    if (ctx->Cmd53DmaBuf != NULL) {
        ExFreePoolWithTag(ctx->Cmd53DmaBuf, 'mdRB');
        ctx->Cmd53DmaBuf = NULL;
    }
}

NTSTATUS
BrcmSdioEvtReleaseHardware(
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesTranslated
    )
{
    PBRCM_SDIO_CONTEXT ctx = BrcmSdioGetContext(Device);
    WDFDEVICE ctlToDelete = NULL;
    WDFQUEUE  qToPurge    = NULL;

    UNREFERENCED_PARAMETER(ResourcesTranslated);

    if (ctx->FuncNum == 1) {
        WDFSPINLOCK ctlLock = g_Fn1CtlLock;
        WdfDeviceSetDeviceInterfaceState(Device, &GUID_DEVINTERFACE_BRCMFMAC_FN1, NULL, FALSE);
        WdfWaitLockAcquire(ctx->IoLock, NULL);
        ctx->FirmwareLoaded = FALSE;
        WdfWaitLockRelease(ctx->IoLock);
        WdfSpinLockAcquire(ctlLock);
        if (g_ActiveFn1Ctx == ctx) {
            g_ActiveFn1Ctx = NULL;
        }
        ctlToDelete    = g_Fn1CtlDevice;
        g_Fn1CtlDevice = NULL;
        qToPurge       = g_Fn1CtlQueue;
        g_Fn1CtlQueue  = NULL;
        WdfSpinLockRelease(ctlLock);

        /* Purge parallel control queue synchronously BEFORE deleting ControlDevice or
         * allowing WDF to tear down ctx / Cmd53DmaBuf in BrcmSdioEvtDeviceCleanup. */
        if (qToPurge != NULL) {
            WdfIoQueuePurgeSynchronously(qToPurge);
        }
        if (ctlToDelete != NULL) {
            WdfObjectDelete(ctlToDelete);
        }
    }

    return STATUS_SUCCESS;
}

NTSTATUS
BrcmSdioEvtD0Entry(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE PreviousState
    )
{
    PBRCM_SDIO_CONTEXT ctx = BrcmSdioGetContext(Device);
    PUCHAR fwBuf = NULL, txtBuf = NULL, nvBuf = NULL;
    ULONG fwLen = 0, txtLen = 0, nvLen = 0;
    SDBUS_REQUEST_PACKET sdrp;
    BOOLEAN intDisable = FALSE;
    NTSTATUS status;

    UNREFERENCED_PARAMETER(PreviousState);

    /* Function 3 is the unused SDIO BT endpoint (Pi 5 uses BCM7271 UART for BT) */
    if (ctx->FuncNum != 1) {
        return STATUS_SUCCESS;
    }

    /* Keep card interrupts masked until FN_2 WifiCx driver registers SetIrqCallback */
    RtlZeroMemory(&sdrp, sizeof(sdrp));
    sdrp.RequestFunction = SDRF_SET_PROPERTY;
    sdrp.Parameters.GetSetProperty.Property = SDP_FUNCTION_INT_ENABLE;
    sdrp.Parameters.GetSetProperty.Buffer   = &intDisable;
    sdrp.Parameters.GetSetProperty.Length   = sizeof(intDisable);
    (VOID)SdBusSubmitRequest(ctx->SdBusIf.Context, &sdrp);

    /* Load firmware, NVRAM, and factory OTP Wi-Fi MAC at PASSIVE_LEVEL before locking */
    BrcmComputeFactoryWifiMac(Device, ctx->WifiMac);

    status = BrcmLoadDriverFile(CYW43455_FW_BIN_NAME, CYW43455_FW_BIN_FALLBACK, &fwBuf, &fwLen);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = BrcmLoadDriverFile(CYW43455_NVRAM_TXT_NAME, CYW43455_NVRAM_TXT_FALLBACK, &txtBuf, &txtLen);
    if (!NT_SUCCESS(status)) {
        ExFreePoolWithTag(fwBuf, 'wfRB');
        return status;
    }

    status = BrcmBuildNvramImage(txtBuf, txtLen, ctx->WifiMac, &nvBuf, &nvLen);
    ExFreePoolWithTag(txtBuf, 'wfRB');
    if (!NT_SUCCESS(status)) {
        ExFreePoolWithTag(fwBuf, 'wfRB');
        return status;
    }

    status = STATUS_DEVICE_NOT_READY;
    for (ULONG attempt = 0; attempt < 3UL; attempt++) {
        WdfWaitLockAcquire(ctx->IoLock, NULL);
        if (attempt > 0) {
            UCHAR abortFn1 = 0x01U;
            (VOID)BrcmSdioCmd52Locked(ctx, 0, SDIO_CCCR_ABORT, TRUE, &abortFn1);
        }
        status = BrcmBringUpCyw43455Locked(ctx, fwBuf, fwLen, nvBuf, nvLen);
        WdfWaitLockRelease(ctx->IoLock);
        if (NT_SUCCESS(status)) {
            break;
        }
        BrcmSleepMs(50);
    }

    if (g_Fn1CtlLock != NULL) {
        WdfSpinLockAcquire(g_Fn1CtlLock);
        g_ActiveFn1Ctx = NT_SUCCESS(status) ? ctx : NULL;
        WdfSpinLockRelease(g_Fn1CtlLock);
    }

    if (NT_SUCCESS(status)) {
        BrcmEnsureFn1CtlDevice(WdfDeviceGetDriver(Device));
        /* Signal brcmfmac.sys (FN_2) instantaneously via PnP interface arrival */
        WdfDeviceSetDeviceInterfaceState(Device, &GUID_DEVINTERFACE_BRCMFMAC_FN1, NULL, TRUE);
    }

    ExFreePoolWithTag(nvBuf, 'vnRB');
    ExFreePoolWithTag(fwBuf, 'wfRB');
    return status;
}

NTSTATUS
BrcmSdioEvtD0Exit(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE TargetState
    )
{
    PBRCM_SDIO_CONTEXT ctx = BrcmSdioGetContext(Device);

    UNREFERENCED_PARAMETER(TargetState);

    if (ctx->FuncNum == 1) {
        WdfDeviceSetDeviceInterfaceState(Device, &GUID_DEVINTERFACE_BRCMFMAC_FN1, NULL, FALSE);
        BrcmIfSetIrqCallback(ctx, NULL, NULL);
        WdfWaitLockAcquire(ctx->IoLock, NULL);
        ctx->FirmwareLoaded = FALSE;
        WdfWaitLockRelease(ctx->IoLock);
    }

    return STATUS_SUCCESS;
}
