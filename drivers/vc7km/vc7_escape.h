/*
 * RasPutWin - WDDM KMDOD Escape Diagnostic & Verification Contract (vc7_escape.h)
 *
 * Shared between kernel-mode vc7km.sys (Vc7Escape, strictly gated by
 * SeLoadDriverPrivilege) and user-mode vc7_m1_test.exe (D3DKMTEscape).
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#ifndef _VC7_ESCAPE_H_
#define _VC7_ESCAPE_H_

#include "../include/rasputwin_hw.h"

#define VC7_ESCAPE_MAGIC            0x56433745UL /* 'VC7E' */
#define VC7_ESCAPE_VERSION          1UL

typedef enum _VC7_ESCAPE_OP {
    Vc7EscapeQueryTelemetry      = 1,
    Vc7EscapeResetCounters       = 2,
    Vc7EscapeDrawPattern         = 3,
    Vc7EscapeTestModeset         = 4,
    Vc7EscapeRestoreVidPn        = 5,
    Vc7EscapeTestDpms            = 6,
    Vc7EscapeTestTfuBlit         = 7,
    Vc7EscapeQueryWddm2Telemetry = 8,
    Vc7EscapeTestHdmiAudio       = 9,
    Vc7EscapeMpoDiag             = 10,
    Vc7EscapeNode1Diag           = 11,
    Vc7EscapeUserCacheMaintain   = 12,
    Vc7EscapeQuerySeg1SandTag    = 13
} VC7_ESCAPE_OP;

typedef struct _VC7_TARGET_TELEMETRY {
    ULONG   Connected;
    ULONG   HasEdid;
    ULONG   EdidSize;
    ULONG   IsHdmiSink;
    ULONG   SupportsScdc;
    ULONG   ScramblingActive;
    ULONG   PoweredOn;
    ULONG   DpmsOff;
    ULONG   ActiveW;
    ULONG   ActiveH;
    ULONG   ActiveHz;
    ULONG   PixelClockHz;
    ULONG   HvsDispStatus;
    ULONG   PvVControl;
    ULONG   HdmiScramblerCtl;
    ULONG   HdFrameCount;
} VC7_TARGET_TELEMETRY;

typedef struct _VC7_ESCAPE_PACKET {
    ULONG   Magic;
    ULONG   Version;
    ULONG   Op;         /* VC7_ESCAPE_OP */
    ULONG   TargetId;
    ULONG   Param0;     /* Width / RotationDeg / DpmsOff */
    ULONG   Param1;     /* Height / ModeFlag */
    ULONG   Param2;     /* Hz */
    ULONG   Reserved;   /* Out: packed ISR telemetry (see VC7_ESC_ISR_* macros below) */

    /* Output telemetry fields populated on Vc7EscapeQueryTelemetry */
    ULONG   HvsVersion;
    ULONG   IsSteppingD0;
    ULONG   TfuReady;
    ULONG   TfuSelfTestPassed;
    ULONGLONG IsrCount;
    ULONGLONG DpcCount;
    ULONGLONG VsyncCount[2];
    ULONGLONG HpdCount;
    ULONGLONG TfuBlitCount;
    ULONG   MaxIsrTimeUs;
    ULONG   MaxDpcTimeUs;
    ULONG   SourceRotation[2];
    ULONG   TfuDiagStage;
    ULONG   TfuDiagSmsRee;
    ULONG   TfuDiagHubIdent1;
    ULONG   TfuDiagMmuCtl;
    ULONG   TfuDiagIntSts;
    ULONG   TfuDiagDivPack;
    ULONG   TfuDiagSampleGot;
    ULONG   TfuDiagSampleExp;
    VC7_TARGET_TELEMETRY Targets[2];
} VC7_ESCAPE_PACKET, *PVC7_ESCAPE_PACKET;

/* Packed ISR latency & affinity diagnostics returned in VC7_ESCAPE_PACKET::Reserved (0-byte ABI delta):
 *   bits [15:0]  = AvgIsrTimeTenthsUs (average ISR wall duration in 0.1 us units; 0 if IsrCount == 0)
 *   bits [23:16] = IsrCpuMask         (bitmask of logical CPUs 0..7 observed in Vc7InterruptRoutine)
 *   bits [31:24] = IsrOver15UsClamped (clamped 0..255 count of ISR samples > 15 us since reset) */
#define VC7_ESC_PACK_ISR_DIAG(_avgTenths, _cpuMask, _over15) \
    ((((ULONG)(_avgTenths)) & 0xFFFFUL) | \
     ((((ULONG)(_cpuMask)) & 0xFFUL) << 16) | \
     ((((ULONG)(_over15)) & 0xFFUL) << 24))
#define VC7_ESC_ISR_AVG_TENTHS(_pktBase) ((ULONG)((_pktBase).Reserved & 0xFFFFUL))
#define VC7_ESC_ISR_CPU_MASK(_pktBase)   ((ULONG)(((_pktBase).Reserved >> 16) & 0xFFUL))
#define VC7_ESC_ISR_OVER15(_pktBase)     ((ULONG)(((_pktBase).Reserved >> 24) & 0xFFUL))

/* Extended WDDM 2.7 / Node 0 telemetry packet (Op == Vc7EscapeQueryWddm2Telemetry) */
typedef struct _VC7_WDDM2_ESCAPE_PACKET {
    VC7_ESCAPE_PACKET Base;
    ULONG             FullWddmActive;
    ULONG             V3dCore0Ident0;
    ULONG             V3dCore0Ident1;
    ULONG             V3dCore0Ident2;
    ULONG             V3dHubIdent2;
    ULONG             V3dHubIdent3;
    ULONG             Node0SubmittedFence;
    ULONG             Node0CompletedFence;
    ULONGLONG         Node0TfuJobs;
    ULONGLONG         Node0CsdJobs;
    ULONGLONG         Node0ClJobs;
    ULONGLONG         Node0GdiJobs;
    ULONGLONG         Node0PagingOps;
    ULONGLONG         OutomemSpillCount;
    ULONGLONG         MmuSyncCount;
    ULONGLONG         MmuFaultCount;
    ULONG             LastMmuVioAddr;
    ULONG             Node0TdrResetCount;
    ULONGLONG         CachedCleanBytes;
    ULONGLONG         CachedInvalBytes;
    ULONGLONG         LocalVramBytes;
    ULONG             PrimaryFlips;
    ULONG             ActiveProcesses;

    /* Extended display / EDID / LocalVram diagnostics (Issue #7) */
    ULONG             HsmClockHz;
    ULONG             ReservedExt;
    ULONGLONG         LocalVramPhys;
    ULONG             TargetEdidStatus[2];
    ULONG             TargetDdcIic[2];
    ULONG             TargetEdidStage[2];
    ULONG             TargetEdidRetries[2];
    UCHAR             TargetEdidHdr[2][8];
    ULONGLONG         PrimaryPhys[2];
    ULONG             PrimaryWH[2];       /* (Width << 16) | (Height & 0xFFFF) */
    ULONG             CursorVisibleMask;  /* bit 0 = Src0, bit 1 = Src1 */
    ULONG             ReservedExt2;

    /* Extended V3D MMU / GMP fault forensics (Issue #7) */
    ULONG             V3dHubUifCfg;
    ULONG             V3dMmuDebugInfo;
    ULONG             FirstMmuFaultHubSts;
    ULONG             FirstMmuFaultVioAddr;
    ULONG             FirstMmuFaultVioId;
    ULONG             FirstMmuFaultMmuCtl;
    ULONG             FirstMmuFaultGmpSts;
    ULONG             FirstMmuFaultGmpVioAddr;
    ULONG             FirstMmuFaultStage;
    ULONG             FirstMmuFaultHwPte;
    ULONG             FirstMmuFaultShadowPte;
    ULONG             LastMmuFaultHubSts;
    ULONG             LastMmuFaultVioId;
    ULONG             LastMmuFaultMmuCtl;
    ULONG             LastMmuFaultGmpSts;
    ULONG             LastMmuFaultGmpVioAddr;
    ULONG             LastMmuFaultStage;
    ULONG             LastMmuFaultHwPte;
    ULONG             LastMmuFaultShadowPte;
    ULONG             ReservedExt3;
} VC7_WDDM2_ESCAPE_PACKET, *PVC7_WDDM2_ESCAPE_PACKET;

typedef enum _VC7_HDMI_AUDIO_ESCAPE_SUBOP {
    Vc7AudioEscQueryTelemetry = 0, /* Base.Param0 == 0 */
    Vc7AudioEscPlayTestTone   = 1, /* Base.Param0 == 1: TargetId, Param1=HoldMs(0->1500), Param2=KeepActive */
    Vc7AudioEscStopStream     = 2  /* Base.Param0 == 2: TargetId */
} VC7_HDMI_AUDIO_ESCAPE_SUBOP;

/* Dual-HDMI Audio diagnostic & ELD packet (Op == Vc7EscapeTestHdmiAudio) */
typedef struct _VC7_HDMI_AUDIO_ESCAPE_PACKET {
    VC7_ESCAPE_PACKET Base;
    ULONG             AudioHwVerified;
    ULONG             HsmClockHz;
    ULONG             TxMaiChannelMapPor[2];
    ULONG             MaiCtl[2];
    ULONG             MaiThr[2];
    ULONG             MaiFmt[2];
    ULONG             MaiSmp[2];
    ULONG             TxMaiConfig[2];
    ULONG             TxAudioPktConfig[2];
    ULONG             RamPacketConfig[2];
    ULONG             RamPacketStatus[2];
    ULONG             CrpCfg[2];
    ULONG             Cts0[2];
    ULONG             Cts1[2];
    ULONG             ToneFramesTarget;
    ULONG             ToneFramesPushed;
    ULONG             ToneFifoTimeouts;
    ULONG             ToneAcrN;
    ULONG             ToneAcrCts;
    ULONG             MidRamPacketStatus;
    ULONG             MidMaiCtl;
    ULONG             MidCrpCfg;
    ULONG             MidCts0;
    VC7_HDMI_ELD_INFO Eld[2];
} VC7_HDMI_AUDIO_ESCAPE_PACKET, *PVC7_HDMI_AUDIO_ESCAPE_PACKET;

typedef enum _VC7_MPO_ESCAPE_SUBOP {
    Vc7MpoEscQueryTelemetry  = 0, /* Query live MPO3 counters, LBM/UPM usage & SCALER6_BAD_* */
    Vc7MpoEscTestLiveScanout = 1, /* Param1=FormatCase(0=NV12_Lin,1=NV12_S128,2=P030_S128,3=P010_Lin,4=RGB10A2_Lin,5=YUY2_Mpo), Param2=ScaleMode(0=1:1,1=0.5x,2=2.0x) | (CscSlot<<8) */
    Vc7MpoEscTestOverBudget  = 2  /* Test deliberate LBM/UPM/contiguity over-budget rejection */
} VC7_MPO_ESCAPE_SUBOP;

/* HVS6 MPO3 diagnostic, live silicon scanout & budget verification packet (Op == Vc7EscapeMpoDiag) */
typedef struct _VC7_MPO_ESCAPE_PACKET {
    VC7_ESCAPE_PACKET Base;
    ULONG             SubOp;
    ULONG             HvsLbmSize;
    ULONG             HvsUbmSize;
    ULONG             HvsMpoActivePlanes;
    ULONG             HvsMpoPeakPlanes;
    ULONG             MpoFlips;
    ULONG             MpoCheckCalls;
    ULONG             MpoCheckRejected;
    ULONG             ActiveLbmWords[2];
    ULONG             ActiveUpmWords[2];
    ULONG             ActiveUpmHandles[2];
    ULONG             BadCob;
    ULONG             BadLbm;
    ULONG             BadUpm;
    ULONG             BadAxi;
    ULONG             HandleError;
    ULONG             PrimaryFlips;
    /* Output results for TestLiveScanout / TestOverBudget */
    ULONG             TestSupported;
    ULONG             TestFailingPlane;
    ULONG             TestPlanesActive;
    ULONG             TestVsyncDelta;
    ULONG             TestDlistWords;
    ULONGLONG         TestCtxWordMask;
    ULONG             LegacyFlips;
    ULONG             MpoFlipModeActive;
} VC7_MPO_ESCAPE_PACKET, *PVC7_MPO_ESCAPE_PACKET;

typedef enum _VC7_NODE1_ESCAPE_SUBOP {
    Vc7Node1EscQueryTelemetry = 0, /* Query live Node 1 BRCM2716 telemetry & memory counters */
    Vc7Node1EscQueryAllocInfo = 1, /* Query ContigSlice phys/layout for process-owned AllocSlot+Subslice */
    Vc7Node1EscReadSlice      = 2  /* Read up to 4096 bytes from process-owned ContigSlice at ByteOffset */
} VC7_NODE1_ESCAPE_SUBOP;

#define VC7_NODE1_ESC_READ_MAX_BYTES 4096UL

typedef struct _VC7_NODE1_ESCAPE_PACKET {
    VC7_ESCAPE_PACKET Base;
    ULONG             SubOp;
    ULONG             AllocSlot;
    ULONG             Subslice;
    ULONG             ByteOffset;
    ULONG             ByteCount;

    /* Node 1 live telemetry */
    ULONG             Node1Ready;
    ULONG             HevcClockHz;
    ULONG             HevcMinClockHz;
    ULONG             HevcMaxClockHz;
    ULONG             HevcClkBoosted;
    ULONG             HevcContextCount;
    ULONG             HevcActiveSlices;
    ULONG             Node1SubmittedFence;
    ULONG             Node1CompletedFence;
    ULONG             Node1LastCtbCount;
    ULONG             Node1LastP1Status;
    ULONG             HevcIntcReg;
    ULONG             HevcP1StatusReg;
    ULONG             Node1TdrResetCount;
    ULONG             Node0TdrResetCount;
    ULONGLONG         HevcAllocatedBytes;
    ULONGLONG         HevcScratchBytes;
    ULONGLONG         HevcBitstreamBytes;
    ULONGLONG         Node1FramesDecoded;
    ULONGLONG         Node1Phase1Errors;
    ULONGLONG         Node1ScratchGrows;
    ULONGLONG         MmuFaultCount;

    /* Output for QueryAllocInfo / ReadSlice */
    ULONGLONG         SlicePhysAddr;
    ULONG             SliceTotalBytes;
    ULONG             SliceLumaBytes;
    ULONG             SliceChromaOffset;
    ULONG             SliceChromaBytes;
    ULONG             SliceColMvOffset;
    ULONG             SliceColMvBytes;
    ULONG             SliceColHeight;
    ULONG             SliceBytesRead;
    UCHAR             Data[VC7_NODE1_ESC_READ_MAX_BYTES];
} VC7_NODE1_ESCAPE_PACKET, *PVC7_NODE1_ESCAPE_PACKET;

/* Unprivileged PASSIVE_LEVEL user-VA _CCA=0 cache maintenance (Op == Vc7EscapeUserCacheMaintain):
 * Operates strictly on caller's own ProbeForRead-validated user VA (< MmUserProbeAddress) so
 * STAGING readbacks never issue MmMapLockedPages / MmUnmapLockedPages TLBI shootdowns at DISPATCH_LEVEL. */
typedef struct _VC7_USER_CACHE_ESCAPE {
    ULONG     Magic;          /* VC7_ESCAPE_MAGIC */
    ULONG     Version;        /* VC7_ESCAPE_VERSION */
    ULONG     Op;             /* Vc7EscapeUserCacheMaintain (12) */
    ULONG     Flags;          /* Reserved (0) */
    ULONGLONG UserVa;         /* Caller user-mode virtual address */
    ULONGLONG ByteLength;     /* Byte count (<= 256 MB) */
} VC7_USER_CACHE_ESCAPE, *PVC7_USER_CACHE_ESCAPE;

/* Unprivileged read-only query of caller-mapped Segment-1 SAND128 runtime tag page (BD-04, Op == 13):
 * Translates MetaGpuVa via caller's own V3D RootPdPhys, validates Segment-1 bounds, and returns TagWords[0..3].
 * Sub-operations in VC7_SEG1_SAND_TAG_ESCAPE::Reserved (0-byte struct delta, Low-IL / AppContainer safe):
 *   0 = Read 16B SAND128 runtime tag from MetaGpuVa
 *   1 = Write 16B SAND128 runtime tag to writable MetaGpuVa
 *   2 = Lightweight residency probe (1 = Segment 1, 2 = Segment 2)
 *   3 = Cross-process MPO master slot bind
 *   4 = Query KMD runtime capability flags (MetaGpuVa == 0 -> TagWords[0] = VC7_DIAG_CAP_*, TagWords[1] = DriverBuildHex) */
#define VC7_SEG1_ESC_QUERY_KMD_CAPS             4UL
#define VC7_DIAG_CAP_HEVC_ASYNC_SLICE_GATE      (1UL << 0) /* KMD enforces per-slice QueuedDecodeSeq on Node1->Node0 DetileBind */

typedef struct _VC7_SEG1_SAND_TAG_ESCAPE {
    ULONG     Magic;          /* VC7_ESCAPE_MAGIC */
    ULONG     Version;        /* VC7_ESCAPE_VERSION */
    ULONG     Op;             /* Vc7EscapeQuerySeg1SandTag (13) */
    ULONG     Reserved;       /* 0..4 sub-op (see VC7_SEG1_ESC_* above) */
    ULONGLONG MetaGpuVa;      /* Caller-mapped 4KB-aligned GPU VA of Segment-1 runtime tag page (0 for QUERY_KMD_CAPS) */
    ULONG     TagWords[4];    /* Out: [0]=Magic('S128') or VC7_DIAG_CAP_*, [1]=ColH or BuildHex, [2]=UvOff, [3]=UvColH */
} VC7_SEG1_SAND_TAG_ESCAPE, *PVC7_SEG1_SAND_TAG_ESCAPE;

#endif /* _VC7_ESCAPE_H_ */
