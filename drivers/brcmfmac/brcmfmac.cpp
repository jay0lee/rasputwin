//
// RasPutWin - Cypress / Infineon CYW43455 802.11ac Dual-Band Wi-Fi Driver
// Native Windows 11 ARM64 WifiCx 1.1 + NetAdapterCx 2.1 WLAN Driver for Raspberry Pi 5
// Runs on SD\VID_02D0&PID_4345&FN_2 using SDBUS CMD53 and BRCMFMAC_FN1_BUS_INTERFACE (\\.\BrcmFmacFn1)
//
// Copyright (c) 2026 RasPutWin Project. All rights reserved.
// SPDX-License-Identifier: BSD-2-Clause-Patent
//

#include <ntddk.h>
#define NDIS_WDM 1
#define NDIS685 1
#include <ndis.h>
#include <wdf.h>
#include <initguid.h>
#include <wdmguid.h>
#include <ntddsd.h>
#include <windot11.h>
#include <netadaptercx.h>
#include <net/packet.h>
#include <net/fragment.h>
#include <net/logicaladdress.h>
#include <net/virtualaddress.h>
#include <wificx.h>

#pragma warning(push)
#pragma warning(disable: 4100 4127 4200 4201 4458 4505 4996)
#include <dot11wificxtypes.hpp>
#include <dot11wificxintf.h>
#include <TlvGeneratorParser.hpp>
#pragma warning(pop)

#include "../include/rasputwin_hw.h"

#define BRCM_WIFI_TAG 'fWcB'
#define BRCM_TLV_TAG  'vTcB'

//
// Required by WDK <wlan/2.0/arrayofelements.hpp> / TlvGeneratorParser
//
void* __cdecl operator new(size_t Size, ULONG_PTR AllocationContext) throw()
{
    const ULONG tag = (AllocationContext != 0) ? (ULONG)AllocationContext : BRCM_TLV_TAG;
    if (Size == 0) {
        Size = 1;
    }
    return ExAllocatePool2(POOL_FLAG_NON_PAGED, Size, tag);
}

void* __cdecl operator new[](size_t Size, ULONG_PTR AllocationContext) throw()
{
    const ULONG tag = (AllocationContext != 0) ? (ULONG)AllocationContext : BRCM_TLV_TAG;
    if (Size == 0) {
        Size = 1;
    }
    return ExAllocatePool2(POOL_FLAG_NON_PAGED, Size, tag);
}

void __cdecl operator delete(void* Ptr) noexcept
{
    if (Ptr != nullptr) {
        ExFreePool(Ptr);
    }
}

void __cdecl operator delete(void* Ptr, size_t) noexcept
{
    if (Ptr != nullptr) {
        ExFreePool(Ptr);
    }
}

void __cdecl operator delete[](void* Ptr) noexcept
{
    if (Ptr != nullptr) {
        ExFreePool(Ptr);
    }
}

void __cdecl operator delete[](void* Ptr, size_t) noexcept
{
    if (Ptr != nullptr) {
        ExFreePool(Ptr);
    }
}

//
// CYW43455 SDIO Core / SDPCM / BCDC / FWEH Constants
//
#define SDIO_FUNC2_BLOCK_SIZE       512U
#define SDIO_CORE_INTSTATUS         0x0020U
#define SDIO_CORE_HOSTINTMASK       0x0024U
#define SDIO_CORE_TOSBMAILBOX       0x0040U
#define SDIO_CORE_TOSBMAILBOXDATA   0x0048U
#define SDPCM_PROT_VERSION_SHIFTED  (4UL << 16)
#define SBSDIO_FUNC1_WATERMARK      0x10008U
#define SBSDIO_DEVICE_CTL           0x10009U
#define SBSDIO_DEVCTL_F2WM_ENAB     0x10U
#define SBSDIO_FUNC1_CHIPCLKCSR     0x1000EU
#define SBSDIO_FUNC1_MESBUSYCTRL    0x1001DU
#define CY_43455_F2_WATERMARK       0x60U
#define CY_43455_MESBUSYCTRL        0xD0U
#define SBSDIO_HT_AVAIL_REQ         0x10U
#define SBSDIO_HT_AVAIL             0x80U
#define SBSDIO_SB_ACCESS_2_4B_FLAG  0x08000UL

#define I_HMB_FC_STATE              0x00000010U
#define I_HMB_FC_CHANGE             0x00000020U
#define I_HMB_FRAME_IND             0x00000040U
#define I_HMB_HOST_INT              0x00000080U
#define I_HMB_SW_MASK               0x000000F0U

#define SMB_NAK                     0x00000001U
#define SMB_INT_ACK                 0x00000002U

#define SDPCM_HEADER_LEN            12U
#define SDPCM_CHANNEL_CONTROL       0U
#define SDPCM_CHANNEL_EVENT         1U
#define SDPCM_CHANNEL_DATA          2U
#define SDPCM_CHANNEL_GLOM          3U

#define BCDC_HEADER_LEN             4U
#define BCDC_PROTO_VER              2U
#define BCDC_FLAG_VER_SHIFT         4U
#define BCDC_DCMD_LEN               16U

#define BRCMF_C_UP                  2U
#define BRCMF_C_DOWN                3U
#define BRCMF_C_GET_RATE            12U
#define BRCMF_C_SET_INFRA           20U
#define BRCMF_C_SET_AUTH            22U
#define BRCMF_C_GET_BSSID           23U
#define BRCMF_C_SET_SSID            26U
#define BRCMF_C_SET_RADIO           38U
#define BRCMF_C_DISASSOC            52U
#define BRCMF_C_SET_ROAM_TRIGGER    55U
#define BRCMF_C_SET_ROAM_DELTA      57U
#define BRCMF_C_SET_PM              86U
#define BRCMF_C_GET_WSEC            133U
#define BRCMF_C_SET_WSEC            134U
#define BRCMF_C_GET_RSSI            127U
#define BRCMF_C_GET_CHANNEL         29U
#define BRCMF_C_GET_VAR             262U
#define BRCMF_C_SET_VAR             263U

#define BCDC_DCMD_ERROR             0x00000001UL
#define BCDC_DCMD_SET               0x00000002UL
#define BCDC_DCMD_IF_SHIFT          12U
#define BCDC_DCMD_ID_SHIFT          16U

#define BRCMF_E_SET_SSID            0U
#define BRCMF_E_JOIN                1U
#define BRCMF_E_AUTH                3U
#define BRCMF_E_DEAUTH              5U
#define BRCMF_E_DEAUTH_IND          6U
#define BRCMF_E_ASSOC               7U
#define BRCMF_E_ASSOC_IND           8U
#define BRCMF_E_REASSOC_IND         10U
#define BRCMF_E_DISASSOC            11U
#define BRCMF_E_DISASSOC_IND        12U
#define BRCMF_E_LINK                16U
#define BRCMF_E_ROAM                19U
#define BRCMF_E_PSK_SUP             46U
#define BRCMF_E_ESCAN_RESULT        69U
#define BRCMF_E_EXT_AUTH_REQ        187U
#define BRCMF_E_EXT_AUTH_FRAME_RX   188U
#define BRCMF_E_MGMT_FRAME_TXSTATUS 189U
#define BRCMF_E_MGMT_FRAME_OFF_CHAN_COMPLETE 190U
#define BRCMF_E_LAST                197U
#define BRCMF_EVENTING_MASK_LEN     ((BRCMF_E_LAST + 7U) / 8U)
#define BRCMF_E_INTERNAL_CONNECT_TIMEOUT 0xFFFF0001UL
#define BRCMF_E_INTERNAL_SCAN_TIMEOUT    0xFFFF0002UL

#define BRCMF_E_STATUS_SUCCESS      0U
#define BRCMF_E_STATUS_FAIL         1U
#define BRCMF_E_STATUS_TIMEOUT      2U
#define BRCMF_E_STATUS_NO_NETWORKS  3U
#define BRCMF_E_STATUS_ABORT        4U
#define BRCMF_E_STATUS_NO_ACK       5U
#define BRCMF_E_STATUS_PARTIAL      8U
#define BRCMF_E_STATUS_CS_ABORT     12U

#define BRCMF_SCAN_ACTION_START     1U
#define BRCMF_SCAN_ACTION_ABORT     2U
#define BRCMF_SCAN_ESCAN_VERSION    1U

#define BRCMF_MAX_BSS_CACHE         128U
#define BRCM_MAX_SDIO_FRAME         2048U
#define BRCM_MAX_EVENT_DATA_LEN     8192U
#define BRCM_TX_FRAME_BUF_SIZE      2560U
#define BRCM_MAX_RX_BUF             65536U
#define BRCM_RX_RING_CAPACITY       2048U
#define BRCM_TX_RING_CAPACITY       1024U
#define BRCM_EAPOL_RING_RESERVE     16U
#define BRCM_EVENT_QUEUE_CAPACITY   256U
#define BRCM_MAX_FAILED_BSSIDS      8U
#define BRCM_FAILED_BSSID_COOLDOWN_MS 30000ULL
#define BRCM_CONNECT_WATCHDOG_MS    6000L
#define BRCM_SAE_WATCHDOG_MS        3800L
#define BRCM_SAE_STEP_RETRY_MS      1150L
#define BRCM_SCAN_WATCHDOG_MS       8500L
#define BRCM_SAE_COMMIT_DWELL_MS    420U
#define BRCM_SAE_CONFIRM_DWELL_MS   420U
#define BRCM_TRACE_REC_CAP          128U
#define IOCTL_BRCMFMAC_WIFI_GET_TRACE \
    CTL_CODE(FILE_DEVICE_RASPUTWIN_BRCMWIFI, 0x801, METHOD_BUFFERED, FILE_READ_ACCESS)

typedef struct _BRCM_TRACE_REC {
    ULONG  TimeMs;
    ULONG  Tag;
    ULONG  A;
    ULONG  B;
    ULONG  C;
    ULONG  D;
    UCHAR  Mac[6];
    USHORT E;
} BRCM_TRACE_REC, *PBRCM_TRACE_REC;

#pragma pack(push, 1)
typedef struct _BCDC_DCMD {
    ULONG  Cmd;
    ULONG  Len;
    ULONG  Flags;
    ULONG  Status;
} BCDC_DCMD, *PBCDC_DCMD;

typedef struct _BRCMF_EVENT_MSG_BE {
    USHORT Version;
    USHORT Flags;
    ULONG  EventType;
    ULONG  Status;
    ULONG  Reason;
    ULONG  AuthType;
    ULONG  Datalen;
    UCHAR  Addr[6];
    CHAR   IfName[16];
    UCHAR  IfIdx;
    UCHAR  BssCfgIdx;
} BRCMF_EVENT_MSG_BE, *PBRCMF_EVENT_MSG_BE;
#pragma pack(pop)

typedef struct _BRCMF_SSID_LE {
    ULONG  SsidLen;
    UCHAR  Ssid[32];
} BRCMF_SSID_LE, *PBRCMF_SSID_LE;

typedef struct _BRCMF_SCAN_PARAMS_LE {
    BRCMF_SSID_LE SsidLe;
    UCHAR  Bssid[6];
    CHAR   BssType;
    UCHAR  ScanType;
    LONG   NProbes;
    LONG   ActiveTime;
    LONG   PassiveTime;
    LONG   HomeTime;
    LONG   ChannelNum;
    USHORT ChannelList[1];
} BRCMF_SCAN_PARAMS_LE, *PBRCMF_SCAN_PARAMS_LE;

typedef struct _BRCMF_ESCAN_PARAMS_LE {
    ULONG  Version;
    USHORT Action;
    USHORT SyncId;
    BRCMF_SCAN_PARAMS_LE ParamsLe;
} BRCMF_ESCAN_PARAMS_LE, *PBRCMF_ESCAN_PARAMS_LE;

typedef struct _BRCMF_BSS_INFO_LE {
    ULONG  Version;
    ULONG  Length;
    UCHAR  Bssid[6];
    USHORT BeaconPeriod;
    USHORT Capability;
    UCHAR  SsidLen;
    UCHAR  Ssid[32];
    ULONG  RatesetCount;
    UCHAR  RatesetRates[16];
    USHORT Chanspec;
    USHORT AtimWindow;
    UCHAR  DtimPeriod;
    SHORT  Rssi;
    CHAR   PhyNoise;
    UCHAR  NCap;
    ULONG  NbssCap;
    UCHAR  CtlCh;
    ULONG  Reserved32[1];
    UCHAR  Flags;
    UCHAR  Reserved[3];
    UCHAR  BasicMcs[16];
    USHORT IeOffset;
    ULONG  IeLength;
    SHORT  Snr;
} BRCMF_BSS_INFO_LE, *PBRCMF_BSS_INFO_LE;

typedef struct _BRCMF_ESCAN_RESULT_LE {
    ULONG  Buflen;
    ULONG  Version;
    USHORT SyncId;
    USHORT BssCount;
    BRCMF_BSS_INFO_LE BssInfo[1];
} BRCMF_ESCAN_RESULT_LE, *PBRCMF_ESCAN_RESULT_LE;

typedef struct _BRCMF_ASSOC_PARAMS_LE {
    UCHAR  Bssid[6];
    ULONG  ChanspecNum;
    USHORT ChanspecList[1];
} BRCMF_ASSOC_PARAMS_LE, *PBRCMF_ASSOC_PARAMS_LE;

typedef struct _BRCMF_EXT_JOIN_PARAMS_LE {
    BRCMF_SSID_LE SsidLe;
    struct {
        CHAR   ScanType;
        LONG   NProbes;
        LONG   ActiveTime;
        LONG   PassiveTime;
        LONG   HomeTime;
    } ScanLe;
    BRCMF_ASSOC_PARAMS_LE AssocLe;
} BRCMF_EXT_JOIN_PARAMS_LE, *PBRCMF_EXT_JOIN_PARAMS_LE;

typedef struct _BRCMF_WSEC_KEY_LE {
    ULONG  Index;
    ULONG  Len;
    UCHAR  Data[32];
    ULONG  Pad1[18];
    ULONG  Algo;
    ULONG  Flags;
    ULONG  Pad2[3];
    ULONG  IvInitialized;
    ULONG  Pad3;
    struct {
        ULONG  Hi;
        USHORT Lo;
    } RxIv;
    ULONG  Pad4[2];
    UCHAR  Ea[6];
} BRCMF_WSEC_KEY_LE, *PBRCMF_WSEC_KEY_LE;

typedef struct _BRCMF_CLMLOAD_HDR {
    USHORT Flag;
    USHORT DloadType;
    ULONG  Len;
    ULONG  Crc;
} BRCMF_CLMLOAD_HDR, *PBRCMF_CLMLOAD_HDR;

typedef struct _BRCMF_ASSOC_INFO_LEN_LE {
    ULONG  ReqLen;
    ULONG  RespLen;
    ULONG  Flags;
} BRCMF_ASSOC_INFO_LEN_LE, *PBRCMF_ASSOC_INFO_LEN_LE;

typedef struct _BRCMF_AUTH_REQ_STATUS_LE {
    USHORT Flags;
    UCHAR  PeerMac[6];
    ULONG  SsidLen;
    UCHAR  Ssid[32];
    UCHAR  Pmkid[16];
} BRCMF_AUTH_REQ_STATUS_LE, *PBRCMF_AUTH_REQ_STATUS_LE;

typedef struct _BRCMF_RX_MGMT_DATA_BE {
    USHORT Version;
    USHORT Chanspec;
    ULONG  Rssi;
    ULONG  Mactime;
    ULONG  Rate;
} BRCMF_RX_MGMT_DATA_BE, *PBRCMF_RX_MGMT_DATA_BE;

typedef struct _BRCMF_MF_PARAMS_LE {
    ULONG  Version;
    ULONG  DwellTime;
    USHORT Len;
    USHORT FrameControl;
    USHORT Channel;
    UCHAR  Da[6];
    UCHAR  Bssid[6];
    ULONG  PacketId;
    UCHAR  Data[1];
} BRCMF_MF_PARAMS_LE, *PBRCMF_MF_PARAMS_LE;

static_assert(sizeof(BRCMF_BSS_INFO_LE) == 128, "BSS_INFO size must match ISC-licensed Broadcom FWIL ABI");
static_assert(FIELD_OFFSET(BRCMF_MF_PARAMS_LE, Data) == 32, "MF_PARAMS Data offset must match ISC-licensed Broadcom FWIL ABI");

#define BRCMF_CLMLOAD_FLAG_BEGIN    0x0002U
#define BRCMF_CLMLOAD_FLAG_END      0x0004U
#define BRCMF_CLMLOAD_FLAG_VER1     (1U << 12)
#define BRCMF_CLMLOAD_TYPE_CLM      2U
#define BRCMF_EXTAUTH_SUCCESS       4U
#define BRCMF_EXTAUTH_FAIL          3U

static __inline ULONG Be32ToCpu(ULONG x)
{
    return RtlUlongByteSwap(x);
}

static __inline USHORT Be16ToCpu(USHORT x)
{
    return RtlUshortByteSwap(x);
}

#define BRCM_BSS_FRAME_CAP          1536U

typedef struct _BRCM_BSS_CACHE_ENTRY {
    BOOLEAN   Valid;
    UCHAR     Bssid[6];
    USHORT    BeaconPeriod;
    USHORT    Capability;
    USHORT    Chanspec;
    UCHAR     Channel;
    WDI_BAND_ID BandId;
    SHORT     Rssi;
    CHAR      PhyNoise;
    UCHAR     ChanUtil;
    ULONGLONG LastSeenTickMs;
    ULONG     BeaconFrameLen;
    UCHAR     BeaconFrame[BRCM_BSS_FRAME_CAP];
    ULONG     ProbeFrameLen;
    UCHAR     ProbeFrame[BRCM_BSS_FRAME_CAP];
} BRCM_BSS_CACHE_ENTRY, *PBRCM_BSS_CACHE_ENTRY;

typedef struct _BRCM_RX_FRAME {
    ULONG Length;
    UCHAR Data[BRCM_MAX_SDIO_FRAME];
} BRCM_RX_FRAME, *PBRCM_RX_FRAME;

typedef struct _BRCM_FAILED_BSSID_ENTRY {
    UCHAR     Bssid[6];
    ULONGLONG FailTickMs;
    ULONG     FailCount;
} BRCM_FAILED_BSSID_ENTRY, *PBRCM_FAILED_BSSID_ENTRY;

typedef struct _BRCM_ASYNC_EVENT_ITEM {
    ULONG  EventType;
    ULONG  Status;
    ULONG  Reason;
    USHORT EventFlags;
    UCHAR  Addr[6];
    ULONG  DataLen;
    UCHAR* Data;
} BRCM_ASYNC_EVENT_ITEM, *PBRCM_ASYNC_EVENT_ITEM;

typedef struct _BRCM_WIFI_DEVICE_CONTEXT {
    WDFDEVICE       Device;
    NETADAPTER      NetAdapter;
    PDEVICE_OBJECT  Pdo;

    // FN_1 / SDBUS plumbing
    WDFIOTARGET                Fn1Target;
    BRCMFMAC_FN1_BUS_INTERFACE Fn1Bus;
    BOOLEAN                    Fn1Connected;
    KEVENT                     Fn1ReadyEvent;
    PVOID                      Fn1NotifyEntry;
    WCHAR                      Fn1SymLinkBuf[260];
    SDBUS_INTERFACE_STANDARD   SdBusIf;
    BOOLEAN                    SdBusOpened;

    // Synchronization
    WDFWAITLOCK     SdioLock;
    WDFWAITLOCK     CmdLock;
    WDFWAITLOCK     BssCacheLock;
    WDFSPINLOCK     RxRingLock;
    WDFSPINLOCK     TxRingLock;
    WDFSPINLOCK     EventQueueLock;
    WDFSPINLOCK     CdcRespLock;

    // Worker thread
    PKTHREAD        SdioThreadObj;
    KEVENT          SdioWakeEvent;
    volatile LONG   StopThread;
    WDFWORKITEM     WdiEventWorkItem;
    WDFTIMER        ConnectWatchdogTimer;
    WDFTIMER        ScanWatchdogTimer;

    // Control I/O
    WDFDEVICE       ControlDevice;
    WDFQUEUE        ControlQueue;

    // SDPCM state
    UCHAR           TxSeq;
    UCHAR           MaxSeq;
    UCHAR           RxSeq;
    USHORT          BcdcReqId;
    KEVENT          CdcCompleteEvent;
    BOOLEAN         CdcPending;
    USHORT          CdcPendingId;
    UCHAR           CdcRespBuf[2048];
    ULONG           CdcRespLen;
    ULONG           CdcRespStatus;

    // Identity & Diagnostics
    UCHAR           MacAddress[6];
    UCHAR           ConnectedBssid[6];
    UCHAR           SaePeerMac[6];
    BOOLEAN         HardwareReady;
    BOOLEAN         ClmLoaded;
    BOOLEAN         FirmwareReady;
    BOOLEAN         RadioUp;
    BOOLEAN         Associated;
    BOOLEAN         PortCreated;
    BOOLEAN         WifiCapsRegistered;
    UINT16          PortId;
    CHAR            FwVersion[128];

    // Scan / Connect async task tracking
    volatile LONG   ScanInProgress;
    ULONG           ScanPortId;
    ULONG           ScanTransactionId;
    USHORT          ScanSyncId;

    volatile LONG   ConnectInProgress;
    BOOLEAN         ConnectIsRoam;
    ULONG           ConnectPortId;
    ULONG           ConnectTransactionId;
    ULONG           ConnectChannel;
    ULONG           ConnectedChannel;
    USHORT          ConnectChanspec;
    ULONG           MgmtTxId;
    WDI_AUTH_ALGORITHM   ConnectAuthAlgo;
    WDI_CIPHER_ALGORITHM ConnectUnicastCipher;
    WDI_CIPHER_ALGORITHM ConnectMulticastCipher;
    BOOLEAN              ConnectMfp;
    UCHAR                ConnectTargetBssid[6];
    UCHAR                ConnectSsid[32];
    ULONG                ConnectSsidLen;
    UCHAR                LastRsnIe[64];
    ULONG                LastRsnIeLen;
    UCHAR                OweDhIe[256];
    ULONG                OweDhIeLen;
    UCHAR                NormOweDhIe[256];
    ULONG                NormOweDhIeLen;
    UCHAR                ActiveAssocVndrIe[2][256];
    ULONG                ActiveAssocVndrIeLen[2];
    UCHAR                LastAssocRespBuf[1024];
    ULONG                LastAssocRespLen;
    UCHAR                LastSaeTxBody[600];
    ULONG                LastSaeTxBodyLen;
    ULONG                LastSaeTxChannel;
    UCHAR                LastSaeTxPeer[6];
    ULONG                SaeTxRetries;
    volatile LONGLONG    SaeDwellEndTickMs;
    ULONGLONG            LastSaeAbortTickMs;
    UCHAR                LastSaeAbortBssid[6];
    BOOLEAN              PskSameBssidRetried;
    BOOLEAN              SaeExtAuthStarted;
    BOOLEAN              SaeReceivedCommit;
    UCHAR                LastSaeAbortSsid[32];
    ULONG                LastSaeAbortSsidLen;
    BOOLEAN              AuthSucceededOnTarget;
    BOOLEAN              WeakAssocSameBssidRetried;
    ULONG                OweJoinStage;
    BOOLEAN              ScanDidOweFollowup;
    WDI_AUTH_ALGORITHM   LastFailedAuthAlgo;
    UCHAR                ConnectPreferredBssids[8][6];
    ULONG                ConnectPreferredCount;
    UCHAR                ConnectTriedBssids[4][6];
    ULONG                ConnectTriedCount;

    // BSS cache (allocated from NonPagedPoolNx so KMDF context stays compact)
    PBRCM_BSS_CACHE_ENTRY BssCache;
    BRCM_FAILED_BSSID_ENTRY FailedBssids[BRCM_MAX_FAILED_BSSIDS];

    // Datapath queues & RX ring
    NETPACKETQUEUE  TxQueue;
    NETPACKETQUEUE  RxQueue;
    NET_EXTENSION   TxVaExt;
    NET_EXTENSION   RxVaExt;
    volatile LONG   RxNotifyEnabled;
    volatile LONG   RxQueueActive;
    volatile LONG   OsAssocIndicated;
    BRCM_RX_FRAME*  RxRing;
    ULONG           RxHead;
    ULONG           RxTail;
    ULONG           RxCount;
    BRCM_RX_FRAME*  TxRing;
    ULONG           TxHead;
    ULONG           TxTail;
    ULONG           TxCount;

    // Async event dispatch queue (handled at PASSIVE_LEVEL by WdiEventWorkItem)
    BRCM_ASYNC_EVENT_ITEM EventQueue[BRCM_EVENT_QUEUE_CAPACITY];
    ULONG                 EventHead;
    ULONG                 EventTail;
    ULONG                 EventCount;

    // Pre-allocated I/O & datapath buffers (allocated in DeviceAdd, freed in Cleanup)
    _Field_size_bytes_(BRCM_MAX_RX_BUF) PUCHAR SdioBounceBuf;
    PUCHAR          SdioTxFrameBuf;
    _Field_size_bytes_(BCDC_HEADER_LEN + BRCM_MAX_SDIO_FRAME) PUCHAR TxAdvanceLinear;
    _Field_size_bytes_(BRCM_MAX_SDIO_FRAME) PUCHAR TxAdvanceRaw;
    _Field_size_bytes_(BRCM_MAX_RX_BUF) PUCHAR WorkerRxBuf;
    _Field_size_bytes_(BRCM_MAX_RX_BUF) PUCHAR WorkerSuperBuf;
    PUCHAR          WorkerTxBuf;
    volatile LONG   HwInD0;
    volatile LONG   PendingDisableRxGlom;
    ULONG           TxRingDrops;
    ULONG           ConsecutiveBcdcTimeouts;

    // Lightweight diagnostic trace ring (readable via IOCTL_BRCMFMAC_WIFI_GET_TRACE)
    BRCM_TRACE_REC  TraceRecs[BRCM_TRACE_REC_CAP];
    ULONG           TraceWriteIdx;
    ULONG           TraceTotalWritten;

    // Advanced adapter settings (read from driver registry key)
    ULONG           BandPreference;     // 0=Auto, 1=Prefer 5G, 2=Prefer 2.4G, 3=5G only, 4=2.4G only
    ULONG           PowerSaveMode;      // 0=Disabled (CAM), 1=Fast Power Save (PM2)
    ULONG           RoamTriggerOpt;     // 0=Disabled (OS-Managed), 1=Low (-75), 2=Med (-70), 3=High (-65 dBm)
    ULONG           RxGlomOpt;          // 0=Disabled, 1=Enabled (dongle-to-host SDPCM superframes)
    BOOLEAN         HasMacOverride;
    UCHAR           MacOverride[6];

    // Diagnostics counters
    ULONG           WdiVersion;
    ULONG           PeerWdiVersion;
    ULONG           ClmBytes;
    ULONG           BcdcCtrlSent;
    ULONG           BcdcOkCount;
    ULONG           BcdcFailCount;
    ULONG           BcdcTimeoutCount;
    ULONG           LastBcdcFailCmd;
    ULONG           LastBcdcFailStatus;
    ULONG           RxCtrlFrames;
    ULONG           RxEventFrames;
    ULONG           RxDataFrames;
    ULONG           RxGlomFrames;
    ULONG           RxGlomSubframes;
    ULONG           RxGlomErrors;
    ULONG           RxSubErrors;
    ULONG           RxRingDrops;
    ULONG           RxEvents;
    ULONG           LastWdiMessageId;
    ULONG           WdiCommandsHandled;
    ULONG           RxFrames;
    ULONG           TxFrames;
    ULONGLONG       TxDataBytes;
    ULONGLONG       RxDataBytes;
    ULONG           ScanCount;
    ULONG           LastScanBssCount;
    LONG            LastRssi;
    ULONG           LinkSpeedMbps;
    USHORT          RxDot11Seq;
    ULONGLONG       LastScanTickMs;
    ULONGLONG       LastStatsRefreshTickMs;
} BRCM_WIFI_DEVICE_CONTEXT, *PBRCM_WIFI_DEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BRCM_WIFI_DEVICE_CONTEXT, BrcmGetDeviceContext);

typedef struct _BRCM_CONTROL_CONTEXT {
    PBRCM_WIFI_DEVICE_CONTEXT WifiCtx;
} BRCM_CONTROL_CONTEXT, *PBRCM_CONTROL_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BRCM_CONTROL_CONTEXT, BrcmGetControlContext);

typedef struct _BRCM_FN1_TARGET_CONTEXT {
    PBRCM_WIFI_DEVICE_CONTEXT WifiCtx;
} BRCM_FN1_TARGET_CONTEXT, *PBRCM_FN1_TARGET_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BRCM_FN1_TARGET_CONTEXT, BrcmGetFn1TargetContext);

typedef struct _BRCM_ADAPTER_CONTEXT {
    PBRCM_WIFI_DEVICE_CONTEXT WifiCtx;
} BRCM_ADAPTER_CONTEXT, *PBRCM_ADAPTER_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BRCM_ADAPTER_CONTEXT, BrcmGetAdapterContext);

typedef struct _BRCM_QUEUE_CONTEXT {
    PBRCM_WIFI_DEVICE_CONTEXT WifiCtx;
    NET_RING_COLLECTION const* Rings;
} BRCM_QUEUE_CONTEXT, *PBRCM_QUEUE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(BRCM_QUEUE_CONTEXT, BrcmGetQueueContext);

//
// Forward Declarations
//
extern "C" {
DRIVER_INITIALIZE DriverEntry;
EVT_WDF_DRIVER_DEVICE_ADD BrcmEvtDriverDeviceAdd;
EVT_WDF_DEVICE_PREPARE_HARDWARE BrcmEvtDevicePrepareHardware;
EVT_WDF_DEVICE_RELEASE_HARDWARE BrcmEvtDeviceReleaseHardware;
EVT_WDF_DEVICE_D0_ENTRY BrcmEvtDeviceD0Entry;
EVT_WDF_DEVICE_D0_EXIT BrcmEvtDeviceD0Exit;
EVT_WDF_OBJECT_CONTEXT_CLEANUP BrcmEvtDeviceCleanup;
EVT_WDF_IO_QUEUE_IO_DEVICE_CONTROL BrcmEvtControlIoDeviceControl;
EVT_WDF_TIMER BrcmEvtConnectWatchdogTimer;
EVT_WDF_TIMER BrcmEvtScanWatchdogTimer;
DRIVER_NOTIFICATION_CALLBACK_ROUTINE BrcmFn1InterfaceNotification;
KSTART_ROUTINE BrcmSdioWorkerThread;
EVT_WIFI_DEVICE_SEND_COMMAND BrcmEvtSendCommand;
EVT_WIFI_DEVICE_CREATE_ADAPTER BrcmEvtCreateAdapter;
EVT_WIFI_DEVICE_CREATE_WIFIDIRECTDEVICE BrcmEvtCreateWifiDirectDevice;
EVT_NET_ADAPTER_SET_RECEIVE_FILTER BrcmEvtSetReceiveFilter;
EVT_NET_ADAPTER_CREATE_TXQUEUE BrcmEvtCreateTxQueue;
EVT_NET_ADAPTER_CREATE_RXQUEUE BrcmEvtCreateRxQueue;
EVT_PACKET_QUEUE_ADVANCE BrcmEvtTxAdvance;
EVT_PACKET_QUEUE_ADVANCE BrcmEvtRxAdvance;
EVT_PACKET_QUEUE_SET_NOTIFICATION_ENABLED BrcmEvtTxSetNotificationEnabled;
EVT_PACKET_QUEUE_SET_NOTIFICATION_ENABLED BrcmEvtRxSetNotificationEnabled;
EVT_PACKET_QUEUE_START BrcmEvtQueueStart;
EVT_PACKET_QUEUE_STOP BrcmEvtQueueStop;
EVT_PACKET_QUEUE_START BrcmEvtRxQueueStart;
EVT_PACKET_QUEUE_STOP BrcmEvtRxQueueStop;
EVT_PACKET_QUEUE_CANCEL BrcmEvtTxQueueCancel;
EVT_PACKET_QUEUE_CANCEL BrcmEvtRxQueueCancel;
EVT_WDF_WORKITEM BrcmEvtWdiEventWorkItem;
}

//
// SDIO / SDBUS Helpers for FN_2
//
static NTSTATUS BrcmSdBusSetProperty(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ SDBUS_PROPERTY Property,
    _In_reads_bytes_(Length) PVOID Buffer,
    _In_ ULONG Length
    )
{
    SDBUS_REQUEST_PACKET sdrp;
    RtlZeroMemory(&sdrp, sizeof(sdrp));
    sdrp.RequestFunction = SDRF_SET_PROPERTY;
    sdrp.Parameters.GetSetProperty.Property = Property;
    sdrp.Parameters.GetSetProperty.Buffer = Buffer;
    sdrp.Parameters.GetSetProperty.Length = Length;
    return SdBusSubmitRequest(Ctx->SdBusIf.Context, &sdrp);
}

static NTSTATUS BrcmFn2Cmd52(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ UCHAR FunctionNum,
    _In_ BOOLEAN Write,
    _In_ ULONG Address,
    _Inout_ PUCHAR Data
    )
{
    SDBUS_REQUEST_PACKET sdrp;
    RtlZeroMemory(&sdrp, sizeof(sdrp));
    sdrp.RequestFunction = SDRF_DEVICE_COMMAND;
    sdrp.Parameters.DeviceCommand.CmdDesc.Cmd = SDCMD_IO_RW_DIRECT;
    sdrp.Parameters.DeviceCommand.CmdDesc.CmdClass = SDCC_STANDARD;
    sdrp.Parameters.DeviceCommand.CmdDesc.TransferDirection =
        Write ? SDTD_WRITE : SDTD_READ;
    sdrp.Parameters.DeviceCommand.CmdDesc.TransferType = SDTT_CMD_ONLY;
    sdrp.Parameters.DeviceCommand.CmdDesc.ResponseType = SDRT_5;

    SD_RW_DIRECT_ARGUMENT arg;
    arg.u.AsULONG = 0;
    arg.u.bits.Function = FunctionNum;
    arg.u.bits.Address = Address;
    arg.u.bits.WriteToDevice = Write ? 1 : 0;
    arg.u.bits.ReadAfterWrite = Write ? 1 : 0;
    arg.u.bits.Data = Write ? *Data : 0;
    sdrp.Parameters.DeviceCommand.Argument = arg.u.AsULONG;

    NTSTATUS status = SdBusSubmitRequest(Ctx->SdBusIf.Context, &sdrp);
    if (NT_SUCCESS(status) && !Write) {
        *Data = sdrp.ResponseData.AsUCHAR[0];
    }
    return status;
}

static NTSTATUS BrcmFn2Cmd53Segment(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ BOOLEAN Write,
    _In_ ULONG Address,
    _Inout_updates_bytes_(SegLen) PUCHAR Buffer,
    _In_ ULONG SegLen,
    _In_ BOOLEAN BlockMode
    )
{
    if (SegLen == 0 || SegLen > BRCM_MAX_RX_BUF || ADDRESS_AND_SIZE_TO_SPAN_PAGES(Buffer, SegLen) > 24U) {
        return STATUS_INVALID_PARAMETER;
    }

    ULONG count = BlockMode ? (SegLen / SDIO_FUNC2_BLOCK_SIZE)
                            : ((SegLen == SDIO_FUNC2_BLOCK_SIZE) ? 0U : SegLen);

    DECLSPEC_ALIGN(MEMORY_ALLOCATION_ALIGNMENT) UCHAR mdlStorage[sizeof(MDL) + (sizeof(PFN_NUMBER) * 24U)];
    RtlZeroMemory(mdlStorage, sizeof(mdlStorage));
    PMDL mdl = (PMDL)mdlStorage;
    MmInitializeMdl(mdl, Buffer, SegLen);
    MmBuildMdlForNonPagedPool(mdl);

    SDBUS_REQUEST_PACKET sdrp;
    RtlZeroMemory(&sdrp, sizeof(sdrp));
    sdrp.RequestFunction = SDRF_DEVICE_COMMAND;
    sdrp.Parameters.DeviceCommand.CmdDesc.Cmd = SDCMD_IO_RW_EXTENDED;
    sdrp.Parameters.DeviceCommand.CmdDesc.CmdClass = SDCC_STANDARD;
    sdrp.Parameters.DeviceCommand.CmdDesc.TransferDirection =
        Write ? SDTD_WRITE : SDTD_READ;
    sdrp.Parameters.DeviceCommand.CmdDesc.TransferType =
        (BlockMode && count > 1U) ? SDTT_MULTI_BLOCK_NO_CMD12 : SDTT_SINGLE_BLOCK;
    sdrp.Parameters.DeviceCommand.CmdDesc.ResponseType = SDRT_5;
    sdrp.Parameters.DeviceCommand.Mdl = mdl;
    sdrp.Parameters.DeviceCommand.Length = SegLen;

    SD_RW_EXTENDED_ARGUMENT arg;
    arg.u.AsULONG = 0;
    arg.u.bits.Function = 2;
    arg.u.bits.Address = (Address & 0x07FFFUL) | SBSDIO_SB_ACCESS_2_4B_FLAG;
    arg.u.bits.OpCode = Write ? 1U : 0U;
    arg.u.bits.BlockMode = BlockMode ? 1U : 0U;
    arg.u.bits.Count = count & 0x1FFU;
    arg.u.bits.WriteToDevice = Write ? 1U : 0U;
    sdrp.Parameters.DeviceCommand.Argument = arg.u.AsULONG;

    return SdBusSubmitRequest(Ctx->SdBusIf.Context, &sdrp);
}

static NTSTATUS BrcmFn2Cmd53(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ BOOLEAN Write,
    _In_ ULONG Address,
    _Inout_updates_bytes_(Length) PUCHAR Buffer,
    _In_ ULONG Length
    )
{
    if (Length == 0 || Length > BRCM_MAX_RX_BUF) {
        return STATUS_INVALID_PARAMETER;
    }

    ULONG alignedLen = (Length + 3U) & ~3U;
    ULONG blkBytes = alignedLen & ~(SDIO_FUNC2_BLOCK_SIZE - 1U);
    ULONG tailBytes = alignedLen - blkBytes;

    // Zero-bounce RX fast path when reading a 4-byte-aligned length directly into
    // pre-allocated non-paged WorkerRxBuf or WorkerSuperBuf under SdioLock.
    PUCHAR xferBuf = Ctx->SdioBounceBuf;
    BOOLEAN directRx = FALSE;
    if (!Write &&
        Buffer != NULL &&
        (((ULONG_PTR)Buffer & 3U) == 0U) &&
        alignedLen == Length) {
        if (Ctx->WorkerRxBuf != NULL &&
            Buffer >= Ctx->WorkerRxBuf &&
            (SIZE_T)(Buffer - Ctx->WorkerRxBuf) <= (BRCM_MAX_RX_BUF - alignedLen)) {
            SIZE_T off = (SIZE_T)(Buffer - Ctx->WorkerRxBuf);
            xferBuf = Ctx->WorkerRxBuf + off;
            directRx = TRUE;
        } else if (Ctx->WorkerSuperBuf != NULL &&
                   Buffer >= Ctx->WorkerSuperBuf &&
                   (SIZE_T)(Buffer - Ctx->WorkerSuperBuf) <= (BRCM_MAX_RX_BUF - alignedLen)) {
            SIZE_T off = (SIZE_T)(Buffer - Ctx->WorkerSuperBuf);
            xferBuf = Ctx->WorkerSuperBuf + off;
            directRx = TRUE;
        }
    }

    // Caller must hold SdioLock; reuse pre-allocated non-paged bounce buffer when needed.
    if (xferBuf == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    if (Write) {
        if (alignedLen > Length) {
            RtlZeroMemory(xferBuf + Length, alignedLen - Length);
        }
        RtlCopyMemory(xferBuf, Buffer, Length);
    }

    if (Address != 0U && Ctx->Fn1Connected && Ctx->Fn1Bus.SetBackplaneWindow != NULL) {
        (VOID)Ctx->Fn1Bus.SetBackplaneWindow(Ctx->Fn1Bus.Context, Ctx->Fn1Bus.ChipCommonBase);
    }

    NTSTATUS status = STATUS_SUCCESS;
    if (blkBytes >= SDIO_FUNC2_BLOCK_SIZE) {
        status = BrcmFn2Cmd53Segment(Ctx, Write, Address, xferBuf, blkBytes, TRUE);
    }
    if (NT_SUCCESS(status) && tailBytes > 0) {
        status = BrcmFn2Cmd53Segment(Ctx, Write, Address, xferBuf + blkBytes, tailBytes, FALSE);
    }
    if (NT_SUCCESS(status) && !Write && !directRx) {
        RtlCopyMemory(Buffer, xferBuf, Length);
    }

    return status;
}

//
// FN_1 Backplane Helpers
//
static NTSTATUS BrcmReadReg32(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ ULONG Addr,
    _Out_ PULONG Value
    )
{
    *Value = 0;
    if (!Ctx->Fn1Connected || !Ctx->Fn1Bus.RwBackplane32) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    return Ctx->Fn1Bus.RwBackplane32(Ctx->Fn1Bus.Context, Addr, FALSE, Value);
}

static NTSTATUS BrcmWriteReg32(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ ULONG Addr,
    _In_ ULONG Value
    )
{
    if (!Ctx->Fn1Connected || !Ctx->Fn1Bus.RwBackplane32) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    return Ctx->Fn1Bus.RwBackplane32(Ctx->Fn1Bus.Context, Addr, TRUE, &Value);
}

//
// FN_2 IRQ callback from FN_1 (can run at DISPATCH_LEVEL!)
//
static VOID BrcmFn2IrqCallback(_In_ PVOID Context)
{
    PBRCM_WIFI_DEVICE_CONTEXT ctx = (PBRCM_WIFI_DEVICE_CONTEXT)Context;
    if (ctx != nullptr) {
        KeSetEvent(&ctx->SdioWakeEvent, IO_NO_INCREMENT, FALSE);
    }
}

//
// SDPCM TX & BCDC Control Commands
//
static NTSTATUS BrcmSendSdpcmFrame(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ UCHAR Channel,
    _In_reads_bytes_(PayloadLen) const VOID* Payload,
    _In_ ULONG PayloadLen
    )
{
    WdfWaitLockAcquire(Ctx->SdioLock, NULL);

    if (PayloadLen + SDPCM_HEADER_LEN + 4U > BRCM_MAX_SDIO_FRAME) {
        WdfWaitLockRelease(Ctx->SdioLock);
        return STATUS_BUFFER_OVERFLOW;
    }

    PUCHAR pkt = Ctx->SdioTxFrameBuf;
    if (pkt == NULL) {
        WdfWaitLockRelease(Ctx->SdioLock);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    USHORT totalLen = (USHORT)(SDPCM_HEADER_LEN + PayloadLen);
    USHORT totalLenInv = (USHORT)(~totalLen);
    RtlZeroMemory(pkt, SDPCM_HEADER_LEN);
    pkt[0] = (UCHAR)(totalLen & 0xFFU);
    pkt[1] = (UCHAR)((totalLen >> 8) & 0xFFU);
    pkt[2] = (UCHAR)(totalLenInv & 0xFFU);
    pkt[3] = (UCHAR)((totalLenInv >> 8) & 0xFFU);
    pkt[4] = Ctx->TxSeq++;
    pkt[5] = (UCHAR)(Channel & 0x0FU);
    pkt[7] = SDPCM_HEADER_LEN;
    RtlCopyMemory(pkt + SDPCM_HEADER_LEN, Payload, PayloadLen);

    ULONG paddedLen = (totalLen > SDIO_FUNC2_BLOCK_SIZE)
                          ? ((totalLen + SDIO_FUNC2_BLOCK_SIZE - 1U) & ~(SDIO_FUNC2_BLOCK_SIZE - 1U))
                          : ((totalLen + 3U) & ~3U);
    if (paddedLen > totalLen && paddedLen <= BRCM_TX_FRAME_BUF_SIZE) {
        RtlZeroMemory(pkt + totalLen, paddedLen - totalLen);
    }
    NTSTATUS status = BrcmFn2Cmd53(Ctx, TRUE, 0, pkt, paddedLen);

    WdfWaitLockRelease(Ctx->SdioLock);
    return status;
}

static VOID BrcmTraceRec(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ ULONG Tag,
    _In_ ULONG A,
    _In_ ULONG B,
    _In_ ULONG C,
    _In_ ULONG D,
    _In_reads_bytes_opt_(6) const UCHAR* Mac,
    _In_ USHORT E
    )
{
    WdfSpinLockAcquire(Ctx->EventQueueLock);
    PBRCM_TRACE_REC r = &Ctx->TraceRecs[Ctx->TraceWriteIdx];
    r->TimeMs = (ULONG)((KeQueryInterruptTime() / 10000ULL) & 0xFFFFFFFFULL);
    r->Tag = Tag;
    r->A = A;
    r->B = B;
    r->C = C;
    r->D = D;
    r->E = E;
    if (Mac != NULL) {
        RtlCopyMemory(r->Mac, Mac, 6);
    } else {
        RtlZeroMemory(r->Mac, 6);
    }
    Ctx->TraceWriteIdx = (Ctx->TraceWriteIdx + 1U) % BRCM_TRACE_REC_CAP;
    Ctx->TraceTotalWritten++;
    WdfSpinLockRelease(Ctx->EventQueueLock);
}

static NTSTATUS BrcmBcdcCmd(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ ULONG Cmd,
    _In_ BOOLEAN Set,
    _Inout_updates_bytes_opt_(BufLen) PVOID Buf,
    _In_ ULONG BufLen,
    _Out_opt_ PULONG OutStatus
    )
{
    if (BufLen + BCDC_DCMD_LEN > 1800U) {
        return STATUS_BUFFER_OVERFLOW;
    }
    if (!Ctx->Fn1Connected || InterlockedCompareExchange(&Ctx->StopThread, 0, 0) != 0) {
        return STATUS_DEVICE_NOT_READY;
    }

    PUCHAR frame = (PUCHAR)ExAllocatePool2(
        POOL_FLAG_NON_PAGED,
        BCDC_DCMD_LEN + BufLen,
        BRCM_WIFI_TAG
        );
    if (!frame) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    WdfWaitLockAcquire(Ctx->CmdLock, NULL);

    USHORT reqId = ++Ctx->BcdcReqId;
    if (reqId == 0) {
        reqId = ++Ctx->BcdcReqId;
    }

    ULONG flags = ((ULONG)reqId << BCDC_DCMD_ID_SHIFT) | (Set ? BCDC_DCMD_SET : 0UL);

    PBCDC_DCMD dcmd = (PBCDC_DCMD)frame;
    dcmd->Cmd = Cmd;
    dcmd->Len = BufLen;
    dcmd->Flags = flags;
    dcmd->Status = 0;
    if (Buf != nullptr && BufLen > 0) {
        RtlCopyMemory(frame + BCDC_DCMD_LEN, Buf, BufLen);
    }

    WdfSpinLockAcquire(Ctx->CdcRespLock);
    Ctx->CdcPendingId = reqId;
    Ctx->CdcRespLen = 0;
    Ctx->CdcRespStatus = 0;
    Ctx->CdcPending = TRUE;
    KeClearEvent(&Ctx->CdcCompleteEvent);
    WdfSpinLockRelease(Ctx->CdcRespLock);

    NTSTATUS status = BrcmSendSdpcmFrame(Ctx, SDPCM_CHANNEL_CONTROL, frame, BCDC_DCMD_LEN + BufLen);
    Ctx->BcdcCtrlSent++;
    ExFreePoolWithTag(frame, BRCM_WIFI_TAG);

    if (!NT_SUCCESS(status)) {
        WdfSpinLockAcquire(Ctx->CdcRespLock);
        Ctx->CdcPending = FALSE;
        Ctx->CdcPendingId = 0;
        WdfSpinLockRelease(Ctx->CdcRespLock);
        Ctx->BcdcFailCount++;
        Ctx->LastBcdcFailCmd = Cmd;
        Ctx->LastBcdcFailStatus = (ULONG)status;
        WdfWaitLockRelease(Ctx->CmdLock);
        return status;
    }

    // Wake worker thread just in case, then wait up to 2500ms BCDC firmware command timeout
    KeSetEvent(&Ctx->SdioWakeEvent, IO_NO_INCREMENT, FALSE);
    LARGE_INTEGER timeout;
    timeout.QuadPart = -2500LL * 10000LL;
    NTSTATUS waitSt = KeWaitForSingleObject(&Ctx->CdcCompleteEvent, Executive, KernelMode, FALSE, &timeout);

    ULONG respStatus = 0;
    ULONG respLen = 0;
    WdfSpinLockAcquire(Ctx->CdcRespLock);
    BOOLEAN respCompleted = !Ctx->CdcPending;
    Ctx->CdcPending = FALSE;
    Ctx->CdcPendingId = 0;
    if (respCompleted) {
        respStatus = Ctx->CdcRespStatus;
        respLen = Ctx->CdcRespLen;
        if (!Set && Buf != nullptr && BufLen > 0 && respLen > 0) {
            ULONG copyLen = (respLen < BufLen) ? respLen : BufLen;
            RtlCopyMemory(Buf, Ctx->CdcRespBuf, copyLen);
        }
    }
    WdfSpinLockRelease(Ctx->CdcRespLock);

    if (!respCompleted) {
        BOOLEAN stopping = (InterlockedCompareExchange(&Ctx->StopThread, 0, 0) != 0);
        UNREFERENCED_PARAMETER(waitSt);
        if (!stopping) {
            Ctx->BcdcTimeoutCount++;
            Ctx->ConsecutiveBcdcTimeouts++;
        }
        Ctx->LastBcdcFailCmd = Cmd;
        Ctx->LastBcdcFailStatus = (ULONG)(stopping ? STATUS_DEVICE_NOT_READY : STATUS_IO_TIMEOUT);
        WdfWaitLockRelease(Ctx->CmdLock);
        return stopping ? STATUS_DEVICE_NOT_READY : STATUS_IO_TIMEOUT;
    }

    Ctx->ConsecutiveBcdcTimeouts = 0;

    if (OutStatus != nullptr) {
        *OutStatus = respStatus;
    }

    if (respStatus == 0) {
        Ctx->BcdcOkCount++;
        status = STATUS_SUCCESS;
    } else {
        Ctx->BcdcFailCount++;
        Ctx->LastBcdcFailCmd = Cmd;
        Ctx->LastBcdcFailStatus = respStatus;
        BrcmTraceRec(Ctx, 'CDCB', Cmd, respStatus, BufLen, Set ? 1UL : 0UL, NULL, 0);
        status = STATUS_UNSUCCESSFUL;
    }
    WdfWaitLockRelease(Ctx->CmdLock);
    return status;
}

static NTSTATUS BrcmSetIovarData(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_z_ const CHAR* Name,
    _In_reads_bytes_opt_(DataLen) const VOID* Data,
    _In_ ULONG DataLen
    )
{
    SIZE_T nameLen = strlen(Name) + 1;
    ULONG totalLen = (ULONG)nameLen + DataLen;
    PUCHAR buf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, totalLen, BRCM_WIFI_TAG);
    if (!buf) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlCopyMemory(buf, Name, nameLen);
    if (Data != nullptr && DataLen > 0) {
        RtlCopyMemory(buf + nameLen, Data, DataLen);
    }
    NTSTATUS status = BrcmBcdcCmd(Ctx, BRCMF_C_SET_VAR, TRUE, buf, totalLen, NULL);
    ExFreePoolWithTag(buf, BRCM_WIFI_TAG);
    return status;
}

static NTSTATUS BrcmSetIovarInt(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_z_ const CHAR* Name,
    _In_ ULONG Value
    )
{
    return BrcmSetIovarData(Ctx, Name, &Value, sizeof(Value));
}

static NTSTATUS BrcmSetBsscfgInt(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_z_ const CHAR* Name,
    _In_ ULONG Value
    )
{
    CHAR fullName[64];
    SIZE_T nameLen = strlen(Name);
    if (7U + nameLen + 1U <= sizeof(fullName)) {
        RtlCopyMemory(fullName, "bsscfg:", 7);
        RtlCopyMemory(fullName + 7, Name, nameLen);
        fullName[7U + nameLen] = '\0';
        struct {
            ULONG BssCfgIdx;
            ULONG Val;
        } payload = { 0UL, Value };
        NTSTATUS st = BrcmSetIovarData(Ctx, fullName, &payload, sizeof(payload));
        if (NT_SUCCESS(st)) {
            return st;
        }
    }
    return BrcmSetIovarInt(Ctx, Name, Value);
}

static NTSTATUS BrcmSetBsscfgData(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_z_ const CHAR* Name,
    _In_reads_bytes_(DataLen) const VOID* Data,
    _In_ ULONG DataLen
    )
{
    CHAR fullName[64];
    SIZE_T nameLen = strlen(Name);
    if (Data != NULL && DataLen > 0 && DataLen <= 1024U && (7U + nameLen + 1U) <= sizeof(fullName)) {
        RtlCopyMemory(fullName, "bsscfg:", 7);
        RtlCopyMemory(fullName + 7, Name, nameLen);
        fullName[7U + nameLen] = '\0';
        PUCHAR payload = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(ULONG) + DataLen, BRCM_WIFI_TAG);
        if (payload != NULL) {
            *(ULONG*)payload = 0UL;
            RtlCopyMemory(payload + sizeof(ULONG), Data, DataLen);
            NTSTATUS st = BrcmSetIovarData(Ctx, fullName, payload, sizeof(ULONG) + DataLen);
            ExFreePoolWithTag(payload, BRCM_WIFI_TAG);
            if (NT_SUCCESS(st)) {
                return st;
            }
        }
    }
    return BrcmSetIovarData(Ctx, Name, Data, DataLen);
}

static NTSTATUS BrcmSendSaeMgmtFrame(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_reads_bytes_(6) const UCHAR* PeerMac,
    _In_ ULONG Channel,
    _In_reads_bytes_(BodyLen) const UCHAR* Body,
    _In_ ULONG BodyLen,
    _In_ ULONG DwellMs
    )
{
    if (Body == NULL || BodyLen == 0 || BodyLen > 600U) {
        return STATUS_INVALID_PARAMETER;
    }
    ULONG mfLen = FIELD_OFFSET(BRCMF_MF_PARAMS_LE, Data) + BodyLen;
    ULONG allocSz = sizeof(ULONG) + mfLen;
    PUCHAR mfBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, allocSz, BRCM_WIFI_TAG);
    if (mfBuf == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlZeroMemory(mfBuf, allocSz);
    *(ULONG*)mfBuf = 0U; // bsscfg_idx = 0
    PBRCMF_MF_PARAMS_LE mf = (PBRCMF_MF_PARAMS_LE)(mfBuf + sizeof(ULONG));
    mf->Version = 0;
    mf->DwellTime = DwellMs;
    mf->Len = (USHORT)BodyLen;
    mf->FrameControl = 0x00B0U;
    mf->Channel = (USHORT)Channel;
    RtlCopyMemory(mf->Da, PeerMac, 6);
    RtlCopyMemory(mf->Bssid, PeerMac, 6);
    mf->PacketId = ++Ctx->MgmtTxId;
    RtlCopyMemory(mf->Data, Body, BodyLen);

    NTSTATUS mfSt = BrcmSetIovarData(Ctx, "bsscfg:mgmt_frame", mfBuf, allocSz);
    if (!NT_SUCCESS(mfSt)) {
        mfSt = BrcmSetIovarData(Ctx, "mgmt_frame", mf, mfLen);
    }
    if (!NT_SUCCESS(mfSt) && DwellMs == 0U) {
        mf->DwellTime = 200U;
        mf->PacketId = ++Ctx->MgmtTxId;
        mfSt = BrcmSetIovarData(Ctx, "bsscfg:mgmt_frame", mfBuf, allocSz);
        if (!NT_SUCCESS(mfSt)) {
            mfSt = BrcmSetIovarData(Ctx, "mgmt_frame", mf, mfLen);
        }
    }
    ExFreePoolWithTag(mfBuf, BRCM_WIFI_TAG);
    return mfSt;
}

#define BRCMF_VNDR_IE_ASSOCREQ_FLAG 0x00000020UL
#define BRCMF_VNDR_IE_CUSTOM_FLAG   0x00000100UL

static BOOLEAN BrcmNormalizeOweDhIe(
    _In_reads_bytes_(SrcLen) const UCHAR* Src,
    _In_ ULONG SrcLen,
    _Out_writes_bytes_(DstCap) UCHAR* Dst,
    _In_ ULONG DstCap,
    _Out_ PULONG OutLen
    )
{
    *OutLen = 0;
    if (Src == NULL || SrcLen < 2U || Dst == NULL) {
        return FALSE;
    }
    if (SrcLen >= 5U && Src[0] == 0xFFU && ((ULONG)Src[1] + 2U) == SrcLen) {
        if (SrcLen > DstCap) {
            return FALSE;
        }
        RtlCopyMemory(Dst, Src, SrcLen);
        *OutLen = SrcLen;
        return TRUE;
    }
    if (SrcLen >= 3U && Src[0] == 0x20U && SrcLen <= 253U && (SrcLen + 2U) <= DstCap) {
        Dst[0] = 0xFFU;
        Dst[1] = (UCHAR)SrcLen;
        RtlCopyMemory(Dst + 2U, Src, SrcLen);
        *OutLen = SrcLen + 2U;
        return TRUE;
    }
    if (SrcLen <= 252U && (SrcLen + 3U) <= DstCap) {
        Dst[0] = 0xFFU;
        Dst[1] = (UCHAR)(SrcLen + 1U);
        Dst[2] = 0x20U; // Extension ID 32: OWE Diffie-Hellman Parameter Element
        RtlCopyMemory(Dst + 3U, Src, SrcLen);
        *OutLen = SrcLen + 3U;
        return TRUE;
    }
    return FALSE;
}

static NTSTATUS BrcmSetAssocReqVndrIeSlot(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ ULONG Slot,
    _In_reads_bytes_opt_(IeLen) const UCHAR* Ie,
    _In_ ULONG IeLen
    )
{
    if (Slot >= 2U) {
        return STATUS_INVALID_PARAMETER;
    }
    if (Ctx->ActiveAssocVndrIeLen[Slot] >= 5U &&
        Ctx->ActiveAssocVndrIeLen[Slot] <= sizeof(Ctx->ActiveAssocVndrIe[Slot])) {
        ULONG delLen = 16U + Ctx->ActiveAssocVndrIeLen[Slot];
        PUCHAR delBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, delLen, BRCM_WIFI_TAG);
        if (delBuf != NULL) {
            RtlZeroMemory(delBuf, delLen);
            *(ULONG*)(delBuf + 0U) = 0UL; // bsscfg_idx = 0
            delBuf[4] = 'd'; delBuf[5] = 'e'; delBuf[6] = 'l'; delBuf[7] = '\0';
            *(ULONG*)(delBuf + 8U) = 1UL; // iecount = 1
            *(ULONG*)(delBuf + 12U) = BRCMF_VNDR_IE_ASSOCREQ_FLAG | BRCMF_VNDR_IE_CUSTOM_FLAG;
            RtlCopyMemory(delBuf + 16U, Ctx->ActiveAssocVndrIe[Slot], Ctx->ActiveAssocVndrIeLen[Slot]);
            (VOID)BrcmSetIovarData(Ctx, "bsscfg:vndr_ie", delBuf, delLen);
            ExFreePoolWithTag(delBuf, BRCM_WIFI_TAG);
        }
        Ctx->ActiveAssocVndrIeLen[Slot] = 0;
    }

    if (Ie == NULL || IeLen < 5U || IeLen > sizeof(Ctx->ActiveAssocVndrIe[Slot])) {
        return STATUS_SUCCESS;
    }

    ULONG addLen = 16U + IeLen;
    PUCHAR addBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, addLen, BRCM_WIFI_TAG);
    if (addBuf == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlZeroMemory(addBuf, addLen);
    *(ULONG*)(addBuf + 0U) = 0UL; // bsscfg_idx = 0
    addBuf[4] = 'a'; addBuf[5] = 'd'; addBuf[6] = 'd'; addBuf[7] = '\0';
    *(ULONG*)(addBuf + 8U) = 1UL; // iecount = 1
    *(ULONG*)(addBuf + 12U) = BRCMF_VNDR_IE_ASSOCREQ_FLAG | BRCMF_VNDR_IE_CUSTOM_FLAG;
    RtlCopyMemory(addBuf + 16U, Ie, IeLen);

    NTSTATUS st = BrcmSetIovarData(Ctx, "bsscfg:vndr_ie", addBuf, addLen);
    ULONG hdr = (ULONG)Ie[0] | ((ULONG)Ie[1] << 8) | ((ULONG)Ie[2] << 16) | ((ULONG)Ie[3] << 24);
    BrcmTraceRec(Ctx, 'EWOV', IeLen, hdr, (ULONG)st, Slot, NULL, 0);
    ExFreePoolWithTag(addBuf, BRCM_WIFI_TAG);
    if (NT_SUCCESS(st)) {
        RtlCopyMemory(Ctx->ActiveAssocVndrIe[Slot], Ie, IeLen);
        Ctx->ActiveAssocVndrIeLen[Slot] = IeLen;
    }
    return st;
}

static VOID BrcmClearAssocReqVndrIes(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    (VOID)BrcmSetAssocReqVndrIeSlot(Ctx, 0, NULL, 0);
    (VOID)BrcmSetAssocReqVndrIeSlot(Ctx, 1, NULL, 0);
}

static NTSTATUS BrcmGetIovarData(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_z_ const CHAR* Name,
    _Out_writes_bytes_(OutLen) PVOID OutBuf,
    _In_ ULONG OutLen
    )
{
    SIZE_T nameLen = strlen(Name) + 1;
    ULONG minLen = (ULONG)nameLen + OutLen;
    ULONG reqLen = (minLen < 1024U) ? 1024U : minLen;
    if (reqLen > 1784U) {
        reqLen = 1784U;
    }
    PUCHAR buf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, reqLen, BRCM_WIFI_TAG);
    if (!buf) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    RtlZeroMemory(buf, reqLen);
    RtlCopyMemory(buf, Name, nameLen);
    NTSTATUS status = BrcmBcdcCmd(Ctx, BRCMF_C_GET_VAR, FALSE, buf, reqLen, NULL);
    if (NT_SUCCESS(status)) {
        ULONG copyLen = (OutLen <= reqLen) ? OutLen : reqLen;
        RtlCopyMemory(OutBuf, buf, copyLen);
    }
    ExFreePoolWithTag(buf, BRCM_WIFI_TAG);
    return status;
}

static WCHAR g_WifiDriverPkgDir[260] = { 0 };

static VOID BrcmWifiInitDriverPackageDir(_In_ PUNICODE_STRING RegistryPath)
{
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    UNICODE_STRING valName;
    UCHAR infoBuf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + 520];
    PKEY_VALUE_PARTIAL_INFORMATION kvpi = (PKEY_VALUE_PARTIAL_INFORMATION)infoBuf;
    ULONG resLen = 0;

    RtlZeroMemory(g_WifiDriverPkgDir, sizeof(g_WifiDriverPkgDir));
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
        const WCHAR* src = (const WCHAR*)kvpi->Data;
        ULONG chars = kvpi->DataLength / sizeof(WCHAR);
        LONG lastSlash = -1;

        while (chars > 0 && src[chars - 1] == L'\0') {
            chars--;
        }
        for (ULONG i = 0; i < chars; i++) {
            if (src[i] == L'\\') {
                lastSlash = (LONG)i;
            }
        }

        if (lastSlash >= 0) {
            ULONG dirChars = (ULONG)lastSlash + 1UL;
            ULONG outPos = 0;
            if (src[0] != L'\\') {
                static const WCHAR sysRoot[] = L"\\SystemRoot\\";
                RtlCopyMemory(g_WifiDriverPkgDir, sysRoot, 12 * sizeof(WCHAR));
                outPos = 12UL;
            }
            if (outPos + dirChars < RTL_NUMBER_OF(g_WifiDriverPkgDir)) {
                RtlCopyMemory(&g_WifiDriverPkgDir[outPos], src, dirChars * sizeof(WCHAR));
                g_WifiDriverPkgDir[outPos + dirChars] = L'\0';
            } else {
                g_WifiDriverPkgDir[0] = L'\0';
            }
        }
    }

    ZwClose(hKey);
}

//
// CLM Blob Upload (DriverStore %13% package directory with fallback to System32\drivers)
//
static NTSTATUS BrcmLoadClmBlob(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    static const WCHAR clmLeaf[] = L"cyfmac43455-sdio.clm_blob";
    WCHAR pkgClmPath[320];
    UNICODE_STRING fileName;
    OBJECT_ATTRIBUTES oa;
    HANDLE hFile = NULL;
    IO_STATUS_BLOCK iosb;
    NTSTATUS status = STATUS_OBJECT_NAME_NOT_FOUND;

    if (g_WifiDriverPkgDir[0] != L'\0') {
        SIZE_T dirLen = wcslen(g_WifiDriverPkgDir);
        SIZE_T leafLen = wcslen(clmLeaf);
        if (dirLen + leafLen < RTL_NUMBER_OF(pkgClmPath)) {
            RtlCopyMemory(pkgClmPath, g_WifiDriverPkgDir, dirLen * sizeof(WCHAR));
            RtlCopyMemory(&pkgClmPath[dirLen], clmLeaf, (leafLen + 1) * sizeof(WCHAR));
            RtlInitUnicodeString(&fileName, pkgClmPath);
            InitializeObjectAttributes(&oa, &fileName, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
            status = ZwCreateFile(
                &hFile,
                GENERIC_READ | SYNCHRONIZE,
                &oa,
                &iosb,
                NULL,
                FILE_ATTRIBUTE_NORMAL,
                FILE_SHARE_READ,
                FILE_OPEN,
                FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE,
                NULL,
                0
                );
        }
    }

    if (!NT_SUCCESS(status)) {
        RtlInitUnicodeString(&fileName, L"\\SystemRoot\\System32\\drivers\\cyfmac43455-sdio.clm_blob");
        InitializeObjectAttributes(&oa, &fileName, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
        status = ZwCreateFile(
            &hFile,
            GENERIC_READ | SYNCHRONIZE,
            &oa,
            &iosb,
            NULL,
            FILE_ATTRIBUTE_NORMAL,
            FILE_SHARE_READ,
            FILE_OPEN,
            FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE,
            NULL,
            0
            );
    }
    if (!NT_SUCCESS(status)) {
        return status;
    }

    FILE_STANDARD_INFORMATION fsi;
    RtlZeroMemory(&fsi, sizeof(fsi));
    status = ZwQueryInformationFile(hFile, &iosb, &fsi, sizeof(fsi), FileStandardInformation);
    if (!NT_SUCCESS(status) || fsi.EndOfFile.QuadPart <= 0 || fsi.EndOfFile.QuadPart > 65536) {
        ZwClose(hFile);
        return STATUS_INVALID_IMAGE_FORMAT;
    }

    ULONG fileSize = (ULONG)fsi.EndOfFile.QuadPart;
    PUCHAR fileBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, fileSize, BRCM_WIFI_TAG);
    if (!fileBuf) {
        ZwClose(hFile);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    LARGE_INTEGER offset;
    offset.QuadPart = 0;
    status = ZwReadFile(hFile, NULL, NULL, NULL, &iosb, fileBuf, fileSize, &offset, NULL);
    ZwClose(hFile);
    if (!NT_SUCCESS(status) || iosb.Information != fileSize) {
        ExFreePoolWithTag(fileBuf, BRCM_WIFI_TAG);
        return NT_SUCCESS(status) ? STATUS_END_OF_FILE : status;
    }

    const ULONG chunkMax = 1024U;
    ULONG pos = 0;
    PUCHAR chunkBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(BRCMF_CLMLOAD_HDR) + chunkMax, BRCM_WIFI_TAG);
    if (!chunkBuf) {
        ExFreePoolWithTag(fileBuf, BRCM_WIFI_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    while (pos < fileSize) {
        ULONG remain = fileSize - pos;
        ULONG chunkLen = (remain > chunkMax) ? chunkMax : remain;
        if (chunkLen == 0 || chunkLen > chunkMax || pos > fileSize - chunkLen) {
            status = STATUS_INVALID_IMAGE_FORMAT;
            break;
        }
        USHORT flag = (USHORT)BRCMF_CLMLOAD_FLAG_VER1;
        if (pos == 0) {
            flag |= BRCMF_CLMLOAD_FLAG_BEGIN;
        }
        if (pos + chunkLen >= fileSize) {
            flag |= BRCMF_CLMLOAD_FLAG_END;
        }

        PBRCMF_CLMLOAD_HDR hdr = (PBRCMF_CLMLOAD_HDR)chunkBuf;
        hdr->Flag = flag;
        hdr->DloadType = BRCMF_CLMLOAD_TYPE_CLM;
        hdr->Len = chunkLen;
        hdr->Crc = 0;
        _Analysis_assume_(pos + chunkLen <= fileSize);
        RtlCopyMemory(chunkBuf + sizeof(BRCMF_CLMLOAD_HDR), fileBuf + pos, chunkLen);

        status = BrcmSetIovarData(Ctx, "clmload", chunkBuf, sizeof(BRCMF_CLMLOAD_HDR) + chunkLen);
        if (!NT_SUCCESS(status)) {
            break;
        }
        pos += chunkLen;
    }

    ExFreePoolWithTag(chunkBuf, BRCM_WIFI_TAG);
    ExFreePoolWithTag(fileBuf, BRCM_WIFI_TAG);
    if (NT_SUCCESS(status)) {
        Ctx->ClmBytes = fileSize;
    }
    return status;
}

static BOOLEAN BrcmExtractOweTransitionIe(
    _In_ const BRCM_BSS_CACHE_ENTRY* Entry,
    _Out_writes_bytes_(6) UCHAR* OutPartnerBssid,
    _Out_ PBRCMF_SSID_LE OutPartnerSsid,
    _Out_ PUCHAR OutPartnerChan
    )
{
    RtlZeroMemory(OutPartnerBssid, 6);
    RtlZeroMemory(OutPartnerSsid, sizeof(*OutPartnerSsid));
    *OutPartnerChan = 0U;
    if (Entry == NULL || !Entry->Valid) {
        return FALSE;
    }
    const UCHAR* frame = (Entry->ProbeFrameLen > 12U) ? Entry->ProbeFrame : Entry->BeaconFrame;
    ULONG frameLen = (Entry->ProbeFrameLen > 12U) ? Entry->ProbeFrameLen : Entry->BeaconFrameLen;
    if (frameLen > BRCM_BSS_FRAME_CAP) {
        frameLen = BRCM_BSS_FRAME_CAP;
    }
    if (frameLen <= 12U) {
        return FALSE;
    }
    ULONG pos = 12U;
    while (pos + 2U <= frameLen) {
        UCHAR ieId = frame[pos];
        ULONG ieLen = frame[pos + 1U];
        if (pos + 2U + ieLen > frameLen) {
            break;
        }
        if (ieId == 0xDDU && ieLen >= 12U) {
            const UCHAR* v = &frame[pos + 2U];
            if (v[0] == 0x50U && v[1] == 0x6FU && v[2] == 0x9AU && v[3] == 0x1CU) {
                ULONG pLen = v[10];
                if (pLen > 0U && pLen <= 32U && (11U + pLen) <= ieLen &&
                    (pos + 2U + 11U + pLen) <= BRCM_BSS_FRAME_CAP) {
                    RtlCopyMemory(OutPartnerBssid, &v[4], 6U);
                    OutPartnerSsid->SsidLen = pLen;
                    RtlCopyMemory(OutPartnerSsid->Ssid, &v[11], pLen);
                    if ((13U + pLen) <= ieLen && (pos + 2U + 13U + pLen) <= BRCM_BSS_FRAME_CAP) {
                        *OutPartnerChan = v[12U + pLen];
                    }
                    return TRUE;
                }
            }
        }
        pos += 2U + ieLen;
    }
    return FALSE;
}

static VOID BrcmSynthesizeOwePartnerProbeLocked(
    _Inout_ PBRCM_BSS_CACHE_ENTRY PartnerSlot,
    _In_ const BRCMF_SSID_LE* PartnerSsid
    )
{
    if (PartnerSlot == NULL || !PartnerSlot->Valid ||
        PartnerSlot->BeaconFrameLen <= 12U ||
        PartnerSsid == NULL || PartnerSsid->SsidLen == 0U || PartnerSsid->SsidLen > 32U) {
        return;
    }
    ULONG srcOff = 12U;
    if (PartnerSlot->BeaconFrameLen >= 14U && PartnerSlot->BeaconFrame[12] == 0x00U) {
        ULONG oldSsidLen = PartnerSlot->BeaconFrame[13];
        if (14U + oldSsidLen <= PartnerSlot->BeaconFrameLen) {
            srcOff = 14U + oldSsidLen;
        }
    }
    ULONG tailLen = PartnerSlot->BeaconFrameLen - srcOff;
    ULONG synthLen = 12U + 2U + PartnerSsid->SsidLen + tailLen;
    if (synthLen > BRCM_BSS_FRAME_CAP) {
        return;
    }
    RtlCopyMemory(PartnerSlot->ProbeFrame, PartnerSlot->BeaconFrame, 12U);
    PartnerSlot->ProbeFrame[12] = 0x00U;
    PartnerSlot->ProbeFrame[13] = (UCHAR)PartnerSsid->SsidLen;
    RtlCopyMemory(&PartnerSlot->ProbeFrame[14], PartnerSsid->Ssid, PartnerSsid->SsidLen);
    if (tailLen > 0U) {
        RtlCopyMemory(&PartnerSlot->ProbeFrame[14U + PartnerSsid->SsidLen],
                      &PartnerSlot->BeaconFrame[srcOff],
                      tailLen);
    }
    PartnerSlot->ProbeFrameLen = synthLen;
}

//
// 802.11 Beacon Construction & BSS Cache Helpers
//
static VOID BrcmCacheBssInfo(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ const BRCMF_BSS_INFO_LE* Bss,
    _In_ ULONG TotalAvailLen
    )
{
    if (TotalAvailLen < FIELD_OFFSET(BRCMF_BSS_INFO_LE, Snr) || Ctx->BssCache == NULL) {
        return;
    }
    if (Bss->IeOffset > TotalAvailLen || Bss->IeLength > TotalAvailLen - Bss->IeOffset) {
        return;
    }

    UCHAR chan = Bss->CtlCh;
    if (chan == 0) {
        chan = (UCHAR)(Bss->Chanspec & 0xFFU);
    }
    if (chan == 0) {
        chan = 1;
    }
    WDI_BAND_ID bandId = (chan <= 14) ? WDI_BAND_ID_2400 : WDI_BAND_ID_5000;

    // Construct WDI Beacon / ProbeResponse frame body (NO 24-byte 802.11 MAC header):
    // 12-byte fixed fields (Timestamp 8 + BeaconInterval 2 + Capability 2) + whole-TLV IEs
    const ULONG fixedLen = 12U;
    const UCHAR* rawIes = ((const UCHAR*)Bss) + Bss->IeOffset;
    ULONG maxIeCap = BRCM_BSS_FRAME_CAP - fixedLen;
    ULONG ieLen = 0;
    BOOLEAN hasRealSsid = FALSE;
    UCHAR chanUtil = 0U;
    BOOLEAN hasChanUtil = FALSE;
    if (Bss->IeLength > 0) {
        ULONG scanPos = 0;
        while (scanPos + 2U <= Bss->IeLength) {
            UCHAR tid = rawIes[scanPos];
            ULONG tlen = rawIes[scanPos + 1U];
            if (scanPos + 2U + tlen > Bss->IeLength) {
                break;
            }
            if (scanPos + 2U + tlen <= maxIeCap) {
                ieLen = scanPos + 2U + tlen;
                if (tid == 0x00U && tlen > 0U && tlen <= 32U) {
                    for (ULONG si = 0; si < tlen; si++) {
                        if (rawIes[scanPos + 2U + si] != 0U) {
                            hasRealSsid = TRUE;
                            break;
                        }
                    }
                } else if (tid == 11U && tlen >= 3U) {
                    // IEEE 802.11 BSS Load Element (11): byte 2 = Channel Utilization (0..255)
                    chanUtil = rawIes[scanPos + 4U];
                    hasChanUtil = TRUE;
                }
            } else {
                break;
            }
            scanPos += 2U + tlen;
        }
    }

    UCHAR built[BRCM_BSS_FRAME_CAP];
    RtlZeroMemory(built, sizeof(built));
    USHORT bi = (Bss->BeaconPeriod != 0) ? Bss->BeaconPeriod : 100;
    built[8] = (UCHAR)(bi & 0xFFU);
    built[9] = (UCHAR)((bi >> 8) & 0xFFU);
    built[10] = (UCHAR)(Bss->Capability & 0xFFU);
    built[11] = (UCHAR)((Bss->Capability >> 8) & 0xFFU);

    if (ieLen > 0) {
        RtlCopyMemory(built + fixedLen, rawIes, ieLen);
    } else if (Bss->SsidLen > 0 && Bss->SsidLen <= 32) {
        built[fixedLen] = 0x00;
        built[fixedLen + 1] = Bss->SsidLen;
        RtlCopyMemory(built + fixedLen + 2, Bss->Ssid, Bss->SsidLen);
        ieLen = 2U + Bss->SsidLen;
        hasRealSsid = TRUE;
    }

    ULONG builtLen = fixedLen + ieLen;

    ULONGLONG nowMs = (ULONGLONG)(KeQueryInterruptTime() / 10000ULL);
    WdfWaitLockAcquire(Ctx->BssCacheLock, NULL);

    PBRCM_BSS_CACHE_ENTRY slot = NULL;
    for (ULONG i = 0; i < BRCMF_MAX_BSS_CACHE; i++) {
        if (Ctx->BssCache[i].Valid &&
            RtlCompareMemory(Ctx->BssCache[i].Bssid, Bss->Bssid, 6) == 6) {
            slot = &Ctx->BssCache[i];
            break;
        }
        if (!Ctx->BssCache[i].Valid && slot == NULL) {
            slot = &Ctx->BssCache[i];
        }
    }
    if (slot == NULL) {
        ULONG lruIdx = 0;
        ULONGLONG oldestTick = 0xFFFFFFFFFFFFFFFFULL;
        for (ULONG i = 0; i < BRCMF_MAX_BSS_CACHE; i++) {
            if (RtlCompareMemory(Ctx->BssCache[i].Bssid, Ctx->ConnectedBssid, 6) == 6 ||
                RtlCompareMemory(Ctx->BssCache[i].Bssid, Ctx->ConnectTargetBssid, 6) == 6) {
                continue;
            }
            if (Ctx->BssCache[i].LastSeenTickMs < oldestTick) {
                oldestTick = Ctx->BssCache[i].LastSeenTickMs;
                lruIdx = i;
            }
        }
        slot = &Ctx->BssCache[lruIdx];
        RtlZeroMemory(slot, sizeof(*slot));
    }

    slot->Valid = TRUE;
    slot->LastSeenTickMs = nowMs;
    RtlCopyMemory(slot->Bssid, Bss->Bssid, 6);
    slot->BeaconPeriod = Bss->BeaconPeriod;
    slot->Capability = Bss->Capability;
    slot->Chanspec = Bss->Chanspec;
    slot->Channel = chan;
    slot->BandId = bandId;
    slot->Rssi = Bss->Rssi;
    if (Bss->PhyNoise != 0) {
        slot->PhyNoise = Bss->PhyNoise;
    }
    if (hasChanUtil) {
        slot->ChanUtil = chanUtil;
    }
    if (slot->Rssi > -10) slot->Rssi = -10;
    if (slot->Rssi < -100) slot->Rssi = -100;

    if (hasRealSsid) {
        RtlCopyMemory(slot->ProbeFrame, built, builtLen);
        slot->ProbeFrameLen = builtLen;
        RtlCopyMemory(slot->BeaconFrame, built, builtLen);
        slot->BeaconFrameLen = builtLen;

        UCHAR oweBssid[6];
        BRCMF_SSID_LE oweSsid;
        UCHAR oweChan = 0U;
        if (BrcmExtractOweTransitionIe(slot, oweBssid, &oweSsid, &oweChan)) {
            for (ULONG pi = 0; pi < BRCMF_MAX_BSS_CACHE; pi++) {
                if (Ctx->BssCache[pi].Valid &&
                    Ctx->BssCache[pi].ProbeFrameLen <= 12U &&
                    RtlCompareMemory(Ctx->BssCache[pi].Bssid, oweBssid, 6) == 6) {
                    BrcmSynthesizeOwePartnerProbeLocked(&Ctx->BssCache[pi], &oweSsid);
                    break;
                }
            }
        }
    } else {
        // Hidden-SSID beacon: always refresh BeaconFrame, and preserve or synthesize ProbeFrame SSID
        RtlCopyMemory(slot->BeaconFrame, built, builtLen);
        slot->BeaconFrameLen = builtLen;
        if (slot->ProbeFrameLen <= 12U) {
            for (ULONG oi = 0; oi < BRCMF_MAX_BSS_CACHE; oi++) {
                if (!Ctx->BssCache[oi].Valid || Ctx->BssCache[oi].BeaconFrameLen <= 12U) {
                    continue;
                }
                UCHAR oweBssid[6];
                BRCMF_SSID_LE oweSsid;
                UCHAR oweChan = 0U;
                if (BrcmExtractOweTransitionIe(&Ctx->BssCache[oi], oweBssid, &oweSsid, &oweChan) &&
                    RtlCompareMemory(oweBssid, slot->Bssid, 6) == 6) {
                    BrcmSynthesizeOwePartnerProbeLocked(slot, &oweSsid);
                    break;
                }
            }
        }
    }
    WdfWaitLockRelease(Ctx->BssCacheLock);
}

//
// WDI Indication Helpers
//
static VOID BrcmIndicateEmptyTaskComplete(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ UINT16 IndicationId,
    _In_ WDI_PORT_ID PortId,
    _In_ UINT32 TransactionId,
    _In_ NDIS_STATUS WdiStatus
    )
{
    WDFMEMORY mem = NULL;
    PWDI_MESSAGE_HEADER hdr = NULL;
    NTSTATUS status = WdfMemoryCreate(
        WDF_NO_OBJECT_ATTRIBUTES,
        NonPagedPoolNx,
        BRCM_WIFI_TAG,
        sizeof(WDI_MESSAGE_HEADER),
        &mem,
        (PVOID*)&hdr
        );
    if (!NT_SUCCESS(status) || hdr == NULL) {
        return;
    }
    RtlZeroMemory(hdr, sizeof(WDI_MESSAGE_HEADER));
    hdr->PortId = PortId;
    hdr->Status = WdiStatus;
    hdr->TransactionId = TransactionId;
    WifiDeviceReceiveIndication(Ctx->Device, IndicationId, mem);
    WdfObjectDelete(mem);
}

static VOID BrcmIndicateTlvMessage(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ UINT16 IndicationId,
    _In_ WDI_PORT_ID PortId,
    _In_ UINT32 TransactionId,
    _In_ NDIS_STATUS WdiStatus,
    _In_reads_bytes_(BufferLength) PUCHAR Buffer,
    _In_ ULONG BufferLength
    )
{
    if (Buffer == NULL || BufferLength < sizeof(WDI_MESSAGE_HEADER)) {
        return;
    }
    PWDI_MESSAGE_HEADER hdr = (PWDI_MESSAGE_HEADER)Buffer;
    RtlZeroMemory(hdr, sizeof(WDI_MESSAGE_HEADER));
    hdr->PortId = PortId;
    hdr->Status = WdiStatus;
    hdr->TransactionId = TransactionId;

    WDFMEMORY mem = NULL;
    NTSTATUS status = WdfMemoryCreatePreallocated(
        WDF_NO_OBJECT_ATTRIBUTES,
        Buffer,
        BufferLength,
        &mem
        );
    if (NT_SUCCESS(status)) {
        WifiDeviceReceiveIndication(Ctx->Device, IndicationId, mem);
        WdfObjectDelete(mem);
    }
}

static VOID BrcmFlushScanResultsToOs(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    if (Ctx->BssCache == NULL) {
        return;
    }
    WdfWaitLockAcquire(Ctx->BssCacheLock, NULL);

    ULONG count = 0;
    for (ULONG i = 0; i < BRCMF_MAX_BSS_CACHE; i++) {
        if (!Ctx->BssCache[i].Valid || Ctx->BssCache[i].BeaconFrameLen == 0) {
            continue;
        }
        if ((Ctx->BandPreference == 3U && Ctx->BssCache[i].Channel <= 14U) ||
            (Ctx->BandPreference == 4U && Ctx->BssCache[i].Channel > 14U)) {
            continue;
        }
        count++;
    }
    Ctx->LastScanBssCount = count;
    if (count > 0) {
        Ctx->LastScanTickMs = (ULONGLONG)(KeQueryInterruptTime() / 10000ULL);
    }

    if (count > 0) {
        WDI_INDICATION_BSS_ENTRY_LIST_PARAMETERS params;
        params.Optional.DeviceDescriptor_IsPresent = TRUE;
        NTSTATUS allocSt = params.DeviceDescriptor.AllocateElements(count, (ULONG_PTR)BRCM_TLV_TAG);
        if (NT_SUCCESS(allocSt)) {
            ULONG idx = 0;
            for (ULONG i = 0; i < BRCMF_MAX_BSS_CACHE && idx < count; i++) {
                if (!Ctx->BssCache[i].Valid || Ctx->BssCache[i].BeaconFrameLen == 0) {
                    continue;
                }
                if ((Ctx->BandPreference == 3U && Ctx->BssCache[i].Channel <= 14U) ||
                    (Ctx->BandPreference == 4U && Ctx->BssCache[i].Channel > 14U)) {
                    continue;
                }
                WDI_BSS_ENTRY_CONTAINER& e = params.DeviceDescriptor.pElements[idx++];
                RtlCopyMemory(e.BSSID.Address, Ctx->BssCache[i].Bssid, 6);
                e.Optional.BeaconFrame_IsPresent = TRUE;
                e.BeaconFrame.ElementCount = Ctx->BssCache[i].BeaconFrameLen;
                e.BeaconFrame.pElements = Ctx->BssCache[i].BeaconFrame;
                e.BeaconFrame.MemoryInternallyAllocated = FALSE;
                if (Ctx->BssCache[i].ProbeFrameLen > 12U) {
                    e.Optional.ProbeResponseFrame_IsPresent = TRUE;
                    e.ProbeResponseFrame.ElementCount = Ctx->BssCache[i].ProbeFrameLen;
                    e.ProbeResponseFrame.pElements = Ctx->BssCache[i].ProbeFrame;
                    e.ProbeResponseFrame.MemoryInternallyAllocated = FALSE;
                } else {
                    e.Optional.ProbeResponseFrame_IsPresent = FALSE;
                }
                e.SignalInfo.RSSI = Ctx->BssCache[i].Rssi;
                LONG airPen = 0;
                if (Ctx->BssCache[i].PhyNoise < -20 && Ctx->BssCache[i].PhyNoise > -90) {
                    airPen += (LONG)(Ctx->BssCache[i].PhyNoise + 90);
                }
                if (Ctx->BssCache[i].ChanUtil > 38U) {
                    airPen += (LONG)(Ctx->BssCache[i].ChanUtil - 38U) / 5L;
                }
                ULONGLONG qNowMs = (ULONGLONG)(KeQueryInterruptTime() / 10000ULL);
                for (ULONG fi = 0; fi < BRCM_MAX_FAILED_BSSIDS; fi++) {
                    if (Ctx->FailedBssids[fi].FailCount > 0 &&
                        RtlCompareMemory(Ctx->FailedBssids[fi].Bssid, Ctx->BssCache[i].Bssid, 6) == 6) {
                        if (qNowMs >= Ctx->FailedBssids[fi].FailTickMs &&
                            (qNowMs - Ctx->FailedBssids[fi].FailTickMs) <= BRCM_FAILED_BSSID_COOLDOWN_MS) {
                            airPen += 20L * (LONG)Ctx->FailedBssids[fi].FailCount;
                        }
                        break;
                    }
                }
                LONG q = (Ctx->BssCache[i].Rssi + 100 - airPen) * 2;
                if (Ctx->BandPreference == 0U && Ctx->BssCache[i].Channel > 14U && Ctx->BssCache[i].Rssi < -54) {
                    // Conservatively weight marginal 5 GHz links (< -54 dBm) in Dual-Band Auto mode so
                    // Windows wlansvc prefers strong 2.4 GHz APs over M.2-HAT-attenuated 5 GHz uplinks.
                    q = (Ctx->BssCache[i].Rssi + 100) / 3;
                }
                if (q < 1) q = 1;
                if (q > 100) q = 100;
                e.SignalInfo.LinkQuality = (UINT32)q;
                e.ChannelInfo.ChannelNumber = Ctx->BssCache[i].Channel;
                e.ChannelInfo.BandId = Ctx->BssCache[i].BandId;
                e.Optional.EntryAgeInfo_IsPresent = FALSE;
            }
            params.DeviceDescriptor.ElementCount = idx;

            TLV_CONTEXT tlvCtx;
            tlvCtx.AllocationContext = (ULONG_PTR)BRCM_TLV_TAG;
            tlvCtx.PeerVersion = Ctx->PeerWdiVersion;
            ULONG outLen = 0;
            UINT8* outBuf = NULL;
            if (GenerateWdiIndicationBssEntryListFromIhv(&params, sizeof(WDI_MESSAGE_HEADER), &tlvCtx, &outLen, &outBuf) == NDIS_STATUS_SUCCESS) {
                BrcmIndicateTlvMessage(
                    Ctx,
                    WDI_INDICATION_BSS_ENTRY_LIST,
                    (WDI_PORT_ID)Ctx->ScanPortId,
                    0,
                    NDIS_STATUS_SUCCESS,
                    outBuf,
                    outLen
                    );
                FreeGenerated(outBuf);
            }
        }
    }

    WdfWaitLockRelease(Ctx->BssCacheLock);
}

static BOOLEAN BrcmBssMatchesSsid(
    _In_ const BRCM_BSS_CACHE_ENTRY* Entry,
    _In_reads_bytes_(SsidLen) const UCHAR* Ssid,
    _In_ ULONG SsidLen
    )
{
    if (!Entry->Valid) {
        return FALSE;
    }
    const UCHAR* frame = (Entry->ProbeFrameLen > 12U) ? Entry->ProbeFrame : Entry->BeaconFrame;
    ULONG frameLen = (Entry->ProbeFrameLen > 12U) ? Entry->ProbeFrameLen : Entry->BeaconFrameLen;
    if (frameLen <= 12U) {
        return FALSE;
    }
    ULONG pos = 12U;
    while (pos + 2U <= frameLen) {
        UCHAR ieId = frame[pos];
        UCHAR ieLen = frame[pos + 1U];
        if (pos + 2U + ieLen > frameLen) {
            break;
        }
        if (ieId == 0x00U) {
            return (ieLen == SsidLen) &&
                   (SsidLen == 0 || RtlCompareMemory(&frame[pos + 2U], Ssid, SsidLen) == SsidLen);
        }
        pos += 2U + ieLen;
    }
    return FALSE;
}

// Caller must hold Ctx->BssCacheLock.
static BOOLEAN BrcmHasProbeForSsidLocked(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_reads_bytes_(SsidLen) const UCHAR* Ssid,
    _In_ ULONG SsidLen
    )
{
    if (Ctx->BssCache == NULL || SsidLen == 0 || SsidLen > 32U) {
        return FALSE;
    }
    for (ULONG i = 0; i < BRCMF_MAX_BSS_CACHE; i++) {
        if (Ctx->BssCache[i].Valid &&
            Ctx->BssCache[i].ProbeFrameLen > 12U &&
            BrcmBssMatchesSsid(&Ctx->BssCache[i], Ssid, SsidLen)) {
            return TRUE;
        }
    }
    return FALSE;
}

// Caller must hold Ctx->BssCacheLock.
static BOOLEAN BrcmHasBssidLocked(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_reads_bytes_(6) const UCHAR* Bssid
    )
{
    if (Ctx->BssCache == NULL) {
        return FALSE;
    }
    for (ULONG i = 0; i < BRCMF_MAX_BSS_CACHE; i++) {
        if (Ctx->BssCache[i].Valid &&
            Ctx->BssCache[i].BeaconFrameLen > 12U &&
            RtlCompareMemory(Ctx->BssCache[i].Bssid, Bssid, 6) == 6) {
            return TRUE;
        }
    }
    return FALSE;
}

static VOID BrcmAppendUniqueChanspec(
    _Inout_updates_(MaxChans) USHORT* OutChanspecs,
    _In_ ULONG MaxChans,
    _Inout_ PULONG InOutCount,
    _In_ USHORT Spec
    )
{
    if (Spec == 0U || *InOutCount >= MaxChans) {
        return;
    }
    for (ULONG ci = 0; ci < *InOutCount; ci++) {
        if (OutChanspecs[ci] == Spec) {
            return;
        }
    }
    OutChanspecs[*InOutCount] = Spec;
    (*InOutCount)++;
}

// Caller must hold Ctx->BssCacheLock.
// Finds Wi-Fi Alliance OWE Transition Mode (50:6F:9A:1C) partner SSID + partner channels so
// WDI_TASK_SCAN can dwell >= 350 ms on 2.4 GHz channels where 300-TU hidden OWE VAPs suppress ProbeResp.
static BOOLEAN BrcmFindOweTransitionTargetsLocked(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_reads_bytes_(QuerySsidLen) const UCHAR* QuerySsid,
    _In_ ULONG QuerySsidLen,
    _In_ BOOLEAN MatchPartnerSsid,
    _In_ BOOLEAN IncludeCachedPartners,
    _Out_ PBRCMF_SSID_LE OutPartner,
    _Out_writes_(MaxChans) USHORT* OutChanspecs,
    _In_ ULONG MaxChans,
    _Out_ PULONG OutChanCount
    )
{
    RtlZeroMemory(OutPartner, sizeof(*OutPartner));
    if (MaxChans > 0U) {
        RtlZeroMemory(OutChanspecs, MaxChans * sizeof(USHORT));
    }
    *OutChanCount = 0U;
    if (Ctx->BssCache == NULL || QuerySsidLen == 0 || QuerySsidLen > 32U) {
        return FALSE;
    }
    for (ULONG i = 0; i < BRCMF_MAX_BSS_CACHE; i++) {
        if (!Ctx->BssCache[i].Valid || Ctx->BssCache[i].BeaconFrameLen <= 12U) {
            continue;
        }
        UCHAR pBssid[6];
        BRCMF_SSID_LE pSsid;
        UCHAR pChan = 0U;
        if (!BrcmExtractOweTransitionIe(&Ctx->BssCache[i], pBssid, &pSsid, &pChan)) {
            continue;
        }
        if (MatchPartnerSsid) {
            if (pSsid.SsidLen != QuerySsidLen ||
                RtlCompareMemory(pSsid.Ssid, QuerySsid, QuerySsidLen) != QuerySsidLen) {
                continue;
            }
        } else {
            if (!BrcmBssMatchesSsid(&Ctx->BssCache[i], QuerySsid, QuerySsidLen)) {
                continue;
            }
        }
        if (!IncludeCachedPartners && BrcmHasBssidLocked(Ctx, pBssid)) {
            continue;
        }
        if (OutPartner->SsidLen == 0U) {
            *OutPartner = pSsid;
        }
        USHORT hostSpec = (Ctx->BssCache[i].Chanspec != 0U)
                              ? Ctx->BssCache[i].Chanspec
                              : ((Ctx->BssCache[i].Channel <= 14U)
                                     ? (USHORT)(0x1000U | (Ctx->BssCache[i].Channel & 0xFFU))
                                     : (USHORT)(0xD000U | (Ctx->BssCache[i].Channel & 0xFFU)));
        BrcmAppendUniqueChanspec(OutChanspecs, MaxChans, OutChanCount, hostSpec);
        if (pChan != 0U) {
            USHORT optSpec = (pChan <= 14U)
                                 ? (USHORT)(0x1000U | pChan)
                                 : (USHORT)(0xD000U | pChan);
            BrcmAppendUniqueChanspec(OutChanspecs, MaxChans, OutChanCount, optSpec);
        }
    }
    return (*OutChanCount > 0U);
}

static VOID BrcmWaitSaeDwellIdle(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    LONGLONG initialEnd = InterlockedCompareExchange64(&Ctx->SaeDwellEndTickMs, 0LL, 0LL);
    if (initialEnd == 0LL) {
        return;
    }
    for (ULONG w = 0; w < 200U; w++) {
        LONGLONG endMs = InterlockedCompareExchange64(&Ctx->SaeDwellEndTickMs, 0LL, 0LL);
        LONGLONG nowMs = (LONGLONG)(KeQueryInterruptTime() / 10000ULL);
        if (endMs == 0LL || nowMs >= endMs) {
            break;
        }
        LARGE_INTEGER d;
        d.QuadPart = -5LL * 10000LL;
        KeDelayExecutionThread(KernelMode, FALSE, &d);
    }
    InterlockedExchange64(&Ctx->SaeDwellEndTickMs, 0LL);
    LARGE_INTEGER settle;
    settle.QuadPart = -12LL * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &settle);
}

static VOID BrcmDisassocAndSettle(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    BrcmWaitSaeDwellIdle(Ctx);
    (VOID)BrcmBcdcCmd(Ctx, BRCMF_C_DISASSOC, TRUE, NULL, 0, NULL);
    LARGE_INTEGER settle;
    settle.QuadPart = -35LL * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &settle);
}

static BOOLEAN BrcmValidateTlvs(
    _In_reads_bytes_(Len) const UCHAR* Buf,
    _In_ ULONG Len,
    _In_ BOOLEAN RequireSsidFirst,
    _In_ BOOLEAN RequireRsn
    )
{
    if (Buf == NULL || Len < 2U) {
        return FALSE;
    }
    if (RequireSsidFirst && Buf[0] != 0x00U) {
        return FALSE;
    }
    ULONG pos = 0;
    BOOLEAN seenRsn = FALSE;
    while (pos < Len) {
        if (pos + 2U > Len) {
            return FALSE;
        }
        ULONG ieLen = Buf[pos + 1U];
        if (pos + 2U + ieLen > Len) {
            return FALSE;
        }
        if (Buf[pos] == 0x30U) {
            seenRsn = TRUE;
        }
        pos += 2U + ieLen;
    }
    return (!RequireRsn || seenRsn);
}

static VOID BrcmParseBeaconRsn(
    _In_ const BRCM_BSS_CACHE_ENTRY* Entry,
    _Out_ PBOOLEAN ApHasMfpc,
    _Out_ PBOOLEAN ApHasMfpr,
    _Out_ PBOOLEAN ApHasSaeH2e,
    _Out_ PUCHAR ApGroupSuite
    )
{
    *ApHasMfpc = FALSE;
    *ApHasMfpr = FALSE;
    *ApHasSaeH2e = FALSE;
    *ApGroupSuite = 0U;
    if (Entry == NULL || !Entry->Valid) {
        return;
    }
    const UCHAR* frame = (Entry->ProbeFrameLen > 12U) ? Entry->ProbeFrame : Entry->BeaconFrame;
    ULONG frameLen = (Entry->ProbeFrameLen > 12U) ? Entry->ProbeFrameLen : Entry->BeaconFrameLen;
    if (frameLen > BRCM_BSS_FRAME_CAP) {
        frameLen = BRCM_BSS_FRAME_CAP;
    }
    if (frameLen <= 12U) {
        return;
    }
    ULONG pos = 12U;
    while (pos + 2U <= frameLen) {
        UCHAR ieId = frame[pos];
        UCHAR ieLen = frame[pos + 1U];
        if (pos + 2U + ieLen > frameLen) {
            break;
        }
        if (ieId == 0x30U && ieLen >= 8U) {
            const UCHAR* b = &frame[pos + 2U];
            *ApGroupSuite = b[5];
            USHORT pwCount = (USHORT)b[6] | ((USHORT)b[7] << 8);
            ULONG off = 8U + 4U * (ULONG)pwCount;
            if (pwCount <= 16U && off + 2U <= ieLen) {
                USHORT akmCount = (USHORT)b[off] | ((USHORT)b[off + 1U] << 8);
                off += 2U + 4U * (ULONG)akmCount;
                if (akmCount <= 16U && off + 2U <= ieLen) {
                    UCHAR rsnCap0 = b[off];
                    *ApHasMfpc = (rsnCap0 & 0x80U) != 0U;
                    *ApHasMfpr = (rsnCap0 & 0x40U) != 0U;
                }
            }
        } else if (ieId == 0xF4U && ieLen >= 1U) {
            // IEEE 802.11 RSNXE Element (244): bit 5 (0x20) = SAE Hash-to-Element (H2E)
            *ApHasSaeH2e = (frame[pos + 2U] & 0x20U) != 0U;
        }
        pos += 2U + ieLen;
    }
}

static VOID BrcmClearFailedBssids(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    WdfWaitLockAcquire(Ctx->BssCacheLock, NULL);
    RtlZeroMemory(Ctx->FailedBssids, sizeof(Ctx->FailedBssids));
    WdfWaitLockRelease(Ctx->BssCacheLock);
}

static VOID BrcmRecordFailedBssid(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_reads_bytes_(6) const UCHAR* Bssid
    )
{
    if ((Bssid[0] | Bssid[1] | Bssid[2] | Bssid[3] | Bssid[4] | Bssid[5]) == 0) {
        return;
    }
    ULONGLONG nowMs = (ULONGLONG)(KeQueryInterruptTime() / 10000ULL);
    WdfWaitLockAcquire(Ctx->BssCacheLock, NULL);
    ULONG slotIdx = 0;
    ULONGLONG oldestTick = 0xFFFFFFFFFFFFFFFFULL;
    BOOLEAN found = FALSE;
    for (ULONG i = 0; i < BRCM_MAX_FAILED_BSSIDS; i++) {
        if (Ctx->FailedBssids[i].FailCount > 0 &&
            RtlCompareMemory(Ctx->FailedBssids[i].Bssid, Bssid, 6) == 6) {
            if (nowMs >= Ctx->FailedBssids[i].FailTickMs &&
                (nowMs - Ctx->FailedBssids[i].FailTickMs) > BRCM_FAILED_BSSID_COOLDOWN_MS) {
                Ctx->FailedBssids[i].FailCount = 1U;
            } else if (Ctx->FailedBssids[i].FailCount < 3U) {
                Ctx->FailedBssids[i].FailCount++;
            }
            Ctx->FailedBssids[i].FailTickMs = nowMs;
            found = TRUE;
            break;
        }
        if (Ctx->FailedBssids[i].FailCount == 0) {
            slotIdx = i;
            oldestTick = 0;
        } else if (Ctx->FailedBssids[i].FailTickMs < oldestTick) {
            oldestTick = Ctx->FailedBssids[i].FailTickMs;
            slotIdx = i;
        }
    }
    if (!found) {
        RtlCopyMemory(Ctx->FailedBssids[slotIdx].Bssid, Bssid, 6);
        Ctx->FailedBssids[slotIdx].FailTickMs = nowMs;
        Ctx->FailedBssids[slotIdx].FailCount = 1U;
    }
    WdfWaitLockRelease(Ctx->BssCacheLock);
}

// Caller must hold Ctx->BssCacheLock.
static LONG BrcmScoreCandidateBssLocked(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_reads_bytes_(6) const UCHAR* Bssid,
    _In_ ULONG Channel,
    _In_ LONG Rssi
    )
{
    BOOLEAN nonDfs = (Channel <= 14U) || (Channel >= 36U && Channel <= 48U) || (Channel >= 149U);
    LONG bandBias = 0;
    if (Channel != 0) {
        if (Ctx->BandPreference == 1U || Ctx->BandPreference == 3U) {
            bandBias = (Channel > 14U) ? 25L : -50L;
        } else if (Ctx->BandPreference == 2U || Ctx->BandPreference == 4U) {
            bandBias = (Channel <= 14U) ? 25L : -50L;
        } else {
            // Dual-band auto: prefer 5 GHz VHT80 (+18) when 5 GHz RSSI is genuinely strong (>= -53 dBm,
            // i.e. close/mid range to AP), and demote attenuated long-range 5 GHz (< -53 dBm) so 2.4 GHz wins.
            if (Channel > 14U && nonDfs) {
                bandBias = (Rssi >= -53L) ? 18L : ((Rssi >= -61L) ? -30L : -85L);
            }
        }
    }

    LONG failPenalty = 0;
    ULONGLONG nowMs = (ULONGLONG)(KeQueryInterruptTime() / 10000ULL);
    for (ULONG i = 0; i < BRCM_MAX_FAILED_BSSIDS; i++) {
        if (Ctx->FailedBssids[i].FailCount > 0 &&
            RtlCompareMemory(Ctx->FailedBssids[i].Bssid, Bssid, 6) == 6) {
            if (nowMs >= Ctx->FailedBssids[i].FailTickMs &&
                (nowMs - Ctx->FailedBssids[i].FailTickMs) <= BRCM_FAILED_BSSID_COOLDOWN_MS) {
                failPenalty = -35L * (LONG)Ctx->FailedBssids[i].FailCount;
            }
            break;
        }
    }

    LONG airPenalty = 0;
    if (Ctx->BssCache != NULL) {
        for (ULONG ci = 0; ci < BRCMF_MAX_BSS_CACHE; ci++) {
            if (Ctx->BssCache[ci].Valid &&
                RtlCompareMemory(Ctx->BssCache[ci].Bssid, Bssid, 6) == 6) {
                if (Ctx->BssCache[ci].PhyNoise < -20 && Ctx->BssCache[ci].PhyNoise > -90) {
                    airPenalty += (LONG)(Ctx->BssCache[ci].PhyNoise + 90);
                }
                if (Ctx->BssCache[ci].ChanUtil > 38U) {
                    airPenalty += (LONG)(Ctx->BssCache[ci].ChanUtil - 38U) / 5L;
                }
                break;
            }
        }
    }

    LONG weakPenalty = (Rssi < -74L) ? -45L : 0L;
    return Rssi - airPenalty + (nonDfs ? 20L : 0L) + bandBias + weakPenalty + failPenalty;
}

static VOID BrcmSendAssocAndConnectIndications(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ BOOLEAN Success
    )
{
    PUCHAR reqFrame = NULL;
    ULONG reqFrameLen = 0;
    PUCHAR respFrame = NULL;
    ULONG respFrameLen = 0;
    PUCHAR bcnFrame = NULL;
    ULONG bcnFrameLen = 0;

    if (Success) {
        BrcmClearFailedBssids(Ctx);
        UCHAR bssid[6] = {0};
        if (NT_SUCCESS(BrcmBcdcCmd(Ctx, BRCMF_C_GET_BSSID, FALSE, bssid, sizeof(bssid), NULL))) {
            RtlCopyMemory(Ctx->ConnectTargetBssid, bssid, 6);
            RtlCopyMemory(Ctx->ConnectedBssid, bssid, 6);
        }

        ULONG chVal = 0;
        if (NT_SUCCESS(BrcmBcdcCmd(Ctx, BRCMF_C_GET_CHANNEL, FALSE, &chVal, sizeof(chVal), NULL)) && chVal != 0) {
            Ctx->ConnectedChannel = chVal & 0xFFU;
        } else {
            Ctx->ConnectedChannel = (Ctx->ConnectChannel != 0) ? Ctx->ConnectChannel : 1U;
        }

        BRCMF_ASSOC_INFO_LEN_LE aInfo;
        RtlZeroMemory(&aInfo, sizeof(aInfo));
        NTSTATUS aiSt = BrcmGetIovarData(Ctx, "assoc_info", &aInfo, sizeof(aInfo));
        ULONG reqIeLen = NT_SUCCESS(aiSt) ? aInfo.ReqLen : 0;
        ULONG respIeLen = NT_SUCCESS(aiSt) ? aInfo.RespLen : 0;
        if (reqIeLen > 1024U) reqIeLen = 1024U;
        if (respIeLen > 1024U) respIeLen = 1024U;

        // WDI_TLV_ASSOCIATION_REQUEST_FRAME: body-only (4-byte fixed fields + IEs, no 24-byte 802.11 MAC header)
        static const UCHAR defRatesIe[] = { 0x01, 0x08, 0x82, 0x84, 0x8B, 0x96, 0x24, 0x30, 0x48, 0x6C };
        UCHAR fwReqIes[1024];
        BOOLEAN useFwReqIes = FALSE;
        ULONG fwReqOff = 0;
        ULONG fwReqCleanLen = 0;
        if (reqIeLen > 0 && reqIeLen <= sizeof(fwReqIes) &&
            NT_SUCCESS(BrcmGetIovarData(Ctx, "assoc_req_ies", fwReqIes, reqIeLen))) {
            BOOLEAN needRsn = (Ctx->LastRsnIeLen > 0);
            if (BrcmValidateTlvs(fwReqIes, reqIeLen, TRUE, needRsn)) {
                useFwReqIes = TRUE;
                fwReqOff = 0;
                fwReqCleanLen = reqIeLen;
            } else if (reqIeLen > 4U && BrcmValidateTlvs(fwReqIes + 4U, reqIeLen - 4U, TRUE, needRsn)) {
                useFwReqIes = TRUE;
                fwReqOff = 4U;
                fwReqCleanLen = reqIeLen - 4U;
            } else if (reqIeLen > 10U && BrcmValidateTlvs(fwReqIes + 10U, reqIeLen - 10U, TRUE, needRsn)) {
                useFwReqIes = TRUE;
                fwReqOff = 10U;
                fwReqCleanLen = reqIeLen - 10U;
            }
            if (useFwReqIes && Ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_OWE) {
                BOOLEAN reqHasDh = FALSE;
                const UCHAR* rp = fwReqIes + fwReqOff;
                ULONG ro = 0;
                if (Ctx->ConnectSsidLen > 0 && fwReqCleanLen >= 2U && rp[0] == 0x00U && rp[1] == 0x00U) {
                    useFwReqIes = FALSE;
                }
                while (useFwReqIes && ro + 2U <= fwReqCleanLen) {
                    UCHAR rid = rp[ro];
                    UCHAR ril = rp[ro + 1U];
                    if (ro + 2U + ril > fwReqCleanLen) break;
                    if (rid == 0xFFU && ril >= 3U && rp[ro + 2U] == 0x20U) {
                        reqHasDh = TRUE;
                        break;
                    }
                    ro += 2U + ril;
                }
                if (!reqHasDh) {
                    useFwReqIes = FALSE;
                }
            }
        }
        ULONG oweReqExtra = (Ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_OWE) ? Ctx->NormOweDhIeLen : 0U;
        ULONG synthReqIeLen = 2U + Ctx->ConnectSsidLen + sizeof(defRatesIe) + Ctx->LastRsnIeLen + oweReqExtra;
        ULONG allocReqLen = 4U + (useFwReqIes ? fwReqCleanLen : synthReqIeLen);
        reqFrame = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, allocReqLen, BRCM_WIFI_TAG);
        if (reqFrame != NULL) {
            if (useFwReqIes && (fwReqOff == 4U || fwReqOff == 10U)) {
                RtlCopyMemory(reqFrame, fwReqIes, 4U);
            } else {
                reqFrame[0] = (Ctx->ConnectUnicastCipher != WDI_CIPHER_ALGO_NONE) ? 0x31U : 0x21U;
                reqFrame[1] = 0x04; // Cap: ESS | ShortPreamble | ShortSlot (+ Privacy if encrypted)
                reqFrame[2] = 0x0A; reqFrame[3] = 0x00; // ListenInterval = 10
            }
            if (useFwReqIes) {
                RtlCopyMemory(reqFrame + 4U, fwReqIes + fwReqOff, fwReqCleanLen);
                reqFrameLen = 4U + fwReqCleanLen;
            } else {
                ULONG pos = 4U;
                reqFrame[pos++] = 0x00;
                reqFrame[pos++] = (UCHAR)Ctx->ConnectSsidLen;
                if (Ctx->ConnectSsidLen > 0) {
                    RtlCopyMemory(reqFrame + pos, Ctx->ConnectSsid, Ctx->ConnectSsidLen);
                    pos += Ctx->ConnectSsidLen;
                }
                RtlCopyMemory(reqFrame + pos, defRatesIe, sizeof(defRatesIe));
                pos += sizeof(defRatesIe);
                if (Ctx->LastRsnIeLen > 0) {
                    RtlCopyMemory(reqFrame + pos, Ctx->LastRsnIe, Ctx->LastRsnIeLen);
                    pos += Ctx->LastRsnIeLen;
                }
                if (Ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_OWE && Ctx->NormOweDhIeLen > 0) {
                    RtlCopyMemory(reqFrame + pos, Ctx->NormOweDhIe, Ctx->NormOweDhIeLen);
                    pos += Ctx->NormOweDhIeLen;
                }
                reqFrameLen = pos;
            }
        }

        // WDI_TLV_ASSOCIATION_RESPONSE_FRAME: body-only (6-byte fixed fields + IEs, no 24-byte 802.11 MAC header)
        UCHAR fwRespIes[1024];
        BOOLEAN useFwRespIes = FALSE;
        ULONG fwRespOff = 0;
        ULONG fwRespCleanLen = 0;
        if (respIeLen > 0 && respIeLen <= sizeof(fwRespIes) &&
            NT_SUCCESS(BrcmGetIovarData(Ctx, "assoc_resp_ies", fwRespIes, respIeLen))) {
            if (respIeLen > 6U &&
                fwRespIes[2] == 0x00U && fwRespIes[3] == 0x00U &&
                (fwRespIes[5] & 0xC0U) == 0xC0U &&
                BrcmValidateTlvs(fwRespIes + 6U, respIeLen - 6U, FALSE, FALSE)) {
                useFwRespIes = TRUE;
                fwRespOff = 6U;
                fwRespCleanLen = respIeLen - 6U;
            } else if (fwRespIes[0] != 0x31U && fwRespIes[0] != 0x21U &&
                       BrcmValidateTlvs(fwRespIes, respIeLen, FALSE, FALSE)) {
                useFwRespIes = TRUE;
                fwRespOff = 0;
                fwRespCleanLen = respIeLen;
            } else if (fwRespIes[0] == 0x01U && BrcmValidateTlvs(fwRespIes, respIeLen, FALSE, FALSE)) {
                useFwRespIes = TRUE;
                fwRespOff = 0;
                fwRespCleanLen = respIeLen;
            }
        }
        if (!useFwRespIes && Ctx->LastAssocRespLen > 6U && Ctx->LastAssocRespLen <= sizeof(fwRespIes)) {
            RtlCopyMemory(fwRespIes, Ctx->LastAssocRespBuf, Ctx->LastAssocRespLen);
            ULONG evLen = Ctx->LastAssocRespLen;
            if (evLen > 24U + 6U && (fwRespIes[0] == 0x10U || fwRespIes[0] == 0x30U) && fwRespIes[1] == 0x00U &&
                BrcmValidateTlvs(fwRespIes + 30U, evLen - 30U, FALSE, FALSE)) {
                RtlMoveMemory(fwRespIes, fwRespIes + 24U, evLen - 24U);
                useFwRespIes = TRUE;
                fwRespOff = 6U;
                fwRespCleanLen = evLen - 30U;
            } else if (evLen > 6U && fwRespIes[2] == 0x00U && fwRespIes[3] == 0x00U &&
                       BrcmValidateTlvs(fwRespIes + 6U, evLen - 6U, FALSE, FALSE)) {
                useFwRespIes = TRUE;
                fwRespOff = 6U;
                fwRespCleanLen = evLen - 6U;
            }
        }
        ULONG allocRespLen = 6U + (useFwRespIes ? fwRespCleanLen : sizeof(defRatesIe));
        respFrame = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, allocRespLen, BRCM_WIFI_TAG);
        if (respFrame != NULL) {
            if (useFwRespIes && fwRespOff == 6U) {
                RtlCopyMemory(respFrame, fwRespIes, 6U);
            } else {
                respFrame[0] = (Ctx->ConnectUnicastCipher != WDI_CIPHER_ALGO_NONE) ? 0x31U : 0x21U;
                respFrame[1] = 0x04; // Cap
                respFrame[2] = 0x00; respFrame[3] = 0x00; // Status = Success
                respFrame[4] = 0x01; respFrame[5] = 0xC0; // AID = 1 | 0xC000
            }
            if (useFwRespIes) {
                RtlCopyMemory(respFrame + 6U, fwRespIes + fwRespOff, fwRespCleanLen);
                respFrameLen = 6U + fwRespCleanLen;
            } else {
                RtlCopyMemory(respFrame + 6U, defRatesIe, sizeof(defRatesIe));
                respFrameLen = 6U + sizeof(defRatesIe);
            }
        }
        if (Ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_OWE) {
            ULONG respHasDh = 0;
            if (useFwRespIes && fwRespCleanLen >= 5U) {
                const UCHAR* p = fwRespIes + fwRespOff;
                ULONG off = 0;
                while (off + 2U <= fwRespCleanLen) {
                    UCHAR id = p[off];
                    UCHAR il = p[off + 1U];
                    if (off + 2U + il > fwRespCleanLen) {
                        break;
                    }
                    if (id == 0xFFU && il >= 3U && p[off + 2U] == 0x20U) {
                        respHasDh = il;
                        break;
                    }
                    off += 2U + il;
                }
            }
            BrcmTraceRec(
                Ctx,
                'AOWE',
                reqIeLen,
                respIeLen,
                (useFwReqIes ? 1UL : 0UL) | (useFwRespIes ? 2UL : 0UL),
                respHasDh,
                Ctx->ConnectedBssid,
                0
                );
        }

        // Query negotiated PHY rate from firmware (units of 500 kbps) with band-accurate fallback
        ULONG rateRaw = 0;
        ULONG linkSpeedKbps = (Ctx->ConnectedChannel > 14U) ? 433300U : 72200U;
        if (NT_SUCCESS(BrcmBcdcCmd(Ctx, BRCMF_C_GET_RATE, FALSE, &rateRaw, sizeof(rateRaw), NULL)) &&
            rateRaw > 0 && rateRaw <= 2000U) {
            linkSpeedKbps = rateRaw * 500U;
        }
        Ctx->LinkSpeedMbps = linkSpeedKbps / 1000U;

        WDI_INDICATION_ASSOCIATION_RESULT_LIST assocList;
        WDI_PHY_TYPE activePhy = (Ctx->ConnectedChannel > 14U) ? WDI_PHY_TYPE_VHT : WDI_PHY_TYPE_HT;
        if (NT_SUCCESS(assocList.AssociationResults.AllocateElements(1, (ULONG_PTR)BRCM_TLV_TAG))) {
            WDI_ASSOCIATION_RESULT_CONTAINER& res = assocList.AssociationResults.pElements[0];
            RtlCopyMemory(res.BSSID.Address, Ctx->ConnectTargetBssid, 6);
            res.AssociationResultParameters.AssociationStatus = WDI_ASSOC_STATUS_SUCCESS;
            res.AssociationResultParameters.StatusCode = 0U;
            res.AssociationResultParameters.AuthAlgorithm = Ctx->ConnectAuthAlgo;
            res.AssociationResultParameters.UnicastCipherAlgorithm = Ctx->ConnectUnicastCipher;
            res.AssociationResultParameters.MulticastDataCipherAlgorithm = Ctx->ConnectMulticastCipher;
            res.AssociationResultParameters.MulticastMgmtCipherAlgorithm =
                Ctx->ConnectMfp ? WDI_CIPHER_ALGO_BIP : WDI_CIPHER_ALGO_NONE;
            res.AssociationResultParameters.PortAuthorized =
                (Ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_80211_OPEN &&
                 Ctx->ConnectUnicastCipher == WDI_CIPHER_ALGO_NONE);
            res.AssociationResultParameters.WMMQoSEnabled = FALSE;
            res.AssociationResultParameters.DSInfo = WDI_DS_CHANGED;
            res.AssociationResultParameters.BandID =
                (Ctx->ConnectedChannel > 14U) ? WDI_BAND_ID_5000 : WDI_BAND_ID_2400;

            if (reqFrame != NULL && reqFrameLen >= 4U) {
                res.Optional.AssociationRequestFrame_IsPresent = TRUE;
                res.AssociationRequestFrame.ElementCount = reqFrameLen;
                res.AssociationRequestFrame.pElements = reqFrame;
                res.AssociationRequestFrame.MemoryInternallyAllocated = FALSE;
            }
            if (respFrame != NULL && respFrameLen >= 6U) {
                res.Optional.AssociationResponseFrame_IsPresent = TRUE;
                res.AssociationResponseFrame.ElementCount = respFrameLen;
                res.AssociationResponseFrame.pElements = respFrame;
                res.AssociationResponseFrame.MemoryInternallyAllocated = FALSE;
            }

            UCHAR bcnBody[BRCM_BSS_FRAME_CAP];
            ULONG bcnBodyLen = 0;
            if (Ctx->BssCache != NULL) {
                WdfWaitLockAcquire(Ctx->BssCacheLock, NULL);
                for (ULONG i = 0; i < BRCMF_MAX_BSS_CACHE; i++) {
                    if (Ctx->BssCache[i].Valid &&
                        RtlCompareMemory(Ctx->BssCache[i].Bssid, Ctx->ConnectTargetBssid, 6) == 6) {
                        res.AssociationResultParameters.BandID = Ctx->BssCache[i].BandId;
                        Ctx->ConnectedChannel = Ctx->BssCache[i].Channel;
                        Ctx->LastRssi = Ctx->BssCache[i].Rssi;
                        activePhy = (Ctx->BssCache[i].Channel > 14U) ? WDI_PHY_TYPE_VHT : WDI_PHY_TYPE_HT;
                        const UCHAR* srcBcn = (Ctx->BssCache[i].ProbeFrameLen > 12U)
                                                  ? Ctx->BssCache[i].ProbeFrame
                                                  : Ctx->BssCache[i].BeaconFrame;
                        ULONG srcLen = (Ctx->BssCache[i].ProbeFrameLen > 12U)
                                           ? Ctx->BssCache[i].ProbeFrameLen
                                           : Ctx->BssCache[i].BeaconFrameLen;
                        if (srcLen > 12U && srcLen <= sizeof(bcnBody)) {
                            bcnBodyLen = srcLen;
                            RtlCopyMemory(bcnBody, srcBcn, bcnBodyLen);
                        }
                        break;
                    }
                }
                WdfWaitLockRelease(Ctx->BssCacheLock);
            }

            if (bcnBodyLen > 12U) {
                // WDI_TLV_BEACON_PROBE_RESPONSE: body-only (12-byte fixed fields + IEs, no 24-byte 802.11 MAC header)
                bcnFrameLen = bcnBodyLen;
                bcnFrame = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, bcnFrameLen, BRCM_WIFI_TAG);
                if (bcnFrame != NULL) {
                    RtlCopyMemory(bcnFrame, bcnBody, bcnBodyLen);
                    res.Optional.BeaconProbeResponse_IsPresent = TRUE;
                    res.BeaconProbeResponse.ElementCount = bcnFrameLen;
                    res.BeaconProbeResponse.pElements = bcnFrame;
                    res.BeaconProbeResponse.MemoryInternallyAllocated = FALSE;
                } else {
                    res.Optional.BeaconProbeResponse_IsPresent = FALSE;
                }
            } else {
                res.Optional.BeaconProbeResponse_IsPresent = FALSE;
            }
            res.ActivePhyTypeList.ElementCount = 1;
            res.ActivePhyTypeList.pElements = &activePhy;
            res.ActivePhyTypeList.MemoryInternallyAllocated = FALSE;

            TLV_CONTEXT tlvCtx;
            tlvCtx.AllocationContext = (ULONG_PTR)BRCM_TLV_TAG;
            tlvCtx.PeerVersion = Ctx->PeerWdiVersion;
            ULONG outLen = 0;
            UINT8* outBuf = NULL;
            NDIS_STATUS genAssocSt = GenerateWdiIndicationAssociationResultFromIhv(&assocList, sizeof(WDI_MESSAGE_HEADER), &tlvCtx, &outLen, &outBuf);
            if (genAssocSt == NDIS_STATUS_SUCCESS) {
                BrcmIndicateTlvMessage(
                    Ctx,
                    WDI_INDICATION_ASSOCIATION_RESULT,
                    (WDI_PORT_ID)Ctx->ConnectPortId,
                    0,
                    NDIS_STATUS_SUCCESS,
                    outBuf,
                    outLen
                    );
                FreeGenerated(outBuf);
            }

            ULONG linkQuality = 80U;
            if (Ctx->LastRssi < 0) {
                LONG clamped = (Ctx->LastRssi < -90L) ? -90L : ((Ctx->LastRssi > -50L) ? -50L : Ctx->LastRssi);
                linkQuality = (ULONG)(10L + ((clamped + 90L) * 90L) / 40L);
            }

            WDI_INDICATION_LINK_STATE_CHANGE_PARAMETERS lsc;
            WDI_LINK_INFO_CONTAINER li;
            RtlCopyMemory(lsc.LinkStateChangeParameters.PeerMACAddress.Address, Ctx->ConnectTargetBssid, 6);
            lsc.LinkStateChangeParameters.TxLinkSpeed = linkSpeedKbps;
            lsc.LinkStateChangeParameters.RxLinkSpeed = linkSpeedKbps;
            lsc.LinkStateChangeParameters.LinkQuality = (UINT8)linkQuality;
            li.LinkID = 0;
            RtlCopyMemory(li.LocalLinkMACAddress.Address, Ctx->MacAddress, 6);
            RtlCopyMemory(li.PeerLinkMACAddress.Address, Ctx->ConnectTargetBssid, 6);
            li.ChannelNumber = (WDI_CHANNEL_NUMBER)Ctx->ConnectedChannel;
            li.BandId = (Ctx->ConnectedChannel > 14U) ? WDI_BAND_ID_5000 : WDI_BAND_ID_2400;
            li.RSSI = Ctx->LastRssi;
            li.Bandwidth = (Ctx->ConnectedChannel > 14U) ? 80U : 20U;
            li.TxMCS = (Ctx->ConnectedChannel > 14U) ? 9U : 7U;
            li.RxMCS = (Ctx->ConnectedChannel > 14U) ? 9U : 7U;
            lsc.LinkInfo.ElementCount = 1;
            lsc.LinkInfo.pElements = &li;
            lsc.LinkInfo.MemoryInternallyAllocated = FALSE;
            ULONG lscLen = 0;
            UINT8* lscBuf = NULL;
            NDIS_STATUS lscSt = GenerateWdiIndicationLinkStateChangeFromIhv(&lsc, sizeof(WDI_MESSAGE_HEADER), &tlvCtx, &lscLen, &lscBuf);
            if (lscSt == NDIS_STATUS_SUCCESS) {
                BrcmIndicateTlvMessage(
                    Ctx,
                    WDI_INDICATION_LINK_STATE_CHANGE,
                    (WDI_PORT_ID)Ctx->ConnectPortId,
                    0,
                    NDIS_STATUS_SUCCESS,
                    lscBuf,
                    lscLen
                    );
                FreeGenerated(lscBuf);
            }
        }
    } else {
        Ctx->LastFailedAuthAlgo = Ctx->ConnectAuthAlgo;
        if (Ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_WPA3_SAE) {
            Ctx->LastSaeAbortTickMs = (ULONGLONG)(KeQueryInterruptTime() / 10000ULL);
            RtlCopyMemory(Ctx->LastSaeAbortBssid, Ctx->ConnectTargetBssid, 6);
            Ctx->LastSaeAbortSsidLen = Ctx->ConnectSsidLen;
            RtlZeroMemory(Ctx->LastSaeAbortSsid, sizeof(Ctx->LastSaeAbortSsid));
            if (Ctx->ConnectSsidLen > 0U && Ctx->ConnectSsidLen <= sizeof(Ctx->LastSaeAbortSsid)) {
                RtlCopyMemory(Ctx->LastSaeAbortSsid, Ctx->ConnectSsid, Ctx->ConnectSsidLen);
            }
        }
        BrcmRecordFailedBssid(Ctx, Ctx->ConnectTargetBssid);
        BOOLEAN hasTarget = (Ctx->ConnectTargetBssid[0] | Ctx->ConnectTargetBssid[1] |
                             Ctx->ConnectTargetBssid[2] | Ctx->ConnectTargetBssid[3] |
                             Ctx->ConnectTargetBssid[4] | Ctx->ConnectTargetBssid[5]) != 0;
        if (hasTarget) {
            WDI_INDICATION_ASSOCIATION_RESULT_LIST assocList;
            WDI_PHY_TYPE activePhy = (Ctx->ConnectChannel > 14U) ? WDI_PHY_TYPE_VHT : WDI_PHY_TYPE_HT;
            if (NT_SUCCESS(assocList.AssociationResults.AllocateElements(1, (ULONG_PTR)BRCM_TLV_TAG))) {
                WDI_ASSOCIATION_RESULT_CONTAINER& res = assocList.AssociationResults.pElements[0];
                RtlCopyMemory(res.BSSID.Address, Ctx->ConnectTargetBssid, 6);
                res.AssociationResultParameters.AssociationStatus = WDI_ASSOC_STATUS_FAILURE;
                res.AssociationResultParameters.StatusCode = 1U;
                res.AssociationResultParameters.AuthAlgorithm = Ctx->ConnectAuthAlgo;
                res.AssociationResultParameters.UnicastCipherAlgorithm = Ctx->ConnectUnicastCipher;
                res.AssociationResultParameters.MulticastDataCipherAlgorithm = Ctx->ConnectMulticastCipher;
                res.AssociationResultParameters.MulticastMgmtCipherAlgorithm =
                    Ctx->ConnectMfp ? WDI_CIPHER_ALGO_BIP : WDI_CIPHER_ALGO_NONE;
                res.AssociationResultParameters.PortAuthorized = FALSE;
                res.AssociationResultParameters.WMMQoSEnabled = FALSE;
                res.AssociationResultParameters.DSInfo = WDI_DS_UNCHANGED;
                res.AssociationResultParameters.BandID =
                    (Ctx->ConnectChannel > 14U) ? WDI_BAND_ID_5000 : WDI_BAND_ID_2400;
                res.Optional.AssociationRequestFrame_IsPresent = FALSE;
                res.Optional.AssociationResponseFrame_IsPresent = FALSE;
                res.Optional.BeaconProbeResponse_IsPresent = FALSE;
                res.ActivePhyTypeList.ElementCount = 1;
                res.ActivePhyTypeList.pElements = &activePhy;
                res.ActivePhyTypeList.MemoryInternallyAllocated = FALSE;

                TLV_CONTEXT tlvCtx;
                tlvCtx.AllocationContext = (ULONG_PTR)BRCM_TLV_TAG;
                tlvCtx.PeerVersion = Ctx->PeerWdiVersion;
                ULONG outLen = 0;
                UINT8* outBuf = NULL;
                if (GenerateWdiIndicationAssociationResultFromIhv(&assocList, sizeof(WDI_MESSAGE_HEADER), &tlvCtx, &outLen, &outBuf) == NDIS_STATUS_SUCCESS) {
                    BrcmIndicateTlvMessage(
                        Ctx,
                        WDI_INDICATION_ASSOCIATION_RESULT,
                        (WDI_PORT_ID)Ctx->ConnectPortId,
                        0,
                        NDIS_STATUS_SUCCESS,
                        outBuf,
                        outLen
                        );
                    FreeGenerated(outBuf);
                }
            }
        }
    }

    if (bcnFrame != NULL) {
        ExFreePoolWithTag(bcnFrame, BRCM_WIFI_TAG);
    }
    if (reqFrame != NULL) {
        ExFreePoolWithTag(reqFrame, BRCM_WIFI_TAG);
    }
    if (respFrame != NULL) {
        ExFreePoolWithTag(respFrame, BRCM_WIFI_TAG);
    }

    if (Success && Ctx->NetAdapter != NULL) {
        ULONG64 linkBps = (Ctx->LinkSpeedMbps > 0)
                              ? ((ULONG64)Ctx->LinkSpeedMbps * 1000000ULL)
                              : ((Ctx->ConnectedChannel > 14U) ? 433300000ULL : 72200000ULL);
        NET_ADAPTER_LINK_STATE linkState;
        NET_ADAPTER_LINK_STATE_INIT(
            &linkState,
            linkBps,
            MediaConnectStateConnected,
            MediaDuplexStateFull,
            NetAdapterPauseFunctionTypeUnsupported,
            NetAdapterAutoNegotiationFlagNone
            );
        NetAdapterSetLinkState(Ctx->NetAdapter, &linkState);
    }

    BrcmIndicateEmptyTaskComplete(
        Ctx,
        Ctx->ConnectIsRoam ? (UINT16)WDI_INDICATION_ROAM_COMPLETE : (UINT16)WDI_INDICATION_CONNECT_COMPLETE,
        (WDI_PORT_ID)Ctx->ConnectPortId,
        Ctx->ConnectTransactionId,
        Success ? NDIS_STATUS_SUCCESS : NDIS_STATUS_FAILURE
        );

    if (Success) {
        InterlockedExchange(&Ctx->OsAssocIndicated, 1);

        BOOLEAN hasFrames = FALSE;
        WdfSpinLockAcquire(Ctx->RxRingLock);
        hasFrames = (Ctx->RxCount > 0);
        WdfSpinLockRelease(Ctx->RxRingLock);
        if (hasFrames && Ctx->RxQueue != NULL &&
            InterlockedCompareExchange(&Ctx->RxQueueActive, 0, 0) == 1 &&
            InterlockedExchange(&Ctx->RxNotifyEnabled, 0) == 1) {
            NetRxQueueNotifyMoreReceivedPacketsAvailable(Ctx->RxQueue);
        }
    }
}

//
// PASSIVE_LEVEL WDI Event Dispatcher & Connect Watchdog
//
static VOID BrcmAbortFirmwareScan(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx);

static VOID BrcmEnqueueAsyncEvent(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ ULONG EventType,
    _In_ ULONG Status,
    _In_ ULONG Reason,
    _In_ USHORT EventFlags,
    _In_reads_bytes_(6) const UCHAR* Addr,
    _In_reads_bytes_opt_(DataLen) const UCHAR* Data,
    _In_ ULONG DataLen
    );

VOID BrcmEvtConnectWatchdogTimer(_In_ WDFTIMER Timer)
{
    WDFDEVICE device = (WDFDEVICE)WdfTimerGetParentObject(Timer);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = BrcmGetDeviceContext(device);
    if (ctx != NULL && InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1) {
        static const UCHAR zeroMac[6] = { 0 };
        BrcmEnqueueAsyncEvent(ctx, BRCMF_E_INTERNAL_CONNECT_TIMEOUT, 0, ctx->ConnectTransactionId, 0, zeroMac, NULL, 0);
    }
}

VOID BrcmEvtScanWatchdogTimer(_In_ WDFTIMER Timer)
{
    WDFDEVICE device = (WDFDEVICE)WdfTimerGetParentObject(Timer);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = BrcmGetDeviceContext(device);
    if (ctx != NULL && InterlockedCompareExchange(&ctx->ScanInProgress, 0, 0) == 1) {
        static const UCHAR zeroMac[6] = { 0 };
        BrcmEnqueueAsyncEvent(ctx, BRCMF_E_INTERNAL_SCAN_TIMEOUT, 0, (ULONG)ctx->ScanSyncId, 0, zeroMac, NULL, 0);
    }
}

static BOOLEAN BrcmStartOweFollowupScanIfNeeded(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    if (Ctx->Associated || Ctx->ScanDidOweFollowup || Ctx->BssCache == NULL) {
        return FALSE;
    }
    BRCMF_SSID_LE partnerSsid;
    USHORT missingSpecs[8];
    ULONG missingCount = 0U;
    RtlZeroMemory(&partnerSsid, sizeof(partnerSsid));
    RtlZeroMemory(missingSpecs, sizeof(missingSpecs));

    WdfWaitLockAcquire(Ctx->BssCacheLock, NULL);
    for (ULONG i = 0; i < BRCMF_MAX_BSS_CACHE; i++) {
        if (!Ctx->BssCache[i].Valid || Ctx->BssCache[i].BeaconFrameLen <= 12U ||
            Ctx->BssCache[i].Channel > 14U) {
            continue;
        }
        UCHAR pBssid[6];
        BRCMF_SSID_LE pSsid;
        UCHAR pChan = 0U;
        if (!BrcmExtractOweTransitionIe(&Ctx->BssCache[i], pBssid, &pSsid, &pChan)) {
            continue;
        }
        if (BrcmHasBssidLocked(Ctx, pBssid)) {
            continue;
        }
        if (partnerSsid.SsidLen == 0U) {
            partnerSsid = pSsid;
        }
        USHORT hostSpec = (Ctx->BssCache[i].Chanspec != 0U)
                              ? Ctx->BssCache[i].Chanspec
                              : ((Ctx->BssCache[i].Channel <= 14U)
                                     ? (USHORT)(0x1000U | (Ctx->BssCache[i].Channel & 0xFFU))
                                     : (USHORT)(0xD000U | (Ctx->BssCache[i].Channel & 0xFFU)));
        BrcmAppendUniqueChanspec(missingSpecs, ARRAYSIZE(missingSpecs), &missingCount, hostSpec);
        if (pChan != 0U) {
            USHORT optSpec = (pChan <= 14U)
                                 ? (USHORT)(0x1000U | pChan)
                                 : (USHORT)(0xD000U | pChan);
            BrcmAppendUniqueChanspec(missingSpecs, ARRAYSIZE(missingSpecs), &missingCount, optSpec);
        }
    }
    WdfWaitLockRelease(Ctx->BssCacheLock);

    if (missingCount == 0U || missingCount > ARRAYSIZE(missingSpecs)) {
        return FALSE;
    }

    UCHAR escanStorage[sizeof(BRCMF_ESCAN_PARAMS_LE) + 8U * sizeof(USHORT)];
    RtlZeroMemory(escanStorage, sizeof(escanStorage));
    PBRCMF_ESCAN_PARAMS_LE escan = (PBRCMF_ESCAN_PARAMS_LE)escanStorage;
    escan->Version = BRCMF_SCAN_ESCAN_VERSION;
    escan->Action = BRCMF_SCAN_ACTION_START;
    escan->SyncId = ++Ctx->ScanSyncId;
    // Leave SsidLe empty (wildcard) with PassiveTime = 350 ms so CYW43455 firmware returns
    // SsidLen == 0 beacons from 300-TU 2.4 GHz OWE Transition VAPs instead of filtering them out.
    escan->ParamsLe.SsidLe.SsidLen = 0U;
    RtlFillMemory(escan->ParamsLe.Bssid, 6, 0xFF);
    escan->ParamsLe.BssType = 2;
    escan->ParamsLe.ScanType = 1;
    escan->ParamsLe.NProbes = -1;
    escan->ParamsLe.ActiveTime = 480;
    escan->ParamsLe.PassiveTime = 500;
    escan->ParamsLe.HomeTime = -1;
    escan->ParamsLe.ChannelNum = (LONG)missingCount;
    RtlCopyMemory(escan->ParamsLe.ChannelList, missingSpecs, missingCount * sizeof(USHORT));

    ULONG escanLen = FIELD_OFFSET(BRCMF_ESCAN_PARAMS_LE, ParamsLe) +
                     FIELD_OFFSET(BRCMF_SCAN_PARAMS_LE, ChannelList) +
                     (missingCount * sizeof(USHORT));
    Ctx->ScanDidOweFollowup = TRUE;
    if (Ctx->ScanWatchdogTimer != NULL) {
        WdfTimerStart(Ctx->ScanWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_SCAN_WATCHDOG_MS));
    }
    NTSTATUS st = BrcmSetIovarData(Ctx, "escan", escan, escanLen);
    BrcmTraceRec(
        Ctx,
        'EWOF',
        missingCount,
        missingSpecs[0],
        (missingCount > 1U) ? missingSpecs[1] : 0UL,
        (ULONG)st,
        NULL,
        (USHORT)partnerSsid.SsidLen
        );
    return NT_SUCCESS(st);
}

static BOOLEAN BrcmTryFailoverNextBssid(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    if (Ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_WPA3_SAE ||
        Ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_OWE ||
        Ctx->ConnectTriedCount >= 3U ||
        Ctx->BssCache == NULL ||
        InterlockedCompareExchange(&Ctx->ConnectInProgress, 0, 0) != 1) {
        return FALSE;
    }

    Ctx->LastFailedAuthAlgo = Ctx->ConnectAuthAlgo;
    BrcmRecordFailedBssid(Ctx, Ctx->ConnectTargetBssid);

    UCHAR nextBssid[6];
    ULONG nextCh = 0U;
    USHORT nextSpec = 0U;
    LONG nextRssi = -70;
    LONG bestScore = -10000;
    RtlZeroMemory(nextBssid, sizeof(nextBssid));

    WdfWaitLockAcquire(Ctx->BssCacheLock, NULL);
    if (Ctx->ConnectPreferredCount > 0U) {
        for (ULONG pi = 0; pi < Ctx->ConnectPreferredCount && pi < ARRAYSIZE(Ctx->ConnectPreferredBssids); pi++) {
            const UCHAR* cand = Ctx->ConnectPreferredBssids[pi];
            BOOLEAN alreadyTried = FALSE;
            for (ULONG ti = 0; ti < Ctx->ConnectTriedCount && ti < ARRAYSIZE(Ctx->ConnectTriedBssids); ti++) {
                if (RtlCompareMemory(Ctx->ConnectTriedBssids[ti], cand, 6) == 6) {
                    alreadyTried = TRUE;
                    break;
                }
            }
            if (alreadyTried) {
                continue;
            }
            for (ULONG ci = 0; ci < BRCMF_MAX_BSS_CACHE; ci++) {
                if (Ctx->BssCache[ci].Valid &&
                    RtlCompareMemory(Ctx->BssCache[ci].Bssid, cand, 6) == 6) {
                    LONG sc = BrcmScoreCandidateBssLocked(
                        Ctx,
                        cand,
                        Ctx->BssCache[ci].Channel,
                        (LONG)Ctx->BssCache[ci].Rssi
                        );
                    if (sc > bestScore) {
                        bestScore = sc;
                        RtlCopyMemory(nextBssid, cand, 6);
                        nextCh = Ctx->BssCache[ci].Channel;
                        nextSpec = Ctx->BssCache[ci].Chanspec;
                        nextRssi = (LONG)Ctx->BssCache[ci].Rssi;
                    }
                    break;
                }
            }
        }
    } else if (Ctx->ConnectSsidLen > 0U) {
        for (ULONG ci = 0; ci < BRCMF_MAX_BSS_CACHE; ci++) {
            if (!BrcmBssMatchesSsid(&Ctx->BssCache[ci], Ctx->ConnectSsid, Ctx->ConnectSsidLen)) {
                continue;
            }
            const UCHAR* cand = Ctx->BssCache[ci].Bssid;
            BOOLEAN alreadyTried = FALSE;
            for (ULONG ti = 0; ti < Ctx->ConnectTriedCount && ti < ARRAYSIZE(Ctx->ConnectTriedBssids); ti++) {
                if (RtlCompareMemory(Ctx->ConnectTriedBssids[ti], cand, 6) == 6) {
                    alreadyTried = TRUE;
                    break;
                }
            }
            if (alreadyTried) {
                continue;
            }
            LONG sc = BrcmScoreCandidateBssLocked(
                Ctx,
                cand,
                Ctx->BssCache[ci].Channel,
                (LONG)Ctx->BssCache[ci].Rssi
                );
            if (sc > bestScore) {
                bestScore = sc;
                RtlCopyMemory(nextBssid, cand, 6);
                nextCh = Ctx->BssCache[ci].Channel;
                nextSpec = Ctx->BssCache[ci].Chanspec;
                nextRssi = (LONG)Ctx->BssCache[ci].Rssi;
            }
        }
    }
    WdfWaitLockRelease(Ctx->BssCacheLock);

    if (bestScore <= -5000 ||
        (nextBssid[0] | nextBssid[1] | nextBssid[2] |
         nextBssid[3] | nextBssid[4] | nextBssid[5]) == 0) {
        return FALSE;
    }

    if (Ctx->ConnectTriedCount < ARRAYSIZE(Ctx->ConnectTriedBssids)) {
        RtlCopyMemory(Ctx->ConnectTriedBssids[Ctx->ConnectTriedCount], nextBssid, 6);
        Ctx->ConnectTriedCount++;
    }
    RtlCopyMemory(Ctx->ConnectTargetBssid, nextBssid, 6);
    Ctx->ConnectChannel = nextCh;
    Ctx->ConnectChanspec = nextSpec;
    Ctx->LastRssi = nextRssi;
    Ctx->OweJoinStage = 0U;
    Ctx->AuthSucceededOnTarget = FALSE;
    Ctx->WeakAssocSameBssidRetried = FALSE;
    Ctx->LastSaeTxBodyLen = 0U;
    Ctx->SaeTxRetries = 0U;
    BrcmWaitSaeDwellIdle(Ctx);

    if (Ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_WPA3_SAE) {
        BOOLEAN nextMfpc = FALSE;
        BOOLEAN nextMfpr = FALSE;
        BOOLEAN nextH2e = FALSE;
        UCHAR nextGrp = 0U;
        WdfWaitLockAcquire(Ctx->BssCacheLock, NULL);
        for (ULONG ci = 0; ci < BRCMF_MAX_BSS_CACHE; ci++) {
            if (Ctx->BssCache[ci].Valid &&
                RtlCompareMemory(Ctx->BssCache[ci].Bssid, nextBssid, 6) == 6) {
                BrcmParseBeaconRsn(&Ctx->BssCache[ci], &nextMfpc, &nextMfpr, &nextH2e, &nextGrp);
                break;
            }
        }
        WdfWaitLockRelease(Ctx->BssCacheLock);
        if (Ctx->LastRsnIeLen >= 22U) {
            Ctx->LastRsnIe[20] = nextMfpr ? 0xC0U : 0x80U;
            (VOID)BrcmSetBsscfgData(Ctx, "wpaie", Ctx->LastRsnIe, Ctx->LastRsnIeLen);
        }
        (VOID)BrcmSetBsscfgInt(Ctx, "mfp", nextMfpr ? 2UL : 1UL);
        (VOID)BrcmSetBsscfgInt(Ctx, "extsae_pwe", nextH2e ? 2UL : 0UL);
    } else if (Ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_OWE) {
        (VOID)BrcmSetBsscfgInt(Ctx, "wpa_auth", 0x100000UL);
    }

    BRCMF_EXT_JOIN_PARAMS_LE joinReq;
    RtlZeroMemory(&joinReq, sizeof(joinReq));
    joinReq.SsidLe.SsidLen = Ctx->ConnectSsidLen;
    if (Ctx->ConnectSsidLen > 0U) {
        RtlCopyMemory(joinReq.SsidLe.Ssid, Ctx->ConnectSsid, Ctx->ConnectSsidLen);
    }
    joinReq.ScanLe.ScanType = 0;
    joinReq.ScanLe.ActiveTime = 440;
    joinReq.ScanLe.PassiveTime = 440;
    joinReq.ScanLe.NProbes = 8;
    joinReq.ScanLe.HomeTime = -1;
    RtlCopyMemory(joinReq.AssocLe.Bssid, Ctx->ConnectTargetBssid, 6);
    ULONG joinLen = FIELD_OFFSET(BRCMF_EXT_JOIN_PARAMS_LE, AssocLe) +
                    FIELD_OFFSET(BRCMF_ASSOC_PARAMS_LE, ChanspecList);
    if (nextCh != 0U) {
        USHORT joinChanspec = (nextSpec != 0U)
                                  ? nextSpec
                                  : ((nextCh <= 14U)
                                         ? (USHORT)(0x1000U | (nextCh & 0xFFU))
                                         : (USHORT)(0xD000U | (nextCh & 0xFFU)));
        joinReq.AssocLe.ChanspecNum = 1U;
        joinReq.AssocLe.ChanspecList[0] = joinChanspec;
        joinLen += sizeof(USHORT);
    }
    if (Ctx->ConnectWatchdogTimer != NULL) {
        WdfTimerStart(Ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_CONNECT_WATCHDOG_MS));
    }
    NTSTATUS rjSt = BrcmSetIovarData(Ctx, "join", &joinReq, joinLen);
    BrcmTraceRec(Ctx, 'TXEN', Ctx->ConnectTriedCount, nextCh, (ULONG)Ctx->ConnectAuthAlgo, (ULONG)rjSt, nextBssid, nextSpec);
    return NT_SUCCESS(rjSt);
}

VOID BrcmEvtWdiEventWorkItem(_In_ WDFWORKITEM WorkItem)
{
    WDFDEVICE device = (WDFDEVICE)WdfWorkItemGetParentObject(WorkItem);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = BrcmGetDeviceContext(device);

    if (InterlockedExchange(&ctx->PendingDisableRxGlom, 0) == 1) {
        // Broadcom firmware names SDIO glom IOVARs from the dongle's perspective:
        // "bus:txglom" controls dongle-to-host (Host RX) superframe aggregation.
        (VOID)BrcmSetIovarInt(ctx, "bus:txglom", 0);
    }

    for (;;) {
        BRCM_ASYNC_EVENT_ITEM item;
        RtlZeroMemory(&item, sizeof(item));
        WdfSpinLockAcquire(ctx->EventQueueLock);
        if (ctx->EventCount == 0) {
            WdfSpinLockRelease(ctx->EventQueueLock);
            break;
        }
        item = ctx->EventQueue[ctx->EventHead];
        ctx->EventQueue[ctx->EventHead].Data = NULL;
        ctx->EventQueue[ctx->EventHead].DataLen = 0;
        ctx->EventHead = (ctx->EventHead + 1U) % BRCM_EVENT_QUEUE_CAPACITY;
        ctx->EventCount--;
        WdfSpinLockRelease(ctx->EventQueueLock);

        if (item.EventType != BRCMF_E_ESCAN_RESULT) {
            BrcmTraceRec(ctx, 'TNVF', item.EventType, item.Status, item.Reason, item.DataLen, item.Addr, 0);
        }
        if (item.EventType == BRCMF_E_ESCAN_RESULT) {
            USHORT evSyncId = 0U;
            BOOLEAN hasSyncId = FALSE;
            if (item.Data != NULL && item.DataLen >= FIELD_OFFSET(BRCMF_ESCAN_RESULT_LE, BssInfo)) {
                const BRCMF_ESCAN_RESULT_LE* res = (const BRCMF_ESCAN_RESULT_LE*)item.Data;
                evSyncId = res->SyncId;
                hasSyncId = TRUE;
                ULONG off = FIELD_OFFSET(BRCMF_ESCAN_RESULT_LE, BssInfo);
                for (USHORT bi = 0;
                     bi < res->BssCount && off + FIELD_OFFSET(BRCMF_BSS_INFO_LE, Snr) <= item.DataLen;
                     bi++) {
                    const BRCMF_BSS_INFO_LE* bss = (const BRCMF_BSS_INFO_LE*)(item.Data + off);
                    ULONG avail = item.DataLen - off;
                    ULONG entryLen = (bss->Length >= FIELD_OFFSET(BRCMF_BSS_INFO_LE, Snr) && bss->Length <= avail)
                                         ? bss->Length
                                         : avail;
                    BrcmCacheBssInfo(ctx, bss, entryLen);
                    if (bss->Length < FIELD_OFFSET(BRCMF_BSS_INFO_LE, Snr) || bss->Length > avail) {
                        break;
                    }
                    off += bss->Length;
                }
            }
            if (item.Status != BRCMF_E_STATUS_PARTIAL &&
                (!hasSyncId || evSyncId == ctx->ScanSyncId)) {
                BOOLEAN chainedOwe = FALSE;
                if (item.Status != BRCMF_E_STATUS_ABORT &&
                    item.Status != BRCMF_E_STATUS_CS_ABORT &&
                    InterlockedCompareExchange(&ctx->ScanInProgress, 0, 0) == 1) {
                    chainedOwe = BrcmStartOweFollowupScanIfNeeded(ctx);
                }
                if (!chainedOwe && InterlockedExchange(&ctx->ScanInProgress, 0) == 1) {
                    if (ctx->ScanWatchdogTimer != NULL) {
                        WdfTimerStop(ctx->ScanWatchdogTimer, FALSE);
                    }
                    BrcmFlushScanResultsToOs(ctx);
                    BrcmIndicateEmptyTaskComplete(
                        ctx,
                        WDI_INDICATION_SCAN_COMPLETE,
                        (WDI_PORT_ID)ctx->ScanPortId,
                        ctx->ScanTransactionId,
                        (item.Status == BRCMF_E_STATUS_ABORT || item.Status == BRCMF_E_STATUS_CS_ABORT)
                            ? NDIS_STATUS_REQUEST_ABORTED : NDIS_STATUS_SUCCESS
                        );
                }
            }
        } else if (item.EventType == BRCMF_E_INTERNAL_SCAN_TIMEOUT) {
            if (item.Reason == (ULONG)ctx->ScanSyncId &&
                InterlockedExchange(&ctx->ScanInProgress, 0) == 1) {
                BrcmTraceRec(ctx, 'TMOS', item.Reason, ctx->ScanTransactionId, 0, 0, NULL, 0);
                BrcmAbortFirmwareScan(ctx);
                BrcmFlushScanResultsToOs(ctx);
                BrcmIndicateEmptyTaskComplete(
                    ctx,
                    WDI_INDICATION_SCAN_COMPLETE,
                    (WDI_PORT_ID)ctx->ScanPortId,
                    ctx->ScanTransactionId,
                    NDIS_STATUS_SUCCESS
                    );
            }
        } else if (item.EventType == BRCMF_E_AUTH &&
                   item.Status == BRCMF_E_STATUS_SUCCESS &&
                   InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1 &&
                   RtlCompareMemory(item.Addr, ctx->ConnectTargetBssid, 6) == 6) {
            ctx->AuthSucceededOnTarget = TRUE;
        } else if ((item.EventType == BRCMF_E_ASSOC || item.EventType == BRCMF_E_REASSOC_IND) &&
                   item.Status == BRCMF_E_STATUS_SUCCESS &&
                   item.Data != NULL && item.DataLen > 6U) {
            ULONG copyLen = (item.DataLen <= sizeof(ctx->LastAssocRespBuf)) ? item.DataLen : sizeof(ctx->LastAssocRespBuf);
            RtlCopyMemory(ctx->LastAssocRespBuf, item.Data, copyLen);
            ctx->LastAssocRespLen = copyLen;
        } else if (item.EventType == BRCMF_E_MGMT_FRAME_OFF_CHAN_COMPLETE) {
            InterlockedExchange64(&ctx->SaeDwellEndTickMs, 0LL);
        } else if (item.EventType == BRCMF_E_MGMT_FRAME_TXSTATUS) {
            if (item.Status == BRCMF_E_STATUS_NO_ACK &&
                InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1 &&
                ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_WPA3_SAE &&
                ctx->LastSaeTxBodyLen > 0) {
                if (ctx->SaeTxRetries < 3U) {
                    ctx->SaeTxRetries++;
                    BrcmWaitSaeDwellIdle(ctx);
                    LONGLONG nowMs = (LONGLONG)(KeQueryInterruptTime() / 10000ULL);
                    InterlockedExchange64(&ctx->SaeDwellEndTickMs, nowMs + (LONGLONG)BRCM_SAE_COMMIT_DWELL_MS);
                    NTSTATUS rtSt = BrcmSendSaeMgmtFrame(
                        ctx,
                        ctx->LastSaeTxPeer,
                        ctx->LastSaeTxChannel,
                        ctx->LastSaeTxBody,
                        ctx->LastSaeTxBodyLen,
                        BRCM_SAE_COMMIT_DWELL_MS
                        );
                    if (!NT_SUCCESS(rtSt)) {
                        InterlockedExchange64(&ctx->SaeDwellEndTickMs, 0LL);
                    }
                    BrcmTraceRec(ctx, 'RTXS', ctx->SaeTxRetries, ctx->LastSaeTxChannel, ctx->LastSaeTxBodyLen, (ULONG)rtSt, ctx->LastSaeTxPeer, 0);
                } else {
                    ctx->LastSaeTxBodyLen = 0;
                    if (ctx->ConnectWatchdogTimer != NULL) {
                        WdfTimerStop(ctx->ConnectWatchdogTimer, FALSE);
                    }
                    if (InterlockedExchange(&ctx->ConnectInProgress, 0) == 1) {
                        BrcmDisassocAndSettle(ctx);
                        BrcmSendAssocAndConnectIndications(ctx, FALSE);
                    }
                }
            }
        } else if (item.EventType == BRCMF_E_SET_SSID) {
            BOOLEAN handledOweRetry = FALSE;
            if ((item.Status == BRCMF_E_STATUS_NO_NETWORKS ||
                 (item.Status == BRCMF_E_STATUS_FAIL &&
                  ctx->OweJoinStage == 0U &&
                  ctx->ConnectChannel <= 14U &&
                  ctx->LastRssi >= -48L)) &&
                ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_OWE &&
                ctx->OweJoinStage < 2U &&
                InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1 &&
                (ctx->ConnectTargetBssid[0] | ctx->ConnectTargetBssid[1] |
                 ctx->ConnectTargetBssid[2] | ctx->ConnectTargetBssid[3] |
                 ctx->ConnectTargetBssid[4] | ctx->ConnectTargetBssid[5]) != 0) {
                BOOLEAN isAuthHoldoffRetry = (item.Status == BRCMF_E_STATUS_FAIL);
                if (isAuthHoldoffRetry) {
                    ctx->OweJoinStage = 2U;
                    // Allow AP 2.4 GHz band-steering initial Auth holdoff window (~5s) to unblock this STA MAC
                    LARGE_INTEGER oweHoldoff;
                    oweHoldoff.QuadPart = -2000LL * 10000LL;
                    KeDelayExecutionThread(KernelMode, FALSE, &oweHoldoff);
                } else {
                    ctx->OweJoinStage++;
                }
                BRCMF_EXT_JOIN_PARAMS_LE joinReq;
                RtlZeroMemory(&joinReq, sizeof(joinReq));
                joinReq.SsidLe.SsidLen = ctx->ConnectSsidLen;
                if (ctx->ConnectSsidLen > 0U) {
                    RtlCopyMemory(joinReq.SsidLe.Ssid, ctx->ConnectSsid, ctx->ConnectSsidLen);
                }
                joinReq.ScanLe.ScanType = 0;
                joinReq.ScanLe.NProbes = isAuthHoldoffRetry ? 5 : ((ctx->OweJoinStage == 1U) ? 10 : 14);
                joinReq.ScanLe.HomeTime = -1;
                RtlCopyMemory(joinReq.AssocLe.Bssid, ctx->ConnectTargetBssid, 6);
                ULONG joinLen = FIELD_OFFSET(BRCMF_EXT_JOIN_PARAMS_LE, AssocLe) +
                                FIELD_OFFSET(BRCMF_ASSOC_PARAMS_LE, ChanspecList);
                LONG oweDwell = isAuthHoldoffRetry ? 200 : ((ctx->OweJoinStage == 1U) ? 480 : 620);
                if (ctx->ConnectChannel != 0) {
                    USHORT joinChanspec = (ctx->ConnectChanspec != 0U)
                                              ? ctx->ConnectChanspec
                                              : ((ctx->ConnectChannel <= 14U)
                                                     ? (USHORT)(0x1000U | (ctx->ConnectChannel & 0xFFU))
                                                     : (USHORT)(0xD000U | (ctx->ConnectChannel & 0xFFU)));
                    joinReq.AssocLe.ChanspecNum = 1U;
                    joinReq.AssocLe.ChanspecList[0] = joinChanspec;
                    joinReq.ScanLe.ActiveTime = oweDwell;
                    joinReq.ScanLe.PassiveTime = oweDwell;
                    joinLen += sizeof(USHORT);
                } else {
                    joinReq.AssocLe.ChanspecNum = 0U;
                    joinReq.ScanLe.ActiveTime = -1;
                    joinReq.ScanLe.PassiveTime = oweDwell;
                }
                if (ctx->ConnectWatchdogTimer != NULL) {
                    WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_CONNECT_WATCHDOG_MS));
                }
                NTSTATUS rjSt = BrcmSetIovarData(ctx, "join", &joinReq, joinLen);
                BrcmTraceRec(ctx, 'EWOJ', ctx->OweJoinStage, item.Status, (ULONG)rjSt, ctx->ConnectChannel, ctx->ConnectTargetBssid, ctx->ConnectChanspec);
                if (NT_SUCCESS(rjSt)) {
                    handledOweRetry = TRUE;
                }
            }
            if (!handledOweRetry &&
                item.Status != BRCMF_E_STATUS_SUCCESS &&
                ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_RSNA_PSK &&
                !ctx->PskSameBssidRetried &&
                ctx->LastSaeAbortTickMs != 0ULL &&
                InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1 &&
                (RtlCompareMemory(ctx->ConnectTargetBssid, ctx->LastSaeAbortBssid, 6) == 6 ||
                 (ctx->ConnectSsidLen > 0U &&
                  ctx->ConnectSsidLen == ctx->LastSaeAbortSsidLen &&
                  RtlCompareMemory(ctx->ConnectSsid, ctx->LastSaeAbortSsid, ctx->ConnectSsidLen) == ctx->ConnectSsidLen))) {
                ULONGLONG nowMs = (ULONGLONG)(KeQueryInterruptTime() / 10000ULL);
                if (nowMs >= ctx->LastSaeAbortTickMs && (nowMs - ctx->LastSaeAbortTickMs) <= 30000ULL) {
                    ctx->PskSameBssidRetried = TRUE;
                    if (ctx->ConnectWatchdogTimer != NULL) {
                        WdfTimerStop(ctx->ConnectWatchdogTimer, FALSE);
                    }
                    // Allow AP hostapd SAE retransmit/anti-clogging window (~5-8s) to expire before retrying WPA2-PSK on primary BSSID
                    LARGE_INTEGER saeCooldown;
                    saeCooldown.QuadPart = -4200LL * 10000LL;
                    KeDelayExecutionThread(KernelMode, FALSE, &saeCooldown);

                    if (InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1) {
                        BRCMF_EXT_JOIN_PARAMS_LE joinReq;
                        RtlZeroMemory(&joinReq, sizeof(joinReq));
                        joinReq.SsidLe.SsidLen = ctx->ConnectSsidLen;
                        if (ctx->ConnectSsidLen > 0U) {
                            RtlCopyMemory(joinReq.SsidLe.Ssid, ctx->ConnectSsid, ctx->ConnectSsidLen);
                        }
                        joinReq.ScanLe.ScanType = 0;
                        joinReq.ScanLe.ActiveTime = 380;
                        joinReq.ScanLe.PassiveTime = 380;
                        joinReq.ScanLe.NProbes = 6;
                        joinReq.ScanLe.HomeTime = -1;
                        RtlCopyMemory(joinReq.AssocLe.Bssid, ctx->ConnectTargetBssid, 6);
                        ULONG joinLen = FIELD_OFFSET(BRCMF_EXT_JOIN_PARAMS_LE, AssocLe) +
                                        FIELD_OFFSET(BRCMF_ASSOC_PARAMS_LE, ChanspecList);
                        if (ctx->ConnectChannel != 0U) {
                            USHORT joinChanspec = (ctx->ConnectChanspec != 0U)
                                                      ? ctx->ConnectChanspec
                                                      : ((ctx->ConnectChannel <= 14U)
                                                             ? (USHORT)(0x1000U | (ctx->ConnectChannel & 0xFFU))
                                                             : (USHORT)(0xD000U | (ctx->ConnectChannel & 0xFFU)));
                            joinReq.AssocLe.ChanspecNum = 1U;
                            joinReq.AssocLe.ChanspecList[0] = joinChanspec;
                            joinLen += sizeof(USHORT);
                        }
                        if (ctx->ConnectWatchdogTimer != NULL) {
                            WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_CONNECT_WATCHDOG_MS));
                        }
                        NTSTATUS rjSt = BrcmSetIovarData(ctx, "join", &joinReq, joinLen);
                        BrcmTraceRec(ctx, 'RP2W', item.Status, (ULONG)rjSt, ctx->ConnectChannel, 0, ctx->ConnectTargetBssid, ctx->ConnectChanspec);
                        if (NT_SUCCESS(rjSt)) {
                            handledOweRetry = TRUE;
                        }
                    }
                }
            }
            if (!handledOweRetry &&
                item.Status == BRCMF_E_STATUS_NO_NETWORKS &&
                !ctx->WeakAssocSameBssidRetried &&
                InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1 &&
                (ctx->ConnectTargetBssid[0] | ctx->ConnectTargetBssid[1] |
                 ctx->ConnectTargetBssid[2] | ctx->ConnectTargetBssid[3] |
                 ctx->ConnectTargetBssid[4] | ctx->ConnectTargetBssid[5]) != 0) {
                // Weak-RF 300-TU (307.2 ms) AP missed initial join ProbeResp/Beacon: retry once with 440 ms dwell.
                ctx->WeakAssocSameBssidRetried = TRUE;
                BRCMF_EXT_JOIN_PARAMS_LE joinReq;
                RtlZeroMemory(&joinReq, sizeof(joinReq));
                joinReq.SsidLe.SsidLen = ctx->ConnectSsidLen;
                if (ctx->ConnectSsidLen > 0U) {
                    RtlCopyMemory(joinReq.SsidLe.Ssid, ctx->ConnectSsid, ctx->ConnectSsidLen);
                }
                joinReq.ScanLe.ScanType = 0;
                joinReq.ScanLe.ActiveTime = 440;
                joinReq.ScanLe.PassiveTime = 440;
                joinReq.ScanLe.NProbes = 8;
                joinReq.ScanLe.HomeTime = -1;
                RtlCopyMemory(joinReq.AssocLe.Bssid, ctx->ConnectTargetBssid, 6);
                ULONG joinLen = FIELD_OFFSET(BRCMF_EXT_JOIN_PARAMS_LE, AssocLe) +
                                FIELD_OFFSET(BRCMF_ASSOC_PARAMS_LE, ChanspecList);
                if (ctx->ConnectChannel != 0U) {
                    USHORT joinChanspec = (ctx->ConnectChanspec != 0U)
                                              ? ctx->ConnectChanspec
                                              : ((ctx->ConnectChannel <= 14U)
                                                     ? (USHORT)(0x1000U | (ctx->ConnectChannel & 0xFFU))
                                                     : (USHORT)(0xD000U | (ctx->ConnectChannel & 0xFFU)));
                    joinReq.AssocLe.ChanspecNum = 1U;
                    joinReq.AssocLe.ChanspecList[0] = joinChanspec;
                    joinLen += sizeof(USHORT);
                }
                if (ctx->ConnectWatchdogTimer != NULL) {
                    LONG wdMs = (ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_WPA3_SAE) ? BRCM_SAE_WATCHDOG_MS : BRCM_CONNECT_WATCHDOG_MS;
                    WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(wdMs));
                }
                NTSTATUS rjSt = BrcmSetIovarData(ctx, "join", &joinReq, joinLen);
                BrcmTraceRec(ctx, 'NONR', item.Status, (ULONG)rjSt, ctx->ConnectChannel, (ULONG)ctx->ConnectAuthAlgo, ctx->ConnectTargetBssid, ctx->ConnectChanspec);
                if (NT_SUCCESS(rjSt)) {
                    handledOweRetry = TRUE;
                }
            }
            if (!handledOweRetry &&
                item.Status != BRCMF_E_STATUS_SUCCESS &&
                ctx->ConnectAuthAlgo != WDI_AUTH_ALGO_WPA3_SAE &&
                ctx->AuthSucceededOnTarget &&
                !ctx->WeakAssocSameBssidRetried &&
                InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1 &&
                (ctx->ConnectTargetBssid[0] | ctx->ConnectTargetBssid[1] |
                 ctx->ConnectTargetBssid[2] | ctx->ConnectTargetBssid[3] |
                 ctx->ConnectTargetBssid[4] | ctx->ConnectTargetBssid[5]) != 0) {
                // 802.11 Auth succeeded on this BSSID, proving RF reachability, while AssocReq hit
                // a transient collision or VHT80 SNR margin failure: retry once on the same BSSID
                // (falling back to narrowband 20 MHz chanspec on weak 5 GHz links < -62 dBm).
                ctx->WeakAssocSameBssidRetried = TRUE;
                ctx->AuthSucceededOnTarget = FALSE;
                BRCMF_EXT_JOIN_PARAMS_LE joinReq;
                RtlZeroMemory(&joinReq, sizeof(joinReq));
                joinReq.SsidLe.SsidLen = ctx->ConnectSsidLen;
                if (ctx->ConnectSsidLen > 0U) {
                    RtlCopyMemory(joinReq.SsidLe.Ssid, ctx->ConnectSsid, ctx->ConnectSsidLen);
                }
                joinReq.ScanLe.ScanType = 0;
                joinReq.ScanLe.ActiveTime = 320;
                joinReq.ScanLe.PassiveTime = 320;
                joinReq.ScanLe.NProbes = 6;
                joinReq.ScanLe.HomeTime = -1;
                RtlCopyMemory(joinReq.AssocLe.Bssid, ctx->ConnectTargetBssid, 6);
                ULONG joinLen = FIELD_OFFSET(BRCMF_EXT_JOIN_PARAMS_LE, AssocLe) +
                                FIELD_OFFSET(BRCMF_ASSOC_PARAMS_LE, ChanspecList);
                USHORT retrySpec = ctx->ConnectChanspec;
                if (ctx->ConnectChannel != 0U) {
                    if (ctx->ConnectChannel > 14U && ctx->LastRssi < -62L) {
                        retrySpec = (USHORT)(0xD000U | (ctx->ConnectChannel & 0xFFU));
                    } else if (retrySpec == 0U) {
                        retrySpec = (ctx->ConnectChannel <= 14U)
                                        ? (USHORT)(0x1000U | (ctx->ConnectChannel & 0xFFU))
                                        : (USHORT)(0xD000U | (ctx->ConnectChannel & 0xFFU));
                    }
                    joinReq.AssocLe.ChanspecNum = 1U;
                    joinReq.AssocLe.ChanspecList[0] = retrySpec;
                    joinLen += sizeof(USHORT);
                }
                if (ctx->ConnectWatchdogTimer != NULL) {
                    WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_CONNECT_WATCHDOG_MS));
                }
                NTSTATUS rjSt = BrcmSetIovarData(ctx, "join", &joinReq, joinLen);
                BrcmTraceRec(ctx, 'RASC', item.Status, (ULONG)rjSt, ctx->ConnectChannel, (ULONG)ctx->LastRssi, ctx->ConnectTargetBssid, retrySpec);
                if (NT_SUCCESS(rjSt)) {
                    handledOweRetry = TRUE;
                }
            }
            if (!handledOweRetry) {
                if (ctx->ConnectWatchdogTimer != NULL) {
                    WdfTimerStop(ctx->ConnectWatchdogTimer, FALSE);
                }
                if (item.Status == BRCMF_E_STATUS_SUCCESS) {
                    if (InterlockedExchange(&ctx->ConnectInProgress, 0) == 1) {
                        RtlCopyMemory(ctx->ConnectedBssid, item.Addr, 6);
                        RtlCopyMemory(ctx->ConnectTargetBssid, item.Addr, 6);
                        ctx->Associated = TRUE;
                        ctx->LinkSpeedMbps = 433;
                        BrcmSendAssocAndConnectIndications(ctx, TRUE);
                    } else if (!ctx->Associated) {
                        (VOID)BrcmBcdcCmd(ctx, BRCMF_C_DISASSOC, TRUE, NULL, 0, NULL);
                    }
                } else {
                    if (!BrcmTryFailoverNextBssid(ctx)) {
                        if (InterlockedExchange(&ctx->ConnectInProgress, 0) == 1) {
                            BrcmSendAssocAndConnectIndications(ctx, FALSE);
                        }
                    }
                }
            }
        } else if (item.EventType == BRCMF_E_EXT_AUTH_REQ) {
            if (InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1 &&
                item.Data != NULL && item.DataLen >= FIELD_OFFSET(BRCMF_AUTH_REQ_STATUS_LE, Pmkid)) {
                const BRCMF_AUTH_REQ_STATUS_LE* req = (const BRCMF_AUTH_REQ_STATUS_LE*)item.Data;
                BrcmTraceRec(ctx, 'QAEF', req->Flags, req->SsidLen, item.DataLen, ctx->SaeExtAuthStarted ? 1UL : 0UL, req->PeerMac, 0);
                if (!ctx->SaeExtAuthStarted) {
                    ctx->SaeExtAuthStarted = TRUE;
                    RtlCopyMemory(ctx->SaePeerMac, req->PeerMac, 6);
                    BOOLEAN bssidZero = TRUE;
                    for (ULONG bi = 0; bi < 6; bi++) {
                        if (ctx->ConnectTargetBssid[bi] != 0) {
                            bssidZero = FALSE;
                            break;
                        }
                    }
                    if (bssidZero) {
                        RtlCopyMemory(ctx->ConnectTargetBssid, req->PeerMac, 6);
                    }
                    if (ctx->ConnectWatchdogTimer != NULL &&
                        InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1) {
                        WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_CONNECT_WATCHDOG_MS));
                    }

                    WDI_INDICATION_SAE_AUTH_PARAMS_NEEDED_PARAMETERS saeInd;
                    RtlCopyMemory(saeInd.BssId.Address, req->PeerMac, 6);
                    saeInd.SAEIndicationType = WDI_SAE_INDICATION_TYPE_COMMIT_REQUEST_PARAMS_NEEDED;

                    TLV_CONTEXT tlvCtx;
                    tlvCtx.AllocationContext = (ULONG_PTR)BRCM_TLV_TAG;
                    tlvCtx.PeerVersion = ctx->PeerWdiVersion;
                    ULONG outLen = 0;
                    UINT8* outBuf = NULL;
                    if (GenerateWdiIndicationSaeAuthParamsNeededFromIhv(&saeInd, sizeof(WDI_MESSAGE_HEADER), &tlvCtx, &outLen, &outBuf) == NDIS_STATUS_SUCCESS) {
                        BrcmIndicateTlvMessage(
                            ctx,
                            WDI_INDICATION_SAE_AUTH_PARAMS_NEEDED,
                            (WDI_PORT_ID)ctx->ConnectPortId,
                            0,
                            NDIS_STATUS_SUCCESS,
                            outBuf,
                            outLen
                            );
                        FreeGenerated(outBuf);
                    }
                } else if (!ctx->SaeReceivedCommit && ctx->LastSaeTxBodyLen > 0U && ctx->SaeTxRetries < 3U) {
                    // Firmware re-requested external auth (~700 ms) while AP reply is still pending:
                    // retransmit the in-flight SAE frame without resetting Windows wlansec state!
                    ctx->SaeTxRetries++;
                    BrcmWaitSaeDwellIdle(ctx);
                    if (ctx->ConnectWatchdogTimer != NULL &&
                        InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1) {
                        WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_SAE_STEP_RETRY_MS));
                    }
                    LONGLONG nowMs = (LONGLONG)(KeQueryInterruptTime() / 10000ULL);
                    InterlockedExchange64(&ctx->SaeDwellEndTickMs, nowMs + (LONGLONG)BRCM_SAE_COMMIT_DWELL_MS);
                    NTSTATUS rtSt = BrcmSendSaeMgmtFrame(
                        ctx,
                        ctx->LastSaeTxPeer,
                        ctx->LastSaeTxChannel,
                        ctx->LastSaeTxBody,
                        ctx->LastSaeTxBodyLen,
                        BRCM_SAE_COMMIT_DWELL_MS
                        );
                    if (!NT_SUCCESS(rtSt)) {
                        InterlockedExchange64(&ctx->SaeDwellEndTickMs, 0LL);
                    }
                    BrcmTraceRec(ctx, 'RSAQ', ctx->SaeTxRetries, ctx->LastSaeTxChannel, ctx->LastSaeTxBodyLen, (ULONG)rtSt, ctx->LastSaeTxPeer, 0);
                }
            }
        } else if (item.EventType == BRCMF_E_EXT_AUTH_FRAME_RX) {
            if (InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1 &&
                item.Data != NULL && item.DataLen > sizeof(BRCMF_RX_MGMT_DATA_BE) + 6U) {
                const BRCMF_RX_MGMT_DATA_BE* rxm = (const BRCMF_RX_MGMT_DATA_BE*)item.Data;
                USHORT chanspec = Be16ToCpu(rxm->Chanspec);
                if ((chanspec & 0xFFU) != 0) {
                    ctx->ConnectChannel = chanspec & 0xFFU;
                }
                const UCHAR* afterRxm = item.Data + sizeof(BRCMF_RX_MGMT_DATA_BE);
                ULONG afterLen = item.DataLen - sizeof(BRCMF_RX_MGMT_DATA_BE);
                if (afterLen >= 8U) {
                    ULONG w0 = (ULONG)afterRxm[0] | ((ULONG)afterRxm[1] << 8) | ((ULONG)afterRxm[2] << 16) | ((ULONG)afterRxm[3] << 24);
                    ULONG w1 = (ULONG)afterRxm[4] | ((ULONG)afterRxm[5] << 8) | ((ULONG)afterRxm[6] << 16) | ((ULONG)afterRxm[7] << 24);
                    BrcmTraceRec(ctx, 'XRTX', afterLen, w0, w1, (ULONG)chanspec, item.Addr, chanspec);
                }
                const UCHAR* authBody = NULL;
                ULONG authBodyLen = 0;
                if (afterLen >= 6U && afterRxm[0] == 0x03U && afterRxm[1] == 0x00U) {
                    authBody = afterRxm;
                    authBodyLen = afterLen;
                } else {
                    ULONG macHdrLen = ((afterLen >= 2U) && ((afterRxm[1] & 0x80U) != 0U)) ? 28U : 24U;
                    if (afterLen >= macHdrLen + 6U) {
                        authBody = afterRxm + macHdrLen;
                        authBodyLen = afterLen - macHdrLen;
                    }
                }
                if (authBody != NULL && authBodyLen >= 6U && authBodyLen <= 1024U) {
                    USHORT authSeq = (USHORT)(authBody[2] | ((USHORT)authBody[3] << 8));
                    if (authSeq == 1U) {
                        ctx->SaeReceivedCommit = TRUE;
                    }
                    if (ctx->LastSaeTxBodyLen >= 4U && ctx->LastSaeTxBody[2] == (UCHAR)(authSeq & 0xFFU)) {
                        ctx->LastSaeTxBodyLen = 0U;
                    }
                    if (ctx->ConnectWatchdogTimer != NULL &&
                        InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1) {
                        WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_CONNECT_WATCHDOG_MS));
                    }
                    // WifiCx/wlansec expects raw 802.11 Authentication frame body (starts at AuthAlgo=3)
                    // without any 24-byte 802.11 MAC header.
                    PUCHAR bodyBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, authBodyLen, BRCM_WIFI_TAG);
                    if (bodyBuf != NULL) {
                        RtlCopyMemory(bodyBuf, authBody, authBodyLen);

                        const UCHAR* peerAddr = item.Addr;
                        if ((peerAddr[0] | peerAddr[1] | peerAddr[2] |
                             peerAddr[3] | peerAddr[4] | peerAddr[5]) == 0) {
                            peerAddr = ctx->SaePeerMac;
                        }

                        WDI_INDICATION_SAE_AUTH_PARAMS_NEEDED_PARAMETERS saeInd;
                        RtlCopyMemory(saeInd.BssId.Address, peerAddr, 6);
                        if (authSeq == 1U) {
                            saeInd.SAEIndicationType = WDI_SAE_INDICATION_TYPE_COMMIT_FRAME;
                            saeInd.Optional.SAECommitFrame_IsPresent = TRUE;
                            saeInd.SAECommitFrame.ElementCount = authBodyLen;
                            saeInd.SAECommitFrame.pElements = bodyBuf;
                            saeInd.SAECommitFrame.MemoryInternallyAllocated = FALSE;
                        } else {
                            saeInd.SAEIndicationType = WDI_SAE_INDICATION_TYPE_CONFIRM_FRAME;
                            saeInd.Optional.SAEConfirmFrame_IsPresent = TRUE;
                            saeInd.SAEConfirmFrame.ElementCount = authBodyLen;
                            saeInd.SAEConfirmFrame.pElements = bodyBuf;
                            saeInd.SAEConfirmFrame.MemoryInternallyAllocated = FALSE;
                        }

                        TLV_CONTEXT tlvCtx;
                        tlvCtx.AllocationContext = (ULONG_PTR)BRCM_TLV_TAG;
                        tlvCtx.PeerVersion = ctx->PeerWdiVersion;
                        ULONG outLen = 0;
                        UINT8* outBuf = NULL;
                        if (GenerateWdiIndicationSaeAuthParamsNeededFromIhv(&saeInd, sizeof(WDI_MESSAGE_HEADER), &tlvCtx, &outLen, &outBuf) == NDIS_STATUS_SUCCESS) {
                            BrcmIndicateTlvMessage(
                                ctx,
                                WDI_INDICATION_SAE_AUTH_PARAMS_NEEDED,
                                (WDI_PORT_ID)ctx->ConnectPortId,
                                0,
                                NDIS_STATUS_SUCCESS,
                                outBuf,
                                outLen
                                );
                            FreeGenerated(outBuf);
                        }
                        ExFreePoolWithTag(bodyBuf, BRCM_WIFI_TAG);
                    }
                }
            }
        } else if (item.EventType == BRCMF_E_DISASSOC_IND ||
                   item.EventType == BRCMF_E_DEAUTH_IND ||
                   (item.EventType == BRCMF_E_LINK && (item.EventFlags & 0x0001U) == 0U &&
                    ctx->Associated &&
                    InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 0 &&
                    RtlCompareMemory(item.Addr, ctx->ConnectedBssid, 6) == 6)) {
            BOOLEAN matchConnect = (InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1) &&
                                   ((item.Addr[0] | item.Addr[1] | item.Addr[2] |
                                     item.Addr[3] | item.Addr[4] | item.Addr[5]) == 0 ||
                                    RtlCompareMemory(item.Addr, ctx->ConnectTargetBssid, 6) == 6);
            BOOLEAN matchAssoc = ctx->Associated &&
                                 ((item.Addr[0] | item.Addr[1] | item.Addr[2] |
                                   item.Addr[3] | item.Addr[4] | item.Addr[5]) == 0 ||
                                  RtlCompareMemory(item.Addr, ctx->ConnectedBssid, 6) == 6);
            if (matchConnect) {
                if (ctx->ConnectWatchdogTimer != NULL) {
                    WdfTimerStop(ctx->ConnectWatchdogTimer, FALSE);
                }
                if (InterlockedExchange(&ctx->ConnectInProgress, 0) == 1) {
                    InterlockedExchange(&ctx->OsAssocIndicated, 0);
                    ctx->Associated = FALSE;
                    BrcmSendAssocAndConnectIndications(ctx, FALSE);
                }
            } else if (matchAssoc && InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 0) {
                InterlockedExchange(&ctx->OsAssocIndicated, 0);
                ctx->Associated = FALSE;
                if (ctx->NetAdapter != NULL) {
                    NET_ADAPTER_LINK_STATE linkState;
                    NET_ADAPTER_LINK_STATE_INIT(
                        &linkState,
                        NET_ADAPTER_LINK_SPEED_UNKNOWN,
                        MediaConnectStateDisconnected,
                        MediaDuplexStateUnknown,
                        NetAdapterPauseFunctionTypeUnsupported,
                        NetAdapterAutoNegotiationFlagNone
                        );
                    NetAdapterSetLinkState(ctx->NetAdapter, &linkState);
                }
                WDI_INDICATION_DISASSOCIATION_PARAMETERS disParams;
                RtlCopyMemory(disParams.DisconnectIndicationParameters.MacAddress.Address, ctx->ConnectedBssid, 6);
                disParams.DisconnectIndicationParameters.DisassociationWABIReason = WDI_ASSOC_STATUS_FAILURE;
                TLV_CONTEXT tlvCtx;
                tlvCtx.AllocationContext = (ULONG_PTR)BRCM_TLV_TAG;
                tlvCtx.PeerVersion = ctx->PeerWdiVersion;
                ULONG outLen = 0;
                UINT8* outBuf = NULL;
                if (GenerateWdiIndicationDisassociationFromIhv(&disParams, sizeof(WDI_MESSAGE_HEADER), &tlvCtx, &outLen, &outBuf) == NDIS_STATUS_SUCCESS) {
                    BrcmIndicateTlvMessage(
                        ctx,
                        WDI_INDICATION_DISASSOCIATION,
                        (WDI_PORT_ID)ctx->PortId,
                        0,
                        NDIS_STATUS_SUCCESS,
                        outBuf,
                        outLen
                        );
                    FreeGenerated(outBuf);
                }
            }
        } else if (item.EventType == BRCMF_E_INTERNAL_CONNECT_TIMEOUT) {
            if (item.Reason == ctx->ConnectTransactionId &&
                InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1) {
                BOOLEAN handledSaeTimeout = FALSE;
                if (ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_WPA3_SAE && ctx->LastSaeTxBodyLen > 0U) {
                    if (ctx->SaeTxRetries < 3U) {
                        ctx->SaeTxRetries++;
                        BrcmWaitSaeDwellIdle(ctx);
                        if (ctx->ConnectWatchdogTimer != NULL &&
                            InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1) {
                            WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_SAE_STEP_RETRY_MS));
                        }
                        LONGLONG nowMs = (LONGLONG)(KeQueryInterruptTime() / 10000ULL);
                        InterlockedExchange64(&ctx->SaeDwellEndTickMs, nowMs + (LONGLONG)BRCM_SAE_COMMIT_DWELL_MS);
                        NTSTATUS rtSt = BrcmSendSaeMgmtFrame(
                            ctx,
                            ctx->LastSaeTxPeer,
                            ctx->LastSaeTxChannel,
                            ctx->LastSaeTxBody,
                            ctx->LastSaeTxBodyLen,
                            BRCM_SAE_COMMIT_DWELL_MS
                            );
                        if (!NT_SUCCESS(rtSt)) {
                            InterlockedExchange64(&ctx->SaeDwellEndTickMs, 0LL);
                        }
                        BrcmTraceRec(ctx, 'RSAR', ctx->SaeTxRetries, ctx->LastSaeTxChannel, ctx->LastSaeTxBodyLen, (ULONG)rtSt, ctx->LastSaeTxPeer, 0);
                        handledSaeTimeout = TRUE;
                    } else {
                        ctx->LastSaeTxBodyLen = 0U;
                    }
                }
                if (!handledSaeTimeout && InterlockedExchange(&ctx->ConnectInProgress, 0) == 1) {
                    if (ctx->ConnectAuthAlgo == WDI_AUTH_ALGO_WPA3_SAE) {
                        ctx->LastSaeAbortTickMs = (ULONGLONG)(KeQueryInterruptTime() / 10000ULL);
                        RtlCopyMemory(ctx->LastSaeAbortBssid, ctx->ConnectTargetBssid, 6);
                    }
                    BrcmDisassocAndSettle(ctx);
                    BrcmSendAssocAndConnectIndications(ctx, FALSE);
                }
            }
        }

        if (item.Data != NULL) {
            ExFreePoolWithTag(item.Data, BRCM_WIFI_TAG);
        }
    }
}

static VOID BrcmEnqueueAsyncEvent(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ ULONG EventType,
    _In_ ULONG Status,
    _In_ ULONG Reason,
    _In_ USHORT EventFlags,
    _In_reads_bytes_(6) const UCHAR* Addr,
    _In_reads_bytes_opt_(DataLen) const UCHAR* Data,
    _In_ ULONG DataLen
    )
{
    UCHAR* copy = NULL;
    if (Data != NULL && DataLen > 0 && DataLen <= BRCM_MAX_EVENT_DATA_LEN) {
        copy = (UCHAR*)ExAllocatePool2(POOL_FLAG_NON_PAGED, DataLen, BRCM_WIFI_TAG);
        if (copy == NULL) {
            return;
        }
        RtlCopyMemory(copy, Data, DataLen);
    }

    UCHAR* evictedData = NULL;
    BOOLEAN enqueued = FALSE;
    WdfSpinLockAcquire(Ctx->EventQueueLock);
    if (Ctx->EventCount < BRCM_EVENT_QUEUE_CAPACITY) {
        PBRCM_ASYNC_EVENT_ITEM slot = &Ctx->EventQueue[Ctx->EventTail];
        slot->EventType = EventType;
        slot->Status = Status;
        slot->Reason = Reason;
        slot->EventFlags = EventFlags;
        RtlCopyMemory(slot->Addr, Addr, 6);
        slot->Data = copy;
        slot->DataLen = (copy != NULL) ? DataLen : 0;
        Ctx->EventTail = (Ctx->EventTail + 1U) % BRCM_EVENT_QUEUE_CAPACITY;
        Ctx->EventCount++;
        copy = NULL;
        enqueued = TRUE;
    } else if (!(EventType == BRCMF_E_ESCAN_RESULT && Status == BRCMF_E_STATUS_PARTIAL)) {
        // Never drop critical state-machine or scan-complete events during a heavy partial-scan burst:
        // replace the most recent PARTIAL scan entry in-place if the ring is full.
        for (ULONG k = Ctx->EventCount; k > 0U; k--) {
            ULONG idx = (Ctx->EventHead + k - 1U) % BRCM_EVENT_QUEUE_CAPACITY;
            if (Ctx->EventQueue[idx].EventType == BRCMF_E_ESCAN_RESULT &&
                Ctx->EventQueue[idx].Status == BRCMF_E_STATUS_PARTIAL) {
                evictedData = Ctx->EventQueue[idx].Data;
                Ctx->EventQueue[idx].EventType = EventType;
                Ctx->EventQueue[idx].Status = Status;
                Ctx->EventQueue[idx].Reason = Reason;
                Ctx->EventQueue[idx].EventFlags = EventFlags;
                RtlCopyMemory(Ctx->EventQueue[idx].Addr, Addr, 6);
                Ctx->EventQueue[idx].Data = copy;
                Ctx->EventQueue[idx].DataLen = (copy != NULL) ? DataLen : 0;
                copy = NULL;
                enqueued = TRUE;
                break;
            }
        }
    }
    WdfSpinLockRelease(Ctx->EventQueueLock);

    if (evictedData != NULL) {
        ExFreePoolWithTag(evictedData, BRCM_WIFI_TAG);
    }
    if (copy != NULL) {
        ExFreePoolWithTag(copy, BRCM_WIFI_TAG);
    }
    if (enqueued && Ctx->WdiEventWorkItem != NULL) {
        WdfWorkItemEnqueue(Ctx->WdiEventWorkItem);
    }
}

//
// SDPCM RX Processing Thread (runs at PASSIVE_LEVEL)
//
static VOID BrcmTerminateRxFrame(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    if (!Ctx->Fn1Connected || Ctx->Fn1Bus.RwByte == NULL) {
        return;
    }
    UCHAR rfTerm = 0x01U; // SFC_RF_TERM in SBSDIO_FUNC1_FRAMECTRL (0x10006)
    (VOID)Ctx->Fn1Bus.RwByte(Ctx->Fn1Bus.Context, 1, 0x10006U, TRUE, &rfTerm);
    for (ULONG r = 0; r < 64U; r++) {
        UCHAR lo = 0, hi = 0;
        if (!NT_SUCCESS(Ctx->Fn1Bus.RwByte(Ctx->Fn1Bus.Context, 1, 0x1000BU, FALSE, &lo)) ||
            !NT_SUCCESS(Ctx->Fn1Bus.RwByte(Ctx->Fn1Bus.Context, 1, 0x1000CU, FALSE, &hi)) ||
            ((lo | hi) == 0U)) {
            break;
        }
    }
}

static BOOLEAN BrcmProcessRxSdpcmSubframe(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_reads_bytes_(Len) const UCHAR* Frame,
    _In_ ULONG Len,
    _In_ BOOLEAN IsSubframe
    )
{
    if (Len < SDPCM_HEADER_LEN || Len > BRCM_MAX_RX_BUF) {
        return FALSE;
    }

    USHORT hwLen = (USHORT)(Frame[0] | ((USHORT)Frame[1] << 8));
    USHORT hwInv = (USHORT)(Frame[2] | ((USHORT)Frame[3] << 8));
    if (hwLen == 0 || (USHORT)(hwLen ^ hwInv) != 0xFFFFU || hwLen > Len || hwLen < SDPCM_HEADER_LEN) {
        Ctx->RxSubErrors++;
        return FALSE;
    }

    Ctx->RxSeq = Frame[4];
    UCHAR chan = Frame[5] & 0x0FU;
    UCHAR dataOff = Frame[7];
    if (!IsSubframe && (UCHAR)(Frame[9] - Ctx->TxSeq) <= 0x40U) {
        Ctx->MaxSeq = Frame[9];
    }

    if (dataOff < SDPCM_HEADER_LEN || dataOff > hwLen) {
        return FALSE;
    }

    const UCHAR* payload = Frame + dataOff;
    ULONG payloadLen = hwLen - dataOff;

    if (chan == SDPCM_CHANNEL_CONTROL) {
        Ctx->RxCtrlFrames++;
        if (payloadLen >= BCDC_DCMD_LEN) {
            PBCDC_DCMD dcmd = (PBCDC_DCMD)payload;
            USHORT respId = (USHORT)(dcmd->Flags >> 16);
            WdfSpinLockAcquire(Ctx->CdcRespLock);
            if (Ctx->CdcPending && respId == Ctx->CdcPendingId) {
                ULONG dlen = payloadLen - BCDC_DCMD_LEN;
                if (dlen > sizeof(Ctx->CdcRespBuf)) {
                    dlen = sizeof(Ctx->CdcRespBuf);
                }
                if (dlen > 0) {
                    RtlCopyMemory(Ctx->CdcRespBuf, payload + BCDC_DCMD_LEN, dlen);
                }
                Ctx->CdcRespLen = dlen;
                BOOLEAN hasErr = ((dcmd->Flags & BCDC_DCMD_ERROR) != 0);
                Ctx->CdcRespStatus = hasErr ? ((dcmd->Status != 0) ? dcmd->Status : 0xFFFFFFFFUL) : 0UL;
                Ctx->CdcPending = FALSE;
                KeSetEvent(&Ctx->CdcCompleteEvent, IO_NO_INCREMENT, FALSE);
            }
            WdfSpinLockRelease(Ctx->CdcRespLock);
        }
        return FALSE;
    } else if (chan == SDPCM_CHANNEL_EVENT) {
        Ctx->RxEventFrames++;
        // BCDC data header (4 bytes + bcdc data_offset * 4) before Ethernet + bcmeth_hdr(10) + event_msg(48)
        if (payloadLen < BCDC_HEADER_LEN) {
            return FALSE;
        }
        ULONG bcdcPad = (ULONG)payload[3] * 4U;
        ULONG hdrSkip = BCDC_HEADER_LEN + bcdcPad;
        if (payloadLen < hdrSkip + 14U + 10U + sizeof(BRCMF_EVENT_MSG_BE)) {
            return FALSE;
        }
        const UCHAR* eth = payload + hdrSkip;
        // Verify BRCM ethertype 0x886C
        if (eth[12] != 0x88 || eth[13] != 0x6C) {
            return FALSE;
        }
        const BRCMF_EVENT_MSG_BE* ev = (const BRCMF_EVENT_MSG_BE*)(eth + 24U);
        USHORT evFlags = Be16ToCpu(ev->Flags);
        ULONG evType = Be32ToCpu(ev->EventType);
        ULONG evStatus = Be32ToCpu(ev->Status);
        ULONG evReason = Be32ToCpu(ev->Reason);
        ULONG evDataLen = Be32ToCpu(ev->Datalen);
        ULONG avail = payloadLen - hdrSkip - 24U - sizeof(BRCMF_EVENT_MSG_BE);
        if (evDataLen > avail) {
            evDataLen = avail;
        }
        if ((evType == BRCMF_E_ASSOC || evType == BRCMF_E_SET_SSID) &&
            evStatus == BRCMF_E_STATUS_SUCCESS &&
            InterlockedCompareExchange(&Ctx->ConnectInProgress, 0, 0) == 1) {
            RtlCopyMemory(Ctx->ConnectedBssid, ev->Addr, 6);
        }
        BrcmEnqueueAsyncEvent(
            Ctx,
            evType,
            evStatus,
            evReason,
            evFlags,
            ev->Addr,
            (evDataLen > 0) ? (const UCHAR*)(ev + 1) : NULL,
            evDataLen
            );
        Ctx->RxEvents++;
        return FALSE;
    } else if (chan == SDPCM_CHANNEL_DATA) {
        Ctx->RxDataFrames++;
        if (payloadLen < BCDC_HEADER_LEN) {
            return FALSE;
        }
        ULONG bcdcPad = (ULONG)payload[3] * 4U;
        ULONG hdrSkip = BCDC_HEADER_LEN + bcdcPad;
        if (payloadLen <= hdrSkip + 14U) {
            return FALSE;
        }
        const UCHAR* ethFrame = payload + hdrSkip;
        ULONG ethLen = payloadLen - hdrSkip;
        if (ethLen < 14U || ethLen > BRCM_MAX_SDIO_FRAME) {
            return FALSE;
        }
        USHORT etherOrLen = ((USHORT)ethFrame[12] << 8) | (USHORT)ethFrame[13];

        const UCHAR* bssid = Ctx->ConnectedBssid;
        if ((bssid[0] | bssid[1] | bssid[2] | bssid[3] | bssid[4] | bssid[5]) == 0) {
            bssid = Ctx->ConnectTargetBssid;
        }
        if ((bssid[0] | bssid[1] | bssid[2] | bssid[3] | bssid[4] | bssid[5]) == 0) {
            bssid = ethFrame + 6U;
        }

        BOOLEAN isEth2 = (etherOrLen >= 0x0600U);
        ULONG dot11Len = isEth2 ? (ethLen + 18U) : (ethLen + 10U);
        if (dot11Len > BRCM_MAX_SDIO_FRAME) {
            return FALSE;
        }

        BOOLEAN isEapol = (etherOrLen == 0x888EU);
        ULONG rxCap = isEapol ? BRCM_RX_RING_CAPACITY : (BRCM_RX_RING_CAPACITY - BRCM_EAPOL_RING_RESERVE);
        BOOLEAN queuedData = FALSE;
        WdfSpinLockAcquire(Ctx->RxRingLock);
        if (Ctx->RxCount < rxCap && Ctx->RxRing != NULL) {
            PBRCM_RX_FRAME slot = &Ctx->RxRing[Ctx->RxTail];
            UCHAR* d = slot->Data;
            d[0] = 0x08U; // Type = Data, Subtype = 0
            d[1] = 0x02U; // FromDS = 1
            d[2] = 0x00U;
            d[3] = 0x00U;
            RtlCopyMemory(d + 4U, ethFrame, 6U);         // Addr1 = DA
            RtlCopyMemory(d + 10U, bssid, 6U);           // Addr2 = BSSID
            RtlCopyMemory(d + 16U, ethFrame + 6U, 6U);   // Addr3 = SA
            USHORT seq = (USHORT)((Ctx->RxDot11Seq++) & 0x0FFFU);
            d[22] = (UCHAR)((seq & 0x0FU) << 4);
            d[23] = (UCHAR)((seq >> 4) & 0xFFU);
            if (isEth2) {
                d[24] = 0xAAU; d[25] = 0xAAU; d[26] = 0x03U;
                d[27] = 0x00U; d[28] = 0x00U; d[29] = 0x00U;
                d[30] = ethFrame[12];
                d[31] = ethFrame[13];
                if (ethLen > 14U) {
                    RtlCopyMemory(d + 32U, ethFrame + 14U, ethLen - 14U);
                }
            } else if (ethLen > 14U) {
                RtlCopyMemory(d + 24U, ethFrame + 14U, ethLen - 14U);
            }
            slot->Length = dot11Len;
            Ctx->RxTail = (Ctx->RxTail + 1U) % BRCM_RX_RING_CAPACITY;
            Ctx->RxCount++;
            Ctx->RxFrames++;
            queuedData = TRUE;
        } else {
            Ctx->RxRingDrops++;
        }
        WdfSpinLockRelease(Ctx->RxRingLock);
        return queuedData;
    }
    return FALSE;
}

VOID BrcmSdioWorkerThread(_In_ PVOID StartContext)
{
    PBRCM_WIFI_DEVICE_CONTEXT ctx = (PBRCM_WIFI_DEVICE_CONTEXT)StartContext;
    PUCHAR rxBuf = ctx->WorkerRxBuf;
    PUCHAR superBuf = ctx->WorkerSuperBuf;
    PUCHAR txWorkBuf = ctx->WorkerTxBuf;
    if (!rxBuf || !superBuf || !txWorkBuf) {
        PsTerminateSystemThread(STATUS_INSUFFICIENT_RESOURCES);
        return;
    }

    (VOID)KeSetBasePriorityThread(KeGetCurrentThread(), IO_NETWORK_INCREMENT);

    /*
     * Purely event-driven SDIO worker thread (0 Hz idle polling):
     * Wakes exclusively on hardware SDIO DAT1 interrupt (BrcmFn2IrqCallback),
     * outbound TX queue ring activity (BrcmEvtTxAdvance), synchronous BCDC
     * control submission (BrcmBcdcCmd), or driver teardown (StopThread).
     */
    while (InterlockedCompareExchange(&ctx->StopThread, 0, 0) == 0) {
        KeWaitForSingleObject(&ctx->SdioWakeEvent, Executive, KernelMode, FALSE, NULL);
        if (InterlockedCompareExchange(&ctx->StopThread, 0, 0) != 0) {
            break;
        }
        if (!ctx->SdBusOpened || !ctx->Fn1Connected) {
            continue;
        }

        ULONG nextLen = 0;
        BOOLEAN rxFifoDirty = FALSE;
        BOOLEAN disableRxGlomNow = FALSE;

        for (;;) {
            // Respect CYW43455 SDPCM TX credit window before dequeuing DATA frames
            for (ULONG txBudget = 0; txBudget < 64U; txBudget++) {
                UCHAR curCredits = (UCHAR)(ctx->MaxSeq - ctx->TxSeq);
                if (ctx->MaxSeq != 0 && (curCredits == 0 || (curCredits & 0x80U) != 0)) {
                    break;
                }
                ULONG txLen = 0;
                BOOLEAN haveTx = FALSE;
                WdfSpinLockAcquire(ctx->TxRingLock);
                if (ctx->TxCount > 0 && ctx->TxRing != NULL) {
                    const BRCM_RX_FRAME* txSlot = &ctx->TxRing[ctx->TxHead];
                    txLen = txSlot->Length;
                    if (txLen > 0 && txLen <= BRCM_MAX_SDIO_FRAME) {
                        RtlCopyMemory(txWorkBuf, txSlot->Data, txLen);
                        haveTx = TRUE;
                    }
                    ctx->TxHead = (ctx->TxHead + 1U) % BRCM_TX_RING_CAPACITY;
                    ctx->TxCount--;
                }
                WdfSpinLockRelease(ctx->TxRingLock);
                if (!haveTx) {
                    if (txLen == 0) {
                        break;
                    }
                    continue;
                }
                BrcmSendSdpcmFrame(ctx, SDPCM_CHANNEL_DATA, txWorkBuf, txLen);
            }

            WdfWaitLockAcquire(ctx->SdioLock, NULL);
            ULONG intSt = 0;
            ULONG sdioBase = ctx->Fn1Bus.SdioCoreBase;
            NTSTATUS st = BrcmReadReg32(ctx, sdioBase + SDIO_CORE_INTSTATUS, &intSt);
            if (NT_SUCCESS(st) && (intSt & I_HMB_SW_MASK) != 0) {
                BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_INTSTATUS, intSt & I_HMB_SW_MASK);
                if ((intSt & (I_HMB_FC_STATE | I_HMB_FC_CHANGE)) != 0) {
                    BrcmTraceRec(ctx, 'CFHS', intSt, ctx->TxSeq, ctx->MaxSeq, ctx->TxCount, NULL, 0);
                }
            }

            if (NT_SUCCESS(st) && (intSt & I_HMB_HOST_INT) != 0) {
                ULONG hmbData = 0;
                BrcmReadReg32(ctx, sdioBase + 0x004CU, &hmbData);
                BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_TOSBMAILBOX, SMB_INT_ACK);
                UNREFERENCED_PARAMETER(hmbData);
            }

            // Drain FN_2 FIFO when firmware signals I_HMB_FRAME_IND, rxFifoDirty is still set
            // from an earlier bounded exit, or a BCDC command is pending.
            // CRITICAL: once I_HMB_FRAME_IND is cleared, rxFifoDirty stays TRUE until we actually
            // observe (fLen | fInv) == 0 with INTSTATUS empty, so we can NEVER strand frames in
            // the CYW43455 F2 FIFO and sleep.
            BOOLEAN notifyRxNow = FALSE;
            if ((NT_SUCCESS(st) && (intSt & I_HMB_FRAME_IND) != 0) || rxFifoDirty || ctx->CdcPending) {
                if (NT_SUCCESS(st) && (intSt & I_HMB_FRAME_IND) != 0) {
                    rxFifoDirty = TRUE;
                }
                ULONG rxPkts = 0;
                nextLen = 0;
                for (ULONG budget = 0; budget < 64U && rxPkts < 192U; budget++) {
                    // CYW43455 len_nxtfrm << 4 equals roundup(actual_fLen, 16), and F2 frame FIFO
                    // allows rounding reads > 512 B up to the next 512 B block boundary (single CMD53 IRP).
                    ULONG firstRd = 64U;
                    if (nextLen > SDIO_FUNC2_BLOCK_SIZE && nextLen <= BRCM_MAX_RX_BUF) {
                        ULONG paddedNext = (nextLen + SDIO_FUNC2_BLOCK_SIZE - 1U) & ~(SDIO_FUNC2_BLOCK_SIZE - 1U);
                        firstRd = (paddedNext <= BRCM_MAX_RX_BUF) ? paddedNext : nextLen;
                    } else if (nextLen > 64U && nextLen <= SDIO_FUNC2_BLOCK_SIZE) {
                        firstRd = nextLen;
                    }
                    NTSTATUS rdSt = BrcmFn2Cmd53(ctx, FALSE, 0, rxBuf, firstRd);
                    if (!NT_SUCCESS(rdSt)) {
                        nextLen = 0;
                        rxFifoDirty = FALSE;
                        break;
                    }
                    USHORT fLen = (USHORT)(rxBuf[0] | ((USHORT)rxBuf[1] << 8));
                    USHORT fInv = (USHORT)(rxBuf[2] | ((USHORT)rxBuf[3] << 8));
                    if ((fLen | fInv) == 0) {
                        nextLen = 0;
                        ULONG intSt2 = 0;
                        if (!NT_SUCCESS(BrcmReadReg32(ctx, sdioBase + SDIO_CORE_INTSTATUS, &intSt2)) ||
                            (intSt2 & I_HMB_FRAME_IND) == 0) {
                            rxFifoDirty = FALSE;
                            break;
                        }
                        if ((intSt2 & I_HMB_SW_MASK) != 0) {
                            BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_INTSTATUS, intSt2 & I_HMB_SW_MASK);
                        }
                        continue;
                    }
                    if ((USHORT)(fLen ^ fInv) != 0xFFFFU || fLen < SDPCM_HEADER_LEN || fLen > BRCM_MAX_RX_BUF) {
                        nextLen = 0;
                        ctx->RxGlomErrors++;
                        BrcmTerminateRxFrame(ctx);
                        (VOID)BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_TOSBMAILBOX, SMB_NAK);
                        rxFifoDirty = FALSE;
                        break;
                    }
                    if (fLen > firstRd) {
                        ULONG rem = fLen - firstRd;
                        ULONG remRead = (rem > SDIO_FUNC2_BLOCK_SIZE)
                                            ? ((rem + SDIO_FUNC2_BLOCK_SIZE - 1U) & ~(SDIO_FUNC2_BLOCK_SIZE - 1U))
                                            : ((rem + 3U) & ~3U);
                        if (firstRd + remRead > BRCM_MAX_RX_BUF) {
                            remRead = (rem + 3U) & ~3U;
                        }
                        rdSt = BrcmFn2Cmd53(ctx, FALSE, 0, rxBuf + firstRd, remRead);
                        if (!NT_SUCCESS(rdSt)) {
                            nextLen = 0;
                            ctx->RxGlomErrors++;
                            BrcmTerminateRxFrame(ctx);
                            (VOID)BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_TOSBMAILBOX, SMB_NAK);
                            break;
                        }
                    }

                    UCHAR chan = rxBuf[5] & 0x0FU;
                    BOOLEAN isGlomDesc = (chan == SDPCM_CHANNEL_GLOM) && ((rxBuf[5] & 0x80U) != 0);
                    if (isGlomDesc) {
                        ctx->RxSeq = rxBuf[4];
                        if ((UCHAR)(rxBuf[9] - ctx->TxSeq) <= 0x40U) {
                            ctx->MaxSeq = rxBuf[9];
                        }
                        nextLen = 0;
                        UCHAR dataOff = rxBuf[7];
                        if (dataOff >= SDPCM_HEADER_LEN && dataOff < fLen && (((fLen - dataOff) & 1U) == 0U)) {
                            ULONG rawSub = (fLen - dataOff) / sizeof(USHORT);
                            ULONG numSub = 0;
                            ULONG totLen = 0;
                            BOOLEAN descValid = (rawSub > 0);
                            for (ULONG k = 0; k < rawSub; k++) {
                                const UCHAR* lp = rxBuf + dataOff + (k * 2U);
                                USHORT sl = (USHORT)(lp[0] | ((USHORT)lp[1] << 8));
                                if (sl == 0) {
                                    break;
                                }
                                ULONG minSubLen = (k == 0) ? (2U * SDPCM_HEADER_LEN) : SDPCM_HEADER_LEN;
                                if (sl < minSubLen) {
                                    descValid = FALSE;
                                    break;
                                }
                                totLen += sl;
                                numSub++;
                            }
                            ULONG alignedTot = (totLen + SDIO_FUNC2_BLOCK_SIZE - 1U) & ~(SDIO_FUNC2_BLOCK_SIZE - 1U);
                            if (descValid && alignedTot >= (2U * SDPCM_HEADER_LEN) && alignedTot <= BRCM_MAX_RX_BUF && numSub > 0) {
                                rdSt = BrcmFn2Cmd53(ctx, FALSE, 0, superBuf, alignedTot);
                                if (NT_SUCCESS(rdSt)) {
                                    USHORT sLen = (USHORT)(superBuf[0] | ((USHORT)superBuf[1] << 8));
                                    USHORT sInv = (USHORT)(superBuf[2] | ((USHORT)superBuf[3] << 8));
                                    ULONG superAligned = ((ULONG)sLen + SDIO_FUNC2_BLOCK_SIZE - 1U) & ~(SDIO_FUNC2_BLOCK_SIZE - 1U);
                                    ULONG superOff = superBuf[7];
                                    UCHAR sub0Chan = superBuf[5] & 0x0FU;
                                    BOOLEAN sub0IsDesc = ((superBuf[5] & 0x80U) != 0);
                                    if ((USHORT)(sLen ^ sInv) == 0xFFFFU &&
                                        superAligned == alignedTot &&
                                        sub0Chan == SDPCM_CHANNEL_GLOM &&
                                        !sub0IsDesc &&
                                        superOff >= SDPCM_HEADER_LEN &&
                                        superOff <= sLen) {
                                        ctx->RxSeq = superBuf[4];
                                        if ((UCHAR)(superBuf[9] - ctx->TxSeq) <= 0x40U) {
                                            ctx->MaxSeq = superBuf[9];
                                        }
                                        ULONG superNextLen = (ULONG)superBuf[6] << 4;
                                        nextLen = (superNextLen <= BRCM_MAX_RX_BUF) ? superNextLen : 0U;

                                        // Validate all subframe SDPCM headers before delivering packets (matches brcmf_sdio_rxglom).
                                        BOOLEAN allSubValid = TRUE;
                                        ULONG curOff = 0;
                                        for (ULONG k = 0; k < numSub; k++) {
                                            const UCHAR* lp = rxBuf + dataOff + (k * 2U);
                                            USHORT sl = (USHORT)(lp[0] | ((USHORT)lp[1] << 8));
                                            if (curOff + sl > alignedTot) {
                                                allSubValid = FALSE;
                                                break;
                                            }
                                            ULONG slotLimit = (k + 1U == numSub) ? (alignedTot - curOff) : (ULONG)sl;
                                            ULONG subHdrOff = (k == 0) ? (curOff + superOff) : curOff;
                                            ULONG subSlotLen = (k == 0)
                                                                   ? ((slotLimit > superOff) ? (slotLimit - superOff) : 0U)
                                                                   : slotLimit;
                                            if (subSlotLen < SDPCM_HEADER_LEN || subHdrOff + subSlotLen > alignedTot) {
                                                allSubValid = FALSE;
                                                break;
                                            }
                                            const UCHAR* pSub = superBuf + subHdrOff;
                                            USHORT cLen = (USHORT)(pSub[0] | ((USHORT)pSub[1] << 8));
                                            USHORT cInv = (USHORT)(pSub[2] | ((USHORT)pSub[3] << 8));
                                            UCHAR cChan = pSub[5] & 0x0FU;
                                            UCHAR cDataOff = pSub[7];
                                            if (cLen == 0 ||
                                                (USHORT)(cLen ^ cInv) != 0xFFFFU ||
                                                cLen < SDPCM_HEADER_LEN ||
                                                cLen > subSlotLen ||
                                                cDataOff < SDPCM_HEADER_LEN ||
                                                cDataOff > cLen ||
                                                (cChan != SDPCM_CHANNEL_DATA && cChan != SDPCM_CHANNEL_EVENT)) {
                                                allSubValid = FALSE;
                                                break;
                                            }
                                            curOff += sl;
                                        }

                                        if (allSubValid) {
                                            ctx->RxGlomFrames++;
                                            ctx->RxGlomSubframes += numSub;
                                            curOff = 0;
                                            for (ULONG k = 0; k < numSub; k++) {
                                                const UCHAR* lp = rxBuf + dataOff + (k * 2U);
                                                USHORT sl = (USHORT)(lp[0] | ((USHORT)lp[1] << 8));
                                                ULONG subHdrOff = (k == 0) ? (curOff + superOff) : curOff;
                                                const UCHAR* pSub = superBuf + subHdrOff;
                                                USHORT cLen = (USHORT)(pSub[0] | ((USHORT)pSub[1] << 8));
                                                if (BrcmProcessRxSdpcmSubframe(ctx, pSub, cLen, TRUE)) {
                                                    notifyRxNow = TRUE;
                                                }
                                                curOff += sl;
                                            }
                                            rxPkts += numSub;
                                        } else {
                                            nextLen = 0;
                                            ctx->RxGlomErrors++;
                                            disableRxGlomNow = TRUE;
                                            BrcmTraceRec(ctx, 'GLMS', totLen, alignedTot, numSub, ((ULONG)superBuf[5] << 16) | sLen, NULL, superBuf[7]);
                                            BrcmTerminateRxFrame(ctx);
                                            (VOID)BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_TOSBMAILBOX, SMB_NAK);
                                        }
                                    } else {
                                        ctx->RxGlomErrors++;
                                        disableRxGlomNow = TRUE;
                                        BrcmTraceRec(ctx, 'GLME', totLen, alignedTot, numSub, ((ULONG)superBuf[5] << 16) | sLen, NULL, superBuf[7]);
                                        BrcmTerminateRxFrame(ctx);
                                        (VOID)BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_TOSBMAILBOX, SMB_NAK);
                                    }
                                } else {
                                    ctx->RxGlomErrors++;
                                    disableRxGlomNow = TRUE;
                                    BrcmTerminateRxFrame(ctx);
                                    (VOID)BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_TOSBMAILBOX, SMB_NAK);
                                }
                            } else {
                                ctx->RxGlomErrors++;
                                disableRxGlomNow = TRUE;
                                BrcmTerminateRxFrame(ctx);
                                (VOID)BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_TOSBMAILBOX, SMB_NAK);
                            }
                        } else {
                            ctx->RxGlomErrors++;
                            disableRxGlomNow = TRUE;
                            BrcmTerminateRxFrame(ctx);
                            (VOID)BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_TOSBMAILBOX, SMB_NAK);
                        }
                    } else {
                        ULONG nextHint = (ULONG)rxBuf[6] << 4;
                        nextLen = (nextHint <= BRCM_MAX_RX_BUF) ? nextHint : 0U;
                        if (BrcmProcessRxSdpcmSubframe(ctx, rxBuf, fLen, FALSE)) {
                            notifyRxNow = TRUE;
                        }
                        rxPkts++;
                    }
                    if ((budget == 63U || rxPkts >= 192U) && nextLen != 0) {
                        KeSetEvent(&ctx->SdioWakeEvent, IO_NO_INCREMENT, FALSE);
                    }
                }
            }
            WdfWaitLockRelease(ctx->SdioLock);

            if (notifyRxNow &&
                InterlockedCompareExchange(&ctx->OsAssocIndicated, 0, 0) == 1 &&
                ctx->RxQueue != NULL &&
                InterlockedCompareExchange(&ctx->RxQueueActive, 0, 0) == 1 &&
                InterlockedExchange(&ctx->RxNotifyEnabled, 0) == 1) {
                NetRxQueueNotifyMoreReceivedPacketsAvailable(ctx->RxQueue);
            }

            if (disableRxGlomNow) {
                disableRxGlomNow = FALSE;
                InterlockedExchange(&ctx->PendingDisableRxGlom, 1);
                if (ctx->WdiEventWorkItem != NULL) {
                    WdfWorkItemEnqueue(ctx->WdiEventWorkItem);
                }
            }

            if (ctx->Fn1Bus.AckIrq != NULL) {
                ctx->Fn1Bus.AckIrq(ctx->Fn1Bus.Context);
            }

            // Post-AckIrq level-interrupt verification: ensure no frame arrived just before AckIrq
            BOOLEAN morePending = rxFifoDirty;
            if (!morePending) {
                UCHAR remCredits = (UCHAR)(ctx->MaxSeq - ctx->TxSeq);
                BOOLEAN canTx = (ctx->MaxSeq == 0) || (remCredits != 0 && (remCredits & 0x80U) == 0);
                if (canTx) {
                    WdfSpinLockAcquire(ctx->TxRingLock);
                    morePending = (ctx->TxCount > 0);
                    WdfSpinLockRelease(ctx->TxRingLock);
                }
            }

            if (!morePending) {
                WdfWaitLockAcquire(ctx->SdioLock, NULL);
                ULONG postAckInt = 0;
                if (NT_SUCCESS(BrcmReadReg32(ctx, sdioBase + SDIO_CORE_INTSTATUS, &postAckInt)) &&
                    (postAckInt & I_HMB_SW_MASK) != 0) {
                    morePending = TRUE;
                }
                WdfWaitLockRelease(ctx->SdioLock);
            }

            if (!morePending || InterlockedCompareExchange(&ctx->StopThread, 0, 0) != 0) {
                break;
            }
        }
    }

    PsTerminateSystemThread(STATUS_SUCCESS);
}

//
// WDI Command & Task Execution Helpers
//
static VOID BrcmFlushDataRings(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    WdfSpinLockAcquire(Ctx->RxRingLock);
    Ctx->RxHead = 0;
    Ctx->RxTail = 0;
    Ctx->RxCount = 0;
    WdfSpinLockRelease(Ctx->RxRingLock);

    WdfSpinLockAcquire(Ctx->TxRingLock);
    Ctx->TxHead = 0;
    Ctx->TxTail = 0;
    Ctx->TxCount = 0;
    WdfSpinLockRelease(Ctx->TxRingLock);
}

static VOID BrcmCancelPendingTasks(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ BOOLEAN CancelConnect,
    _In_ BOOLEAN CancelScan,
    _In_ UINT32 CancelTxId
    )
{
    if (CancelConnect) {
        if (Ctx->ConnectWatchdogTimer != NULL) {
            WdfTimerStop(Ctx->ConnectWatchdogTimer, FALSE);
        }
        if (InterlockedExchange(&Ctx->ConnectInProgress, 0) == 1) {
            BrcmDisassocAndSettle(Ctx);
            UINT16 compInd = Ctx->ConnectIsRoam
                             ? (UINT16)WDI_INDICATION_ROAM_COMPLETE
                             : (UINT16)WDI_INDICATION_CONNECT_COMPLETE;
            BrcmIndicateEmptyTaskComplete(
                Ctx,
                compInd,
                (WDI_PORT_ID)Ctx->ConnectPortId,
                (CancelTxId != 0) ? CancelTxId : Ctx->ConnectTransactionId,
                NDIS_STATUS_REQUEST_ABORTED
                );
        }
    }
    if (CancelScan) {
        if (Ctx->ScanWatchdogTimer != NULL) {
            WdfTimerStop(Ctx->ScanWatchdogTimer, FALSE);
        }
        if (InterlockedExchange(&Ctx->ScanInProgress, 0) == 1) {
            BrcmAbortFirmwareScan(Ctx);
            BrcmFlushScanResultsToOs(Ctx);
            BrcmIndicateEmptyTaskComplete(
                Ctx,
                WDI_INDICATION_SCAN_COMPLETE,
                (WDI_PORT_ID)Ctx->ScanPortId,
                (CancelTxId != 0) ? CancelTxId : Ctx->ScanTransactionId,
                NDIS_STATUS_REQUEST_ABORTED
                );
        }
    }
}

static VOID BrcmRefreshLinkMetricsIfIdle(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    if (!Ctx->Associated ||
        InterlockedCompareExchange(&Ctx->ScanInProgress, 0, 0) != 0 ||
        InterlockedCompareExchange(&Ctx->ConnectInProgress, 0, 0) != 0 ||
        InterlockedCompareExchange(&Ctx->StopThread, 0, 0) != 0) {
        return;
    }
    ULONGLONG nowMs = (ULONGLONG)(KeQueryInterruptTime() / 10000ULL);
    if (nowMs >= Ctx->LastStatsRefreshTickMs && (nowMs - Ctx->LastStatsRefreshTickMs) < 5000ULL) {
        return;
    }
    Ctx->LastStatsRefreshTickMs = nowMs;

    struct {
        LONG   Val;
        UCHAR  Ea[6];
        USHORT Pad;
    } rssiReq;
    RtlZeroMemory(&rssiReq, sizeof(rssiReq));
    RtlCopyMemory(rssiReq.Ea, Ctx->ConnectedBssid, 6);
    if (NT_SUCCESS(BrcmBcdcCmd(Ctx, BRCMF_C_GET_RSSI, FALSE, &rssiReq, sizeof(rssiReq), NULL)) &&
        rssiReq.Val >= -100 && rssiReq.Val <= -10) {
        Ctx->LastRssi = rssiReq.Val;
    }

    ULONG rateRaw = 0;
    if (NT_SUCCESS(BrcmBcdcCmd(Ctx, BRCMF_C_GET_RATE, FALSE, &rateRaw, sizeof(rateRaw), NULL)) &&
        rateRaw > 0 && rateRaw <= 2000U) {
        Ctx->LinkSpeedMbps = (rateRaw * 500U) / 1000U;
    }
}

static VOID BrcmAbortFirmwareScan(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    BRCMF_ESCAN_PARAMS_LE abortReq;
    RtlZeroMemory(&abortReq, sizeof(abortReq));
    abortReq.Version = BRCMF_SCAN_ESCAN_VERSION;
    abortReq.Action  = BRCMF_SCAN_ACTION_ABORT;
    abortReq.SyncId  = Ctx->ScanSyncId;
    RtlFillMemory(abortReq.ParamsLe.Bssid, 6, 0xFF);
    abortReq.ParamsLe.BssType     = 2;
    abortReq.ParamsLe.ScanType    = 0;
    abortReq.ParamsLe.NProbes     = -1;
    abortReq.ParamsLe.ActiveTime  = -1;
    abortReq.ParamsLe.PassiveTime = -1;
    abortReq.ParamsLe.HomeTime    = -1;

    ULONG abortLen = FIELD_OFFSET(BRCMF_ESCAN_PARAMS_LE, ParamsLe) +
                     FIELD_OFFSET(BRCMF_SCAN_PARAMS_LE, ChannelList);
    (VOID)BrcmSetIovarData(Ctx, "escan", &abortReq, abortLen);
}

static NDIS_STATUS WdiToBrcmAuthCipher(
    _In_ WDI_AUTH_ALGORITHM Auth,
    _In_ WDI_CIPHER_ALGORITHM Unicast,
    _Out_ PULONG BrcmAuth,
    _Out_ PULONG BrcmWpaAuth,
    _Out_ PULONG BrcmWsec
    )
{
    *BrcmAuth = 0; // open
    *BrcmWpaAuth = 0;
    *BrcmWsec = 0;

    switch (Unicast) {
    case WDI_CIPHER_ALGO_NONE:
        *BrcmWsec = 0;
        break;
    case WDI_CIPHER_ALGO_WEP40:
    case WDI_CIPHER_ALGO_WEP104:
    case WDI_CIPHER_ALGO_WEP:
        *BrcmWsec = 1;
        break;
    case WDI_CIPHER_ALGO_TKIP:
        *BrcmWsec = 2;
        break;
    case WDI_CIPHER_ALGO_CCMP:
    default:
        *BrcmWsec = 4;
        break;
    }

    switch (Auth) {
    case WDI_AUTH_ALGO_80211_OPEN:
        *BrcmAuth = 0;
        *BrcmWpaAuth = 0;
        break;
    case WDI_AUTH_ALGO_80211_SHARED_KEY:
        *BrcmAuth = 1;
        *BrcmWpaAuth = 0;
        break;
    case WDI_AUTH_ALGO_WPA:
        *BrcmWpaAuth = 0x0002;
        break;
    case WDI_AUTH_ALGO_WPA_PSK:
        *BrcmWpaAuth = 0x0004;
        break;
    case WDI_AUTH_ALGO_RSNA:
        *BrcmAuth = 0;
        *BrcmWpaAuth = 0x0040;
        break;
    case WDI_AUTH_ALGO_RSNA_PSK:
        *BrcmAuth = 0;
        *BrcmWpaAuth = 0x0080;
        break;
    case WDI_AUTH_ALGO_WPA3_SAE:
        *BrcmAuth = 3; // WLAN_AUTH_SAE
        *BrcmWpaAuth = 0x00040000;
        break;
    case WDI_AUTH_ALGO_OWE:
        *BrcmAuth = 0; // Open 802.11 auth
        *BrcmWpaAuth = 0x00100000UL; // WPA3_AUTH_OWE
        break;
    default:
        *BrcmAuth = 0;
        *BrcmWpaAuth = 0x0080;
        break;
    }

    return NDIS_STATUS_SUCCESS;
}

VOID BrcmEvtSendCommand(
    _In_ WDFDEVICE Device,
    _In_ WIFIREQUEST Request
    )
{
    PBRCM_WIFI_DEVICE_CONTEXT ctx = BrcmGetDeviceContext(Device);
    UINT16 msgId = WifiRequestGetMessageId(Request);
    ctx->LastWdiMessageId = msgId;
    ctx->WdiCommandsHandled++;
    UINT inLen = 0;
    UINT outLen = 0;
    PUCHAR buf = (PUCHAR)WifiRequestGetInOutBuffer(Request, &inLen, &outLen);

    WDI_PORT_ID portId = 0;
    UINT32 txId = 0;
    UINT32 ihvSpecificId = 0;
    UINT16 reserved = 0;
    const UINT8* tlvIn = NULL;
    ULONG tlvInLen = 0;
    if (buf != NULL && inLen >= sizeof(WDI_MESSAGE_HEADER)) {
        PWDI_MESSAGE_HEADER hdr = (PWDI_MESSAGE_HEADER)buf;
        portId = hdr->PortId;
        txId = hdr->TransactionId;
        ihvSpecificId = hdr->IhvSpecificId;
        reserved = hdr->Reserved;
        tlvIn = buf + sizeof(WDI_MESSAGE_HEADER);
        tlvInLen = inLen - sizeof(WDI_MESSAGE_HEADER);
    }

    auto completeM3 = [&](NTSTATUS ntSt, NDIS_STATUS wdiSt, ULONG extraBytes) {
        ULONG written = sizeof(WDI_MESSAGE_HEADER) + extraBytes;
        if (buf != NULL && outLen >= sizeof(WDI_MESSAGE_HEADER)) {
            PWDI_MESSAGE_HEADER outHdr = (PWDI_MESSAGE_HEADER)buf;
            RtlZeroMemory(outHdr, sizeof(WDI_MESSAGE_HEADER));
            outHdr->PortId = portId;
            outHdr->Status = wdiSt;
            outHdr->TransactionId = txId;
            outHdr->IhvSpecificId = ihvSpecificId;
            outHdr->Reserved = reserved;
            if (written > outLen) {
                written = outLen;
            }
        } else {
            written = 0;
        }
        WifiRequestComplete(Request, ntSt, written);
    };

    auto completeM3Tlv = [&](const UINT8* genBuf, ULONG genLen) {
        if (genLen > outLen) {
            WifiRequestSetBytesNeeded(Request, genLen);
            WifiRequestComplete(Request, STATUS_BUFFER_OVERFLOW, 0);
            return;
        }
        if (buf != NULL && genBuf != NULL && genLen >= sizeof(WDI_MESSAGE_HEADER)) {
            RtlCopyMemory(buf, genBuf, genLen);
            PWDI_MESSAGE_HEADER outHdr = (PWDI_MESSAGE_HEADER)buf;
            RtlZeroMemory(outHdr, sizeof(WDI_MESSAGE_HEADER));
            outHdr->PortId = portId;
            outHdr->Status = NDIS_STATUS_SUCCESS;
            outHdr->TransactionId = txId;
            outHdr->IhvSpecificId = ihvSpecificId;
            outHdr->Reserved = reserved;
            WifiRequestComplete(Request, STATUS_SUCCESS, genLen);
        } else {
            completeM3(STATUS_SUCCESS, NDIS_STATUS_FAILURE, 0);
        }
    };

    TLV_CONTEXT tlvCtx;
    tlvCtx.AllocationContext = (ULONG_PTR)BRCM_TLV_TAG;
    tlvCtx.PeerVersion = ctx->PeerWdiVersion;

    switch (msgId) {
    case WDI_TASK_OPEN:
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        BrcmIndicateEmptyTaskComplete(ctx, WDI_INDICATION_OPEN_COMPLETE, portId, txId, NDIS_STATUS_SUCCESS);
        break;

    case WDI_TASK_CLOSE:
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        BrcmIndicateEmptyTaskComplete(ctx, WDI_INDICATION_CLOSE_COMPLETE, portId, txId, NDIS_STATUS_SUCCESS);
        break;

    case WDI_TASK_SET_READY_TO_RECEIVE_INDICATIONS:
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        BrcmIndicateEmptyTaskComplete(ctx, WDI_INDICATION_SET_READY_TO_RECEIVE_INDICATIONS_COMPLETE, portId, txId, NDIS_STATUS_SUCCESS);
        break;

    case WDI_TASK_CREATE_PORT:
    {
        WDI_TASK_CREATE_PORT_PARAMETERS cp;
        if (tlvIn != NULL && ParseWdiTaskCreatePortToIhv(tlvInLen, tlvIn, &tlvCtx, &cp) == NDIS_STATUS_SUCCESS) {
            ctx->PortId = (UINT16)cp.CreatePortParameters.NdisPortNumber;
            ctx->PortCreated = TRUE;
            CleanupParsedWdiTaskCreatePortToIhv(&cp);
        } else {
            ctx->PortId = 0;
            ctx->PortCreated = TRUE;
        }
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);

        WDI_INDICATION_CREATE_PORT_COMPLETE_PARAMETERS ind;
        RtlCopyMemory(ind.PortAttributes.MacAddress.Address, ctx->MacAddress, 6);
        ind.PortAttributes.PortNumber = ctx->PortId;
        ULONG genLen = 0;
        UINT8* genBuf = NULL;
        if (GenerateWdiIndicationCreatePortCompleteFromIhv(&ind, sizeof(WDI_MESSAGE_HEADER), &tlvCtx, &genLen, &genBuf) == NDIS_STATUS_SUCCESS) {
            BrcmIndicateTlvMessage(ctx, WDI_INDICATION_CREATE_PORT_COMPLETE, portId, txId, NDIS_STATUS_SUCCESS, genBuf, genLen);
            FreeGenerated(genBuf);
        }
        break;
    }

    case WDI_TASK_DELETE_PORT:
        ctx->PortCreated = FALSE;
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        BrcmIndicateEmptyTaskComplete(ctx, WDI_INDICATION_DELETE_PORT_COMPLETE, portId, txId, NDIS_STATUS_SUCCESS);
        break;

    case WDI_TASK_SET_RADIO_STATE:
    {
        BOOLEAN swOn = TRUE;
        WDI_SET_RADIO_STATE_PARAMETERS rp;
        if (tlvIn != NULL && ParseWdiTaskSetRadioStateToIhv(tlvInLen, tlvIn, &tlvCtx, &rp) == NDIS_STATUS_SUCCESS) {
            swOn = (rp.SoftwareRadioState != 0);
            CleanupParsedWdiTaskSetRadioStateToIhv(&rp);
        }
        // Broadcom SET_RADIO uses bit 0 = 1 to DISABLE software radio, bit 16 = mask
        ULONG val = (1UL << 16) | (swOn ? 0UL : 1UL);
        BrcmBcdcCmd(ctx, BRCMF_C_SET_RADIO, TRUE, &val, sizeof(val), NULL);
        ctx->RadioUp = swOn;
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);

        WDI_INDICATION_RADIO_STATUS_PARAMETERS rstat;
        rstat.RadioState.HardwareState = TRUE;
        rstat.RadioState.SoftwareState = swOn;
        ULONG genLen = 0;
        UINT8* genBuf = NULL;
        if (GenerateWdiIndicationRadioStatusFromIhv(&rstat, sizeof(WDI_MESSAGE_HEADER), &tlvCtx, &genLen, &genBuf) == NDIS_STATUS_SUCCESS) {
            BrcmIndicateTlvMessage(ctx, WDI_INDICATION_RADIO_STATUS, portId, 0, NDIS_STATUS_SUCCESS, genBuf, genLen);
            FreeGenerated(genBuf);
        }
        BrcmIndicateEmptyTaskComplete(ctx, WDI_INDICATION_SET_RADIO_STATE_COMPLETE, portId, txId, NDIS_STATUS_SUCCESS);
        break;
    }

    case WDI_TASK_DOT11_RESET:
    {
        if (tlvIn != NULL && tlvInLen > 0) {
            WDI_TASK_DOT11_RESET_PARAMETERS rp;
            if (ParseWdiTaskDot11ResetToIhv(tlvInLen, tlvIn, &tlvCtx, &rp) == NDIS_STATUS_SUCCESS) {
                CleanupParsedWdiTaskDot11ResetToIhv(&rp);
            }
        }
        InterlockedExchange(&ctx->OsAssocIndicated, 0);
        BrcmCancelPendingTasks(ctx, TRUE, TRUE, 0);
        if (ctx->Associated) {
            BrcmDisassocAndSettle(ctx);
            ctx->Associated = FALSE;
        }
        RtlZeroMemory(ctx->ConnectedBssid, 6);
        BrcmFlushDataRings(ctx);
        BrcmClearAssocReqVndrIes(ctx);
        ctx->OweDhIeLen = 0;
        BrcmClearFailedBssids(ctx);
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        BrcmIndicateEmptyTaskComplete(ctx, WDI_INDICATION_DOT11_RESET_COMPLETE, portId, txId, NDIS_STATUS_SUCCESS);
        break;
    }

    case WDI_TASK_CHANGE_OPERATION_MODE:
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        BrcmIndicateEmptyTaskComplete(ctx, WDI_INDICATION_CHANGE_OPERATION_MODE_COMPLETE, portId, txId, NDIS_STATUS_SUCCESS);
        break;

    case WDI_TASK_SCAN:
    {
        UCHAR escanStorage[sizeof(BRCMF_ESCAN_PARAMS_LE) + 8U * sizeof(USHORT)];
        RtlZeroMemory(escanStorage, sizeof(escanStorage));
        PBRCMF_ESCAN_PARAMS_LE escan = (PBRCMF_ESCAN_PARAMS_LE)escanStorage;
        escan->Version = BRCMF_SCAN_ESCAN_VERSION;
        escan->Action = BRCMF_SCAN_ACTION_START;
        escan->SyncId = ++ctx->ScanSyncId;
        RtlFillMemory(escan->ParamsLe.Bssid, 6, 0xFF);
        escan->ParamsLe.BssType = 2; // DOT11_BSSTYPE_ANY
        escan->ParamsLe.ScanType = 0; // Active
        escan->ParamsLe.NProbes = -1;
        escan->ParamsLe.ActiveTime = -1;
        escan->ParamsLe.PassiveTime = -1;
        escan->ParamsLe.HomeTime = -1;
        escan->ParamsLe.ChannelNum = 0;

        WDI_SCAN_PARAMETERS sp;
        BRCMF_SSID_LE extraSsids[8];
        ULONG numNamedSsids = 0;
        BOOLEAN hasWildcardSsid = FALSE;
        RtlZeroMemory(extraSsids, sizeof(extraSsids));
        if (tlvIn != NULL && ParseWdiTaskScanToIhv(tlvInLen, tlvIn, &tlvCtx, &sp) == NDIS_STATUS_SUCCESS) {
            if (sp.SSIDList.ElementCount == 0U) {
                hasWildcardSsid = TRUE;
            }
            for (UINT32 si = 0; si < sp.SSIDList.ElementCount; si++) {
                ULONG slen = sp.SSIDList.pElements[si].ElementCount;
                const UINT8* sptr = sp.SSIDList.pElements[si].pElements;
                if (slen == 0U) {
                    hasWildcardSsid = TRUE;
                } else if (sptr != NULL && slen <= 32U && numNamedSsids < ARRAYSIZE(extraSsids)) {
                    extraSsids[numNamedSsids].SsidLen = slen;
                    RtlCopyMemory(extraSsids[numNamedSsids].Ssid, sptr, slen);
                    numNamedSsids++;
                }
            }
            CleanupParsedWdiTaskScanToIhv(&sp);
        }

        // CYW43455 7.45.265 firmware only sends directed ProbeReq for ParamsLe.SsidLe (max_scan_ssids == 1),
        // and 2.4 GHz OWE Transition VAPs broadcast 300-TU (307.2 ms) empty-SSID beacons with ProbeResp suppressed.
        // Once saved hidden SSIDs are cached in BssCache, keep general wildcard scans as broadcast ProbeReq("")
        // so 300-TU multi-BSSID APs reply immediately with ProbeResp for all broadcast VAPs.
        USHORT oweChanspecs[8];
        ULONG oweChanCount = 0U;
        RtlZeroMemory(oweChanspecs, sizeof(oweChanspecs));
        if (numNamedSsids > 0U) {
            ULONG chosenIdx = numNamedSsids - 1U;
            BOOLEAN pickedOwePrefix = FALSE;
            BOOLEAN foundUncached = FALSE;
            for (ULONG si = 0; si < numNamedSsids; si++) {
                if (extraSsids[si].SsidLen >= 4U &&
                    RtlCompareMemory(extraSsids[si].Ssid, "_owe", 4U) == 4U) {
                    chosenIdx = si;
                    pickedOwePrefix = TRUE;
                    break;
                }
            }
            WdfWaitLockAcquire(ctx->BssCacheLock, NULL);
            if (!pickedOwePrefix) {
                for (ULONG ri = numNamedSsids; ri > 0U; ri--) {
                    ULONG idx = ri - 1U;
                    if (!BrcmHasProbeForSsidLocked(ctx, extraSsids[idx].Ssid, extraSsids[idx].SsidLen)) {
                        chosenIdx = idx;
                        foundUncached = TRUE;
                        break;
                    }
                }
            }
            BOOLEAN useDirectedSsid = pickedOwePrefix ||
                                      !hasWildcardSsid ||
                                      foundUncached ||
                                      ((ctx->ScanCount & 3U) == 3U);
            if (useDirectedSsid) {
                escan->ParamsLe.SsidLe = extraSsids[chosenIdx];
                if (numNamedSsids <= 2U) {
                    BRCMF_SSID_LE owePartner;
                    if (pickedOwePrefix) {
                        (VOID)BrcmFindOweTransitionTargetsLocked(
                            ctx,
                            escan->ParamsLe.SsidLe.Ssid,
                            escan->ParamsLe.SsidLe.SsidLen,
                            TRUE,
                            TRUE,
                            &owePartner,
                            oweChanspecs,
                            ARRAYSIZE(oweChanspecs),
                            &oweChanCount
                            );
                    } else if (BrcmFindOweTransitionTargetsLocked(
                                   ctx,
                                   escan->ParamsLe.SsidLe.Ssid,
                                   escan->ParamsLe.SsidLe.SsidLen,
                                   FALSE,
                                   FALSE,
                                   &owePartner,
                                   oweChanspecs,
                                   ARRAYSIZE(oweChanspecs),
                                   &oweChanCount)) {
                        escan->ParamsLe.SsidLe = owePartner;
                    }
                }
            }
            WdfWaitLockRelease(ctx->BssCacheLock);
        }

        ctx->ScanPortId = portId;
        ctx->ScanTransactionId = txId;
        ctx->ScanCount++;
        ctx->ScanDidOweFollowup = (oweChanCount > 0U) ? TRUE : FALSE;

        ULONG baseEscanLen = FIELD_OFFSET(BRCMF_ESCAN_PARAMS_LE, ParamsLe) +
                             FIELD_OFFSET(BRCMF_SCAN_PARAMS_LE, ChannelList);
        ULONG escanLen = baseEscanLen;
        if (ctx->Associated) {
            escan->ParamsLe.NProbes = 2;
            if (ctx->LastRssi < -56L) {
                escan->ParamsLe.ActiveTime = 18;
                escan->ParamsLe.PassiveTime = 24;
                escan->ParamsLe.HomeTime = 160;
            } else {
                escan->ParamsLe.ActiveTime = 20;
                escan->ParamsLe.PassiveTime = 30;
                escan->ParamsLe.HomeTime = 120;
            }
        } else if (oweChanCount > 0U && oweChanCount <= ARRAYSIZE(oweChanspecs)) {
            escan->ParamsLe.SsidLe.SsidLen = 0U;
            escan->ParamsLe.ScanType = 1;
            escan->ParamsLe.NProbes = -1;
            escan->ParamsLe.ActiveTime = 350;
            escan->ParamsLe.PassiveTime = 360;
            escan->ParamsLe.ChannelNum = (LONG)oweChanCount;
            RtlCopyMemory(escan->ParamsLe.ChannelList, oweChanspecs, oweChanCount * sizeof(USHORT));
            escanLen = baseEscanLen + (oweChanCount * sizeof(USHORT));
        } else {
            escan->ParamsLe.NProbes = 2;
            escan->ParamsLe.ActiveTime = 60;
            escan->ParamsLe.PassiveTime = 80;
        }

        InterlockedExchange(&ctx->ScanInProgress, 1);
        if (ctx->ScanWatchdogTimer != NULL) {
            WdfTimerStart(ctx->ScanWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_SCAN_WATCHDOG_MS));
        }

        NTSTATUS st = BrcmSetIovarData(ctx, "escan", escan, escanLen);
        if (!NT_SUCCESS(st)) {
            LARGE_INTEGER scanRetryDelay;
            scanRetryDelay.QuadPart = -60LL * 10000LL;
            KeDelayExecutionThread(KernelMode, FALSE, &scanRetryDelay);
            escan->SyncId = ++ctx->ScanSyncId;
            if (ctx->ScanWatchdogTimer != NULL) {
                WdfTimerStart(ctx->ScanWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_SCAN_WATCHDOG_MS));
            }
            st = BrcmSetIovarData(ctx, "escan", escan, escanLen);
        }
        if (oweChanCount > 0U) {
            BrcmTraceRec(ctx, 'EWOS', oweChanCount, oweChanspecs[0], (oweChanCount > 1U) ? oweChanspecs[1] : 0UL, (ULONG)st, NULL, (USHORT)escan->ParamsLe.SsidLe.SsidLen);
        }
        if (!NT_SUCCESS(st) && escan->ParamsLe.ChannelNum != 0) {
            escan->ParamsLe.NProbes = -1;
            escan->ParamsLe.ActiveTime = -1;
            escan->ParamsLe.PassiveTime = -1;
            escan->ParamsLe.ChannelNum = 0;
            st = BrcmSetIovarData(ctx, "escan", escan, baseEscanLen);
        }
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        if (!NT_SUCCESS(st)) {
            if (ctx->ScanWatchdogTimer != NULL) {
                WdfTimerStop(ctx->ScanWatchdogTimer, FALSE);
            }
            if (InterlockedExchange(&ctx->ScanInProgress, 0) == 1) {
                BrcmFlushScanResultsToOs(ctx);
                BrcmIndicateEmptyTaskComplete(ctx, WDI_INDICATION_SCAN_COMPLETE, portId, txId, NDIS_STATUS_SUCCESS);
            }
        }
        break;
    }

    case WDI_TASK_CONNECT:
    case WDI_TASK_ROAM:
    {
        BOOLEAN isRoam = (msgId == WDI_TASK_ROAM);
        WDI_TASK_CONNECT_PARAMETERS cp;
        if (tlvIn == NULL || ParseWdiTaskConnectToIhv(tlvInLen, tlvIn, &tlvCtx, &cp) != NDIS_STATUS_SUCCESS) {
            completeM3(STATUS_SUCCESS, NDIS_STATUS_FAILURE, 0);
            BrcmIndicateEmptyTaskComplete(
                ctx,
                isRoam ? (UINT16)WDI_INDICATION_ROAM_COMPLETE : (UINT16)WDI_INDICATION_CONNECT_COMPLETE,
                portId,
                txId,
                NDIS_STATUS_FAILURE
                );
            break;
        }

        ULONG brcmAuth = 0, brcmWpaAuth = 0, brcmWsec = 0;
        WDI_AUTH_ALGORITHM authAlgo = WDI_AUTH_ALGO_80211_OPEN;
        WDI_CIPHER_ALGORITHM uCipher = WDI_CIPHER_ALGO_NONE;
        WDI_CIPHER_ALGORITHM mCipher = WDI_CIPHER_ALGO_NONE;
        if (cp.ConnectParameters.AuthenticationAlgorithms.ElementCount > 0) {
            authAlgo = cp.ConnectParameters.AuthenticationAlgorithms.pElements[0];
        }
        if (cp.ConnectParameters.UnicastCipherAlgorithms.ElementCount > 0) {
            uCipher = cp.ConnectParameters.UnicastCipherAlgorithms.pElements[0];
            for (UINT32 ci = 0; ci < cp.ConnectParameters.UnicastCipherAlgorithms.ElementCount; ci++) {
                if (cp.ConnectParameters.UnicastCipherAlgorithms.pElements[ci] == WDI_CIPHER_ALGO_CCMP) {
                    uCipher = WDI_CIPHER_ALGO_CCMP;
                    break;
                }
            }
        }
        if (cp.ConnectParameters.MulticastCipherAlgorithms.ElementCount > 0) {
            mCipher = cp.ConnectParameters.MulticastCipherAlgorithms.pElements[0];
            for (UINT32 ci = 0; ci < cp.ConnectParameters.MulticastCipherAlgorithms.ElementCount; ci++) {
                if (cp.ConnectParameters.MulticastCipherAlgorithms.pElements[ci] == WDI_CIPHER_ALGO_CCMP) {
                    mCipher = WDI_CIPHER_ALGO_CCMP;
                    break;
                }
            }
        }

        // Deterministically abort any active off-channel firmware scan or stale connect before joining
        BrcmCancelPendingTasks(ctx, TRUE, TRUE, 0);

        InterlockedExchange(&ctx->OsAssocIndicated, 0);
        BOOLEAN wasAssoc = ctx->Associated;
        UCHAR prevBssid[6];
        RtlCopyMemory(prevBssid, ctx->ConnectedBssid, 6);
        ctx->Associated = FALSE;
        if (wasAssoc || isRoam) {
            BrcmDisassocAndSettle(ctx);
        }
        if (isRoam && wasAssoc &&
            (prevBssid[0] | prevBssid[1] | prevBssid[2] | prevBssid[3] | prevBssid[4] | prevBssid[5]) != 0) {
            WDI_INDICATION_DISASSOCIATION_PARAMETERS disParams;
            RtlCopyMemory(disParams.DisconnectIndicationParameters.MacAddress.Address, prevBssid, 6);
            disParams.DisconnectIndicationParameters.DisassociationWABIReason = WDI_ASSOC_STATUS_DISASSOCIATE_NEEDED_REASSOC;
            TLV_CONTEXT disTlvCtx;
            disTlvCtx.AllocationContext = (ULONG_PTR)BRCM_TLV_TAG;
            disTlvCtx.PeerVersion = ctx->PeerWdiVersion;
            ULONG disOutLen = 0;
            UINT8* disOutBuf = NULL;
            if (GenerateWdiIndicationDisassociationFromIhv(&disParams, sizeof(WDI_MESSAGE_HEADER), &disTlvCtx, &disOutLen, &disOutBuf) == NDIS_STATUS_SUCCESS) {
                BrcmIndicateTlvMessage(
                    ctx,
                    WDI_INDICATION_DISASSOCIATION,
                    portId,
                    0,
                    NDIS_STATUS_SUCCESS,
                    disOutBuf,
                    disOutLen
                    );
                FreeGenerated(disOutBuf);
            }
        }
        RtlZeroMemory(ctx->ConnectedBssid, 6);
        BrcmFlushDataRings(ctx);

        if (authAlgo != ctx->LastFailedAuthAlgo) {
            BrcmClearFailedBssids(ctx);
            ctx->LastFailedAuthAlgo = authAlgo;
        }
        ctx->ConnectIsRoam = isRoam;
        ctx->ConnectPortId = portId;
        ctx->ConnectTransactionId = txId;
        ctx->ConnectAuthAlgo = authAlgo;
        ctx->ConnectUnicastCipher = uCipher;
        ctx->ConnectMulticastCipher = mCipher;
        RtlZeroMemory(ctx->ConnectSsid, sizeof(ctx->ConnectSsid));
        ctx->ConnectSsidLen = 0;
        if (cp.ConnectParameters.SSIDList.ElementCount > 0 &&
            cp.ConnectParameters.SSIDList.pElements[0].ElementCount > 0 &&
            cp.ConnectParameters.SSIDList.pElements[0].ElementCount <= 32) {
            ctx->ConnectSsidLen = cp.ConnectParameters.SSIDList.pElements[0].ElementCount;
            RtlCopyMemory(ctx->ConnectSsid, cp.ConnectParameters.SSIDList.pElements[0].pElements, ctx->ConnectSsidLen);
        }
        RtlZeroMemory(ctx->ConnectTargetBssid, 6);
        RtlZeroMemory(ctx->ConnectPreferredBssids, sizeof(ctx->ConnectPreferredBssids));
        ctx->ConnectPreferredCount = 0U;
        RtlZeroMemory(ctx->ConnectTriedBssids, sizeof(ctx->ConnectTriedBssids));
        ctx->ConnectTriedCount = 0U;
        ctx->ConnectChannel = 0U;
        ctx->ConnectChanspec = 0U;
        ctx->LastAssocRespLen = 0U;
        ctx->LastSaeTxBodyLen = 0U;
        ctx->SaeTxRetries = 0U;
        BrcmWaitSaeDwellIdle(ctx);
        ctx->PskSameBssidRetried = FALSE;
        ctx->SaeExtAuthStarted = FALSE;
        ctx->SaeReceivedCommit = FALSE;
        ctx->AuthSucceededOnTarget = FALSE;
        ctx->WeakAssocSameBssidRetried = FALSE;
        ctx->OweJoinStage = 0U;
        ctx->OweDhIeLen = 0U;
        if (cp.PreferredBSSEntryList.ElementCount > 0) {
            LONG bestScore = -10000;
            UINT32 bestIdx = 0;
            WdfWaitLockAcquire(ctx->BssCacheLock, NULL);
            for (UINT32 bi = 0; bi < cp.PreferredBSSEntryList.ElementCount; bi++) {
                const WDI_CONNECT_BSS_ENTRY_CONTAINER& ent = cp.PreferredBSSEntryList.pElements[bi];
                if (ctx->ConnectPreferredCount < ARRAYSIZE(ctx->ConnectPreferredBssids)) {
                    RtlCopyMemory(ctx->ConnectPreferredBssids[ctx->ConnectPreferredCount], ent.BSSID.Address, 6);
                    ctx->ConnectPreferredCount++;
                }
                ULONG ch = ent.ChannelInfo.ChannelNumber;
                LONG rssi = (LONG)ent.SignalInfo.RSSI;
                USHORT cspec = 0U;
                if (ctx->BssCache != NULL) {
                    for (ULONG ci = 0; ci < BRCMF_MAX_BSS_CACHE; ci++) {
                        if (ctx->BssCache[ci].Valid &&
                            RtlCompareMemory(ctx->BssCache[ci].Bssid, ent.BSSID.Address, 6) == 6) {
                            if (ch == 0) {
                                ch = ctx->BssCache[ci].Channel;
                            }
                            cspec = ctx->BssCache[ci].Chanspec;
                            rssi = (LONG)ctx->BssCache[ci].Rssi;
                            break;
                        }
                    }
                }
                LONG score = BrcmScoreCandidateBssLocked(ctx, ent.BSSID.Address, ch, rssi);
                if (score > bestScore) {
                    bestScore = score;
                    bestIdx = bi;
                    if (ch != 0) {
                        ctx->ConnectChannel = ch;
                    }
                    ctx->ConnectChanspec = cspec;
                }
            }
            WdfWaitLockRelease(ctx->BssCacheLock);
            RtlCopyMemory(ctx->ConnectTargetBssid, cp.PreferredBSSEntryList.pElements[bestIdx].BSSID.Address, 6);
            if (ctx->OweDhIeLen == 0 &&
                cp.PreferredBSSEntryList.pElements[bestIdx].Optional.AssociationRequestVendorIE_IsPresent &&
                cp.PreferredBSSEntryList.pElements[bestIdx].AssociationRequestVendorIE.pElements != NULL) {
                const UCHAR* vp = cp.PreferredBSSEntryList.pElements[bestIdx].AssociationRequestVendorIE.pElements;
                ULONG vlen = cp.PreferredBSSEntryList.pElements[bestIdx].AssociationRequestVendorIE.ElementCount;
                ULONG vo = 0;
                while (vo + 2U <= vlen) {
                    UCHAR vid = vp[vo];
                    ULONG vil = vp[vo + 1U];
                    if (vo + 2U + vil > vlen) break;
                    if (vid == 0xFFU && vil >= 3U && vp[vo + 2U] == 0x20U && (2U + vil) <= sizeof(ctx->OweDhIe)) {
                        ctx->OweDhIeLen = 2U + vil;
                        RtlCopyMemory(ctx->OweDhIe, vp + vo, ctx->OweDhIeLen);
                        break;
                    }
                    vo += 2U + vil;
                }
            }
        }

        BOOLEAN mfp = cp.ConnectParameters.ConnectionSettings.MFPEnabled;
        if (ctx->OweDhIeLen == 0 &&
            cp.ConnectParameters.Optional.OWEDHIE_IsPresent &&
            cp.ConnectParameters.OWEDHIE.pElements != NULL &&
            cp.ConnectParameters.OWEDHIE.ElementCount > 0 &&
            cp.ConnectParameters.OWEDHIE.ElementCount <= sizeof(ctx->OweDhIe)) {
            ctx->OweDhIeLen = cp.ConnectParameters.OWEDHIE.ElementCount;
            RtlCopyMemory(ctx->OweDhIe, cp.ConnectParameters.OWEDHIE.pElements, ctx->OweDhIeLen);
        } else if (ctx->OweDhIeLen == 0 &&
                   cp.ConnectParameters.Optional.AssociationRequestVendorIE_IsPresent &&
                   cp.ConnectParameters.AssociationRequestVendorIE.pElements != NULL) {
            const UCHAR* vp = cp.ConnectParameters.AssociationRequestVendorIE.pElements;
            ULONG vlen = cp.ConnectParameters.AssociationRequestVendorIE.ElementCount;
            ULONG vo = 0;
            while (vo + 2U <= vlen) {
                UCHAR vid = vp[vo];
                ULONG vil = vp[vo + 1U];
                if (vo + 2U + vil > vlen) break;
                if (vid == 0xFFU && vil >= 3U && vp[vo + 2U] == 0x20U && (2U + vil) <= sizeof(ctx->OweDhIe)) {
                    ctx->OweDhIeLen = 2U + vil;
                    RtlCopyMemory(ctx->OweDhIe, vp + vo, ctx->OweDhIeLen);
                    break;
                }
                vo += 2U + vil;
            }
        }
        if (ctx->OweDhIeLen > 0U) {
            ULONG w0 = (ctx->OweDhIeLen >= 4U)
                ? ((ULONG)ctx->OweDhIe[0] | ((ULONG)ctx->OweDhIe[1] << 8) | ((ULONG)ctx->OweDhIe[2] << 16) | ((ULONG)ctx->OweDhIe[3] << 24))
                : 0UL;
            ULONG w1 = (ctx->OweDhIeLen >= 8U)
                ? ((ULONG)ctx->OweDhIe[4] | ((ULONG)ctx->OweDhIe[5] << 8) | ((ULONG)ctx->OweDhIe[6] << 16) | ((ULONG)ctx->OweDhIe[7] << 24))
                : 0UL;
            BrcmTraceRec(ctx, 'COWE', ctx->OweDhIeLen, w0, (ULONG)authAlgo, w1, ctx->ConnectTargetBssid, isRoam ? 1U : 0U);
        }
        CleanupParsedWdiTaskConnectToIhv(&cp);

        BOOLEAN apHasMfpc = FALSE;
        BOOLEAN apHasMfpr = FALSE;
        BOOLEAN apHasSaeH2e = FALSE;
        BOOLEAN apHasProbeSsid = FALSE;
        UCHAR apGroupSuite = 0U;
        if (ctx->BssCache != NULL) {
            WdfWaitLockAcquire(ctx->BssCacheLock, NULL);
            const BRCM_BSS_CACHE_ENTRY* matchedEntry = NULL;
            for (ULONG i = 0; i < BRCMF_MAX_BSS_CACHE; i++) {
                if (ctx->BssCache[i].Valid &&
                    RtlCompareMemory(ctx->BssCache[i].Bssid, ctx->ConnectTargetBssid, 6) == 6) {
                    ctx->ConnectChannel = ctx->BssCache[i].Channel;
                    ctx->ConnectChanspec = ctx->BssCache[i].Chanspec;
                    ctx->LastRssi = ctx->BssCache[i].Rssi;
                    matchedEntry = &ctx->BssCache[i];
                    break;
                }
            }
            if (matchedEntry == NULL && ctx->ConnectSsidLen > 0) {
                LONG bestScore = -10000;
                for (ULONG i = 0; i < BRCMF_MAX_BSS_CACHE; i++) {
                    if ((ctx->BandPreference == 3U && ctx->BssCache[i].Channel <= 14U) ||
                        (ctx->BandPreference == 4U && ctx->BssCache[i].Channel > 14U)) {
                        continue;
                    }
                    if (BrcmBssMatchesSsid(&ctx->BssCache[i], ctx->ConnectSsid, ctx->ConnectSsidLen)) {
                        LONG score = BrcmScoreCandidateBssLocked(ctx, ctx->BssCache[i].Bssid, ctx->BssCache[i].Channel, (LONG)ctx->BssCache[i].Rssi);
                        if (score > bestScore) {
                            bestScore = score;
                            RtlCopyMemory(ctx->ConnectTargetBssid, ctx->BssCache[i].Bssid, 6);
                            ctx->ConnectChannel = ctx->BssCache[i].Channel;
                            ctx->ConnectChanspec = ctx->BssCache[i].Chanspec;
                            ctx->LastRssi = ctx->BssCache[i].Rssi;
                            matchedEntry = &ctx->BssCache[i];
                        }
                    }
                }
            }
            if (matchedEntry != NULL) {
                BrcmParseBeaconRsn(matchedEntry, &apHasMfpc, &apHasMfpr, &apHasSaeH2e, &apGroupSuite);
                apHasProbeSsid = (matchedEntry->BeaconFrameLen >= 14U &&
                                  matchedEntry->BeaconFrame[12] == 0x00U &&
                                  matchedEntry->BeaconFrame[13] > 0U &&
                                  matchedEntry->BeaconFrame[14] != 0U);
                if (authAlgo == WDI_AUTH_ALGO_OWE &&
                    matchedEntry->ProbeFrameLen >= 14U &&
                    matchedEntry->ProbeFrame[12] == 0x00U &&
                    matchedEntry->ProbeFrame[13] > 0U &&
                    matchedEntry->ProbeFrame[13] <= 32U &&
                    (14U + (ULONG)matchedEntry->ProbeFrame[13]) <= matchedEntry->ProbeFrameLen) {
                    ctx->ConnectSsidLen = matchedEntry->ProbeFrame[13];
                    RtlZeroMemory(ctx->ConnectSsid, sizeof(ctx->ConnectSsid));
                    RtlCopyMemory(ctx->ConnectSsid, &matchedEntry->ProbeFrame[14], ctx->ConnectSsidLen);
                }
            }
            if (authAlgo == WDI_AUTH_ALGO_OWE &&
                (ctx->ConnectTargetBssid[0] | ctx->ConnectTargetBssid[1] |
                 ctx->ConnectTargetBssid[2] | ctx->ConnectTargetBssid[3] |
                 ctx->ConnectTargetBssid[4] | ctx->ConnectTargetBssid[5]) != 0) {
                for (ULONG oi = 0; oi < BRCMF_MAX_BSS_CACHE; oi++) {
                    if (!ctx->BssCache[oi].Valid || ctx->BssCache[oi].BeaconFrameLen <= 12U) {
                        continue;
                    }
                    UCHAR pBssid[6];
                    BRCMF_SSID_LE pSsid;
                    UCHAR pChan = 0U;
                    if (BrcmExtractOweTransitionIe(&ctx->BssCache[oi], pBssid, &pSsid, &pChan) &&
                        RtlCompareMemory(pBssid, ctx->ConnectTargetBssid, 6) == 6 &&
                        pSsid.SsidLen > 0U && pSsid.SsidLen <= 32U) {
                        ctx->ConnectSsidLen = pSsid.SsidLen;
                        RtlZeroMemory(ctx->ConnectSsid, sizeof(ctx->ConnectSsid));
                        RtlCopyMemory(ctx->ConnectSsid, pSsid.Ssid, pSsid.SsidLen);
                        if (ctx->ConnectChannel == 0U) {
                            ctx->ConnectChannel = (pChan != 0U) ? (ULONG)pChan : ctx->BssCache[oi].Channel;
                        }
                        break;
                    }
                }
            }
            WdfWaitLockRelease(ctx->BssCacheLock);
        }

        if (apGroupSuite == 2U) {
            mCipher = WDI_CIPHER_ALGO_TKIP;
            ctx->ConnectMulticastCipher = mCipher;
        } else if (apGroupSuite == 4U && mCipher != WDI_CIPHER_ALGO_TKIP) {
            mCipher = WDI_CIPHER_ALGO_CCMP;
            ctx->ConnectMulticastCipher = mCipher;
        }

        ctx->ConnectMfp = (authAlgo == WDI_AUTH_ALGO_WPA3_SAE || authAlgo == WDI_AUTH_ALGO_OWE) || (mfp && apHasMfpc && apHasMfpr);
        WdiToBrcmAuthCipher(authAlgo, uCipher, &brcmAuth, &brcmWpaAuth, &brcmWsec);

        UCHAR rsnIe[32];
        ULONG rsnLen = 0;
        RtlZeroMemory(rsnIe, sizeof(rsnIe));
        if (authAlgo == WDI_AUTH_ALGO_RSNA_PSK || authAlgo == WDI_AUTH_ALGO_RSNA) {
            UCHAR grpSuite = (mCipher == WDI_CIPHER_ALGO_TKIP) ? 2U : 4U;
            UCHAR pwSuite  = (uCipher == WDI_CIPHER_ALGO_TKIP) ? 2U : 4U;
            UCHAR akmType  = (authAlgo == WDI_AUTH_ALGO_RSNA) ? 1U : 2U;
            if (ctx->ConnectMfp) {
                if (authAlgo == WDI_AUTH_ALGO_RSNA_PSK && apHasMfpr) {
                    akmType = 6U; // PSK-SHA256 when AP requires MFP
                    brcmWpaAuth = 0x8000UL; // WPA2_AUTH_PSK_SHA256
                } else if (authAlgo == WDI_AUTH_ALGO_RSNA && apHasMfpr) {
                    akmType = 5U; // 802.1X-SHA256 when AP requires MFP
                    brcmWpaAuth = 0x1000UL; // WPA2_AUTH_1X_SHA256
                }
                rsnIe[0] = 0x30; rsnIe[1] = 26U;
                rsnIe[2] = 0x01; rsnIe[3] = 0x00;
                rsnIe[4] = 0x00; rsnIe[5] = 0x0F; rsnIe[6] = 0xAC; rsnIe[7] = grpSuite;
                rsnIe[8] = 0x01; rsnIe[9] = 0x00;
                rsnIe[10] = 0x00; rsnIe[11] = 0x0F; rsnIe[12] = 0xAC; rsnIe[13] = pwSuite;
                rsnIe[14] = 0x01; rsnIe[15] = 0x00;
                rsnIe[16] = 0x00; rsnIe[17] = 0x0F; rsnIe[18] = 0xAC; rsnIe[19] = akmType;
                rsnIe[20] = apHasMfpr ? 0xC0U : 0x80U; rsnIe[21] = 0x00;
                rsnIe[22] = 0x00; rsnIe[23] = 0x00; // PMKID count 0
                rsnIe[24] = 0x00; rsnIe[25] = 0x0F; rsnIe[26] = 0xAC; rsnIe[27] = 0x06; // BIP-CMAC-128
                rsnLen = 28U;
            } else {
                rsnIe[0] = 0x30; rsnIe[1] = 20U;
                rsnIe[2] = 0x01; rsnIe[3] = 0x00; // Version 1
                rsnIe[4] = 0x00; rsnIe[5] = 0x0F; rsnIe[6] = 0xAC; rsnIe[7] = grpSuite;
                rsnIe[8] = 0x01; rsnIe[9] = 0x00; // Pairwise count 1
                rsnIe[10] = 0x00; rsnIe[11] = 0x0F; rsnIe[12] = 0xAC; rsnIe[13] = pwSuite;
                rsnIe[14] = 0x01; rsnIe[15] = 0x00; // AKM count 1
                rsnIe[16] = 0x00; rsnIe[17] = 0x0F; rsnIe[18] = 0xAC; rsnIe[19] = akmType;
                rsnIe[20] = 0x00; rsnIe[21] = 0x00;
                rsnLen = 22U;
            }
        } else if (authAlgo == WDI_AUTH_ALGO_WPA3_SAE) {
            UCHAR grpSuite = (mCipher == WDI_CIPHER_ALGO_TKIP) ? 2U : 4U;
            rsnIe[0] = 0x30; rsnIe[1] = 26U;
            rsnIe[2] = 0x01; rsnIe[3] = 0x00;
            rsnIe[4] = 0x00; rsnIe[5] = 0x0F; rsnIe[6] = 0xAC; rsnIe[7] = grpSuite;
            rsnIe[8] = 0x01; rsnIe[9] = 0x00;
            rsnIe[10] = 0x00; rsnIe[11] = 0x0F; rsnIe[12] = 0xAC; rsnIe[13] = 0x04; // CCMP pairwise
            rsnIe[14] = 0x01; rsnIe[15] = 0x00;
            rsnIe[16] = 0x00; rsnIe[17] = 0x0F; rsnIe[18] = 0xAC; rsnIe[19] = 0x08; // SAE AKM
            rsnIe[20] = apHasMfpr ? 0xC0U : 0x80U; rsnIe[21] = 0x00; // Match AP MFPR vs transition MFPC
            rsnIe[22] = 0x00; rsnIe[23] = 0x00; // PMKID count 0
            rsnIe[24] = 0x00; rsnIe[25] = 0x0F; rsnIe[26] = 0xAC; rsnIe[27] = 0x06; // BIP-CMAC-128
            rsnLen = 28U;
        } else if (authAlgo == WDI_AUTH_ALGO_OWE) {
            UCHAR grpSuite = (mCipher == WDI_CIPHER_ALGO_TKIP) ? 2U : 4U;
            rsnIe[0] = 0x30; rsnIe[1] = 26U;
            rsnIe[2] = 0x01; rsnIe[3] = 0x00;
            rsnIe[4] = 0x00; rsnIe[5] = 0x0F; rsnIe[6] = 0xAC; rsnIe[7] = grpSuite;
            rsnIe[8] = 0x01; rsnIe[9] = 0x00;
            rsnIe[10] = 0x00; rsnIe[11] = 0x0F; rsnIe[12] = 0xAC; rsnIe[13] = 0x04; // CCMP pairwise
            rsnIe[14] = 0x01; rsnIe[15] = 0x00;
            rsnIe[16] = 0x00; rsnIe[17] = 0x0F; rsnIe[18] = 0xAC; rsnIe[19] = 0x12; // OWE AKM (18)
            rsnIe[20] = 0xC0; rsnIe[21] = 0x00; // MFPC + MFPR
            rsnIe[22] = 0x00; rsnIe[23] = 0x00; // PMKID count 0
            rsnIe[24] = 0x00; rsnIe[25] = 0x0F; rsnIe[26] = 0xAC; rsnIe[27] = 0x06; // BIP-CMAC-128
            rsnLen = 28U;
        }
        ctx->LastRsnIeLen = 0;
        ctx->NormOweDhIeLen = 0;
        if (rsnLen > 0) {
            RtlCopyMemory(ctx->LastRsnIe, rsnIe, rsnLen);
            ctx->LastRsnIeLen = rsnLen;
        }
        if (authAlgo == WDI_AUTH_ALGO_OWE) {
            // Clear firmware wpaie and inject RSN IE (Element 48) BEFORE OWE DH IE (Element 255/32)
            // via bsscfg:vndr_ie so AssocReq has exact IEEE 802.11 element ordering and never duplicates RSN IE.
            (VOID)BrcmSetBsscfgData(ctx, "wpaie", NULL, 0);
            BrcmClearAssocReqVndrIes(ctx);
            if (rsnLen > 0) {
                (VOID)BrcmSetAssocReqVndrIeSlot(ctx, 0, rsnIe, rsnLen);
            }
            if (ctx->OweDhIeLen > 0 &&
                BrcmNormalizeOweDhIe(ctx->OweDhIe, ctx->OweDhIeLen, ctx->NormOweDhIe, sizeof(ctx->NormOweDhIe), &ctx->NormOweDhIeLen)) {
                (VOID)BrcmSetAssocReqVndrIeSlot(ctx, 1, ctx->NormOweDhIe, ctx->NormOweDhIeLen);
            }
        } else {
            BrcmClearAssocReqVndrIes(ctx);
            if (rsnLen > 0) {
                (VOID)BrcmSetBsscfgData(ctx, "wpaie", rsnIe, rsnLen);
            } else {
                (VOID)BrcmSetBsscfgData(ctx, "wpaie", NULL, 0);
            }
        }

        ULONG mfpVal = (authAlgo == WDI_AUTH_ALGO_OWE)
                           ? 2UL
                           : ((authAlgo == WDI_AUTH_ALGO_WPA3_SAE)
                                  ? (apHasMfpr ? 2UL : 1UL)
                                  : (ctx->ConnectMfp ? (apHasMfpr ? 2UL : 1UL) : 0UL));
        ULONG infra = 1;
        BrcmSetBsscfgInt(ctx, "wpa_auth", 0UL);
        BrcmBcdcCmd(ctx, BRCMF_C_SET_INFRA, TRUE, &infra, sizeof(infra), NULL);
        BrcmSetBsscfgInt(ctx, "auth", brcmAuth);
        if (brcmAuth < 3UL) {
            BrcmBcdcCmd(ctx, BRCMF_C_SET_AUTH, TRUE, &brcmAuth, sizeof(brcmAuth), NULL);
        }
        BrcmSetBsscfgInt(ctx, "wsec", brcmWsec);
        BrcmBcdcCmd(ctx, BRCMF_C_SET_WSEC, TRUE, &brcmWsec, sizeof(brcmWsec), NULL);
        BrcmSetBsscfgInt(ctx, "mfp", mfpVal);
        (VOID)BrcmSetBsscfgInt(ctx, "extsae_pwe", (authAlgo == WDI_AUTH_ALGO_WPA3_SAE && apHasSaeH2e) ? 2UL : 0UL);
        // Note: CYW43455 7.45.265 firmware lacks WPA3_AUTH_OWE (0x100000) in some internal RSN checks;
        // test 0x100000 first, and trace exact status.
        BrcmSetBsscfgInt(ctx, "wpa_auth", brcmWpaAuth);

        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        if ((ctx->ConnectTargetBssid[0] | ctx->ConnectTargetBssid[1] |
             ctx->ConnectTargetBssid[2] | ctx->ConnectTargetBssid[3] |
             ctx->ConnectTargetBssid[4] | ctx->ConnectTargetBssid[5]) != 0 &&
            ctx->ConnectTriedCount < ARRAYSIZE(ctx->ConnectTriedBssids)) {
            RtlCopyMemory(ctx->ConnectTriedBssids[ctx->ConnectTriedCount], ctx->ConnectTargetBssid, 6);
            ctx->ConnectTriedCount++;
        }
        InterlockedExchange(&ctx->ConnectInProgress, 1);
        if (ctx->ConnectWatchdogTimer != NULL) {
            LONG wdMs = (authAlgo == WDI_AUTH_ALGO_WPA3_SAE) ? BRCM_SAE_WATCHDOG_MS : BRCM_CONNECT_WATCHDOG_MS;
            WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(wdMs));
        }

        NTSTATUS st = STATUS_UNSUCCESSFUL;
        BrcmTraceRec(ctx, 'NNOC', ctx->ConnectChannel, (ULONG)authAlgo, brcmWpaAuth, mfpVal, ctx->ConnectTargetBssid, ctx->ConnectChanspec);
        BOOLEAN haveTargetBssid = (ctx->ConnectTargetBssid[0] | ctx->ConnectTargetBssid[1] |
                                   ctx->ConnectTargetBssid[2] | ctx->ConnectTargetBssid[3] |
                                   ctx->ConnectTargetBssid[4] | ctx->ConnectTargetBssid[5]) != 0;
        if (haveTargetBssid) {
            BRCMF_EXT_JOIN_PARAMS_LE joinReq;
            RtlZeroMemory(&joinReq, sizeof(joinReq));
            joinReq.SsidLe.SsidLen = ctx->ConnectSsidLen;
            if (ctx->ConnectSsidLen > 0) {
                RtlCopyMemory(joinReq.SsidLe.Ssid, ctx->ConnectSsid, ctx->ConnectSsidLen);
            }
            joinReq.ScanLe.ScanType = 0; // Active scan so hidden / OWE-transition SSIDs reply to ProbeReq
            joinReq.ScanLe.HomeTime = -1;
            RtlCopyMemory(joinReq.AssocLe.Bssid, ctx->ConnectTargetBssid, 6);
            ULONG joinLen = FIELD_OFFSET(BRCMF_EXT_JOIN_PARAMS_LE, AssocLe) +
                            FIELD_OFFSET(BRCMF_ASSOC_PARAMS_LE, ChanspecList);
            if (ctx->ConnectChannel != 0) {
                USHORT joinChanspec = (ctx->ConnectChanspec != 0U)
                                          ? ctx->ConnectChanspec
                                          : ((ctx->ConnectChannel <= 14U)
                                                 ? (USHORT)(0x1000U | (ctx->ConnectChannel & 0xFFU))
                                                 : (USHORT)(0xD000U | (ctx->ConnectChannel & 0xFFU)));
                joinReq.AssocLe.ChanspecNum = 1U;
                joinReq.AssocLe.ChanspecList[0] = joinChanspec;
                if (!apHasProbeSsid) {
                    joinReq.ScanLe.ScanType = 0;
                    joinReq.ScanLe.ActiveTime = 420;
                    joinReq.ScanLe.PassiveTime = 420;
                    joinReq.ScanLe.NProbes = 8;
                } else if (ctx->LastRssi < -56L) {
                    joinReq.ScanLe.ScanType = 0;
                    joinReq.ScanLe.ActiveTime = 380;
                    joinReq.ScanLe.PassiveTime = 380;
                    joinReq.ScanLe.NProbes = 6;
                } else {
                    joinReq.ScanLe.ScanType = 0;
                    joinReq.ScanLe.ActiveTime = 160;
                    joinReq.ScanLe.PassiveTime = 160;
                    joinReq.ScanLe.NProbes = 4;
                }
                joinLen += sizeof(USHORT);
            } else {
                joinReq.AssocLe.ChanspecNum = 0U;
                joinReq.ScanLe.ActiveTime = -1;
                joinReq.ScanLe.PassiveTime = -1;
                joinReq.ScanLe.NProbes = -1;
            }
            st = BrcmSetIovarData(ctx, "join", &joinReq, joinLen);
        }
        if (!NT_SUCCESS(st)) {
            BRCMF_SSID_LE ssidReq;
            RtlZeroMemory(&ssidReq, sizeof(ssidReq));
            ssidReq.SsidLen = ctx->ConnectSsidLen;
            if (ctx->ConnectSsidLen > 0) {
                RtlCopyMemory(ssidReq.Ssid, ctx->ConnectSsid, ctx->ConnectSsidLen);
            }
            st = BrcmBcdcCmd(ctx, BRCMF_C_SET_SSID, TRUE, &ssidReq, sizeof(ssidReq), NULL);
        }
        if (!NT_SUCCESS(st)) {
            if (ctx->ConnectWatchdogTimer != NULL) {
                WdfTimerStop(ctx->ConnectWatchdogTimer, FALSE);
            }
            if (InterlockedExchange(&ctx->ConnectInProgress, 0) == 1) {
                BrcmSendAssocAndConnectIndications(ctx, FALSE);
            }
        }
        break;
    }

    case WDI_TASK_DISCONNECT:
        InterlockedExchange(&ctx->OsAssocIndicated, 0);
        ctx->Associated = FALSE;
        BrcmCancelPendingTasks(ctx, TRUE, FALSE, 0);
        BrcmDisassocAndSettle(ctx);
        BrcmClearAssocReqVndrIes(ctx);
        RtlZeroMemory(ctx->ConnectedBssid, 6);
        BrcmFlushDataRings(ctx);
        if (ctx->NetAdapter != NULL) {
            NET_ADAPTER_LINK_STATE linkState;
            NET_ADAPTER_LINK_STATE_INIT(
                &linkState,
                NET_ADAPTER_LINK_SPEED_UNKNOWN,
                MediaConnectStateDisconnected,
                MediaDuplexStateUnknown,
                NetAdapterPauseFunctionTypeUnsupported,
                NetAdapterAutoNegotiationFlagNone
                );
            NetAdapterSetLinkState(ctx->NetAdapter, &linkState);
        }
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        BrcmIndicateEmptyTaskComplete(ctx, WDI_INDICATION_DISCONNECT_COMPLETE, portId, txId, NDIS_STATUS_SUCCESS);
        break;

    case WDI_SET_SAE_AUTH_PARAMS:
    {
        BOOLEAN failConnectOnSaeError = FALSE;
        WDI_SET_SAE_AUTH_PARAMS_COMMAND sc;
        if (tlvIn != NULL && ParseWdiSetSaeAuthParamsToIhv(tlvInLen, tlvIn, &tlvCtx, &sc) == NDIS_STATUS_SUCCESS) {
            if ((sc.SAERequestType == WDI_SAE_REQUEST_TYPE_COMMIT_PARAMS ||
                 sc.SAERequestType == WDI_SAE_REQUEST_TYPE_COMMIT_H2E_PARAMS) &&
                sc.Optional.SAECommitParams_IsPresent) {
                ULONG maxActLen = (sc.SAERequestType == WDI_SAE_REQUEST_TYPE_COMMIT_H2E_PARAMS) ? 254U : 512U;
                ULONG actLen = (sc.SAECommitParams.Optional.AntiCloggingToken_IsPresent &&
                                sc.SAECommitParams.AntiCloggingToken.pElements != NULL &&
                                sc.SAECommitParams.AntiCloggingToken.ElementCount <= maxActLen)
                               ? sc.SAECommitParams.AntiCloggingToken.ElementCount : 0U;
                ULONG scalarLen = (sc.SAECommitParams.Optional.Scalar_IsPresent &&
                                   sc.SAECommitParams.Scalar.pElements != NULL &&
                                   sc.SAECommitParams.Scalar.ElementCount <= 512U)
                                  ? sc.SAECommitParams.Scalar.ElementCount : 0U;
                ULONG elemLen = (sc.SAECommitParams.Optional.Element_IsPresent &&
                                 sc.SAECommitParams.Element.pElements != NULL &&
                                 sc.SAECommitParams.Element.ElementCount <= 512U)
                                ? sc.SAECommitParams.Element.ElementCount : 0U;
                ULONG rejLen = (sc.SAECommitParams.Optional.RejectedGroups_IsPresent &&
                                sc.SAECommitParams.RejectedGroups.pElements != NULL &&
                                sc.SAECommitParams.RejectedGroups.ElementCount <= 254U)
                               ? sc.SAECommitParams.RejectedGroups.ElementCount : 0U;
                ULONG maxBody = 16U + actLen + scalarLen + elemLen + rejLen + 16U;
                PUCHAR body = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, maxBody, BRCM_WIFI_TAG);
                if (body != NULL) {
                    RtlZeroMemory(body, maxBody);
                    ULONG bLen = 0;

                    USHORT saeAlg = 3U;
                    USHORT saeSeq = 1U;
                    USHORT saeStatus = (sc.SAERequestType == WDI_SAE_REQUEST_TYPE_COMMIT_H2E_PARAMS)
                                       ? 126U : sc.SAECommitParams.StatusCode;
                    USHORT group = sc.SAECommitParams.FiniteCyclicGroup;
                    RtlCopyMemory(body + bLen, &saeAlg, 2); bLen += 2;
                    RtlCopyMemory(body + bLen, &saeSeq, 2); bLen += 2;
                    RtlCopyMemory(body + bLen, &saeStatus, 2); bLen += 2;
                    RtlCopyMemory(body + bLen, &group, 2); bLen += 2;

                    if (actLen > 0 && sc.SAERequestType != WDI_SAE_REQUEST_TYPE_COMMIT_H2E_PARAMS) {
                        RtlCopyMemory(body + bLen, sc.SAECommitParams.AntiCloggingToken.pElements, actLen);
                        bLen += actLen;
                    }
                    if (scalarLen > 0) {
                        RtlCopyMemory(body + bLen, sc.SAECommitParams.Scalar.pElements, scalarLen);
                        bLen += scalarLen;
                    }
                    if (elemLen > 0) {
                        RtlCopyMemory(body + bLen, sc.SAECommitParams.Element.pElements, elemLen);
                        bLen += elemLen;
                    }
                    if (actLen > 0 && sc.SAERequestType == WDI_SAE_REQUEST_TYPE_COMMIT_H2E_PARAMS) {
                        body[bLen++] = 255U;
                        body[bLen++] = (UCHAR)(1U + actLen);
                        body[bLen++] = 93U;
                        RtlCopyMemory(body + bLen, sc.SAECommitParams.AntiCloggingToken.pElements, actLen);
                        bLen += actLen;
                    }
                    if (rejLen > 0) {
                        body[bLen++] = 255U;
                        body[bLen++] = (UCHAR)(1U + rejLen);
                        body[bLen++] = 92U;
                        RtlCopyMemory(body + bLen, sc.SAECommitParams.RejectedGroups.pElements, rejLen);
                        bLen += rejLen;
                    }

                    ULONG saeCh = (ctx->ConnectChannel != 0) ? ctx->ConnectChannel : 1U;
                    if (ctx->BssCache != NULL) {
                        WdfWaitLockAcquire(ctx->BssCacheLock, NULL);
                        for (ULONG ci = 0; ci < BRCMF_MAX_BSS_CACHE; ci++) {
                            if (ctx->BssCache[ci].Valid &&
                                RtlCompareMemory(ctx->BssCache[ci].Bssid, sc.BssId.Address, 6) == 6 &&
                                ctx->BssCache[ci].Channel != 0) {
                                saeCh = ctx->BssCache[ci].Channel;
                                break;
                            }
                        }
                        WdfWaitLockRelease(ctx->BssCacheLock);
                    }
                    if (bLen <= sizeof(ctx->LastSaeTxBody)) {
                        RtlCopyMemory(ctx->LastSaeTxBody, body, bLen);
                        ctx->LastSaeTxBodyLen = bLen;
                        ctx->LastSaeTxChannel = saeCh;
                        RtlCopyMemory(ctx->LastSaeTxPeer, sc.BssId.Address, 6);
                        ctx->SaeTxRetries = 0U;
                    }
                    BrcmWaitSaeDwellIdle(ctx);
                    if (ctx->ConnectWatchdogTimer != NULL &&
                        InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1) {
                        WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_SAE_STEP_RETRY_MS));
                    }
                    LONGLONG commitNowMs = (LONGLONG)(KeQueryInterruptTime() / 10000ULL);
                    InterlockedExchange64(&ctx->SaeDwellEndTickMs, commitNowMs + (LONGLONG)BRCM_SAE_COMMIT_DWELL_MS);
                    NTSTATUS mfSt = BrcmSendSaeMgmtFrame(ctx, sc.BssId.Address, saeCh, body, bLen, BRCM_SAE_COMMIT_DWELL_MS);
                    if (!NT_SUCCESS(mfSt)) {
                        InterlockedExchange64(&ctx->SaeDwellEndTickMs, 0LL);
                    }
                    BrcmTraceRec(ctx, 'TEAS', (ULONG)sc.SAERequestType, saeCh, bLen, (ULONG)mfSt, sc.BssId.Address, saeStatus);
                    ExFreePoolWithTag(body, BRCM_WIFI_TAG);
                }
            } else if (sc.SAERequestType == WDI_SAE_REQUEST_TYPE_CONFIRM_PARAMS &&
                       sc.Optional.SAEConfirmParams_IsPresent) {
                ULONG confLen = (sc.SAEConfirmParams.Confirm.pElements != NULL &&
                                 sc.SAEConfirmParams.Confirm.ElementCount <= 512U)
                                ? sc.SAEConfirmParams.Confirm.ElementCount : 0U;
                ULONG maxBody = 12U + confLen;
                PUCHAR body = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, maxBody, BRCM_WIFI_TAG);
                if (body != NULL) {
                    RtlZeroMemory(body, maxBody);
                    ULONG bLen = 0;

                    USHORT saeAlg = 3U;
                    USHORT saeSeq = 2U;
                    USHORT saeStatus = 0U;
                    USHORT sendConf = sc.SAEConfirmParams.SendConfirm;
                    RtlCopyMemory(body + bLen, &saeAlg, 2); bLen += 2;
                    RtlCopyMemory(body + bLen, &saeSeq, 2); bLen += 2;
                    RtlCopyMemory(body + bLen, &saeStatus, 2); bLen += 2;
                    RtlCopyMemory(body + bLen, &sendConf, 2); bLen += 2;
                    if (confLen > 0) {
                        RtlCopyMemory(body + bLen, sc.SAEConfirmParams.Confirm.pElements, confLen);
                        bLen += confLen;
                    }

                    ULONG saeCh = (ctx->ConnectChannel != 0) ? ctx->ConnectChannel : 1U;
                    if (ctx->BssCache != NULL) {
                        WdfWaitLockAcquire(ctx->BssCacheLock, NULL);
                        for (ULONG ci = 0; ci < BRCMF_MAX_BSS_CACHE; ci++) {
                            if (ctx->BssCache[ci].Valid &&
                                RtlCompareMemory(ctx->BssCache[ci].Bssid, sc.BssId.Address, 6) == 6 &&
                                ctx->BssCache[ci].Channel != 0) {
                                saeCh = ctx->BssCache[ci].Channel;
                                break;
                            }
                        }
                        WdfWaitLockRelease(ctx->BssCacheLock);
                    }
                    if (bLen <= sizeof(ctx->LastSaeTxBody)) {
                        RtlCopyMemory(ctx->LastSaeTxBody, body, bLen);
                        ctx->LastSaeTxBodyLen = bLen;
                        ctx->LastSaeTxChannel = saeCh;
                        RtlCopyMemory(ctx->LastSaeTxPeer, sc.BssId.Address, 6);
                        ctx->SaeTxRetries = 0U;
                    }
                    // Wait for Commit's off-channel actframe dwell to finish cleanly (event 190)
                    // before starting Confirm's fresh actframe RX capture window.
                    BrcmWaitSaeDwellIdle(ctx);
                    if (ctx->ConnectWatchdogTimer != NULL &&
                        InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1) {
                        WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_SAE_STEP_RETRY_MS));
                    }
                    LONGLONG confNowMs = (LONGLONG)(KeQueryInterruptTime() / 10000ULL);
                    InterlockedExchange64(&ctx->SaeDwellEndTickMs, confNowMs + (LONGLONG)BRCM_SAE_CONFIRM_DWELL_MS);
                    NTSTATUS mfSt = BrcmSendSaeMgmtFrame(ctx, sc.BssId.Address, saeCh, body, bLen, BRCM_SAE_CONFIRM_DWELL_MS);
                    if (!NT_SUCCESS(mfSt)) {
                        InterlockedExchange64(&ctx->SaeDwellEndTickMs, 0LL);
                    }
                    BrcmTraceRec(ctx, 'TEAS', (ULONG)sc.SAERequestType, saeCh, bLen, (ULONG)mfSt, sc.BssId.Address, sendConf);
                    ExFreePoolWithTag(body, BRCM_WIFI_TAG);
                }
            } else if (sc.SAERequestType == WDI_SAE_REQUEST_TYPE_SUCCESS ||
                       sc.SAERequestType == WDI_SAE_REQUEST_TYPE_FAILURE) {
                ctx->LastSaeTxBodyLen = 0U;
                if (sc.SAERequestType == WDI_SAE_REQUEST_TYPE_SUCCESS) {
                    BrcmWaitSaeDwellIdle(ctx);
                } else {
                    InterlockedExchange64(&ctx->SaeDwellEndTickMs, 0LL);
                }
                BRCMF_AUTH_REQ_STATUS_LE authSt;
                RtlZeroMemory(&authSt, sizeof(authSt));
                authSt.Flags = (sc.SAERequestType == WDI_SAE_REQUEST_TYPE_SUCCESS)
                               ? (USHORT)BRCMF_EXTAUTH_SUCCESS
                               : (USHORT)BRCMF_EXTAUTH_FAIL;
                RtlCopyMemory(authSt.PeerMac, sc.BssId.Address, 6);
                authSt.SsidLen = ctx->ConnectSsidLen;
                if (ctx->ConnectSsidLen > 0) {
                    RtlCopyMemory(authSt.Ssid, ctx->ConnectSsid, ctx->ConnectSsidLen);
                }
                NTSTATUS asSt = BrcmSetBsscfgData(ctx, "auth_status", &authSt, sizeof(authSt));
                if (!NT_SUCCESS(asSt)) {
                    asSt = BrcmSetIovarData(ctx, "ext_auth_status", &authSt, sizeof(authSt));
                }
                BrcmTraceRec(ctx, 'SAES', (ULONG)sc.SAERequestType, authSt.Flags, (ULONG)asSt, ctx->ConnectSsidLen, sc.BssId.Address, 0);
                if (sc.SAERequestType == WDI_SAE_REQUEST_TYPE_SUCCESS) {
                    if (ctx->ConnectWatchdogTimer != NULL &&
                        InterlockedCompareExchange(&ctx->ConnectInProgress, 0, 0) == 1) {
                        WdfTimerStart(ctx->ConnectWatchdogTimer, WDF_REL_TIMEOUT_IN_MS(BRCM_CONNECT_WATCHDOG_MS));
                    }
                } else {
                    if (ctx->ConnectWatchdogTimer != NULL) {
                        WdfTimerStop(ctx->ConnectWatchdogTimer, FALSE);
                    }
                    failConnectOnSaeError = TRUE;
                }
            }
            CleanupParsedWdiSetSaeAuthParamsToIhv(&sc);
        }
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        if (failConnectOnSaeError) {
            BrcmDisassocAndSettle(ctx);
            if (InterlockedExchange(&ctx->ConnectInProgress, 0) == 1) {
                BrcmSendAssocAndConnectIndications(ctx, FALSE);
            }
        }
        break;
    }

    case WDI_SET_ADD_CIPHER_KEYS:
    {
        WDI_SET_ADD_CIPHER_KEYS_PARAMETERS kp;
        if (tlvIn != NULL && ParseWdiSetAddCipherKeysToIhv(tlvInLen, tlvIn, &tlvCtx, &kp) == NDIS_STATUS_SUCCESS) {
            for (UINT32 i = 0; i < kp.SetCipherKey.ElementCount; i++) {
                WDI_SET_ADD_CIPHER_KEYS_CONTAINER& k = kp.SetCipherKey.pElements[i];
                BRCMF_WSEC_KEY_LE fwKey;
                RtlZeroMemory(&fwKey, sizeof(fwKey));
                fwKey.Index = k.CipherKeyID.CipherKeyID;
                BOOLEAN isPairwise = (k.CipherKeyTypeInfo.KeyType == WDI_CIPHER_KEY_TYPE_PAIRWISE_KEY) &&
                                     k.Optional.PeerMacAddress_IsPresent &&
                                     ((k.PeerMacAddress.Address[0] & 0x01U) == 0);
                if (isPairwise) {
                    RtlCopyMemory(fwKey.Ea, k.PeerMacAddress.Address, 6);
                    fwKey.Flags = 0;
                } else if (fwKey.Index < 4U) {
                    fwKey.Flags = 0x02UL; // BRCMF_PRIMARY_KEY for group key
                }
                if (k.Optional.ReceiveSequenceCount_IsPresent) {
                    const UCHAR* rsc = k.ReceiveSequenceCount.ReceiveSequenceCount;
                    fwKey.RxIv.Lo = (USHORT)rsc[0] | ((USHORT)rsc[1] << 8);
                    fwKey.RxIv.Hi = ((ULONG)rsc[2]) | ((ULONG)rsc[3] << 8) |
                                    ((ULONG)rsc[4] << 16) | ((ULONG)rsc[5] << 24);
                    fwKey.IvInitialized = 1U;
                }

                ULONG wsecBit = 0;
                if (k.Optional.CCMPKey_IsPresent && k.CCMPKey.ElementCount <= sizeof(fwKey.Data)) {
                    fwKey.Algo = 4U; // CRYPTO_ALGO_AES_CCM
                    fwKey.Len = k.CCMPKey.ElementCount;
                    RtlCopyMemory(fwKey.Data, k.CCMPKey.pElements, fwKey.Len);
                    wsecBit = 4U;
                } else if (k.Optional.TKIPInfo_IsPresent &&
                           k.TKIPInfo.TKIPKey.ElementCount <= 16U &&
                           k.TKIPInfo.TKIPMIC.ElementCount <= 16U) {
                    fwKey.Algo = 2U; // CRYPTO_ALGO_TKIP
                    RtlCopyMemory(fwKey.Data, k.TKIPInfo.TKIPKey.pElements, k.TKIPInfo.TKIPKey.ElementCount);
                    if (k.TKIPInfo.TKIPMIC.ElementCount >= 16U) {
                        RtlCopyMemory(fwKey.Data + 16, k.TKIPInfo.TKIPMIC.pElements + 8, 8);
                        RtlCopyMemory(fwKey.Data + 24, k.TKIPInfo.TKIPMIC.pElements, 8);
                    }
                    fwKey.Len = k.TKIPInfo.TKIPKey.ElementCount + k.TKIPInfo.TKIPMIC.ElementCount;
                    wsecBit = 2U;
                } else if (k.Optional.WEPKey_IsPresent && k.WEPKey.ElementCount <= sizeof(fwKey.Data)) {
                    fwKey.Algo = (k.WEPKey.ElementCount <= 5U) ? 1U : 3U;
                    fwKey.Len = k.WEPKey.ElementCount;
                    RtlCopyMemory(fwKey.Data, k.WEPKey.pElements, fwKey.Len);
                    wsecBit = 1U;
                } else if (k.Optional.BIPKey_IsPresent && k.BIPKey.ElementCount <= sizeof(fwKey.Data)) {
                    fwKey.Algo = 11U; // CRYPTO_ALGO_BIP
                    fwKey.Len = k.BIPKey.ElementCount;
                    RtlCopyMemory(fwKey.Data, k.BIPKey.pElements, fwKey.Len);
                }

                if (fwKey.Len > 0) {
                    if (isPairwise) {
                        // Flush any queued EAPOL M4 out of TxRing and let D11 MAC transmit it
                        // unencrypted BEFORE installing PTK into CYW43455 hardware.
                        BOOLEAN flushedTx = FALSE;
                        KeSetEvent(&ctx->SdioWakeEvent, IO_NO_INCREMENT, FALSE);
                        for (ULONG fw = 0; fw < 50U; fw++) {
                            ULONG pendingTx = 0;
                            WdfSpinLockAcquire(ctx->TxRingLock);
                            pendingTx = ctx->TxCount;
                            WdfSpinLockRelease(ctx->TxRingLock);
                            if (pendingTx == 0) {
                                break;
                            }
                            flushedTx = TRUE;
                            KeSetEvent(&ctx->SdioWakeEvent, IO_NO_INCREMENT, FALSE);
                            LARGE_INTEGER d;
                            d.QuadPart = -1LL * 10000LL;
                            KeDelayExecutionThread(KernelMode, FALSE, &d);
                        }
                        {
                            LARGE_INTEGER airSettle;
                            airSettle.QuadPart = (flushedTx ? -25LL : -15LL) * 10000LL;
                            KeDelayExecutionThread(KernelMode, FALSE, &airSettle);
                        }
                    }
                    NTSTATUS keySt = BrcmSetIovarData(ctx, "wsec_key", &fwKey, sizeof(fwKey));
                    BrcmTraceRec(ctx, 'YEKW', (ULONG)k.CipherKeyTypeInfo.KeyType, fwKey.Index, fwKey.Algo, (ULONG)keySt, fwKey.Ea, (USHORT)((fwKey.Flags << 8) | (fwKey.Len & 0xFFU)));
                    if (wsecBit != 0) {
                        ULONG curWsec = 0;
                        if (NT_SUCCESS(BrcmBcdcCmd(ctx, BRCMF_C_GET_WSEC, FALSE, &curWsec, sizeof(curWsec), NULL))) {
                            curWsec |= wsecBit;
                            BrcmSetIovarInt(ctx, "wsec", curWsec);
                            BrcmBcdcCmd(ctx, BRCMF_C_SET_WSEC, TRUE, &curWsec, sizeof(curWsec), NULL);
                        }
                    }
                }
            }
            CleanupParsedWdiSetAddCipherKeysToIhv(&kp);
        }
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        break;
    }

    case WDI_SET_DELETE_CIPHER_KEYS:
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        break;

    case WDI_SET_DEFAULT_KEY_ID:
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        break;

    case WDI_ABORT_TASK:
    {
        UINT32 cancelOid = 0;
        UINT32 cancelTxId = 0;
        WDI_TASK_ABORT_PARAMETERS ap;
        if (tlvIn != NULL && ParseWdiAbortTaskToIhv(tlvInLen, tlvIn, &tlvCtx, &ap) == NDIS_STATUS_SUCCESS) {
            cancelOid = ap.CancelParameters.OriginalTaskOID;
            cancelTxId = ap.CancelParameters.OriginalTransactionId;
            CleanupParsedWdiAbortTaskToIhv(&ap);
        }
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        BOOLEAN isConnect = (cancelOid == 0 || cancelOid == OID_WDI_TASK_CONNECT || cancelOid == WDI_TASK_CONNECT ||
                             cancelOid == OID_WDI_TASK_ROAM || cancelOid == WDI_TASK_ROAM);
        BOOLEAN isScan = (cancelOid == 0 || cancelOid == OID_WDI_TASK_SCAN || cancelOid == WDI_TASK_SCAN);
        BrcmCancelPendingTasks(ctx, isConnect, isScan, cancelTxId);
        break;
    }

    case WDI_GET_STATISTICS:
    {
        BrcmRefreshLinkMetricsIfIdle(ctx);
        WDI_GET_STATISTICS_PARAMETERS stats;
        WDI_MAC_STATISTICS_CONTAINER macStats;
        WDI_PHY_STATISTICS_CONTAINER phyStats;
        static const UCHAR broadcastMac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
        if (ctx->Associated) {
            RtlCopyMemory(macStats.MACAddress.Address, ctx->ConnectedBssid, 6);
        } else {
            RtlCopyMemory(macStats.MACAddress.Address, broadcastMac, 6);
        }
        macStats.TransmittedFrameCount = ctx->TxFrames;
        macStats.ReceivedFrameCount = ctx->RxFrames;
        macStats.DecryptSuccessCount = ctx->RxFrames;

        phyStats.PhyType = (ctx->ConnectedChannel > 14U) ? WDI_PHY_TYPE_VHT : WDI_PHY_TYPE_HT;
        phyStats.TransmittedFrameCount = ctx->TxFrames;
        phyStats.ReceivedFrameCount = ctx->RxFrames;
        phyStats.TransmittedFragmentCount = ctx->TxFrames;
        phyStats.ReceivedFragmentCount = ctx->RxFrames;

        stats.PeerMACStatistics.ElementCount = 1;
        stats.PeerMACStatistics.pElements = &macStats;
        stats.PeerMACStatistics.MemoryInternallyAllocated = FALSE;
        stats.PhyStatistics.ElementCount = 1;
        stats.PhyStatistics.pElements = &phyStats;
        stats.PhyStatistics.MemoryInternallyAllocated = FALSE;

        ULONG genLen = 0;
        UINT8* genBuf = NULL;
        if (GenerateWdiGetStatisticsFromIhv(&stats, sizeof(WDI_MESSAGE_HEADER), &tlvCtx, &genLen, &genBuf) == NDIS_STATUS_SUCCESS) {
            completeM3Tlv(genBuf, genLen);
            FreeGenerated(genBuf);
        } else {
            completeM3(STATUS_SUCCESS, NDIS_STATUS_FAILURE, 0);
        }
        break;
    }

    case WDI_GET_AUTO_POWER_SAVE:
    {
        WDI_GET_AUTO_POWER_SAVE_RESULTS aps;
        aps.AutoPowerSaveParameters.EnableAutoPSM = 0U;
        aps.AutoPowerSaveParameters.BeaconInterval = 100U;
        aps.AutoPowerSaveParameters.ListenInterval = 1U;
        aps.AutoPowerSaveParameters.ListenIntervalInDx = 255U;
        ULONG genLen = 0;
        UINT8* genBuf = NULL;
        if (GenerateWdiGetAutoPowerSaveFromIhv(&aps, sizeof(WDI_MESSAGE_HEADER), &tlvCtx, &genLen, &genBuf) == NDIS_STATUS_SUCCESS) {
            completeM3Tlv(genBuf, genLen);
            FreeGenerated(genBuf);
        } else {
            completeM3(STATUS_SUCCESS, NDIS_STATUS_FAILURE, 0);
        }
        break;
    }

    case WDI_GET_BSS_ENTRY_LIST:
        BrcmFlushScanResultsToOs(ctx);
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        break;

    case WDI_SET_OWE_DH_IE:
    {
        WDI_SET_OWE_DH_IE_PARAMETERS owe;
        if (tlvIn != NULL && ParseWdiSetOweDhIeToIhv(tlvInLen, tlvIn, &tlvCtx, &owe) == NDIS_STATUS_SUCCESS) {
            if (owe.OWEDHIE.pElements != NULL &&
                owe.OWEDHIE.ElementCount > 0 &&
                owe.OWEDHIE.ElementCount <= sizeof(ctx->OweDhIe)) {
                ctx->OweDhIeLen = owe.OWEDHIE.ElementCount;
                RtlCopyMemory(ctx->OweDhIe, owe.OWEDHIE.pElements, ctx->OweDhIeLen);
                ULONG w0 = (ctx->OweDhIeLen >= 4U)
                    ? ((ULONG)ctx->OweDhIe[0] | ((ULONG)ctx->OweDhIe[1] << 8) | ((ULONG)ctx->OweDhIe[2] << 16) | ((ULONG)ctx->OweDhIe[3] << 24))
                    : 0UL;
                BrcmTraceRec(ctx, 'IOWE', ctx->OweDhIeLen, w0, 0, 0, NULL, 0);
            } else {
                ctx->OweDhIeLen = 0;
            }
            CleanupParsedWdiSetOweDhIeToIhv(&owe);
        }
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        break;
    }

    case WDI_SET_HOST_DETECT_ERROR:
    case WDI_SET_POWER_STATE:
    case WDI_SET_PRIVACY_EXEMPTION_LIST:
    case WDI_SET_RECEIVE_PACKET_FILTER:
    case WDI_SET_AUTO_POWER_SAVE:
    case WDI_SET_MULTICAST_LIST:
    case WDI_SET_ADAPTER_CONFIGURATION:
    case WDI_SET_OPERATION_MODE:
    case WDI_SET_RECEIVE_COALESCING:
    case WDI_SET_CLEAR_RECEIVE_COALESCING:
    case WDI_SET_NETWORK_LIST_OFFLOAD:
    case WDI_SET_ADD_WOL_PATTERN:
    case WDI_SET_REMOVE_WOL_PATTERN:
    case WDI_SET_ADD_PM_PROTOCOL_OFFLOAD:
    case WDI_SET_REMOVE_PM_PROTOCOL_OFFLOAD:
    case WDI_SET_CONNECTION_QUALITY:
    case WDI_SET_TCP_OFFLOAD_PARAMETERS:
    case WDI_SET_ENCAPSULATION_OFFLOAD:
    case WDI_SET_LOCATION_PRIVACY:
    case WDI_TASK_DELETE_PEER_STATE:
    case WDI_SET_FLUSH_BSS_ENTRY:
    case WDI_SET_END_DWELL_TIME:
    case WDI_SET_FAST_BSS_TRANSITION_PARAMETERS:
    case WDI_SET_NEIGHBOR_REPORT_ENTRIES:
        completeM3(STATUS_SUCCESS, NDIS_STATUS_SUCCESS, 0);
        break;

    default:
        completeM3(STATUS_NOT_SUPPORTED, NDIS_STATUS_NOT_SUPPORTED, 0);
        break;
    }
}

//
// NetAdapterCx 2.1 Datapath Callbacks
//
VOID BrcmEvtQueueStart(_In_ NETPACKETQUEUE PacketQueue)
{
    UNREFERENCED_PARAMETER(PacketQueue);
}

VOID BrcmEvtQueueStop(_In_ NETPACKETQUEUE PacketQueue)
{
    UNREFERENCED_PARAMETER(PacketQueue);
}

VOID BrcmEvtRxQueueStart(_In_ NETPACKETQUEUE PacketQueue)
{
    PBRCM_QUEUE_CONTEXT qctx = BrcmGetQueueContext(PacketQueue);
    if (qctx != NULL && qctx->WifiCtx != NULL) {
        PBRCM_WIFI_DEVICE_CONTEXT ctx = qctx->WifiCtx;
        InterlockedExchange(&ctx->RxQueueActive, 1);
        if (InterlockedCompareExchange(&ctx->OsAssocIndicated, 0, 0) == 1) {
            BOOLEAN hasFrames = FALSE;
            WdfSpinLockAcquire(ctx->RxRingLock);
            hasFrames = (ctx->RxCount > 0);
            WdfSpinLockRelease(ctx->RxRingLock);
            if (hasFrames && InterlockedExchange(&ctx->RxNotifyEnabled, 0) == 1) {
                NetRxQueueNotifyMoreReceivedPacketsAvailable(PacketQueue);
            }
        }
    }
}

VOID BrcmEvtRxQueueStop(_In_ NETPACKETQUEUE PacketQueue)
{
    PBRCM_QUEUE_CONTEXT qctx = BrcmGetQueueContext(PacketQueue);
    if (qctx != NULL && qctx->WifiCtx != NULL) {
        PBRCM_WIFI_DEVICE_CONTEXT ctx = qctx->WifiCtx;
        InterlockedExchange(&ctx->RxQueueActive, 0);
        InterlockedExchange(&ctx->RxNotifyEnabled, 0);
    }
}

VOID BrcmEvtTxQueueCancel(_In_ NETPACKETQUEUE PacketQueue)
{
    PBRCM_QUEUE_CONTEXT qctx = BrcmGetQueueContext(PacketQueue);
    NET_RING_COLLECTION const* rings = qctx->Rings;
    NET_RING* pr = NetRingCollectionGetPacketRing(rings);
    NET_RING* fr = NetRingCollectionGetFragmentRing(rings);
    while (pr->BeginIndex != pr->EndIndex) {
        NET_PACKET* pkt = NetRingGetPacketAtIndex(pr, pr->BeginIndex);
        pkt->Ignore = 1;
        pr->BeginIndex = NetRingIncrementIndex(pr, pr->BeginIndex);
    }
    fr->BeginIndex = fr->EndIndex;
}

VOID BrcmEvtRxQueueCancel(_In_ NETPACKETQUEUE PacketQueue)
{
    PBRCM_QUEUE_CONTEXT qctx = BrcmGetQueueContext(PacketQueue);
    NET_RING_COLLECTION const* rings = qctx->Rings;
    NET_RING* pr = NetRingCollectionGetPacketRing(rings);
    NET_RING* fr = NetRingCollectionGetFragmentRing(rings);
    while (pr->BeginIndex != pr->EndIndex) {
        NET_PACKET* pkt = NetRingGetPacketAtIndex(pr, pr->BeginIndex);
        pkt->Ignore = 1;
        pr->BeginIndex = NetRingIncrementIndex(pr, pr->BeginIndex);
    }
    fr->BeginIndex = fr->EndIndex;
}

_Success_(return > 0)
static ULONG
BrcmGatherTxFragments(
    _In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx,
    _In_ NET_RING* Fr,
    _In_ const NET_PACKET* Pkt,
    _Out_writes_bytes_to_(OutCap, return) PUCHAR OutBuf,
    _In_ ULONG OutCap,
    _Out_ PBOOLEAN OutOverflow
)
{
    ULONG rawLen = 0;
    UINT32 fragIdx = Pkt->FragmentIndex;
    *OutOverflow = FALSE;

    for (UINT16 fi = 0; fi < Pkt->FragmentCount; fi++) {
        NET_FRAGMENT* frag = NetRingGetFragmentAtIndex(Fr, fragIdx);
        ULONG fragBytes = (ULONG)frag->ValidLength;
        if (fragBytes > OutCap || rawLen > OutCap - fragBytes) {
            *OutOverflow = TRUE;
            return 0;
        }
        VOID* va = NetExtensionGetFragmentVirtualAddressOffset(frag, &Ctx->TxVaExt, fragIdx);
        if (fragBytes > 0 && va != NULL) {
            RtlCopyMemory(OutBuf + rawLen, va, (SIZE_T)fragBytes);
            rawLen += fragBytes;
        }
        fragIdx = NetRingIncrementIndex(Fr, fragIdx);
    }
    return rawLen;
}

VOID BrcmEvtTxAdvance(_In_ NETPACKETQUEUE PacketQueue)
{
    PBRCM_QUEUE_CONTEXT qctx = BrcmGetQueueContext(PacketQueue);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = qctx->WifiCtx;
    NET_RING_COLLECTION const* rings = qctx->Rings;
    NET_RING* pr = NetRingCollectionGetPacketRing(rings);
    NET_RING* fr = NetRingCollectionGetFragmentRing(rings);

    PUCHAR linear = ctx->TxAdvanceLinear;
    PUCHAR rawPkt = ctx->TxAdvanceRaw;
    BOOLEAN wakeSdioWorker = FALSE;

    while (pr->BeginIndex != pr->EndIndex) {
        NET_PACKET* pkt = NetRingGetPacketAtIndex(pr, pr->BeginIndex);
        if (!pkt->Ignore && linear != NULL && rawPkt != NULL && pkt->FragmentCount > 0) {
            BOOLEAN overflow = FALSE;
            ULONG rawLen = BrcmGatherTxFragments(ctx, fr, pkt, rawPkt, BRCM_MAX_SDIO_FRAME, &overflow);

            if (!overflow && rawLen >= 24U && rawLen <= BRCM_MAX_SDIO_FRAME) {
                UCHAR fc0 = rawPkt[0];
                UCHAR fc1 = rawPkt[1];
                // WifiCx uses NdisMediumNative802_11: translate 802.11 Data + LLC/SNAP -> 802.3 Ethernet
                if ((fc0 & 0x0CU) == 0x08U && (fc0 & 0x40U) == 0U) {
                    ULONG ds = (ULONG)(fc1 & 0x03U);
                    ULONG macHdrLen = 24U + ((ds == 0x03U) ? 6U : 0U);
                    UCHAR qosTid = 0;
                    if ((fc0 & 0x80U) != 0U) {
                        if (rawLen >= macHdrLen + 2U) {
                            qosTid = rawPkt[macHdrLen] & 0x07U;
                        }
                        macHdrLen += 2U;
                        if ((fc1 & 0x80U) != 0U) {
                            macHdrLen += 4U;
                        }
                    }

                    if (rawLen > macHdrLen) {
                        const UCHAR* da = rawPkt + 4U;
                        const UCHAR* sa = rawPkt + 10U;
                        if (ds == 0x01U) {
                            sa = rawPkt + 10U; // Addr2
                            da = rawPkt + 16U; // Addr3
                        } else if (ds == 0x02U) {
                            da = rawPkt + 4U;  // Addr1
                            sa = rawPkt + 16U; // Addr3
                        } else if (ds == 0x03U) {
                            da = rawPkt + 16U; // Addr3
                            sa = rawPkt + 24U; // Addr4
                        }

                        ULONG bodyOff = macHdrLen;
                        BOOLEAN hasSnapAtBody = (rawLen >= bodyOff + 8U &&
                                                 rawPkt[bodyOff] == 0xAAU &&
                                                 rawPkt[bodyOff + 1U] == 0xAAU &&
                                                 rawPkt[bodyOff + 2U] == 0x03U);
                        if ((fc1 & 0x40U) != 0U && !hasSnapAtBody) {
                            if (rawLen >= bodyOff + 16U &&
                                rawPkt[bodyOff + 8U] == 0xAAU &&
                                rawPkt[bodyOff + 9U] == 0xAAU &&
                                rawPkt[bodyOff + 10U] == 0x03U) {
                                bodyOff += 8U;
                            } else if (rawLen >= bodyOff + 12U &&
                                       rawPkt[bodyOff + 4U] == 0xAAU &&
                                       rawPkt[bodyOff + 5U] == 0xAAU &&
                                       rawPkt[bodyOff + 6U] == 0x03U) {
                                bodyOff += 4U;
                            }
                        }

                        if (rawLen > bodyOff) {
                            const UCHAR* llc = rawPkt + bodyOff;
                            ULONG rem = rawLen - bodyOff;
                            ULONG copyPos = 0;

                            linear[0] = (UCHAR)(BCDC_PROTO_VER << BCDC_FLAG_VER_SHIFT);
                            linear[1] = qosTid;
                            linear[2] = 0;
                            linear[3] = 0;

                            PUCHAR ethOut = linear + BCDC_HEADER_LEN;
                            RtlCopyMemory(ethOut, da, 6);
                            RtlCopyMemory(ethOut + 6U, sa, 6);

                            BOOLEAN isEapol = FALSE;
                            if (rem >= 8U &&
                                llc[0] == 0xAAU && llc[1] == 0xAAU && llc[2] == 0x03U &&
                                llc[3] == 0x00U && llc[4] == 0x00U && (llc[5] == 0x00U || llc[5] == 0xF8U)) {
                                ULONG payLen = rem - 8U;
                                if (BCDC_HEADER_LEN + 14U + payLen <= BRCM_MAX_SDIO_FRAME) {
                                    ethOut[12] = llc[6];
                                    ethOut[13] = llc[7];
                                    isEapol = (llc[6] == 0x88U && llc[7] == 0x8EU);
                                    if (payLen > 0) {
                                        RtlCopyMemory(ethOut + 14U, llc + 8U, payLen);
                                    }
                                    copyPos = BCDC_HEADER_LEN + 14U + payLen;
                                }
                            } else if (BCDC_HEADER_LEN + 14U + rem <= BRCM_MAX_SDIO_FRAME) {
                                ethOut[12] = (UCHAR)((rem >> 8) & 0xFFU);
                                ethOut[13] = (UCHAR)(rem & 0xFFU);
                                RtlCopyMemory(ethOut + 14U, llc, rem);
                                copyPos = BCDC_HEADER_LEN + 14U + rem;
                            }

                            if (copyPos >= BCDC_HEADER_LEN + 14U && copyPos <= BRCM_MAX_SDIO_FRAME) {
                                ULONG txCap = isEapol ? BRCM_TX_RING_CAPACITY : (BRCM_TX_RING_CAPACITY - BRCM_EAPOL_RING_RESERVE);
                                BOOLEAN queued = FALSE;
                                WdfSpinLockAcquire(ctx->TxRingLock);
                                if (ctx->TxRing != NULL && ctx->TxCount < txCap) {
                                    PBRCM_RX_FRAME slot = &ctx->TxRing[ctx->TxTail];
                                    slot->Length = copyPos;
                                    RtlCopyMemory(slot->Data, linear, copyPos);
                                    ctx->TxTail = (ctx->TxTail + 1U) % BRCM_TX_RING_CAPACITY;
                                    ctx->TxCount++;
                                    ctx->TxFrames++;
                                    ctx->TxDataBytes += (copyPos - BCDC_HEADER_LEN);
                                    queued = TRUE;
                                }
                                WdfSpinLockRelease(ctx->TxRingLock);
                                if (!queued) {
                                    ctx->TxRingDrops++;
                                }
                                wakeSdioWorker = TRUE;
                            }
                        }
                    }
                }
            }
        }
        pr->BeginIndex = NetRingIncrementIndex(pr, pr->BeginIndex);
    }

    fr->BeginIndex = fr->EndIndex;
    if (wakeSdioWorker) {
        KeSetEvent(&ctx->SdioWakeEvent, IO_NO_INCREMENT, FALSE);
    }
}

VOID BrcmEvtRxAdvance(_In_ NETPACKETQUEUE PacketQueue)
{
    PBRCM_QUEUE_CONTEXT qctx = BrcmGetQueueContext(PacketQueue);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = qctx->WifiCtx;
    if (InterlockedCompareExchange(&ctx->OsAssocIndicated, 0, 0) == 0) {
        return;
    }
    NET_RING_COLLECTION const* rings = qctx->Rings;
    NET_RING* pr = NetRingCollectionGetPacketRing(rings);
    NET_RING* fr = NetRingCollectionGetFragmentRing(rings);

    while (NetRingGetRangeCount(pr, pr->BeginIndex, pr->EndIndex) > 0 &&
           NetRingGetRangeCount(fr, fr->BeginIndex, fr->EndIndex) > 0) {
        NET_PACKET* pkt = NetRingGetPacketAtIndex(pr, pr->BeginIndex);
        NET_FRAGMENT* frag = NetRingGetFragmentAtIndex(fr, fr->BeginIndex);
        NET_FRAGMENT_VIRTUAL_ADDRESS* fva = NetExtensionGetFragmentVirtualAddress(&ctx->RxVaExt, fr->BeginIndex);

        ULONG copyLen = 0;
        BOOLEAN haveFrame = FALSE;
        BOOLEAN validCopy = FALSE;

        WdfSpinLockAcquire(ctx->RxRingLock);
        if (ctx->RxCount > 0 && ctx->RxRing != NULL) {
            const BRCM_RX_FRAME* slot = &ctx->RxRing[ctx->RxHead];
            copyLen = slot->Length;
            if (copyLen > 0 &&
                copyLen <= sizeof(slot->Data) &&
                frag->Capacity >= copyLen &&
                fva != NULL &&
                fva->VirtualAddress != NULL) {
                RtlCopyMemory((PUCHAR)fva->VirtualAddress, slot->Data, copyLen);
                validCopy = TRUE;
            }
            ctx->RxHead = (ctx->RxHead + 1U) % BRCM_RX_RING_CAPACITY;
            ctx->RxCount--;
            haveFrame = TRUE;
        }
        WdfSpinLockRelease(ctx->RxRingLock);

        if (!haveFrame) {
            break;
        }

        if (validCopy) {
            frag->Offset = 0;
            frag->ValidLength = copyLen;
            pkt->FragmentIndex = fr->BeginIndex;
            pkt->FragmentCount = 1;
            pkt->Ignore = 0;
            RtlZeroMemory(&pkt->Layout, sizeof(pkt->Layout));
            ctx->RxDataBytes += copyLen;

            fr->BeginIndex = NetRingIncrementIndex(fr, fr->BeginIndex);
            pr->BeginIndex = NetRingIncrementIndex(pr, pr->BeginIndex);
        } else {
            // Drop oversized/invalid RX frame rather than wedging the RX ring
            continue;
        }
    }
}

VOID BrcmEvtTxSetNotificationEnabled(
    _In_ NETPACKETQUEUE PacketQueue,
    _In_ BOOLEAN NotificationEnabled
    )
{
    UNREFERENCED_PARAMETER(PacketQueue);
    UNREFERENCED_PARAMETER(NotificationEnabled);
}

VOID BrcmEvtRxSetNotificationEnabled(
    _In_ NETPACKETQUEUE PacketQueue,
    _In_ BOOLEAN NotificationEnabled
    )
{
    PBRCM_QUEUE_CONTEXT qctx = BrcmGetQueueContext(PacketQueue);
    if (qctx != NULL && qctx->WifiCtx != NULL) {
        PBRCM_WIFI_DEVICE_CONTEXT ctx = qctx->WifiCtx;
        InterlockedExchange(&ctx->RxNotifyEnabled, NotificationEnabled ? 1 : 0);
        if (NotificationEnabled &&
            InterlockedCompareExchange(&ctx->RxQueueActive, 0, 0) == 1 &&
            InterlockedCompareExchange(&ctx->OsAssocIndicated, 0, 0) == 1) {
            BOOLEAN hasFrames = FALSE;
            WdfSpinLockAcquire(ctx->RxRingLock);
            hasFrames = (ctx->RxCount > 0);
            WdfSpinLockRelease(ctx->RxRingLock);
            if (hasFrames && InterlockedExchange(&ctx->RxNotifyEnabled, 0) == 1) {
                NetRxQueueNotifyMoreReceivedPacketsAvailable(PacketQueue);
            }
        }
    }
}

NTSTATUS BrcmEvtCreateTxQueue(
    _In_ NETADAPTER Adapter,
    _Inout_ NETTXQUEUE_INIT* TxQueueInit
    )
{
    PBRCM_ADAPTER_CONTEXT actx = BrcmGetAdapterContext(Adapter);
    NET_PACKET_QUEUE_CONFIG qCfg;
    NET_PACKET_QUEUE_CONFIG_INIT(&qCfg, BrcmEvtTxAdvance, BrcmEvtTxSetNotificationEnabled, BrcmEvtTxQueueCancel);
    qCfg.EvtStart = BrcmEvtQueueStart;
    qCfg.EvtStop = BrcmEvtQueueStop;

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, BRCM_QUEUE_CONTEXT);

    NETPACKETQUEUE queue = NULL;
    NTSTATUS status = NetTxQueueCreate(TxQueueInit, &attrs, &qCfg, &queue);
    if (NT_SUCCESS(status)) {
        PBRCM_QUEUE_CONTEXT qctx = BrcmGetQueueContext(queue);
        qctx->WifiCtx = actx->WifiCtx;
        qctx->Rings = NetTxQueueGetRingCollection(queue);
        actx->WifiCtx->TxQueue = queue;

        NET_EXTENSION_QUERY extQuery;
        NET_EXTENSION_QUERY_INIT(&extQuery, NET_FRAGMENT_EXTENSION_VIRTUAL_ADDRESS_NAME, NET_FRAGMENT_EXTENSION_VIRTUAL_ADDRESS_VERSION_1, NetExtensionTypeFragment);
        NetTxQueueGetExtension(queue, &extQuery, &actx->WifiCtx->TxVaExt);
    }
    return status;
}

NTSTATUS BrcmEvtCreateRxQueue(
    _In_ NETADAPTER Adapter,
    _Inout_ NETRXQUEUE_INIT* RxQueueInit
    )
{
    PBRCM_ADAPTER_CONTEXT actx = BrcmGetAdapterContext(Adapter);
    NET_PACKET_QUEUE_CONFIG qCfg;
    NET_PACKET_QUEUE_CONFIG_INIT(&qCfg, BrcmEvtRxAdvance, BrcmEvtRxSetNotificationEnabled, BrcmEvtRxQueueCancel);
    qCfg.EvtStart = BrcmEvtRxQueueStart;
    qCfg.EvtStop = BrcmEvtRxQueueStop;

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, BRCM_QUEUE_CONTEXT);

    NETPACKETQUEUE queue = NULL;
    NTSTATUS status = NetRxQueueCreate(RxQueueInit, &attrs, &qCfg, &queue);
    if (NT_SUCCESS(status)) {
        PBRCM_QUEUE_CONTEXT qctx = BrcmGetQueueContext(queue);
        qctx->WifiCtx = actx->WifiCtx;
        qctx->Rings = NetRxQueueGetRingCollection(queue);
        actx->WifiCtx->RxQueue = queue;

        NET_EXTENSION_QUERY extQuery;
        NET_EXTENSION_QUERY_INIT(&extQuery, NET_FRAGMENT_EXTENSION_VIRTUAL_ADDRESS_NAME, NET_FRAGMENT_EXTENSION_VIRTUAL_ADDRESS_VERSION_1, NetExtensionTypeFragment);
        NetRxQueueGetExtension(queue, &extQuery, &actx->WifiCtx->RxVaExt);
    }
    return status;
}

VOID BrcmEvtSetReceiveFilter(
    _In_ NETADAPTER Adapter,
    _In_ NETRECEIVEFILTER ReceiveFilter
    )
{
    UNREFERENCED_PARAMETER(Adapter);
    UNREFERENCED_PARAMETER(ReceiveFilter);
}

NTSTATUS BrcmEvtCreateAdapter(
    _In_ WDFDEVICE Device,
    _Inout_ NETADAPTER_INIT* AdapterInit
    )
{
    PBRCM_WIFI_DEVICE_CONTEXT ctx = BrcmGetDeviceContext(Device);

    if (WifiAdapterInitGetType(AdapterInit) != WIFI_ADAPTER_EXTENSIBLE_STATION) {
        return STATUS_NOT_SUPPORTED;
    }

    NET_ADAPTER_DATAPATH_CALLBACKS dpCallbacks;
    NET_ADAPTER_DATAPATH_CALLBACKS_INIT(&dpCallbacks, BrcmEvtCreateTxQueue, BrcmEvtCreateRxQueue);
    NetAdapterInitSetDatapathCallbacks(AdapterInit, &dpCallbacks);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, BRCM_ADAPTER_CONTEXT);

    NETADAPTER adapter = NULL;
    NTSTATUS status = NetAdapterCreate(AdapterInit, &attrs, &adapter);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    BrcmGetAdapterContext(adapter)->WifiCtx = ctx;
    ctx->NetAdapter = adapter;

    status = WifiAdapterInitialize(adapter);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    ctx->PortId = (UINT16)WifiAdapterGetPortId(adapter);

    NET_ADAPTER_WAKE_MEDIA_CHANGE_CAPABILITIES wakeMediaCaps;
    NET_ADAPTER_WAKE_MEDIA_CHANGE_CAPABILITIES_INIT(&wakeMediaCaps);
    wakeMediaCaps.MediaConnect = TRUE;
    wakeMediaCaps.MediaDisconnect = TRUE;
    NetAdapterWakeSetMediaChangeCapabilities(adapter, &wakeMediaCaps);

    WIFI_ADAPTER_WAKE_CAPABILITIES wifiWakeCaps;
    WIFI_ADAPTER_WAKE_CAPABILITIES_INIT(&wifiWakeCaps);
    WifiAdapterSetWakeCapabilities(adapter, &wifiWakeCaps);

    NET_ADAPTER_LINK_LAYER_CAPABILITIES linkCaps;
    NET_ADAPTER_LINK_LAYER_CAPABILITIES_INIT(&linkCaps, 433300000ULL, 433300000ULL);
    NetAdapterSetLinkLayerCapabilities(adapter, &linkCaps);
    NetAdapterSetLinkLayerMtuSize(adapter, 1500U);

    NET_ADAPTER_LINK_LAYER_ADDRESS permAddr;
    if ((ctx->MacAddress[0] | ctx->MacAddress[1] | ctx->MacAddress[2] |
         ctx->MacAddress[3] | ctx->MacAddress[4] | ctx->MacAddress[5]) == 0) {
        static const UCHAR fallbackMac[6] = { 0xDA, 0x3A, 0xDD, 0x98, 0x0B, 0xD7 };
        RtlCopyMemory(ctx->MacAddress, fallbackMac, 6);
    }
    NET_ADAPTER_LINK_LAYER_ADDRESS_INIT(&permAddr, 6, ctx->MacAddress);
    NetAdapterSetPermanentLinkLayerAddress(adapter, &permAddr);
    NetAdapterSetCurrentLinkLayerAddress(adapter, &permAddr);

    NET_ADAPTER_TX_CAPABILITIES txCaps;
    NET_ADAPTER_RX_CAPABILITIES rxCaps;
    NET_ADAPTER_TX_CAPABILITIES_INIT(&txCaps, 1UL);
    txCaps.FragmentRingNumberOfElementsHint = 1024U;
    NET_ADAPTER_RX_CAPABILITIES_INIT_SYSTEM_MANAGED(&rxCaps, BRCM_MAX_SDIO_FRAME, 1UL);
    rxCaps.FragmentRingNumberOfElementsHint = 1024U;
    NetAdapterSetDataPathCapabilities(adapter, &txCaps, &rxCaps);

    NET_ADAPTER_RECEIVE_FILTER_CAPABILITIES rxFilterCaps;
    NET_ADAPTER_RECEIVE_FILTER_CAPABILITIES_INIT(&rxFilterCaps, BrcmEvtSetReceiveFilter);
    rxFilterCaps.SupportedPacketFilters =
        NetPacketFilterFlagDirected |
        NetPacketFilterFlagMulticast |
        NetPacketFilterFlagAllMulticast |
        NetPacketFilterFlagBroadcast |
        NetPacketFilterFlagPromiscuous;
    rxFilterCaps.MaximumMulticastAddresses = 32;
    NetAdapterSetReceiveFilterCapabilities(adapter, &rxFilterCaps);

    return NetAdapterStart(adapter);
}

//
// Control Device IOCTL Handler (\\.\BrcmFmacWifi)
//
VOID BrcmEvtControlIoDeviceControl(
    _In_ WDFQUEUE Queue,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ size_t InputBufferLength,
    _In_ ULONG IoControlCode
    )
{
    UNREFERENCED_PARAMETER(InputBufferLength);
    WDFDEVICE ctlDev = WdfIoQueueGetDevice(Queue);
    PBRCM_CONTROL_CONTEXT cctx = BrcmGetControlContext(ctlDev);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = (cctx != NULL) ? cctx->WifiCtx : NULL;

    if (IoControlCode == IOCTL_BRCMFMAC_WIFI_GET_DIAG && ctx != NULL) {
        if (OutputBufferLength < sizeof(BRCMFMAC_WIFI_DIAG)) {
            WdfRequestComplete(Request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        BrcmRefreshLinkMetricsIfIdle(ctx);
        PBRCMFMAC_WIFI_DIAG diag = NULL;
        NTSTATUS st = WdfRequestRetrieveOutputBuffer(Request, sizeof(*diag), (PVOID*)&diag, NULL);
        if (!NT_SUCCESS(st)) {
            WdfRequestComplete(Request, st);
            return;
        }
        RtlZeroMemory(diag, sizeof(*diag));
        diag->RadioUp = ctx->RadioUp ? 1U : 0U;
        diag->ClmLoaded = ctx->ClmLoaded ? 1U : 0U;
        diag->ClmBytes = ctx->ClmBytes;
        diag->SdpcmVersion = 4U;
        diag->TxSeq = ctx->TxSeq;
        diag->TxMax = ctx->MaxSeq;
        diag->RxSeq = ctx->RxSeq;
        diag->BcdcCtrlSent = ctx->BcdcCtrlSent;
        diag->RxEvents = ctx->RxEvents;
        diag->ScanCount = ctx->ScanCount;
        diag->LastScanBssCount = ctx->LastScanBssCount;
        diag->Connected = ctx->Associated ? 1U : 0U;
        diag->ConnectedChannel = ctx->ConnectedChannel;
        diag->ConnectedRssi = ctx->LastRssi;
        diag->LastWdiMessageId = ctx->LastWdiMessageId;
        diag->WdiCommandsHandled = ctx->WdiCommandsHandled;
        diag->TxDataPackets = ctx->TxFrames;
        diag->RxDataPackets = ctx->RxFrames;
        diag->TxDataBytes = ctx->TxDataBytes;
        diag->RxDataBytes = ctx->RxDataBytes;
        RtlCopyMemory(diag->MacAddress, ctx->MacAddress, 6);
        RtlCopyMemory(diag->ConnectedBssid, ctx->ConnectedBssid, 6);
        RtlCopyMemory(diag->FirmwareVer, ctx->FwVersion, sizeof(diag->FirmwareVer) - 1);
        BrcmTraceRec(
            ctx,
            'PERF',
            ctx->RxGlomFrames,
            ctx->RxGlomSubframes,
            (ctx->RxGlomErrors & 0xFFFFU) | ((ctx->RxSubErrors & 0xFFFFU) << 16),
            (ctx->TxRingDrops & 0xFFFFU) | ((ctx->RxRingDrops & 0xFFFFU) << 16),
            NULL,
            (USHORT)ctx->LinkSpeedMbps
            );
        WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS, sizeof(*diag));
        return;
    }

    if (IoControlCode == IOCTL_BRCMFMAC_WIFI_GET_TRACE && ctx != NULL) {
        if (OutputBufferLength < sizeof(BRCM_TRACE_REC)) {
            WdfRequestComplete(Request, STATUS_BUFFER_TOO_SMALL);
            return;
        }
        PUCHAR outBuf = NULL;
        size_t actualLen = 0;
        NTSTATUS st = WdfRequestRetrieveOutputBuffer(Request, sizeof(BRCM_TRACE_REC), (PVOID*)&outBuf, &actualLen);
        if (!NT_SUCCESS(st) || outBuf == NULL) {
            WdfRequestComplete(Request, st);
            return;
        }
        WdfSpinLockAcquire(ctx->EventQueueLock);
        ULONG availRecs = (ctx->TraceTotalWritten < BRCM_TRACE_REC_CAP) ? ctx->TraceTotalWritten : BRCM_TRACE_REC_CAP;
        ULONG maxOutRecs = (ULONG)(actualLen / sizeof(BRCM_TRACE_REC));
        ULONG copyRecs = (availRecs < maxOutRecs) ? availRecs : maxOutRecs;
        ULONG startIdx = (ctx->TraceTotalWritten < BRCM_TRACE_REC_CAP)
                             ? 0U
                             : ((ctx->TraceWriteIdx + BRCM_TRACE_REC_CAP - copyRecs) % BRCM_TRACE_REC_CAP);
        PBRCM_TRACE_REC dst = (PBRCM_TRACE_REC)outBuf;
        for (ULONG i = 0; i < copyRecs && ((size_t)(i + 1U) * sizeof(BRCM_TRACE_REC)) <= actualLen; i++) {
            dst[i] = ctx->TraceRecs[(startIdx + i) % BRCM_TRACE_REC_CAP];
        }
        WdfSpinLockRelease(ctx->EventQueueLock);
        WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS, copyRecs * sizeof(BRCM_TRACE_REC));
        return;
    }

    WdfRequestComplete(Request, STATUS_INVALID_DEVICE_REQUEST);
}

static NTSTATUS BrcmCreateControlDevice(
    _In_ WDFDRIVER Driver,
    _In_ PBRCM_WIFI_DEVICE_CONTEXT WifiCtx
    )
{
    UNICODE_STRING sddl;
    RtlInitUnicodeString(&sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)");
    PWDFDEVICE_INIT ctlInit = WdfControlDeviceInitAllocate(Driver, &sddl);
    if (ctlInit == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    UNICODE_STRING ntName;
    RtlInitUnicodeString(&ntName, BRCMFMAC_WIFI_CTL_DEVICE_NAME);
    NTSTATUS status = WdfDeviceInitAssignName(ctlInit, &ntName);
    if (!NT_SUCCESS(status)) {
        WdfDeviceInitFree(ctlInit);
        return status;
    }

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, BRCM_CONTROL_CONTEXT);
    WDFDEVICE ctlDev = NULL;
    status = WdfDeviceCreate(&ctlInit, &attrs, &ctlDev);
    if (!NT_SUCCESS(status)) {
        if (ctlInit != NULL) {
            WdfDeviceInitFree(ctlInit);
        }
        return status;
    }

    BrcmGetControlContext(ctlDev)->WifiCtx = WifiCtx;
    WifiCtx->ControlDevice = ctlDev;

    UNICODE_STRING symName;
    RtlInitUnicodeString(&symName, BRCMFMAC_WIFI_SYMLINK_KERNEL);
    status = WdfDeviceCreateSymbolicLink(ctlDev, &symName);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        WifiCtx->ControlDevice = NULL;
        return status;
    }

    WDF_IO_QUEUE_CONFIG qCfg;
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qCfg, WdfIoQueueDispatchSequential);
    qCfg.EvtIoDeviceControl = BrcmEvtControlIoDeviceControl;
    WDFQUEUE ctlQueue = NULL;
    status = WdfIoQueueCreate(ctlDev, &qCfg, WDF_NO_OBJECT_ATTRIBUTES, &ctlQueue);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(ctlDev);
        WifiCtx->ControlDevice = NULL;
        return status;
    }
    WifiCtx->ControlQueue = ctlQueue;

    WdfControlFinishInitializing(ctlDev);
    return STATUS_SUCCESS;
}

//
// Capabilities Registration with WifiCx
//
static NTSTATUS BrcmRegisterWifiCapabilities(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    WIFI_DEVICE_CAPABILITIES devCaps;
    WIFI_DEVICE_CAPABILITIES_INIT(&devCaps);
    devCaps.HardwareRadioState = TRUE;
    devCaps.SoftwareRadioState = TRUE;
    devCaps.NumRxStreams = 1;
    devCaps.NumTxStreams = 1;
    devCaps.BluetoothCoexistenceSupport = WDI_BLUETOOTH_COEXISTENCE_PERFORMANCE_MAINTAINED;
    devCaps.SupportsNonWdiOidRequests = FALSE;
    devCaps.SAEAuthenticationSupported = TRUE;
    SIZE_T fwLen = strlen(Ctx->FwVersion);
    if (fwLen > 0) {
        SIZE_T maxSrc = sizeof(Ctx->FwVersion) - 1U;
        SIZE_T maxDst = sizeof(devCaps.FirmwareVersion) - 1U;
        SIZE_T limit = (maxSrc < maxDst) ? maxSrc : maxDst;
        SIZE_T copyLen = (fwLen < limit) ? fwLen : limit;
        RtlCopyMemory(devCaps.FirmwareVersion, Ctx->FwVersion, copyLen);
        devCaps.FirmwareVersion[copyLen] = '\0';
    } else {
        RtlCopyMemory(devCaps.FirmwareVersion, "CYW43455-RasPutWin", 19);
    }

    NTSTATUS status = WifiDeviceSetDeviceCapabilities(Ctx->Device, &devCaps);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    static DOT11_AUTH_CIPHER_PAIR authCipherPairs[] = {
        { DOT11_AUTH_ALGO_80211_OPEN,       DOT11_CIPHER_ALGO_NONE },
        { DOT11_AUTH_ALGO_80211_OPEN,       DOT11_CIPHER_ALGO_WEP40 },
        { DOT11_AUTH_ALGO_80211_OPEN,       DOT11_CIPHER_ALGO_WEP104 },
        { DOT11_AUTH_ALGO_80211_OPEN,       DOT11_CIPHER_ALGO_WEP },
        { DOT11_AUTH_ALGO_80211_SHARED_KEY, DOT11_CIPHER_ALGO_WEP40 },
        { DOT11_AUTH_ALGO_80211_SHARED_KEY, DOT11_CIPHER_ALGO_WEP104 },
        { DOT11_AUTH_ALGO_80211_SHARED_KEY, DOT11_CIPHER_ALGO_WEP },
        { DOT11_AUTH_ALGO_WPA,              DOT11_CIPHER_ALGO_TKIP },
        { DOT11_AUTH_ALGO_WPA,              DOT11_CIPHER_ALGO_CCMP },
        { DOT11_AUTH_ALGO_WPA_PSK,          DOT11_CIPHER_ALGO_TKIP },
        { DOT11_AUTH_ALGO_WPA_PSK,          DOT11_CIPHER_ALGO_CCMP },
        { DOT11_AUTH_ALGO_RSNA,             DOT11_CIPHER_ALGO_TKIP },
        { DOT11_AUTH_ALGO_RSNA,             DOT11_CIPHER_ALGO_CCMP },
        { DOT11_AUTH_ALGO_RSNA_PSK,         DOT11_CIPHER_ALGO_TKIP },
        { DOT11_AUTH_ALGO_RSNA_PSK,         DOT11_CIPHER_ALGO_CCMP },
        { DOT11_AUTH_ALGO_WPA3_SAE,         DOT11_CIPHER_ALGO_CCMP },
        { DOT11_AUTH_ALGO_OWE,              DOT11_CIPHER_ALGO_CCMP },
    };
    static DOT11_AUTH_CIPHER_PAIR mgmtCipherPairs[] = {
        { DOT11_AUTH_ALGO_RSNA,             DOT11_CIPHER_ALGO_BIP },
        { DOT11_AUTH_ALGO_RSNA_PSK,         DOT11_CIPHER_ALGO_BIP },
        { DOT11_AUTH_ALGO_WPA3_SAE,         DOT11_CIPHER_ALGO_BIP },
        { DOT11_AUTH_ALGO_OWE,              DOT11_CIPHER_ALGO_BIP },
    };

    WIFI_STATION_CAPABILITIES staCaps;
    WIFI_STATION_CAPABILITIES_INIT(&staCaps);
    staCaps.ScanSSIDListSize = 16;
    staCaps.DesiredSSIDListSize = 1;
    staCaps.PrivacyExemptionListSize = 16;
    staCaps.KeyMappingTableSize = 32;
    staCaps.DefaultKeyTableSize = 4;
    staCaps.WEPKeyValueMaxLength = 13;
    staCaps.MaxNumPerSTA = 4;
    staCaps.SupportedQOSFlags = 0;
    staCaps.MFPCapable = 1;
    staCaps.BSSListCachemanagement = FALSE;
    staCaps.ConnectBSSSelectionOverride = FALSE;
    staCaps.NumSupportedUnicastAlgorithms = ARRAYSIZE(authCipherPairs);
    staCaps.UnicastAlgorithmsList = authCipherPairs;
    staCaps.NumSupportedMulticastDataAlgorithms = ARRAYSIZE(authCipherPairs);
    staCaps.MulticastDataAlgorithmsList = authCipherPairs;
    staCaps.NumSupportedMulticastMgmtAlgorithms = ARRAYSIZE(mgmtCipherPairs);
    staCaps.MulticastMgmtAlgorithmsList = mgmtCipherPairs;
    // Leave AkmsList unset (0 / NULL) so Windows 11 26H2 negotiates CCMP from authCipherPairs
    // instead of preferring GCMP-128 via RSNA AKM list overrides.
    staCaps.NumAkmsSupported = 0;
    staCaps.AkmsList = NULL;

    status = WifiDeviceSetStationCapabilities(Ctx->Device, &staCaps);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    static WDI_PHY_TYPE phyTypes24[] = { WDI_PHY_TYPE_HRDSSS, WDI_PHY_TYPE_ERP, WDI_PHY_TYPE_HT };
    static WDI_PHY_TYPE phyTypes5[]  = { WDI_PHY_TYPE_OFDM, WDI_PHY_TYPE_HT, WDI_PHY_TYPE_VHT };
    static UINT32 chWidths[] = { 20, 40, 80 };
    static WDI_CHANNEL_MAPPING_ENTRY ch24[] = {
        {1, 2412}, {2, 2417}, {3, 2422}, {4, 2427}, {5, 2432}, {6, 2437}, {7, 2442},
        {8, 2447}, {9, 2452}, {10, 2457}, {11, 2462}, {12, 2467}, {13, 2472}
    };
    static WDI_CHANNEL_MAPPING_ENTRY ch5[] = {
        {36, 5180}, {40, 5200}, {44, 5220}, {48, 5240},
        {52, 5260}, {56, 5280}, {60, 5300}, {64, 5320},
        {100, 5500}, {104, 5520}, {108, 5540}, {112, 5560},
        {116, 5580}, {120, 5600}, {124, 5620}, {128, 5640},
        {132, 5660}, {136, 5680}, {140, 5700}, {144, 5720},
        {149, 5745}, {153, 5765}, {157, 5785}, {161, 5805}, {165, 5825}
    };

    WIFI_BAND_INFO bands[2];
    RtlZeroMemory(bands, sizeof(bands));
    bands[0].BandID = WDI_BAND_ID_2400;
    bands[0].BandState = TRUE;
    bands[0].NumValidPhyTypes = ARRAYSIZE(phyTypes24);
    bands[0].ValidPhyTypeList = phyTypes24;
    bands[0].NumValidChannelTypes = ARRAYSIZE(ch24);
    bands[0].ValidChannelTypes = ch24;
    bands[0].NumChannelWidths = 2;
    bands[0].ChannelWidthList = chWidths;

    bands[1].BandID = WDI_BAND_ID_5000;
    bands[1].BandState = TRUE;
    bands[1].NumValidPhyTypes = ARRAYSIZE(phyTypes5);
    bands[1].ValidPhyTypeList = phyTypes5;
    bands[1].NumValidChannelTypes = ARRAYSIZE(ch5);
    bands[1].ValidChannelTypes = ch5;
    bands[1].NumChannelWidths = 3;
    bands[1].ChannelWidthList = chWidths;

    WIFI_BAND_CAPABILITIES bandCaps;
    WIFI_BAND_CAPABILITIES_INIT(&bandCaps);
    if (Ctx->BandPreference == 3U) {
        // 5 GHz only
        bandCaps.NumBands = 1;
        bandCaps.BandInfoList = &bands[1];
    } else if (Ctx->BandPreference == 4U) {
        // 2.4 GHz only
        bandCaps.NumBands = 1;
        bandCaps.BandInfoList = &bands[0];
    } else {
        bandCaps.NumBands = 2;
        bandCaps.BandInfoList = bands;
    }
    status = WifiDeviceSetBandCapabilities(Ctx->Device, &bandCaps);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    static const UINT16 dsssRates[] = { 2, 4, 11, 22 };
    static const UINT16 ofdmRates[] = { 12, 18, 24, 36, 48, 72, 96, 108 };

    WIFI_PHY_INFO phys[5];
    RtlZeroMemory(phys, sizeof(phys));
    phys[0].PhyType = WDI_PHY_TYPE_HRDSSS;
    phys[0].NumberDataRateEntries = ARRAYSIZE(dsssRates);
    for (SIZE_T i = 0; i < ARRAYSIZE(dsssRates); i++) {
        phys[0].DataRateList[i].DataRateFlag = WDI_DATA_RATE_TX_RATE | WDI_DATA_RATE_RX_RATE;
        phys[0].DataRateList[i].DataRateValue = dsssRates[i];
    }

    const WDI_PHY_TYPE ofdmPhyIds[4] = { WDI_PHY_TYPE_ERP, WDI_PHY_TYPE_OFDM, WDI_PHY_TYPE_HT, WDI_PHY_TYPE_VHT };
    for (ULONG p = 0; p < 4; p++) {
        phys[1 + p].PhyType = ofdmPhyIds[p];
        phys[1 + p].NumberDataRateEntries = ARRAYSIZE(ofdmRates);
        for (SIZE_T i = 0; i < ARRAYSIZE(ofdmRates); i++) {
            phys[1 + p].DataRateList[i].DataRateFlag = WDI_DATA_RATE_TX_RATE | WDI_DATA_RATE_RX_RATE;
            phys[1 + p].DataRateList[i].DataRateValue = ofdmRates[i];
        }
    }

    WIFI_PHY_CAPABILITIES phyCaps;
    WIFI_PHY_CAPABILITIES_INIT(&phyCaps);
    phyCaps.NumPhyTypes = ARRAYSIZE(phys);
    phyCaps.PhyInfoList = phys;
    return WifiDeviceSetPhyCapabilities(Ctx->Device, &phyCaps);
}

//
// Adapter Registry Settings & PnP Lifecycle
//
static ULONG BrcmQueryRegUlongOrSz(_In_ WDFKEY Key, _In_z_ PCWSTR Name, _In_ ULONG DefaultVal)
{
    UNICODE_STRING valName;
    RtlInitUnicodeString(&valName, Name);

    UCHAR raw[64];
    RtlZeroMemory(raw, sizeof(raw));
    ULONG queriedLen = 0;
    ULONG valType = 0;
    NTSTATUS st = WdfRegistryQueryValue(Key, &valName, sizeof(raw) - sizeof(WCHAR), raw, &queriedLen, &valType);
    if (!NT_SUCCESS(st)) {
        return DefaultVal;
    }
    if (valType == REG_DWORD && queriedLen == sizeof(ULONG)) {
        return *(const ULONG*)raw;
    }
    if (valType == REG_SZ && queriedLen >= sizeof(WCHAR)) {
        const WCHAR* ws = (const WCHAR*)raw;
        ULONG val = 0;
        BOOLEAN any = FALSE;
        for (ULONG i = 0; i < (queriedLen / sizeof(WCHAR)) && ws[i] != L'\0'; i++) {
            if (ws[i] >= L'0' && ws[i] <= L'9') {
                val = val * 10U + (ULONG)(ws[i] - L'0');
                any = TRUE;
            } else {
                break;
            }
        }
        return any ? val : DefaultVal;
    }
    return DefaultVal;
}

static VOID BrcmReadAdapterRegistrySettings(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    Ctx->BandPreference = 0;
    Ctx->PowerSaveMode = 0;
    Ctx->RoamTriggerOpt = 0;
    Ctx->RxGlomOpt = 1;
    Ctx->HasMacOverride = FALSE;

    WDFKEY hKey = NULL;
    NTSTATUS st = WdfDeviceOpenRegistryKey(Ctx->Device, PLUGPLAY_REGKEY_DRIVER, KEY_READ, WDF_NO_OBJECT_ATTRIBUTES, &hKey);
    if (!NT_SUCCESS(st) || hKey == NULL) {
        return;
    }

    ULONG band = BrcmQueryRegUlongOrSz(hKey, L"BandPreference", 0);
    if (band <= 4U) {
        Ctx->BandPreference = band;
    }
    ULONG psm = BrcmQueryRegUlongOrSz(hKey, L"PowerSaveMode", 0);
    if (psm <= 1U) {
        Ctx->PowerSaveMode = psm;
    }
    ULONG roam = BrcmQueryRegUlongOrSz(hKey, L"RoamTrigger", 0);
    if (roam <= 3U) {
        Ctx->RoamTriggerOpt = roam;
    }
    ULONG rxGlom = BrcmQueryRegUlongOrSz(hKey, L"RxGlom", 1);
    if (rxGlom <= 1U) {
        Ctx->RxGlomOpt = rxGlom;
    }

    UNICODE_STRING netAddrName;
    RtlInitUnicodeString(&netAddrName, L"NetworkAddress");
    WCHAR macStr[32];
    RtlZeroMemory(macStr, sizeof(macStr));
    ULONG macLen = 0;
    ULONG macType = 0;
    if (NT_SUCCESS(WdfRegistryQueryValue(hKey, &netAddrName, sizeof(macStr) - sizeof(WCHAR), macStr, &macLen, &macType)) &&
        macType == REG_SZ) {
        UCHAR parsed[6];
        RtlZeroMemory(parsed, sizeof(parsed));
        ULONG nibbles = 0;
        BOOLEAN bad = FALSE;
        for (ULONG i = 0; i < ARRAYSIZE(macStr) && macStr[i] != L'\0'; i++) {
            WCHAR ch = macStr[i];
            if (ch == L'-' || ch == L':' || ch == L' ') {
                continue;
            }
            UCHAR hex = 0;
            if (ch >= L'0' && ch <= L'9') {
                hex = (UCHAR)(ch - L'0');
            } else if (ch >= L'a' && ch <= L'f') {
                hex = (UCHAR)(10 + (ch - L'a'));
            } else if (ch >= L'A' && ch <= L'F') {
                hex = (UCHAR)(10 + (ch - L'A'));
            } else {
                bad = TRUE;
                break;
            }
            if (nibbles >= 12U) {
                bad = TRUE;
                break;
            }
            if ((nibbles & 1U) == 0U) {
                parsed[nibbles >> 1] = (UCHAR)(hex << 4);
            } else {
                parsed[nibbles >> 1] |= hex;
            }
            nibbles++;
        }
        if (!bad && nibbles == 12U && (parsed[0] & 0x01U) == 0U &&
            (parsed[0] | parsed[1] | parsed[2] | parsed[3] | parsed[4] | parsed[5]) != 0U) {
            RtlCopyMemory(Ctx->MacOverride, parsed, 6);
            Ctx->HasMacOverride = TRUE;
        }
    }

    WdfRegistryClose(hKey);
}

NTSTATUS BrcmFn1InterfaceNotification(
    _In_ PVOID NotificationStructure,
    _Inout_opt_ PVOID Context
    )
{
    PDEVICE_INTERFACE_CHANGE_NOTIFICATION notif = (PDEVICE_INTERFACE_CHANGE_NOTIFICATION)NotificationStructure;
    PBRCM_WIFI_DEVICE_CONTEXT ctx = (PBRCM_WIFI_DEVICE_CONTEXT)Context;

    if (notif == NULL || ctx == NULL || !IsEqualGUID(notif->Event, GUID_DEVICE_INTERFACE_ARRIVAL)) {
        return STATUS_SUCCESS;
    }

    if (notif->SymbolicLinkName != NULL && notif->SymbolicLinkName->Buffer != NULL) {
        USHORT copyBytes = notif->SymbolicLinkName->Length;
        if (copyBytes >= sizeof(ctx->Fn1SymLinkBuf)) {
            copyBytes = sizeof(ctx->Fn1SymLinkBuf) - sizeof(WCHAR);
        }
        RtlCopyMemory(ctx->Fn1SymLinkBuf, notif->SymbolicLinkName->Buffer, copyBytes);
        ctx->Fn1SymLinkBuf[copyBytes / sizeof(WCHAR)] = L'\0';
        KeSetEvent(&ctx->Fn1ReadyEvent, IO_NO_INCREMENT, FALSE);
    }

    return STATUS_SUCCESS;
}

static VOID BrcmTeardownFn2Hardware(_In_ PBRCM_WIFI_DEVICE_CONTEXT ctx, _In_ BOOLEAN SendDown);
static NTSTATUS BrcmBringUpFn2Hardware(_In_ PBRCM_WIFI_DEVICE_CONTEXT ctx);

static EVT_WDF_IO_TARGET_QUERY_REMOVE BrcmEvtFn1QueryRemove;
static EVT_WDF_IO_TARGET_REMOVE_CANCELED BrcmEvtFn1RemoveCanceled;
static EVT_WDF_IO_TARGET_REMOVE_COMPLETE BrcmEvtFn1RemoveComplete;

static NTSTATUS BrcmEvtFn1QueryRemove(_In_ WDFIOTARGET IoTarget)
{
    PBRCM_FN1_TARGET_CONTEXT tctx = BrcmGetFn1TargetContext(IoTarget);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = (tctx != NULL) ? tctx->WifiCtx : NULL;
    if (ctx != NULL) {
        BrcmTeardownFn2Hardware(ctx, TRUE);
        ctx->Fn1Connected = FALSE;
        RtlZeroMemory(&ctx->Fn1Bus, sizeof(ctx->Fn1Bus));
    }
    WdfIoTargetCloseForQueryRemove(IoTarget);
    return STATUS_SUCCESS;
}

static VOID BrcmEvtFn1RemoveCanceled(_In_ WDFIOTARGET IoTarget)
{
    PBRCM_FN1_TARGET_CONTEXT tctx = BrcmGetFn1TargetContext(IoTarget);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = (tctx != NULL) ? tctx->WifiCtx : NULL;
    WDF_IO_TARGET_OPEN_PARAMS reopenParams;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_REOPEN(&reopenParams);
    if (NT_SUCCESS(WdfIoTargetOpen(IoTarget, &reopenParams)) && ctx != NULL) {
        WDF_MEMORY_DESCRIPTOR outDesc;
        ULONG_PTR bytesRet = 0;
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, &ctx->Fn1Bus, sizeof(ctx->Fn1Bus));
        NTSTATUS st = WdfIoTargetSendIoctlSynchronously(
            IoTarget,
            NULL,
            IOCTL_BRCMFMAC_SDIO_QUERY_BUS_IF,
            NULL,
            &outDesc,
            NULL,
            &bytesRet
            );
        if (NT_SUCCESS(st) && ctx->Fn1Bus.Context != NULL) {
            ctx->Fn1Connected = TRUE;
            (VOID)BrcmBringUpFn2Hardware(ctx);
        }
    }
}

static VOID BrcmEvtFn1RemoveComplete(_In_ WDFIOTARGET IoTarget)
{
    PBRCM_FN1_TARGET_CONTEXT tctx = BrcmGetFn1TargetContext(IoTarget);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = (tctx != NULL) ? tctx->WifiCtx : NULL;
    if (ctx != NULL) {
        BrcmTeardownFn2Hardware(ctx, FALSE);
        ctx->Fn1Connected = FALSE;
        RtlZeroMemory(&ctx->Fn1Bus, sizeof(ctx->Fn1Bus));
    }
    WdfIoTargetClose(IoTarget);
}

static NTSTATUS BrcmConnectFn1(_In_ PBRCM_WIFI_DEVICE_CONTEXT Ctx)
{
    UNICODE_STRING symName;
    NTSTATUS status;

    if (Ctx->Fn1Target != NULL) {
        WdfObjectDelete(Ctx->Fn1Target);
        Ctx->Fn1Target = NULL;
    }
    Ctx->Fn1Connected = FALSE;
    RtlZeroMemory(&Ctx->Fn1Bus, sizeof(Ctx->Fn1Bus));

    KeClearEvent(&Ctx->Fn1ReadyEvent);
    RtlZeroMemory(Ctx->Fn1SymLinkBuf, sizeof(Ctx->Fn1SymLinkBuf));

    /*
     * Subscribe to GUID_DEVINTERFACE_BRCMFMAC_FN1, which brcmfmac_sdio enables ONLY
     * after ARM CR4 firmware + sdpcm_shared are verified ready:
     *   - If FN_1 is already up, BrcmFn1InterfaceNotification runs synchronously (0 ms).
     *   - If FN_1 is concurrently downloading firmware on another core, Fn1ReadyEvent
     *     is signaled the exact microsecond FN_1 completes D0Entry (zero sleep polling).
     */
    if (Ctx->Fn1NotifyEntry == NULL) {
        status = IoRegisterPlugPlayNotification(
            EventCategoryDeviceInterfaceChange,
            PNPNOTIFY_DEVICE_INTERFACE_INCLUDE_EXISTING_INTERFACES,
            (PVOID)&GUID_DEVINTERFACE_BRCMFMAC_FN1,
            WdfDriverWdmGetDriverObject(WdfDeviceGetDriver(Ctx->Device)),
            BrcmFn1InterfaceNotification,
            Ctx,
            &Ctx->Fn1NotifyEntry
            );
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    LARGE_INTEGER waitTimeout;
    waitTimeout.QuadPart = -15000LL * 10000LL; /* 15s bounded safety timeout */
    NTSTATUS waitSt = KeWaitForSingleObject(&Ctx->Fn1ReadyEvent, Executive, KernelMode, FALSE, &waitTimeout);

    if (Ctx->Fn1NotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(Ctx->Fn1NotifyEntry);
        Ctx->Fn1NotifyEntry = NULL;
    }

    if (waitSt == STATUS_TIMEOUT || Ctx->Fn1SymLinkBuf[0] == L'\0') {
        return STATUS_DEVICE_NOT_READY;
    }

    WDF_OBJECT_ATTRIBUTES targetAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&targetAttrs, BRCM_FN1_TARGET_CONTEXT);
    targetAttrs.ParentObject = Ctx->Device;

    WDFIOTARGET target = NULL;
    status = WdfIoTargetCreate(Ctx->Device, &targetAttrs, &target);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    BrcmGetFn1TargetContext(target)->WifiCtx = Ctx;

    RtlInitUnicodeString(&symName, Ctx->Fn1SymLinkBuf);
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&openParams, &symName, GENERIC_READ | GENERIC_WRITE);
    openParams.ShareAccess = FILE_SHARE_READ | FILE_SHARE_WRITE;
    openParams.EvtIoTargetQueryRemove = BrcmEvtFn1QueryRemove;
    openParams.EvtIoTargetRemoveCanceled = BrcmEvtFn1RemoveCanceled;
    openParams.EvtIoTargetRemoveComplete = BrcmEvtFn1RemoveComplete;

    status = WdfIoTargetOpen(target, &openParams);
    if (!NT_SUCCESS(status)) {
        WdfObjectDelete(target);
        return status;
    }

    BRCMFMAC_SDIO_DIAG fn1Diag;
    RtlZeroMemory(&fn1Diag, sizeof(fn1Diag));
    WDF_MEMORY_DESCRIPTOR diagDesc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&diagDesc, &fn1Diag, sizeof(fn1Diag));
    ULONG_PTR bytesRet = 0;
    status = WdfIoTargetSendIoctlSynchronously(
        target,
        NULL,
        IOCTL_BRCMFMAC_SDIO_GET_DIAG,
        NULL,
        &diagDesc,
        NULL,
        &bytesRet
        );
    if (!NT_SUCCESS(status) || fn1Diag.FirmwareLoaded == 0 || fn1Diag.SdioCoreBase == 0) {
        WdfObjectDelete(target);
        return STATUS_DEVICE_NOT_READY;
    }

    WDF_MEMORY_DESCRIPTOR busDesc;
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&busDesc, &Ctx->Fn1Bus, sizeof(Ctx->Fn1Bus));
    status = WdfIoTargetSendIoctlSynchronously(
        target,
        NULL,
        IOCTL_BRCMFMAC_SDIO_QUERY_BUS_IF,
        NULL,
        &busDesc,
        NULL,
        &bytesRet
        );
    if (!NT_SUCCESS(status) || Ctx->Fn1Bus.Context == NULL) {
        RtlZeroMemory(&Ctx->Fn1Bus, sizeof(Ctx->Fn1Bus));
        WdfObjectDelete(target);
        return NT_SUCCESS(status) ? STATUS_DEVICE_NOT_READY : status;
    }

    Ctx->Fn1Target = target;
    Ctx->Fn1Connected = TRUE;
    RtlCopyMemory(Ctx->MacAddress, Ctx->Fn1Bus.WifiMac, 6);
    return STATUS_SUCCESS;
}

static VOID BrcmTeardownFn2Hardware(_In_ PBRCM_WIFI_DEVICE_CONTEXT ctx, _In_ BOOLEAN SendDown)
{
    if (ctx->ConnectWatchdogTimer != NULL) {
        WdfTimerStop(ctx->ConnectWatchdogTimer, TRUE);
    }
    if (ctx->ScanWatchdogTimer != NULL) {
        WdfTimerStop(ctx->ScanWatchdogTimer, TRUE);
    }

    if (SendDown && ctx->RadioUp && ctx->Fn1Connected &&
        InterlockedCompareExchange(&ctx->StopThread, 0, 0) == 0 &&
        ctx->SdioThreadObj != NULL) {
        if (ctx->Associated) {
            (VOID)BrcmBcdcCmd(ctx, BRCMF_C_DISASSOC, TRUE, NULL, 0, NULL);
            ctx->Associated = FALSE;
        }
        (VOID)BrcmBcdcCmd(ctx, BRCMF_C_DOWN, TRUE, NULL, 0, NULL);
    }
    ctx->RadioUp = FALSE;
    ctx->HardwareReady = FALSE;
    InterlockedExchange(&ctx->HwInD0, 0);

    if (ctx->Fn1Connected && ctx->Fn1Bus.SetIrqCallback != NULL) {
        ctx->Fn1Bus.SetIrqCallback(ctx->Fn1Bus.Context, NULL, NULL);
    }

    InterlockedExchange(&ctx->StopThread, 1);
    KeSetEvent(&ctx->CdcCompleteEvent, IO_NO_INCREMENT, FALSE);
    KeSetEvent(&ctx->SdioWakeEvent, IO_NO_INCREMENT, FALSE);
    if (ctx->SdioThreadObj != NULL) {
        KeWaitForSingleObject(ctx->SdioThreadObj, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(ctx->SdioThreadObj);
        ctx->SdioThreadObj = NULL;
    }

    if (ctx->WdiEventWorkItem != NULL) {
        WdfWorkItemFlush(ctx->WdiEventWorkItem);
    }

    if (ctx->Fn1Connected && ctx->Fn1Bus.RwByte != NULL) {
        UCHAR ioe = 0;
        if (NT_SUCCESS(ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 0, 0x02, FALSE, &ioe)) && (ioe & 0x04U) != 0) {
            UCHAR clrIoe = ioe & ~0x04U;
            BrcmFn2Cmd52(ctx, 0, TRUE, 0x02, &clrIoe);
            ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 0, 0x02, TRUE, &clrIoe);
        }
    }
}

static NTSTATUS BrcmBringUpFn2Hardware(_In_ PBRCM_WIFI_DEVICE_CONTEXT ctx)
{
    NTSTATUS status = STATUS_DEVICE_NOT_READY;
    ULONG sdioBase = ctx->Fn1Bus.SdioCoreBase;

    USHORT blkSz = SDIO_FUNC2_BLOCK_SIZE;
    status = BrcmSdBusSetProperty(ctx, SDP_FUNCTION_BLOCK_LENGTH, &blkSz, sizeof(blkSz));
    if (!NT_SUCCESS(status)) {
        USHORT blkSz64 = 64;
        (VOID)BrcmSdBusSetProperty(ctx, SDP_FUNCTION_BLOCK_LENGTH, &blkSz64, sizeof(blkSz64));
    }

    for (ULONG attempt = 0; attempt < 3UL; attempt++) {
        if (attempt > 0) {
            BrcmTeardownFn2Hardware(ctx, FALSE);
            LARGE_INTEGER retryDelay;
            retryDelay.QuadPart = -100LL * 10000LL;
            KeDelayExecutionThread(KernelMode, FALSE, &retryDelay);
        }

        // Ensure backplane HT clock is requested & available before enabling F2
        UCHAR clkCsr = 0;
        ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, SBSDIO_FUNC1_CHIPCLKCSR, FALSE, &clkCsr);
        if ((clkCsr & SBSDIO_HT_AVAIL) == 0) {
            UCHAR reqClk = clkCsr | SBSDIO_HT_AVAIL_REQ;
            ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, SBSDIO_FUNC1_CHIPCLKCSR, TRUE, &reqClk);
            for (ULONG c = 0; c < 40; c++) {
                clkCsr = 0;
                ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, SBSDIO_FUNC1_CHIPCLKCSR, FALSE, &clkCsr);
                if ((clkCsr & SBSDIO_HT_AVAIL) != 0) {
                    break;
                }
                LARGE_INTEGER delay;
                delay.QuadPart = -5LL * 10000LL;
                KeDelayExecutionThread(KernelMode, FALSE, &delay);
            }
        }

        // Unconditionally reset Function 2 so CR4 clears any stale SDPCM RX/TX FIFO state
        UCHAR ioe = 0;
        ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 0, 0x02, FALSE, &ioe);
        if ((ioe & 0x04U) != 0) {
            UCHAR clrIoe = ioe & ~0x04U;
            BrcmFn2Cmd52(ctx, 0, TRUE, 0x02, &clrIoe);
            ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 0, 0x02, TRUE, &clrIoe);
            for (ULONG off = 0; off < 20; off++) {
                UCHAR iorChk = 0;
                ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 0, 0x03, FALSE, &iorChk);
                if ((iorChk & 0x04U) == 0) {
                    break;
                }
                LARGE_INTEGER delay;
                delay.QuadPart = -2LL * 10000LL;
                KeDelayExecutionThread(KernelMode, FALSE, &delay);
            }
            ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 0, 0x02, FALSE, &ioe);
        }

        BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_TOSBMAILBOXDATA, SDPCM_PROT_VERSION_SHIFTED);
        UCHAR newIoe = (ioe | 0x06U);
        BrcmFn2Cmd52(ctx, 0, TRUE, 0x02, &newIoe);
        ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 0, 0x02, FALSE, &ioe);
        if ((ioe & 0x04U) == 0) {
            ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 0, 0x02, TRUE, &newIoe);
        }

        ctx->HardwareReady = FALSE;
        for (ULONG t = 0; t < 200; t++) {
            UCHAR ior = 0;
            ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 0, 0x03, FALSE, &ior);
            if ((ior & 0x06U) == 0x06U) {
                ctx->HardwareReady = TRUE;
                break;
            }
            LARGE_INTEGER delay;
            delay.QuadPart = -5LL * 10000LL;
            KeDelayExecutionThread(KernelMode, FALSE, &delay);
        }
        if (!ctx->HardwareReady) {
            status = STATUS_DEVICE_NOT_READY;
            continue;
        }
        ctx->TxSeq = 0;
        ctx->RxSeq = 0;

        // Configure CYW43455 F2 watermark, KSO/HT clock hold & mailbox busy control
        UCHAR cardCap = 0x06U; // CMD14_SUPPORT | CMD14_EXT
        ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 0, 0xF0U, TRUE, &cardCap);
        UCHAR sleepCsr = 0;
        if (NT_SUCCESS(ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, 0x1001FU, FALSE, &sleepCsr))) {
            sleepCsr |= 0x01U; // KSO_EN
            ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, 0x1001FU, TRUE, &sleepCsr);
        }
        UCHAR wakeCtrl = 0;
        if (NT_SUCCESS(ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, 0x1001EU, FALSE, &wakeCtrl))) {
            wakeCtrl |= 0x02U; // HTWAIT
            ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, 0x1001EU, TRUE, &wakeCtrl);
        }
        clkCsr = 0;
        if (NT_SUCCESS(ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, SBSDIO_FUNC1_CHIPCLKCSR, FALSE, &clkCsr))) {
            clkCsr |= 0x02U; // SBSDIO_FORCE_HT
            ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, SBSDIO_FUNC1_CHIPCLKCSR, TRUE, &clkCsr);
        }
        UCHAR wm = CY_43455_F2_WATERMARK;
        ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, SBSDIO_FUNC1_WATERMARK, TRUE, &wm);
        UCHAR devCtl = 0;
        if (NT_SUCCESS(ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, SBSDIO_DEVICE_CTL, FALSE, &devCtl))) {
            devCtl |= SBSDIO_DEVCTL_F2WM_ENAB;
            ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, SBSDIO_DEVICE_CTL, TRUE, &devCtl);
        }
        UCHAR mesBusy = CY_43455_MESBUSYCTRL;
        ctx->Fn1Bus.RwByte(ctx->Fn1Bus.Context, 1, SBSDIO_FUNC1_MESBUSYCTRL, TRUE, &mesBusy);

        // Drain any stale frames left in the F2 RX FIFO until (fLen | fInv) == 0
        // (WorkerRxBuf is idle here because BrcmSdioWorkerThread has not started yet).
        PUCHAR drainBuf = ctx->WorkerRxBuf;
        if (drainBuf != NULL) {
            WdfWaitLockAcquire(ctx->SdioLock, NULL);
            for (ULONG d = 0; d < 32; d++) {
                if (!NT_SUCCESS(BrcmFn2Cmd53(ctx, FALSE, 0, drainBuf, 64U))) {
                    break;
                }
                USHORT fLen = (USHORT)(drainBuf[0] | ((USHORT)drainBuf[1] << 8));
                USHORT fInv = (USHORT)(drainBuf[2] | ((USHORT)drainBuf[3] << 8));
                if ((fLen | fInv) == 0) {
                    break;
                }
                if ((USHORT)(fLen ^ fInv) == 0xFFFFU && fLen > 64U && fLen <= BRCM_MAX_RX_BUF) {
                    if (!NT_SUCCESS(BrcmFn2Cmd53(ctx, FALSE, 0, drainBuf + 64U, fLen - 64U))) {
                        break;
                    }
                }
            }
            WdfWaitLockRelease(ctx->SdioLock);
        }

        // Enable SDIO host interrupt mask for FN_2 frame / mailbox events + I_CHIPACTIVE and register FN_1 IRQ forwarding
        ctx->Fn1Bus.SetIrqCallback(ctx->Fn1Bus.Context, BrcmFn2IrqCallback, ctx);
        BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_INTSTATUS, 0xFFFFFFFFUL);
        BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_HOSTINTMASK, I_HMB_SW_MASK | 0x20000000UL);
        BrcmWriteReg32(ctx, sdioBase + SDIO_CORE_TOSBMAILBOX, SMB_INT_ACK);

        // Start SDIO RX/CDC worker thread before sending first BCDC commands
        InterlockedExchange(&ctx->StopThread, 0);
        HANDLE hThread = NULL;
        status = PsCreateSystemThread(&hThread, THREAD_ALL_ACCESS, NULL, NULL, NULL, BrcmSdioWorkerThread, ctx);
        if (!NT_SUCCESS(status)) {
            continue;
        }
        ObReferenceObjectByHandle(hThread, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID*)&ctx->SdioThreadObj, NULL);
        ZwClose(hThread);

        // Configure SDPCM superframe aggregation:
        // Note: Broadcom firmware names glom IOVARs from the dongle's perspective —
        // "bus:txglom" + "bus:txglomalign" control dongle-to-host (Host RX) superframes,
        // while "bus:rxglom" controls host-to-dongle (Host TX) 20-byte extended headers.
        InterlockedExchange(&ctx->PendingDisableRxGlom, 0);
        (VOID)BrcmSetIovarInt(ctx, "bus:txglomalign", 4);
        (VOID)BrcmSetIovarInt(ctx, "bus:txglom", (ctx->RxGlomOpt != 0U) ? 1UL : 0UL);
        (VOID)BrcmSetIovarInt(ctx, "bus:rxglom", 0);

        // Deterministically confirm SDPCM/BCDC firmware control channel responsiveness ("ver")
        CHAR verBuf[256];
        RtlZeroMemory(verBuf, sizeof(verBuf));
        status = BrcmGetIovarData(ctx, "ver", verBuf, sizeof(verBuf) - 1);
        if (!NT_SUCCESS(status) || verBuf[0] == '\0') {
            status = STATUS_DEVICE_NOT_READY;
            continue;
        }
        {
            SIZE_T i = 0;
            while (i < sizeof(ctx->FwVersion) - 1 && verBuf[i] != '\0' && verBuf[i] != '\n' && verBuf[i] != '\r') {
                ctx->FwVersion[i] = verBuf[i];
                i++;
            }
            ctx->FwVersion[i] = '\0';
            ctx->FirmwareReady = TRUE;
        }
        break;
    }

    if (!NT_SUCCESS(status)) {
        BrcmTeardownFn2Hardware(ctx, FALSE);
        return status;
    }

    if (ctx->HasMacOverride) {
        if (NT_SUCCESS(BrcmSetIovarData(ctx, "cur_etheraddr", ctx->MacOverride, 6))) {
            RtlCopyMemory(ctx->MacAddress, ctx->MacOverride, 6);
        }
    } else {
        UCHAR mac[6];
        if (NT_SUCCESS(BrcmGetIovarData(ctx, "cur_etheraddr", mac, sizeof(mac)))) {
            RtlCopyMemory(ctx->MacAddress, mac, 6);
        }
    }

    // Upload CLM regulatory blob synchronously via BCDC and verify active "clmver"
    NTSTATUS clmSt = BrcmLoadClmBlob(ctx);
    CHAR clmVer[64];
    RtlZeroMemory(clmVer, sizeof(clmVer));
    if (NT_SUCCESS(BrcmGetIovarData(ctx, "clmver", clmVer, sizeof(clmVer) - 1)) && clmVer[0] != '\0') {
        ctx->ClmLoaded = TRUE;
        if (!NT_SUCCESS(clmSt) && ctx->ClmBytes == 0) {
            ctx->ClmBytes = 2676U;
        }
    }
    if (!ctx->ClmLoaded) {
        BrcmTeardownFn2Hardware(ctx, FALSE);
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    // Set default regulatory country ("US") if firmware country is unset/world ("00"/"XX")
    {
        struct {
            CHAR CountryAbbrev[4];
            LONG Rev;
            CHAR Ccode[4];
        } cspec;
        RtlZeroMemory(&cspec, sizeof(cspec));
        if (!NT_SUCCESS(BrcmGetIovarData(ctx, "country", &cspec, sizeof(cspec))) ||
            cspec.Ccode[0] == '\0' ||
            (cspec.Ccode[0] == '0' && cspec.Ccode[1] == '0') ||
            (cspec.Ccode[0] == 'X' && cspec.Ccode[1] == 'X')) {
            RtlZeroMemory(&cspec, sizeof(cspec));
            cspec.CountryAbbrev[0] = 'U'; cspec.CountryAbbrev[1] = 'S';
            cspec.Rev = 0;
            cspec.Ccode[0] = 'U'; cspec.Ccode[1] = 'S';
            if (!NT_SUCCESS(BrcmSetIovarData(ctx, "country", &cspec, sizeof(cspec)))) {
                cspec.Rev = -1;
                (VOID)BrcmSetIovarData(ctx, "country", &cspec, sizeof(cspec));
            }
        }
    }

    // Extend CYW43455 external-auth SAE timeout from ~300 ms default so host+AP SAE Commit/Confirm
    // roundtrips over SDIO + busy 2.4 GHz airtime never abort prematurely with WLC_E_STATUS_TIMEOUT.
    {
        ULONG curSaeTo = 0;
        NTSTATUS gtSt = BrcmGetIovarData(ctx, "sae_external_auth_timeout", &curSaeTo, sizeof(curSaeTo));
        ULONG targetSaeTo = (NT_SUCCESS(gtSt) && curSaeTo > 0U && curSaeTo < 50U) ? 4UL : 3000UL;
        NTSTATUS stSt = BrcmSetIovarInt(ctx, "sae_external_auth_timeout", targetSaeTo);
        BrcmTraceRec(ctx, 'STMO', curSaeTo, targetSaeTo, (ULONG)gtSt, (ULONG)stSt, NULL, 0);
    }

    // Configure MPC, roaming, and power-save policy from Advanced adapter settings
    BrcmSetIovarInt(ctx, "mpc", 0);
    if (ctx->RoamTriggerOpt == 0U) {
        LONG roamTrigOff[2] = { -120L, 0L };
        (VOID)BrcmSetIovarInt(ctx, "roam_off", 1);
        (VOID)BrcmSetBsscfgInt(ctx, "roam_off", 1);
        (VOID)BrcmBcdcCmd(ctx, BRCMF_C_SET_ROAM_TRIGGER, TRUE, roamTrigOff, sizeof(roamTrigOff), NULL);
    } else {
        LONG roamDbm = (ctx->RoamTriggerOpt == 1U) ? -75L : ((ctx->RoamTriggerOpt == 2U) ? -70L : -65L);
        LONG roamTrig[2] = { roamDbm, 0L };
        LONG roamDelta[2] = { 15L, 0L };
        (VOID)BrcmSetIovarInt(ctx, "roam_off", 0);
        (VOID)BrcmSetBsscfgInt(ctx, "roam_off", 0);
        (VOID)BrcmBcdcCmd(ctx, BRCMF_C_SET_ROAM_TRIGGER, TRUE, roamTrig, sizeof(roamTrig), NULL);
        (VOID)BrcmBcdcCmd(ctx, BRCMF_C_SET_ROAM_DELTA, TRUE, roamDelta, sizeof(roamDelta), NULL);
    }
    if (ctx->PowerSaveMode == 1U) {
        ULONG pmFast = 2U;
        BrcmSetIovarInt(ctx, "pm2_sleep_ret", 200U);
        (VOID)BrcmBcdcCmd(ctx, BRCMF_C_SET_PM, TRUE, &pmFast, sizeof(pmFast), NULL);
    } else {
        ULONG pmOff = 0U;
        (VOID)BrcmBcdcCmd(ctx, BRCMF_C_SET_PM, TRUE, &pmOff, sizeof(pmOff), NULL);
    }

    UCHAR extBuf[4U + BRCMF_EVENTING_MASK_LEN];
    RtlZeroMemory(extBuf, sizeof(extBuf));
    extBuf[0] = 1U; // EVENTMSGS_VER
    extBuf[1] = 3U; // EVENTMSGS_SET_MASK
    extBuf[2] = (UCHAR)BRCMF_EVENTING_MASK_LEN;
    extBuf[3] = 0U;
    (VOID)BrcmGetIovarData(ctx, "event_msgs", extBuf + 4U, 18U);
    auto setEv = [&](ULONG ev) {
        if ((ev >> 3) < BRCMF_EVENTING_MASK_LEN) {
            extBuf[4U + (ev >> 3)] |= (UCHAR)(1U << (ev & 7U));
        }
    };
    setEv(BRCMF_E_SET_SSID);
    setEv(BRCMF_E_JOIN);
    setEv(BRCMF_E_AUTH);
    setEv(BRCMF_E_DEAUTH);
    setEv(BRCMF_E_DEAUTH_IND);
    setEv(BRCMF_E_ASSOC);
    setEv(BRCMF_E_ASSOC_IND);
    setEv(BRCMF_E_REASSOC_IND);
    setEv(BRCMF_E_DISASSOC);
    setEv(BRCMF_E_DISASSOC_IND);
    setEv(BRCMF_E_LINK);
    setEv(BRCMF_E_ROAM);
    setEv(BRCMF_E_PSK_SUP);
    setEv(BRCMF_E_ESCAN_RESULT);
    setEv(BRCMF_E_EXT_AUTH_REQ);
    setEv(BRCMF_E_EXT_AUTH_FRAME_RX);
    setEv(BRCMF_E_MGMT_FRAME_TXSTATUS);
    setEv(BRCMF_E_MGMT_FRAME_OFF_CHAN_COMPLETE);
    if (!NT_SUCCESS(BrcmSetIovarData(ctx, "event_msgs_ext", extBuf, sizeof(extBuf)))) {
        BrcmSetIovarData(ctx, "event_msgs", extBuf + 4U, 18U);
    }

    status = BrcmBcdcCmd(ctx, BRCMF_C_UP, TRUE, NULL, 0, NULL);
    if (!NT_SUCCESS(status)) {
        BrcmTeardownFn2Hardware(ctx, FALSE);
        return status;
    }
    (VOID)BrcmSetIovarInt(ctx, "ampdu_ba_wsize", 64);
    if (ctx->RoamTriggerOpt == 0U) {
        (VOID)BrcmSetBsscfgInt(ctx, "roam_off", 1);
    }
    ctx->RadioUp = TRUE;
    InterlockedExchange(&ctx->HwInD0, 1);
    return STATUS_SUCCESS;
}

NTSTATUS BrcmEvtDevicePrepareHardware(
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesRaw,
    _In_ WDFCMRESLIST ResourcesTranslated
    )
{
    UNREFERENCED_PARAMETER(ResourcesRaw);
    UNREFERENCED_PARAMETER(ResourcesTranslated);

    PBRCM_WIFI_DEVICE_CONTEXT ctx = BrcmGetDeviceContext(Device);
    ctx->Pdo = WdfDeviceWdmGetPhysicalDevice(Device);
    BrcmReadAdapterRegistrySettings(ctx);

    NTSTATUS status = BrcmConnectFn1(ctx);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = BrcmBringUpFn2Hardware(ctx);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    if (!ctx->WifiCapsRegistered) {
        status = BrcmRegisterWifiCapabilities(ctx);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        ctx->WifiCapsRegistered = TRUE;
    }

    if (ctx->ControlDevice == NULL) {
        (VOID)BrcmCreateControlDevice(WdfGetDriver(), ctx);
    }
    return STATUS_SUCCESS;
}

NTSTATUS BrcmEvtDeviceD0Entry(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE PreviousState
    )
{
    UNREFERENCED_PARAMETER(PreviousState);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = BrcmGetDeviceContext(Device);

    if (InterlockedCompareExchange(&ctx->HwInD0, 1, 1) == 1 && ctx->SdioThreadObj != NULL) {
        return STATUS_SUCCESS;
    }

    if (!ctx->Fn1Connected) {
        NTSTATUS st = BrcmConnectFn1(ctx);
        if (!NT_SUCCESS(st)) {
            return st;
        }
    }

    return BrcmBringUpFn2Hardware(ctx);
}

NTSTATUS BrcmEvtDeviceD0Exit(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE TargetState
    )
{
    UNREFERENCED_PARAMETER(TargetState);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = BrcmGetDeviceContext(Device);

    BrcmTeardownFn2Hardware(ctx, TRUE);
    return STATUS_SUCCESS;
}

NTSTATUS BrcmEvtDeviceReleaseHardware(
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesTranslated
    )
{
    UNREFERENCED_PARAMETER(ResourcesTranslated);
    PBRCM_WIFI_DEVICE_CONTEXT ctx = BrcmGetDeviceContext(Device);

    if (ctx->ControlDevice != NULL) {
        if (ctx->ControlQueue != NULL) {
            WdfIoQueuePurgeSynchronously(ctx->ControlQueue);
            ctx->ControlQueue = NULL;
        }
        PBRCM_CONTROL_CONTEXT cctx = BrcmGetControlContext(ctx->ControlDevice);
        if (cctx != NULL) {
            cctx->WifiCtx = NULL;
        }
        WdfObjectDelete(ctx->ControlDevice);
        ctx->ControlDevice = NULL;
    }

    if (ctx->Fn1NotifyEntry != NULL) {
        (VOID)IoUnregisterPlugPlayNotificationEx(ctx->Fn1NotifyEntry);
        ctx->Fn1NotifyEntry = NULL;
    }

    BrcmTeardownFn2Hardware(ctx, FALSE);

    if (ctx->Fn1Target != NULL) {
        WdfObjectDelete(ctx->Fn1Target);
        ctx->Fn1Target = NULL;
    }
    ctx->Fn1Connected = FALSE;
    RtlZeroMemory(&ctx->Fn1Bus, sizeof(ctx->Fn1Bus));

    return STATUS_SUCCESS;
}

VOID BrcmEvtDeviceCleanup(_In_ WDFOBJECT Object)
{
    PBRCM_WIFI_DEVICE_CONTEXT ctx = BrcmGetDeviceContext((WDFDEVICE)Object);
    if (ctx->SdBusOpened) {
        if (ctx->SdBusIf.InterfaceDereference != NULL) {
            ctx->SdBusIf.InterfaceDereference(ctx->SdBusIf.Context);
        }
        RtlZeroMemory(&ctx->SdBusIf, sizeof(ctx->SdBusIf));
        ctx->SdBusOpened = FALSE;
    }
    if (ctx->BssCache != NULL) {
        ExFreePoolWithTag(ctx->BssCache, BRCM_WIFI_TAG);
        ctx->BssCache = NULL;
    }
    if (ctx->RxRing != NULL) {
        ExFreePoolWithTag(ctx->RxRing, BRCM_WIFI_TAG);
        ctx->RxRing = NULL;
    }
    if (ctx->TxRing != NULL) {
        ExFreePoolWithTag(ctx->TxRing, BRCM_WIFI_TAG);
        ctx->TxRing = NULL;
    }
    if (ctx->SdioBounceBuf != NULL) {
        ExFreePoolWithTag(ctx->SdioBounceBuf, BRCM_WIFI_TAG);
        ctx->SdioBounceBuf = NULL;
    }
    if (ctx->SdioTxFrameBuf != NULL) {
        ExFreePoolWithTag(ctx->SdioTxFrameBuf, BRCM_WIFI_TAG);
        ctx->SdioTxFrameBuf = NULL;
    }
    if (ctx->TxAdvanceLinear != NULL) {
        ExFreePoolWithTag(ctx->TxAdvanceLinear, BRCM_WIFI_TAG);
        ctx->TxAdvanceLinear = NULL;
    }
    if (ctx->TxAdvanceRaw != NULL) {
        ExFreePoolWithTag(ctx->TxAdvanceRaw, BRCM_WIFI_TAG);
        ctx->TxAdvanceRaw = NULL;
    }
    if (ctx->WorkerRxBuf != NULL) {
        ExFreePoolWithTag(ctx->WorkerRxBuf, BRCM_WIFI_TAG);
        ctx->WorkerRxBuf = NULL;
    }
    if (ctx->WorkerSuperBuf != NULL) {
        ExFreePoolWithTag(ctx->WorkerSuperBuf, BRCM_WIFI_TAG);
        ctx->WorkerSuperBuf = NULL;
    }
    if (ctx->WorkerTxBuf != NULL) {
        ExFreePoolWithTag(ctx->WorkerTxBuf, BRCM_WIFI_TAG);
        ctx->WorkerTxBuf = NULL;
    }
    for (ULONG i = 0; i < BRCM_EVENT_QUEUE_CAPACITY; i++) {
        if (ctx->EventQueue[i].Data != NULL) {
            ExFreePoolWithTag(ctx->EventQueue[i].Data, BRCM_WIFI_TAG);
            ctx->EventQueue[i].Data = NULL;
        }
    }
}

NTSTATUS BrcmEvtCreateWifiDirectDevice(
    _In_ WDFDEVICE Device,
    _Inout_ WIFIDIRECT_DEVICE_INIT* WifiDirectDeviceInit
    )
{
    UNREFERENCED_PARAMETER(Device);
    UNREFERENCED_PARAMETER(WifiDirectDeviceInit);
    return STATUS_NOT_SUPPORTED;
}

NTSTATUS BrcmEvtDriverDeviceAdd(
    _In_ WDFDRIVER Driver,
    _Inout_ PWDFDEVICE_INIT DeviceInit
    )
{
    UNREFERENCED_PARAMETER(Driver);

    NTSTATUS status = NetDeviceInitConfig(DeviceInit);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = WifiDeviceInitConfig(DeviceInit);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = BrcmEvtDevicePrepareHardware;
    pnp.EvtDeviceReleaseHardware = BrcmEvtDeviceReleaseHardware;
    pnp.EvtDeviceD0Entry = BrcmEvtDeviceD0Entry;
    pnp.EvtDeviceD0Exit = BrcmEvtDeviceD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnp);

    WDF_OBJECT_ATTRIBUTES attrs;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, BRCM_WIFI_DEVICE_CONTEXT);
    attrs.EvtCleanupCallback = BrcmEvtDeviceCleanup;

    WDFDEVICE device = NULL;
    status = WdfDeviceCreate(&DeviceInit, &attrs, &device);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    PBRCM_WIFI_DEVICE_CONTEXT ctx = BrcmGetDeviceContext(device);
    ctx->Device = device;
    KeInitializeEvent(&ctx->SdioWakeEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&ctx->CdcCompleteEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&ctx->Fn1ReadyEvent, NotificationEvent, FALSE);

    ctx->BssCache = (PBRCM_BSS_CACHE_ENTRY)ExAllocatePool2(
        POOL_FLAG_NON_PAGED,
        sizeof(BRCM_BSS_CACHE_ENTRY) * BRCMF_MAX_BSS_CACHE,
        BRCM_WIFI_TAG
        );
    ctx->RxRing = (BRCM_RX_FRAME*)ExAllocatePool2(
        POOL_FLAG_NON_PAGED,
        sizeof(BRCM_RX_FRAME) * BRCM_RX_RING_CAPACITY,
        BRCM_WIFI_TAG
        );
    ctx->TxRing = (BRCM_RX_FRAME*)ExAllocatePool2(
        POOL_FLAG_NON_PAGED,
        sizeof(BRCM_RX_FRAME) * BRCM_TX_RING_CAPACITY,
        BRCM_WIFI_TAG
        );
    ctx->SdioBounceBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, BRCM_MAX_RX_BUF, BRCM_WIFI_TAG);
    ctx->SdioTxFrameBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, BRCM_TX_FRAME_BUF_SIZE, BRCM_WIFI_TAG);
    ctx->TxAdvanceLinear = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, BCDC_HEADER_LEN + BRCM_MAX_SDIO_FRAME, BRCM_WIFI_TAG);
    ctx->TxAdvanceRaw = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, BRCM_MAX_SDIO_FRAME, BRCM_WIFI_TAG);
    ctx->WorkerRxBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, BRCM_MAX_RX_BUF, BRCM_WIFI_TAG);
    ctx->WorkerSuperBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, BRCM_MAX_RX_BUF, BRCM_WIFI_TAG);
    ctx->WorkerTxBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, BRCM_MAX_SDIO_FRAME, BRCM_WIFI_TAG);
    if (ctx->BssCache == NULL || ctx->RxRing == NULL || ctx->TxRing == NULL ||
        ctx->SdioBounceBuf == NULL || ctx->SdioTxFrameBuf == NULL ||
        ctx->TxAdvanceLinear == NULL || ctx->TxAdvanceRaw == NULL ||
        ctx->WorkerRxBuf == NULL || ctx->WorkerSuperBuf == NULL ||
        ctx->WorkerTxBuf == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    WDF_OBJECT_ATTRIBUTES lockAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
    lockAttrs.ParentObject = device;

    status = WdfWaitLockCreate(&lockAttrs, &ctx->SdioLock);
    if (!NT_SUCCESS(status)) return status;
    status = WdfWaitLockCreate(&lockAttrs, &ctx->CmdLock);
    if (!NT_SUCCESS(status)) return status;
    status = WdfWaitLockCreate(&lockAttrs, &ctx->BssCacheLock);
    if (!NT_SUCCESS(status)) return status;
    status = WdfSpinLockCreate(&lockAttrs, &ctx->RxRingLock);
    if (!NT_SUCCESS(status)) return status;
    status = WdfSpinLockCreate(&lockAttrs, &ctx->TxRingLock);
    if (!NT_SUCCESS(status)) return status;
    status = WdfSpinLockCreate(&lockAttrs, &ctx->EventQueueLock);
    if (!NT_SUCCESS(status)) return status;
    status = WdfSpinLockCreate(&lockAttrs, &ctx->CdcRespLock);
    if (!NT_SUCCESS(status)) return status;

    WDF_WORKITEM_CONFIG wiCfg;
    WDF_WORKITEM_CONFIG_INIT(&wiCfg, BrcmEvtWdiEventWorkItem);
    WDF_OBJECT_ATTRIBUTES wiAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&wiAttrs);
    wiAttrs.ParentObject = device;
    status = WdfWorkItemCreate(&wiCfg, &wiAttrs, &ctx->WdiEventWorkItem);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_TIMER_CONFIG tmrCfg;
    WDF_TIMER_CONFIG_INIT(&tmrCfg, BrcmEvtConnectWatchdogTimer);
    tmrCfg.AutomaticSerialization = FALSE;
    WDF_OBJECT_ATTRIBUTES tmrAttrs;
    WDF_OBJECT_ATTRIBUTES_INIT(&tmrAttrs);
    tmrAttrs.ParentObject = device;
    status = WdfTimerCreate(&tmrCfg, &tmrAttrs, &ctx->ConnectWatchdogTimer);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_TIMER_CONFIG scanTmrCfg;
    WDF_TIMER_CONFIG_INIT(&scanTmrCfg, BrcmEvtScanWatchdogTimer);
    scanTmrCfg.AutomaticSerialization = FALSE;
    status = WdfTimerCreate(&scanTmrCfg, &tmrAttrs, &ctx->ScanWatchdogTimer);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    ctx->Pdo = WdfDeviceWdmGetPhysicalDevice(device);
    status = SdBusOpenInterface(
        ctx->Pdo,
        &ctx->SdBusIf,
        sizeof(SDBUS_INTERFACE_STANDARD),
        SDBUS_INTERFACE_VERSION
        );
    if (!NT_SUCCESS(status)) {
        return status;
    }
    ctx->SdBusOpened = TRUE;

    SDBUS_INTERFACE_PARAMETERS ifParams;
    RtlZeroMemory(&ifParams, sizeof(ifParams));
    ifParams.Size = sizeof(SDBUS_INTERFACE_PARAMETERS);
    ifParams.SdioFlags = SDIO_FLAG_DO_NOT_MANAGE_IO_ENABLE;
    ifParams.TargetObject = WdfDeviceWdmGetAttachedDevice(device);
    ifParams.DeviceGeneratesInterrupts = FALSE;
    ifParams.CallbackAtDpcLevel = TRUE;
    status = ctx->SdBusIf.InitializeInterface(ctx->SdBusIf.Context, &ifParams);
    if (!NT_SUCCESS(status)) {
        if (ctx->SdBusIf.InterfaceDereference != NULL) {
            ctx->SdBusIf.InterfaceDereference(ctx->SdBusIf.Context);
        }
        RtlZeroMemory(&ctx->SdBusIf, sizeof(ctx->SdBusIf));
        ctx->SdBusOpened = FALSE;
        return status;
    }

    ULONG osWdiVer = WifiDeviceGetOsWdiVersion(device);
    ULONG chosenVer = (osWdiVer != 0 && osWdiVer < WDI_VERSION_LATEST) ? osWdiVer : WDI_VERSION_LATEST;
    WIFI_DEVICE_CONFIG wifiCfg;
    WIFI_DEVICE_CONFIG_INIT(&wifiCfg, chosenVer, BrcmEvtSendCommand, BrcmEvtCreateAdapter, BrcmEvtCreateWifiDirectDevice);
    status = WifiDeviceInitialize(device, &wifiCfg);
    if (!NT_SUCCESS(status)) {
        chosenVer = WDI_VERSION_2_0_3;
        WIFI_DEVICE_CONFIG_INIT(&wifiCfg, chosenVer, BrcmEvtSendCommand, BrcmEvtCreateAdapter, BrcmEvtCreateWifiDirectDevice);
        status = WifiDeviceInitialize(device, &wifiCfg);
    }
    ctx->WdiVersion = chosenVer;
    ctx->PeerWdiVersion = chosenVer;
    return status;
}

NTSTATUS DriverEntry(
    _In_ PDRIVER_OBJECT DriverObject,
    _In_ PUNICODE_STRING RegistryPath
    )
{
    WDF_DRIVER_CONFIG cfg;
    WDF_DRIVER_CONFIG_INIT(&cfg, BrcmEvtDriverDeviceAdd);
    cfg.DriverPoolTag = BRCM_WIFI_TAG;
    NTSTATUS status = WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &cfg, WDF_NO_HANDLE);
    if (NT_SUCCESS(status)) {
        BrcmWifiInitDriverPackageDir(RegistryPath);
    }
    return status;
}
