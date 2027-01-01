/*
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 * Copyright (c) 2026, RasPutWin Project. All rights reserved.
 *
 * PortCls WaveRT Miniport & Stream (WaveHdmi0 / WaveHdmi1)
 * Supports event-driven (IMiniportWaveRTStreamNotification) and timer-driven
 * WaveRT modes, live ELD data-range intersection, and KSPROPSETID_Vc7AudDiag.
 */

#include "vc7aud.h"

static ULONG
Vc7AudGcd(
    _In_ ULONG A,
    _In_ ULONG B
)
{
    while (B != 0) {
        ULONG t = A % B;
        A = B;
        B = t;
    }
    return (A != 0) ? A : 1UL;
}

static ULONG
Vc7AudLcm(
    _In_ ULONG A,
    _In_ ULONG B
)
{
    if (A == 0 || B == 0) {
        return PAGE_SIZE;
    }
    ULONGLONG l = ((ULONGLONG)A / (ULONGLONG)Vc7AudGcd(A, B)) * (ULONGLONG)B;
    return (l > 0x100000ULL) ? PAGE_SIZE : (ULONG)l;
}

static ULONG
Vc7AudRateToMask(
    _In_ ULONG SampleRateHz
)
{
    switch (SampleRateHz) {
    case 32000:  return VC7_AUD_RATE_32000;
    case 44100:  return VC7_AUD_RATE_44100;
    case 48000:  return VC7_AUD_RATE_48000;
    case 88200:  return VC7_AUD_RATE_88200;
    case 96000:  return VC7_AUD_RATE_96000;
    case 176400: return VC7_AUD_RATE_176400;
    case 192000: return VC7_AUD_RATE_192000;
    default:     return 0UL;
    }
}

static DWORD
Vc7AudDefaultChannelMaskForCount(
    _In_ ULONG Channels
)
{
    switch (Channels) {
    case 2:  return KSAUDIO_SPEAKER_STEREO;
    case 4:  return KSAUDIO_SPEAKER_QUAD;
    case 6:  return KSAUDIO_SPEAKER_5POINT1;
    case 8:  return KSAUDIO_SPEAKER_7POINT1_SURROUND;
    default: return KSAUDIO_SPEAKER_STEREO;
    }
}

static CMiniportWaveRT *
Vc7AudWaveFromRequest(
    _In_ PUNKNOWN MajorTarget
)
{
    if (MajorTarget == NULL) {
        return NULL;
    }
    PMINIPORTWAVERT mp = NULL;
    if (!NT_SUCCESS(MajorTarget->QueryInterface(IID_IMiniportWaveRT, (PVOID *)&mp)) || mp == NULL) {
        return NULL;
    }
    CMiniportWaveRT *self = static_cast<CMiniportWaveRT *>(mp);
    mp->Release();
    return self;
}

/* =========================================================================
 * Pin & Filter KS Property Handlers
 * ========================================================================= */

static NTSTATUS
Vc7AudWavePinPropSignalProcessingModes(
    _In_ PPCPROPERTY_REQUEST PropertyRequest
)
{
    if ((PropertyRequest->Verb & KSPROPERTY_TYPE_BASICSUPPORT) != 0) {
        if (PropertyRequest->ValueSize == 0) {
            PropertyRequest->ValueSize = sizeof(ULONG);
            return STATUS_BUFFER_OVERFLOW;
        }
        if (PropertyRequest->ValueSize < sizeof(ULONG) || PropertyRequest->Value == NULL) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        *(PULONG)PropertyRequest->Value = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_BASICSUPPORT;
        PropertyRequest->ValueSize = sizeof(ULONG);
        return STATUS_SUCCESS;
    }

    if ((PropertyRequest->Verb & KSPROPERTY_TYPE_GET) == 0) {
        return STATUS_INVALID_DEVICE_REQUEST;
    }

    const ULONG reqBytes = sizeof(KSMULTIPLE_ITEM) + 2UL * sizeof(GUID);
    if (PropertyRequest->ValueSize == 0) {
        PropertyRequest->ValueSize = reqBytes;
        return STATUS_BUFFER_OVERFLOW;
    }
    if (PropertyRequest->ValueSize < reqBytes || PropertyRequest->Value == NULL) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    PKSMULTIPLE_ITEM mi = (PKSMULTIPLE_ITEM)PropertyRequest->Value;
    GUID *modes = (GUID *)(mi + 1);
    mi->Size  = reqBytes;
    mi->Count = 2;
    modes[0]  = AUDIO_SIGNALPROCESSINGMODE_DEFAULT;
    modes[1]  = AUDIO_SIGNALPROCESSINGMODE_RAW;

    PropertyRequest->ValueSize = reqBytes;
    return STATUS_SUCCESS;
}

static NTSTATUS
Vc7AudWaveFilterPropProposeDataFormat(
    _In_ PPCPROPERTY_REQUEST PropertyRequest
)
{
    CMiniportWaveRT *self = Vc7AudWaveFromRequest(PropertyRequest->MajorTarget);
    if (self == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    if (PropertyRequest->InstanceSize >= sizeof(ULONG) && PropertyRequest->Instance != NULL) {
        ULONG pinId = *(const ULONG *)PropertyRequest->Instance;
        if (pinId != VC7AUD_WAVE_PIN_RENDER) {
            return STATUS_INVALID_PARAMETER;
        }
    }

    if ((PropertyRequest->Verb & KSPROPERTY_TYPE_BASICSUPPORT) != 0) {
        if (PropertyRequest->ValueSize == 0) {
            PropertyRequest->ValueSize = sizeof(ULONG);
            return STATUS_BUFFER_OVERFLOW;
        }
        if (PropertyRequest->ValueSize < sizeof(ULONG) || PropertyRequest->Value == NULL) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        *(PULONG)PropertyRequest->Value =
            KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_BASICSUPPORT;
        PropertyRequest->ValueSize = sizeof(ULONG);
        return STATUS_SUCCESS;
    }

    if ((PropertyRequest->Verb & KSPROPERTY_TYPE_SET) != 0) {
        if (PropertyRequest->Value == NULL || PropertyRequest->ValueSize < sizeof(KSDATAFORMAT)) {
            return STATUS_BUFFER_TOO_SMALL;
        }
        return self->ValidateWaveFormat(
            (PKSDATAFORMAT)PropertyRequest->Value,
            NULL, NULL, NULL, NULL, NULL);
    }

    if ((PropertyRequest->Verb & KSPROPERTY_TYPE_GET) != 0) {
        const ULONG reqBytes = sizeof(KSDATAFORMAT_WAVEFORMATEXTENSIBLE);
        if (PropertyRequest->ValueSize == 0) {
            PropertyRequest->ValueSize = reqBytes;
            return STATUS_BUFFER_OVERFLOW;
        }
        if (PropertyRequest->ValueSize < reqBytes || PropertyRequest->Value == NULL) {
            return STATUS_BUFFER_TOO_SMALL;
        }

        VC7_HDMI_ELD_INFO eld;
        self->GetAdapter()->GetCachedEld(self->GetPortId(), &eld, NULL);
        BOOLEAN use24 = (!eld.Connected || !eld.HasAudio || (eld.SupportedBitsMask & VC7_AUD_BITS_24) != 0);
        USHORT containerBits = use24 ? 32U : 16U;
        USHORT validBits     = use24 ? 24U : 16U;

        PKSDATAFORMAT_WAVEFORMATEXTENSIBLE out =
            (PKSDATAFORMAT_WAVEFORMATEXTENSIBLE)PropertyRequest->Value;
        RtlZeroMemory(out, sizeof(*out));

        out->WaveFormatExt.Format.wFormatTag      = WAVE_FORMAT_EXTENSIBLE;
        out->WaveFormatExt.Format.nChannels       = 2;
        out->WaveFormatExt.Format.nSamplesPerSec  = 48000;
        out->WaveFormatExt.Format.wBitsPerSample  = containerBits;
        out->WaveFormatExt.Format.nBlockAlign     = (WORD)(2U * (containerBits / 8U));
        out->WaveFormatExt.Format.nAvgBytesPerSec = 48000UL * out->WaveFormatExt.Format.nBlockAlign;
        out->WaveFormatExt.Format.cbSize          = sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX);
        out->WaveFormatExt.Samples.wValidBitsPerSample = validBits;
        out->WaveFormatExt.dwChannelMask          = KSAUDIO_SPEAKER_STEREO;
        out->WaveFormatExt.SubFormat              = KSDATAFORMAT_SUBTYPE_PCM;

        out->DataFormat.FormatSize  = sizeof(KSDATAFORMAT_WAVEFORMATEXTENSIBLE);
        out->DataFormat.Flags       = 0;
        out->DataFormat.SampleSize  = out->WaveFormatExt.Format.nBlockAlign;
        out->DataFormat.Reserved    = 0;
        out->DataFormat.MajorFormat = KSDATAFORMAT_TYPE_AUDIO;
        out->DataFormat.SubFormat   = KSDATAFORMAT_SUBTYPE_PCM;
        out->DataFormat.Specifier   = KSDATAFORMAT_SPECIFIER_WAVEFORMATEX;

        PropertyRequest->ValueSize = reqBytes;
        return STATUS_SUCCESS;
    }

    return STATUS_INVALID_DEVICE_REQUEST;
}

static const PCPROPERTY_ITEM g_Vc7WavePinProperties[] = {
    {
        &KSPROPSETID_AudioSignalProcessing,
        KSPROPERTY_AUDIOSIGNALPROCESSING_MODES,
        PCPROPERTY_ITEM_FLAG_GET | PCPROPERTY_ITEM_FLAG_BASICSUPPORT,
        Vc7AudWavePinPropSignalProcessingModes
    },
    {
        &KSPROPSETID_Pin,
        KSPROPERTY_PIN_PROPOSEDATAFORMAT,
        PCPROPERTY_ITEM_FLAG_GET | PCPROPERTY_ITEM_FLAG_SET | PCPROPERTY_ITEM_FLAG_BASICSUPPORT,
        Vc7AudWaveFilterPropProposeDataFormat
    }
};

static DEFINE_PCAUTOMATION_TABLE_PROP(g_Vc7WavePinAutomation, g_Vc7WavePinProperties);

static const PCPROPERTY_ITEM g_Vc7WaveFilterProperties[] = {
    {
        &KSPROPSETID_Pin,
        KSPROPERTY_PIN_PROPOSEDATAFORMAT,
        PCPROPERTY_ITEM_FLAG_GET | PCPROPERTY_ITEM_FLAG_SET | PCPROPERTY_ITEM_FLAG_BASICSUPPORT,
        Vc7AudWaveFilterPropProposeDataFormat
    },
    {
        &KSPROPSETID_Vc7AudDiag,
        KSPROPERTY_VC7AUD_DIAG_TELEMETRY,
        PCPROPERTY_ITEM_FLAG_GET | PCPROPERTY_ITEM_FLAG_BASICSUPPORT,
        Vc7AudPropertyDiag
    },
    {
        &KSPROPSETID_Vc7AudDiag,
        KSPROPERTY_VC7AUD_DIAG_RESET_STATS,
        PCPROPERTY_ITEM_FLAG_SET | PCPROPERTY_ITEM_FLAG_BASICSUPPORT,
        Vc7AudPropertyDiag
    }
};

static DEFINE_PCAUTOMATION_TABLE_PROP(g_Vc7WaveFilterAutomation, g_Vc7WaveFilterProperties);

/* =========================================================================
 * WaveRT Pin DataRanges (Ordered so 2ch 24-bit 48 kHz is Default Mix Format)
 * ========================================================================= */

#define DEFINE_VC7_PCM_RANGE(MaxCh, Bits) \
    { \
        { \
            sizeof(KSDATARANGE_AUDIO), \
            KSDATARANGE_ATTRIBUTES, \
            0, \
            0, \
            STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO), \
            STATICGUIDOF(KSDATAFORMAT_SUBTYPE_PCM), \
            STATICGUIDOF(KSDATAFORMAT_SPECIFIER_WAVEFORMATEX) \
        }, \
        (MaxCh), \
        (Bits), \
        (Bits), \
        32000, \
        192000 \
    }

static const KSDATARANGE_AUDIO g_Vc7PcmRanges[] = {
    DEFINE_VC7_PCM_RANGE(2, 32), /* 24-bit valid in 32-bit container (preferred default) */
    DEFINE_VC7_PCM_RANGE(2, 16), /* 16-bit stereo */
    DEFINE_VC7_PCM_RANGE(8, 32), /* 7.1 24-bit-in-32-bit */
    DEFINE_VC7_PCM_RANGE(8, 16), /* 7.1 16-bit */
    DEFINE_VC7_PCM_RANGE(6, 32), /* 5.1 24-bit-in-32-bit */
    DEFINE_VC7_PCM_RANGE(6, 16), /* 5.1 16-bit */
    DEFINE_VC7_PCM_RANGE(4, 32), /* Quad/3.1 24-bit-in-32-bit */
    DEFINE_VC7_PCM_RANGE(4, 16)  /* Quad/3.1 16-bit */
};

static const KSATTRIBUTE_AUDIOSIGNALPROCESSING_MODE g_Vc7AttrDefaultMode = {
    { sizeof(KSATTRIBUTE_AUDIOSIGNALPROCESSING_MODE), 0, STATICGUIDOF(KSATTRIBUTEID_AUDIOSIGNALPROCESSING_MODE) },
    STATICGUIDOF(AUDIO_SIGNALPROCESSINGMODE_DEFAULT)
};

static const KSATTRIBUTE_AUDIOSIGNALPROCESSING_MODE g_Vc7AttrRawMode = {
    { sizeof(KSATTRIBUTE_AUDIOSIGNALPROCESSING_MODE), 0, STATICGUIDOF(KSATTRIBUTEID_AUDIOSIGNALPROCESSING_MODE) },
    STATICGUIDOF(AUDIO_SIGNALPROCESSINGMODE_RAW)
};

static const PKSATTRIBUTE g_Vc7PinAttributes[] = {
    (PKSATTRIBUTE)&g_Vc7AttrDefaultMode,
    (PKSATTRIBUTE)&g_Vc7AttrRawMode
};

static const KSATTRIBUTE_LIST g_Vc7PinAttributeList = {
    SIZEOF_ARRAY(g_Vc7PinAttributes),
    (PKSATTRIBUTE *)g_Vc7PinAttributes
};

static const PKSDATARANGE g_Vc7WaveRenderDataRanges[] = {
    (PKSDATARANGE)&g_Vc7PcmRanges[0],
    (PKSDATARANGE)&g_Vc7PinAttributeList,
    (PKSDATARANGE)&g_Vc7PcmRanges[1],
    (PKSDATARANGE)&g_Vc7PinAttributeList,
    (PKSDATARANGE)&g_Vc7PcmRanges[2],
    (PKSDATARANGE)&g_Vc7PinAttributeList,
    (PKSDATARANGE)&g_Vc7PcmRanges[3],
    (PKSDATARANGE)&g_Vc7PinAttributeList,
    (PKSDATARANGE)&g_Vc7PcmRanges[4],
    (PKSDATARANGE)&g_Vc7PinAttributeList,
    (PKSDATARANGE)&g_Vc7PcmRanges[5],
    (PKSDATARANGE)&g_Vc7PinAttributeList,
    (PKSDATARANGE)&g_Vc7PcmRanges[6],
    (PKSDATARANGE)&g_Vc7PinAttributeList,
    (PKSDATARANGE)&g_Vc7PcmRanges[7],
    (PKSDATARANGE)&g_Vc7PinAttributeList
};

static const KSDATARANGE g_Vc7WaveBridgeRange = {
    sizeof(KSDATARANGE),
    0,
    0,
    0,
    STATICGUIDOF(KSDATAFORMAT_TYPE_AUDIO),
    STATICGUIDOF(KSDATAFORMAT_SUBTYPE_ANALOG),
    STATICGUIDOF(KSDATAFORMAT_SPECIFIER_NONE)
};

static const PKSDATARANGE g_Vc7WaveBridgeRanges[] = {
    (PKSDATARANGE)&g_Vc7WaveBridgeRange
};

static const PCPIN_DESCRIPTOR g_Vc7WavePins[] = {
    /* Pin 0: WaveRT Host Render Sink */
    {
        1, 1, 0,
        &g_Vc7WavePinAutomation,
        {
            0, NULL,
            0, NULL,
            SIZEOF_ARRAY(g_Vc7WaveRenderDataRanges),
            g_Vc7WaveRenderDataRanges,
            KSPIN_DATAFLOW_IN,
            KSPIN_COMMUNICATION_SINK,
            &KSCATEGORY_AUDIO,
            NULL,
            0
        }
    },
    /* Pin 1: Physical Bridge to Topology Pin 0 */
    {
        0, 0, 0,
        NULL,
        {
            0, NULL,
            0, NULL,
            SIZEOF_ARRAY(g_Vc7WaveBridgeRanges),
            g_Vc7WaveBridgeRanges,
            KSPIN_DATAFLOW_OUT,
            KSPIN_COMMUNICATION_NONE,
            &KSCATEGORY_AUDIO,
            NULL,
            0
        }
    }
};

static const PCNODE_DESCRIPTOR g_Vc7WaveNodes[] = {
    { 0, NULL, &KSNODETYPE_DAC, NULL }
};

static const PCCONNECTION_DESCRIPTOR g_Vc7WaveConnections[] = {
    { PCFILTER_NODE, VC7AUD_WAVE_PIN_RENDER, 0, 1 },
    { 0, 0, PCFILTER_NODE, VC7AUD_WAVE_PIN_BRIDGE }
};

static const GUID g_Vc7WaveCategories[] = {
    STATICGUIDOF(KSCATEGORY_AUDIO),
    STATICGUIDOF(KSCATEGORY_RENDER),
    STATICGUIDOF(KSCATEGORY_REALTIME)
};

static const PCFILTER_DESCRIPTOR g_Vc7WaveFilterDescriptor = {
    0,
    &g_Vc7WaveFilterAutomation,
    sizeof(PCPIN_DESCRIPTOR),
    SIZEOF_ARRAY(g_Vc7WavePins),
    g_Vc7WavePins,
    sizeof(PCNODE_DESCRIPTOR),
    SIZEOF_ARRAY(g_Vc7WaveNodes),
    g_Vc7WaveNodes,
    SIZEOF_ARRAY(g_Vc7WaveConnections),
    g_Vc7WaveConnections,
    SIZEOF_ARRAY(g_Vc7WaveCategories),
    g_Vc7WaveCategories
};

/* =========================================================================
 * CMiniportWaveRT Implementation
 * ========================================================================= */

CMiniportWaveRT::CMiniportWaveRT(
    _In_ CVc7AudAdapter *Adapter,
    _In_ ULONG PortId
)
    : m_RefCount(1),
      m_ActiveStreamCount(0),
      m_Adapter(Adapter),
      m_PortId(PortId)
{
    if (m_Adapter != NULL) {
        m_Adapter->AddRef();
    }
}

CMiniportWaveRT::~CMiniportWaveRT()
{
    if (m_Adapter != NULL) {
        m_Adapter->Release();
        m_Adapter = NULL;
    }
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRT::QueryInterface(
    _In_ REFIID InterfaceId,
    _COM_Outptr_ PVOID *Interface
)
{
    if (Interface == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    if (IsEqualGUIDAligned(InterfaceId, IID_IUnknown) ||
        IsEqualGUIDAligned(InterfaceId, IID_IMiniport) ||
        IsEqualGUIDAligned(InterfaceId, IID_IMiniportWaveRT)) {
        *Interface = static_cast<PMINIPORTWAVERT>(this);
        AddRef();
        return STATUS_SUCCESS;
    }

    *Interface = NULL;
    return STATUS_INVALID_PARAMETER;
}

STDMETHODIMP_(ULONG)
CMiniportWaveRT::AddRef()
{
    return (ULONG)InterlockedIncrement(&m_RefCount);
}

STDMETHODIMP_(ULONG)
CMiniportWaveRT::Release()
{
    ULONG count = (ULONG)InterlockedDecrement(&m_RefCount);
    if (count == 0) {
        delete this;
    }
    return count;
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRT::Init(
    _In_ PUNKNOWN UnknownAdapter,
    _In_ PRESOURCELIST ResourceList,
    _In_ PPORTWAVERT Port
)
{
    UNREFERENCED_PARAMETER(UnknownAdapter);
    UNREFERENCED_PARAMETER(ResourceList);

    if (Port == NULL || m_Adapter == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    /* Do not retain a circular strong reference to PPORTWAVERT (Port owns Miniport) */
    return STATUS_SUCCESS;
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRT::GetDescription(
    _Out_ PPCFILTER_DESCRIPTOR *Description
)
{
    if (Description == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    *Description = const_cast<PPCFILTER_DESCRIPTOR>(&g_Vc7WaveFilterDescriptor);
    return STATUS_SUCCESS;
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRT::GetDeviceDescription(
    _Out_ PDEVICE_DESCRIPTION DeviceDescription
)
{
    if (DeviceDescription == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    RtlZeroMemory(DeviceDescription, sizeof(*DeviceDescription));
    DeviceDescription->Version           = DEVICE_DESCRIPTION_VERSION2;
    DeviceDescription->Master            = TRUE;
    DeviceDescription->ScatterGather     = TRUE;
    DeviceDescription->Dma32BitAddresses = TRUE;
    DeviceDescription->Dma64BitAddresses = TRUE;
    DeviceDescription->InterfaceType     = Internal;
    DeviceDescription->MaximumLength     = 4UL * 1024UL * 1024UL;
    return STATUS_SUCCESS;
}

NTSTATUS
CMiniportWaveRT::ValidateWaveFormat(
    _In_ PKSDATAFORMAT DataFormat,
    _Out_opt_ PULONG OutRateHz,
    _Out_opt_ PULONG OutChannels,
    _Out_opt_ PULONG OutValidBits,
    _Out_opt_ PULONG OutContainerBits,
    _Out_opt_ PDWORD OutChannelMask
)
{
    if (DataFormat == NULL || DataFormat->FormatSize < sizeof(KSDATAFORMAT_WAVEFORMATEX)) {
        return STATUS_INVALID_PARAMETER;
    }

    if (!IsEqualGUIDAligned(DataFormat->MajorFormat, KSDATAFORMAT_TYPE_AUDIO) ||
        !IsEqualGUIDAligned(DataFormat->Specifier, KSDATAFORMAT_SPECIFIER_WAVEFORMATEX)) {
        return STATUS_NO_MATCH;
    }

    const WAVEFORMATEX *wfx = &((PKSDATAFORMAT_WAVEFORMATEX)DataFormat)->WaveFormatEx;
    ULONG channels      = wfx->nChannels;
    ULONG rateHz        = wfx->nSamplesPerSec;
    ULONG containerBits = wfx->wBitsPerSample;
    ULONG validBits     = containerBits;
    DWORD chMask        = 0;

    if (wfx->wFormatTag == WAVE_FORMAT_PCM) {
        if (!IsEqualGUIDAligned(DataFormat->SubFormat, KSDATAFORMAT_SUBTYPE_PCM)) {
            return STATUS_NO_MATCH;
        }
        if (channels != 2 || (containerBits != 16 && containerBits != 32)) {
            return STATUS_NO_MATCH;
        }
        if (containerBits == 32) {
            validBits = 24;
        }
        chMask = KSAUDIO_SPEAKER_STEREO;
    } else if (wfx->wFormatTag == WAVE_FORMAT_EXTENSIBLE) {
        if (DataFormat->FormatSize < sizeof(KSDATAFORMAT_WAVEFORMATEXTENSIBLE) ||
            wfx->cbSize < (sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX))) {
            return STATUS_INVALID_PARAMETER;
        }
        const WAVEFORMATEXTENSIBLE *wfex =
            &((PKSDATAFORMAT_WAVEFORMATEXTENSIBLE)DataFormat)->WaveFormatExt;
        if (!IsEqualGUIDAligned(wfex->SubFormat, KSDATAFORMAT_SUBTYPE_PCM)) {
            return STATUS_NO_MATCH;
        }
        validBits = wfex->Samples.wValidBitsPerSample;
        if (validBits == 0) {
            validBits = containerBits;
        }
        if (containerBits == 16) {
            if (validBits != 16) {
                return STATUS_NO_MATCH;
            }
        } else if (containerBits == 32) {
            if (validBits != 20 && validBits != 24 && validBits != 32) {
                return STATUS_NO_MATCH;
            }
            if (validBits == 32) {
                validBits = 24; /* IEC 60958 carries top 24 MSB bits */
            }
        } else {
            return STATUS_NO_MATCH;
        }
        chMask = wfex->dwChannelMask;
    } else {
        return STATUS_NO_MATCH;
    }

    if (channels != 2 && channels != 4 && channels != 6 && channels != 8) {
        return STATUS_NO_MATCH;
    }

    ULONG expectedAlign = channels * (containerBits / 8UL);
    if (wfx->nBlockAlign != expectedAlign ||
        wfx->nAvgBytesPerSec != rateHz * expectedAlign) {
        return STATUS_NO_MATCH;
    }

    ULONG rateBit = Vc7AudRateToMask(rateHz);
    if (rateBit == 0) {
        return STATUS_NO_MATCH;
    }

    ULONG bitFlag = VC7_AUD_BITS_16;
    if (validBits == 20) {
        bitFlag = VC7_AUD_BITS_20;
    } else if (validBits >= 24) {
        bitFlag = VC7_AUD_BITS_24;
    }

    VC7_HDMI_ELD_INFO eld;
    m_Adapter->GetCachedEld(m_PortId, &eld, NULL);
    if (eld.Connected && eld.HasAudio) {
        if (channels > (ULONG)eld.MaxLpcmChannels) {
            return STATUS_NO_MATCH;
        }
        if ((eld.SupportedRatesMask & rateBit) == 0) {
            return STATUS_NO_MATCH;
        }
        /* Accept 24-bit container if sink supports 24b or 20b or 16b? Strict ELD check: */
        if ((eld.SupportedBitsMask & bitFlag) == 0) {
            return STATUS_NO_MATCH;
        }
    } else {
        /* Disconnected fallback: only baseline 2ch 32/44.1/48 kHz */
        if (channels > 2 ||
            (rateBit & (VC7_AUD_RATE_32000 | VC7_AUD_RATE_44100 | VC7_AUD_RATE_48000)) == 0) {
            return STATUS_NO_MATCH;
        }
    }

    if (chMask == 0) {
        chMask = Vc7AudDefaultChannelMaskForCount(channels);
    }

    if (OutRateHz != NULL)        *OutRateHz        = rateHz;
    if (OutChannels != NULL)      *OutChannels      = channels;
    if (OutValidBits != NULL)     *OutValidBits     = validBits;
    if (OutContainerBits != NULL) *OutContainerBits = containerBits;
    if (OutChannelMask != NULL)   *OutChannelMask   = chMask;
    return STATUS_SUCCESS;
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRT::DataRangeIntersection(
    _In_ ULONG PinId,
    _In_ PKSDATARANGE ClientDataRange,
    _In_ PKSDATARANGE MatchingDataRange,
    _In_ ULONG OutputBufferLength,
    _Out_writes_bytes_to_opt_(OutputBufferLength, *ResultantFormatLength) PVOID ResultantFormat,
    _Out_ PULONG ResultantFormatLength
)
{
    if (ResultantFormatLength == NULL || ClientDataRange == NULL || MatchingDataRange == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    if (PinId != VC7AUD_WAVE_PIN_RENDER ||
        MatchingDataRange->FormatSize < sizeof(KSDATARANGE_AUDIO)) {
        return STATUS_NO_MATCH;
    }

    if (!IsEqualGUIDAligned(ClientDataRange->MajorFormat, KSDATAFORMAT_TYPE_AUDIO) &&
        !IsEqualGUIDAligned(ClientDataRange->MajorFormat, KSDATAFORMAT_TYPE_WILDCARD)) {
        return STATUS_NO_MATCH;
    }
    if (!IsEqualGUIDAligned(ClientDataRange->SubFormat, KSDATAFORMAT_SUBTYPE_PCM) &&
        !IsEqualGUIDAligned(ClientDataRange->SubFormat, KSDATAFORMAT_SUBTYPE_WILDCARD)) {
        return STATUS_NO_MATCH;
    }
    if (!IsEqualGUIDAligned(ClientDataRange->Specifier, KSDATAFORMAT_SPECIFIER_WAVEFORMATEX) &&
        !IsEqualGUIDAligned(ClientDataRange->Specifier, KSDATAFORMAT_SPECIFIER_WILDCARD)) {
        return STATUS_NO_MATCH;
    }

    const KSDATARANGE_AUDIO *myRange = (const KSDATARANGE_AUDIO *)MatchingDataRange;
    const ULONG targetCh   = myRange->MaximumChannels;
    const ULONG targetBits = myRange->MaximumBitsPerSample; /* 32 or 16 */

    VC7_HDMI_ELD_INFO eld;
    m_Adapter->GetCachedEld(m_PortId, &eld, NULL);

    ULONG maxSinkCh = (eld.Connected && eld.HasAudio) ? (ULONG)eld.MaxLpcmChannels : 2UL;
    ULONG ratesMask = (eld.Connected && eld.HasAudio) ?
        eld.SupportedRatesMask :
        (VC7_AUD_RATE_32000 | VC7_AUD_RATE_44100 | VC7_AUD_RATE_48000);
    ULONG bitsMask  = (eld.Connected && eld.HasAudio) ?
        eld.SupportedBitsMask :
        (VC7_AUD_BITS_16 | VC7_AUD_BITS_24);

    if (targetCh > maxSinkCh) {
        return STATUS_NO_MATCH;
    }
    if (targetBits == 32 && (bitsMask & (VC7_AUD_BITS_24 | VC7_AUD_BITS_20)) == 0) {
        return STATUS_NO_MATCH;
    }
    if (targetBits == 16 && (bitsMask & VC7_AUD_BITS_16) == 0) {
        return STATUS_NO_MATCH;
    }

    ULONG clientMinFreq = 32000UL;
    ULONG clientMaxFreq = 192000UL;
    if (!IsEqualGUIDAligned(ClientDataRange->Specifier, KSDATAFORMAT_SPECIFIER_WILDCARD) &&
        ClientDataRange->FormatSize >= sizeof(KSDATARANGE_AUDIO)) {
        const KSDATARANGE_AUDIO *cAudio = (const KSDATARANGE_AUDIO *)ClientDataRange;
        if (cAudio->MaximumChannels < targetCh) {
            return STATUS_NO_MATCH;
        }
        if (targetBits < cAudio->MinimumBitsPerSample ||
            targetBits > cAudio->MaximumBitsPerSample) {
            return STATUS_NO_MATCH;
        }
        clientMinFreq = cAudio->MinimumSampleFrequency;
        clientMaxFreq = cAudio->MaximumSampleFrequency;
    }

    /* Prefer 48000 Hz first for Windows Shared Mode, then highest supported rate in range */
    static const ULONG kCandidateRates[] = {
        48000, 192000, 176400, 96000, 88200, 44100, 32000
    };
    ULONG chosenRate = 0;
    for (ULONG i = 0; i < SIZEOF_ARRAY(kCandidateRates); i++) {
        ULONG r = kCandidateRates[i];
        if (r >= clientMinFreq && r <= clientMaxFreq &&
            (ratesMask & Vc7AudRateToMask(r)) != 0) {
            chosenRate = r;
            break;
        }
    }
    if (chosenRate == 0) {
        return STATUS_NO_MATCH;
    }

    const ULONG reqBytes = sizeof(KSDATAFORMAT_WAVEFORMATEXTENSIBLE);
    *ResultantFormatLength = reqBytes;
    if (OutputBufferLength == 0) {
        return STATUS_BUFFER_OVERFLOW;
    }
    if (OutputBufferLength < reqBytes || ResultantFormat == NULL) {
        return STATUS_BUFFER_TOO_SMALL;
    }

    USHORT validBits = 16U;
    if (targetBits == 32) {
        validBits = ((bitsMask & VC7_AUD_BITS_24) != 0) ? 24U : 20U;
    }

    PKSDATAFORMAT_WAVEFORMATEXTENSIBLE out = (PKSDATAFORMAT_WAVEFORMATEXTENSIBLE)ResultantFormat;
    RtlZeroMemory(out, sizeof(*out));

    out->WaveFormatExt.Format.wFormatTag      = WAVE_FORMAT_EXTENSIBLE;
    out->WaveFormatExt.Format.nChannels       = (WORD)targetCh;
    out->WaveFormatExt.Format.nSamplesPerSec  = chosenRate;
    out->WaveFormatExt.Format.wBitsPerSample  = (WORD)targetBits;
    out->WaveFormatExt.Format.nBlockAlign     = (WORD)(targetCh * (targetBits / 8UL));
    out->WaveFormatExt.Format.nAvgBytesPerSec = chosenRate * out->WaveFormatExt.Format.nBlockAlign;
    out->WaveFormatExt.Format.cbSize          = sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX);
    out->WaveFormatExt.Samples.wValidBitsPerSample = validBits;
    out->WaveFormatExt.dwChannelMask          = Vc7AudDefaultChannelMaskForCount(targetCh);
    out->WaveFormatExt.SubFormat              = KSDATAFORMAT_SUBTYPE_PCM;

    out->DataFormat.FormatSize  = reqBytes;
    out->DataFormat.Flags       = 0;
    out->DataFormat.SampleSize  = out->WaveFormatExt.Format.nBlockAlign;
    out->DataFormat.Reserved    = 0;
    out->DataFormat.MajorFormat = KSDATAFORMAT_TYPE_AUDIO;
    out->DataFormat.SubFormat   = KSDATAFORMAT_SUBTYPE_PCM;
    out->DataFormat.Specifier   = KSDATAFORMAT_SPECIFIER_WAVEFORMATEX;

    return STATUS_SUCCESS;
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRT::NewStream(
    _Out_ PMINIPORTWAVERTSTREAM *Stream,
    _In_ PPORTWAVERTSTREAM PortStream,
    _In_ ULONG Pin,
    _In_ BOOLEAN Capture,
    _In_ PKSDATAFORMAT DataFormat
)
{
    if (Stream == NULL || PortStream == NULL || DataFormat == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    *Stream = NULL;

    if (Capture || Pin != VC7AUD_WAVE_PIN_RENDER) {
        return STATUS_INVALID_PARAMETER;
    }
    if (m_Adapter == NULL || m_Adapter->IsRemoving()) {
        return STATUS_DEVICE_NOT_READY;
    }

    /* Refresh live ELD at stream open so fresh HPD / TestEdid changes apply immediately */
    VC7_HDMI_ELD_INFO eld;
    (VOID)m_Adapter->QueryLiveOrCachedEld(m_PortId, &eld, NULL);

    if (TryAcquireStreamSlot() != 0) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    CMiniportWaveRTStream *s = new (NonPagedPoolNx) CMiniportWaveRTStream(this, PortStream);
    if (s == NULL) {
        ReleaseStreamSlot();
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    NTSTATUS status = s->Init(DataFormat);
    if (!NT_SUCCESS(status)) {
        s->Release();
        return status;
    }

    *Stream = static_cast<PMINIPORTWAVERTSTREAM>(s);
    return STATUS_SUCCESS;
}

/* =========================================================================
 * CMiniportWaveRTStream Implementation
 * ========================================================================= */

CMiniportWaveRTStream::CMiniportWaveRTStream(
    _In_ CMiniportWaveRT *Miniport,
    _In_ PPORTWAVERTSTREAM PortStream
)
    : m_RefCount(1),
      m_Miniport(Miniport),
      m_PortStream(PortStream),
      m_DmaCh(NULL),
      m_State(KSSTATE_STOP),
      m_DisplayStreamConfigured(FALSE),
      m_SampleRateHz(48000),
      m_Channels(2),
      m_ValidBits(16),
      m_ContainerBits(16),
      m_ClientBlockAlign(4),
      m_ChannelMask(KSAUDIO_SPEAKER_STEREO),
      m_CeaChannelAlloc(0),
      m_ClientMdl(NULL),
      m_ClientVa(NULL),
      m_ClientRingBytes(0),
      m_ClientRingFrames(0),
      m_ShadowVa(NULL),
      m_ShadowPhys(0),
      m_ShadowRingBytes(0),
      m_ScbVa(NULL),
      m_ScbPhys(0),
      m_NotificationCount(0),
      m_SubSlicesPerNotify(VC7AUD_SUBSLICES_PER_NOTIFY),
      m_ScbCount(0),
      m_FramesPerScb(0),
      m_ShadowBytesPerScb(0),
      m_LastShadowBytePos(0),
      m_ResumeStartSlice(0),
      m_ResumeIntraBytes(0),
      m_FormattedUpToSeq(0),
      m_CompletedSeq(0),
      m_LastNotifiedPeriod(0)
{
    KeInitializeSpinLock(&m_EventLock);
    RtlZeroMemory(m_NotifyEvents, sizeof(m_NotifyEvents));
    RtlZeroMemory(&m_IecState, sizeof(m_IecState));

    if (m_Miniport != NULL) {
        m_Miniport->AddRef();
        m_DmaCh = m_Miniport->GetAdapter()->GetDmaChannel(m_Miniport->GetPortId());
    }
    if (m_PortStream != NULL) {
        m_PortStream->AddRef();
    }
}

CMiniportWaveRTStream::~CMiniportWaveRTStream()
{
    (VOID)SetState(KSSTATE_STOP);
    FreeBuffersInternal(m_ClientMdl, m_ClientRingBytes);

    if (m_PortStream != NULL) {
        m_PortStream->Release();
        m_PortStream = NULL;
    }
    if (m_Miniport != NULL) {
        m_Miniport->ReleaseStreamSlot();
        m_Miniport->Release();
        m_Miniport = NULL;
    }
}

NTSTATUS
CMiniportWaveRTStream::Init(
    _In_ PKSDATAFORMAT DataFormat
)
{
    if (m_Miniport == NULL || m_PortStream == NULL || m_DmaCh == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    return SetFormat(DataFormat);
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRTStream::QueryInterface(
    _In_ REFIID InterfaceId,
    _COM_Outptr_ PVOID *Interface
)
{
    if (Interface == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    if (IsEqualGUIDAligned(InterfaceId, IID_IUnknown) ||
        IsEqualGUIDAligned(InterfaceId, IID_IMiniportWaveRTStream) ||
        IsEqualGUIDAligned(InterfaceId, IID_IMiniportWaveRTStreamNotification)) {
        *Interface = static_cast<PMINIPORTWAVERTSTREAMNOTIFICATION>(this);
        AddRef();
        return STATUS_SUCCESS;
    }

    *Interface = NULL;
    return STATUS_INVALID_PARAMETER;
}

STDMETHODIMP_(ULONG)
CMiniportWaveRTStream::AddRef()
{
    return (ULONG)InterlockedIncrement(&m_RefCount);
}

STDMETHODIMP_(ULONG)
CMiniportWaveRTStream::Release()
{
    ULONG count = (ULONG)InterlockedDecrement(&m_RefCount);
    if (count == 0) {
        delete this;
    }
    return count;
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRTStream::SetFormat(
    _In_ PKSDATAFORMAT DataFormat
)
{
    /* Reject format changes once buffers are allocated or stream has left KSSTATE_STOP */
    if (ReadStateSafe() != KSSTATE_STOP || m_ClientMdl != NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    ULONG rateHz = 0;
    ULONG channels = 0;
    ULONG validBits = 0;
    ULONG containerBits = 0;
    DWORD chMask = 0;

    NTSTATUS status = m_Miniport->ValidateWaveFormat(
        DataFormat,
        &rateHz,
        &channels,
        &validBits,
        &containerBits,
        &chMask);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    m_SampleRateHz      = rateHz;
    m_Channels          = channels;
    m_ValidBits         = validBits;
    m_ContainerBits     = containerBits;
    m_ClientBlockAlign  = channels * (containerBits / 8UL);
    m_ChannelMask       = chMask;
    m_CeaChannelAlloc   = Vc7AudChannelMaskToCeaAlloc(channels, chMask);

    Vc7AudIec958Init(&m_IecState, m_SampleRateHz, m_Channels, m_ValidBits, m_ContainerBits, m_CeaChannelAlloc);
    return STATUS_SUCCESS;
}

NTSTATUS
CMiniportWaveRTStream::AllocateBuffersInternal(
    _In_ ULONG NotificationCount,
    _In_ ULONG RequestedSize,
    _Out_ PMDL *AudioBufferMdl,
    _Out_ ULONG *ActualSize,
    _Out_ ULONG *OffsetFromFirstPage,
    _Out_ MEMORY_CACHING_TYPE *CacheType
)
{
    if (AudioBufferMdl == NULL || ActualSize == NULL ||
        OffsetFromFirstPage == NULL || CacheType == NULL ||
        RequestedSize == 0 || RequestedSize > 4UL * 1024UL * 1024UL ||
        NotificationCount > 16UL) {
        return STATUS_INVALID_PARAMETER;
    }

    *AudioBufferMdl      = NULL;
    *ActualSize          = 0;
    *OffsetFromFirstPage = 0;
    *CacheType           = MmWriteCombined;

    if (m_ClientMdl != NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    ULONG notifyPeriods = (NotificationCount >= 1UL) ? NotificationCount : 2UL;
    ULONG subSlices     = VC7AUD_SUBSLICES_PER_NOTIFY; /* 4 slices per notification period */
    ULONG totalScbs     = notifyPeriods * subSlices;
    while (totalScbs > VC7AUD_MAX_SCBS && subSlices > 1UL) {
        subSlices >>= 1;
        totalScbs = notifyPeriods * subSlices;
    }

    /*
     * ActualSize must be an exact multiple of PAGE_SIZE (for WaveRT mapping) AND
     * ClientBlockAlign * totalScbs (so every SCB has an identical integer frame count).
     */
    ULONG scbFrameGroupBytes = m_ClientBlockAlign * totalScbs;
    ULONG allocGranularity   = Vc7AudLcm(PAGE_SIZE, scbFrameGroupBytes);
    ULONG actualBytes        = RequestedSize;
    if (actualBytes < allocGranularity) {
        actualBytes = allocGranularity;
    }
    actualBytes = ((actualBytes + allocGranularity - 1UL) / allocGranularity) * allocGranularity;
    if (actualBytes > 4UL * 1024UL * 1024UL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ULONG totalFrames       = actualBytes / m_ClientBlockAlign;
    ULONG framesPerScb      = totalFrames / totalScbs;
    ULONG shadowRingBytes   = totalFrames * m_Channels * sizeof(ULONG);
    ULONG shadowBytesPerScb = framesPerScb * m_Channels * sizeof(ULONG);
    SIZE_T shadowAllocBytes = ROUND_TO_PAGES(shadowRingBytes);

    if (framesPerScb == 0 || (shadowBytesPerScb & 0xFUL) != 0) {
        return STATUS_INVALID_PARAMETER;
    }

    PHYSICAL_ADDRESS highAddr;
    highAddr.QuadPart = 0xFFFFFFFFFFLL;

    PMDL clientMdl = m_PortStream->AllocatePagesForMdl(highAddr, actualBytes);
    if (clientMdl == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    PVOID clientVa = m_PortStream->MapAllocatedPages(clientMdl, MmWriteCombined);
    if (clientVa == NULL) {
        m_PortStream->FreePagesFromMdl(clientMdl);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ULONGLONG shadowPhys = 0;
    PULONG shadowVa = (PULONG)Vc7AudAllocContiguous40Bit(
        shadowAllocBytes,
        PAGE_READWRITE | PAGE_WRITECOMBINE,
        &shadowPhys);
    if (shadowVa == NULL) {
        m_PortStream->UnmapAllocatedPages(clientVa, clientMdl);
        m_PortStream->FreePagesFromMdl(clientMdl);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    ULONGLONG scbPhys = 0;
    PVC7_DMA4_SCB scbVa = (PVC7_DMA4_SCB)Vc7AudAllocContiguous40Bit(
        PAGE_SIZE,
        PAGE_READWRITE | PAGE_NOCACHE,
        &scbPhys);
    if (scbVa == NULL) {
        Vc7AudFreeContiguous40Bit(shadowVa);
        m_PortStream->UnmapAllocatedPages(clientVa, clientMdl);
        m_PortStream->FreePagesFromMdl(clientMdl);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    m_ClientMdl          = clientMdl;
    m_ClientVa           = (PUCHAR)clientVa;
    m_ClientRingBytes    = actualBytes;
    m_ClientRingFrames   = totalFrames;
    m_ShadowVa           = shadowVa;
    m_ShadowPhys         = shadowPhys;
    m_ShadowRingBytes    = shadowRingBytes;
    m_ScbVa              = scbVa;
    m_ScbPhys            = scbPhys;
    m_NotificationCount  = NotificationCount;
    m_SubSlicesPerNotify = subSlices;
    m_ScbCount           = totalScbs;
    m_FramesPerScb       = framesPerScb;
    m_ShadowBytesPerScb  = shadowBytesPerScb;

    *AudioBufferMdl      = clientMdl;
    *ActualSize          = actualBytes;
    *OffsetFromFirstPage = 0;
    *CacheType           = MmWriteCombined;
    return STATUS_SUCCESS;
}

VOID
CMiniportWaveRTStream::FreeBuffersInternal(
    _In_opt_ PMDL AudioBufferMdl,
    _In_ ULONG BufferSize
)
{
    UNREFERENCED_PARAMETER(BufferSize);

    if (ReadStateSafe() != KSSTATE_STOP) {
        (VOID)SetState(KSSTATE_STOP);
    }

    KIRQL oldIrql;
    KeAcquireSpinLock(&m_EventLock, &oldIrql);
    RtlZeroMemory(m_NotifyEvents, sizeof(m_NotifyEvents));
    KeReleaseSpinLock(&m_EventLock, oldIrql);

    if (m_ScbVa != NULL) {
        Vc7AudFreeContiguous40Bit(m_ScbVa);
        m_ScbVa   = NULL;
        m_ScbPhys = 0;
    }

    if (m_ShadowVa != NULL) {
        Vc7AudFreeContiguous40Bit(m_ShadowVa);
        m_ShadowVa        = NULL;
        m_ShadowPhys      = 0;
        m_ShadowRingBytes = 0;
    }

    PMDL mdlToFree = (m_ClientMdl != NULL) ? m_ClientMdl : AudioBufferMdl;
    if (m_ClientVa != NULL && mdlToFree != NULL) {
        m_PortStream->UnmapAllocatedPages(m_ClientVa, mdlToFree);
        m_ClientVa = NULL;
    }
    if (mdlToFree != NULL) {
        m_PortStream->FreePagesFromMdl(mdlToFree);
    }
    m_ClientMdl         = NULL;
    m_ClientRingBytes   = 0;
    m_ClientRingFrames  = 0;
    m_ScbCount          = 0;
    m_FramesPerScb      = 0;
    m_ShadowBytesPerScb = 0;
    ResetPositionTracking();
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRTStream::AllocateAudioBuffer(
    _In_ ULONG RequestedSize,
    _Out_ PMDL *AudioBufferMdl,
    _Out_ ULONG *ActualSize,
    _Out_ ULONG *OffsetFromFirstPage,
    _Out_ MEMORY_CACHING_TYPE *CacheType
)
{
    return AllocateBuffersInternal(
        0,
        RequestedSize,
        AudioBufferMdl,
        ActualSize,
        OffsetFromFirstPage,
        CacheType);
}

STDMETHODIMP_(VOID)
CMiniportWaveRTStream::FreeAudioBuffer(
    _In_opt_ PMDL AudioBufferMdl,
    _In_ ULONG BufferSize
)
{
    FreeBuffersInternal(AudioBufferMdl, BufferSize);
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRTStream::AllocateBufferWithNotification(
    _In_ ULONG NotificationCount,
    _In_ ULONG RequestedSize,
    _Out_ PMDL *AudioBufferMdl,
    _Out_ ULONG *ActualSize,
    _Out_ ULONG *OffsetFromFirstPage,
    _Out_ MEMORY_CACHING_TYPE *CacheType
)
{
    if (NotificationCount == 0) {
        return STATUS_INVALID_PARAMETER;
    }
    return AllocateBuffersInternal(
        NotificationCount,
        RequestedSize,
        AudioBufferMdl,
        ActualSize,
        OffsetFromFirstPage,
        CacheType);
}

STDMETHODIMP_(VOID)
CMiniportWaveRTStream::FreeBufferWithNotification(
    _In_ PMDL AudioBufferMdl,
    _In_ ULONG BufferSize
)
{
    FreeBuffersInternal(AudioBufferMdl, BufferSize);
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRTStream::RegisterNotificationEvent(
    _In_ PKEVENT NotificationEvent
)
{
    if (NotificationEvent == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    KIRQL oldIrql;
    NTSTATUS status = STATUS_INSUFFICIENT_RESOURCES;
    KeAcquireSpinLock(&m_EventLock, &oldIrql);
    for (ULONG i = 0; i < VC7AUD_MAX_NOTIFY_EVENTS; i++) {
        if (m_NotifyEvents[i] == NotificationEvent) {
            status = STATUS_SUCCESS;
            break;
        }
    }
    if (!NT_SUCCESS(status)) {
        for (ULONG i = 0; i < VC7AUD_MAX_NOTIFY_EVENTS; i++) {
            if (m_NotifyEvents[i] == NULL) {
                m_NotifyEvents[i] = NotificationEvent;
                status = STATUS_SUCCESS;
                break;
            }
        }
    }
    KeReleaseSpinLock(&m_EventLock, oldIrql);
    return status;
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRTStream::UnregisterNotificationEvent(
    _In_ PKEVENT NotificationEvent
)
{
    if (NotificationEvent == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    KIRQL oldIrql;
    NTSTATUS status = STATUS_NOT_FOUND;
    KeAcquireSpinLock(&m_EventLock, &oldIrql);
    for (ULONG i = 0; i < VC7AUD_MAX_NOTIFY_EVENTS; i++) {
        if (m_NotifyEvents[i] == NotificationEvent) {
            m_NotifyEvents[i] = NULL;
            status = STATUS_SUCCESS;
            break;
        }
    }
    KeReleaseSpinLock(&m_EventLock, oldIrql);
    return status;
}

STDMETHODIMP_(VOID)
CMiniportWaveRTStream::GetHWLatency(
    _Out_ KSRTAUDIO_HWLATENCY *hwLatency
)
{
    if (hwLatency != NULL) {
        hwLatency->FifoSize     = 128;
        hwLatency->ChipsetDelay = 0;
        hwLatency->CodecDelay   = 0;
    }
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRTStream::GetPositionRegister(
    _Out_ KSRTAUDIO_HWREGISTER *Register
)
{
    UNREFERENCED_PARAMETER(Register);
    return STATUS_NOT_SUPPORTED;
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRTStream::GetClockRegister(
    _Out_ KSRTAUDIO_HWREGISTER *Register
)
{
    UNREFERENCED_PARAMETER(Register);
    return STATUS_NOT_SUPPORTED;
}

VOID
CMiniportWaveRTStream::FormatSliceIndex(
    _In_ ULONG SliceIdx
)
{
    if (m_ClientVa == NULL || m_ShadowVa == NULL || SliceIdx >= m_ScbCount) {
        return;
    }

    SIZE_T sliceSrcBytes = (SIZE_T)m_FramesPerScb * (SIZE_T)m_ClientBlockAlign;
    SIZE_T sliceDstBytes = (SIZE_T)m_ShadowBytesPerScb;
    SIZE_T clientByteOff = (SIZE_T)SliceIdx * sliceSrcBytes;
    SIZE_T shadowWordOff = (SIZE_T)SliceIdx * (SIZE_T)m_FramesPerScb * (SIZE_T)m_Channels;

    if (clientByteOff + sliceSrcBytes > (SIZE_T)m_ClientRingBytes ||
        (shadowWordOff * sizeof(ULONG)) + sliceDstBytes > (SIZE_T)m_ShadowRingBytes) {
        return;
    }

    Vc7AudIec958FormatFrames(
        &m_IecState,
        m_ClientVa + clientByteOff,
        sliceSrcBytes,
        m_ShadowVa + shadowWordOff,
        sliceDstBytes,
        m_FramesPerScb);

    if (m_DmaCh != NULL) {
        InterlockedAdd64(&m_DmaCh->FormattedFrames, (LONG64)m_FramesPerScb);
    }
}

VOID
CMiniportWaveRTStream::LatchPausedShadowBytePos(
    _In_ ULONGLONG Pos
)
{
    if (m_ShadowRingBytes == 0UL || m_Channels == 0UL) {
        InterlockedExchange64(&m_LastShadowBytePos, 0);
        return;
    }

    ULONG frameShadowBytes = m_Channels * (ULONG)sizeof(ULONG);
    ULONG alignUnit        = Vc7AudLcm(16UL, frameShadowBytes);
    ULONGLONG alignedPos   = ((Pos + (ULONGLONG)alignUnit - 1ULL) / (ULONGLONG)alignUnit) * (ULONGLONG)alignUnit;
    if (alignedPos >= (ULONGLONG)m_ShadowRingBytes) {
        alignedPos = 0ULL;
    }
    InterlockedExchange64(&m_LastShadowBytePos, (LONGLONG)alignedPos);
}

VOID
CMiniportWaveRTStream::PrepareShadowRingForStart()
{
    __dmb(_ARM64_BARRIER_OSH);
    Vc7AudIec958Init(
        &m_IecState,
        m_SampleRateHz,
        m_Channels,
        m_ValidBits,
        m_ContainerBits,
        m_CeaChannelAlloc);

    if (m_ScbCount == 0UL || m_ShadowBytesPerScb == 0UL ||
        m_ShadowRingBytes == 0UL || m_Channels == 0UL || m_FramesPerScb == 0UL) {
        ResetPositionTracking();
        return;
    }

    ULONG frameShadowBytes = m_Channels * (ULONG)sizeof(ULONG);
    ULONG alignUnit        = Vc7AudLcm(16UL, frameShadowBytes);
    ULONGLONG pausedPos    = (ULONGLONG)InterlockedCompareExchange64(&m_LastShadowBytePos, 0, 0);
    ULONGLONG alignedPos   = ((pausedPos + (ULONGLONG)alignUnit - 1ULL) / (ULONGLONG)alignUnit) * (ULONGLONG)alignUnit;
    if (alignedPos >= (ULONGLONG)m_ShadowRingBytes) {
        alignedPos = 0ULL;
    }

    ULONG startSlice      = (ULONG)((alignedPos / (ULONGLONG)m_ShadowBytesPerScb) % (ULONGLONG)m_ScbCount);
    ULONG intraSliceBytes = (ULONG)(alignedPos % (ULONGLONG)m_ShadowBytesPerScb);
    ULONG intraFrames     = intraSliceBytes / frameShadowBytes;

    m_ResumeStartSlice = startSlice;
    m_ResumeIntraBytes = intraSliceBytes;

    /*
     * Align IEC60958 192-frame block phase so the exact first frame transmitted
     * after MAI FIFO reset (at startSlice + intraFrames) starts with B-preamble
     * (FrameMod192 == 0), while formatting all slices in cyclic playback order.
     */
    ULONG startSliceMod192 = (192UL - (intraFrames % 192UL)) % 192UL;
    m_IecState.FrameMod192 = startSliceMod192;
    for (ULONG k = 0UL; k < m_ScbCount; k++) {
        FormatSliceIndex((startSlice + k) % m_ScbCount);
    }

    /*
     * Lock leadSlices (e.g., 2 slices = 5 ms) ahead of startSlice, and re-align
     * FrameMod192 so DPC continues seamlessly from (startSlice + leadSlices) as
     * the client populates subsequent segments of the WaveRT ring.
     */
    ULONG leadSlices       = (m_ScbCount >= 4UL) ? 2UL : 1UL;
    m_IecState.FrameMod192 = (startSliceMod192 + (leadSlices * m_FramesPerScb)) % 192UL;
    m_CompletedSeq         = (ULONGLONG)startSlice;
    m_FormattedUpToSeq     = (ULONGLONG)startSlice + (ULONGLONG)leadSlices;
    m_LastNotifiedPeriod   = (m_SubSlicesPerNotify > 0UL)
                                 ? ((ULONGLONG)startSlice / (ULONGLONG)m_SubSlicesPerNotify)
                                 : 0ULL;
    InterlockedExchange64(&m_LastShadowBytePos, (LONGLONG)alignedPos);
}

VOID
CMiniportWaveRTStream::FormatFullShadowRing()
{
    ResetResumePosition();
    PrepareShadowRingForStart();
}

VOID
CMiniportWaveRTStream::OnDmaDpc(
    _In_ PVC7AUD_DMA_CHANNEL Ch
)
{
    if (m_State != KSSTATE_RUN || m_ScbCount == 0 || m_ShadowBytesPerScb == 0) {
        return;
    }

    ULONG curSlice  = Vc7AudDmaQueryCurrentSlice(Ch, this);
    ULONG prevSlice = (ULONG)(m_CompletedSeq % (ULONGLONG)m_ScbCount);
    ULONG delta     = (curSlice + m_ScbCount - prevSlice) % m_ScbCount;

    if (delta == 0) {
        return;
    }

    InterlockedExchange64(
        &m_LastShadowBytePos,
        (LONGLONG)((ULONGLONG)curSlice * (ULONGLONG)m_ShadowBytesPerScb));

    m_CompletedSeq += (ULONGLONG)delta;

    const ULONGLONG leadSlices = (m_ScbCount >= 4UL) ? 2ULL : 1ULL;
    if (m_CompletedSeq > m_FormattedUpToSeq) {
        /* DPC fell behind live DMA read pointer */
        InterlockedIncrement(&Ch->UnderrunCount);
        ULONGLONG missedSlices = m_CompletedSeq - m_FormattedUpToSeq;
        m_IecState.FrameMod192 = (ULONG)(
            ((ULONGLONG)m_IecState.FrameMod192 + missedSlices * (ULONGLONG)m_FramesPerScb) % 192ULL);
        m_FormattedUpToSeq = m_CompletedSeq;
    }

    BOOLEAN formattedAny = FALSE;
    ULONGLONG targetSeq = m_CompletedSeq + leadSlices;
    if (m_FormattedUpToSeq < targetSeq) {
        __dmb(_ARM64_BARRIER_OSH);
    }
    while (m_FormattedUpToSeq < targetSeq) {
        ULONG idx = (ULONG)(m_FormattedUpToSeq % (ULONGLONG)m_ScbCount);
        FormatSliceIndex(idx);
        m_FormattedUpToSeq++;
        formattedAny = TRUE;
    }

    if (formattedAny) {
        __dsb(_ARM64_BARRIER_SY);
    }

    ULONGLONG curPeriod = m_CompletedSeq / (ULONGLONG)m_SubSlicesPerNotify;
    if (curPeriod > m_LastNotifiedPeriod) {
        m_LastNotifiedPeriod = curPeriod;
        InterlockedIncrement64(&Ch->PeriodCount);

        KeAcquireSpinLockAtDpcLevel(&m_EventLock);
        for (ULONG i = 0; i < VC7AUD_MAX_NOTIFY_EVENTS; i++) {
            if (m_NotifyEvents[i] != NULL) {
                KeSetEvent(m_NotifyEvents[i], IO_SOUND_INCREMENT, FALSE);
            }
        }
        KeReleaseSpinLockFromDpcLevel(&m_EventLock);
    }
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRTStream::SetState(
    _In_ KSSTATE NewState
)
{
    KIRQL oldIrql;
    KSSTATE curState = ReadStateSafe();
    CVc7AudAdapter *adapter = (m_Miniport != NULL) ? m_Miniport->GetAdapter() : NULL;
    ULONG portId            = (m_Miniport != NULL) ? m_Miniport->GetPortId() : 0UL;

    if (NewState == curState) {
        if (NewState == KSSTATE_STOP) {
            ResetResumePosition();
            if (m_DisplayStreamConfigured) {
                if (adapter != NULL) {
                    (VOID)adapter->DisplayControlStream(portId, FALSE, TRUE);
                }
                m_DisplayStreamConfigured = FALSE;
            }
        }
        return STATUS_SUCCESS;
    }

    if (NewState == KSSTATE_RUN) {
        if (m_ClientVa == NULL || m_ShadowVa == NULL || m_ScbVa == NULL ||
            adapter == NULL || m_DmaCh == NULL) {
            return STATUS_INVALID_DEVICE_STATE;
        }
        if (adapter->IsRemoving()) {
            return STATUS_DEVICE_NOT_READY;
        }

        VC7_HDMI_ELD_INFO eld;
        NTSTATUS status = adapter->QueryLiveOrCachedEld(portId, &eld, NULL);
        if (!NT_SUCCESS(status)) {
            return status;
        }

        VC7_HDMI_AUDIO_STREAM_CFG cfg;
        RtlZeroMemory(&cfg, sizeof(cfg));
        cfg.SampleRateHz       = m_SampleRateHz;
        cfg.Channels           = m_Channels;
        cfg.ValidBitsPerSample = m_ValidBits;
        cfg.CeaChannelAlloc    = m_CeaChannelAlloc;

        status = adapter->DisplaySetupStream(portId, &cfg);
        if (!NT_SUCCESS(status)) {
            return status;
        }
        m_DisplayStreamConfigured = TRUE;

        status = adapter->DisplayControlStream(portId, TRUE, TRUE);
        if (!NT_SUCCESS(status)) {
            return status;
        }

        ULONG dreq = (eld.DmaDreq != 0) ? eld.DmaDreq : ((portId == 0) ? 10UL : 17UL);
        ULONGLONG maiPhys = (eld.MaiDataPhysAddr != 0) ?
            eld.MaiDataPhysAddr :
            (0x107C720000ULL + ((portId == 0) ? 0x1CULL : 0x3CULL));

        /* Vc7AudDmaStartStream publishes m_State = KSSTATE_RUN atomically under
         * m_DmaCh->StreamLock alongside ActiveStream + VC7_DMA4_CB/CS. */
        status = Vc7AudDmaStartStream(m_DmaCh, this, dreq, maiPhys);
        if (!NT_SUCCESS(status)) {
            (VOID)adapter->DisplayControlStream(portId, FALSE, TRUE);
            return status;
        }

        return STATUS_SUCCESS;
    }

    /* Transition away from KSSTATE_RUN */
    if (curState == KSSTATE_RUN) {
        if (m_DmaCh != NULL) {
            Vc7AudDmaStopStream(m_DmaCh, this, NewState);
        } else {
            if (NewState == KSSTATE_STOP) {
                ResetResumePosition();
            }
            m_State = NewState;
        }
        if (adapter != NULL && m_DisplayStreamConfigured) {
            (VOID)adapter->DisplayControlStream(portId, FALSE, TRUE);
        }
        if (NewState == KSSTATE_STOP) {
            m_DisplayStreamConfigured = FALSE;
        }
        return STATUS_SUCCESS;
    }

    if (NewState == KSSTATE_STOP) {
        ResetResumePosition();
        m_DisplayStreamConfigured = FALSE;
    }

    if (m_DmaCh != NULL) {
        KeAcquireSpinLock(&m_DmaCh->StreamLock, &oldIrql);
        m_State = NewState;
        KeReleaseSpinLock(&m_DmaCh->StreamLock, oldIrql);
    } else {
        m_State = NewState;
    }
    return STATUS_SUCCESS;
}

STDMETHODIMP_(NTSTATUS)
CMiniportWaveRTStream::GetPosition(
    _Out_ PKSAUDIO_POSITION Position
)
{
    if (Position == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    if (m_ClientRingBytes == 0 || m_Channels == 0) {
        Position->PlayOffset  = 0;
        Position->WriteOffset = 0;
        return STATUS_SUCCESS;
    }

    ULONGLONG shadowPos = 0;
    if (m_DmaCh != NULL) {
        KIRQL oldIrql;
        KeAcquireSpinLock(&m_DmaCh->StreamLock, &oldIrql);
        if (m_State == KSSTATE_RUN && m_DmaCh->ActiveStream == this && m_DmaCh->ChRegs != NULL) {
            shadowPos = Vc7AudDmaQueryShadowBytePos(m_DmaCh, this);
            InterlockedExchange64(&m_LastShadowBytePos, (LONGLONG)shadowPos);
        } else {
            shadowPos = (ULONGLONG)InterlockedCompareExchange64(
                const_cast<volatile LONGLONG *>(&m_LastShadowBytePos), 0, 0);
        }
        KeReleaseSpinLock(&m_DmaCh->StreamLock, oldIrql);
    } else {
        shadowPos = (ULONGLONG)InterlockedCompareExchange64(
            const_cast<volatile LONGLONG *>(&m_LastShadowBytePos), 0, 0);
    }

    ULONGLONG shadowBytesPerFrame = (ULONGLONG)m_Channels * sizeof(ULONG);
    ULONGLONG frameIdx = shadowPos / shadowBytesPerFrame;
    ULONGLONG playOff  = (frameIdx * (ULONGLONG)m_ClientBlockAlign) % (ULONGLONG)m_ClientRingBytes;

    ULONGLONG leadSlices = (m_ScbCount >= 4UL) ? 2ULL : 1ULL;
    ULONGLONG leadBytes  = leadSlices * (ULONGLONG)m_FramesPerScb * (ULONGLONG)m_ClientBlockAlign;
    ULONGLONG writeOff   = (playOff + leadBytes) % (ULONGLONG)m_ClientRingBytes;

    Position->PlayOffset  = playOff;
    Position->WriteOffset = writeOff;
    return STATUS_SUCCESS;
}
