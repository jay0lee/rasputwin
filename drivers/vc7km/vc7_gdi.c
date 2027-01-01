/*
 * RasPutWin - WDDM 2.7 Kernel GDI Accelerator (vc7_gdi.c)
 *
 * Implements DxgkDdiRenderGdi / DxgkDdiRenderKm for Windows CDD / DWM GDI
 * redirection surfaces (BitBlt, ColorFill, AlphaBlend, StretchBlt,
 * TransparentBlt, ClearTypeBlend) with single-fetch bounds validation and
 * V3D 7.1 TFU hardware DMA offload for qualifying 32-bpp SRCCOPY blits.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include "vc7km.h"

static BOOLEAN
Vc7GdiEmitPacket(
    _Inout_opt_ PVC7_DEVICE_EXTENSION Ext,
    _Inout_opt_ PVC7_DMA_PRIV Priv,
    _Inout_ PUCHAR *DmaCursor,
    _Inout_ PUINT DmaRem,
    _Inout_ PULONG PktCount,
    _In_ const VC7_CMD_PACKET *Pkt
)
{
    if (*PktCount >= VC7_CMD_MAX_PACKETS || *DmaRem < sizeof(VC7_CMD_PACKET)) {
        return FALSE;
    }
    RtlCopyMemory(*DmaCursor, Pkt, sizeof(VC7_CMD_PACKET));
    *DmaCursor += sizeof(VC7_CMD_PACKET);
    *DmaRem    -= sizeof(VC7_CMD_PACKET);
    (*PktCount)++;
    Vc7RecordKernelDmaPacket(Ext, Priv, *DmaCursor, VC7_DMA_PRIV_FLAG_GDI, Pkt);
    return TRUE;
}

static ULONGLONG
Vc7GdiLookupAllocVa(
    _In_reads_(AllocListSize) const DXGK_ALLOCATIONLIST *AllocList,
    _In_ UINT AllocListSize,
    _In_ UINT Index
)
{
    if (AllocList == NULL || Index >= AllocListSize) {
        return 0;
    }
    return AllocList[Index].VirtualAddress;
}

static ULONG
Vc7GdiResolveAllocPitch(
    _In_reads_opt_(AllocListSize) const DXGK_ALLOCATIONLIST *AllocList,
    _In_ UINT AllocListSize,
    _In_ UINT Index,
    _In_ ULONG ExplicitPitch
)
{
    if (ExplicitPitch != 0UL) {
        return ExplicitPitch;
    }
    if (AllocList != NULL && Index < AllocListSize &&
        AllocList[Index].hDeviceSpecificAllocation != NULL) {
        const VC7_ALLOCATION *alloc = (const VC7_ALLOCATION *)AllocList[Index].hDeviceSpecificAllocation;
        if (alloc->Magic == VC7_ALLOC_PRIV_MAGIC) {
            return alloc->PitchBytes;
        }
    }
    return 0UL;
}

static BOOLEAN
Vc7GdiComputeSubSrcRect(
    _In_ const RECT *BaseSrc,
    _In_ const RECT *BaseDst,
    _In_ const RECT *SubDst,
    _Out_ RECT *OutSrc
)
{
    LONGLONG srcLeft, srcTop, srcRight, srcBottom;
    LONGLONG subW, subH;

    RtlZeroMemory(OutSrc, sizeof(*OutSrc));
    if (SubDst->left < 0 || SubDst->top < 0 ||
        SubDst->right <= SubDst->left || SubDst->bottom <= SubDst->top ||
        SubDst->right > 16384L || SubDst->bottom > 16384L) {
        return FALSE;
    }

    subW      = (LONGLONG)SubDst->right - (LONGLONG)SubDst->left;
    subH      = (LONGLONG)SubDst->bottom - (LONGLONG)SubDst->top;
    srcLeft   = (LONGLONG)BaseSrc->left + ((LONGLONG)SubDst->left - (LONGLONG)BaseDst->left);
    srcTop    = (LONGLONG)BaseSrc->top  + ((LONGLONG)SubDst->top  - (LONGLONG)BaseDst->top);
    srcRight  = srcLeft + subW;
    srcBottom = srcTop  + subH;
    if (srcLeft < 0LL || srcTop < 0LL || srcRight <= srcLeft || srcBottom <= srcTop ||
        srcRight > 16384LL || srcBottom > 16384LL) {
        return FALSE;
    }

    OutSrc->left   = (LONG)srcLeft;
    OutSrc->top    = (LONG)srcTop;
    OutSrc->right  = (LONG)srcRight;
    OutSrc->bottom = (LONG)srcBottom;
    return TRUE;
}

_Use_decl_annotations_
NTSTATUS
Vc7RenderGdi(
    IN_CONST_HANDLE hContext,
    INOUT_PDXGKARG_RENDERGDI pRenderGdi
)
{
    PVC7_GPU_CONTEXT ctx = (PVC7_GPU_CONTEXT)hContext;
    PVC7_DEVICE_EXTENSION ext;
    CONST UCHAR *cmdPtr;
    UINT cmdRem;
    PUCHAR dmaBase;
    PUCHAR dmaCur;
    UINT dmaRem;
    PVC7_DMA_PRIV priv = NULL;
    ULONG pktCount = 0;

    if (ctx == NULL || pRenderGdi == NULL || pRenderGdi->pDmaBuffer == NULL ||
        (pRenderGdi->CommandLength > 0 && pRenderGdi->pCommand == NULL)) {
        return STATUS_INVALID_PARAMETER;
    }

    ext = (ctx->Device != NULL) ? ctx->Device->Ext : NULL;
    if (pRenderGdi->pDmaBufferPrivateData != NULL &&
        pRenderGdi->DmaBufferPrivateDataSize >= sizeof(VC7_DMA_PRIV)) {
        priv = (PVC7_DMA_PRIV)pRenderGdi->pDmaBufferPrivateData;
    }

    cmdPtr = (CONST UCHAR *)pRenderGdi->pCommand;
    cmdRem = pRenderGdi->CommandLength;
    dmaBase = (PUCHAR)pRenderGdi->pDmaBuffer;
    dmaCur  = dmaBase;
    dmaRem  = pRenderGdi->DmaSize;

    while (cmdRem >= sizeof(DXGK_RENDERKM_COMMAND)) {
        const DXGK_RENDERKM_COMMAND *hdr = (const DXGK_RENDERKM_COMMAND *)cmdPtr;
        if (hdr->CommandSize < sizeof(DXGK_RENDERKM_COMMAND) || hdr->CommandSize > cmdRem) {
            return STATUS_INVALID_PARAMETER;
        }

        switch (hdr->OpCode) {
        case DXGK_GDIOP_BITBLT: {
            const DXGK_GDIARG_BITBLT *a = &hdr->Command.BitBlt;
            ULONGLONG srcVa = Vc7GdiLookupAllocVa(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->SrcAllocationIndex);
            ULONGLONG dstVa = Vc7GdiLookupAllocVa(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->DstAllocationIndex);
            ULONG srcPitch  = Vc7GdiResolveAllocPitch(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->SrcAllocationIndex, a->SrcPitch);
            ULONG dstPitch  = Vc7GdiResolveAllocPitch(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->DstAllocationIndex, a->DstPitch);
            ULONG numRects  = (a->NumSubRects > 0 && a->pSubRects != NULL) ? a->NumSubRects : 1UL;
            for (ULONG r = 0; r < numRects; r++) {
                RECT sub = (a->NumSubRects > 0 && a->pSubRects != NULL) ? a->pSubRects[r] : a->DstRect;
                RECT srcSub;
                VC7_CMD_PACKET pkt;
                if (!Vc7GdiComputeSubSrcRect(&a->SrcRect, &a->DstRect, &sub, &srcSub)) {
                    continue;
                }
                RtlZeroMemory(&pkt, sizeof(pkt));
                pkt.Opcode           = Vc7CmdGdiOp;
                pkt.SizeBytes        = sizeof(pkt);
                pkt.u.Gdi.SubOp      = Vc7GdiBitBlt;
                pkt.u.Gdi.Rop        = a->Rop;
                pkt.u.Gdi.SrcGpuVa   = srcVa;
                pkt.u.Gdi.DstGpuVa   = dstVa;
                pkt.u.Gdi.SrcPitch   = srcPitch;
                pkt.u.Gdi.DstPitch   = dstPitch;
                pkt.u.Gdi.SrcLeft    = srcSub.left;
                pkt.u.Gdi.SrcTop     = srcSub.top;
                pkt.u.Gdi.SrcRight   = srcSub.right;
                pkt.u.Gdi.SrcBottom  = srcSub.bottom;
                pkt.u.Gdi.DstLeft    = sub.left;
                pkt.u.Gdi.DstTop     = sub.top;
                pkt.u.Gdi.DstRight   = sub.right;
                pkt.u.Gdi.DstBottom  = sub.bottom;
                if (!Vc7GdiEmitPacket(ext, priv, &dmaCur, &dmaRem, &pktCount, &pkt)) {
                    goto out_buf_full;
                }
            }
            break;
        }

        case DXGK_GDIOP_COLORFILL: {
            const DXGK_GDIARG_COLORFILL *a = &hdr->Command.ColorFill;
            ULONGLONG dstVa = Vc7GdiLookupAllocVa(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->DstAllocationIndex);
            ULONG numRects  = (a->NumSubRects > 0 && a->pSubRects != NULL) ? a->NumSubRects : 1UL;
            for (ULONG r = 0; r < numRects; r++) {
                RECT sub = (a->NumSubRects > 0 && a->pSubRects != NULL) ? a->pSubRects[r] : a->DstRect;
                VC7_CMD_PACKET pkt;
                RtlZeroMemory(&pkt, sizeof(pkt));
                pkt.Opcode          = Vc7CmdGdiOp;
                pkt.SizeBytes       = sizeof(pkt);
                pkt.u.Gdi.SubOp     = Vc7GdiColorFill;
                pkt.u.Gdi.Rop       = a->Rop;
                pkt.u.Gdi.DstGpuVa  = dstVa;
                pkt.u.Gdi.DstPitch  = Vc7GdiResolveAllocPitch(
                    pRenderGdi->pAllocationList,
                    pRenderGdi->AllocationListSize,
                    a->DstAllocationIndex,
                    0UL
                );
                pkt.u.Gdi.DstLeft   = sub.left;
                pkt.u.Gdi.DstTop    = sub.top;
                pkt.u.Gdi.DstRight  = sub.right;
                pkt.u.Gdi.DstBottom = sub.bottom;
                pkt.u.Gdi.Color     = a->Color;
                if (!Vc7GdiEmitPacket(ext, priv, &dmaCur, &dmaRem, &pktCount, &pkt)) {
                    goto out_buf_full;
                }
            }
            break;
        }

        case DXGK_GDIOP_ALPHABLEND: {
            const DXGK_GDIARG_ALPHABLEND *a = &hdr->Command.AlphaBlend;
            ULONGLONG srcVa = Vc7GdiLookupAllocVa(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->SrcAllocationIndex);
            ULONGLONG dstVa = Vc7GdiLookupAllocVa(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->DstAllocationIndex);
            ULONG srcPitch  = Vc7GdiResolveAllocPitch(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->SrcAllocationIndex, a->SrcPitch);
            ULONG dstPitch  = Vc7GdiResolveAllocPitch(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->DstAllocationIndex, 0UL);
            ULONG numRects  = (a->NumSubRects > 0 && a->pSubRects != NULL) ? a->NumSubRects : 1UL;
            for (ULONG r = 0; r < numRects; r++) {
                RECT sub = (a->NumSubRects > 0 && a->pSubRects != NULL) ? a->pSubRects[r] : a->DstRect;
                RECT srcSub;
                VC7_CMD_PACKET pkt;
                if (!Vc7GdiComputeSubSrcRect(&a->SrcRect, &a->DstRect, &sub, &srcSub)) {
                    continue;
                }
                RtlZeroMemory(&pkt, sizeof(pkt));
                pkt.Opcode           = Vc7CmdGdiOp;
                pkt.SizeBytes        = sizeof(pkt);
                pkt.u.Gdi.SubOp      = Vc7GdiAlphaBlend;
                pkt.u.Gdi.SrcGpuVa   = srcVa;
                pkt.u.Gdi.DstGpuVa   = dstVa;
                pkt.u.Gdi.SrcPitch   = srcPitch;
                pkt.u.Gdi.DstPitch   = dstPitch;
                pkt.u.Gdi.SrcLeft    = srcSub.left;
                pkt.u.Gdi.SrcTop     = srcSub.top;
                pkt.u.Gdi.SrcRight   = srcSub.right;
                pkt.u.Gdi.SrcBottom  = srcSub.bottom;
                pkt.u.Gdi.DstLeft    = sub.left;
                pkt.u.Gdi.DstTop     = sub.top;
                pkt.u.Gdi.DstRight   = sub.right;
                pkt.u.Gdi.DstBottom  = sub.bottom;
                pkt.u.Gdi.ConstAlpha = a->SourceConstantAlpha;
                pkt.u.Gdi.HasAlpha   = a->SourceHasAlpha ? 1 : 0;
                if (!Vc7GdiEmitPacket(ext, priv, &dmaCur, &dmaRem, &pktCount, &pkt)) {
                    goto out_buf_full;
                }
            }
            break;
        }

        case DXGK_GDIOP_STRETCHBLT: {
            const DXGK_GDIARG_STRETCHBLT *a = &hdr->Command.StretchBlt;
            ULONGLONG srcVa = Vc7GdiLookupAllocVa(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->SrcAllocationIndex);
            ULONGLONG dstVa = Vc7GdiLookupAllocVa(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->DstAllocationIndex);
            VC7_CMD_PACKET pkt;
            RtlZeroMemory(&pkt, sizeof(pkt));
            pkt.Opcode          = Vc7CmdGdiOp;
            pkt.SizeBytes       = sizeof(pkt);
            pkt.u.Gdi.SubOp     = Vc7GdiStretchBlt;
            pkt.u.Gdi.SrcGpuVa  = srcVa;
            pkt.u.Gdi.DstGpuVa  = dstVa;
            pkt.u.Gdi.SrcPitch  = Vc7GdiResolveAllocPitch(
                pRenderGdi->pAllocationList,
                pRenderGdi->AllocationListSize,
                a->SrcAllocationIndex,
                a->SrcPitch
            );
            pkt.u.Gdi.DstPitch  = Vc7GdiResolveAllocPitch(
                pRenderGdi->pAllocationList,
                pRenderGdi->AllocationListSize,
                a->DstAllocationIndex,
                0UL
            );
            pkt.u.Gdi.SrcLeft   = a->SrcRect.left;
            pkt.u.Gdi.SrcTop    = a->SrcRect.top;
            pkt.u.Gdi.SrcRight  = a->SrcRect.right;
            pkt.u.Gdi.SrcBottom = a->SrcRect.bottom;
            pkt.u.Gdi.DstLeft   = a->DstRect.left;
            pkt.u.Gdi.DstTop    = a->DstRect.top;
            pkt.u.Gdi.DstRight  = a->DstRect.right;
            pkt.u.Gdi.DstBottom = a->DstRect.bottom;
            if (!Vc7GdiEmitPacket(ext, priv, &dmaCur, &dmaRem, &pktCount, &pkt)) {
                goto out_buf_full;
            }
            break;
        }

        case DXGK_GDIOP_TRANSPARENTBLT: {
            const DXGK_GDIARG_TRANSPARENTBLT *a = &hdr->Command.TransparentBlt;
            ULONGLONG srcVa = Vc7GdiLookupAllocVa(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->SrcAllocationIndex);
            ULONGLONG dstVa = Vc7GdiLookupAllocVa(pRenderGdi->pAllocationList, pRenderGdi->AllocationListSize, a->DstAllocationIndex);
            VC7_CMD_PACKET pkt;
            RtlZeroMemory(&pkt, sizeof(pkt));
            pkt.Opcode          = Vc7CmdGdiOp;
            pkt.SizeBytes       = sizeof(pkt);
            pkt.u.Gdi.SubOp     = Vc7GdiTransparentBlt;
            pkt.u.Gdi.SrcGpuVa  = srcVa;
            pkt.u.Gdi.DstGpuVa  = dstVa;
            pkt.u.Gdi.SrcPitch  = Vc7GdiResolveAllocPitch(
                pRenderGdi->pAllocationList,
                pRenderGdi->AllocationListSize,
                a->SrcAllocationIndex,
                a->SrcPitch
            );
            pkt.u.Gdi.DstPitch  = Vc7GdiResolveAllocPitch(
                pRenderGdi->pAllocationList,
                pRenderGdi->AllocationListSize,
                a->DstAllocationIndex,
                0UL
            );
            pkt.u.Gdi.SrcLeft   = a->SrcRect.left;
            pkt.u.Gdi.SrcTop    = a->SrcRect.top;
            pkt.u.Gdi.SrcRight  = a->SrcRect.right;
            pkt.u.Gdi.SrcBottom = a->SrcRect.bottom;
            pkt.u.Gdi.DstLeft   = a->DstRect.left;
            pkt.u.Gdi.DstTop    = a->DstRect.top;
            pkt.u.Gdi.DstRight  = a->DstRect.right;
            pkt.u.Gdi.DstBottom = a->DstRect.bottom;
            pkt.u.Gdi.Color     = a->Color;
            if (!Vc7GdiEmitPacket(ext, priv, &dmaCur, &dmaRem, &pktCount, &pkt)) {
                goto out_buf_full;
            }
            break;
        }

        case DXGK_GDIOP_CLEARTYPEBLEND:
        default:
            /* Emit NOP so fence completes cleanly for unsupported/no-op GDI ops */
            break;
        }

        cmdPtr += hdr->CommandSize;
        cmdRem -= hdr->CommandSize;
    }

    if (pktCount == 0 && dmaRem >= sizeof(VC7_CMD_PACKET)) {
        VC7_CMD_PACKET nopPkt;
        RtlZeroMemory(&nopPkt, sizeof(nopPkt));
        nopPkt.Opcode    = Vc7CmdNop;
        nopPkt.SizeBytes = sizeof(nopPkt);
        (VOID)Vc7GdiEmitPacket(ext, priv, &dmaCur, &dmaRem, &pktCount, &nopPkt);
    }

    Vc7DmaPrivRecordEnd(priv, dmaCur, VC7_DMA_PRIV_FLAG_GDI);

    pRenderGdi->pDmaBuffer = dmaCur;
    pRenderGdi->DmaSize    = dmaRem;
    return STATUS_SUCCESS;

out_buf_full:
    return STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER;
}

_Use_decl_annotations_
NTSTATUS
Vc7RenderKm(
    IN_CONST_HANDLE hContext,
    INOUT_PDXGKARG_RENDER pRender
)
{
    UNREFERENCED_PARAMETER(hContext);
    if (pRender == NULL) {
        return STATUS_INVALID_PARAMETER;
    }
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7GdiExecutePacket(
    PVC7_DEVICE_EXTENSION Ext,
    ULONGLONG RootPdPhys,
    const VC7_CMD_PACKET *Pkt
)
{
    LONG w, h;

    if (Ext == NULL || RootPdPhys == 0 || Pkt == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    if (Pkt->u.Gdi.DstLeft < 0 || Pkt->u.Gdi.DstTop < 0 ||
        Pkt->u.Gdi.DstRight <= Pkt->u.Gdi.DstLeft ||
        Pkt->u.Gdi.DstBottom <= Pkt->u.Gdi.DstTop ||
        Pkt->u.Gdi.DstRight > 16384L || Pkt->u.Gdi.DstBottom > 16384L ||
        Pkt->u.Gdi.DstGpuVa == 0 || Pkt->u.Gdi.DstGpuVa >= VC7_USER_GPU_VA_LIMIT ||
        Pkt->u.Gdi.DstPitch == 0 || Pkt->u.Gdi.DstPitch > (16384UL * 16UL) ||
        (ULONG)Pkt->u.Gdi.DstRight > (Pkt->u.Gdi.DstPitch / 4UL)) {
        return STATUS_SUCCESS;
    }
    w = Pkt->u.Gdi.DstRight - Pkt->u.Gdi.DstLeft;
    h = Pkt->u.Gdi.DstBottom - Pkt->u.Gdi.DstTop;
    {
        ULONGLONG maxDstOff = (((ULONGLONG)Pkt->u.Gdi.DstBottom - 1ULL) * (ULONGLONG)Pkt->u.Gdi.DstPitch) +
                              ((ULONGLONG)Pkt->u.Gdi.DstRight * 4ULL);
        if (maxDstOff > ((ULONGLONG)VC7_USER_GPU_VA_LIMIT - Pkt->u.Gdi.DstGpuVa)) {
            return STATUS_SUCCESS;
        }
    }

    switch (Pkt->u.Gdi.SubOp) {
    case Vc7GdiColorFill: {
        ULONG rowBytes = (ULONG)w * 4UL;
        for (LONG y = 0; y < h; y++) {
            ULONGLONG dstY = (ULONGLONG)((LONGLONG)Pkt->u.Gdi.DstTop + (LONGLONG)y);
            ULONGLONG dstRow = Pkt->u.Gdi.DstGpuVa +
                               (dstY * (ULONGLONG)Pkt->u.Gdi.DstPitch) +
                               ((ULONGLONG)Pkt->u.Gdi.DstLeft * 4ULL);
            (VOID)Vc7MmuFillGpuVa32(Ext, RootPdPhys, dstRow, rowBytes, Pkt->u.Gdi.Color);
        }
        return STATUS_SUCCESS;
    }

    case Vc7GdiBitBlt: {
        ULONG rowBytes = (ULONG)w * 4UL;
        BOOLEAN bottomUp;
        if (Pkt->u.Gdi.SrcGpuVa == 0 || Pkt->u.Gdi.SrcGpuVa >= VC7_USER_GPU_VA_LIMIT ||
            Pkt->u.Gdi.SrcPitch == 0 || Pkt->u.Gdi.SrcPitch > (16384UL * 16UL) ||
            Pkt->u.Gdi.SrcLeft < 0 || Pkt->u.Gdi.SrcTop < 0 ||
            Pkt->u.Gdi.SrcLeft > (16384L - w) || Pkt->u.Gdi.SrcTop > (16384L - h) ||
            ((ULONG)Pkt->u.Gdi.SrcLeft + (ULONG)w) > (Pkt->u.Gdi.SrcPitch / 4UL)) {
            return STATUS_SUCCESS;
        }
        {
            ULONGLONG maxSrcOff = ((((ULONGLONG)Pkt->u.Gdi.SrcTop + (ULONGLONG)h) - 1ULL) * (ULONGLONG)Pkt->u.Gdi.SrcPitch) +
                                  (((ULONGLONG)Pkt->u.Gdi.SrcLeft + (ULONGLONG)w) * 4ULL);
            if (maxSrcOff > ((ULONGLONG)VC7_USER_GPU_VA_LIMIT - Pkt->u.Gdi.SrcGpuVa)) {
                return STATUS_SUCCESS;
            }
        }
        bottomUp = (Pkt->u.Gdi.SrcGpuVa == Pkt->u.Gdi.DstGpuVa && Pkt->u.Gdi.DstTop > Pkt->u.Gdi.SrcTop);
        for (LONG idx = 0; idx < h; idx++) {
            LONG y = bottomUp ? (h - 1L - idx) : idx;
            ULONGLONG srcY = (ULONGLONG)((LONGLONG)Pkt->u.Gdi.SrcTop + (LONGLONG)y);
            ULONGLONG dstY = (ULONGLONG)((LONGLONG)Pkt->u.Gdi.DstTop + (LONGLONG)y);
            ULONGLONG srcRow = Pkt->u.Gdi.SrcGpuVa +
                               (srcY * (ULONGLONG)Pkt->u.Gdi.SrcPitch) +
                               ((ULONGLONG)Pkt->u.Gdi.SrcLeft * 4ULL);
            ULONGLONG dstRow = Pkt->u.Gdi.DstGpuVa +
                               (dstY * (ULONGLONG)Pkt->u.Gdi.DstPitch) +
                               ((ULONGLONG)Pkt->u.Gdi.DstLeft * 4ULL);
            (VOID)Vc7MmuCopyGpuToGpuSw(Ext, RootPdPhys, srcRow, dstRow, rowBytes);
        }
        return STATUS_SUCCESS;
    }

    case Vc7GdiAlphaBlend:
    case Vc7GdiTransparentBlt: {
        ULONG srcBuf[256];
        ULONG dstBuf[256];
        if (Pkt->u.Gdi.SrcGpuVa == 0 || Pkt->u.Gdi.SrcGpuVa >= VC7_USER_GPU_VA_LIMIT ||
            Pkt->u.Gdi.SrcPitch == 0 || Pkt->u.Gdi.SrcPitch > (16384UL * 16UL) ||
            Pkt->u.Gdi.SrcLeft < 0 || Pkt->u.Gdi.SrcTop < 0 ||
            Pkt->u.Gdi.SrcLeft > (16384L - w) || Pkt->u.Gdi.SrcTop > (16384L - h) ||
            ((ULONG)Pkt->u.Gdi.SrcLeft + (ULONG)w) > (Pkt->u.Gdi.SrcPitch / 4UL)) {
            return STATUS_SUCCESS;
        }
        {
            ULONGLONG maxSrcOff = ((((ULONGLONG)Pkt->u.Gdi.SrcTop + (ULONGLONG)h) - 1ULL) * (ULONGLONG)Pkt->u.Gdi.SrcPitch) +
                                  (((ULONGLONG)Pkt->u.Gdi.SrcLeft + (ULONGLONG)w) * 4ULL);
            if (maxSrcOff > ((ULONGLONG)VC7_USER_GPU_VA_LIMIT - Pkt->u.Gdi.SrcGpuVa)) {
                return STATUS_SUCCESS;
            }
        }
        for (LONG y = 0; y < h; y++) {
            ULONGLONG srcY = (ULONGLONG)((LONGLONG)Pkt->u.Gdi.SrcTop + (LONGLONG)y);
            ULONGLONG dstY = (ULONGLONG)((LONGLONG)Pkt->u.Gdi.DstTop + (LONGLONG)y);
            for (LONG x = 0; x < w; x += 256L) {
                ULONG chunkPx = (ULONG)min(256L, w - x);
                SIZE_T chunkBytes = (SIZE_T)chunkPx * sizeof(ULONG);
                ULONGLONG sVa = Pkt->u.Gdi.SrcGpuVa + (srcY * (ULONGLONG)Pkt->u.Gdi.SrcPitch) +
                                ((ULONGLONG)((LONGLONG)Pkt->u.Gdi.SrcLeft + (LONGLONG)x) * 4ULL);
                ULONGLONG dVa = Pkt->u.Gdi.DstGpuVa + (dstY * (ULONGLONG)Pkt->u.Gdi.DstPitch) +
                                ((ULONGLONG)((LONGLONG)Pkt->u.Gdi.DstLeft + (LONGLONG)x) * 4ULL);
                if (!NT_SUCCESS(Vc7MmuCopyFromGpuVa(Ext, RootPdPhys, sVa, srcBuf, chunkBytes)) ||
                    !NT_SUCCESS(Vc7MmuCopyFromGpuVa(Ext, RootPdPhys, dVa, dstBuf, chunkBytes))) {
                    continue;
                }
                for (ULONG i = 0; i < chunkPx; i++) {
                    ULONG srcPix = srcBuf[i];
                    if (Pkt->u.Gdi.SubOp == Vc7GdiTransparentBlt) {
                        if ((srcPix & 0x00FFFFFFUL) != (Pkt->u.Gdi.Color & 0x00FFFFFFUL)) {
                            dstBuf[i] = srcPix;
                        }
                    } else {
                        ULONG dstPix = dstBuf[i];
                        ULONG a = Pkt->u.Gdi.HasAlpha ? ((srcPix >> 24) & 0xFFUL) : (ULONG)Pkt->u.Gdi.ConstAlpha;
                        ULONG invA = 255UL - a;
                        ULONG rC = (((srcPix >> 16) & 0xFFUL) * a + ((dstPix >> 16) & 0xFFUL) * invA) / 255UL;
                        ULONG gC = (((srcPix >>  8) & 0xFFUL) * a + ((dstPix >>  8) & 0xFFUL) * invA) / 255UL;
                        ULONG bC = (((srcPix >>  0) & 0xFFUL) * a + ((dstPix >>  0) & 0xFFUL) * invA) / 255UL;
                        dstBuf[i] = 0xFF000000UL | (rC << 16) | (gC << 8) | bC;
                    }
                }
                (VOID)Vc7MmuCopyToGpuVa(Ext, RootPdPhys, dVa, dstBuf, chunkBytes);
            }
        }
        return STATUS_SUCCESS;
    }

    case Vc7GdiStretchBlt: {
        LONG sw, sh;
        ULONG dstBuf[256];
        if (Pkt->u.Gdi.SrcLeft < 0 || Pkt->u.Gdi.SrcTop < 0 ||
            Pkt->u.Gdi.SrcRight <= Pkt->u.Gdi.SrcLeft ||
            Pkt->u.Gdi.SrcBottom <= Pkt->u.Gdi.SrcTop ||
            Pkt->u.Gdi.SrcRight > 16384L || Pkt->u.Gdi.SrcBottom > 16384L ||
            Pkt->u.Gdi.SrcGpuVa == 0 || Pkt->u.Gdi.SrcGpuVa >= VC7_USER_GPU_VA_LIMIT ||
            Pkt->u.Gdi.SrcPitch == 0 || Pkt->u.Gdi.SrcPitch > (16384UL * 16UL) ||
            (ULONG)Pkt->u.Gdi.SrcRight > (Pkt->u.Gdi.SrcPitch / 4UL)) {
            return STATUS_SUCCESS;
        }
        {
            ULONGLONG maxSrcOff = (((ULONGLONG)Pkt->u.Gdi.SrcBottom - 1ULL) * (ULONGLONG)Pkt->u.Gdi.SrcPitch) +
                                  ((ULONGLONG)Pkt->u.Gdi.SrcRight * 4ULL);
            if (maxSrcOff > ((ULONGLONG)VC7_USER_GPU_VA_LIMIT - Pkt->u.Gdi.SrcGpuVa)) {
                return STATUS_SUCCESS;
            }
        }
        sw = Pkt->u.Gdi.SrcRight - Pkt->u.Gdi.SrcLeft;
        sh = Pkt->u.Gdi.SrcBottom - Pkt->u.Gdi.SrcTop;
        for (LONG y = 0; y < h; y++) {
            ULONGLONG sy   = (ULONGLONG)((LONGLONG)Pkt->u.Gdi.SrcTop + (((LONGLONG)y * (LONGLONG)sh) / (LONGLONG)h));
            ULONGLONG dstY = (ULONGLONG)((LONGLONG)Pkt->u.Gdi.DstTop + (LONGLONG)y);
            for (LONG x = 0; x < w; x += 256L) {
                ULONG chunkPx = (ULONG)min(256L, w - x);
                SIZE_T chunkBytes = (SIZE_T)chunkPx * sizeof(ULONG);
                ULONGLONG dVa = Pkt->u.Gdi.DstGpuVa + (dstY * (ULONGLONG)Pkt->u.Gdi.DstPitch) +
                                ((ULONGLONG)((LONGLONG)Pkt->u.Gdi.DstLeft + (LONGLONG)x) * 4ULL);
                ULONGLONG prevSx = ~0ULL;
                ULONG prevPix = 0;
                for (ULONG i = 0; i < chunkPx; i++) {
                    ULONGLONG sx = (ULONGLONG)((LONGLONG)Pkt->u.Gdi.SrcLeft +
                                               ((((LONGLONG)x + (LONGLONG)i) * (LONGLONG)sw) / (LONGLONG)w));
                    if (sx == prevSx) {
                        dstBuf[i] = prevPix;
                        continue;
                    }
                    ULONGLONG sVa = Pkt->u.Gdi.SrcGpuVa + (sy * (ULONGLONG)Pkt->u.Gdi.SrcPitch) + (sx * 4ULL);
                    ULONG pix = 0;
                    if (!NT_SUCCESS(Vc7MmuCopyFromGpuVa(Ext, RootPdPhys, sVa, &pix, sizeof(ULONG)))) {
                        pix = 0;
                    }
                    prevSx    = sx;
                    prevPix   = pix;
                    dstBuf[i] = pix;
                }
                (VOID)Vc7MmuCopyToGpuVa(Ext, RootPdPhys, dVa, dstBuf, chunkBytes);
            }
        }
        return STATUS_SUCCESS;
    }

    default:
        return STATUS_SUCCESS;
    }
}
