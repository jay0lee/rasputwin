/*
 * RasPutWin - HVS6 Hardware Cursor Sprite Plane (vc7_cursor.c)
 *
 * M1.3: Full 256x256 double-buffered premultiplied ARGB & Monochrome hardware
 * cursor sprite composition as a dedicated second HVS6 plane (0% CPU motion).
 * MaskedColor/XOR-invert cursors return STATUS_NOT_SUPPORTED so win32k cleanly
 * falls back to Color cursors or software composition per WDDM specification.
 *
 * Copyright (c) 2026, RasPutWin Project.
 * SPDX-License-Identifier: BSD-2-Clause-Patent
 */

#include "vc7km.h"

static ULONG
Vc7PremultiplyArgb(
    _In_ ULONG Argb
)
{
    ULONG a = (Argb >> 24) & 0xFFUL;
    ULONG r = (Argb >> 16) & 0xFFUL;
    ULONG g = (Argb >>  8) & 0xFFUL;
    ULONG b = (Argb      ) & 0xFFUL;

    if (a == 0UL) {
        return 0UL;
    }
    if (a == 255UL) {
        return Argb;
    }

    r = (r * a + 127UL) / 255UL;
    g = (g * a + 127UL) / 255UL;
    b = (b * a + 127UL) / 255UL;
    return (a << 24) | (r << 16) | (g << 8) | b;
}

_IRQL_requires_max_(PASSIVE_LEVEL)
static VOID
Vc7WriteRotatedCursorBuffer(
    _Inout_updates_bytes_(VC7_CURSOR_BUF_BYTES) PVOID DstVirt,
    _In_reads_(VC7_CURSOR_MAX_DIM * VC7_CURSOR_MAX_DIM) CONST ULONG *RawPixels,
    _In_ ULONG Width,
    _In_ ULONG Height,
    _In_ D3DKMDT_VIDPN_PRESENT_PATH_ROTATION Rotation
)
{
    PUCHAR dstBase = (PUCHAR)DstVirt;

    if (dstBase == NULL) {
        return;
    }

    RtlZeroMemory(dstBase, VC7_CURSOR_BUF_BYTES);

    if (RawPixels == NULL || Width == 0 || Height == 0 ||
        Width > VC7_CURSOR_MAX_DIM || Height > VC7_CURSOR_MAX_DIM) {
        return;
    }

    switch (Rotation) {
    case D3DKMDT_VPPR_ROTATE90:
        for (ULONG y = 0; y < Height; y++) {
            CONST ULONG *srcRow = RawPixels + ((SIZE_T)y * VC7_CURSOR_MAX_DIM);
            for (ULONG x = 0; x < Width; x++) {
                ULONG dx = y;
                ULONG dy = Width - 1UL - x;
                volatile ULONG *d = (volatile ULONG *)(dstBase + ((SIZE_T)dy * VC7_CURSOR_PITCH) + ((SIZE_T)dx * 4ULL));
                *d = srcRow[x];
            }
        }
        break;
    case D3DKMDT_VPPR_ROTATE180:
        for (ULONG y = 0; y < Height; y++) {
            CONST ULONG *srcRow = RawPixels + ((SIZE_T)y * VC7_CURSOR_MAX_DIM);
            ULONG dy = Height - 1UL - y;
            for (ULONG x = 0; x < Width; x++) {
                ULONG dx = Width - 1UL - x;
                volatile ULONG *d = (volatile ULONG *)(dstBase + ((SIZE_T)dy * VC7_CURSOR_PITCH) + ((SIZE_T)dx * 4ULL));
                *d = srcRow[x];
            }
        }
        break;
    case D3DKMDT_VPPR_ROTATE270:
        for (ULONG y = 0; y < Height; y++) {
            CONST ULONG *srcRow = RawPixels + ((SIZE_T)y * VC7_CURSOR_MAX_DIM);
            for (ULONG x = 0; x < Width; x++) {
                ULONG dx = Height - 1UL - y;
                ULONG dy = x;
                volatile ULONG *d = (volatile ULONG *)(dstBase + ((SIZE_T)dy * VC7_CURSOR_PITCH) + ((SIZE_T)dx * 4ULL));
                *d = srcRow[x];
            }
        }
        break;
    default:
        for (ULONG y = 0; y < Height; y++) {
            CONST ULONG *srcRow = RawPixels + ((SIZE_T)y * VC7_CURSOR_MAX_DIM);
            PUCHAR dstRow = dstBase + ((SIZE_T)y * VC7_CURSOR_PITCH);
            RtlCopyMemory(dstRow, srcRow, (SIZE_T)Width * sizeof(ULONG));
        }
        break;
    }

    __dsb(_ARM64_BARRIER_SY);
}

_Use_decl_annotations_
VOID
Vc7CursorReapplyRotation(
    PVC7_DEVICE_EXTENSION Ext,
    ULONG SourceId
)
{
    PVC7_SOURCE_STATE src;

    if (Ext == NULL || SourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return;
    }
    src = &Ext->Sources[SourceId];

    /* Lock order: ModeLock (optional caller) -> CursorShapeMutex (PASSIVE_LEVEL) -> HvsLock */
    Vc7AcquireCursorShapeLock(Ext);
    if (src->CursorHasShape && src->CursorVirt[0] != NULL && src->CursorVirt[1] != NULL &&
        src->CursorRawPixels != NULL) {
        KIRQL oldIrql;
        ULONG w;
        ULONG h;
        ULONG backIdx;
        D3DKMDT_VIDPN_PRESENT_PATH_ROTATION rot;

        KeAcquireSpinLock(&Ext->HvsLock, &oldIrql);
        w       = src->CursorWidth;
        h       = src->CursorHeight;
        rot     = src->Rotation;
        backIdx = (src->CursorFrontIdx ^ 1UL) & 1UL;
        KeReleaseSpinLock(&Ext->HvsLock, oldIrql);

        if (w > 0UL && h > 0UL && w <= VC7_CURSOR_MAX_DIM && h <= VC7_CURSOR_MAX_DIM) {
            Vc7WriteRotatedCursorBuffer(src->CursorVirt[backIdx], src->CursorRawPixels, w, h, rot);
            KeAcquireSpinLock(&Ext->HvsLock, &oldIrql);
            src->CursorFrontIdx = backIdx;
            KeReleaseSpinLock(&Ext->HvsLock, oldIrql);
        }
    }
    Vc7ReleaseCursorShapeLock(Ext);
}

static VOID
Vc7CursorRefreshAttachedTargets(
    _Inout_ PVC7_DEVICE_EXTENSION Ext,
    _In_ ULONG SourceId
)
{
    ULONG mask = Ext->Sources[SourceId].AttachedTargetMask;

    if (Ext->FullWddmMode && Ext->Started && !Ext->Removing) {
        __dmb(_ARM64_BARRIER_ISHST);
        (VOID)InterlockedOr(&Ext->PendingHvsFlipMask, (LONG)(1UL << SourceId));
        if (InterlockedCompareExchange(&Ext->InDxgkDpc, 0L, 0L) == 0L) {
            (VOID)KeInsertQueueDpc(&Ext->HvsFlipDpc, NULL, NULL);
        }
        return;
    }

    for (ULONG t = 0; t < VC7_MAX_DISPLAY_TARGETS; t++) {
        if ((mask & (1UL << t)) != 0 && Ext->Targets[t].PoweredOn && !Ext->Targets[t].DpmsOff) {
            Vc7Hvs6UpdateChannelPlanes(Ext, t, SourceId, !Ext->Sources[SourceId].Visible);
        }
    }
}

_Use_decl_annotations_
NTSTATUS
Vc7SetPointerShape(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_SETPOINTERSHAPE *pSetPointerShape
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    PVC7_SOURCE_STATE src;
    ULONG sid;
    ULONG w, h;
    ULONG pitch;
    CONST UCHAR *pix;

    if (ext == NULL || pSetPointerShape == NULL ||
        pSetPointerShape->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }

    sid = pSetPointerShape->VidPnSourceId;
    src = &ext->Sources[sid];
    w   = pSetPointerShape->Width;
    h   = pSetPointerShape->Height;
    pitch = pSetPointerShape->Pitch;
    pix = (CONST UCHAR *)pSetPointerShape->pPixels;

    if (w == 0 || h == 0 || w > VC7_CURSOR_MAX_DIM || h > VC7_CURSOR_MAX_DIM || pix == NULL) {
        return STATUS_INVALID_PARAMETER;
    }

    if (src->CursorVirt[0] == NULL || src->CursorVirt[1] == NULL || src->CursorRawPixels == NULL) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    if (pSetPointerShape->Flags.Color) {
        KIRQL oldIrql;
        ULONG backIdx;
        D3DKMDT_VIDPN_PRESENT_PATH_ROTATION rot;
        if (pitch < (w * 4UL)) {
            return STATUS_INVALID_PARAMETER;
        }
        /* Read pageable win32k pPixels and populate 256 KB WC cursor backbuffer at PASSIVE_LEVEL
         * under CursorShapeMutex; acquire HvsLock (< 0.5 us) strictly for scalar swap. */
        Vc7AcquireCursorShapeLock(ext);
        RtlZeroMemory(src->CursorRawPixels, VC7_CURSOR_BUF_BYTES);
        for (ULONG y = 0; y < h; y++) {
            CONST ULONG *srcRow = (CONST ULONG *)(pix + ((SIZE_T)y * pitch));
            PULONG dstRow = src->CursorRawPixels + ((SIZE_T)y * VC7_CURSOR_MAX_DIM);
            for (ULONG x = 0; x < w; x++) {
                dstRow[x] = Vc7PremultiplyArgb(srcRow[x]);
            }
        }
        KeAcquireSpinLock(&ext->HvsLock, &oldIrql);
        rot     = src->Rotation;
        backIdx = (src->CursorFrontIdx ^ 1UL) & 1UL;
        KeReleaseSpinLock(&ext->HvsLock, oldIrql);

        Vc7WriteRotatedCursorBuffer(src->CursorVirt[backIdx], src->CursorRawPixels, w, h, rot);

        KeAcquireSpinLock(&ext->HvsLock, &oldIrql);
        src->CursorWidth    = w;
        src->CursorHeight   = h;
        src->CursorHotX     = pSetPointerShape->XHot;
        src->CursorHotY     = pSetPointerShape->YHot;
        src->CursorHasShape = TRUE;
        src->CursorFrontIdx = backIdx;
        KeReleaseSpinLock(&ext->HvsLock, oldIrql);
        Vc7ReleaseCursorShapeLock(ext);
    } else if (pSetPointerShape->Flags.Monochrome) {
        KIRQL oldIrql;
        ULONG backIdx;
        D3DKMDT_VIDPN_PRESENT_PATH_ROTATION rot;
        ULONG monoStride = (w + 7UL) / 8UL;
        if (pitch < monoStride) {
            return STATUS_INVALID_PARAMETER;
        }
        /* Pre-scan for unsupported pure-XOR invert pixels BEFORE touching live CursorRawPixels */
        for (ULONG y = 0; y < h; y++) {
            CONST UCHAR *andRow = pix + ((SIZE_T)y * pitch);
            CONST UCHAR *xorRow = pix + (((SIZE_T)h + (SIZE_T)y) * pitch);
            for (ULONG x = 0; x < w; x++) {
                UCHAR maskBit = (UCHAR)(0x80U >> (x & 7UL));
                if ((andRow[x >> 3] & maskBit) != 0U && (xorRow[x >> 3] & maskBit) != 0U) {
                    return STATUS_NOT_SUPPORTED;
                }
            }
        }
        Vc7AcquireCursorShapeLock(ext);
        RtlZeroMemory(src->CursorRawPixels, VC7_CURSOR_BUF_BYTES);
        for (ULONG y = 0; y < h; y++) {
            CONST UCHAR *andRow = pix + ((SIZE_T)y * pitch);
            CONST UCHAR *xorRow = pix + (((SIZE_T)h + (SIZE_T)y) * pitch);
            PULONG dstRow = src->CursorRawPixels + ((SIZE_T)y * VC7_CURSOR_MAX_DIM);
            for (ULONG x = 0; x < w; x++) {
                UCHAR maskBit = (UCHAR)(0x80U >> (x & 7UL));
                BOOLEAN andBit = (andRow[x >> 3] & maskBit) ? TRUE : FALSE;
                BOOLEAN xorBit = (xorRow[x >> 3] & maskBit) ? TRUE : FALSE;
                if (!andBit && !xorBit) {
                    dstRow[x] = 0xFF000000UL; /* Opaque black */
                } else if (!andBit && xorBit) {
                    dstRow[x] = 0xFFFFFFFFUL; /* Opaque white */
                } else {
                    dstRow[x] = 0x00000000UL; /* Transparent */
                }
            }
        }
        KeAcquireSpinLock(&ext->HvsLock, &oldIrql);
        rot     = src->Rotation;
        backIdx = (src->CursorFrontIdx ^ 1UL) & 1UL;
        KeReleaseSpinLock(&ext->HvsLock, oldIrql);

        Vc7WriteRotatedCursorBuffer(src->CursorVirt[backIdx], src->CursorRawPixels, w, h, rot);

        KeAcquireSpinLock(&ext->HvsLock, &oldIrql);
        src->CursorWidth    = w;
        src->CursorHeight   = h;
        src->CursorHotX     = pSetPointerShape->XHot;
        src->CursorHotY     = pSetPointerShape->YHot;
        src->CursorHasShape = TRUE;
        src->CursorFrontIdx = backIdx;
        KeReleaseSpinLock(&ext->HvsLock, oldIrql);
        Vc7ReleaseCursorShapeLock(ext);
    } else {
        /* MaskedColor or unsupported cursor format: win32k will convert cleanly to Color */
        return STATUS_NOT_SUPPORTED;
    }

    Vc7CursorRefreshAttachedTargets(ext, sid);
    return STATUS_SUCCESS;
}

_Use_decl_annotations_
NTSTATUS
Vc7SetPointerPosition(
    VOID *MiniportDeviceContext,
    CONST DXGKARG_SETPOINTERPOSITION *pSetPointerPosition
)
{
    PVC7_DEVICE_EXTENSION ext = (PVC7_DEVICE_EXTENSION)MiniportDeviceContext;
    PVC7_SOURCE_STATE src;
    ULONG sid;

    if (ext == NULL || pSetPointerPosition == NULL ||
        pSetPointerPosition->VidPnSourceId >= VC7_MAX_DISPLAY_TARGETS) {
        return STATUS_INVALID_PARAMETER;
    }

    sid = pSetPointerPosition->VidPnSourceId;
    src = &ext->Sources[sid];
    {
        KIRQL oldIrql;
        KeAcquireSpinLock(&ext->HvsLock, &oldIrql);
        src->CursorVisible = pSetPointerPosition->Flags.Visible ? TRUE : FALSE;
        if (src->CursorVisible) {
            /* Per WDK, dxgkrnl already subtracts XHot/YHot before calling DxgkDdiSetPointerPosition */
            src->CursorX = pSetPointerPosition->X;
            src->CursorY = pSetPointerPosition->Y;
        }
        KeReleaseSpinLock(&ext->HvsLock, oldIrql);
    }

    Vc7CursorRefreshAttachedTargets(ext, sid);
    return STATUS_SUCCESS;
}
