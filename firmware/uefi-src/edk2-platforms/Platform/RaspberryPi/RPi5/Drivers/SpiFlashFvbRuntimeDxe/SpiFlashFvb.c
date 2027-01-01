/** @file
 *
 *  SPI EEPROM-backed Firmware Volume Block Runtime Driver for Raspberry Pi 5.
 *  Replaces RAM/file-backed VarBlockServiceDxe with direct EL3-mediated SPI
 *  NOR flash persistence (read, 256 B page program, 4 KB sector erase).
 *
 *  Copyright (c) 2018, Andrei Warkentin <andrey.warkentin@gmail.com>
 *  Copyright (c) 2006-2014, Intel Corporation. All rights reserved.
 *  Copyright (c) 2026, RasPutWin Contributors.
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 **/

#include "SpiFlashFvb.h"

#define EFI_FVB2_STATUS \
  (EFI_FVB2_READ_STATUS | EFI_FVB2_WRITE_STATUS | EFI_FVB2_LOCK_STATUS)

STATIC EFI_FW_VOL_INSTANCE  *mFvInstance;

STATIC FV_MEMMAP_DEVICE_PATH mFvMemmapDevicePathTemplate = {
  {
    {
      HARDWARE_DEVICE_PATH,
      HW_MEMMAP_DP,
      {
        (UINT8)(sizeof (MEMMAP_DEVICE_PATH)),
        (UINT8)(sizeof (MEMMAP_DEVICE_PATH) >> 8)
      }
    },
    EfiMemoryMappedIO,
    (EFI_PHYSICAL_ADDRESS)0,
    (EFI_PHYSICAL_ADDRESS)0,
  },
  {
    END_DEVICE_PATH_TYPE,
    END_ENTIRE_DEVICE_PATH_SUBTYPE,
    {
      END_DEVICE_PATH_LENGTH,
      0
    }
  }
};

STATIC CONST UINT8 mInitialFtwWorkingHeader[32] = {
  // EFI_FAULT_TOLERANT_WORKING_BLOCK_HEADER->Signature = gEdkiiWorkingBlockSignatureGuid
  0x2B, 0x29, 0x58, 0x9E, 0x68, 0x7C, 0x7D, 0x49,
  0xA0, 0xCE, 0x65, 0x00, 0xFD, 0x9F, 0x1B, 0x95,
  // Crc:UINT32, WorkingBlockValid:1, WorkingBlockInvalid:1, Reserved
  0x2C, 0xAF, 0x2C, 0x64, 0xFE, 0xFF, 0xFF, 0xFF,
  // WriteQueueSize: UINT64 (0x1000 - 0x20 = 0xFE0)
  0xE0, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

STATIC
EFI_STATUS
SpiSmcLoad4k (
  IN  UINTN  Lba,
  OUT UINT8  *Dst4k
  )
{
  ARM_SMC_ARGS  SmcArgs;
  UINTN         Off;

  ZeroMem (&SmcArgs, sizeof (SmcArgs));
  SmcArgs.Arg0 = RPI5_SMC32_NVRAM_LOAD_4K;
  SmcArgs.Arg1 = Lba;
  ArmCallSmc (&SmcArgs);
  if (SmcArgs.Arg0 != 0) {
    return EFI_DEVICE_ERROR;
  }

  for (Off = 0; Off < SPI_FVB_BLOCK_SIZE; Off += 32U) {
    ZeroMem (&SmcArgs, sizeof (SmcArgs));
    SmcArgs.Arg0 = RPI5_SMC64_NVRAM_GET_STAGE32;
    SmcArgs.Arg1 = Off;
    ArmCallSmc (&SmcArgs);
    CopyMem (Dst4k + Off + 0U,  &SmcArgs.Arg0, sizeof (UINT64));
    CopyMem (Dst4k + Off + 8U,  &SmcArgs.Arg1, sizeof (UINT64));
    CopyMem (Dst4k + Off + 16U, &SmcArgs.Arg2, sizeof (UINT64));
    CopyMem (Dst4k + Off + 24U, &SmcArgs.Arg3, sizeof (UINT64));
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
SpiSmcStageRange (
  IN UINTN        StageOffset,
  IN CONST UINT8  *Src,
  IN UINTN        Length
  )
{
  ARM_SMC_ARGS  SmcArgs;
  UINTN         Pos;
  UINT64        Words[3];

  Pos = 0;
  while (Pos < Length) {
    UINTN Chunk = Length - Pos;
    if (Chunk > 24U) {
      Chunk = 24U;
    }
    ZeroMem (Words, sizeof (Words));
    CopyMem (Words, Src + Pos, Chunk);

    ZeroMem (&SmcArgs, sizeof (SmcArgs));
    SmcArgs.Arg0 = RPI5_SMC64_NVRAM_SET_STAGE24;
    SmcArgs.Arg1 = StageOffset + Pos;
    SmcArgs.Arg2 = Words[0];
    SmcArgs.Arg3 = Words[1];
    SmcArgs.Arg4 = Words[2];
    ArmCallSmc (&SmcArgs);
    if (SmcArgs.Arg0 != 0) {
      return EFI_DEVICE_ERROR;
    }
    Pos += Chunk;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
SpiSmcErase4k (
  IN UINTN  Lba
  )
{
  ARM_SMC_ARGS  SmcArgs;

  ZeroMem (&SmcArgs, sizeof (SmcArgs));
  SmcArgs.Arg0 = RPI5_SMC32_NVRAM_ERASE_4K;
  SmcArgs.Arg1 = Lba;
  ArmCallSmc (&SmcArgs);
  return (SmcArgs.Arg0 == 0) ? EFI_SUCCESS : EFI_DEVICE_ERROR;
}

STATIC
EFI_STATUS
SpiSmcWritePages (
  IN UINTN        Lba,
  IN UINTN        PageOffset,
  IN CONST UINT8  *Src,
  IN UINTN        ByteLen
  )
{
  EFI_STATUS    Status;
  ARM_SMC_ARGS  SmcArgs;

  Status = SpiSmcStageRange (PageOffset, Src, ByteLen);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  ZeroMem (&SmcArgs, sizeof (SmcArgs));
  SmcArgs.Arg0 = RPI5_SMC32_NVRAM_WRITE_PAGES;
  SmcArgs.Arg1 = Lba;
  SmcArgs.Arg2 = PageOffset;
  SmcArgs.Arg3 = ByteLen;
  ArmCallSmc (&SmcArgs);
  return (SmcArgs.Arg0 == 0) ? EFI_SUCCESS : EFI_DEVICE_ERROR;
}

STATIC
EFI_STATUS
FvbGetLbaAddress (
  IN  EFI_LBA  Lba,
  OUT UINTN    *LbaAddress,
  OUT UINTN    *LbaLength,
  OUT UINTN    *NumOfBlocks
  )
{
  UINT32                  NumBlocks;
  UINT32                  BlockLength;
  UINTN                   Offset;
  EFI_LBA                 StartLba;
  EFI_LBA                 NextLba;
  EFI_FV_BLOCK_MAP_ENTRY  *BlockMap;

  StartLba = 0;
  Offset   = 0;
  BlockMap = &(mFvInstance->VolumeHeader.BlockMap[0]);

  while (TRUE) {
    NumBlocks   = BlockMap->NumBlocks;
    BlockLength = BlockMap->Length;

    if (NumBlocks == 0 || BlockLength == 0) {
      return EFI_INVALID_PARAMETER;
    }

    NextLba = StartLba + NumBlocks;
    if (Lba >= StartLba && Lba < NextLba) {
      Offset += (UINTN)MultU64x32 ((Lba - StartLba), BlockLength);
      if (LbaAddress != NULL) {
        *LbaAddress = mFvInstance->FvBase + Offset;
      }
      if (LbaLength != NULL) {
        *LbaLength = BlockLength;
      }
      if (NumOfBlocks != NULL) {
        *NumOfBlocks = (UINTN)(NextLba - Lba);
      }
      return EFI_SUCCESS;
    }

    StartLba = NextLba;
    Offset  += NumBlocks * BlockLength;
    BlockMap++;
  }
}

STATIC
EFI_STATUS
EFIAPI
FvbProtocolGetAttributes (
  IN  CONST EFI_FIRMWARE_VOLUME_BLOCK_PROTOCOL  *This,
  OUT EFI_FVB_ATTRIBUTES_2                      *Attributes
  )
{
  *Attributes = mFvInstance->VolumeHeader.Attributes;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
FvbProtocolSetAttributes (
  IN     CONST EFI_FIRMWARE_VOLUME_BLOCK_PROTOCOL  *This,
  IN OUT EFI_FVB_ATTRIBUTES_2                      *Attributes
  )
{
  EFI_FVB_ATTRIBUTES_2  *AttribPtr;
  EFI_FVB_ATTRIBUTES_2  OldAttributes;
  UINT32                NewStatus;

  AttribPtr     = (EFI_FVB_ATTRIBUTES_2 *)&(mFvInstance->VolumeHeader.Attributes);
  OldAttributes = *AttribPtr;
  NewStatus     = *Attributes & EFI_FVB2_STATUS;

  if ((OldAttributes & EFI_FVB2_LOCK_STATUS) != 0) {
    if ((OldAttributes & EFI_FVB2_STATUS) != NewStatus) {
      return EFI_ACCESS_DENIED;
    }
  }

  *AttribPtr  = (OldAttributes & (~EFI_FVB2_STATUS)) | NewStatus;
  *Attributes = *AttribPtr;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
FvbProtocolGetPhysicalAddress (
  IN  CONST EFI_FIRMWARE_VOLUME_BLOCK_PROTOCOL  *This,
  OUT EFI_PHYSICAL_ADDRESS                      *Address
  )
{
  *Address = mFvInstance->FvBase;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
FvbProtocolGetBlockSize (
  IN  CONST EFI_FIRMWARE_VOLUME_BLOCK_PROTOCOL  *This,
  IN  CONST EFI_LBA                             Lba,
  OUT UINTN                                     *BlockSize,
  OUT UINTN                                     *NumOfBlocks
  )
{
  return FvbGetLbaAddress (Lba, NULL, BlockSize, NumOfBlocks);
}

STATIC
EFI_STATUS
EFIAPI
FvbProtocolRead (
  IN     CONST EFI_FIRMWARE_VOLUME_BLOCK_PROTOCOL  *This,
  IN     CONST EFI_LBA                             Lba,
  IN     CONST UINTN                               Offset,
  IN OUT UINTN                                     *NumBytes,
  IN     UINT8                                     *Buffer
  )
{
  EFI_FVB_ATTRIBUTES_2  Attributes;
  UINTN                 LbaAddress;
  UINTN                 LbaLength;
  EFI_STATUS            Status;

  if ((NumBytes == NULL) || (Buffer == NULL) || (*NumBytes == 0)) {
    return EFI_INVALID_PARAMETER;
  }

  Status = FvbGetLbaAddress (Lba, &LbaAddress, &LbaLength, NULL);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Attributes = mFvInstance->VolumeHeader.Attributes;
  if ((Attributes & EFI_FVB2_READ_STATUS) == 0) {
    return EFI_ACCESS_DENIED;
  }

  if (Offset > LbaLength) {
    return EFI_INVALID_PARAMETER;
  }

  if (LbaLength < (*NumBytes + Offset)) {
    *NumBytes = LbaLength - Offset;
    Status    = EFI_BAD_BUFFER_SIZE;
  }

  CopyMem (Buffer, (VOID *)(LbaAddress + Offset), *NumBytes);
  return Status;
}

STATIC
EFI_STATUS
EFIAPI
FvbProtocolWrite (
  IN     CONST EFI_FIRMWARE_VOLUME_BLOCK_PROTOCOL  *This,
  IN     EFI_LBA                                   Lba,
  IN     UINTN                                     Offset,
  IN OUT UINTN                                     *NumBytes,
  IN     UINT8                                     *Buffer
  )
{
  EFI_FVB_ATTRIBUTES_2  Attributes;
  UINTN                 LbaAddress;
  UINTN                 LbaLength;
  UINT8                 *Shadow;
  BOOLEAN               NeedErase;
  UINTN                 Idx;
  EFI_STATUS            RetStatus;
  EFI_STATUS            SpiStatus;

  if ((NumBytes == NULL) || (Buffer == NULL) || (*NumBytes == 0)) {
    return EFI_INVALID_PARAMETER;
  }

  RetStatus = FvbGetLbaAddress (Lba, &LbaAddress, &LbaLength, NULL);
  if (EFI_ERROR (RetStatus)) {
    return RetStatus;
  }

  Attributes = mFvInstance->VolumeHeader.Attributes;
  if ((Attributes & EFI_FVB2_WRITE_STATUS) == 0) {
    return EFI_ACCESS_DENIED;
  }

  if (Offset > LbaLength) {
    return EFI_INVALID_PARAMETER;
  }

  if (!mFvInstance->SpiReady && EfiAtRuntime ()) {
    return EFI_WRITE_PROTECTED;
  }

  if (LbaLength < (*NumBytes + Offset)) {
    *NumBytes = LbaLength - Offset;
    RetStatus = EFI_BAD_BUFFER_SIZE;
  }

  Shadow = (UINT8 *)LbaAddress;
  if (CompareMem (Shadow + Offset, Buffer, *NumBytes) == 0) {
    return RetStatus;
  }

  NeedErase = FALSE;
  for (Idx = 0; Idx < *NumBytes; Idx++) {
    if ((Shadow[Offset + Idx] & Buffer[Idx]) != Buffer[Idx]) {
      NeedErase = TRUE;
      break;
    }
  }

  CopyMem (Shadow + Offset, Buffer, *NumBytes);

  if (!mFvInstance->SpiReady) {
    // EEPROM < 2026-12-02 or SPI unavailable: PlatformBootManagerAfterConsole() halts boot cleanly.
    return RetStatus;
  }

  if (NeedErase) {
    SpiStatus = SpiSmcErase4k ((UINTN)Lba);
    if (!EFI_ERROR (SpiStatus)) {
      SpiStatus = SpiSmcWritePages ((UINTN)Lba, 0U, Shadow, SPI_FVB_BLOCK_SIZE);
    }
  } else {
    UINTN  PageStart = Offset & ~(SPI_FVB_PAGE_SIZE - 1U);
    UINTN  PageEnd   = (Offset + *NumBytes + (SPI_FVB_PAGE_SIZE - 1U)) & ~(SPI_FVB_PAGE_SIZE - 1U);
    SpiStatus = SpiSmcWritePages ((UINTN)Lba, PageStart, Shadow + PageStart, PageEnd - PageStart);
  }

  if (EFI_ERROR (SpiStatus)) {
    return EFI_DEVICE_ERROR;
  }

  return RetStatus;
}

STATIC
EFI_STATUS
EFIAPI
FvbProtocolEraseBlocks (
  IN CONST EFI_FIRMWARE_VOLUME_BLOCK_PROTOCOL  *This,
  ...
  )
{
  VA_LIST     Args;
  EFI_LBA     StartingLba;
  UINTN       NumOfLba;
  UINTN       LbaAddress;
  UINTN       LbaLength;
  EFI_STATUS  Status;

  VA_START (Args, This);
  for (;;) {
    StartingLba = VA_ARG (Args, EFI_LBA);
    if (StartingLba == EFI_LBA_LIST_TERMINATOR) {
      break;
    }
    NumOfLba = VA_ARG (Args, UINTN);
    if ((StartingLba >= mFvInstance->NumOfBlocks) ||
        (NumOfLba == 0) ||
        (NumOfLba > (mFvInstance->NumOfBlocks - StartingLba))) {
      VA_END (Args);
      return EFI_INVALID_PARAMETER;
    }
  }
  VA_END (Args);

  if ((mFvInstance->VolumeHeader.Attributes & EFI_FVB2_WRITE_STATUS) == 0) {
    return EFI_ACCESS_DENIED;
  }

  if (!mFvInstance->SpiReady && EfiAtRuntime ()) {
    return EFI_WRITE_PROTECTED;
  }

  VA_START (Args, This);
  for (;;) {
    StartingLba = VA_ARG (Args, EFI_LBA);
    if (StartingLba == EFI_LBA_LIST_TERMINATOR) {
      break;
    }
    NumOfLba = VA_ARG (Args, UINTN);
    while (NumOfLba > 0) {
      Status = FvbGetLbaAddress (StartingLba, &LbaAddress, &LbaLength, NULL);
      if (EFI_ERROR (Status)) {
        VA_END (Args);
        return Status;
      }
      if (mFvInstance->SpiReady) {
        Status = SpiSmcErase4k ((UINTN)StartingLba);
        if (EFI_ERROR (Status)) {
          VA_END (Args);
          return EFI_DEVICE_ERROR;
        }
      }
      SetMem ((VOID *)LbaAddress, LbaLength, 0xFF);
      StartingLba++;
      NumOfLba--;
    }
  }
  VA_END (Args);

  return EFI_SUCCESS;
}

STATIC EFI_FW_VOL_BLOCK_DEVICE mFvbDeviceTemplate = {
  NULL,
  {
    FvbProtocolGetAttributes,
    FvbProtocolSetAttributes,
    FvbProtocolGetPhysicalAddress,
    FvbProtocolGetBlockSize,
    FvbProtocolRead,
    FvbProtocolWrite,
    FvbProtocolEraseBlocks,
    NULL
  }
};

STATIC
VOID
EFIAPI
FvbVirtualAddressChangeEvent (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  // VolumeHeader is embedded inside mFvInstance so EraseBlocks(0, ...) wiping
  // the shadow buffer at FvBase to 0xFF never corrupts BlockMap[0] or Attributes.
  EfiConvertPointer (0x0, (VOID **)&mFvInstance->FvBase);
  EfiConvertPointer (0x0, (VOID **)&mFvInstance);
}

STATIC
BOOLEAN
IsVarStoreValid (
  IN CONST EFI_FIRMWARE_VOLUME_HEADER  *FvHdr,
  IN UINTN                             ExpectedLen
  )
{
  UINT16                       Sum;
  CONST VARIABLE_STORE_HEADER  *VarHdr;
  UINT32                       ExpectedVarLen;

  if ((FvHdr->Revision != EFI_FVH_REVISION) ||
      (FvHdr->Signature != EFI_FVH_SIGNATURE) ||
      (FvHdr->FvLength != ExpectedLen) ||
      ((FvHdr->HeaderLength & 0x01U) != 0U) ||
      (FvHdr->HeaderLength != (sizeof (EFI_FIRMWARE_VOLUME_HEADER) + sizeof (EFI_FV_BLOCK_MAP_ENTRY))) ||
      (!CompareGuid (&FvHdr->FileSystemGuid, &gEfiSystemNvDataFvGuid)) ||
      (FvHdr->BlockMap[0].Length != SPI_FVB_BLOCK_SIZE) ||
      (FvHdr->BlockMap[0].NumBlocks != SPI_FVB_NUM_BLOCKS)) {
    return FALSE;
  }

  Sum = CalculateSum16 ((CONST UINT16 *)FvHdr, FvHdr->HeaderLength);
  if (Sum != 0) {
    return FALSE;
  }

  VarHdr         = (CONST VARIABLE_STORE_HEADER *)((CONST UINT8 *)FvHdr + FvHdr->HeaderLength);
  ExpectedVarLen = FixedPcdGet32 (PcdFlashNvStorageVariableSize) - FvHdr->HeaderLength;
  if ((!CompareGuid (&VarHdr->Signature, &gEfiAuthenticatedVariableGuid)) ||
      (VarHdr->Size != ExpectedVarLen) ||
      (VarHdr->Format != VARIABLE_STORE_FORMATTED) ||
      (VarHdr->State != VARIABLE_STORE_HEALTHY)) {
    return FALSE;
  }

  return TRUE;
}

STATIC
BOOLEAN
IsSectorAllFf (
  IN CONST UINT8  *Buf
  )
{
  UINTN  Idx;

  for (Idx = 0; Idx < SPI_FVB_BLOCK_SIZE; Idx++) {
    if (Buf[Idx] != 0xFFU) {
      return FALSE;
    }
  }
  return TRUE;
}

STATIC
EFI_STATUS
FormatFreshVarStore (
  IN UINTN    FvBase,
  IN UINTN    Length,
  IN BOOLEAN  WriteToSpi
  )
{
  EFI_STATUS                  Status;
  EFI_FIRMWARE_VOLUME_HEADER  *GoodFvHdr;
  VARIABLE_STORE_HEADER       *VarHdr;
  UINT8                       *Shadow;
  UINTN                       Lba;
  UINTN                       FtwWorkOff;

  Status = GetFvbInfo (Length, &GoodFvHdr);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Shadow = (UINT8 *)FvBase;
  for (Lba = 0; Lba < SPI_FVB_NUM_BLOCKS; Lba++) {
    UINT8 *Sec = Shadow + (Lba * SPI_FVB_BLOCK_SIZE);
    if (WriteToSpi && !IsSectorAllFf (Sec)) {
      Status = SpiSmcErase4k (Lba);
      if (EFI_ERROR (Status)) {
        return Status;
      }
    }
    SetMem (Sec, SPI_FVB_BLOCK_SIZE, 0xFF);
  }

  CopyMem (Shadow, GoodFvHdr, GoodFvHdr->HeaderLength);
  VarHdr = (VARIABLE_STORE_HEADER *)(Shadow + GoodFvHdr->HeaderLength);
  CopyGuid (&VarHdr->Signature, &gEfiAuthenticatedVariableGuid);
  VarHdr->Size     = FixedPcdGet32 (PcdFlashNvStorageVariableSize) - GoodFvHdr->HeaderLength;
  VarHdr->Format   = VARIABLE_STORE_FORMATTED;
  VarHdr->State    = VARIABLE_STORE_HEALTHY;
  VarHdr->Reserved = 0;
  VarHdr->Reserved1 = 0;

  FtwWorkOff = PcdGet32 (PcdNvStorageFtwWorkingBase) - FvBase;
  CopyMem (Shadow + FtwWorkOff, mInitialFtwWorkingHeader, sizeof (mInitialFtwWorkingHeader));

  if (WriteToSpi) {
    Status = SpiSmcWritePages (0U, 0U, Shadow, SPI_FVB_PAGE_SIZE);
    if (EFI_ERROR (Status)) {
      return Status;
    }
    Status = SpiSmcWritePages (
               FtwWorkOff / SPI_FVB_BLOCK_SIZE,
               0U,
               Shadow + FtwWorkOff,
               SPI_FVB_PAGE_SIZE
               );
    if (EFI_ERROR (Status)) {
      return Status;
    }
  }

  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
FvbInitialize (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS                  Status;
  ARM_SMC_ARGS                SmcArgs;
  EFI_FIRMWARE_VOLUME_HEADER  *GoodFvHdr;
  CONST EFI_FIRMWARE_VOLUME_HEADER  *ShadowFvHdr;
  EFI_FW_VOL_BLOCK_DEVICE     *FvbDevice;
  FV_MEMMAP_DEVICE_PATH       *MemMapDp;
  EFI_HANDLE                  FwbHandle;
  EFI_EVENT                   VirtualAddressChangeEvent;
  RETURN_STATUS               PcdStatus;
  UINTN                       Length;
  UINTN                       Lba;

  Length = FixedPcdGet32 (PcdFlashNvStorageVariableSize) +
           FixedPcdGet32 (PcdNvStorageEventLogSize) +
           FixedPcdGet32 (PcdFlashNvStorageFtwWorkingSize) +
           FixedPcdGet32 (PcdFlashNvStorageFtwSpareSize);

  Status = GetFvbInfo (Length, &GoodFvHdr);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  mFvInstance = AllocateRuntimeZeroPool (sizeof (EFI_FW_VOL_INSTANCE));
  if (mFvInstance == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  mFvInstance->FvBase      = (UINTN)PcdGet32 (PcdNvStorageVariableBase);
  mFvInstance->FvLength    = Length;
  mFvInstance->NumOfBlocks = SPI_FVB_NUM_BLOCKS;
  CopyMem (&mFvInstance->VolumeHeader, GoodFvHdr, GoodFvHdr->HeaderLength);

  ZeroMem (&SmcArgs, sizeof (SmcArgs));
  SmcArgs.Arg0 = RPI5_SMC32_NVRAM_GET_INFO;
  ArmCallSmc (&SmcArgs);
  mFvInstance->SpiReady = (SmcArgs.Arg0 == 1);

  if (mFvInstance->SpiReady) {
    DEBUG ((DEBUG_INFO, "SpiFlashFvb: Reading 128 KB NVRAM from SPI EEPROM...\n"));
    for (Lba = 0; Lba < SPI_FVB_NUM_BLOCKS; Lba++) {
      Status = SpiSmcLoad4k (Lba, (UINT8 *)(mFvInstance->FvBase + (Lba * SPI_FVB_BLOCK_SIZE)));
      if (EFI_ERROR (Status)) {
        DEBUG ((DEBUG_ERROR, "SpiFlashFvb: SPI read LBA %u failed (%r)\n", Lba, Status));
        mFvInstance->SpiReady = FALSE;
        break;
      }
    }
  } else {
    DEBUG ((
      DEBUG_ERROR,
      "SpiFlashFvb: SPI EEPROM NVRAM offline (epoch=%u err=%u). Writes blocked.\n",
      (UINT32)SmcArgs.Arg1,
      (UINT32)SmcArgs.Arg2
      ));
  }

  ShadowFvHdr = (CONST EFI_FIRMWARE_VOLUME_HEADER *)mFvInstance->FvBase;
  if (mFvInstance->SpiReady) {
    if (!IsVarStoreValid (ShadowFvHdr, Length)) {
      DEBUG ((DEBUG_WARN, "SpiFlashFvb: Formatting clean SPI NVRAM Variable Store...\n"));
      Status = FormatFreshVarStore (mFvInstance->FvBase, Length, TRUE);
      if (EFI_ERROR (Status)) {
        DEBUG ((DEBUG_ERROR, "SpiFlashFvb: Initial SPI NVRAM format failed (%r)\n", Status));
        mFvInstance->SpiReady = FALSE;
      }
    } else {
      mFvInstance->VolumeHeader.Attributes = ShadowFvHdr->Attributes;
    }
  } else {
    // Minimal read-only RAM store only so DXE reaches PlatformBm error screen and halts boot
    Status = FormatFreshVarStore (mFvInstance->FvBase, Length, FALSE);
    ASSERT_EFI_ERROR (Status);
  }

  FvbDevice = AllocateRuntimePool (sizeof (EFI_FW_VOL_BLOCK_DEVICE));
  if (FvbDevice == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }
  CopyMem (FvbDevice, &mFvbDeviceTemplate, sizeof (EFI_FW_VOL_BLOCK_DEVICE));

  MemMapDp = AllocateCopyPool (sizeof (FV_MEMMAP_DEVICE_PATH), &mFvMemmapDevicePathTemplate);
  ASSERT (MemMapDp != NULL);
  MemMapDp->MemMapDevPath.StartingAddress = mFvInstance->FvBase;
  MemMapDp->MemMapDevPath.EndingAddress   = mFvInstance->FvBase + mFvInstance->FvLength - 1;
  FvbDevice->DevicePath                   = (EFI_DEVICE_PATH_PROTOCOL *)MemMapDp;

  FwbHandle = NULL;
  Status = gBS->InstallMultipleProtocolInterfaces (
                  &FwbHandle,
                  &gEfiFirmwareVolumeBlockProtocolGuid,
                  &FvbDevice->FwVolBlockInstance,
                  &gEfiDevicePathProtocolGuid,
                  FvbDevice->DevicePath,
                  NULL
                  );
  ASSERT_EFI_ERROR (Status);

  PcdStatus = PcdSet64S (PcdFlashNvStorageVariableBase64, (UINTN)PcdGet32 (PcdNvStorageVariableBase));
  ASSERT_RETURN_ERROR (PcdStatus);
  PcdStatus = PcdSet32S (PcdFlashNvStorageFtwWorkingBase, PcdGet32 (PcdNvStorageFtwWorkingBase));
  ASSERT_RETURN_ERROR (PcdStatus);
  PcdStatus = PcdSet32S (PcdFlashNvStorageFtwSpareBase, PcdGet32 (PcdNvStorageFtwSpareBase));
  ASSERT_RETURN_ERROR (PcdStatus);

  Status = gBS->CreateEventEx (
                  EVT_NOTIFY_SIGNAL,
                  TPL_NOTIFY,
                  FvbVirtualAddressChangeEvent,
                  NULL,
                  &gEfiEventVirtualAddressChangeGuid,
                  &VirtualAddressChangeEvent
                  );
  ASSERT_EFI_ERROR (Status);

  return EFI_SUCCESS;
}
