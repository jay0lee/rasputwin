/** @file
 *
 *  Copyright (c) 2018, Andrei Warkentin <andrey.warkentin@gmail.com>
 *  Copyright (c) 2006-2014, Intel Corporation. All rights reserved.
 *  Copyright (c) 2026, RasPutWin Contributors.
 *
 *  SPDX-License-Identifier: BSD-2-Clause-Patent
 *
 **/

#ifndef _SPI_FLASH_FVB_H_
#define _SPI_FLASH_FVB_H_

#include <Guid/EventGroup.h>
#include <Guid/SystemNvDataGuid.h>
#include <Guid/VariableFormat.h>
#include <Library/ArmSmcLib.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/DevicePathLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/PcdLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiRuntimeLib.h>
#include <Protocol/DevicePath.h>
#include <Protocol/FirmwareVolumeBlock.h>

#define RPI5_SMC32_NVRAM_GET_INFO     0x82000010U
#define RPI5_SMC32_NVRAM_LOAD_4K      0x82000011U
#define RPI5_SMC64_NVRAM_GET_STAGE32  0xC2000012U
#define RPI5_SMC64_NVRAM_SET_STAGE24  0xC2000013U
#define RPI5_SMC32_NVRAM_WRITE_PAGES  0x82000014U
#define RPI5_SMC32_NVRAM_ERASE_4K     0x82000015U

#define SPI_FVB_BLOCK_SIZE            0x1000U
#define SPI_FVB_PAGE_SIZE             0x100U
#define SPI_FVB_NUM_BLOCKS            32U

typedef struct {
  UINTN                       FvBase;
  UINTN                       FvLength;
  UINTN                       NumOfBlocks;
  BOOLEAN                     SpiReady;
  EFI_FIRMWARE_VOLUME_HEADER  VolumeHeader;
  EFI_FV_BLOCK_MAP_ENTRY      EndBlockMap;
} EFI_FW_VOL_INSTANCE;

STATIC_ASSERT (
  OFFSET_OF (EFI_FW_VOL_INSTANCE, EndBlockMap) ==
    OFFSET_OF (EFI_FW_VOL_INSTANCE, VolumeHeader) + sizeof (EFI_FIRMWARE_VOLUME_HEADER),
  "EFI_FW_VOL_INSTANCE BlockMap entries must be contiguous"
  );

typedef struct {
  MEMMAP_DEVICE_PATH            MemMapDevPath;
  EFI_DEVICE_PATH_PROTOCOL      EndDevPath;
} FV_MEMMAP_DEVICE_PATH;

typedef struct {
  EFI_DEVICE_PATH_PROTOCOL            *DevicePath;
  EFI_FIRMWARE_VOLUME_BLOCK_PROTOCOL  FwVolBlockInstance;
} EFI_FW_VOL_BLOCK_DEVICE;

EFI_STATUS
GetFvbInfo (
  IN  UINT64                      FvLength,
  OUT EFI_FIRMWARE_VOLUME_HEADER  **FvbInfo
  );

EFI_STATUS
EFIAPI
FvbInitialize (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  );

#endif // _SPI_FLASH_FVB_H_
