// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Unisoc A/B Slot Switcher UEFI Application (AOSP misc BCAB v1)
 *
 * Reads the Primary GPT from eMMC, locates the "misc" partition dynamically,
 * validates the AOSP bootloader_control struct at offset 0x800 (magic "BCAB"
 * and IEEE CRC32-LE), flips the active slot (_a <-> _b) while keeping both
 * slots marked bootable/successful, verifies the write-back, and warm-reboots.
 */

#include <Uefi.h>
#include <Uefi/UefiGpt.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/UefiApplicationEntryPoint.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiRuntimeServicesTableLib.h>
#include <Library/UefiLib.h>
#include <Protocol/BlockIo.h>

#define AOSP_BOOT_CTRL_MAGIC        0x42414342U /* "BCAB" LE */
#define AOSP_BOOT_CTRL_VERSION      1
#define MISC_BCAB_SECTOR_OFFSET     4           /* 4 * 512 = 2048 (0x800) */
#define EMMC_SECTOR_SIZE            512

#pragma pack(1)
typedef struct {
  UINT8  Flags;    /* bits 3:0 priority, 6:4 tries_remaining, 7 successful_boot */
  UINT8  Reserved; /* bit 0 verity_corrupted, 7:1 reserved */
} AOSP_SLOT_METADATA;

typedef struct {
  CHAR8              SlotSuffix[4];
  UINT32             Magic;
  UINT8              Version;
  UINT8              NbSlot;
  UINT8              RecoveryTriesRemaining;
  UINT8              MergeStatus;
  AOSP_SLOT_METADATA SlotInfo[4];
  UINT8              Reserved1[8];
  UINT32             Crc32Le;
} AOSP_BOOTLOADER_CONTROL;
#pragma pack()

STATIC_ASSERT (sizeof (AOSP_BOOTLOADER_CONTROL) == 32, "AOSP_BOOTLOADER_CONTROL must be 32 bytes");

STATIC
VOID
PauseOnError (
  VOID
  )
{
  UINTN          EventIndex;
  EFI_INPUT_KEY  Key;

  Print (L"Press any key to return...\r\n");
  if (gST->ConIn != NULL) {
    gST->ConIn->Reset (gST->ConIn, FALSE);
    gBS->WaitForEvent (1, &gST->ConIn->WaitForKey, &EventIndex);
    gST->ConIn->ReadKeyStroke (gST->ConIn, &Key);
  } else {
    gBS->Stall (4000000);
  }
}

STATIC
EFI_STATUS
FindMiscPartition (
  OUT EFI_BLOCK_IO_PROTOCOL  **OutBlockIo,
  OUT EFI_LBA                *OutMiscStartLba,
  OUT UINT64                 *OutMiscSectors
  )
{
  EFI_STATUS             Status;
  EFI_HANDLE             *Handles;
  UINTN                  HandleCount;
  UINTN                  Idx;
  UINT8                  *Buf;

  Buf = AllocatePages (1);
  if (Buf == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  Handles     = NULL;
  HandleCount = 0;
  Status = gBS->LocateHandleBuffer (
                  ByProtocol,
                  &gEfiBlockIoProtocolGuid,
                  NULL,
                  &HandleCount,
                  &Handles
                  );
  if (EFI_ERROR (Status)) {
    FreePages (Buf, 1);
    return Status;
  }

  Status = EFI_NOT_FOUND;

  for (Idx = 0; Idx < HandleCount; Idx++) {
    EFI_BLOCK_IO_PROTOCOL       *BlockIo;
    EFI_PARTITION_TABLE_HEADER  GptHdr;
    UINT32                      EntrySize;
    UINT32                      EntryCount;
    UINT32                      EntriesPerSector;
    UINT32                      SectorIdx;
    UINT32                      TotalSectors;
    EFI_LBA                     TableLba;

    if (EFI_ERROR (gBS->HandleProtocol (Handles[Idx], &gEfiBlockIoProtocolGuid, (VOID **)&BlockIo))) {
      continue;
    }

    if ((BlockIo->Media == NULL) ||
        !BlockIo->Media->MediaPresent ||
        BlockIo->Media->LogicalPartition ||
        BlockIo->Media->ReadOnly ||
        (BlockIo->Media->BlockSize != EMMC_SECTOR_SIZE))
    {
      continue;
    }

    ZeroMem (Buf, EMMC_SECTOR_SIZE);
    if (EFI_ERROR (BlockIo->ReadBlocks (BlockIo, BlockIo->Media->MediaId, 1, EMMC_SECTOR_SIZE, Buf))) {
      continue;
    }

    CopyMem (&GptHdr, Buf, sizeof (GptHdr));
    if (GptHdr.Header.Signature != EFI_PTAB_HEADER_ID) {
      continue;
    }

    EntrySize  = GptHdr.SizeOfPartitionEntry;
    EntryCount = GptHdr.NumberOfPartitionEntries;
    TableLba   = GptHdr.PartitionEntryLBA;

    if ((EntrySize < sizeof (EFI_PARTITION_ENTRY)) ||
        (EntrySize > EMMC_SECTOR_SIZE) ||
        ((EMMC_SECTOR_SIZE % EntrySize) != 0) ||
        (EntryCount == 0) ||
        (EntryCount > 256))
    {
      continue;
    }

    EntriesPerSector = EMMC_SECTOR_SIZE / EntrySize;
    TotalSectors     = (EntryCount + EntriesPerSector - 1) / EntriesPerSector;

    for (SectorIdx = 0; SectorIdx < TotalSectors; SectorIdx++) {
      UINT32  SlotInSector;

      if (EFI_ERROR (BlockIo->ReadBlocks (BlockIo, BlockIo->Media->MediaId, TableLba + SectorIdx, EMMC_SECTOR_SIZE, Buf))) {
        break;
      }

      for (SlotInSector = 0; SlotInSector < EntriesPerSector; SlotInSector++) {
        EFI_PARTITION_ENTRY  *Entry;
        CHAR16               NameBuf[37];

        Entry = (EFI_PARTITION_ENTRY *)(Buf + (SlotInSector * EntrySize));
        if (IsZeroGuid (&Entry->PartitionTypeGUID)) {
          continue;
        }

        ZeroMem (NameBuf, sizeof (NameBuf));
        CopyMem (NameBuf, Entry->PartitionName, sizeof (Entry->PartitionName));
        if (StrCmp (NameBuf, L"misc") == 0) {
          *OutBlockIo      = BlockIo;
          *OutMiscStartLba = Entry->StartingLBA;
          *OutMiscSectors  = (Entry->EndingLBA >= Entry->StartingLBA)
                             ? (Entry->EndingLBA - Entry->StartingLBA + 1)
                             : 0;
          Status = EFI_SUCCESS;
          goto Done;
        }
      }
    }
  }

Done:
  if (Handles != NULL) {
    FreePool (Handles);
  }
  FreePages (Buf, 1);
  return Status;
}

EFI_STATUS
EFIAPI
SwitchSlotsAppEntryPoint (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS               Status;
  EFI_BLOCK_IO_PROTOCOL    *BlockIo;
  EFI_LBA                  MiscStartLba;
  UINT64                   MiscSectors;
  EFI_LBA                  BcabLba;
  UINT8                    *SectorBuf;
  UINT8                    *VerifyBuf;
  AOSP_BOOTLOADER_CONTROL  *Bc;
  UINT32                   CalcCrc;
  BOOLEAN                  TargetIsB;

  Print (L"\r\n=== Unisoc A/B Slot Switcher (misc BCAB) ===\r\n");

  Status = FindMiscPartition (&BlockIo, &MiscStartLba, &MiscSectors);
  if (EFI_ERROR (Status)) {
    Print (L"ERROR: Could not locate GPT 'misc' partition (%r)\r\n", Status);
    PauseOnError ();
    return Status;
  }

  if (MiscSectors <= MISC_BCAB_SECTOR_OFFSET) {
    Print (L"ERROR: 'misc' partition too small (%lu sectors)\r\n", MiscSectors);
    PauseOnError ();
    return EFI_VOLUME_CORRUPTED;
  }

  SectorBuf = AllocatePages (1);
  VerifyBuf = AllocatePages (1);
  if ((SectorBuf == NULL) || (VerifyBuf == NULL)) {
    if (SectorBuf != NULL) {
      FreePages (SectorBuf, 1);
    }
    if (VerifyBuf != NULL) {
      FreePages (VerifyBuf, 1);
    }
    Print (L"ERROR: Out of memory\r\n");
    PauseOnError ();
    return EFI_OUT_OF_RESOURCES;
  }

  BcabLba = MiscStartLba + MISC_BCAB_SECTOR_OFFSET;
  Status  = BlockIo->ReadBlocks (BlockIo, BlockIo->Media->MediaId, BcabLba, EMMC_SECTOR_SIZE, SectorBuf);
  if (EFI_ERROR (Status)) {
    Print (L"ERROR: Failed to read misc LBA %lu (%r)\r\n", BcabLba, Status);
    goto Fail;
  }

  Bc = (AOSP_BOOTLOADER_CONTROL *)SectorBuf;
  if ((Bc->Magic != AOSP_BOOT_CTRL_MAGIC) ||
      (Bc->Version != AOSP_BOOT_CTRL_VERSION) ||
      (Bc->NbSlot < 2))
  {
    Print (
      L"ERROR: Invalid BCAB header (magic=0x%08x ver=%u slots=%u)\r\n",
      Bc->Magic,
      Bc->Version,
      Bc->NbSlot
      );
    Status = EFI_VOLUME_CORRUPTED;
    goto Fail;
  }

  CalcCrc = 0;
  Status  = gBS->CalculateCrc32 (Bc, 28, &CalcCrc);
  if (EFI_ERROR (Status) || (CalcCrc != Bc->Crc32Le)) {
    Print (L"ERROR: BCAB CRC32 mismatch (calc=0x%08x stored=0x%08x)\r\n", CalcCrc, Bc->Crc32Le);
    Status = EFI_CRC_ERROR;
    goto Fail;
  }

  if ((Bc->SlotSuffix[0] == '_') && (Bc->SlotSuffix[1] == 'a')) {
    TargetIsB = TRUE;
  } else if ((Bc->SlotSuffix[0] == '_') && (Bc->SlotSuffix[1] == 'b')) {
    TargetIsB = FALSE;
  } else {
    Print (L"ERROR: Unexpected current slot_suffix: 0x%02x 0x%02x\r\n", Bc->SlotSuffix[0], Bc->SlotSuffix[1]);
    Status = EFI_UNSUPPORTED;
    goto Fail;
  }

  Print (
    L"Current slot: _%c -> Switching to: _%c (misc LBA %lu)\r\n",
    TargetIsB ? L'a' : L'b',
    TargetIsB ? L'b' : L'a',
    BcabLba
    );

  Bc->SlotSuffix[0] = '_';
  Bc->SlotSuffix[1] = TargetIsB ? 'b' : 'a';
  Bc->SlotSuffix[2] = 0;
  Bc->SlotSuffix[3] = 0;

  if (TargetIsB) {
    Bc->SlotInfo[1].Flags    = 0xFF; /* priority=15, tries=7, successful=1 */
    Bc->SlotInfo[1].Reserved = 0x00;
    Bc->SlotInfo[0].Flags    = 0xFE; /* priority=14, tries=7, successful=1 */
    Bc->SlotInfo[0].Reserved = 0x00;
  } else {
    Bc->SlotInfo[0].Flags    = 0xFF;
    Bc->SlotInfo[0].Reserved = 0x00;
    Bc->SlotInfo[1].Flags    = 0xFE;
    Bc->SlotInfo[1].Reserved = 0x00;
  }

  CalcCrc = 0;
  Status  = gBS->CalculateCrc32 (Bc, 28, &CalcCrc);
  if (EFI_ERROR (Status)) {
    Print (L"ERROR: Failed to calculate CRC32 (%r)\r\n", Status);
    goto Fail;
  }
  Bc->Crc32Le = CalcCrc;

  Status = BlockIo->WriteBlocks (BlockIo, BlockIo->Media->MediaId, BcabLba, EMMC_SECTOR_SIZE, SectorBuf);
  if (EFI_ERROR (Status)) {
    Print (L"ERROR: Failed to write misc LBA %lu (%r)\r\n", BcabLba, Status);
    goto Fail;
  }

  BlockIo->FlushBlocks (BlockIo);

  ZeroMem (VerifyBuf, EMMC_SECTOR_SIZE);
  Status = BlockIo->ReadBlocks (BlockIo, BlockIo->Media->MediaId, BcabLba, EMMC_SECTOR_SIZE, VerifyBuf);
  if (EFI_ERROR (Status) || (CompareMem (SectorBuf, VerifyBuf, EMMC_SECTOR_SIZE) != 0)) {
    Print (L"ERROR: Write verification failed (%r)\r\n", Status);
    Status = EFI_DEVICE_ERROR;
    goto Fail;
  }

  Print (
    L"Verified! Active slot is now _%c (CRC=0x%08x). Rebooting...\r\n",
    TargetIsB ? L'b' : L'a',
    Bc->Crc32Le
    );

  FreePages (SectorBuf, 1);
  FreePages (VerifyBuf, 1);

  gBS->Stall (800000);
  gRT->ResetSystem (EfiResetWarm, EFI_SUCCESS, 0, NULL);
  CpuDeadLoop ();
  return EFI_SUCCESS;

Fail:
  FreePages (SectorBuf, 1);
  FreePages (VerifyBuf, 1);
  PauseOnError ();
  return Status;
}
