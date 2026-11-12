/** @file
  Timer Architectural Protocol on the 8254 PIT channel 0 and the 8259 PIC IRQ0.

  The PIC is initialised with the conventional EDK II vector bases (master 0x68, slave 0x70);
  only IRQ0 is unmasked. Quark FPGA SoC fast boot uses this instead of HpetTimerDxe.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <PiDxe.h>
#include <Protocol/Timer.h>
#include <Protocol/Cpu.h>
#include <Library/BaseLib.h>
#include <Library/DebugLib.h>
#include <Library/IoLib.h>
#include <Library/UefiBootServicesTableLib.h>

#define PIC_MASTER_CMD   0x20
#define PIC_MASTER_DATA  0x21
#define PIC_SLAVE_CMD    0xA0
#define PIC_SLAVE_DATA   0xA1
#define PIC_VECTOR_BASE  0x68
#define PIT_CH0          0x40
#define PIT_MODE         0x43
#define PIT_HZ           1193182ULL
#define DEFAULT_PERIOD   100000      // 10 ms in 100 ns units

STATIC EFI_TIMER_NOTIFY  mNotify      = NULL;
STATIC UINT64            mPeriod      = 0;
STATIC EFI_CPU_ARCH_PROTOCOL  *mCpu   = NULL;

STATIC
VOID
EFIAPI
PitTimerInterruptHandler (
  IN EFI_EXCEPTION_TYPE  InterruptType,
  IN EFI_SYSTEM_CONTEXT  SystemContext
  )
{
  EFI_TPL  OriginalTpl;

  OriginalTpl = gBS->RaiseTPL (TPL_HIGH_LEVEL);
  IoWrite8 (PIC_MASTER_CMD, 0x20);           // non-specific EOI
  if (mNotify != NULL) {
    mNotify (mPeriod);
  }
  gBS->RestoreTPL (OriginalTpl);
}

STATIC
EFI_STATUS
EFIAPI
PitRegisterHandler (
  IN EFI_TIMER_ARCH_PROTOCOL  *This,
  IN EFI_TIMER_NOTIFY         NotifyFunction
  )
{
  if ((NotifyFunction == NULL) && (mNotify == NULL)) {
    return EFI_INVALID_PARAMETER;
  }
  if ((NotifyFunction != NULL) && (mNotify != NULL)) {
    return EFI_ALREADY_STARTED;
  }
  mNotify = NotifyFunction;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
PitSetTimerPeriod (
  IN EFI_TIMER_ARCH_PROTOCOL  *This,
  IN UINT64                   TimerPeriod
  )
{
  UINT64  Count;

  if (TimerPeriod == 0) {
    IoWrite8 (PIC_MASTER_DATA, IoRead8 (PIC_MASTER_DATA) | BIT0);     // mask IRQ0
    mPeriod = 0;
    return EFI_SUCCESS;
  }

  Count = DivU64x32 (MultU64x32 (TimerPeriod, (UINT32)PIT_HZ) + 5000000, 10000000);
  if (Count > 0xFFFF) {
    Count = 0;                                // 0 = 65536
    TimerPeriod = DivU64x32 (MultU64x32 (65536, 10000000), (UINT32)PIT_HZ);
  } else if (Count == 0) {
    Count = 1;
  }

  IoWrite8 (PIT_MODE, 0x36);                  // channel 0, lo/hi byte, mode 3, binary
  IoWrite8 (PIT_CH0, (UINT8)Count);
  IoWrite8 (PIT_CH0, (UINT8)(Count >> 8));
  mPeriod = TimerPeriod;
  IoWrite8 (PIC_MASTER_DATA, IoRead8 (PIC_MASTER_DATA) & ~BIT0);      // unmask IRQ0
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
PitGetTimerPeriod (
  IN  EFI_TIMER_ARCH_PROTOCOL  *This,
  OUT UINT64                   *TimerPeriod
  )
{
  if (TimerPeriod == NULL) {
    return EFI_INVALID_PARAMETER;
  }
  *TimerPeriod = mPeriod;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
PitGenerateSoftInterrupt (
  IN EFI_TIMER_ARCH_PROTOCOL  *This
  )
{
  EFI_TPL  OriginalTpl;

  OriginalTpl = gBS->RaiseTPL (TPL_HIGH_LEVEL);
  if (mNotify != NULL) {
    mNotify (0);
  }
  gBS->RestoreTPL (OriginalTpl);
  return EFI_SUCCESS;
}

STATIC EFI_TIMER_ARCH_PROTOCOL  mTimer = {
  PitRegisterHandler,
  PitSetTimerPeriod,
  PitGetTimerPeriod,
  PitGenerateSoftInterrupt
};

EFI_STATUS
EFIAPI
PitTimerDriverInitialize (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS  Status;
  EFI_HANDLE  Handle;

  Status = gBS->LocateProtocol (&gEfiCpuArchProtocolGuid, NULL, (VOID **)&mCpu);
  ASSERT_EFI_ERROR (Status);

  //
  // 8259 init: edge triggered, cascaded, vectors 0x68 (master) / 0x70 (slave), 8086 mode.
  //
  IoWrite8 (PIC_MASTER_CMD, 0x11);
  IoWrite8 (PIC_SLAVE_CMD, 0x11);
  IoWrite8 (PIC_MASTER_DATA, PIC_VECTOR_BASE);
  IoWrite8 (PIC_SLAVE_DATA, PIC_VECTOR_BASE + 8);
  IoWrite8 (PIC_MASTER_DATA, 0x04);
  IoWrite8 (PIC_SLAVE_DATA, 0x02);
  IoWrite8 (PIC_MASTER_DATA, 0x01);
  IoWrite8 (PIC_SLAVE_DATA, 0x01);
  IoWrite8 (PIC_MASTER_DATA, 0xFF);           // all masked until a period is set
  IoWrite8 (PIC_SLAVE_DATA, 0xFF);

  Status = mCpu->RegisterInterruptHandler (mCpu, PIC_VECTOR_BASE, PitTimerInterruptHandler);
  ASSERT_EFI_ERROR (Status);

  PitSetTimerPeriod (&mTimer, DEFAULT_PERIOD);

  Handle = NULL;
  Status = gBS->InstallMultipleProtocolInterfaces (&Handle, &gEfiTimerArchProtocolGuid, &mTimer, NULL);
  ASSERT_EFI_ERROR (Status);
  return Status;
}
