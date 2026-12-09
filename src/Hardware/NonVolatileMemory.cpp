/*
 * NonVolatileMemory.cpp
 *
 *  Created on: 24 Aug 2020
 *      Author: David
 */

#include "NonVolatileMemory.h"

#if SAM4E || SAM4S || SAME70
# include <Cache.h>
# include <Flash.h>
# include <RTOSIface/RTOSIface.h>
#endif

#if TGBTC
# include <Flash.h>
# include <Platform.h>
# include <RepRap.h>

/*
 * On STM32H7 based systems we do not have any EEPROM we may also not have enough free flash to dedicate a flash segment
 * to storing this data. Instead we use a two level system. The main storage for the full data is stored in SRAM that will
 * survive a software reset. In addition this is backed by a 32byte area that is stored in the unused flash area beyond
 * the end of the firmware. At the moment we do not ever erase this data so if we use it all we will need to reflash the
 * firmware. We take steps to re-write this data when writing new firmware.
 */
extern uint32_t g_pfnVectors;
static const uint32_t FlashBackupSize = 32;		// number of bytes we save to flash, on stm32h7 mcus this is the minimum flash write
__attribute__((__section__(".ram_backup"), used)) uint8_t NonVolatileMemory::SavedData[sizeof(NVM)];

static uint32_t *GetStartAddress()
{
	// The start address for the free space area is after the embedded file system (and any checksum). Because some loaders
	// seem to write in multiples of 2048bytes we round up to the next 2048 boundary becasue flash that has had 0xff written
	// to it may not be writeable without an erase cycle. The end of the firmware can be found by looking at the value stored
	// in the vector table. This will point to the word that should contain the firmware crc.
	const uint32_t CrcAddress = (&g_pfnVectors)[7];
	return (uint32_t *)(((CrcAddress + 1) + (2048 - 1)) & ~(2048 - 1));
}

static uint32_t *GetEndAddress()
{
	// The end address is the end of the flash sector holding the end of the firmware.
	const uint32_t sectorSize = Flash::FlashGetSectorLength((uint32_t)GetStartAddress());
	return (uint32_t *) (((uint32_t)GetStartAddress() & ~(sectorSize - 1)) + sectorSize);
}

static uint32_t *FindFirstFreeSlot()
{
	uint32_t *ptr = GetStartAddress();
	uint32_t *end = GetEndAddress();
	uint32_t step = FlashBackupSize/sizeof(uint32_t);
	//debugPrintf("Search start %x end %x step %d\n", ptr, end, step);
	uint32_t *ptr2 = ptr + step;
	while (ptr2 <= end)
	{
		while(ptr < ptr2 && *ptr == 0xffffffff)
			ptr++;
		if (ptr == ptr2)
		{
			//debugPrintf("Free block found %x\n", (ptr - step));
			return (ptr - step);
		}
		ptr = ptr2;
		ptr2 += step;
	}
	//debugPrintf("No free space returning %x\n", ptr);
	return ptr;
}

static uint8_t *GetFreeFlashSlot()
{
	uint32_t *ptr = FindFirstFreeSlot();
	if (ptr >= GetEndAddress())
		return nullptr;
	else
		return (uint8_t *)ptr;
}

static uint8_t *GetCurrentFlashData()
{
	uint32_t *ptr = FindFirstFreeSlot();
	if (ptr <= GetStartAddress())
		return (uint8_t *)ptr;
	else
		return ((uint8_t *)ptr) - FlashBackupSize;
}

void NonVolatileMemory::Init() noexcept
{
	//debugPrintf("Init\n");
	// load the existing data (if any) from backup RAM
	EnsureRead();
	if (state != NvmState::clean)
	{
		//debugPrintf("Found no SRAM data\n");
		// We do not have valid data in RAM so try loading from flash
		uint8_t *flashData = GetCurrentFlashData();
		//debugPrintf("Got flash data address %x content %x\n", flashData, *(uint32_t *)flashData);
		if (*(uint16_t *)flashData == buffer.magic)
		{
			//debugPrintf("Update SRAM\n");
			// we have valid data in flash, copy it over
			memcpy(&buffer, flashData, FlashBackupSize);
		}
	}
	// At this point we should have valid data in "buffer", however that may not match either the backup SRAM
	// version or the flash version. So we force it to be written.
	state = NvmState::eraseAndWriteNeeded;
	EnsureWritten();
}

void NonVolatileMemory::Diagnostics(MessageType mtype) noexcept
{
	reprap.GetPlatform().MessageF(mtype, "NVM Flash usage start: 0x%x end 0x%x\n", (unsigned)GetStartAddress(), (unsigned)GetEndAddress());
	reprap.GetPlatform().MessageF(mtype, "NVM Slots used %d/%d\n", (int)((GetFreeFlashSlot() - (uint8_t *)GetStartAddress())/FlashBackupSize), (int)((GetEndAddress() - GetStartAddress())/(FlashBackupSize/sizeof(uint32_t))));
}

void NonVolatileMemory::EnsureWritten() noexcept
{
	if (state >= NvmState::writeNeeded)
	{
		//debugPrintf("EnsureWritten doing write\n");
		// first copy data to the backup SRAM
		memcpy(SavedData, &buffer, sizeof(SavedData));
		// Now decide if we need to update our copy in flash
		uint8_t *flashData = GetCurrentFlashData();
		//debugPrintf("checking flash data at %x\n", flashData);
		// Note we ignore the signature when checking the content
		if (memcmp(flashData + sizeof(buffer.magic), (uint8_t *)&buffer + sizeof(buffer.magic), FlashBackupSize - sizeof(buffer.magic)))
		{
			// the two versions differ so we need to try and update our flash copy to match
			flashData = GetFreeFlashSlot();
			//debugPrintf("Flash data does not match, writing new data to %x\n", flashData);
			if (flashData == nullptr)
			{
				// we have run out of free flash slots
				debugPrintf("NVM no more free slots\n");
			}
			else
			{
				//debugPrintf("Start flash write\n");
				// update the free flash slot
				Flash::FlashWrite((uint32_t)flashData, (uint8_t *)&buffer, FlashBackupSize);
				//debugPrintf("After write\n");
				//if (!memcmp(flashData + sizeof(buffer.magic), (uint8_t *)&buffer + sizeof(buffer.magic), FlashBackupSize - sizeof(buffer.magic)))
				//	debugPrintf("Verify ok\n");
			}
		}

		state = NvmState::clean;
	}
}

#endif

NonVolatileMemory::NonVolatileMemory() noexcept : state(NvmState::notRead)
{
}

void NonVolatileMemory::EnsureRead() noexcept
{
	if (state == NvmState::notRead)
	{
#if SAME5x
		memcpyu32(reinterpret_cast<uint32_t*>(&buffer), reinterpret_cast<const uint32_t *>(SEEPROM_ADDR), sizeof(buffer)/sizeof(uint32_t));
#elif TGBTC
		memcpy(&buffer, SavedData, sizeof(buffer));
#elif SAM4E || SAM4S || SAME70
		Flash::ReadUserSignature(reinterpret_cast<uint32_t*>(&buffer), sizeof(buffer)/sizeof(uint32_t));
#else
# error Unsupported processor
#endif
		if (buffer.magic != NVM::MagicValue)
		{
//			debugPrintf("Invalid user area\n");
			memset(&buffer, 0xFF, sizeof(buffer));
			buffer.magic = NVM::MagicValue;
			state = NvmState::eraseAndWriteNeeded;
		}
		else
		{
			state = NvmState::clean;
//			debugPrintf("user area valid\n");
		}
	}
}

#if !TGBTC
void NonVolatileMemory::EnsureWritten() noexcept
{
#if SAME5x
	if (state >= NvmState::writeNeeded)
	{
		// No need to erase on the SAME5x because the EEPROM emulation manages it
        while (NVMCTRL->SEESTAT.bit.BUSY) { }
        memcpyu32(reinterpret_cast<uint32_t*>(SEEPROM_ADDR), reinterpret_cast<const uint32_t*>(&buffer), sizeof(buffer)/sizeof(uint32_t));
		state = NvmState::clean;
        while (NVMCTRL->SEESTAT.bit.BUSY) { }
	}
#else
	if (state == NvmState::eraseAndWriteNeeded)
	{
		// Erase the page
# if SAM4E || SAM4S || SAME70
		Flash::EraseUserSignature();
# elif TGBTC
		NVMEmulationErase();
# endif
		state = NvmState::writeNeeded;
	}

	if (state == NvmState::writeNeeded)
	{
# if SAM4E || SAM4S || SAME70
		const bool cacheEnabled = Cache::Disable();
		Flash::WriteUserSignature(reinterpret_cast<const uint32_t*>(&buffer));
		if (cacheEnabled)
		{
			Cache::Enable();
		}
# elif TGBTC
		NVMEmulationWrite(&buffer, sizeof(buffer));
# else
#  error Unsupported processor
# endif
		state = NvmState::clean;
	}
#endif
}
#endif

SoftwareResetData *_ecv_null NonVolatileMemory::GetLastWrittenResetData(unsigned int &slot) noexcept
{
	EnsureRead();
	for (unsigned int i = NumberOfResetDataSlots; i != 0; )
	{
		--i;
		if (buffer.resetData[i].IsValid())
		{
			slot = i;
			return &buffer.resetData[i];
		}
	}
	return nullptr;
}

SoftwareResetData* NonVolatileMemory::AllocateResetDataSlot() noexcept
{
	EnsureRead();
	for (unsigned int i = 0; i < NumberOfResetDataSlots; ++i)
	{
		if (buffer.resetData[i].IsVacant())
		{
			if (state == NvmState::clean)			// need this test because state may already be EraseAndWriteNeeded after EnsureRead
			{
				state = NvmState::writeNeeded;		// assume the caller will write to the allocated slot
			}
			return &buffer.resetData[i];
		}
	}

	// All slots are full, so clear them out and start again
	for (unsigned int i = 0; i < NumberOfResetDataSlots; ++i)
	{
		buffer.resetData[i].Clear();
	}
	state = NvmState::eraseAndWriteNeeded;
	return &buffer.resetData[0];
}

int8_t NonVolatileMemory::GetThermistorLowCalibration(unsigned int inputNumber) noexcept
{
	return GetThermistorCalibration(inputNumber, buffer.thermistorLowCalibration);
}

int8_t NonVolatileMemory::GetThermistorHighCalibration(unsigned int inputNumber) noexcept
{
	return GetThermistorCalibration(inputNumber, buffer.thermistorHighCalibration);
}

void NonVolatileMemory::SetThermistorLowCalibration(unsigned int inputNumber, int8_t val) noexcept
{
	SetThermistorCalibration(inputNumber, val, buffer.thermistorLowCalibration);
}

void NonVolatileMemory::SetThermistorHighCalibration(unsigned int inputNumber, int8_t val) noexcept
{
	SetThermistorCalibration(inputNumber, val, buffer.thermistorHighCalibration);
}

int8_t NonVolatileMemory::GetThermistorCalibration(unsigned int inputNumber, uint8_t *_ecv_array calibArray) noexcept
{
	EnsureRead();
	return (inputNumber >= MaxCalibratedThermistors || calibArray[inputNumber] == 0xFF) ? 0 : (int)calibArray[inputNumber] - (int)0x7F;
}

void NonVolatileMemory::SetThermistorCalibration(unsigned int inputNumber, int8_t val, uint8_t *_ecv_array calibArray) noexcept
{
	if (inputNumber < MaxCalibratedThermistors)
	{
		EnsureRead();
		const uint8_t oldVal = calibArray[inputNumber];
		const uint8_t newVal = val + 0x7F;
		if (oldVal != newVal)
		{
			// If we are only changing 1 bits to 0 then we don't need to erase
			calibArray[inputNumber] = newVal;
			if ((newVal & ~oldVal) != 0)
			{
				state = NvmState::eraseAndWriteNeeded;
			}
			else if (state == NvmState::clean)
			{
				state = NvmState::writeNeeded;
			}
		}
	}
}

#if TGBTC && SUPPORT_REMOTE_COMMANDS
void NonVolatileMemory::SetCanExpansionAddress(CanAddress addr) noexcept
{
	EnsureRead();
	const uint8_t oldVal = buffer.canExpansionAddress;
	if (oldVal != addr)
	{
		buffer.canExpansionAddress = addr;
		if ((addr & ~oldVal) != 0)
			state = NvmState::eraseAndWriteNeeded;
		else if (state == NvmState::clean)
		{
			state = NvmState::writeNeeded;
		}
	}
}

CanAddress NonVolatileMemory::GetCanExpansionAddress() noexcept
{
	EnsureRead();
	return buffer.canExpansionAddress;
}
#endif
// End
