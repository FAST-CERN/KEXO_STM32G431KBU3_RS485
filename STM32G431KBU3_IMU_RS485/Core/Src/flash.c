/*
 * flash.c
 *
 *  Created on: Aug 21, 2025
 *      Author: FAST_CERN
 *
 */
#include "main.h"
#include "flash.h"
#include <stdio.h>

// Use uint64_t for input data to allow writing 8 bytes at a time
HAL_StatusTypeDef flash_write(uint32_t addr, uint64_t *data, uint32_t length) {
	HAL_StatusTypeDef status;
	uint32_t len_bytes = length * sizeof(uint64_t);

	// check address
	if (flash_check_addr(addr) != HAL_OK) {
		printf("[FLASH]Write Error: Invalid write address\n");
		return HAL_ERROR;
	}
	if (addr + len_bytes > FLASH_MAX_ADDR) {
		printf("[FLASH]Write Error: Invalid write length\n");
		return HAL_ERROR;
	}

	// Unlock the flash memory for writing
	status = HAL_FLASH_Unlock();
	if (status != HAL_OK) {
		printf("[FLASH]Write Error: Unable to unlock flash memory\n");
		return status;
	}

	__HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_OPTVERR);

	uint32_t start_page = (addr - FLASH_BASE) / FLASH_PAGE_SIZE;
	uint32_t end_page = (addr + len_bytes - 1 - FLASH_BASE) / FLASH_PAGE_SIZE;
	uint32_t num_pages = end_page - start_page + 1;

	// Erase the page
	FLASH_EraseInitTypeDef eraseInit;
	uint32_t pageError;
	eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
	eraseInit.Page = start_page;
	eraseInit.NbPages = num_pages;
//	eraseInit.Banks = FLASH_BANK_1; 	// Use the appropriate bank

	// Erase the flash pages
	if (HAL_FLASHEx_Erase(&eraseInit, &pageError) != HAL_OK) {
		HAL_FLASH_Lock();
		printf("[FLASH]Write Error: Flash erase failed at page %d\n", start_page);
		printf("[FLASH]Write Error: Flash erase failed with page err %08X\n",pageError);
		printf("[FLASH]Error Code: %08X\n", HAL_FLASH_GetError());
		return HAL_ERROR;
	}

	// Write data
	for (uint32_t i = 0; i < length; i++) {
		if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + i*8, data[i]) != HAL_OK) {
			// Handle error
			printf("[FLASH]Write Error: Flash programming failed at address 0x%08X\n", addr + i*8);
			HAL_FLASH_Lock();
			return HAL_ERROR;
		}
	}

	// Lock the flash memory after writing
	status = HAL_FLASH_Lock();
	return status;
}

void flash_read_byte(uint32_t addr,uint8_t* data_p, uint32_t length) {
	if(flash_check_addr(addr) != HAL_OK) {
		return;
	}
	if (addr + length > FLASH_MAX_ADDR) {
			printf("[FLASH]Read Error: Invalid read length %dB > %dB\n", length*4, FLASH_PAGE_SIZE);
			return;
	}

	// Read data from flash memory
	for (uint32_t i = 0; i < length; i++) {
		data_p[i] = *(__IO uint8_t*)(addr + i);
	}
}

void flash_read_hword(uint32_t addr,uint16_t* data_p, uint32_t length) {
	if(flash_check_addr(addr) != HAL_OK) {
		return;
	}
	if (addr + length > FLASH_MAX_ADDR) {
			printf("[FLASH]Read Error: Invalid read length %dB > %dB\n", length*4, FLASH_PAGE_SIZE);
			return;
	}

	// Read data from flash memory
	for (uint32_t i = 0; i < length; i++) {
		data_p[i] = *(__IO uint16_t*)(addr + i*2);
	}
}

void flash_read_word(uint32_t addr,uint32_t* data_p, uint32_t length) {
	if(flash_check_addr(addr) != HAL_OK) {
			return;
	}
	if (addr + length*4 > FLASH_MAX_ADDR) {
		printf("[FLASH]Read Error: Invalid read length %dB > %dB\n", length*4, FLASH_PAGE_SIZE);
		return;
	}
	// Read data from flash memory
	for (uint32_t i = 0; i < length; i++) {
		data_p[i] = *(__IO uint32_t*)(addr + i*4);
	}
}

void flash_read_dword(uint32_t addr,uint64_t* data_p, uint32_t length){
	if(flash_check_addr(addr) != HAL_OK) {
			return;
	}
	if (addr + length*8 > FLASH_MAX_ADDR) {
		printf("[FLASH]Read Error: Invalid read length %dB > %dB\n", length*8, FLASH_PAGE_SIZE);
		return;
	}

	// Read data from flash memory
	for (uint32_t i = 0; i < length; i++) {
		data_p[i] = *(__IO uint64_t*)(addr + i*8);
	}
}

HAL_StatusTypeDef flash_check_addr(uint32_t addr) {
	if (addr < FLASH_MIN_ADDR) {
		printf("[FLASH]Check Error: Invalid address 0x%08X < 0x%08X\n", addr, FLASH_MIN_ADDR);
		return HAL_ERROR;
	}
	if (addr > FLASH_MAX_ADDR) {
		printf("[FLASH]Check Error: Invalid address 0x%08X > 0x%08X\n", addr, FLASH_MAX_ADDR);
		return HAL_ERROR;
	}
	return HAL_OK;
}



