#include "FlashStorage.h"
#include <string.h>

/*
 * STM32F103C8T6：Flash 容量为 64 KB，每页 1 KB。
 * 原示例使用第 30/31 页（0x08007800/0x08007C00），但移植后的
 * FOC 固件已超过 30 KB，这些页面已被程序占用，
 * 因此将参数改存到最后两页。
 * 注意：固件必须位于 0x0800F800（62 KB）以下，避免覆盖参数区。
 */
#define FLASH_STORAGE_PARAM_ADDR 0x0800F800 //第62页：电机结构参数
#define FLASH_STORAGE_ID_ADDR    0x0800FC00 //第63页：电机ID
#define FLASH_STORAGE_AVAIL_FLAG 0xA5A5A5A5 //Flash数据有效标志

//擦除电机结构参数
void Flash_EraseMotorParam()
{
	HAL_FLASH_Unlock();
	FLASH_EraseInitTypeDef erase;
	erase.TypeErase = FLASH_TYPEERASE_PAGES;
	erase.PageAddress = FLASH_STORAGE_PARAM_ADDR;
	erase.NbPages = 1;
	uint32_t error = 0;
	HAL_FLASHEx_Erase(&erase, &error);
	HAL_FLASH_Lock();
}

//将电机结构参数存入Flash
void Flash_SaveMotorParam(int poles, float zero_elec_angle, int dir)
{
	HAL_FLASH_Unlock();
	FLASH_EraseInitTypeDef erase;
	erase.TypeErase = FLASH_TYPEERASE_PAGES;
	erase.PageAddress = FLASH_STORAGE_PARAM_ADDR;
	erase.NbPages = 1;
	uint32_t error = 0;
	HAL_FLASHEx_Erase(&erase, &error);
	
	uint32_t buf[5];
	buf[0] = FLASH_STORAGE_AVAIL_FLAG;
	/* 按原始位保存参数，避免指针强转违反严格别名规则。 */
	memcpy(&buf[1], &poles, sizeof(poles));
	memcpy(&buf[2], &zero_elec_angle, sizeof(zero_elec_angle));
	memcpy(&buf[3], &dir, sizeof(dir));
	for(uint8_t i=0; i<4; i++)
		HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLASH_STORAGE_PARAM_ADDR+i*4, buf[i]);
	
	HAL_FLASH_Lock();
}

//从Flash中读取电机结构参数
int Flash_ReadMotorParam(int* poles, float* zero_elec_angle, int* dir)
{
	uint32_t *buf = (uint32_t*)FLASH_STORAGE_PARAM_ADDR;
	if(buf[0] != FLASH_STORAGE_AVAIL_FLAG)
		return -1;
	memcpy(poles, &buf[1], sizeof(*poles));
	memcpy(zero_elec_angle, &buf[2], sizeof(*zero_elec_angle));
	memcpy(dir, &buf[3], sizeof(*dir));
	return 0;
}

//将电机ID存入Flash
void Flash_SaveMotorID(uint8_t id)
{
	HAL_FLASH_Unlock();
	FLASH_EraseInitTypeDef erase;
	erase.TypeErase = FLASH_TYPEERASE_PAGES;
	erase.PageAddress = FLASH_STORAGE_ID_ADDR;
	erase.NbPages = 1;
	uint32_t error = 0;
	HAL_FLASHEx_Erase(&erase, &error);
	
	HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLASH_STORAGE_ID_ADDR, FLASH_STORAGE_AVAIL_FLAG);
	HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, FLASH_STORAGE_ID_ADDR+4, id);
	
	HAL_FLASH_Lock();
}

//从Flash中读取电机ID
uint8_t Flash_ReadMotorID()
{
	uint32_t *buf = (uint32_t*)FLASH_STORAGE_ID_ADDR;
	if(buf[0] != FLASH_STORAGE_AVAIL_FLAG)
		return 0;
	return buf[1];
}
