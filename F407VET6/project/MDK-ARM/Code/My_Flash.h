#ifndef __MY_FLASH_H
#define __MY_FLASH_H

#include <stdint.h>

// 参数保存成功
#define FLASH_PARAM_STATUS_OK                 (1U)
// 参数保存失败
#define FLASH_PARAM_STATUS_ERROR              (2U)

// 参数记录固定标识
#define FLASH_PARAM_MAGIC                     (0x50415241UL)
// 参数结构版本号
#define FLASH_PARAM_VERSION                   (0x0006U)
// 参数区单扇区大小，STM32F407 Sector 6/7 均为 128 KB
#define FLASH_PARAM_PAGE_SIZE                 (0x00020000UL)
// 参数区 A 扇区号
#define FLASH_PARAM_SECTOR_A                  (6U)
// 参数区 B 扇区号
#define FLASH_PARAM_SECTOR_B                  (7U)
// 参数区 A 扇区起始地址，使用前必须在下载配置中预留 Sector 6
#define FLASH_PARAM_PAGE_A                    (0x08040000UL)
// 参数区 B 扇区起始地址，使用前必须在下载配置中预留 Sector 7
#define FLASH_PARAM_PAGE_B                    (0x08060000UL)

typedef struct
{

	
  uint32_t user_data[2];                     // 用户扩展参数
} app_param_t;

// 初始化参数并从 Flash 恢复数据
uint8_t FlashParam_Init(void);

// 获取当前运行参数
app_param_t *FlashParam_Get(void);

// 将完整参数结构保存到 Flash
uint8_t FlashParam_Save(const app_param_t *param);

// 恢复默认参数并保存到 Flash
uint8_t FlashParam_ResetDefault(void);

#endif
