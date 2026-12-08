#include "My_Flash.h"

#include <string.h>

#include "main.h"

// 参数记录的 32 位字数量
#define FLASH_PARAM_RECORD_WORDS              (sizeof(flash_param_record_t) / sizeof(uint32_t))
// 参数页可保存的最大 32 位字数量
#define FLASH_PARAM_PAGE_WORD_CAPACITY        (FLASH_PARAM_PAGE_SIZE / sizeof(uint32_t))

typedef struct
{
    uint32_t magic;                            // 参数区固定标识
    uint16_t version;                          // 参数结构版本
    uint16_t length;                           // 参数数据长度
    uint32_t sequence;                         // 参数保存序号
    app_param_t data;                          // 用户参数数据
    uint32_t crc32;                            // 参数数据 CRC32 校验值
} flash_param_record_t;

typedef char flash_param_record_size_check[(FLASH_PARAM_RECORD_WORDS <= FLASH_PARAM_PAGE_WORD_CAPACITY) ? 1 : -1];

static app_param_t g_app_param;
static uint32_t g_flash_param_sequence;
static uint32_t g_flash_param_active_page = FLASH_PARAM_PAGE_B;

/**
 * @brief 计算参数数据的 CRC32 校验值
 * @param data 待计算的数据首地址
 * @param length 数据长度，单位为字节
 * @return CRC32 校验值
 */
static uint32_t FlashParam_CalculateCrc32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t byte_index;
    uint8_t bit_index;

    // 逐字节计算 CRC32 校验值
    for(byte_index = 0U; byte_index < length; byte_index++)
    {
        crc ^= data[byte_index];

        // 逐位执行 CRC32 多项式运算
        for(bit_index = 0U; bit_index < 8U; bit_index++)
        {
            if((crc & 1U) != 0U)
            {
                crc = (crc >> 1U) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1U;
            }
        }
    }

    return ~crc;
}

/**
 * @brief 设置参数默认值
 * @param param 参数结构首地址
 * @return 无
 */
static void FlashParam_SetDefault(app_param_t *param)
{
    memset(param, 0, sizeof(app_param_t));

    // 清零全部参数和扩展区域
    memset(param, 0, sizeof(app_param_t));

}

/**
 * @brief 从指定扇区读取一条参数记录
 * @param page_addr 参数扇区起始地址
 * @param record 参数记录首地址
 * @return 无
 */
static void FlashParam_ReadRecord(uint32_t page_addr, flash_param_record_t *record)
{
    uint32_t word_index;

    // 按 F407 连续 32 位字地址读取完整记录
    for(word_index = 0U; word_index < FLASH_PARAM_RECORD_WORDS; word_index++)
    {
        ((uint32_t *)record)[word_index] = *(const volatile uint32_t *)(page_addr + word_index * sizeof(uint32_t));
    }
}

/**
 * @brief 获取参数扇区对应的 HAL 扇区号
 * @param page_addr 参数扇区起始地址
 * @return HAL Flash 扇区号
 */
static uint32_t FlashParam_GetSector(uint32_t page_addr)
{
    // 根据参数区起始地址选择固定扇区
    if(page_addr == FLASH_PARAM_PAGE_A)
    {
        return FLASH_SECTOR_6;
    }

    return FLASH_SECTOR_7;
}

/**
 * @brief 擦除指定参数扇区
 * @param page_addr 待擦除的参数扇区起始地址
 * @return 1 为成功，2 为失败
 */
static uint8_t FlashParam_ErasePage(uint32_t page_addr)
{
    FLASH_EraseInitTypeDef erase_init;
    uint32_t sector_error;

    // 配置 F407 单扇区擦除参数
    erase_init.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase_init.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    erase_init.Sector = FlashParam_GetSector(page_addr);
    erase_init.NbSectors = 1U;

    // 执行参数扇区擦除
    if(HAL_FLASHEx_Erase(&erase_init, &sector_error) != HAL_OK)
    {
        return FLASH_PARAM_STATUS_ERROR;
    }

    return FLASH_PARAM_STATUS_OK;
}

/**
 * @brief 写入一条完整参数记录
 * @param page_addr 目标参数扇区起始地址
 * @param record 待写入的参数记录首地址
 * @return 1 为成功，2 为失败
 */
static uint8_t FlashParam_WriteRecord(uint32_t page_addr, const flash_param_record_t *record)
{
    uint32_t word_index;
    uint32_t flash_addr = page_addr;

    // 解锁 Flash，允许擦除和写入参数扇区
    if(HAL_FLASH_Unlock() != HAL_OK)
    {
        return FLASH_PARAM_STATUS_ERROR;
    }

    // 擦除目标扇区，确保编程区域处于全 1 状态
    if(FlashParam_ErasePage(page_addr) != FLASH_PARAM_STATUS_OK)
    {
        HAL_FLASH_Lock();
        return FLASH_PARAM_STATUS_ERROR;
    }

    // 按连续 32 位字地址写入完整参数记录
    for(word_index = 0U; word_index < FLASH_PARAM_RECORD_WORDS; word_index++)
    {
        if(HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, flash_addr, ((const uint32_t *)record)[word_index]) != HAL_OK)
        {
            HAL_FLASH_Lock();
            return FLASH_PARAM_STATUS_ERROR;
        }

        // 移动到下一个 32 位字地址
        flash_addr += sizeof(uint32_t);
    }

    // 锁定 Flash，恢复写保护
    if(HAL_FLASH_Lock() != HAL_OK)
    {
        return FLASH_PARAM_STATUS_ERROR;
    }

    return FLASH_PARAM_STATUS_OK;
}

/**
 * @brief 校验参数记录格式和数据完整性
 * @param record 待校验的参数记录首地址
 * @return 1 为有效，2 为无效
 */
static uint8_t FlashParam_IsRecordValid(const flash_param_record_t *record)
{
    uint32_t crc32;

    // 检查记录标识、版本和数据长度
    if((record->magic != FLASH_PARAM_MAGIC) ||
       (record->version != FLASH_PARAM_VERSION) ||
       (record->length != sizeof(app_param_t)))
    {
        return FLASH_PARAM_STATUS_ERROR;
    }

    // 校验参数数据的 CRC32 值
    crc32 = FlashParam_CalculateCrc32((const uint8_t *)&record->data, sizeof(app_param_t));
    if(crc32 != record->crc32)
    {
        return FLASH_PARAM_STATUS_ERROR;
    }

    return FLASH_PARAM_STATUS_OK;
}

/**
 * @brief 判断第一个序号是否比第二个序号更新
 * @param sequence_a 第一个保存序号
 * @param sequence_b 第二个保存序号
 * @return 1 为第一个更新，2 为第一个未更新
 */
static uint8_t FlashParam_IsSequenceNewer(uint32_t sequence_a, uint32_t sequence_b)
{
    // 使用有符号差值处理序号自然回绕
    if((int32_t)(sequence_a - sequence_b) > 0)
    {
        return FLASH_PARAM_STATUS_OK;
    }

    return FLASH_PARAM_STATUS_ERROR;
}

/**
 * @brief 初始化参数并从 Flash 恢复数据
 * @param 无
 * @return 1 为成功，2 为失败
 */
uint8_t FlashParam_Init(void)
{
    flash_param_record_t record_a;
    flash_param_record_t record_b;
    uint8_t record_a_valid;
    uint8_t record_b_valid;

    // 读取 A、B 两个参数扇区的记录
    FlashParam_ReadRecord(FLASH_PARAM_PAGE_A, &record_a);
    FlashParam_ReadRecord(FLASH_PARAM_PAGE_B, &record_b);
    record_a_valid = FlashParam_IsRecordValid(&record_a);
    record_b_valid = FlashParam_IsRecordValid(&record_b);

    // 选择序号较新的有效记录
    if((record_a_valid == FLASH_PARAM_STATUS_OK) &&
       ((record_b_valid != FLASH_PARAM_STATUS_OK) ||
        (FlashParam_IsSequenceNewer(record_a.sequence, record_b.sequence) == FLASH_PARAM_STATUS_OK)))
    {
        g_app_param = record_a.data;
        g_flash_param_sequence = record_a.sequence;
        g_flash_param_active_page = FLASH_PARAM_PAGE_A;
        return FLASH_PARAM_STATUS_OK;
    }

    // 使用 B 扇区的有效记录
    if(record_b_valid == FLASH_PARAM_STATUS_OK)
    {
        g_app_param = record_b.data;
        g_flash_param_sequence = record_b.sequence;
        g_flash_param_active_page = FLASH_PARAM_PAGE_B;
        return FLASH_PARAM_STATUS_OK;
    }

    // 两个扇区均无效时加载默认值并建立第一条记录
    FlashParam_SetDefault(&g_app_param);
    g_flash_param_sequence = 0U;
    g_flash_param_active_page = FLASH_PARAM_PAGE_B;
    return FlashParam_Save(&g_app_param);
}

/**
 * @brief 获取当前运行参数
 * @param 无
 * @return 当前参数结构首地址
 */
app_param_t *FlashParam_Get(void)
{
    return &g_app_param;
}

/**
 * @brief 将完整参数结构保存到 Flash
 * @param param 待保存的参数结构首地址
 * @return 1 为成功，2 为失败
 */
uint8_t FlashParam_Save(const app_param_t *param)
{
    flash_param_record_t record;
    flash_param_record_t verify_record;
    uint32_t target_page;

    // 检查输入参数并确定备用扇区
    if(param == NULL)
    {
        return FLASH_PARAM_STATUS_ERROR;
    }
    target_page = (g_flash_param_active_page == FLASH_PARAM_PAGE_A) ? FLASH_PARAM_PAGE_B : FLASH_PARAM_PAGE_A;

    // 组装完整参数记录并计算数据 CRC32
    memset(&record, 0, sizeof(flash_param_record_t));
    record.magic = FLASH_PARAM_MAGIC;
    record.version = FLASH_PARAM_VERSION;
    record.length = sizeof(app_param_t);
    record.sequence = g_flash_param_sequence + 1U;
    record.data = *param;
    record.crc32 = FlashParam_CalculateCrc32((const uint8_t *)&record.data, sizeof(app_param_t));

    // 写入备用扇区，掉电时原有效扇区保持不变
    if(FlashParam_WriteRecord(target_page, &record) != FLASH_PARAM_STATUS_OK)
    {
        return FLASH_PARAM_STATUS_ERROR;
    }

    // 回读并校验新记录，确认写入结果正确
    FlashParam_ReadRecord(target_page, &verify_record);
    if((FlashParam_IsRecordValid(&verify_record) != FLASH_PARAM_STATUS_OK) ||
       (verify_record.sequence != record.sequence))
    {
        return FLASH_PARAM_STATUS_ERROR;
    }

    // 更新运行参数和当前有效扇区信息
    g_app_param = verify_record.data;
    g_flash_param_sequence = verify_record.sequence;
    g_flash_param_active_page = target_page;
    return FLASH_PARAM_STATUS_OK;
}

/**
 * @brief 恢复默认参数并保存到 Flash
 * @param 无
 * @return 1 为成功，2 为失败
 */
uint8_t FlashParam_ResetDefault(void)
{
    app_param_t default_param;

    // 在临时结构中生成默认参数，避免保存失败时覆盖运行参数
    FlashParam_SetDefault(&default_param);
    return FlashParam_Save(&default_param);
}
