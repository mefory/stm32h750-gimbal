/****
	***********************************************************************************************************************************************************************************
	*	@file  	w25q64.c
	*	@version V1.0
	*  @date    2023-xx-xx
	*	@author  
	*	@brief   QSPI驱动W25Qxx相关函数
   ************************************************************************************************************************************************************************************
   *  @description
	*
	*	本文件参考了反客科技的 stm32h743i_eval_qspi.c 驱动
	*
>>>>> 文件说明：
	*
	*  1.提供W25Q64的初始化、读写、擦除等基本功能
	*	2.使用HAL库直接操作，未使用DMA
	*
>>>>> 重要说明：
	*
	*	1.W25QXX的擦除时间是限定的，需注意超时时间
	*	2.读写速度受限于QSPI时钟和CPU访问方式
	*
	*******************************************************************************************************************************************************************************************
***/

#include "w25q64.h"
#include <stdio.h>

QSPI_HandleTypeDef hqspi;

static int8_t QSPI_W25Qxx_AutoPollingMemReady(void);
static int8_t QSPI_W25Qxx_WriteEnable(void);

/*************************************************************************************************
*	函 数 名: HAL_QSPI_MspInit
*	入口参数: hqspi - QSPI_HandleTypeDef定义的变量，即表示定义的QSPI句柄
*	返 回 值: 无
*	函数功能: QSPI引脚初始化函数
*	说    明: 该函数会被	MX_QUADSPI_Init 函数调用	
*************************************************************************************************/
void HAL_QSPI_MspInit(QSPI_HandleTypeDef* hqspi)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if(hqspi->Instance==QUADSPI)
    {
        __HAL_RCC_QSPI_CLK_ENABLE();
        __HAL_RCC_QSPI_FORCE_RESET();
        __HAL_RCC_QSPI_RELEASE_RESET();
        
        GPIO_QUADSPI_CLK_ENABLE;
        GPIO_QUADSPI_BK1_NCS_ENABLE;
        GPIO_QUADSPI_BK1_IO0_ENABLE;
        GPIO_QUADSPI_BK1_IO1_ENABLE;
        GPIO_QUADSPI_BK1_IO2_ENABLE;
        GPIO_QUADSPI_BK1_IO3_ENABLE;
        
        GPIO_InitStruct.Mode        = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull        = GPIO_NOPULL;
        GPIO_InitStruct.Speed       = GPIO_SPEED_FREQ_VERY_HIGH;
        
        GPIO_InitStruct.Pin         = QUADSPI_CLK_PIN;
        GPIO_InitStruct.Alternate   = QUADSPI_CLK_AF;
        HAL_GPIO_Init(QUADSPI_CLK_PORT, &GPIO_InitStruct);

        GPIO_InitStruct.Pin         = QUADSPI_BK1_NCS_PIN;
        GPIO_InitStruct.Alternate   = QUADSPI_BK1_NCS_AF;
        HAL_GPIO_Init(QUADSPI_BK1_NCS_PORT, &GPIO_InitStruct);
        
        GPIO_InitStruct.Pin         = QUADSPI_BK1_IO0_PIN;
        GPIO_InitStruct.Alternate   = QUADSPI_BK1_IO0_AF;
        HAL_GPIO_Init(QUADSPI_BK1_IO0_PORT, &GPIO_InitStruct);    
        
        GPIO_InitStruct.Pin         = QUADSPI_BK1_IO1_PIN;
        GPIO_InitStruct.Alternate   = QUADSPI_BK1_IO1_AF;
        HAL_GPIO_Init(QUADSPI_BK1_IO1_PORT, &GPIO_InitStruct);
        
        GPIO_InitStruct.Pin         = QUADSPI_BK1_IO2_PIN;
        GPIO_InitStruct.Alternate   = QUADSPI_BK1_IO2_AF;
        HAL_GPIO_Init(QUADSPI_BK1_IO2_PORT, &GPIO_InitStruct);            
        
        GPIO_InitStruct.Pin         = QUADSPI_BK1_IO3_PIN;
        GPIO_InitStruct.Alternate   = QUADSPI_BK1_IO3_AF;
        HAL_GPIO_Init(QUADSPI_BK1_IO3_PORT, &GPIO_InitStruct);
    }
}

/*************************************************************************************************
*	函 数 名: HAL_QSPI_MspDeInit
*	入口参数: hqspi - QSPI_HandleTypeDef定义的变量，即表示定义的QSPI句柄
*	返 回 值: 无
*	函数功能: QSPI引脚反初始化函数
*	说    明: 无	
*************************************************************************************************/
void HAL_QSPI_MspDeInit(QSPI_HandleTypeDef* hqspi)
{
    if(hqspi->Instance==QUADSPI)
    {
        __HAL_RCC_QSPI_CLK_DISABLE();
        HAL_GPIO_DeInit(QUADSPI_CLK_PORT, QUADSPI_CLK_PIN);
        HAL_GPIO_DeInit(QUADSPI_BK1_NCS_PORT, QUADSPI_BK1_NCS_PIN);
        HAL_GPIO_DeInit(QUADSPI_BK1_IO0_PORT, QUADSPI_BK1_IO0_PIN);
        HAL_GPIO_DeInit(QUADSPI_BK1_IO1_PORT, QUADSPI_BK1_IO1_PIN);
        HAL_GPIO_DeInit(QUADSPI_BK1_IO2_PORT, QUADSPI_BK1_IO2_PIN);
        HAL_GPIO_DeInit(QUADSPI_BK1_IO3_PORT, QUADSPI_BK1_IO3_PIN);
    }
}

/*************************************************************************************************
*	函 数 名: MX_QUADSPI_Init
*	入口参数: 无
*	返 回 值: 无
*	函数功能: 初始化 QSPI 配置
*	说    明: 无	
**************************************************************************************************/

static void MX_QUADSPI_Init(void)
{
    hqspi.Instance = QUADSPI;
    HAL_QSPI_DeInit(&hqspi);

    hqspi.Init.ClockPrescaler     = 1;  // 125MHz (assuming 250MHz input)
    hqspi.Init.FifoThreshold      = 32;
    hqspi.Init.SampleShifting     = QSPI_SAMPLE_SHIFTING_HALFCYCLE;
    hqspi.Init.FlashSize          = 22; // 2^(22+1) = 8MB
    hqspi.Init.ChipSelectHighTime = QSPI_CS_HIGH_TIME_1_CYCLE;
    hqspi.Init.ClockMode          = QSPI_CLOCK_MODE_3;
    hqspi.Init.FlashID            = QSPI_FLASH_ID_1;
    hqspi.Init.DualFlash          = QSPI_DUALFLASH_DISABLE;

    if (HAL_QSPI_Init(&hqspi) != HAL_OK)
    {
        // Initialization Error
    }
}

/*************************************************************************************************
*	函 数 名: BSP_W25Q_Init
*	入口参数: 无
*	返 回 值: QSPI_W25Qxx_OK - 初始化成功，W25Qxx_ERROR_INIT - 初始化错误
*	函数功能: 初始化 QSPI 配置，读取W25Q64ID
*	说    明: 无	
*************************************************************************************************/

int8_t BSP_W25Q_Init(void)
{
    uint32_t Device_ID;
    
    MX_QUADSPI_Init();
    BSP_W25Q_Reset();
    Device_ID = BSP_W25Q_ReadID();
    
    if( Device_ID == W25Qxx_FLASH_ID )
    {
        return W25Qxx_OK;
    }
    else
    {
        return W25Qxx_ERROR_INIT;
    }
}

/*************************************************************************************************
*	函 数 名: BSP_W25Q_Reset
*	入口参数: 无
*	返 回 值: QSPI_W25Qxx_OK - 复位成功，W25Qxx_ERROR_INIT - 初始化错误
*	函数功能: 复位器件
*	说    明: 无	
*************************************************************************************************/

int8_t BSP_W25Q_Reset(void)
{
    QSPI_CommandTypeDef s_command;

    s_command.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    s_command.AddressMode       = QSPI_ADDRESS_NONE;
    s_command.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    s_command.DdrMode           = QSPI_DDR_MODE_DISABLE;
    s_command.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    s_command.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;
    s_command.DataMode          = QSPI_DATA_NONE;
    s_command.DummyCycles       = 0;
    s_command.Instruction       = W25Qxx_CMD_EnableReset;

    if (HAL_QSPI_Command(&hqspi, &s_command, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return W25Qxx_ERROR_INIT;
    if (QSPI_W25Qxx_AutoPollingMemReady() != W25Qxx_OK) return W25Qxx_ERROR_AUTOPOLLING;

    s_command.Instruction = W25Qxx_CMD_ResetDevice;

    if (HAL_QSPI_Command(&hqspi, &s_command, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return W25Qxx_ERROR_INIT;
    if (QSPI_W25Qxx_AutoPollingMemReady() != W25Qxx_OK) return W25Qxx_ERROR_AUTOPOLLING;

    return W25Qxx_OK;
}

/*************************************************************************************************
*	函 数 名: BSP_W25Q_ReadID
*	入口参数: 无
*	返 回 值: W25Qxx_ID - 读取到的器件ID，0 - 通信、初始化错误
*	函数功能: 初始化 QSPI 配置，读取器件ID
*	说    明: 无	
**************************************************************************************************/

uint32_t BSP_W25Q_ReadID(void)
{
    QSPI_CommandTypeDef s_command;
    uint8_t QSPI_ReceiveBuff[3];
    uint32_t W25Qxx_ID;

    s_command.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    s_command.AddressSize       = QSPI_ADDRESS_24_BITS;
    s_command.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    s_command.DdrMode           = QSPI_DDR_MODE_DISABLE;
    s_command.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    s_command.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;
    s_command.AddressMode       = QSPI_ADDRESS_NONE;
    s_command.DataMode          = QSPI_DATA_1_LINE;
    s_command.DummyCycles       = 0;
    s_command.NbData            = 3;
    s_command.Instruction       = W25Qxx_CMD_JedecID;

    if (HAL_QSPI_Command(&hqspi, &s_command, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return 0;
    if (HAL_QSPI_Receive(&hqspi, QSPI_ReceiveBuff, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return 0;

    W25Qxx_ID = (QSPI_ReceiveBuff[0] << 16) | (QSPI_ReceiveBuff[1] << 8 ) | QSPI_ReceiveBuff[2];
    return W25Qxx_ID;
}

/*************************************************************************************************
*	函 数 名: QSPI_W25Qxx_AutoPollingMemReady
*	入口参数: 无
*	返 回 值: QSPI_W25Qxx_OK - 通信正常结束，W25Qxx_ERROR_AUTOPOLLING - 轮询等待无响应
*	函数功能: 使用自动轮询标志查询，等待通信结束
*	说    明: 每一次通信都应该调用次函数，等待通信结束，避免错误的操作	
**************************************************************************************************/

static int8_t QSPI_W25Qxx_AutoPollingMemReady(void)
{
    QSPI_CommandTypeDef     s_command;
    QSPI_AutoPollingTypeDef s_config;

    s_command.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    s_command.AddressMode       = QSPI_ADDRESS_NONE;
    s_command.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    s_command.DdrMode           = QSPI_DDR_MODE_DISABLE;
    s_command.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    s_command.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;
    s_command.DataMode          = QSPI_DATA_1_LINE;
    s_command.DummyCycles       = 0;
    s_command.Instruction       = W25Qxx_CMD_ReadStatus_REG1;

    s_config.Match           = 0;
    s_config.MatchMode       = QSPI_MATCH_MODE_AND;
    s_config.Interval        = 0x10;
    s_config.AutomaticStop   = QSPI_AUTOMATIC_STOP_ENABLE;
    s_config.StatusBytesSize = 1;
    s_config.Mask            = W25Qxx_Status_REG1_BUSY;

    if (HAL_QSPI_AutoPolling(&hqspi, &s_command, &s_config, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return W25Qxx_ERROR_AUTOPOLLING;
    }
    return W25Qxx_OK;
}

/*************************************************************************************************
*	函 数 名: QSPI_W25Qxx_WriteEnable
*	入口参数: 无
*	返 回 值: QSPI_W25Qxx_OK - 写使能成功，W25Qxx_ERROR_WriteEnable - 写使能失败
*	函数功能: 发送写使能命令
*	说    明: 无	
**************************************************************************************************/

static int8_t QSPI_W25Qxx_WriteEnable(void)
{
    QSPI_CommandTypeDef     s_command;
    QSPI_AutoPollingTypeDef s_config;

    s_command.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    s_command.AddressMode       = QSPI_ADDRESS_NONE;
    s_command.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    s_command.DdrMode           = QSPI_DDR_MODE_DISABLE;
    s_command.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    s_command.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;
    s_command.DataMode          = QSPI_DATA_NONE;
    s_command.DummyCycles       = 0;
    s_command.Instruction       = W25Qxx_CMD_WriteEnable;

    if (HAL_QSPI_Command(&hqspi, &s_command, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return W25Qxx_ERROR_WriteEnable;

    s_config.Match           = 0x02;
    s_config.Mask            = W25Qxx_Status_REG1_WEL;
    s_config.MatchMode       = QSPI_MATCH_MODE_AND;
    s_config.StatusBytesSize = 1;
    s_config.Interval        = 0x10;
    s_config.AutomaticStop   = QSPI_AUTOMATIC_STOP_ENABLE;

    s_command.Instruction    = W25Qxx_CMD_ReadStatus_REG1;
    s_command.DataMode       = QSPI_DATA_1_LINE;
    s_command.NbData         = 1;

    if (HAL_QSPI_AutoPolling(&hqspi, &s_command, &s_config, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
    {
        return W25Qxx_ERROR_AUTOPOLLING;
    }
    return W25Qxx_OK;
}

/*************************************************************************************************
*
*	函 数 名: BSP_W25Q_Erase_Sector
*
*	入口参数: SectorAddress - 要擦除的地址
*
*	返 回 值: QSPI_W25Qxx_OK - 擦除成功
*			    W25Qxx_ERROR_Erase - 擦除失败
*				 W25Qxx_ERROR_AUTOPOLLING - 轮询等待无响应
*
*	函数功能: 进行扇区擦除操作，每次擦除4K字节
*
*	说    明: 1.按照 W25Q64JV 数据手册给出的擦除参考时间，典型值为 45ms，最大值为400ms
*				 2.实际的擦除速度可能大于45ms，也可能小于45ms
*				 3.flash使用的时间越长，擦除所需时间也会越长
*
**************************************************************************************************/

int8_t BSP_W25Q_Erase_Sector(uint32_t SectorAddress)
{
    QSPI_CommandTypeDef s_command;

    s_command.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    s_command.AddressSize       = QSPI_ADDRESS_24_BITS;
    s_command.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    s_command.DdrMode           = QSPI_DDR_MODE_DISABLE;
    s_command.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    s_command.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;
    s_command.AddressMode       = QSPI_ADDRESS_1_LINE;
    s_command.DataMode          = QSPI_DATA_NONE;
    s_command.DummyCycles       = 0;
    s_command.Address           = SectorAddress;
    s_command.Instruction       = W25Qxx_CMD_SectorErase;

    if (QSPI_W25Qxx_WriteEnable() != W25Qxx_OK) return W25Qxx_ERROR_WriteEnable;
    if (HAL_QSPI_Command(&hqspi, &s_command, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return W25Qxx_ERROR_Erase;
    if (QSPI_W25Qxx_AutoPollingMemReady() != W25Qxx_OK) return W25Qxx_ERROR_AUTOPOLLING;
    
    return W25Qxx_OK;
}

/*************************************************************************************************
*
*	函 数 名: BSP_W25Q_Erase_Block
*
*	入口参数: BlockAddress - 要擦除的地址
*
*	返 回 值: QSPI_W25Qxx_OK - 擦除成功
*			    W25Qxx_ERROR_Erase - 擦除失败
*				 W25Qxx_ERROR_AUTOPOLLING - 轮询等待无响应
*
*	函数功能: 进行块擦除操作，每次擦除64K字节
*
*	说    明: 1.按照 W25Q64JV 数据手册给出的擦除参考时间，典型值为 150ms，最大值为2000ms
*				 2.实际的擦除速度可能大于150ms，也可能小于150ms
*				 3.flash使用的时间越长，擦除所需时间也会越长
*				 4.实际使用建议使用64K擦除，擦除的时间最快
*
**************************************************************************************************/

int8_t BSP_W25Q_Erase_Block(uint32_t BlockAddress)
{
    QSPI_CommandTypeDef s_command;

    s_command.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    s_command.AddressSize       = QSPI_ADDRESS_24_BITS;
    s_command.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    s_command.DdrMode           = QSPI_DDR_MODE_DISABLE;
    s_command.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    s_command.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;
    s_command.AddressMode       = QSPI_ADDRESS_1_LINE;
    s_command.DataMode          = QSPI_DATA_NONE;
    s_command.DummyCycles       = 0;
    s_command.Address           = BlockAddress;
    s_command.Instruction       = W25Qxx_CMD_BlockErase_64K;

    if (QSPI_W25Qxx_WriteEnable() != W25Qxx_OK) return W25Qxx_ERROR_WriteEnable;
    if (HAL_QSPI_Command(&hqspi, &s_command, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return W25Qxx_ERROR_Erase;
    if (QSPI_W25Qxx_AutoPollingMemReady() != W25Qxx_OK) return W25Qxx_ERROR_AUTOPOLLING;
    
    return W25Qxx_OK;
}

/*************************************************************************************************
*
*	函 数 名: BSP_W25Q_Erase_Chip
*
*	入口参数: 无
*
*	返 回 值: QSPI_W25Qxx_OK - 擦除成功
*			    W25Qxx_ERROR_Erase - 擦除失败
*				 W25Qxx_ERROR_AUTOPOLLING - 轮询等待无响应
*
*	函数功能: 进行整片擦除操作
*
*	说    明: 1.按照 W25Q64JV 数据手册给出的擦除参考时间，典型值为 20s，最大值为100s
*				 2.实际的擦除速度可能大于20s，也可能小于20s
*				 3.flash使用的时间越长，擦除所需时间也会越长
*
*************************************************************************************************/

int8_t BSP_W25Q_Erase_Chip(void)
{
    QSPI_CommandTypeDef s_command;
    QSPI_AutoPollingTypeDef s_config;

    s_command.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    s_command.AddressSize       = QSPI_ADDRESS_24_BITS;
    s_command.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    s_command.DdrMode           = QSPI_DDR_MODE_DISABLE;
    s_command.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    s_command.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;
    s_command.AddressMode       = QSPI_ADDRESS_NONE;
    s_command.DataMode          = QSPI_DATA_NONE;
    s_command.DummyCycles       = 0;
    s_command.Instruction       = W25Qxx_CMD_ChipErase;

    if (QSPI_W25Qxx_WriteEnable() != W25Qxx_OK) return W25Qxx_ERROR_WriteEnable;
    if (HAL_QSPI_Command(&hqspi, &s_command, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return W25Qxx_ERROR_Erase;

    s_config.Match           = 0;
    s_config.MatchMode       = QSPI_MATCH_MODE_AND;
    s_config.Interval        = 0x10;
    s_config.AutomaticStop   = QSPI_AUTOMATIC_STOP_ENABLE;
    s_config.StatusBytesSize = 1;
    s_config.Mask            = W25Qxx_Status_REG1_BUSY;

    s_command.Instruction    = W25Qxx_CMD_ReadStatus_REG1;
    s_command.DataMode       = QSPI_DATA_1_LINE;
    s_command.NbData         = 1;

    if (HAL_QSPI_AutoPolling(&hqspi, &s_command, &s_config, W25Qxx_ChipErase_TIMEOUT_MAX) != HAL_OK)
    {
        return W25Qxx_ERROR_AUTOPOLLING;
    }
    return W25Qxx_OK;
}

/**********************************************************************************************************
*
*	函 数 名: QSPI_W25Qxx_WritePage
*
*	入口参数: pBuffer 		 - 要写入的数据
*				 WriteAddr 		 - 要写入 W25Qxx 的地址
*				 NumByteToWrite - 数据长度，最大只能256字节
*
*	返 回 值: QSPI_W25Qxx_OK 		     - 写数据成功
*			    W25Qxx_ERROR_WriteEnable - 写使能失败
*				 W25Qxx_ERROR_TRANSMIT	  - 传输失败
*				 W25Qxx_ERROR_AUTOPOLLING - 轮询等待无响应
*
*	函数功能: 按页写入，最大只能256字节，在数据写入之前，请务必完成擦除操作
*
*	说    明: 1.Flash的写入时间和擦除时间一样，是限定的，并不是说QSPI驱动时钟133M就可以以这个速度进行写入
*				 2.按照 W25Q64JV 数据手册给出的 页(256字节) 写入参考时间，典型值为 0.4ms，最大值为3ms
*				 3.实际的写入速度可能大于0.4ms，也可能小于0.4ms
*				 4.Flash使用的时间越长，写入所需时间也会越长
*				 5.在数据写入之前，请务必完成擦除操作
*
***********************************************************************************************************/

static int8_t QSPI_W25Qxx_WritePage(uint8_t* pBuffer, uint32_t WriteAddr, uint16_t NumByteToWrite)
{
    QSPI_CommandTypeDef s_command;

    s_command.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    s_command.AddressSize       = QSPI_ADDRESS_24_BITS;
    s_command.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    s_command.DdrMode           = QSPI_DDR_MODE_DISABLE;
    s_command.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    s_command.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;
    s_command.AddressMode       = QSPI_ADDRESS_1_LINE;
    s_command.DataMode          = QSPI_DATA_4_LINES;
    s_command.DummyCycles       = 0;
    s_command.NbData            = NumByteToWrite;
    s_command.Address           = WriteAddr;
    s_command.Instruction       = W25Qxx_CMD_QuadInputPageProgram;

    if (QSPI_W25Qxx_WriteEnable() != W25Qxx_OK) return W25Qxx_ERROR_WriteEnable;
    if (HAL_QSPI_Command(&hqspi, &s_command, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return W25Qxx_ERROR_TRANSMIT;
    if (HAL_QSPI_Transmit(&hqspi, pBuffer, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return W25Qxx_ERROR_TRANSMIT;
    if (QSPI_W25Qxx_AutoPollingMemReady() != W25Qxx_OK) return W25Qxx_ERROR_AUTOPOLLING;
    
    return W25Qxx_OK;
}

/**********************************************************************************************************
*
*	函 数 名: BSP_W25Q_Write
*
*	入口参数: pData 		 - 要写入的数据
*				 WriteAddr 		 - 要写入 W25Qxx 的地址
*				 Size           - 数据长度，最大不能超过flash芯片的大小
*
*	返 回 值: QSPI_W25Qxx_OK 		     - 写数据成功
*			    W25Qxx_ERROR_WriteEnable - 写使能失败
*				 W25Qxx_ERROR_TRANSMIT	  - 传输失败
*				 W25Qxx_ERROR_AUTOPOLLING - 轮询等待无响应
*
*	函数功能: 写入数据，最大不能超过flash芯片的大小，请务必完成擦除操作
*
*	说    明: 1.Flash的写入时间和擦除时间一样，是有限定的，并不是说QSPI驱动时钟133M就可以以这个速度进行写入
*				 2.按照 W25Q64JV 数据手册给出的 页 写入参考时间，典型值为 0.4ms，最大值为3ms
*				 3.实际的写入速度可能大于0.4ms，也可能小于0.4ms
*				 4.Flash使用的时间越长，写入所需时间也会越长
*				 5.在数据写入之前，请务必完成擦除操作
*				 6.该函数移植于 stm32h743i_eval_qspi.c
*
**********************************************************************************************************/

int8_t BSP_W25Q_Write(uint8_t* pData, uint32_t WriteAddr, uint32_t Size)
{
    uint32_t end_addr, current_size, current_addr;
    uint8_t *write_data;

    current_size = W25Qxx_PageSize - (WriteAddr % W25Qxx_PageSize);

    if (current_size > Size)
    {
        current_size = Size;
    }

    current_addr = WriteAddr;
    end_addr = WriteAddr + Size;
    write_data = pData;

    do
    {
        if(QSPI_W25Qxx_WritePage(write_data, current_addr, current_size) != W25Qxx_OK)
        {
            return W25Qxx_ERROR_TRANSMIT;
        }
        else
        {
            current_addr += current_size;
            write_data += current_size;
            current_size = ((current_addr + W25Qxx_PageSize) > end_addr) ? (end_addr - current_addr) : W25Qxx_PageSize;
        }
    }
    while (current_addr < end_addr);

    return W25Qxx_OK;
}

/**********************************************************************************************************************************
*
*	函 数 名: BSP_W25Q_Read
*
*	入口参数: pBuffer 		 - 要读取的数据
*				 ReadAddr 		 - 要读取 W25Qxx 的地址
*				 NumByteToRead  - 数据长度，最大不能超过flash芯片的大小
*
*	返 回 值: QSPI_W25Qxx_OK 		     - 读数据成功
*				 W25Qxx_ERROR_TRANSMIT	  - 传输失败
*				 W25Qxx_ERROR_AUTOPOLLING - 轮询等待无响应
*
*	函数功能: 读取数据，最大不能超过flash芯片的大小
*
*	说    明: 1.Flash的读取速度取决于QSPI的通信时钟，最大不能超过133M
*				 2.这里使用的是1-4-4模式下(1线指令4线地址4线数据)，快速读取指令 Fast Read Quad I/O
*				 3.使用快速读取指令是有空周期的，具体参考W25Q64JV的手册  Fast Read Quad I/O  （0xEB）指令
*				 4.实际使用中，是否使用DMA、编译器的优化等级以及数据存储区的位置(内部 TCM SRAM 或者 AXI SRAM)都会影响读取的速度
*			    5.在本例程中，使用的是库函数进行直接读写，keil版本5.30，编译器AC6.14，编译等级Oz image size，读取速度为 7M字节/S ，
*		         数据放在 TCM SRAM 或者 AXI SRAM 都是差不多的结果
*		       6.因为CPU直接访问外设寄存器的效率很低，直接使用HAL库进行读写的话，速度很慢，使用MDMA进行读取，可以达到 58M字节/S
*	          7. W25Q64JV 所允许的最高驱动频率为133MHz，750的QSPI最高驱动频率也是133MHz ，但是对于HAL库函数直接读取而言，
*		          驱动时钟超过15M已经不会对性能有提升，对速度要求高的场合可以用MDMA的方式
*
****************************************************************************************************************FANKE************/

int8_t BSP_W25Q_Read(uint8_t* pBuffer, uint32_t ReadAddr, uint32_t NumByteToRead)
{
    QSPI_CommandTypeDef s_command;
    
    s_command.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    s_command.AddressSize       = QSPI_ADDRESS_24_BITS;
    s_command.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    s_command.DdrMode           = QSPI_DDR_MODE_DISABLE;
    s_command.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    s_command.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;
    s_command.AddressMode       = QSPI_ADDRESS_4_LINES;
    s_command.DataMode          = QSPI_DATA_4_LINES;
    s_command.DummyCycles       = 6;
    s_command.NbData            = NumByteToRead;
    s_command.Address           = ReadAddr;
    s_command.Instruction       = W25Qxx_CMD_FastReadQuad_IO;
    
    if (HAL_QSPI_Command(&hqspi, &s_command, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return W25Qxx_ERROR_TRANSMIT;
    if (HAL_QSPI_Receive(&hqspi, pBuffer, HAL_QPSI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) return W25Qxx_ERROR_TRANSMIT;
    if (QSPI_W25Qxx_AutoPollingMemReady() != W25Qxx_OK) return W25Qxx_ERROR_AUTOPOLLING;
    
    return W25Qxx_OK;
}

/*************************************************************************************************
*	函 数 名: BSP_W25Q_MemoryMappedMode
*	入口参数: 无
*	返 回 值: QSPI_W25Qxx_OK - 写使能成功，W25Qxx_ERROR_WriteEnable - 写使能失败
*	函数功能: 将QSPI设置为内存映射模式
*	说    明: 设置为内存映射模式时，只能读，不能写！！！	
**************************************************************************************************/

int8_t BSP_W25Q_MemoryMappedMode(void)
{
    QSPI_CommandTypeDef      s_command;
    QSPI_MemoryMappedTypeDef s_mem_mapped_cfg;

    s_command.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    s_command.AddressSize       = QSPI_ADDRESS_24_BITS;
    s_command.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    s_command.DdrMode           = QSPI_DDR_MODE_DISABLE;
    s_command.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    s_command.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;
    s_command.AddressMode       = QSPI_ADDRESS_4_LINES;
    s_command.DataMode          = QSPI_DATA_4_LINES;
    s_command.DummyCycles       = 6;
    s_command.Instruction       = W25Qxx_CMD_FastReadQuad_IO;
    
    s_mem_mapped_cfg.TimeOutActivation = QSPI_TIMEOUT_COUNTER_DISABLE;
    s_mem_mapped_cfg.TimeOutPeriod     = 0;

    BSP_W25Q_Reset();
    
    if (HAL_QSPI_MemoryMapped(&hqspi, &s_command, &s_mem_mapped_cfg) != HAL_OK)
    {
        return W25Qxx_ERROR_MemoryMapped;
    }

    return W25Qxx_OK;
}

/*************************************************************************************************
*	函 数 名: BSP_W25Q_EnterMemoryMappedMode
*	入口参数: 无
*	返 回 值: QSPI_W25Qxx_OK
*	函数功能: 将QSPI设置为内存映射模式 (Wrapper)
*	说    明: 	
**************************************************************************************************/

int8_t BSP_W25Q_EnterMemoryMappedMode(void) {
    return BSP_W25Q_MemoryMappedMode();
}
