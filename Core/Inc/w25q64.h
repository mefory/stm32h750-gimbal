#ifndef __W25Q64_H
#define __W25Q64_H

#include "main.h"

/*----------------------------------------------- Error Codes -------------------------------------------*/
#define W25Qxx_OK                    0
#define W25Qxx_ERROR_INIT           -1
#define W25Qxx_ERROR_WriteEnable    -2
#define W25Qxx_ERROR_AUTOPOLLING    -3
#define W25Qxx_ERROR_Erase          -4
#define W25Qxx_ERROR_TRANSMIT       -5
#define W25Qxx_ERROR_MemoryMapped   -6

/*----------------------------------------------- Commands -------------------------------------------*/
#define W25Qxx_CMD_EnableReset          0x66
#define W25Qxx_CMD_ResetDevice          0x99
#define W25Qxx_CMD_JedecID              0x9F
#define W25Qxx_CMD_WriteEnable          0X06

#define W25Qxx_CMD_SectorErase          0x20        // 4KB
#define W25Qxx_CMD_BlockErase_32K       0x52        // 32KB
#define W25Qxx_CMD_BlockErase_64K       0xD8        // 64KB
#define W25Qxx_CMD_ChipErase            0xC7        // Chip Erase

#define W25Qxx_CMD_QuadInputPageProgram 0x32        // 1-1-4 Page Program
#define W25Qxx_CMD_FastReadQuad_IO      0xEB        // 1-4-4 Fast Read

#define W25Qxx_CMD_ReadStatus_REG1      0X05
#define W25Qxx_Status_REG1_BUSY         0x01
#define W25Qxx_Status_REG1_WEL          0x02

/*----------------------------------------------- Parameters -------------------------------------------*/
#define W25Qxx_PageSize                 256
#define W25Qxx_FlashSize                0x800000    // 8MB
#define W25Qxx_FLASH_ID                 0Xef4017    // W25Q64 JEDEC ID
#define W25Qxx_ChipErase_TIMEOUT_MAX    100000U
#define W25Qxx_Mem_Addr                 0x90000000 

/*----------------------------------------------- GPIO Definitions --------------------------------------*/
#define QUADSPI_CLK_PIN                 GPIO_PIN_2
#define QUADSPI_CLK_PORT                GPIOB
#define QUADSPI_CLK_AF                  GPIO_AF9_QUADSPI
#define GPIO_QUADSPI_CLK_ENABLE         __HAL_RCC_GPIOB_CLK_ENABLE()

#define QUADSPI_BK1_NCS_PIN             GPIO_PIN_6
#define QUADSPI_BK1_NCS_PORT            GPIOB
#define QUADSPI_BK1_NCS_AF              GPIO_AF10_QUADSPI
#define GPIO_QUADSPI_BK1_NCS_ENABLE     __HAL_RCC_GPIOB_CLK_ENABLE()

#define QUADSPI_BK1_IO0_PIN             GPIO_PIN_11
#define QUADSPI_BK1_IO0_PORT            GPIOD
#define QUADSPI_BK1_IO0_AF              GPIO_AF9_QUADSPI
#define GPIO_QUADSPI_BK1_IO0_ENABLE     __HAL_RCC_GPIOD_CLK_ENABLE()

#define QUADSPI_BK1_IO1_PIN             GPIO_PIN_12
#define QUADSPI_BK1_IO1_PORT            GPIOD
#define QUADSPI_BK1_IO1_AF              GPIO_AF9_QUADSPI
#define GPIO_QUADSPI_BK1_IO1_ENABLE     __HAL_RCC_GPIOD_CLK_ENABLE()

#define QUADSPI_BK1_IO2_PIN             GPIO_PIN_2
#define QUADSPI_BK1_IO2_PORT            GPIOE
#define QUADSPI_BK1_IO2_AF              GPIO_AF9_QUADSPI
#define GPIO_QUADSPI_BK1_IO2_ENABLE     __HAL_RCC_GPIOE_CLK_ENABLE()

#define QUADSPI_BK1_IO3_PIN             GPIO_PIN_13
#define QUADSPI_BK1_IO3_PORT            GPIOD
#define QUADSPI_BK1_IO3_AF              GPIO_AF9_QUADSPI
#define GPIO_QUADSPI_BK1_IO3_ENABLE     __HAL_RCC_GPIOD_CLK_ENABLE()

/*----------------------------------------------- Functions -------------------------------------------*/
int8_t   BSP_W25Q_Init(void);
int8_t   BSP_W25Q_Reset(void);
uint32_t BSP_W25Q_ReadID(void);
int8_t   BSP_W25Q_MemoryMappedMode(void);
int8_t   BSP_W25Q_EnterMemoryMappedMode(void); // Alias

int8_t   BSP_W25Q_Erase_Sector(uint32_t SectorAddress);
int8_t   BSP_W25Q_Erase_Block(uint32_t BlockAddress);
int8_t   BSP_W25Q_Erase_Chip(void);

int8_t   BSP_W25Q_Write(uint8_t* pData, uint32_t WriteAddr, uint32_t Size);
int8_t   BSP_W25Q_Read(uint8_t* pBuffer, uint32_t ReadAddr, uint32_t NumByteToRead);

#endif
