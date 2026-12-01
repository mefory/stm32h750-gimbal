/**
 * @file    oled.c
 * @brief   OLED显示屏驱动模块（硬件I2C实现）
 * @details 1.3寸 OLED 屏幕驱动，使用 SSD1306 控制器
 *          - 分辨率: 128x64
 *          - 通信协议: 硬件I2C4 (PB8-SCL, PB9-SDA)
 *          - I2C地址: 0x78
 */

#include "oled.h"
#include "oledfont.h"
#include <string.h>

/* ==================== 外部变量 ==================== */

extern I2C_HandleTypeDef hi2c4;

#define OLED_I2C_ADDR 0x78

static uint8_t s_OledOnline = 0;
static uint32_t s_OledErrorCount = 0;

/* ==================== 底层通信函数 ==================== */

/**
 * @brief  OLED写字节（统一接口）
 * @param  dat: 要写入的数据
 * @param  cmd: 命令/数据标志 (0=命令, 1=数据)
 */
static HAL_StatusTypeDef OLED_WriteBuf(uint8_t control, const uint8_t *data,
                                       uint16_t len, uint32_t timeout_ms) {
  if (len == 0)
    return HAL_OK;
  if (!s_OledOnline)
    return HAL_ERROR;

  HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
      &hi2c4, OLED_I2C_ADDR, control, I2C_MEMADD_SIZE_8BIT, (uint8_t *)data,
      len, timeout_ms);
  if (status != HAL_OK) {
    s_OledErrorCount++;
    s_OledOnline = 0;
  }
  return status;
}

void OLED_WR_Byte(unsigned dat, unsigned cmd) {
  uint8_t data = (uint8_t)dat;
  uint8_t control = (cmd == OLED_CMD) ? 0x00u : 0x40u;
  (void)OLED_WriteBuf(control, &data, 1, 10);
}

static void OLED_WriteCommandBuf(const uint8_t *data, uint16_t len) {
  (void)OLED_WriteBuf(0x00, data, len, 5);
}

static void OLED_WriteDataBuf(const uint8_t *data, uint16_t len) {
  (void)OLED_WriteBuf(0x40, data, len, 8);
}

uint8_t OLED_IsOnline(void) { return s_OledOnline; }

uint32_t OLED_GetErrorCount(void) { return s_OledErrorCount; }

static void OLED_SendInitSequence(void) {
  static const uint8_t commands[] = {
      0xAE, 0x02, 0x10, 0x40, 0xB0, 0x81, 0xFF, 0xA1, 0xA6,
      0xA8, 0x3F, 0xC8, 0xD3, 0x00, 0xD5, 0x80, 0xD8, 0x05,
      0xD9, 0xF1, 0xDA, 0x12, 0xDB, 0x30, 0x8D, 0x14, 0xAF,
  };
  OLED_WriteCommandBuf(commands, sizeof(commands));
}

uint8_t OLED_TryRecover(void) {
  if (s_OledOnline)
    return 1;

  (void)HAL_I2C_DeInit(&hi2c4);
  if (HAL_I2C_Init(&hi2c4) != HAL_OK)
    return 0;
  if (HAL_I2C_IsDeviceReady(&hi2c4, OLED_I2C_ADDR, 1, 5) != HAL_OK)
    return 0;

  s_OledOnline = 1;
  OLED_SendInitSequence();
  if (!s_OledOnline)
    return 0;
  OLED_Clear();
  return s_OledOnline;
}

/* ==================== OLED显示控制函数 ==================== */

/**
 * @brief  用指定数据填充整个屏幕
 * @param  fill_Data: 填充的字节数据
 */
void fill_picture(unsigned char fill_Data) {
  uint8_t page_data[128];
  memset(page_data, fill_Data, sizeof(page_data));

  unsigned char m;
  for (m = 0; m < 8; m++) {
    OLED_Set_Pos(0, m);
    OLED_WriteDataBuf(page_data, sizeof(page_data));
    if (!s_OledOnline)
      break;
  }
}

// 坐标设置
void OLED_Set_Pos(unsigned char x, unsigned char y) {
  uint8_t commands[3] = {
      (uint8_t)(0xb0u + y),
      (uint8_t)((((x + 2u) & 0xf0u) >> 4) | 0x10u),
      (uint8_t)((x + 2u) & 0x0fu),
  };
  OLED_WriteCommandBuf(commands, sizeof(commands));
}

// 开启OLED显示
void OLED_Display_On(void) {
  OLED_WR_Byte(0X8D, OLED_CMD); // SET DCDC命令
  OLED_WR_Byte(0X14, OLED_CMD); // DCDC ON
  OLED_WR_Byte(0XAF, OLED_CMD); // DISPLAY ON
}

// 关闭OLED显示
void OLED_Display_Off(void) {
  OLED_WR_Byte(0X8D, OLED_CMD); // SET DCDC命令
  OLED_WR_Byte(0X10, OLED_CMD); // DCDC OFF
  OLED_WR_Byte(0XAE, OLED_CMD); // DISPLAY OFF
}

// 清屏函数,清完屏,整个屏幕是黑色的!和没点亮一样!!!
void OLED_Clear(void) {
  uint8_t zeros[128] = {0};
  u8 i;
  for (i = 0; i < 8; i++) {
    OLED_Set_Pos(0, i);
    OLED_WriteDataBuf(zeros, sizeof(zeros));
    if (!s_OledOnline)
      break;
  }
}

void OLED_On(void) {
  uint8_t ones[128];
  memset(ones, 0xff, sizeof(ones));

  u8 i;
  for (i = 0; i < 8; i++) {
    OLED_Set_Pos(0, i);
    OLED_WriteDataBuf(ones, sizeof(ones));
    if (!s_OledOnline)
      break;
  }
}

// 在指定位置显示一个字符,包括部分字符
// x:0~127
// y:0~63
// mode:0,反白显示;1,正常显示
// size:选择字体 16/12
void OLED_ShowChar(u8 x, u8 y, u8 chr, u8 Char_Size) {
  unsigned char c = 0;
  if (chr < ' ' || chr > '~')
    chr = ' ';
  c = chr - ' '; // 得到偏移后的值
  if (x > Max_Column - 1) {
    x = 0;
    y = y + 2;
  }
  if (Char_Size == 16) {
    if (y >= 7)
      return;
    OLED_Set_Pos(x, y);
    OLED_WriteDataBuf(&F8X16[c * 16], 8);
    OLED_Set_Pos(x, y + 1);
    OLED_WriteDataBuf(&F8X16[c * 16 + 8], 8);
  } else {
    if (y >= 8)
      return;
    OLED_Set_Pos(x, y);
    OLED_WriteDataBuf(F6x8[c], 6);
  }
}

// m^n函数
u32 oled_pow(u8 m, u8 n) {
  u32 result = 1;
  while (n--)
    result *= m;
  return result;
}

// 显示2个数字
// x,y :起点坐标
// len :数字的位数
// size:字体大小
// mode:模式	0,填充模式;1,叠加模式
// num:数值(0~4294967295);
void OLED_ShowNum(u8 x, u8 y, u32 num, u8 len, u8 size2) {
  u8 t, temp;
  u8 enshow = 0;
  for (t = 0; t < len; t++) {
    temp = (num / oled_pow(10, len - t - 1)) % 10;
    if (enshow == 0 && t < (len - 1)) {
      if (temp == 0) {
        OLED_ShowChar(x + (size2 / 2) * t, y, ' ', size2);
        continue;
      } else
        enshow = 1;
    }
    OLED_ShowChar(x + (size2 / 2) * t, y, temp + '0', size2);
  }
}

// 显示一个字符号串
void OLED_ShowString(u8 x, u8 y, const char *chr, u8 Char_Size) {
  if (chr == NULL || !s_OledOnline)
    return;

  if (Char_Size == 16) {
    uint8_t top[128];
    uint8_t bottom[128];
    uint8_t j = 0;

    while (chr[j] != '\0') {
      uint8_t start_x = x;
      uint16_t bytes = 0;

      while (chr[j] != '\0' && x <= 120 && bytes <= 120) {
        uint8_t c = (chr[j] >= ' ' && chr[j] <= '~')
                        ? (uint8_t)(chr[j] - ' ')
                        : 0;
        memcpy(&top[bytes], &F8X16[c * 16], 8);
        memcpy(&bottom[bytes], &F8X16[c * 16 + 8], 8);
        bytes += 8;
        x += 8;
        j++;
      }

      OLED_Set_Pos(start_x, y);
      OLED_WriteDataBuf(top, bytes);
      OLED_Set_Pos(start_x, y + 1);
      OLED_WriteDataBuf(bottom, bytes);

      if (x > 120) {
        x = 0;
        y += 2;
      }
    }
    return;
  }

  unsigned char j = 0;
  while (chr[j] != '\0') {
    OLED_ShowChar(x, y, chr[j], Char_Size);
    x += 8;
    if (x > 120) {
      x = 0;
      y += 2;
    }
    j++;
  }
}

/***********功能描述：显示显示BMP图片128×64起始点坐标(x,y),x的范围0～127，y为页的范围0～7*****************/
void OLED_DrawBMP(unsigned char x0, unsigned char y0, unsigned char x1,
                  unsigned char y1, const unsigned char BMP[]) {
  if (BMP == NULL || x1 <= x0 || x1 > Max_Column || y0 >= 8 || y1 > 8 ||
      y1 <= y0) {
    return;
  }

  unsigned int j = 0;
  unsigned char y;
  uint16_t width = (uint16_t)(x1 - x0);
  for (y = y0; y < y1; y++) {
    OLED_Set_Pos(x0, y);
    OLED_WriteDataBuf(&BMP[j], width);
    j += width;
    if (!s_OledOnline)
      break;
  }
}

// 初始化SSD1306
void OLED_Init(void) {
  // I2C4和GPIO已在 MX_I2C4_Init() 中初始化

  // 延时等待屏幕上电稳定
  HAL_Delay(200);

  s_OledErrorCount = 0;
  s_OledOnline = 1;
  OLED_SendInitSequence();
}
