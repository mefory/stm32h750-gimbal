#include "soft_i2c.h"
#include "dwt_delay.h"

// PC4 SCL, PB7 SDA
#define IIC_SCL_PORT GPIOC
#define IIC_SCL_PIN  GPIO_PIN_4
#define IIC_SDA_PORT GPIOB
#define IIC_SDA_PIN  GPIO_PIN_7

#define IIC_SCL(n)  (n ? HAL_GPIO_WritePin(IIC_SCL_PORT, IIC_SCL_PIN, GPIO_PIN_SET) : HAL_GPIO_WritePin(IIC_SCL_PORT, IIC_SCL_PIN, GPIO_PIN_RESET))
#define IIC_SDA(n)  (n ? HAL_GPIO_WritePin(IIC_SDA_PORT, IIC_SDA_PIN, GPIO_PIN_SET) : HAL_GPIO_WritePin(IIC_SDA_PORT, IIC_SDA_PIN, GPIO_PIN_RESET))
#define READ_SDA    HAL_GPIO_ReadPin(IIC_SDA_PORT, IIC_SDA_PIN)

void IIC_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD; // Open Drain
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

    GPIO_InitStruct.Pin = IIC_SCL_PIN;
    HAL_GPIO_Init(IIC_SCL_PORT, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = IIC_SDA_PIN;
    HAL_GPIO_Init(IIC_SDA_PORT, &GPIO_InitStruct);

    IIC_SCL(1);
    IIC_SDA(1);
}

void IIC_Start(void)
{
    IIC_SDA(1);
    IIC_SCL(1);
    DWT_Delay_us(4);
    IIC_SDA(0);
    DWT_Delay_us(4);
    IIC_SCL(0);
}

void IIC_Stop(void)
{
    IIC_SCL(0);
    IIC_SDA(0);
    DWT_Delay_us(4);
    IIC_SCL(1);
    IIC_SDA(1);
    DWT_Delay_us(4);
}

uint8_t IIC_Wait_Ack(void)
{
    uint8_t ucErrTime = 0;
    IIC_SDA(1);
    DWT_Delay_us(1);
    IIC_SCL(1);
    DWT_Delay_us(1);
    while(READ_SDA)
    {
        ucErrTime++;
        if(ucErrTime > 250)
        {
            IIC_Stop();
            return 1;
        }
    }
    IIC_SCL(0);
    return 0;
}

void IIC_Ack(void)
{
    IIC_SCL(0);
    IIC_SDA(0);
    DWT_Delay_us(2);
    IIC_SCL(1);
    DWT_Delay_us(2);
    IIC_SCL(0);
}

void IIC_NAck(void)
{
    IIC_SCL(0);
    IIC_SDA(1);
    DWT_Delay_us(2);
    IIC_SCL(1);
    DWT_Delay_us(2);
    IIC_SCL(0);
}

void IIC_Send_Byte(uint8_t txd)
{
    uint8_t t;
    IIC_SCL(0);
    for(t=0; t<8; t++)
    {
        IIC_SDA((txd & 0x80) >> 7);
        txd <<= 1;
        DWT_Delay_us(2);
        IIC_SCL(1);
        DWT_Delay_us(2);
        IIC_SCL(0);
        DWT_Delay_us(2);
    }
}

uint8_t IIC_Read_Byte(unsigned char ack)
{
    unsigned char i, receive = 0;
    IIC_SDA(1);
    for(i=0; i<8; i++)
    {
        IIC_SCL(0);
        DWT_Delay_us(2);
        IIC_SCL(1);
        receive <<= 1;
        if(READ_SDA) receive++;
        DWT_Delay_us(1);
    }
    if (!ack)
        IIC_NAck();
    else
        IIC_Ack();
    return receive;
}

void IIC_Write_One_Byte(uint8_t daddr, uint8_t addr, uint8_t data)
{
    IIC_Start();
    IIC_Send_Byte(daddr); // Write
    IIC_Wait_Ack();
    IIC_Send_Byte(addr);
    IIC_Wait_Ack();
    IIC_Send_Byte(data);
    IIC_Wait_Ack();
    IIC_Stop();
}

uint8_t IIC_Read_One_Byte(uint8_t daddr, uint8_t addr)
{
    uint8_t temp = 0;
    IIC_Start();
    IIC_Send_Byte(daddr); // Write
    IIC_Wait_Ack();
    IIC_Send_Byte(addr);
    IIC_Wait_Ack();
    IIC_Start();
    IIC_Send_Byte(daddr | 1); // Read
    IIC_Wait_Ack();
    temp = IIC_Read_Byte(0);
    IIC_Stop();
    return temp;
}

void IIC_Read_Bytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t len, uint8_t* data)
{
    IIC_Start();
    IIC_Send_Byte(dev_addr);
    IIC_Wait_Ack();
    IIC_Send_Byte(reg_addr);
    IIC_Wait_Ack();
    
    IIC_Start();
    IIC_Send_Byte(dev_addr | 1);
    IIC_Wait_Ack();
    
    for(uint8_t i=0; i<len; i++)
    {
        data[i] = IIC_Read_Byte(i == (len-1) ? 0 : 1);
    }
    IIC_Stop();
}
