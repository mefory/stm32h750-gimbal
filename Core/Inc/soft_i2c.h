#ifndef __SOFT_I2C_H
#define __SOFT_I2C_H

#include "main.h"

void IIC_Init(void);
void IIC_Start(void);
void IIC_Stop(void);
void IIC_Send_Byte(uint8_t txd);
uint8_t IIC_Read_Byte(unsigned char ack);
uint8_t IIC_Wait_Ack(void);
void IIC_Ack(void);
void IIC_NAck(void);

void IIC_Write_One_Byte(uint8_t daddr,uint8_t addr,uint8_t data);
uint8_t IIC_Read_One_Byte(uint8_t daddr,uint8_t addr);
void IIC_Read_Bytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t len, uint8_t* data);

#endif
