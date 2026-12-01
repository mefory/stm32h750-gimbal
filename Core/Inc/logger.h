#ifndef __LOGGER_H
#define __LOGGER_H

#include "main.h"

void Logger_Init(void);
void Logger_Print(const char* fmt, ...);
void Logger_Clear(void);
void Logger_Dump(void);

#endif
