#ifndef SYSTEM_H
#define SYSTEM_H

#include <stdint.h>

void System_Init(void);
void MainSystem_Update(void);

uint32_t System_GetTickCount(void);

#endif