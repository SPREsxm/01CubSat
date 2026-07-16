// Minimal config.h for sstv_encoder (Companion test)
#ifndef SUBSTAR_CONFIG_H
#define SUBSTAR_CONFIG_H
#include <Arduino.h>

#define SSTV_VIS_CODE        8
#define SSTV_WIDTH           320
#define SSTV_HEIGHT          240

// Debug macros
#define DEBUG_ENABLE         1
#if DEBUG_ENABLE
  #define D_PRINT(x)      Serial.print(x)
  #define D_PRINTLN(x)    Serial.println(x)
  #define D_PRINTF(...)   Serial.printf(__VA_ARGS__)
#else
  #define D_PRINT(x)
  #define D_PRINTLN(x)
  #define D_PRINTF(...)
#endif

#endif
