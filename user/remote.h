#ifndef _REMOTE_H_
#define _REMOTE_H_
#define DBUS_BUFFER_SIZE  18   // DBUS 数据帧长度为 18 字节
#include <stdint.h>
typedef struct
{
    uint16_t ch0;
    uint16_t ch1;
    uint16_t ch2;
    uint16_t ch3;
    uint8_t  s1;
    uint8_t  s2;
} RC;
typedef struct
 {
    int16_t x;
    int16_t y;
    int16_t z;
    uint8_t press_l;
    uint8_t press_r;
 } mouse;
typedef struct
 {
    uint16_t v;
 }key;
extern RC rc_ctrl;
extern mouse mouse_ctrl;
extern key key_ctrl;
extern uint8_t dbus_buf[18];

void Remote_Decode(void);

#endif
