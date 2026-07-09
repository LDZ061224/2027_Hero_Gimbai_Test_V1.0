#ifndef __rc_SBUS_h
#define __rc_SBUS_h


#include "headfiles.h"

/* ----------------------- RC Channel Definition ---------------------------- */
#define RC_CH_VALUE_MIN             ((uint16_t)364 )
#define RC_CH_VALUE_OFFSET          ((uint16_t)1024)
#define RC_CH_VALUE_MAX             ((uint16_t)1684)

/* ----------------------- RC Switch Definition ----------------------------- */
#define SW_L                        s[1]
#define SW_R                        s[0]
#define SW_L_Last                   s_last[1]
#define SW_R_Last                   s_last[0]
#define RC_SW_UP                    ((uint16_t)1)
#define RC_SW_MID                   ((uint16_t)3)
#define RC_SW_DOWN                  ((uint16_t)2)

/* ----------------------- PC Mouse Definition ------------------------------ */
#define MOUSE_PRESSED               ((uint16_t)1)
#define MOUSE_RAISED                ((uint16_t)0)

/* ----------------------- PC Key Definition -------------------------------- */
#define KEY_PRESSED_OFFSET_W        ((uint16_t)0x01<<0)
#define KEY_PRESSED_OFFSET_S        ((uint16_t)0x01<<1)
#define KEY_PRESSED_OFFSET_A        ((uint16_t)0x01<<2)
#define KEY_PRESSED_OFFSET_D        ((uint16_t)0x01<<3)
#define KEY_PRESSED_OFFSET_Q        ((uint16_t)0x01<<4)
#define KEY_PRESSED_OFFSET_E        ((uint16_t)0x01<<5)
#define KEY_PRESSED_OFFSET_SHIFT    ((uint16_t)0x01<<6)
#define KEY_PRESSED_OFFSET_CTRL     ((uint16_t)0x01<<7)

#define RC_FRAME_LENGTH             (18u)
#define SBUS_RX_BUF_NUM             (36u)

/* ----------------------- Data Struct ------------------------------------- */
typedef struct __packed
{
    struct __packed
    {
        int16_t     ch[5];
        uint8_t     s[2];
        uint8_t     s_last[2];
    }rc;
    
    struct __packed
    {
        int16_t x;
        int16_t x_last;
        int16_t y;
        int16_t y_last;
        int16_t z;
        int16_t z_last;
        uint8_t press_l;
        uint8_t press_r;
    }mouse;
    
    struct __packed
    {
        uint16_t v;
    }key;

}RC_ctrl_t;

/* ----------------------- Internal Data ----------------------------------- */
extern RC_ctrl_t rc_ctrl;

void remote_control_init(void);
const RC_ctrl_t *get_remote_control_point(void);
void SBUS_callback(void);

#endif /* __rc_SBUS_h */

