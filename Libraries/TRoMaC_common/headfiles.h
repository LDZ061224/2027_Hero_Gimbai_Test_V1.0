#ifndef __headfiles_h
#define __headfiles_h

#include "stdio.h"
#include "stdint.h"
#include "string.h"
#include "stdlib.h"
#include "math.h"

#include "stm32f4xx_hal.h"
#include "stm32f4xx_it.h"
#include "stm32f4xx_hal_conf.h"

#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "cmsis_os.h"
#include "task.h"
#include "freertos.h"

#include "can.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"
#include "usart.h"
#include "main.h"
#include "rtc.h"

#include "CRC_Check.h"
/* ============ common ============= */
#include "pid.h"
#include "Fun.h"
#include "DeviceCheck.h"

#include "bsp_iic.h"

#include "OLEDkeyboard.h"
/* ============ device ============= */
#include "Motor.h"
// RC
#include "rc_SBUS.h"
#include "monitoring_key.h"
// IMU
#include "icm20602.h"

#include "DM4310.h"

/* ============ task =============== */
// 云台
#include "GimbalTask.h"
#include "Gimbal.h"
#include "Launch.h"
#include "Chassis.h"
// 调试打印
#include "debugTask.h"
// 自瞄反馈
#include "VisionTask.h"

//#include "CRC_Check.h"
//#include "Image_Trans.h"
/* ============ application ======== */
#include "Ctrl.h"

/* ============= vision ============ */
#include "Vision.h"

#endif /* __headfiles_h */

