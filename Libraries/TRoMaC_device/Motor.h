#ifndef __Motor_h
#define __Motor_h

#include "headfiles.h"
#include "pid.h"


typedef struct
{
    int16_t             lastPosition;    /*上次电机转子编码器值*/
    
    long double 	    sumPosition;     /*电机转子编码器值累计和*/

    long double         sumPositionLast; /*上一个时刻电机转子编码器值累计和*/

    int16_t 		    position;        /*电机实时转子编码器值*/
    
    long double		    positionTarget;  /*位置环的期望*/

    int16_t		        speed;           /*电机实时速度*/

    int16_t             speed_Filt;      /*电机滤波后的速度*/
	
	float				f_speed;		

    float               speedTarget;     /*速度环的期望*/

    uint8_t             temperature;     /*电机温度*/

    int32_t 		    turns;           /*电机从上电开始转过的圈数*/

    int16_t             current;         /*电机电流*/

    uint16_t            id;              /*电机id*/

	uint8_t				err;			 	/*电机故障类型*/
	
	uint16_t			torque;			 	/*电机扭矩信息*/
	
	float				temperature_MOS; 	/*驱动上 MOS 的平均温度*/
		
}Motor_HandleTypeDef;

typedef struct
{
    /* ====发射部分==== */
	PID_HandleTypeDef Launch_Fric_Left_speed;       // 左摩擦轮速度环
	PID_HandleTypeDef Launch_Fric_Right_speed;      // 右摩擦轮速度环
    PID_HandleTypeDef Launch_Fric_Up_speed;         // 上摩擦轮速度环
    PID_HandleTypeDef Launch_Fric_Down_speed;       // 下摩擦轮速度环
	PID_HandleTypeDef Launch_Push_speed;            // 推杆速度环
	PID_HandleTypeDef Launch_Push_position;         // 推杆位置环
	PID_HandleTypeDef Launch_Pick_speed;            // 拨盘速度环
	PID_HandleTypeDef Launch_Pick_position;         // 拨盘位置环
	
//	PID_HandleTypeDef Launch_Fric_LF_speed;      // 左前摩擦轮速度环
//	PID_HandleTypeDef Launch_Fric_RF_speed;      // 右前摩擦轮速度环
//	PID_HandleTypeDef Launch_Fric_LB_speed;      // 左后摩擦轮速度环
//	PID_HandleTypeDef Launch_Fric_RB_speed;      // 右后摩擦轮速度环
    
	
	/* ====云台部分==== */
    // 编码器闭环
	PID_HandleTypeDef Yaw_position;                 //yaw轴电机位置环
	PID_HandleTypeDef Yaw_speed;                    //yaw轴电机速度环
	PID_HandleTypeDef Pitch_position;               //pitch轴电机位置环
	PID_HandleTypeDef Pitch_speed;                  //pitch轴电机速度环
    
    // 陀螺仪闭环
	PID_HandleTypeDef Yaw_Angle;                    //yaw轴电机位置环（陀螺仪控制）
	PID_HandleTypeDef Yaw_Omega;                    //yaw轴电机速度环（陀螺仪控制）
	PID_HandleTypeDef Pitch_Angle;                  //pitch轴电机位置环（陀螺仪控制）
	PID_HandleTypeDef Pitch_Omega;                  //pitch轴电机速度环（陀螺仪控制）
    
    //陀螺仪闭环
    PID_HandleTypeDef Yaw_Angle_spin;                    //yaw轴电机位置环（陀螺仪控制）
	PID_HandleTypeDef Yaw_Omega_spin;                    //yaw轴电机速度环（陀螺仪控制）
    //
        
    //陀螺仪闭环
    PID_HandleTypeDef Yaw_Angle_launch;                    //yaw轴电机位置环（陀螺仪控制）
	PID_HandleTypeDef Yaw_Omega_launch;                    //yaw轴电机速度环（陀螺仪控制）
    
	PID_HandleTypeDef Yaw_Buff_position;            //yaw轴电机位置环（自瞄）
	PID_HandleTypeDef Yaw_Buff_speed;               //yaw轴电机速度环（自瞄）
	PID_HandleTypeDef Pitch_Buff_position;          //pitch轴电机位置环（自瞄）
	PID_HandleTypeDef Pitch_Buff_speed;             //pitch轴电机速度环（自瞄）
    
	PID_HandleTypeDef chassis_follow_gimbal;        // 底盘跟随
    
	PID_HandleTypeDef Sight_position;               // 瞄准镜位置环
	PID_HandleTypeDef Sight_speed;                  // 瞄准镜速度环
			
	PID_HandleTypeDef ImageTrans_position;          // 图传Pitch位置环
	PID_HandleTypeDef ImageTrans_speed;             // 图传Pitch速度环
}MotorPID_struct;

typedef struct
{	
	Motor_HandleTypeDef Launch_Fric_Left;           // 左摩擦轮
	Motor_HandleTypeDef Launch_Fric_Right;          // 右摩擦轮
	Motor_HandleTypeDef Launch_Fric_Up;             // 上摩擦轮
	Motor_HandleTypeDef Launch_Fric_Down;           // 下摩擦轮
	
	Motor_HandleTypeDef Launch_Push;                // 推杆
	Motor_HandleTypeDef Launch_Pick;                // 拨盘
	Motor_HandleTypeDef Launch_Sight;               // 瞄准镜
	
	Motor_HandleTypeDef Gimbal_ImageTrans;          // 图传Pitch
	Motor_HandleTypeDef Gimbal_Yaw;                 // Yaw轴电机
	Motor_HandleTypeDef Gimbal_Pitch;               // Pitch轴电机
}MotorData_struct;

/*电机结构体*/
extern MotorPID_struct     motor_pid;
extern MotorData_struct    motor_data;


void Motor_HandleInit(void);

#endif /* __Motor_h */

