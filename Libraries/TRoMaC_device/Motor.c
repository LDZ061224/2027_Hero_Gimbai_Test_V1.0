#include "Motor.h"

/*电机结构体*/
MotorPID_struct     motor_pid;
MotorData_struct    motor_data;

void Motor_HandleInit(void)
{
    motor_data.Launch_Pick.position     = -1;
    motor_data.Launch_Push.position     = -1;
    motor_data.Gimbal_Pitch.position    = -1;
    motor_data.Gimbal_Yaw.position      = -1;
}