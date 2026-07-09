/**
  ****************************TRoMaC 2021 Victory!****************************
  * @file       user_task.c/h
  * @brief      获取姿态角
  * @note       
  * @history
  *
  *业精于勤荒于嬉, 行成于思毁于随
  ==============================================================================
  ****************************TRoMaC 2021 Victory!****************************
  */




#ifndef USER_TASK_H
#define USER_TASK_H

#define AngleFusionGyro  0.004
#define AngleFusionAcc	 8.1




extern void UserTask(void *pvParameters);
extern void MPU_Filter_Update(float gx,float gy,float gz,float ax,float ay,float az);
#endif
