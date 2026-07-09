//icm20602驱动代码
//使用配置需要：
//			开启一个定时器3，周期为1ms
//			开启spi1，PB3,PB4,PB5,CS:PD7
//使用方法：
//			调用icm20602_init()初始化icm20602，然后自己会进入定时器中断更新陀螺仪数
//			调用ICM_cleardata()可以清除当前陀螺仪数据，从0°开始重新计算角度
#include "icm20602.h"
//#include "User_Task.h"
#include "main.h"
#include "math.h"
#include <stdio.h>
#include "tim.h"
#include "spi.h"
#include "MahonyAHRS.h"

//----------------------设置使用哪个timer做计时器--------------------
#define HTIM_	htim6
//----------------------最终得出的姿态角数据储存在该变量里----------
ICMDataType icmData={0};


//--------------------------------------------------------------------

static 	float _accel_scale;
static	float _gyro_scale;

static uint8_t tx, rx;

uint8_t icm20602_init()
{
	uint8_t i;
	float a,b,c;
	
	if(icm20602_write_reg(ICM20_PWR_MGMT_1,0x80))	//复位，复位后位0x41,睡眠模式，
	{
		//printf("icm_20602 reset fail\r\n");
		return 1;
	}
	
	HAL_Delay(5);
	icm20602_write_reg(ICM20_PWR_MGMT_1,0x01);		//关闭睡眠，自动选择时钟
	HAL_Delay(5);
	
	//printf("icm_20602 id=%x\r\n",icm20602_read_reg(ICM20_WHO_AM_I));//读取ID
	
	icm20602_read_reg(ICM20_WHO_AM_I);
	icm20602_write_reg(ICM20_SMPLRT_DIV,0);			//分频数=为0+1，数据输出速率为内部采样速率
	icm20602_write_reg(ICM20_CONFIG,DLPF_BW_20);	//GYRO低通滤波设置
	icm20602_write_reg(ICM20_ACCEL_CONFIG2,ACCEL_AVER_4|ACCEL_DLPF_BW_21);	//ACCEL低通滤波设置
	
	/*设置加速度计和角速度计的量程*/
	icm20602_set_accel_fullscale(ICM20_ACCEL_FS_8G);
	icm20602_set_gyro_fullscale(ICM20_GYRO_FS_2000);
	
    /*计算零飘*/
	icmData.gxOffset=0;
	icmData.gzOffset=0;
	icmData.gyOffset=0;
	
	for(i = 0;i<100;i++)
	{
		icm20602_get_gyro(&a,&b,&c);
		icmData.gxOffset+=a;
		icmData.gyOffset+=b;
		icmData.gzOffset+=c;
		HAL_Delay(5);
	}

	icmData.gxOffset/=100.0;
	icmData.gyOffset/=100.0;
	icmData.gzOffset/=100.0;
	
	AHRS_init(icmData.q,NULL,NULL);
	
	HAL_Delay(10);
	
	HAL_TIM_Base_Start_IT(&HTIM_);//开启定时器中断,开启陀螺仪数据更新
	
	return 0;
}



void ICM_cleardata(void)
{
//	icmData.q[0]=1;
//	icmData.q[1]=0;
//	icmData.q[2]=0;
//	icmData.q[3]=0;
	icmData.ax=0;
	icmData.ay=0;
	icmData.az=0;
	icmData.gx=0;
	icmData.gy=0;
	icmData.gz=0;
//	mpuData.gxOffset=0;
//	mpuData.gyOffset=0;
//	mpuData.gzOffset=0;
//	icmData.pitch=0;
//	icmData.real_yaw=0;
//	icmData.roll=0;
	icmData.yaw	= 0;
}

float gx_last,gy_last,gz_last,ax_last,ay_last,az_last;

void icm_work(void)						
{
	float yaw_temp, pitch_temp, roll_temp;
	
	{
		icm20602_get_gyro(&icmData.gx,&icmData.gy,&icmData.gz);	
		icm20602_get_accel(&icmData.ax,&icmData.ay,&icmData.az);	
		if(fabs(icmData.gz-icmData.gzOffset) < 0.35f )	    /*排除扰动值*/
		{
			icmData.yaw += 0;
		}else
		{			
			icmData.yaw += (icmData.gz-icmData.gzOffset)*0.001;
			icmData.real_yaw += (icmData.gz-icmData.gzOffset)*0.001;
		}
		
		//-----------------------------------------------------
		
		//icmData.roll -= (icmData.gy*0.001);
//		gx_last = gx_last*0.95+(icmData.gx- icmData.gxOffset)*0.05;
//		gy_last = gy_last*0.95+(icmData.gy- icmData.gyOffset)*0.05;
//		gz_last = gz_last*0.95+(icmData.gz- icmData.gzOffset)*0.05;
		gx_last = icmData.gx- icmData.gxOffset;
		gy_last = icmData.gy- icmData.gyOffset;
		gz_last = icmData.gz- icmData.gzOffset;
//		icmData.g[0] = icmData.gx;
//		icmData.g[1] = icmData.gy;
//		icmData.g[2] = icmData.gz;
		ax_last = ax_last*0.98 + icmData.ax*0.02;
		ay_last = ay_last*0.98 + icmData.ay*0.02;
		az_last = az_last*0.98 + icmData.az*0.02;
        
		icmData.g[0] = gx_last*0.018;
		icmData.g[1] = gy_last*0.018;
		icmData.g[2] = gz_last*0.018;
		icmData.a[0] = ax_last;
		icmData.a[1] = ay_last;
		icmData.a[2] = az_last;
        
		if(fabs(icmData.g[0])<0.05)
			icmData.g[0] = 0;
		if(fabs(icmData.g[1])<0.05)
			icmData.g[1] = 0;
		if(fabs(icmData.g[2])<0.05)
			icmData.g[2] = 0;
		
		AHRS_update(icmData.q,0.001f,icmData.g,icmData.a,icmData.mag);
		get_angle(icmData.q,&yaw_temp,&pitch_temp,&roll_temp);
		icmData.yaw_mahony = yaw_temp * 180.0 / 3.14;
		icmData.pitch_mahony = -pitch_temp * 180.0 / 3.14;
		icmData.roll = roll_temp * 180.0 / 3.14;
        
	}
}


uint8_t icm20602_read_buffer(uint8_t const regAddr, uint8_t *pData, uint8_t len)
{
  uint8_t tx_buff[14];
    
  HAL_GPIO_WritePin(CS_ICM_GPIO_Port, CS_ICM_Pin,0);
    
  tx = regAddr | 0x80;
  tx_buff[0] = tx;
  HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1, 55);
  HAL_SPI_TransmitReceive(&hspi1, tx_buff, pData, len, 55);
    
  HAL_GPIO_WritePin(CS_ICM_GPIO_Port, CS_ICM_Pin,1);
  return 0;
}



uint8_t icm20602_write_reg(uint8_t reg,uint8_t val)
{

	HAL_GPIO_WritePin(CS_ICM_GPIO_Port, CS_ICM_Pin,0);
	tx = reg & 0x7F;
    HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1, 55);
    tx = val;
    HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1, 55);
	HAL_GPIO_WritePin(CS_ICM_GPIO_Port, CS_ICM_Pin,1);

	return 0;
}


uint8_t icm20602_read_reg(uint8_t reg)
{
    HAL_GPIO_WritePin(CS_ICM_GPIO_Port, CS_ICM_Pin,0);
    
    tx = reg | 0x80;
    
    HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1, 55);
    HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1, 55);//这个应该是随便发一个数就行
    
    HAL_GPIO_WritePin(CS_ICM_GPIO_Port, CS_ICM_Pin,1);//源代码发送的是ff
	
	return rx;
}








uint8_t icm20602_set_gyro_fullscale(uint8_t fs)
{
	switch(fs)
	{
		case ICM20_GYRO_FS_250:
			_gyro_scale = 1.0f/131.068f;	//32767/250
		break;
		case ICM20_GYRO_FS_500:
			_gyro_scale = 1.0f/65.534f;
		break;
		case ICM20_GYRO_FS_1000:
			_gyro_scale = 1.0f/32.767f;
		break;
		case ICM20_GYRO_FS_2000:
			_gyro_scale = 1.0f/16.4f;
		break;
		default:
			fs = ICM20_GYRO_FS_2000;
			_gyro_scale = 1.0f/16.3835f;
		break;

	}
	
	return icm20602_write_reg(ICM20_GYRO_CONFIG,fs);
	
}


uint8_t icm20602_set_accel_fullscale(uint8_t fs)
{
	switch(fs)
	{
		case ICM20_ACCEL_FS_2G:
			_accel_scale = 1.0f/16348.0f;
		break;
		case ICM20_ACCEL_FS_4G:
			_accel_scale = 1.0f/8192.0f;
		break;
		case ICM20_ACCEL_FS_8G:
			_accel_scale = 1.0f/4096.0f;
		break;
		case ICM20_ACCEL_FS_16G:
			_accel_scale = 1.0f/2048.0f;
		break;
		default:
			fs = ICM20_ACCEL_FS_8G;
			_accel_scale = 1.0f/4096.0f;
		break;

	}
	return icm20602_write_reg(ICM20_ACCEL_CONFIG,fs);
}




uint8_t icm20602_get_accel_adc(int16_t *accel)
{
	uint8_t buf[6];
	if(icm20602_read_buffer(ICM20_ACCEL_XOUT_H,buf,6))return 1;
	
	accel[0] = ((int16_t)buf[0]<<8) + buf[1];
	accel[1] = ((int16_t)buf[2]<<8) + buf[3];
	accel[2] = ((int16_t)buf[4]<<8) + buf[5];
	return 0;
}



uint8_t icm20602_get_gyro_adc(int16_t *gyro)
{
	uint8_t buf[6];
	if(icm20602_read_buffer(ICM20_GYRO_XOUT_H,buf,6))return 1;
	gyro[0] = (buf[0]<<8) + buf[1];
	gyro[1] = (buf[2]<<8) + buf[3];
	gyro[2] = (buf[4]<<8) + buf[5];
	return 0;
}
uint8_t icm20602_get_gyro( float *gx, float *gy, float *gz)
{
	int16_t gyro_adc[3];
	if(icm20602_get_gyro_adc(gyro_adc))return 1;
	
	gx[0] = _gyro_scale * gyro_adc[0];
	gy[0] = _gyro_scale * gyro_adc[1];
	gz[0] = _gyro_scale * gyro_adc[2];	
	return 0;
}
uint8_t icm20602_get_accel(float *ax, float *ay, float *az)
{
	int16_t accel_adc[3];
	if(icm20602_get_accel_adc(accel_adc))return 1;
	ax[0] = _accel_scale * accel_adc[0];
	ay[0] = _accel_scale * accel_adc[1];
	az[0] = _accel_scale * accel_adc[2];	
	return 0;
}

float icm20602_get_temp(float *temp)
{
	int16_t temp_adc;
	uint8_t buf[2];
	if(icm20602_read_buffer(ICM20_TEMP_OUT_H,buf,2))return 0.0f;

	temp_adc = (buf[0]<<8)+buf[1];
//temp_adc = buf[0]+(buf[1]<<8);
	temp[0] = 25.0f + (float)temp_adc/326.8f;
	return 0;
}


