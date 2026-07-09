#include "Launch.h"

/* ============ ȫ�ֱ������� ============= */
LaunchCtrlHandle_TypeDef LaunchCtrlHandle = {0};
int plus[3] = {0};
uint8_t flag = 0;

//float Launch_Fric_Speed_16_Left  = -3710;//-3100;//-3000;//-4100;//-4100;//3950 3700 335
//float Launch_Fric_Speed_16_Right = 3710;//3000;//3000;//4200;//4200;//3950 3700 3350
//float Launch_Fric_Speed_16_Up    = -2400;//-2500;//-2500;//-3600;
//float Launch_Fric_Speed_16_Down  = 2700;//3300;//3300;//3200;//3700;

float Launch_Fric_Speed_16_Left2  = -3830;//-3100;//-3000;//-4100;//-4100;//3950 3700 335
float Launch_Fric_Speed_16_Right2 = 3830;//3000;//3000;//4200;//4200;//3950 3700 3350
float Launch_Fric_Speed_16_Up2    = -2580;//-2500;//-2500;//-3600;
float Launch_Fric_Speed_16_Down2  = 2830;//3300;//3300;//3200;//3700;

float Launch_Fric_Speed_16_Left  =  -2770;//3950 3700 3350
float Launch_Fric_Speed_16_Right = 2770;//3950 3700 3350
float Launch_Fric_Speed_16_Up    = -4720;
float Launch_Fric_Speed_16_Down  = 4770;
	
/* ============ �ֲ��������� ============= */


/*=======Ħ����=======*/
static PID_InitTypeDef   PID_Launch_Fric_Left_16_init=
{
    .mode       = PID_MODE_POSITION,
    .kp         = 23.0,    // 60   30
    .ki         = 1,     
    .kd         = 0,      // 0
    .iOutMax    = 3000,
    .outMax     = 16384,
};


static PID_InitTypeDef   PID_Launch_Fric_Right_16_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 23.0,    // 60   30
    .ki         = 1,     
    .kd         = 0,      // 0
    .iOutMax    = 3000,
    .outMax     = 16384,
};

static PID_InitTypeDef   PID_Launch_Fric_Up_16_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 23.0,    // 60   30
    .ki         = 1.0,     
    .kd         = 0,      // 0
    .iOutMax    = 3000,
    .outMax     = 16384,
};

static PID_InitTypeDef   PID_Launch_Fric_Down_16_init=
{
    .mode       = PID_MODE_POSITION,
    .kp         = 23.0,    // 60   30
    .ki         = 1.0,     
    .kd         = 0,      // 0
    .iOutMax    = 3000,
    .outMax     = 16384,
};

//static PID_InitTypeDef   PID_Launch_Fric_Right_Low_init=
//{
//    .mode       = PID_MODE_POSITION,     
//    .kp         = 17.0,    // 60   30
//    .ki         = 1.4,     
//    .kd         = 14,      // 0
//    .iOutMax    = 3000,
//    .outMax     = 15000,
//};

static PID_InitTypeDef   PID_Launch_Fric_left_Mid_init=
{
    .mode       = PID_MODE_POSITION,
    .kp         = 23.0,    // 60   30
    .ki         = 1.0,     
    .kd         = 0,      // 0
    .iOutMax    = 3000,
    .outMax     = 15000,
};

static PID_InitTypeDef   PID_Launch_Fric_Right_Mid_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 22.0,    // 60   30
    .ki         = 0.8,     
    .kd         = 0,      // 0
    .iOutMax    = 3000,
    .outMax     = 15000,
};
static PID_InitTypeDef   PID_Launch_Fric_left_Mid_init_F=
{
    .mode       = PID_MODE_POSITION,
    .kp         = 23.0,    // 60   30
    .ki         = 1.0,     
    .kd         = 26,      // 0
    .iOutMax    = 3000,
    .outMax     = 15000,
};

static PID_InitTypeDef   PID_Launch_Fric_Right_Mid_init_F=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 22.0,    // 60   30
    .ki         = 0.8,     
    .kd         = 24,      // 0
    .iOutMax    = 3000,
    .outMax     = 15000,
};



/*========�Ƹ�========*/
// �Ƹ��ٶȻ�����
static PID_InitTypeDef   PID_Launch_Push_speed_init=
{
    .mode       = PID_MODE_POSITION,            // �ٶȸ�������ڹ�Ԥ��ʱ���ܻ���ǿ�Ҳ�����Ԥ��ͨ���������ʵ��ǰ�����ƣ���������Ť�ػ�
    .kp         = 120,	//7//18.0,     // 23   22      17.0
    .ki         = 0.1,	//0.22,     // 0.01 0.01    0.25
    .kd         = 80,	//40,       // 5    10       8
    .iOutMax    = 12000,
    .outMax     = 15000,            // 8000
};

// �Ƹ�λ�û�����
static PID_InitTypeDef   PID_Launch_Push_position_init=
{
    .mode       = PID_MODE_POSITION,     
    .kp         = 0.74,//0.74,//0.74,          // �����˶��ٶ�       1.0  0.74
    .ki         = 0.0,                                  // 0
    .kd         = 0.4,//0.1 ,          // ���ּ���             0.5
    .iOutMax    = 50,
    .outMax     = 1500,	//1000,         // ͨ������޷������ƶ������е��ٶ�  // 1000
};

//�����ٶȻ�����
PID_InitTypeDef  PID_Launch_Pick_speed_init=
{
    .mode       = PID_MODE_POSITION,          
    .kp         = 15.5,//20.0,
    .ki         = 0.1,
    .kd         = 0,
    .iOutMax    = 7000,
    .outMax     = 15000
};

//�����ٶȻ�����
static PID_InitTypeDef  PID_Launch_Pick_position_init=
{
    .mode       = PID_MODE_POSITION,          
    .kp         = 0.1,
    .ki         = 0.0,
    .kd         = 0,
    .iOutMax    = 300,
    .outMax     = 1000
};

/*========����========*/
//����λ�û�����
PID_InitTypeDef   PID_Launch_Sight_position_init=
{
    .mode       = PID_MODE_POSITION,          
    .kp         = 0.3,//0.8,
    .ki         = 0.0,
    .kd         = 0.2,//0.8,
    .iOutMax    = 3,
    .outMax     = 7000
};

//�����ٶȻ�����
PID_InitTypeDef   PID_Launch_Sight_speed_init=
{
    .mode       = PID_MODE_POSITION,          
    .kp         = 5,//6,
    .ki         = 0.0,
    .kd         = 4,//5,
    .iOutMax    = 2000,
    .outMax     = 14000
};

/* ============ �ڲ��������� ============= */
static void LaunchGetTriggerstatus(void);
static int32_t Launch_Push_GetEnc(void);

float PushCtrl_PositionCtrl(void);
float PushCtrl_SpeedCtrl(void);
float PickCtrl_PositionCtrl(void);
float PickCtrl_SpeedCtrl(void);

static void FricSpeedCtrl(void);
static void FricCtrl(void);

/* ============ �������� ================= */
/**
  * @name   LaunchCtrlHandleInit
  * @brief  ��������ʼ��
  * @call   External
  * @param  hLC Ҫ���г�ʼ���ķ�����
  * @RetVal NULL
  */
void LaunchCtrlHandleInit(LaunchCtrlHandle_TypeDef *hLC)
{
    hLC->AutoHome_Pick = AutoHomeStatus_Default;
    hLC->AutoHome_Push = AutoHomeStatus_Default;
    hLC->AutoHome_Sight = AutoHomeStatus_Default;
    
    hLC->Push_CtrlMode[0] = CtrlMode_safe;
    hLC->Pick_CtrlMode[0] = CtrlMode_safe;
    hLC->Sight_CtrlMode[0] = CtrlMode_safe;
    
    hLC->ShootStatus = 0;
    hLC->Sight_State = 0;
    
    hLC->PickStatus = PickStatus_Standby;
    hLC->PickLoadTimeout[1] = 1000;             // 1000�������� Ҫ��B�ֶ�ȡ��
    hLC->PickStuckTimeout[1] = 1000;            // 2s��ʱʱ��
    hLC->PickLockTimeout[1] = 20;               // 0.1s�ĵ�λ���ʱ��
    
    LaunchCtrlHandle.FricSpeedChoose = cannot_choose;
    LaunchCtrlHandle.FricSpeedLevel = Mid_Speed;
    
//    LaunchCtrlHandle.ReAuto_Sight = 0;// ��׼����У׼
    
    hLC->Push_OnlineCheck = DeviceState_Online;
    
    // С��16m/s
    LaunchCtrlHandle.FricSpeed_Left  = Launch_Fric_Speed_16_Left;   
    LaunchCtrlHandle.FricSpeed_Right = Launch_Fric_Speed_16_Right; 
    LaunchCtrlHandle.FricSpeed_Up    = Launch_Fric_Speed_16_Up;   
    LaunchCtrlHandle.FricSpeed_Down  = Launch_Fric_Speed_16_Down; 
    
    hLC->PushSpeed          = 400;      
    hLC->PushStopPosition   = 0;       // 475�ǵ�����Ħ��������λ��
}/* LaunchCtrlHandleInit */

/**
  * @name   Launch_ctrl
  * @brief  ������ƣ�����Ӣ����˵��Ҫ�ǶԲ��̺��Ƹ˽��п���
  * @call   External
  * @param  NULL
  * @RetVal NULL
  */
void Launch_ctrl(void)
{
    static uint16_t Count = 0;
    uint8_t tmp;
	static uint16_t Load_Num = 0;
    
    /* =========== �жϲ��� =========== */
    // ��ȡ��ǰ���״̬
    LaunchGetTriggerstatus();
	
    // ���¹�դֵ
    Launch_Push_GetEnc();
    
    // ��ȡ�Ƹ˵�����״̬
    tmp = Device_GetState(DeviceID_Motor_Launch_Push);
    
    
    PID_init(&motor_pid.Launch_Pick_speed, &PID_Launch_Pick_speed_init);
    
	// �Ƹ˵������״̬
//    if(LaunchCtrlHandle.Push_OnlineCheck == DeviceState_Online && tmp == DeviceState_Offline)
//    {
//        // ��⵽�����߱�Ϊ����             
//        LaunchCtrlHandle.Push_Position_before = motor_data.Launch_Push.position;
//        LaunchCtrlHandle.Push_EncoderSum = 0;
//    }
//    else if(LaunchCtrlHandle.Push_OnlineCheck == DeviceState_Offline && tmp == DeviceState_Online)
//    {
//        // ��⵽�����߱�Ϊ����
//        LaunchCtrlHandle.Push_ResetEncChange = LaunchCtrlHandle.Push_EncoderSum;
//        LaunchCtrlHandle.Push_ResetOffset = motor_data.Launch_Push.position - LaunchCtrlHandle.Push_Position_before; // �� - ��
//        LaunchCtrlHandle.Push_ResetOffset = LaunchCtrlHandle.Push_ResetOffset + LaunchCtrlHandle.Push_ResetEncChange * (996.0 / 175.0);    // ������ǵ���������͹�դ�������ı�ֵ
//        
//        LaunchCtrlHandle.Push_PositionZero += LaunchCtrlHandle.Push_ResetOffset;
//        LaunchCtrlHandle.Push_PositionEnd  += LaunchCtrlHandle.Push_ResetOffset;
//        
//        ShootLock = 500;
//    }
    
    LaunchCtrlHandle.Push_OnlineCheck = tmp;
    
	
    // Ħ����ʹ���ж�
    LaunchCtrlHandle.FricEnable = hCtrl.Launch.Fric_Enable;
    // Ħ���ֿ����ж�
    LaunchCtrlHandle.FricSwitch = hCtrl.Launch.Fric_Switch;
    
	// ���»�ȫģʽ
	if(rc_ctrl.rc.SW_L == RC_SW_DOWN || hCtrl.CtrlWay == CtrlWay_Safe)   //����ģʽ
	{   
        Push_SetCtrlMode(CtrlMode_safe);
        Pick_SetCtrlMode(CtrlMode_safe);
        Sight_SetCtrlMode(CtrlMode_safe);
        
        PID_cleardata(&motor_pid.Launch_Push_position);
        PID_cleardata(&motor_pid.Launch_Push_speed);
        PID_cleardata(&motor_pid.Launch_Pick_position);
        PID_cleardata(&motor_pid.Launch_Pick_speed);
        PID_cleardata(&motor_pid.Sight_position);
        PID_cleardata(&motor_pid.Sight_speed);
        
        
        LaunchCtrlHandle.PickPidOut = 0;
        LaunchCtrlHandle.PushPidOut = 0;
        LaunchCtrlHandle.Sight_PidOut = 0;
        
        LaunchCtrlHandle.ShootStatus = ShootStatus_Standby;
        
        LaunchCtrlHandle.Sight_State = SightState_OFF;
        
         // Ħ����ʹ���ж�
        LaunchCtrlHandle.FricEnable = 0;
        // Ħ���ֿ����ж�
        LaunchCtrlHandle.FricSwitch = 0;
	}
    else if((LaunchCtrlHandle.AutoHome_Push & 0xF0) == 0x20)  // ��У׼ģʽ
    {
        LaunchCtrlHandle.ShootStatus = ShootStatus_Standby;
        
        Pick_SetCtrlMode(CtrlMode_safe);
        PID_cleardata(&motor_pid.Launch_Pick_speed);
        motor_data.Launch_Pick.speedTarget = 0;
        
        LaunchCtrlHandle.PickStatus = PickStatus_Standby;
        LaunchCtrlHandle.PickLoadTimeout[0] = LaunchCtrlHandle.PickLoadTimeout[1];
        LaunchCtrlHandle.PickStuckTimeout[0] = LaunchCtrlHandle.PickStuckTimeout[1];
			
        LaunchCtrlHandle.FricSpeed_Left  = motor_data.Launch_Fric_Left.speed * 0.5;
        LaunchCtrlHandle.FricSpeed_Right = motor_data.Launch_Fric_Right.speed * 0.5;
        LaunchCtrlHandle.FricSpeed_Up    = motor_data.Launch_Fric_Up.speed * 0.5;
        LaunchCtrlHandle.FricSpeed_Down  = motor_data.Launch_Fric_Down.speed * 0.5;
        
        // ��У׼��ʼ
        if(LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_WaitForReDone)
        {
            PID_cleardata(&motor_pid.Launch_Push_speed);
            
            LaunchCtrlHandle.ShootStatus = ShootStatus_Standby;
            // ����У׼������Ҫʹ�õ�PID����
            motor_pid.Launch_Push_speed.mode     = PID_MODE_POSITION;
            motor_pid.Launch_Push_speed.kp       = 10.0;
            motor_pid.Launch_Push_speed.ki       = 0.1;
            motor_pid.Launch_Push_speed.kd       = 5;
            motor_pid.Launch_Push_speed.iOutMax  = 8000;
            motor_pid.Launch_Push_speed.outMax   = 13000;
             
			
			
			
            // ������������е��н��ٶ�
            motor_data.Launch_Push.speedTarget =  150;// 
            
            // ��ת��������
            LaunchCtrlHandle.LockCount = 0;
            LaunchCtrlHandle.PositionTimeout = 25;
            
            // ����ģʽ��Ϊ�ٶȿ���
            Push_SetCtrlMode(CtrlMode_speed);
            
            LaunchCtrlHandle.ReAutoPush = 0;
            LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_Re_Phase_1;
        }/* LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_WaitForReDone */
        else if(LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_Re_Phase_1)
        {
            FricSpeedCtrl();
            
            LaunchCtrlHandle.FricSwitch = 1;
            //�ж��Ƿ��ת����ת���ת����������
            if(ABS(motor_pid.Launch_Push_speed.iOut) == motor_pid.Launch_Push_speed.iOutMax)
            {
                LaunchCtrlHandle.LockCount++;
            }
//            //���ݶ�ת�����ж��Ƿ�������ת
//            if(LaunchCtrlHandle.LockCount > 20)
//            {
//                // ����ת������Ϊ0
//                LaunchCtrlHandle.LockCount = 0;
//                
//                // ����ǰλ����Ϊ�Ƹ���㲢������Ƹ��յ�
//                motor_data.Launch_Push.turns = 0;
//                motor_data.Launch_Push.sumPosition = motor_data.Launch_Push.position;
//                LaunchCtrlHandle.Push_PositionZero = motor_data.Launch_Push.position;               //��ǰ
//                LaunchCtrlHandle.Push_PositionEnd = LaunchCtrlHandle.Push_PositionZero - 13000;     //��� + 18000

//                // �л���λ�ÿ���ģʽ��ʹ�Ƹ��˻ص��յ�(�뵯λ��)Ϊ����У׼��׼��
//                motor_data.Launch_Push.speedTarget = 0;
//                PID_cleardata(&motor_pid.Launch_Push_speed);
////                Push_SetCtrlMode(CtrlMode_position);
//                
//                
//                // ���Ƹ˵�����PID��������ʹ��ʱ�Ĳ���
//                PID_init(&motor_pid.Launch_Push_speed, &PID_Launch_Push_speed_init);
//                PID_init(&motor_pid.Launch_Push_position, &PID_Launch_Push_position_init);
//                
//                motor_data.Launch_Push.positionTarget = LaunchCtrlHandle.Push_PositionEnd + 9000;
//                
//                LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_Re_Phase_2;
//            }
        }
        else if(LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_Re_Phase_2)   // ʹ�Ƹ��˳�����
        {
            LaunchCtrlHandle.LockCount++;
            
            if(ABS(motor_data.Launch_Push.positionTarget - motor_data.Launch_Push.sumPosition) <= 130)    // �Ƹ˵����뵯λ��
            {
                LaunchCtrlHandle.PositionTimeout--;
                if(LaunchCtrlHandle.PositionTimeout == 0)
                {
                    PID_cleardata(&motor_pid.Launch_Push_position);
                    PID_cleardata(&motor_pid.Launch_Push_speed);
//                    Push_SetCtrlMode(CtrlMode_safe);
                    
                    // ����Ƹ�У�����
                    LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_Ready;
                    
                    FricSpeedCtrl();
                }
            }
            
            // ��ֹ����ԭ�㶨λʱ���������Ƹ�һֱ��󶥣��˴��ٴμ����ת�ж�
            if(LaunchCtrlHandle.LockCount > 800)
            {
                PID_cleardata(&motor_pid.Launch_Push_position);
                PID_cleardata(&motor_pid.Launch_Push_speed);
                Push_SetCtrlMode(CtrlMode_safe);
				
                // ����Ƹ�У�㳬ʱ
                // ���ݻ��˹����е��г��ж϶�תԭ��
                if(motor_data.Launch_Push.sumPosition - LaunchCtrlHandle.Push_PositionZero < 8000)
                {
                    LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_Err0;   // �����ŵ���
                    LaunchCtrlHandle.Push_PositionEnd = motor_data.Launch_Push.sumPosition - 300;
//                    LaunchCtrlHandle.Push_PositionZero = LaunchCtrlHandle.Push_PositionEnd + 15834;//-17000
                }
                else
                {
                    LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_TimeOut;    // ��ʱ
                }
                
                FricSpeedCtrl();
            }
        }/* LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_Re_Phase_2 */
    }/* ��У׼ģʽ */
    else if((LaunchCtrlHandle.AutoHome_Push & 0xF0) == 0xE0)   // ����״̬�Ĵ���
    {
        if(LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_Err0)   // �°��
        {
            // �°�ŵ��������һ������ֱ�ӷ��䣬�����ڷ�������Ҫִ��һ����������
            
            // �ı��Ƹ˲ο���׼
            
            LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_ReAfterLaunch;  // ������ⷢ�����
        }
        else if(LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_Err1)  // ��һ��
        { 
            // ���Ƹ��˻ص���� ��󷽵ı���ֵ��У׼ʱȷ��
            Push_SetCtrlMode(CtrlMode_position);
            
            if(ABS(motor_pid.Launch_Push_position.err3[0]) < 300)
            {
                LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_Err1_Phase_1;
            }
        }
        else if(LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_Err1_Phase_1)
        {
            LaunchCtrlHandle.ShootStatus = ShootStatus_Launch;
            
            PID_init(&motor_pid.Launch_Push_speed, &PID_Launch_Push_speed_init);
            PID_init(&motor_pid.Launch_Push_position, &PID_Launch_Push_position_init);
        }
    }
    else    // ��������
    {
		
        /* ----����ģʽ��ң��ģʽͨ�ò���---- */
        if (rc_ctrl.rc.SW_R == RC_SW_DOWN)
        {
            LaunchCtrlHandle.ShootStatus = ShootStatus_Standby;
        }
		
		// ����
        if (LaunchCtrlHandle.ShootStatus == ShootStatus_Standby)
        {  
            Push_SetCtrlMode(CtrlMode_speed);
            motor_data.Launch_Push.speedTarget = 0;
            PID_cleardata(&motor_pid.Launch_Push_speed);
            Pick_SetCtrlMode(CtrlMode_safe);
            PID_cleardata(&motor_pid.Launch_Pick_speed);
            motor_data.Launch_Pick.speedTarget = 0;
                
            LaunchCtrlHandle.PickStatus = PickStatus_Standby;
            LaunchCtrlHandle.PickLoadTimeout[0] = LaunchCtrlHandle.PickLoadTimeout[1];
            LaunchCtrlHandle.PickStuckTimeout[0] = LaunchCtrlHandle.PickStuckTimeout[1];


			// ��������£�û�����װ��
			if (LaunchCtrlHandle.Load_on == 0 && rc_ctrl.rc.SW_R != RC_SW_DOWN)
			{ 
				LaunchCtrlHandle.ShootStatus = ShootStatus_Load;
			}
        }
		// װ��ģʽ
        if (LaunchCtrlHandle.ShootStatus == ShootStatus_Load)
        {            
            motor_data.Launch_Push.positionTarget = LaunchCtrlHandle.Push_PositionEnd - 4000;
			
            Push_SetCtrlMode(CtrlMode_position);
            
            if (ABS((LaunchCtrlHandle.Push_PositionEnd - 4000) - motor_data.Launch_Push.sumPosition) < 320)
            {
				motor_data.Launch_Pick.speedTarget = 684;//1800
                Pick_SetCtrlMode(CtrlMode_speed);
                if (LaunchCtrlHandle.PickStatus == PickStatus_Standby)
                {
                    LaunchCtrlHandle.PickStatus = PickStatus_Loading;
                }
				       //�Ѿ�װ�ϵ��ı�־
				if (LaunchCtrlHandle.TriggerState[0] == TriggerState_KeepDown )
				{               
					LaunchCtrlHandle.ShootStatus = ShootStatus_Standby;
					LaunchCtrlHandle.Load_on = 1;
					motor_data.Launch_Push.speedTarget = 0;
//					Push_SetCtrlMode(CtrlMode_safe);  
					// �Ƹ�λ�ÿ��Ʊ�Ϊ�ٶȿ��������仯
					
					if (hCtrl.VisionMode == VisionMode_Tower && hCtrl.VisionSwitch == Vision_ON)
					{
						LaunchCtrlHandle.PickStatus  = PickStatus_Standby;
						motor_data.Launch_Pick.speedTarget = 0;
						Pick_SetCtrlMode(CtrlMode_position); 
					}
					else
					{
						LaunchCtrlHandle.PickStatus  = PickStatus_Standby;
						motor_data.Launch_Pick.speedTarget = 0;
						Pick_SetCtrlMode(CtrlMode_safe);   
					}					
				}
            }
			
//			motor_data.Launch_Push.speedTarget = -350;//LaunchCtrlHandle.Push_PositionEnd;
//			Push_SetCtrlMode(CtrlMode_speed);
//            
//            if (ABS(motor_pid.Launch_Push_speed.iOut) >= motor_pid.Launch_Push_speed.iOutMax)
//            {
//				Load_Num++;
//            }
			
			
//			if (Load_Num > 10)
//			{
//				Load_Num = 0;
//				Push_SetCtrlMode(CtrlMode_position);
//				motor_data.Launch_Push.positionTarget = motor_data.Launch_Push.sumPosition;
//				LaunchCtrlHandle.Push_PositionEnd = motor_data.Launch_Push.sumPosition;
//				LaunchCtrlHandle.Push_PositionZero = motor_data.Launch_Push.sumPosition + 15834;
//				
//			}
     
            
            // ������ʱ��������
            if (LaunchCtrlHandle.PickStuckTimeout[0] == 0)   // ���￨����ʱʱ�䣬�Զ�ֹͣ��������
            {
                LaunchCtrlHandle.ShootStatus = ShootStatus_Stuck;
                LaunchCtrlHandle.PickStatus  = PickStatus_Stuck;
                
                // ���ö�ת��ʱ�����������ظ�����ĳ�ʱʱ��ʹ��
                LaunchCtrlHandle.PickStuckTimeout[0] = 500; // 1s
            }
            else
            {
                if (ABS(motor_pid.Launch_Pick_speed.iOut) > 3500)
                {
                    LaunchCtrlHandle.PickStuckTimeout[0]--;
                }
            }
        }
        // ����׶�
		else if (LaunchCtrlHandle.ShootStatus == ShootStatus_Launch
//				&& (ABS(motor_data.Launch_Fric_Left.speed - motor_data.Launch_Fric_Left.speedTarget) < 150) && (ABS(motor_data.Launch_Fric_Right.speed - motor_data.Launch_Fric_Right.speedTarget) < 150)
//				&& (ABS(motor_data.Launch_Fric_Up.speed - motor_data.Launch_Fric_Up.speedTarget) < 150) && (ABS(motor_data.Launch_Fric_Down.speed - motor_data.Launch_Fric_Down.speedTarget) < 150)
				)     
        {
			Push_SetCtrlMode(CtrlMode_position);
			
			if (hCtrl.VisionMode == VisionMode_Base_Armor && hCtrl.VisionSwitch == Vision_ON)
			{
				if (LaunchCtrlHandle.Load_on == 1)
				{
					LaunchCtrlHandle.Load_on = 2;
				}
			}
			else
			{	
				if (LaunchCtrlHandle.Load_on == 1)
				{
					static uint8_t count2 = 0;//推杆超时检测
					static uint8_t count3 = 0;//拨盘超时检测
					if (ABS(LaunchCtrlHandle.Push_PositionEnd - motor_data.Launch_Push.sumPosition) < 320 || ABS(LaunchCtrlHandle.Push_PositionEnd - motor_data.Launch_Push.sumPosition) < 1000 && count2 >= 1000)
					{
						motor_data.Launch_Pick.speedTarget = 680;//1800
						Pick_SetCtrlMode(CtrlMode_speed);
						if (LaunchCtrlHandle.PickStatus == PickStatus_Standby)
						{
							LaunchCtrlHandle.PickStatus = PickStatus_Loading;
						}
						count2 = 0;
						count3 ++;
					}
					if (ABS(motor_pid.Launch_Push_speed.iOut) == motor_pid.Launch_Push_speed.iOutMax)
					{
						count2++;
					}
					if (LaunchCtrlHandle.TriggerState[0] == TriggerState_KeepDown || count3 >= 30)
					{
						LaunchCtrlHandle.Load_on = 2;
						count3 = 0;
					}
				}
			}
			
			if (LaunchCtrlHandle.Load_on == 2)
			{
				static uint16_t count4 = 0;//推杆超时检测
				//��ʼ��¼������ǰ
				LaunchCtrlHandle.shooter_heat_delay_or_not = 1;
				
				motor_data.Launch_Pick.speedTarget = 0;
				Pick_SetCtrlMode(CtrlMode_safe);
				LaunchCtrlHandle.PickStatus = PickStatus_Standby;
				
				// ���չ̶��ٶ�����д
				motor_data.Launch_Push.positionTarget = LaunchCtrlHandle.Push_PositionZero;
				motor_data.Launch_Push.speedTarget = LaunchCtrlHandle.PushSpeed;
				Push_SetCtrlMode(CtrlMode_speed);
				count4 ++;
				
				if (motor_data.Launch_Push.sumPosition > motor_data.Launch_Push.positionTarget - 50 || count4 >= 1000)
				{
					LaunchCtrlHandle.Load_on = 0;
					count4 = 0;
					motor_data.Launch_Push.positionTarget = LaunchCtrlHandle.Push_PositionEnd;
					Push_SetCtrlMode(CtrlMode_position);
					
					LaunchCtrlHandle.ShootStatus = ShootStatus_Homeing;
					
					plus[1] = plus[0];
					plus[2] = motor_data.Launch_Pick.sumPosition - plus[2];
					  
					Count = 0;

					if(LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_Err1_Phase_1)
					{
						LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_ReAfterLaunch;
						Count = 0;
						
					}             
				}
			}   

			if (ABS(motor_data.Launch_Push.sumPosition - motor_data.Launch_Push.positionTarget) < 50 
				&& (motor_data.Launch_Push.positionTarget == LaunchCtrlHandle.Push_PositionZero))
			{
				LaunchCtrlHandle.ShootStatus = ShootStatus_Standby;
							
			}
        }
		// ��λ�׶�
        else if (LaunchCtrlHandle.ShootStatus == ShootStatus_Homeing)
        {
            motor_data.Launch_Push.positionTarget = LaunchCtrlHandle.Push_PositionEnd;//  + 14902  15102
            Push_SetCtrlMode(CtrlMode_position);  

			LaunchCtrlHandle.ShootStatus = ShootStatus_Standby;
			
			if (LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_ReAfterLaunch)
			{
				LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_WaitForReDone;
			}
        }
		else if(LaunchCtrlHandle.Load_on == 2 && LaunchCtrlHandle.ShootStatus != ShootStatus_Launch)
		{
			LaunchCtrlHandle.Load_on = 0;
		}
        
        // ��ת��������
        if (LaunchCtrlHandle.ShootStatus == ShootStatus_Stuck)
        {
            // ά���Ƹ�λ����׼��̬
            motor_data.Launch_Push.positionTarget = LaunchCtrlHandle.Push_PositionEnd;
            Push_SetCtrlMode(CtrlMode_position);
            
            Pick_SetCtrlMode(CtrlMode_safe);
            
            // ж����ʱ
            LaunchCtrlHandle.PickStuckTimeout[0]--;
            
            // ж����ʱ���������·���
            if(LaunchCtrlHandle.PickStuckTimeout[0] <= 1)
            {
                LaunchCtrlHandle.ShootStatus = ShootStatus_Standby;
                LaunchCtrlHandle.PickStatus = PickStatus_Standby;
                
                LaunchCtrlHandle.PickLoadTimeout[0] = LaunchCtrlHandle.PickLoadTimeout[1];
                LaunchCtrlHandle.PickStuckTimeout[0] = LaunchCtrlHandle.PickStuckTimeout[1];
            }
        }
    }
    
    
    /* =========== ���Ʋ��� =========== */
    // Ħ����
    FricCtrl();
    
    // �ƽϵ�ǰ����ʷ����ģʽ���ж��Ƿ���ģʽ�л����ٽ�̬
    // ��Ϊ�ٽ�̬������    �ǵĵ�ǰֵֵ����Ϊ�µ�����ֵ
	
//if (LaunchCtrlHandle.power_management_shooter_output == 0)
//{
//	Push_SetCtrlMode(CtrlMode_safe);
//}

    switch(LaunchCtrlHandle.Push_CtrlMode[0])
    {
        case CtrlMode_speed:
        {
            LaunchCtrlHandle.PushPidOut = PushCtrl_SpeedCtrl();
            break;
        }
        case CtrlMode_position:
        {
            LaunchCtrlHandle.PushPidOut = PushCtrl_PositionCtrl();
            break;
        }
        case CtrlMode_safe:
        {
            LaunchCtrlHandle.PushPidOut = 0;
            break;
        }
        default:
        {
            LaunchCtrlHandle.PushPidOut = 0;
            break;
        }
    }
    
    
    switch(LaunchCtrlHandle.Pick_CtrlMode[0])
    {
        case CtrlMode_speed:
        {
            LaunchCtrlHandle.PickPidOut = PickCtrl_SpeedCtrl();
            break;
        }
        case CtrlMode_position:
        {
            LaunchCtrlHandle.PickPidOut = PickCtrl_PositionCtrl();
            break;
        }
        case CtrlMode_safe:
        {
            LaunchCtrlHandle.PickPidOut = 0;
            break;
        }
        default:
        {
            LaunchCtrlHandle.PickPidOut = 0;
            break;
        }
    }
}/* Launch_ctrl() */

/**
  * @name   Launch_TestCtrl
  * @brief  ̨�Ҳ��ԣ�ֻ�������ϡ���Ħ���� + �Ƹˣ���ȥ��������/��Ƶ/�Ӿ�/����/΢����
  * @call   External
  * @param  NULL
  * @RetVal NULL
  * @note   SW_L �й����������ϣ�ֹͣ��SW_R �¹�Ħ���֡�/�Ͽ���SW_R ���ϵ���һ�£���һ��������������
  */
void Launch_TestCtrl(void)
{
    static uint16_t sw_r_last = RC_SW_DOWN;
	static int32_t LockCount = 0;           // ��������еĶ�ת����? 
	static uint8_t Flag = 0;
    uint8_t sw_r = rc_ctrl.rc.SW_R;
    uint8_t fire_edge = (sw_r == RC_SW_UP && sw_r_last != RC_SW_UP);   // ��һ�´�һ��������ס������
    sw_r_last = sw_r;

    // ��ͣ��ֻ�� SW_L �в�������������(��/��)һ��ֹͣ
    if (rc_ctrl.rc.SW_L != RC_SW_MID)
    {
        Push_SetCtrlMode(CtrlMode_safe);
        PID_cleardata(&motor_pid.Launch_Push_position);
        PID_cleardata(&motor_pid.Launch_Push_speed);
        LaunchCtrlHandle.PushPidOut = 0;

        motor_data.Launch_Fric_Up.speedTarget   = 0;
        motor_data.Launch_Fric_Down.speedTarget = 0;
        PID_cleardata(&motor_pid.Launch_Fric_Up_speed);
        PID_cleardata(&motor_pid.Launch_Fric_Down_speed);
        motor_pid.Launch_Fric_Up_speed.out   = 0;
        motor_pid.Launch_Fric_Down_speed.out = 0;

        LaunchCtrlHandle.ShootStatus = ShootStatus_Standby;
        return;
    }

    uint8_t fric_on = (sw_r != RC_SW_DOWN);   // SW_R ��=Ħ���ֹأ���/��=��

    // ����״̬�����Ƹ�λ��ģʽ��End=���λ/�˵㣬Zero=End+19034=�����
    switch (LaunchCtrlHandle.ShootStatus)
    {
        case ShootStatus_Standby:   // ͣ���뵯λ���ȴ�����
			
			if(Flag == 0)
			{				
				motor_data.Launch_Push.speedTarget = -100;//�ٶȻ����ƣ������ٶ�����

				// ����ģʽ��Ϊ�ٶȿ���
				Push_SetCtrlMode(CtrlMode_speed);//�����Ƹ˿���ģʽΪ�ٶȻ�

				if (ABS(motor_pid.Launch_Push_speed.iOut) >= 6000)
				{
					LockCount++;
				}
			
				if (LockCount >= 20)
				{
					LockCount = 0;
					PID_cleardata(&motor_pid.Launch_Push_speed);//����Ƹ˲�����������������?
					motor_data.Launch_Push.sumPosition = motor_data.Launch_Push.position;
					LaunchCtrlHandle.Push_PositionEnd = motor_data.Launch_Push.position;//���?
					LaunchCtrlHandle.Push_PositionZero = LaunchCtrlHandle.Push_PositionEnd - 2310;//�յ㣨���?
					Flag = 1;
				}
			}
			
			if (sw_r == RC_SW_UP && fric_on)
			{
				Flag = 0;
				LaunchCtrlHandle.ShootStatus = ShootStatus_Launch;
			}
			else
			{
				Push_SetCtrlMode(CtrlMode_safe);
				PID_cleardata(&motor_pid.Launch_Push_speed);//����Ƹ˲�����������������?
				motor_pid.Launch_Push_speed.out = 0;

			}
            break;
        case ShootStatus_Launch:    // ǰ�ưѵ��غ��Ħ����
			// ������������е��н��ٶ�?
			motor_data.Launch_Push.speedTarget = 1000;//�ٶȻ����ƣ������ٶ�����

			// ����ģʽ��Ϊ�ٶȿ���
			Push_SetCtrlMode(CtrlMode_speed);//�����Ƹ˿���ģʽΪ�ٶȻ�

			if (ABS(motor_pid.Launch_Push_speed.iOut) >= motor_pid.Launch_Push_speed.iOutMax)
			{
				LockCount++;
			}
		
            if (LockCount >= 400)
			{
				LockCount = 0;
                LaunchCtrlHandle.ShootStatus = ShootStatus_Homeing;
				Push_SetCtrlMode(CtrlMode_safe);//�����Ƹ˿���ģʽΪ�ٶȻ�
				PID_cleardata(&motor_pid.Launch_Push_speed);//����Ƹ˲�����������������?
				motor_data.Launch_Push.speedTarget = 0;//�ٶȻ����ƣ������ٶ�����

			}
		
		
//			motor_data.Launch_Push.positionTarget = LaunchCtrlHandle.Push_PositionZero;//�ٶȻ����ƣ������ٶ�����
//			Push_SetCtrlMode(CtrlMode_position);//�����Ƹ˿���ģʽΪ�ٶȻ�


//            if (ABS(motor_data.Launch_Push.sumPosition - LaunchCtrlHandle.Push_PositionZero) < 100)
//                LaunchCtrlHandle.ShootStatus = ShootStatus_Homeing;
            break;
			
        case ShootStatus_Homeing:   // �˻��뵯λ
//            motor_data.Launch_Push.positionTarget = LaunchCtrlHandle.Push_PositionEnd;
//            Push_SetCtrlMode(CtrlMode_position);
//			PID_cleardata(&motor_pid.Launch_Push_position);//����Ƹ˲�����������������?
			// ������������е��н��ٶ�?
			motor_data.Launch_Push.speedTarget = -100;//�ٶȻ����ƣ������ٶ�����

			// ����ģʽ��Ϊ�ٶȿ���
			Push_SetCtrlMode(CtrlMode_speed);//�����Ƹ˿���ģʽΪ�ٶȻ�

			if (ABS(motor_pid.Launch_Push_speed.iOut) >= 6000)
			{
				LockCount++;
			}
		
            if (LockCount >= 20)
			{
				LockCount = 0;
                LaunchCtrlHandle.ShootStatus = ShootStatus_Standby;
				Push_SetCtrlMode(CtrlMode_safe);//�����Ƹ˿���ģʽΪ�ٶȻ�
				PID_cleardata(&motor_pid.Launch_Push_speed);//����Ƹ˲�����������������?
				motor_data.Launch_Push.sumPosition = motor_data.Launch_Push.position;
				LaunchCtrlHandle.Push_PositionEnd = motor_data.Launch_Push.position;//���?
				LaunchCtrlHandle.Push_PositionZero = LaunchCtrlHandle.Push_PositionEnd - 2310;//�յ㣨���?
				motor_data.Launch_Push.speedTarget = 0;//�ٶȻ����ƣ������ٶ�����

			}
            break;
        default:
            LaunchCtrlHandle.ShootStatus = ShootStatus_Standby;
            break;
    }
		switch(LaunchCtrlHandle.Push_CtrlMode[0])
	{
		case CtrlMode_speed:
		{
			LaunchCtrlHandle.PushPidOut = PushCtrl_SpeedCtrl();
			break;
		}
		case CtrlMode_position:
		{
			LaunchCtrlHandle.PushPidOut = PushCtrl_PositionCtrl();
			break;
		}
		case CtrlMode_safe:
		{
			LaunchCtrlHandle.PushPidOut = 0;
			break;
		}
		default:
		{
			LaunchCtrlHandle.PushPidOut = 0;
			break;
		}
	}
	FricCtrl();

    // Ħ���֣�ֻ���£������ debugTask �Զ�����
    motor_data.Launch_Fric_Up.speedTarget   = fric_on ? Launch_Fric_Speed_16_Up   : 0;
    motor_data.Launch_Fric_Down.speedTarget = fric_on ? Launch_Fric_Speed_16_Down : 0;
    PID_calc(&motor_pid.Launch_Fric_Up_speed,   motor_data.Launch_Fric_Up.speedTarget,   motor_data.Launch_Fric_Up.speed_Filt);
    PID_calc(&motor_pid.Launch_Fric_Down_speed, motor_data.Launch_Fric_Down.speedTarget, motor_data.Launch_Fric_Down.speed_Filt);

}/* Launch_TestCtrl() */

/**
  * @name   Launch_AutoHome
  * @brief  �������������
  * @call   External
  * @param  NULL
  * @RetVal NULL
  */
void Launch_AutoHome(void)
{
    
    static int32_t LockCount = 0;           // ��������еĶ�ת����  
    static int32_t Count = 0; 
    static int32_t StartPosition = 0;       // �Ƹ˻ص��뵯λ��ʱ����ʼλ��
    static int32_t PositionTimeout = 40;    // ���˻ص��뵯״̬�ĳ�ʱ����ʱ��ر��Ƹ����
    
    PID_init(&motor_pid.Launch_Fric_Left_speed , &PID_Launch_Fric_Left_16_init);//����Ħ����PID��ʼ��
    PID_init(&motor_pid.Launch_Fric_Right_speed, &PID_Launch_Fric_Right_16_init);
    PID_init(&motor_pid.Launch_Fric_Up_speed   , &PID_Launch_Fric_Up_16_init);
    PID_init(&motor_pid.Launch_Fric_Down_speed , &PID_Launch_Fric_Down_16_init);
    
    while (Device_GetState(DeviceID_Motor_Launch_Push) != DeviceState_Online)   // ��������ϣ�ֻ���Ƹ˵����ߣ���ĥ���ֲ���⣩
	{
		osDelay(1);
	}
    
    // ���䲿��У׼�Ƹ�
    while (LaunchCtrlHandle.AutoHome_Push != AutoHomeStatus_Ready  \
        && LaunchCtrlHandle.AutoHome_Push != AutoHomeStatus_TimeOut \
        && LaunchCtrlHandle.ConflictPush == 0
    ) 
    {
        /*
        ÿ��ѭ���������жϺ����
        
        ����У׼�Ƹˣ��Ա�֤����У׼�������ܹ���������
        
        */
 
        /* =========== �жϲ��� =========== */
        if (LaunchCtrlHandle.AutoHome_Push != AutoHomeStatus_Ready && LaunchCtrlHandle.AutoHome_Push != AutoHomeStatus_TimeOut)  // �Ƹ�У׼δ����
        {//LaunchCtrlHandle.AutoHome_Push״̬Ϊ readyУ׼��� �� timeout��ʱ
            if (LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_Default)    // ��ʼУ׼//����״̬Ϊdefault
            {
                PID_cleardata(&motor_pid.Launch_Push_speed);//����Ƹ˲�����������������
                
                // ����У׼������Ҫʹ�õ�PID����			//У׼�����������޸�
                motor_pid.Launch_Push_speed.mode     = PID_MODE_POSITION;
                motor_pid.Launch_Push_speed.kp       = 7.0;   //25 
                motor_pid.Launch_Push_speed.ki       = 0.1;
                motor_pid.Launch_Push_speed.kd       = 5;
                motor_pid.Launch_Push_speed.iOutMax  = 6000;
                motor_pid.Launch_Push_speed.outMax   = 13000;
                
                // ������������е��н��ٶ�
                motor_data.Launch_Push.speedTarget = -100;//�ٶȻ����ƣ������ٶ�����
                
                // ����ģʽ��Ϊ�ٶȿ���
                Push_SetCtrlMode(CtrlMode_speed);//�����Ƹ˿���ģʽΪ�ٶȻ�
							
                // ��ת��������
                LockCount = 0;
                PositionTimeout = 40;
                
                LaunchCtrlHandle.FricSpeed_Left  =   Launch_Fric_Speed_Empty_Left;
                LaunchCtrlHandle.FricSpeed_Right =   Launch_Fric_Speed_Empty_Right;
                LaunchCtrlHandle.FricSpeed_Up    =   Launch_Fric_Speed_Empty_Up;
                LaunchCtrlHandle.FricSpeed_Down  =   Launch_Fric_Speed_Empty_Down;
                
                Count++;
                if (Count > 50)
                {
                    Count = 0;
                    
                    LaunchCtrlHandle.FricSpeed_Left  =  Launch_Fric_Speed_Empty_Left;
                    LaunchCtrlHandle.FricSpeed_Right =  Launch_Fric_Speed_Empty_Right;
                    LaunchCtrlHandle.FricSpeed_Up    =  Launch_Fric_Speed_Empty_Up;
                    LaunchCtrlHandle.FricSpeed_Down  =  Launch_Fric_Speed_Empty_Down;
                    
                    
                    LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_Phase_1;  	// ��ʼ������������������һ״̬
                }
                
            }
            
            if (LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_Phase_1)		// ��ת�궨���
            {
                
                // ��������Ħ���������ٶ�Ϊ�˵��ٶ�
							
                LaunchCtrlHandle.FricSpeed_Left  =  Launch_Fric_Speed_Empty_Left;
                LaunchCtrlHandle.FricSpeed_Right =  Launch_Fric_Speed_Empty_Right;
                LaunchCtrlHandle.FricSpeed_Up    =  Launch_Fric_Speed_Empty_Up;
                LaunchCtrlHandle.FricSpeed_Down  =  Launch_Fric_Speed_Empty_Down;
                
                
                // �ж��Ƿ��ת����ת���ת����������		// ��i��ﵽ�޷���ʼ��ת������
                if (ABS(motor_pid.Launch_Push_speed.iOut) >= 6000   )
                {
                    LockCount++;
                }
								
                // ��ת����������ֵ�ж���ת
                if (LockCount > 40)//10
                {
                    LockCount = 0;//��ת��������
                    
                    // ����ǰλ����Ϊ�Ƹ���㲢������Ƹ��յ�
                    motor_data.Launch_Push.turns = 0;
                    motor_data.Launch_Push.sumPosition = motor_data.Launch_Push.position;
                    LaunchCtrlHandle.Push_PositionEnd = motor_data.Launch_Push.position;//���
                    LaunchCtrlHandle.Push_PositionZero = LaunchCtrlHandle.Push_PositionEnd - 2310;//�յ㣨���
                    
                    LaunchCtrlHandle.Push_EncoderRaw = 10000;//ԭʼֵ����

                    // �л���λ�ÿ���ģʽ��ʹ�Ƹ��˻ص��յ�(�뵯λ��)Ϊ����У׼��׼��
                    motor_data.Launch_Push.speedTarget = 0;
                    PID_cleardata(&motor_pid.Launch_Push_speed);//����Ƹ˲�����������������
                    Push_SetCtrlMode(CtrlMode_position);//����Ϊλ�û�����
                    
                    // ���Ƹ˵�����PID��������ʹ��ʱ�Ĳ���
                    // ���ڴ���У׼���̶�ת�Ŀ��ܣ��ʴ˴�ʹ�ý�С�Ĳ���
                    PID_init(&motor_pid.Launch_Push_position, &PID_Launch_Push_position_init);
                    motor_pid.Launch_Push_position.outMax = 300;
                    
                    
                    motor_data.Launch_Push.positionTarget = LaunchCtrlHandle.Push_PositionEnd + 7000;// - 8500

					LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_Phase_2;
					
					//Ħ�����ٶ���������
					LaunchCtrlHandle.FricSpeed_Left  = 0;
					LaunchCtrlHandle.FricSpeed_Right = 0;
					LaunchCtrlHandle.FricSpeed_Up    = 0;
					LaunchCtrlHandle.FricSpeed_Down  = 0;
                }
            }
            else if (LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_Phase_2)   // ʹ�Ƹ��˳�����
            {
                LockCount++;
                
                if (ABS(motor_data.Launch_Push.positionTarget - motor_data.Launch_Push.sumPosition) <= 130)    // �Ƹ˵����뵯λ��
                {
                    PositionTimeout--;
                    if (PositionTimeout == 0)
                    {
                        PID_cleardata(&motor_pid.Launch_Push_position);//�Ƹ�PID�������
                        PID_cleardata(&motor_pid.Launch_Push_speed);
//                        Push_SetCtrlMode(CtrlMode_safe);//�Ƹ˰�ȫģʽ������ر������
                        
                        // ����Ƹ�У�����
                        LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_Ready;
                       
                    
                        LaunchCtrlHandle.FricSpeed_Left  = Launch_Fric_Speed_16_Left;   
                        LaunchCtrlHandle.FricSpeed_Right = Launch_Fric_Speed_16_Right; 
                        LaunchCtrlHandle.FricSpeed_Up    = Launch_Fric_Speed_16_Up;   
                        LaunchCtrlHandle.FricSpeed_Down  = Launch_Fric_Speed_16_Down; 
                    }
                }
                
                // ��ֹ����ԭ�㶨λʱ���������Ƹ�һֱ��󶥣��˴��ٴμ����ת�ж�
                if (LockCount > 2000)
                {
                    PID_cleardata(&motor_pid.Launch_Push_position);
                    PID_cleardata(&motor_pid.Launch_Push_speed);
//                    Push_SetCtrlMode(CtrlMode_safe);
                    // ����Ƹ�У�㳬ʱ
                    // ���ݻ��˹����е��г��ж϶�תԭ��
                    if (motor_data.Launch_Push.sumPosition - LaunchCtrlHandle.Push_PositionZero < 9000)
                    {
                        LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_Err0;   // �����ŵ���
						motor_data.Launch_Push.turns = 0;
						motor_data.Launch_Push.sumPosition = motor_data.Launch_Push.position;
						LaunchCtrlHandle.Push_PositionEnd = motor_data.Launch_Push.sumPosition;
//                        LaunchCtrlHandle.Push_PositionZero = LaunchCtrlHandle.Push_PositionEnd + 15834;//
                   
					}
                    else
                    {
                        LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_TimeOut;    // ��ʱ
                        
                        
                        LaunchCtrlHandle.FricPidOut_Left    = 0;
                        LaunchCtrlHandle.FricPidOut_Right   = 0;
                        LaunchCtrlHandle.FricPidOut_Up      = 0;
                        LaunchCtrlHandle.FricPidOut_Down    = 0;
                    }
                    
                    FricSpeedCtrl();

                }
            }/* LaunchCtrlHandle.AutoHome_Push == AutoHomeStatus_Phase_2 */
            
        }/* �Ƹ�У׼δ���� */
      
        /* =========== ���Ʋ��� =========== */
        LaunchCtrlHandle.FricPidOut_Left    = PID_calc(&motor_pid.Launch_Fric_Left_speed , LaunchCtrlHandle.FricSpeed_Left , motor_data.Launch_Fric_Left.speed);
        LaunchCtrlHandle.FricPidOut_Right   = PID_calc(&motor_pid.Launch_Fric_Right_speed, LaunchCtrlHandle.FricSpeed_Right, motor_data.Launch_Fric_Right.speed);
        LaunchCtrlHandle.FricPidOut_Up      = PID_calc(&motor_pid.Launch_Fric_Up_speed   , LaunchCtrlHandle.FricSpeed_Up   , motor_data.Launch_Fric_Up.speed);
        LaunchCtrlHandle.FricPidOut_Down    = PID_calc(&motor_pid.Launch_Fric_Down_speed , LaunchCtrlHandle.FricSpeed_Down , motor_data.Launch_Fric_Down.speed);

        
        switch(LaunchCtrlHandle.Push_CtrlMode[0])
        {
            case CtrlMode_speed:
            {
                LaunchCtrlHandle.PushPidOut = PushCtrl_SpeedCtrl();
                break;
            }
            case CtrlMode_position:
            {
                LaunchCtrlHandle.PushPidOut = PushCtrl_PositionCtrl();
                break;
            }
            case CtrlMode_safe:
            {
                LaunchCtrlHandle.PushPidOut = 0;
                break;
            }
            default:
            {
                LaunchCtrlHandle.PushPidOut = 0;
                break;
            }
        }
        
        
//        CAN_TX_CAN1_0x200(motor_pid.Launch_Fric_Up_speed.out, motor_pid.Launch_Fric_Left_speed.out, motor_pid.Launch_Fric_Right_speed.out, motor_pid.Launch_Fric_Down_speed.out);//��Ħ����

//        CAN_TX_CAN1_0x1FF(LaunchCtrlHandle.PushPidOut, 0, 0, 0);//�Ƹ�
      
        
        if((LaunchCtrlHandle.AutoHome_Push & 0xF0) == 0xE0)
        {
            break;
        }
        
        osDelay(1);
    }
    
    // ���Ƹ˵�����PID��������ʹ��ʱ�Ĳ���
    PID_init(&motor_pid.Launch_Push_speed, &PID_Launch_Push_speed_init);
    PID_init(&motor_pid.Launch_Push_position, &PID_Launch_Push_position_init);
    
    // �������ٶ�PID��ֵ
    PID_init(&motor_pid.Launch_Pick_speed, &PID_Launch_Pick_speed_init);
    PID_init(&motor_pid.Launch_Pick_position, &PID_Launch_Pick_position_init);
    
    // ��Ħ����PID��ֵ
    PID_init(&motor_pid.Launch_Fric_Left_speed , &PID_Launch_Fric_Left_16_init);
    PID_init(&motor_pid.Launch_Fric_Right_speed, &PID_Launch_Fric_Right_16_init);
    PID_init(&motor_pid.Launch_Fric_Up_speed   , &PID_Launch_Fric_Up_16_init);
    PID_init(&motor_pid.Launch_Fric_Down_speed , &PID_Launch_Fric_Down_16_init);
    
    CAN_TX_CAN1_0x200(0, 0, 0, 0);//��Ħ����

    
}/* Launch_AutoHome() */

void Launch_ReAutoHome(void)
{
    // ���Ƚ�У���־��������
    LaunchCtrlHandleInit(&LaunchCtrlHandle);
    
    LaunchCtrlHandle.ConflictPush = 1;
    
    LaunchCtrlHandle.AutoHome_Pick = AutoHomeStatus_Default;
    
//    if((LaunchCtrlHandle.AutoHome_Push & 0xF0) != 0x20)
//    {
        LaunchCtrlHandle.AutoHome_Push = AutoHomeStatus_WaitForReDone;
//    }
    
	LaunchCtrlHandle.Load_on = 0;
    
    LaunchCtrlHandle.Push_CtrlMode[0] = CtrlMode_safe;
    LaunchCtrlHandle.Pick_CtrlMode[0] = CtrlMode_safe;
    
    LaunchCtrlHandle.ShootStatus = 0;
    
    LaunchCtrlHandle.PickStatus = PickStatus_Standby;
    
}



int16_t ShootLock = 300;
/**
  * @name   Launch_Shoot
  * @brief  Ӣ�۵ķ������̵����룬��ǰ����״̬Ϊ����ʱ��������ʼ���䣬���򲵻�
  * @call   External
  * @param  NULL
  * @RetVal ����Ľ��   1-�ɹ���ʼ��������
                         0-����ʧ�� 
  */
uint8_t Launch_Shoot(void)
{
	// ������װ�����
    if(LaunchCtrlHandle.ShootStatus == ShootStatus_Standby && LaunchCtrlHandle.Load_on == 1)
    {
           
		if(GimbalCtrlHandle.lob_shot == 0)
		{
			if(LaunchCtrlHandle.shooter_id1_42mm_cooling_limit - LaunchCtrlHandle.shooter_heat_42_ahead + LaunchCtrlHandle.shooter_id1_42mm_cooling_rate * 0.0 >= 100)
			{
				LaunchCtrlHandle.ShootStatus = ShootStatus_Launch;
				return 1;
			}
		}
		else if(GimbalCtrlHandle.lob_shot == 1)
		{
			if(((GimbalCtrlHandle.Yaw_EncTarget - motor_data.Gimbal_Yaw.sumPosition) <= 2 || hCtrl.VisionSwitch != Vision_ON) && LaunchCtrlHandle.shooter_id1_42mm_cooling_limit - LaunchCtrlHandle.shooter_heat_42_ahead + LaunchCtrlHandle.shooter_id1_42mm_cooling_rate * 0.0
				>= 100)
			{
				LaunchCtrlHandle.ShootStatus = ShootStatus_Launch;
				return 1;
			}
		}
    }
    else
    {
        return 0;
    }
    
}/* Launch_Shoot() */


/**
  * @name   LaunchGetTriggerstatus
  * @brief  ��ȡ���״̬��Ӣ��ʹ�� ���Ϊ�����ڵ�΢�����أ�
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static void LaunchGetTriggerstatus(void)
{
    LaunchCtrlHandle.TriggerState[2] = LaunchCtrlHandle.TriggerState[1];
    LaunchCtrlHandle.TriggerState[1] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3);
    
    if(LaunchCtrlHandle.TriggerState[2] == TriggerState_Reset)
    {
        if(LaunchCtrlHandle.TriggerState[1] == TriggerState_Reset)
        {
            LaunchCtrlHandle.TriggerState[0] = TriggerState_KeepFree;
        }
        else
        {
            LaunchCtrlHandle.TriggerState[0] = TriggerState_Down;
        }
    }
    else
    {
        if(LaunchCtrlHandle.TriggerState[1] == TriggerState_Reset)
        {
            LaunchCtrlHandle.TriggerState[0] = TriggerState_Free;
        }
        else
        {
            LaunchCtrlHandle.TriggerState[0] = TriggerState_KeepDown;
        }
    }
}/* LaunchGetTriggerstatus() */

/**
  * @name   Launch_Push_GetEnc
  * @brief  ��ȡ��դ������ֵ
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static int32_t Launch_Push_GetEnc(void)
{
    
    LaunchCtrlHandle.Push_EncoderDir = __HAL_TIM_IS_TIM_COUNTING_DOWN(&PushEncTIMhandle);   //��ȡ���ת������
	LaunchCtrlHandle.Push_EncoderSum +=	(short)__HAL_TIM_GET_COUNTER(&PushEncTIMhandle);	//��ȡ����������
    __HAL_TIM_GET_COUNTER(&PushEncTIMhandle) = 0;							  //������ֵ������λ

    return LaunchCtrlHandle.Push_EncoderSum;
}

/**
  * @name   PushCtrl_PositionCtrl
  * @brief  �Ƹ˵�λ�ÿ���
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
float PushCtrl_PositionCtrl(void)
{
    static uint8_t LoopCount = 0;
    
    if(LoopCount++ % 2 == 0)
    {
        PID_calc(&motor_pid.Launch_Push_position, motor_data.Launch_Push.positionTarget, motor_data.Launch_Push.sumPosition);
        motor_data.Launch_Push.speedTarget = motor_pid.Launch_Push_position.out;
    }
    
    PID_calc(&motor_pid.Launch_Push_speed, motor_data.Launch_Push.speedTarget, motor_data.Launch_Push.speed);
    
    return motor_pid.Launch_Push_speed.out;
}

/**
  * @name   PushCtrl_SpeedCtrl
  * @brief  �Ƹ˵��ٶȿ���
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
float PushCtrl_SpeedCtrl(void)
{
    PID_calc(&motor_pid.Launch_Push_speed, motor_data.Launch_Push.speedTarget, motor_data.Launch_Push.speed);
    
    return motor_pid.Launch_Push_speed.out;
}

/**
  * @name   PickCtrl_PositionCtrl
  * @brief  ���̵�λ�ÿ���
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
float PickCtrl_PositionCtrl(void)
{
    static uint8_t LoopCount = 0;
    
    if(LoopCount++ % 2 == 0)
    {
        PID_calc(&motor_pid.Launch_Pick_position, motor_data.Launch_Pick.positionTarget, motor_data.Launch_Pick.sumPosition);
        motor_data.Launch_Pick.speedTarget = motor_pid.Launch_Pick_position.out;
    }
    
    PID_calc(&motor_pid.Launch_Pick_speed, motor_data.Launch_Pick.speedTarget, motor_data.Launch_Pick.speed);
    
    return motor_pid.Launch_Pick_speed.out;
}

/**
  * @name   PickCtrl_SpeedCtrl
  * @brief  ���̵��ٶȿ���
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
float PickCtrl_SpeedCtrl(void)
{
    PID_calc(&motor_pid.Launch_Pick_speed, motor_data.Launch_Pick.speedTarget, motor_data.Launch_Pick.speed);
    
    return motor_pid.Launch_Pick_speed.out;    
}


/**
  * @name   FricSpeedCtrl
  * @brief  Ħ���ֵ��ٶȿ���
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static void FricSpeedCtrl(void)
{
	if(hCtrl.Launch.Fric_Level == Fric_Level1)
	{
		LaunchCtrlHandle.FricSpeed_Left     = Launch_Fric_Speed_16_Left;   
		LaunchCtrlHandle.FricSpeed_Right    = Launch_Fric_Speed_16_Right; 
		LaunchCtrlHandle.FricSpeed_Up       = Launch_Fric_Speed_16_Up;   
		LaunchCtrlHandle.FricSpeed_Down     = Launch_Fric_Speed_16_Down;
	}
	else if(hCtrl.Launch.Fric_Level == Fric_Level2)
	{
		LaunchCtrlHandle.FricSpeed_Left     = Launch_Fric_Speed_16_Left2;   
		LaunchCtrlHandle.FricSpeed_Right    = Launch_Fric_Speed_16_Right2; 
		LaunchCtrlHandle.FricSpeed_Up       = Launch_Fric_Speed_16_Up2;   
		LaunchCtrlHandle.FricSpeed_Down     = Launch_Fric_Speed_16_Down2;
	}
    
    return;
}


/**
  * @name   FricCtrl
  * @brief  Ħ���ֿ���
  * @call   Internal
  * @param  NULL
  * @RetVal NULL
  */
static void FricCtrl(void)
{
    if(1 == LaunchCtrlHandle.FricEnable && 1 == LaunchCtrlHandle.FricSwitch)
    {
        FricSpeedCtrl();
			
        motor_data.Launch_Fric_Left.speedTarget     = LaunchCtrlHandle.FricSpeed_Left;
        motor_data.Launch_Fric_Right.speedTarget    = LaunchCtrlHandle.FricSpeed_Right;
        motor_data.Launch_Fric_Up.speedTarget       = LaunchCtrlHandle.FricSpeed_Up;
        motor_data.Launch_Fric_Down.speedTarget     = LaunchCtrlHandle.FricSpeed_Down;
        
    }
    else if(1 == LaunchCtrlHandle.FricEnable)
    {
        motor_data.Launch_Fric_Left.speedTarget   = motor_data.Launch_Fric_Left.speed  * 0.6;
        motor_data.Launch_Fric_Right.speedTarget  = motor_data.Launch_Fric_Right.speed * 0.6;
        motor_data.Launch_Fric_Up.speedTarget     = motor_data.Launch_Fric_Up.speed    * 0.6;
        motor_data.Launch_Fric_Down.speedTarget   = motor_data.Launch_Fric_Down.speed  * 0.6;
    }
    else
    {
        PID_cleardata(&motor_pid.Launch_Fric_Left_speed);
        PID_cleardata(&motor_pid.Launch_Fric_Right_speed);
        PID_cleardata(&motor_pid.Launch_Fric_Up_speed);
        PID_cleardata(&motor_pid.Launch_Fric_Down_speed);
        
        LaunchCtrlHandle.FricPidOut_Left  = 0;
        LaunchCtrlHandle.FricPidOut_Right = 0;
        LaunchCtrlHandle.FricPidOut_Up    = 0;
        LaunchCtrlHandle.FricPidOut_Down  = 0;
        
        return;
    }
    

    PID_calc(&motor_pid.Launch_Fric_Left_speed , motor_data.Launch_Fric_Left.speedTarget , motor_data.Launch_Fric_Left.speed_Filt);
    PID_calc(&motor_pid.Launch_Fric_Right_speed, motor_data.Launch_Fric_Right.speedTarget, motor_data.Launch_Fric_Right.speed_Filt);
	PID_calc(&motor_pid.Launch_Fric_Up_speed   , motor_data.Launch_Fric_Up.speedTarget   , motor_data.Launch_Fric_Up.speed_Filt);
	PID_calc(&motor_pid.Launch_Fric_Down_speed , motor_data.Launch_Fric_Down.speedTarget , motor_data.Launch_Fric_Down.speed_Filt);
    
    if(0 == LaunchCtrlHandle.FricSwitch)
    {
        if(ABS(motor_data.Launch_Fric_Left.speed) < 20)
        {
            PID_cleardata(&motor_pid.Launch_Fric_Left_speed);
        }
        if(ABS(motor_data.Launch_Fric_Right.speed) < 20)
        {
            PID_cleardata(&motor_pid.Launch_Fric_Right_speed);
        }
        if(ABS(motor_data.Launch_Fric_Up.speed) < 20)
        {
            PID_cleardata(&motor_pid.Launch_Fric_Up_speed);
        }
        if(ABS(motor_data.Launch_Fric_Down.speed) < 20)
        {
            PID_cleardata(&motor_pid.Launch_Fric_Down_speed);
        }
    }
    
    LaunchCtrlHandle.FricPidOut_Left  = motor_pid.Launch_Fric_Left_speed.out;
    LaunchCtrlHandle.FricPidOut_Right = motor_pid.Launch_Fric_Right_speed.out;
    LaunchCtrlHandle.FricPidOut_Up    = motor_pid.Launch_Fric_Up_speed.out;
    LaunchCtrlHandle.FricPidOut_Down  = motor_pid.Launch_Fric_Down_speed.out;
}/* FricCtrl() */


/**
  * @name   SightCtrl_PositionCtrl
  * @brief  ��׼�������λ�ÿ���
  * @call   Internal
  * @param  NULL
  * @RetVal λ�û������
  */
static float SightCtrl_PositionCtrl(void)
{
    static uint8_t LoopCount = 0;
	
	if (ABS(motor_data.Launch_Sight.positionTarget - LaunchCtrlHandle.Sight_EncTarget)<= 1)
	{
		
	}
	
    if(LoopCount++ % 2 == 0)
    {
        motor_data.Launch_Sight.positionTarget = LaunchCtrlHandle.Sight_EncTarget;
        PID_calc(&motor_pid.Sight_position, motor_data.Launch_Sight.positionTarget, motor_data.Launch_Sight.sumPosition);
        
        LaunchCtrlHandle.Sight_SpdTarget = motor_pid.Sight_position.out;
        motor_data.Launch_Sight.speedTarget = motor_pid.Sight_position.out;
    }
    
    PID_calc(&motor_pid.Sight_speed, motor_data.Launch_Sight.speedTarget, motor_data.Launch_Sight.speed);
    
    return motor_pid.Sight_speed.out;
}

/**
  * @name   SightCtrl_SpeedCtrl
  * @brief  ��׼��������ٶȿ���
  * @call   Internal
  * @param  NULL
  * @RetVal �ٶȻ������
  */
static float SightCtrl_SpeedCtrl(void)
{
    motor_data.Launch_Sight.speedTarget = LaunchCtrlHandle.Sight_SpdTarget;
    PID_calc(&motor_pid.Sight_speed, motor_data.Launch_Sight.speedTarget, motor_data.Launch_Sight.speed);
    
    return motor_pid.Sight_speed.out;    
}

void SightCtrl(void)
{
	if (GimbalCtrlHandle.power_management_gimbal_output == 1)
	{
		Sight_SetCtrlMode(CtrlMode_position);
	}
	else
	{
		Sight_SetCtrlMode(CtrlMode_safe);
	}
    
    if(LaunchCtrlHandle.Sight_CtrlMode[0] == CtrlMode_safe || hCtrl.CtrlWay == CtrlWay_Safe)
    {
        PID_cleardata(&motor_pid.Sight_position);
        PID_cleardata(&motor_pid.Sight_speed);
        LaunchCtrlHandle.Sight_PidOut = 0;
        
        return;
    }
    
    if(LaunchCtrlHandle.Sight_State == SightState_OFF)
    {
        LaunchCtrlHandle.Sight_EncTarget = LaunchCtrlHandle.Sight_PositionEnd;
    }
    else
    {
        LaunchCtrlHandle.Sight_EncTarget = LaunchCtrlHandle.Sight_PositionZero;
    }
    
    if(LaunchCtrlHandle.ReAuto_Sight == 1 || LaunchCtrlHandle.FirstAuto_Sight == 0)
    { 
        Sight_ReAutoHome();
    }
    else
    {
        PID_init(&motor_pid.Sight_position, &PID_Launch_Sight_position_init);
        PID_init(&motor_pid.Sight_speed, &PID_Launch_Sight_speed_init);
    }
    
    // ���ڻ�����������ֿ��ƱȽϺã�����λ�ÿ��ƺ��ٶȿ��ƶ�д����
    if(LaunchCtrlHandle.Sight_CtrlMode[0] == CtrlMode_position)     // λ��
    {
        LaunchCtrlHandle.Sight_PidOut = SightCtrl_PositionCtrl();
    }
    else if(LaunchCtrlHandle.Sight_CtrlMode[0] == CtrlMode_speed)
    {
        LaunchCtrlHandle.Sight_PidOut = SightCtrl_SpeedCtrl();
    }
}

/*****************
  * @name   Sight_ReAutoHome
  * @brief  ֱ��ͨ�����ٶȻ����п�����׼��
  * @call   Internet
  * @prarm  NULL
  * @RetVal NULL
*****************/
void Sight_ReAutoHome(void)
{    
    static uint16_t LockCount;
  
    if(LaunchCtrlHandle.AutoHome_Sight == AutoHomeStatus_Default)    // ��ʼУ׼
    {
        Sight_SetCtrlMode(CtrlMode_speed);
        
        PID_cleardata(&motor_pid.Sight_speed);

        // ��ת��������
        LockCount = 0;

        // ����ģʽ��Ϊ�ٶȿ���
        if(Device_GetState(DeviceID_Motor_Sight) == DeviceState_Online)
        {
            LaunchCtrlHandle.AutoHome_Sight = AutoHomeStatus_Phase_1;
        }
    }
    if(LaunchCtrlHandle.AutoHome_Sight == AutoHomeStatus_Phase_1)
    {
        PID_cleardata(&motor_pid.Sight_position);
        Sight_SetCtrlMode(CtrlMode_speed);
        
        // ����У׼������Ҫʹ�õ�PID����
        motor_pid.Sight_speed.mode     = PID_MODE_POSITION;
        motor_pid.Sight_speed.kp       = 10.0;
        motor_pid.Sight_speed.ki       = 0.09;
        motor_pid.Sight_speed.kd       = 1;
        motor_pid.Sight_speed.iOutMax  = 2000;
        motor_pid.Sight_speed.outMax   = 6000;

        // ������������е��ٶ�
        LaunchCtrlHandle.Sight_SpdTarget = 1200;
        
        if(ABS(motor_pid.Sight_speed.iOut) >= motor_pid.Sight_speed.iOutMax)
        {
            LockCount++;
        }
        if(LockCount > 100)
        {
            // ����ת������Ϊ0
  //          LockCount = 0;
            
            // ����ǰλ����Ϊ������㲢����������յ�
            motor_data.Launch_Sight.turns = 0;
            motor_data.Launch_Sight.sumPosition = motor_data.Launch_Sight.position;
            LaunchCtrlHandle.Sight_PositionEnd = motor_data.Launch_Sight.position - 30000;//12000;125929
            LaunchCtrlHandle.Sight_PositionZero = LaunchCtrlHandle.Sight_PositionEnd - 117181;//141529;//
            
            // �л���λ�ÿ���ģʽ
            Sight_SetCtrlMode(CtrlMode_position);
            
            LaunchCtrlHandle.AutoHome_Sight = AutoHomeStatus_Ready;
            
            LaunchCtrlHandle.ReAuto_Sight = 0;
            
            // �Ա���������PID��������ʹ��ʱ�Ĳ���
            PID_init(&motor_pid.Sight_position, &PID_Launch_Sight_position_init);
            PID_init(&motor_pid.Sight_speed, &PID_Launch_Sight_speed_init);
			
			LaunchCtrlHandle.FirstAuto_Sight = 1;
        }
    }
    
}
