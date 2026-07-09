#include "Vision.h"
#include "CRC_Check.h"
#include "Gimbal.h"
#include "can.h"
#include "rtc.h"
#include <string.h>

#define  Vision_huart   huart_Vision
#define  Vision_UART    USART3
#define  Vision_rx_dma	hdma_usart3_rx
#define  Vision_tx_dma	hdma_usart3_tx

VisionFrameRX_structTypedef  VisionData = {0};
VisionFrameTX_unionTypeDef TXFrame;

static uint8_t vision_rx_buffer[2][VISION_BUFFER_LENGTH_RX] = {0};
static uint8_t vision_tx_buffer[VISION_BUFFER_LENGTH_TX] = {0};

static void Vision_Analyze(VisionFrameRX_unionTypeDef *VisionMsg);
static void Vision_uart_Init(uint8_t *rxBuffer0, uint8_t *rxBuffer1);
static void Vision_UploadMsg_Pack(VisionFrameTX_unionTypeDef* Tdata);
// 300B 视频块: 包装为 RM2026 V1.3 cmd_id=0x0310 帧, 经 huart1 (USART1, 921600) 发给图传发送端 (图传链路).
// 图传发送端转发到选手端, 选手端发布到 MQTT topic="CustomByteBlock", 自定义客户端订阅.
static void Vision_ForwardVideoToVTrans(const uint8_t* chunk_300);


//��������ʼ������
void Vision_Init(void)
{
    Vision_uart_Init(vision_rx_buffer[0], vision_rx_buffer[1]);
}

void Vision_Upload(void)
{    
	Vision_UploadMsg_Pack(&TXFrame);
    
    Usart_SendArr(&Vision_huart, &TXFrame.u8arr[0], VISION_BUFFER_LENGTH_TX);
}
void Vision_Clear(void)
{
    VisionData.PitchTarget        = 0;
    VisionData.AngTarget          = 0;
    VisionData.Distance        = 0;
    VisionData.FireFlag        = 0;
    VisionData.IdentifyFlag    = 0;
	VisionData.pitchVel          = 0;
    VisionData.YawVel        = 0;
    VisionData.PitchAcc        = 0;
    VisionData.YawAcc    = 0;
}

static void Vision_uart_Init(uint8_t *Buffer0, uint8_t *Buffer1)
{
    //ʹ�� DMA ���ڽ���
    SET_BIT(Vision_huart.Instance->CR3, USART_CR3_DMAR);
    
    
    
	__HAL_DMA_DISABLE(&hdma_usart3_rx);
    //ʧЧ DMA
    while(hdma_usart3_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart3_rx);
    }
    
    
    
    // DMAԴ��ַ��Ϊ rx���ջ�����
    Vision_rx_dma.Instance->PAR = (uint32_t) & (Vision_UART->DR);
    // �ڴ滺���� 0
    Vision_rx_dma.Instance->M0AR = (uint32_t)(Buffer0);
    // �ڴ滺���� 1
    Vision_rx_dma.Instance->M1AR = (uint32_t)(Buffer1);
    // DMA�������
    Vision_rx_dma.Instance->NDTR = VISION_BUFFER_LENGTH_RX;
    //ʹ��˫������
    SET_BIT(Vision_rx_dma.Instance->CR, DMA_SxCR_DBM);
    //ʹ�� DMA
    __HAL_DMA_ENABLE(&Vision_rx_dma);
    
    HAL_Delay(300);
    
    //ʹ�ܿ����ж�
    __HAL_UART_ENABLE_IT(&Vision_huart, UART_IT_IDLE);
}

// ���Ľ���
static void Vision_Analyze(VisionFrameRX_unionTypeDef *VisionMsg)
{
	
    if(VisionMsg == NULL)
    {
        return;
    }
	
    VisionData.PitchTarget        = VisionMsg->VisionFrameRX.PitchTarget;
    VisionData.AngTarget          = VisionMsg->VisionFrameRX.AngTarget;
    VisionData.Distance        = VisionMsg->VisionFrameRX.Distance;
    VisionData.FireFlag        = VisionMsg->VisionFrameRX.FireFlag;
    VisionData.IdentifyFlag    = VisionMsg->VisionFrameRX.IdentifyFlag;
	VisionData.pitchVel          = VisionMsg->VisionFrameRX.pitchVel;
    VisionData.YawVel        = VisionMsg->VisionFrameRX.YawVel;
    VisionData.PitchAcc        = VisionMsg->VisionFrameRX.PitchAcc;
    VisionData.YawAcc    = VisionMsg->VisionFrameRX.YawAcc;
	VisionData.light_indentify    = VisionMsg->VisionFrameRX.light_indentify;
	VisionData.picture_delta_x          = VisionMsg->VisionFrameRX.picture_delta_x;
    VisionData.picture_delta_y        = VisionMsg->VisionFrameRX.picture_delta_y;
    VisionData.ballistic_pitch        = VisionMsg->VisionFrameRX.ballistic_pitch;
    VisionData.ballistic_yaw    = VisionMsg->VisionFrameRX.ballistic_yaw;

		
    if(VisionData.IdentifyFlag == 0)
    {
        hCtrl.Vision_refresh = 1;
    }
}


// ─── RM 2026 V1.3 cmd_id 0x0310 (机器人 → 自定义客户端, 图传链路 921600) ──────────────
// 整包 = 5(header) + 2(cmd) + 300(data) + 2(crc16) = 309 字节.
// header = SOF(0xA5) + DataLength(2B LE) + Seq(1B) + CRC8(1B);  frame_tail = CRC16(整包前 307B).
#define VTRANS_SOF              0xA5
#define VTRANS_CMD_ID           0x0310
#define VTRANS_DATA_LEN         300
#define VTRANS_PKT_LEN          309   // 5 + 2 + 300 + 2

typedef struct __attribute__((packed)) {
    uint8_t  SOF;             // 0xA5
    uint16_t DataLength;      // = 300
    uint8_t  Seq;
    uint8_t  CRC8;            // header CRC8
    uint16_t Cmd_ID;          // 0x0310
    uint8_t  data[VTRANS_DATA_LEN];
    uint16_t FrameTail;       // CRC16
} VTransPkt_t;

static VTransPkt_t s_vtrans_pkt;
static uint8_t     s_vtrans_seq      = 0;
static volatile uint32_t s_vtrans_tx_ok      = 0;   // debug: 成功提交 DMA 计数
static volatile uint32_t s_vtrans_tx_busy    = 0;   // debug: 被 BUSY 丢的计数

// 将 300B 视频块包成 0x0310 帧, 经 huart1 (图传链路 921600) DMA 发出.
// 在 USART3 IDLE IRQ 上下文调用; HAL_UART_Transmit_DMA 非阻塞, BUSY 则丢帧 (≤50Hz, 921600 处理 309B 仅 3.4ms).
static void Vision_ForwardVideoToVTrans(const uint8_t* chunk_300)
{
    s_vtrans_pkt.SOF        = VTRANS_SOF;
    s_vtrans_pkt.DataLength = VTRANS_DATA_LEN;
    s_vtrans_pkt.Seq        = s_vtrans_seq++;
    Append_CRC8_Check_Sum((unsigned char*)&s_vtrans_pkt, 5);
    s_vtrans_pkt.Cmd_ID = VTRANS_CMD_ID;
    memcpy(s_vtrans_pkt.data, chunk_300, VTRANS_DATA_LEN);
    Append_CRC16_Check_Sum((unsigned char*)&s_vtrans_pkt, sizeof(s_vtrans_pkt));

    if (HAL_UART_Transmit_DMA(&huart1,
                              (uint8_t*)&s_vtrans_pkt,
                              sizeof(s_vtrans_pkt)) == HAL_OK) {
        ++s_vtrans_tx_ok;
    } else {
        ++s_vtrans_tx_busy;
    }
}

static void Vision_UploadMsg_Pack(VisionFrameTX_unionTypeDef* Tdata)
{
    
//    Tdata->VisionFrameTX.Pitch          = icmData.pitch_mahony;
//    Tdata->VisionFrameTX.Yaw            = icmData.yaw;
//    Tdata->VisionFrameTX.RobotID        = hCtrl.RobotID;
//    Tdata->VisionFrameTX.VisionMode     = hCtrl.VisionMode;
//    Tdata->VisionFrameTX.Exposure       = 0;
//	Tdata->VisionFrameTX.bullet_speed   = LaunchCtrlHandle.bullet_speed;
//    Tdata->VisionFrameTX.TimeStamp      = RTCtime.Hours * 60 * 60 + RTCtime.Minutes * 60 + RTCtime.Seconds \
//                                        + (float)(3199 - RTCtime.SubSeconds) / 3199.0;
//	Tdata->VisionFrameTX.HeroToBase		= GimbalCtrlHandle.Radar_Pitch_AngTarget;
//	Tdata->VisionFrameTX.HighLand_Flag				= hCtrl.HighLand_Flag;
//	Tdata->VisionFrameTX.Radar_Identify_Flag		= hCtrl.Radar_Identify_Flag;
//	Tdata->VisionFrameTX.Choose						= hCtrl.Choose;
    Tdata->VisionFrameTX.Pitch          = icmData.pitch_mahony;
    Tdata->VisionFrameTX.Yaw            = icmData.yaw;
    Tdata->VisionFrameTX.RobotID        = hCtrl.RobotID;
    Tdata->VisionFrameTX.VisionMode     = hCtrl.VisionMode;
	Tdata->VisionFrameTX.Exposure       = 0;
	Tdata->VisionFrameTX.TimeStamp      = RTCtime.Hours * 60 * 60 + RTCtime.Minutes * 60 + RTCtime.Seconds \
                                        + (float)(3199 - RTCtime.SubSeconds) / 3199.0;
}
void VisionRx_callback(void)
{ 
	if (plus[0] > 20000 && plus[0] < 25000)
	{
		plus[1]++;
	}
    static uint16_t this_time_rx_len = 0;
	
    if(Vision_UART->SR & UART_FLAG_IDLE)
    {
               
        __HAL_UART_CLEAR_PEFLAG(&Vision_huart);
        
//        // ʧ��DMA
//        __HAL_DMA_DISABLE(&Vision_rx_dma);
        
        if((Vision_rx_dma.Instance->CR & DMA_SxCR_CT) == RESET) // ��ǰ֡������ buffer0
        {
            // ʧ��DMA
            __HAL_DMA_DISABLE(&Vision_rx_dma);
            
            // ��¼���δ����������
            this_time_rx_len = VISION_BUFFER_LENGTH_RX - Vision_rx_dma.Instance->NDTR;
            
            // �����趨���ݳ���
            Vision_rx_dma.Instance->NDTR = VISION_BUFFER_LENGTH_RX;
        
            // �����յ�ַ�趨Ϊ buffer1
            Vision_rx_dma.Instance->CR |= DMA_SxCR_CT;
        
            // ʹ��DMA
            __HAL_DMA_ENABLE(&Vision_rx_dma);
            
            if(this_time_rx_len == VISION_FRAME_LENGTH_RX)
            {
                // 35B 控制帧: 走原 Vision_Analyze
                Vision_Analyze((VisionFrameRX_unionTypeDef *)(vision_rx_buffer[0]));
            }
            else if(this_time_rx_len == VISION_VIDEO_CHUNK_LENGTH)
            {
                // 300B 视频块: 包 0x0310 帧, huart1 (图传链路 921600) → 图传发送端
                Vision_ForwardVideoToVTrans(vision_rx_buffer[0]);
            }

            // ���Ѿ��ù����������
            for(uint16_t i = 0; i < VISION_BUFFER_LENGTH_RX; i++)
            {
                vision_rx_buffer[0][i] = 0;
            }

        }
        else    // ��ǰ֡������ buffer1
        {
            
            // ʧ��DMA
             __HAL_DMA_DISABLE(&Vision_rx_dma);
            
            // ��¼���δ����������
            this_time_rx_len = VISION_BUFFER_LENGTH_RX - Vision_rx_dma.Instance->NDTR;
            
            
            // �����趨���ݳ���
            Vision_rx_dma.Instance->NDTR = VISION_BUFFER_LENGTH_RX;
            
            // �����յ�ַ�趨Ϊ buffer0
            Vision_rx_dma.Instance->CR &= ~(DMA_SxCR_CT);
            
            // ʹ��DMA
            __HAL_DMA_ENABLE(&Vision_rx_dma);
         
            if(this_time_rx_len == VISION_FRAME_LENGTH_RX)
            {
                // 35B 控制帧: 走原 Vision_Analyze
                Vision_Analyze((VisionFrameRX_unionTypeDef *)(vision_rx_buffer[1]));
            }
            else if(this_time_rx_len == VISION_VIDEO_CHUNK_LENGTH)
            {
                // 300B 视频块: 包 0x0310 帧, huart1 (图传链路 921600) → 图传发送端
                Vision_ForwardVideoToVTrans(vision_rx_buffer[1]);
            }

            // ���Ѿ��ù����������
            for(uint16_t i = 0; i < VISION_BUFFER_LENGTH_RX; i++)
            {
                vision_rx_buffer[1][i] = 0;
            }
        }
    }
}

