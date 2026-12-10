#ifndef __OMS_UART_H
#define __OMS_UART_H

#include <pthread.h>

typedef unsigned char Uint8;
typedef signed char Sint8;
typedef unsigned short Uint16;
typedef signed short Sint16;
typedef unsigned int Uint32;
typedef signed int Sint32;
typedef unsigned long long Uint64;
typedef unsigned char uchar;

typedef enum {
    SD_FALSE = 0,
    SD_TRUE  = 1,
} SD_BOOL;

#ifndef FALSE
   #define FALSE       0
#endif

#ifndef TRUE
   #define TRUE        1
#endif

typedef enum {
    SD_UPT_OFF,
    SD_UPT_NONE,
	SD_UPT_BAGU,
	SD_UPT_GUANGDA,
	SD_UPT_ALL
}sdUART_PROTOCOL_TYPE;


typedef enum _SDUartMsgType_e
{
	SD_UARTMSG_TYPE_NONE,
	SD_UARTMSG_TYPE_TIME,
	SD_UARTMSG_TYPE_VERS,
	SD_UARTMSG_TYPE_RESO,
	SD_UARTMSG_TYPE_CART,
	SD_UARTMSG_TYPE_BEAT,
	SD_UARTMSG_TYPE_RESO_BG,
	SD_UARTMSG_TYPE_UPDATAAPP,
	SD_UARTMSG_TYPE_UPDATAMCU,
	SD_UARTMSG_TYPE_COMMON,
	SD_UARTMSG_TYPE_CARRADAR,
	SD_UARTMSG_TYPE_REBOOT,
	SD_UARTMSG_TYPE_SETTIME,
	SD_UARTMSG_TYPE_SETAUDI,
	SD_UARTMSG_TYPE_OFFVIEW,
	SD_UARTMSG_TYPE_UPDATE_BG,
	SD_UARTMSG_TYPE_ALL
}SDUartMsgType_e;

typedef struct
{
	// Data[0]~Data[1]: 车速
	uchar  SPEED_HIGH    			:8;
	uchar  SPEED_LOW     			:8;
	// Data[2]~Data[3]: 方向盘转角
	uchar  Steer_Angle_HIGH     	:8;
	uchar  Steer_Angle_LOW        	:8;
	// Data[4]: 车门状态
    uchar  cardoor_right_rear       :2;
    uchar  cardoor_left_rear        :2;
    uchar  cardoor_right_front      :2;
    uchar  cardoor_left_front       :2;
	// Data[5]: 座椅/CAN故障/转向灯
	uchar  Driver_Seat_Status       :4;
	uchar  CAN_Fault    			:1;
	uchar  Turn_Lamp_Status         :3;
	// Data[6]: LDW/档位/安全带/ACC状态
	uchar  LDW_Status  				:2;
	uchar  Gear_Status          	:2;
	uchar  driver_safety_belt		:2;
	uchar  ACC_status				:2;
	// Data[7]: 方向盘旋转速度
	uchar  Steering_wheel_rotation_speed :8;
	// Data[8]: 驾驶模式/目标类型/翻转镜像/SDK选择
	uchar  Driving_Mode				:1;
	uchar  Target_Type	            :3;
	uchar  mirror		            :1;
	uchar  flip		                :1;
	uchar  SDK_selection			:2;
    // Data[9]: 锁车信号/后备箱/副驾安全带/门窗开度类型
    uchar  window_open_type         :4;  // bit3~bit0: 门窗开度类型
    uchar  passenger_seatbelt       :2;  // bit5~bit4: 副驾安全带状态
    uchar  trunk_door               :1;  // bit6:     后备箱门状态
    uchar  key_alarm_status         :1;  // bit7:     锁车信号
    // Data[10]: 开度值占比
    uchar  window_open_value        :8;
#ifdef OMS_CAMERA_POSITION_FRONT
    // Data[11]: 乘员分类信息
    //   *_classification_valid  : 0x0 Not valid / 0x1 Valid
    //   *_classification_status : 0x0 未知 / 0x1 空 / 0x2 儿童 / 0x3 5%成人
    //                             0x4 50%成人 / 0x5 95%成人
    //                             0x6 手动-儿童 / 0x7 手动-5%成人
    uchar  Passenger_classification_status :3;  // bit2~bit0: 副驾乘员信息
    uchar  Passenger_classification_valid  :1;  // bit3:     副驾乘员信息有效性
    uchar  Driver_classification_status    :3;  // bit6~bit4: 主驾乘员信息
    uchar  Driver_classification_valid     :1;  // bit7:     主驾乘员信息有效性
    // Data[12]: 座椅调节数据类型 + 数据高4位
    uchar  dsm_data_hi_nib         :4;  // bit3~bit0: Dsm_data 高4位 (bit11~bit8)
    uchar  dsm_data_type           :4;  // bit7~bit4: 座椅调节当前位置数据类型
    // Data[13]: 座椅调节数据低8位
    uchar  dsm_data_lo_byte        :8;  // bit7~bit0: Dsm_data 低8位 (bit7~bit0)
#else
    // Data[11]: 后排安全带及座位就坐状态
    uchar  RR_seat_occupancy       :1;  // bit0: 右后座位就坐状态
    uchar  RMR_seat_occupancy      :1;  // bit1: 右中后座位就坐状态
    uchar  RML_seat_occupancy      :1;  // bit2: 左中后座位就坐状态
    uchar  RL_seat_occupancy       :1;  // bit3: 左后座位就坐状态
    uchar  RR_belt                 :1;  // bit4: 右后安全带状态
    uchar  RMR_belt                :1;  // bit5: 右中后安全带状态
    uchar  RML_belt                :1;  // bit6: 左中后安全带状态
    uchar  RL_belt                 :1;  // bit7: 左后安全带状态
    // Data[12]~Data[13]: 预留
    Uint32 reserved_12_13          :16;
#endif
}AVM_ReceiveFrm_S;

#define RX_BYTE(i)              (newbuf.Buf[(i)])
#define OLD_RX_BYTE(i)          (oldbuf.Buf[(i)])
// Data[0-1]
#define RX_SPEED(b)             ((((int)(b).Buf[0]) << 8) | (b).Buf[1])
// Data[2-3]
#define RX_STEER_ANGLE(b)       ((short)(((b).Buf[2] << 8) | (b).Buf[3]))
// Data[4]
#define RX_CARDOOR_RIGHT_REAR(b)    (((b).Buf[4] >> 6 )& 0x03)
#define RX_CARDOOR_LEFT_REAR(b)     (((b).Buf[4] >> 4) & 0x03)
#define RX_CARDOOR_RIGHT_FRONT(b)   (((b).Buf[4] >> 2) & 0x03)
#define RX_CARDOOR_LEFT_FRONT(b)    ((b).Buf[4] & 0x03)
// Data[5]
#define RX_TURN(b)              ((b).Buf[5] & 0x07)
#define RX_CAN_FAULT(b)         (((b).Buf[5] >> 3) & 0x01)
#define RX_DRIVER_SEAT(b)       (((b).Buf[5] >> 4) & 0x0F)
// Data[6]
#define RX_ACC_STATUS(b)       ((b).Buf[6] & 0x03)
#define RX_SAFETY_BELT(b)      (((b).Buf[6] >> 2) & 0x03)
#define RX_GEAR_STATUS(b)      (((b).Buf[6] >> 4) & 0x03)
#define RX_LDW_STATUS(b)       (((b).Buf[6] >> 6) & 0x03)
// Data[7]
#define RX_STEERING_WHEEL_ROTATION_SPEED(b) ((b).Buf[7])
// Data[8]
#define RX_SDK_SELECTION(b)     ((b).Buf[8] & 0x03)
#define RX_MIRROR(b)            (((b).Buf[8] >> 2) & 0x01)
#define RX_FLIP(b)              (((b).Buf[8] >> 3) & 0x01)
#define RX_TARGET_TYPE(b)       (((b).Buf[8] >> 4) & 0x07)

/* WORK_INFO 回传 targetType 按编译期产品身份固定，不回显 MCU 下行值 */
#ifndef OMS_MCU_TARGET_TYPE
#if defined(OMS_CAMERA_POSITION_FRONT)
#define OMS_MCU_TARGET_TYPE 1
#elif defined(OMS_CAMERA_POSITION_BACK)
#define OMS_MCU_TARGET_TYPE 2
#else
#define OMS_MCU_TARGET_TYPE 1
#endif
#endif
#define RX_DRIVING_MODE(b)      (((b).Buf[8] >> 7) & 0x01)
// Data[9]
#define RX_DMS_MODE(b)          ((b).Buf[9] & 0x03)        /* [废弃] 新协议 Data[9] 已重新定义 */
#define RX_SENSITIVE_LEVEL(b)   (((b).Buf[9] >> 2) & 0x03) /* [废弃] */
#define RX_STANDBY(b)           (((b).Buf[9] >> 4) & 0x01) /* [废弃] */
#define RX_DANGER_SW(b)         (((b).Buf[9] >> 5) & 0x01) /* [废弃] */
#define RX_DISTRACTION_SW(b)    (((b).Buf[9] >> 6) & 0x01) /* [废弃] */
#define RX_FATIGUE_SW(b)        (((b).Buf[9] >> 7) & 0x01) /* [废弃] */

/* ======== 新版 Data[9]: 锁车/后备箱/副驾安全带/门窗开度类型 ======== */
#define RX_WINDOW_OPEN_TYPE(b)      ((b).Buf[9] & 0x0F)
#define RX_PASSENGER_SEATBELT(b)    (((b).Buf[9] >> 4) & 0x03)
#define RX_TRUNK_DOOR(b)            (((b).Buf[9] >> 6) & 0x01)
#define RX_KEY_ALARM_STATUS(b)      (((b).Buf[9] >> 7) & 0x01)

/* ======== 新版 Data[10]: 门窗开度值占比 ======== */
#define RX_WINDOW_OPEN_VALUE(b)     ((b).Buf[10])

#ifdef OMS_CAMERA_POSITION_FRONT
/* ======== 新版 Data[11]: 前排乘员分类信息 ======== */
#define RX_DRIVER_CLASSIFICATION_VALID(b)      (((b).Buf[11] >> 7) & 0x01)
#define RX_DRIVER_CLASSIFICATION_STATUS(b)     (((b).Buf[11] >> 4) & 0x07)
#define RX_PASSENGER_CLASSIFICATION_VALID(b)   (((b).Buf[11] >> 3) & 0x01)
#define RX_PASSENGER_CLASSIFICATION_STATUS(b)  ((b).Buf[11] & 0x07)

/* ======== 新版 Data[12]~Data[13]: 前排座椅调节数据 ======== */
#define RX_DSM_DATA_TYPE(b)         (((b).Buf[12] >> 4) & 0x0F)
#define RX_DSM_DATA_VALUE(b)        ((((b).Buf[12] & 0x0F) << 8) | (b).Buf[13])
#else
/* ======== 新版 Data[11]: 后排安全带及座位就坐状态 ======== */
#define RX_RL_BELT(b)               (((b).Buf[11] >> 7) & 0x01)
#define RX_RML_BELT(b)              (((b).Buf[11] >> 6) & 0x01)
#define RX_RMR_BELT(b)              (((b).Buf[11] >> 5) & 0x01)
#define RX_RR_BELT(b)               (((b).Buf[11] >> 4) & 0x01)
#define RX_RL_SEAT_OCCUPANCY(b)     (((b).Buf[11] >> 3) & 0x01)
#define RX_RML_SEAT_OCCUPANCY(b)    (((b).Buf[11] >> 2) & 0x01)
#define RX_RMR_SEAT_OCCUPANCY(b)    (((b).Buf[11] >> 1) & 0x01)
#define RX_RR_SEAT_OCCUPANCY(b)     ((b).Buf[11] & 0x01)
#endif

typedef union
{
	uchar Buf[16]; // 扩展至16字节，覆盖 Data[0]~Data[15]
	AVM_ReceiveFrm_S data;
}AVM_ReceiveFrm_U;

/* 协议帧：Head(0x02) + Length + Code + Data[n] + Checksum + Trail(0x03) */
#define UART_FRAME_HEAD           0x02
#define UART_FRAME_TAIL           0x03
#define UART_CMD_VERSION_INFO     0x20
#define UART_CMD_WORK_INFO        0xF0
#define VERSION_INFO_DATA_LEN     0x12  /* Data[0]~Data[17]，共 18 字节 */
#define WORK_INFO_DATA_LEN        0x06  /* Data[0]~Data[5]，共 6 字节 */
#define WORK_INFO_FRAME_SIZE      (1 + 1 + 1 + WORK_INFO_DATA_LEN + 1 + 1)
#define VERSION_INFO_FRAME_SIZE   (1 + 1 + 1 + VERSION_INFO_DATA_LEN + 1 + 1)

/* OTA 协议命令（P0-04 / P0-07 修复时启用） */
#define UART_CMD_NEW_SDK_ACK      0xA5  /* SOC → MCU：NEW_SDK_ACK      */
#define UART_CMD_SWITCH_SDK_REQ   0xA8  /* MCU → SOC：SWITCH_SDK_REQUEST */
#define UART_CMD_SWITCH_SDK_RESULT 0xAF  /* SOC → MCU：SWITCH_SDK_RESULT  */

typedef struct __attribute__((packed)) {
    Uint8 frameHead; // 帧头
    Uint8 dataLength; // 数据长度 n（仅 Data 区字节数）
    Uint8 command; // 命令 (WORK_INFO 0xF0)

    struct {
        Uint8 socTimeSync : 1; // bit7: SOC 时间同步状态
        // Uint8 faultHistory : 1; // bit6: 是否存在历史故障
        Uint8 targetType : 3; // bit6~bit4: 产品类别（0=DMS,1=OMS1,2=OMS2,3=OMS3）；本固件按 OMS_MCU_TARGET_TYPE 固定回传
        Uint8 dmsSelfCheck : 4; // bit3~bit0: SOC 自检状态
    } data0;

    struct {
        Sint8 soc_temp; // OMS：实际℃ = 字节值 - 60（factor=1, offset=-60）
    } data1;

    struct {
        Uint8 sensorStreamReceiveStatus : 1; // bit7: 图像传感器视频流状态
        Uint8 sensorImageEmptyStatus : 1; // bit6: 视频流图像状态
        Uint8 sensorSelfCheckStatus : 1; // bit5: 图像传感器自检状态
        Uint8 dmsControllerInitStatus : 1; // bit4: DMS 控制器初始化状态
        Uint8 ispInitStatus : 1; // bit3: ISP 初始化状态
        Uint8 flipStatus : 1; // bit2 当前图像上下翻转状态
        Uint8 mirrorStatus : 1; // bit1 当前图像左右镜像状态
        Uint8 reserved : 1; // bit0 
    } data2;

    struct {
#ifdef OMS_CAMERA_POSITION_FRONT
        Uint8 oms1_adult_num : 2;     // bit1~bit0: oms1 成人数量 (0~3)
        Uint8 drv_occupant_size : 2;  // bit3~bit2: 驾驶员体型分类 (0:0~5%小个子/儿童 1:50%中等 2:95%大个子 3:未知)
        Uint8 driver_seatbelt : 2;    // bit5~bit4: 驾驶员安全带佩戴状态 (0:佩戴正确 1:佩戴错误 2:未知 3:保留)
        Uint8 drv_presence : 1;       // bit6: 驾驶员在位 (0:无人 1:有人)；由门控乘员分类推导：空→无人，非空→有人
        Uint8 children_exist : 1;     // bit7: 儿童遗留提醒 (0:not exist 1:exist)
#else
        Uint8 oms23_child_number : 3;     // bit2~bit0: 后排儿童数量 (0~7)
        Uint8 oms23_adult_number : 2;     // bit4~bit3: 后排成人数量 (0~3)
        Uint8 oms23_cpd_switch_status : 1;// bit5: Oms23Cpd 开关状态 (0:OFF 1:ON，由 MCU 实现，SOC 填 0)
        Uint8 reserved : 1;               // bit6: 保留
        Uint8 children_exist : 1;         // bit7: 儿童遗留提醒 (0:not exist 1:exist)
#endif
    } data3;

    struct {
#ifdef OMS_CAMERA_POSITION_FRONT
        Uint8 oms1_child_num : 2;         // bit1~bit0: oms1 儿童数量 (0~3)
        Uint8 pasnger_occupant_size : 2;  // bit3~bit2: 副驾乘客体型分类 (0:0~5%小个子/儿童 1:50%中等 2:95%大个子 3:未知)
        Uint8 pasnger_pose_risk : 3;      // bit6~bit4: 副驾乘客姿态风险 (0:未知 1:无风险 2:姿态异常 3:儿童安全座椅 4~7:保留)
        Uint8 pasnger_presence : 1;       // bit7: 副驾乘客是否存在 (0:无人 1:有人)；由门控乘员分类推导：空→无人，非空→有人
#else
        Uint8 reserved[1]; /* OMS2/OMS3：DATA[4] 协议为空/保留，固定 0 */
#endif
    } data4;

    struct {
#ifdef OMS_CAMERA_POSITION_FRONT
        Uint8 obj_type : 2;    // bit1~bit0: 真伪人类别 (0:无效 1:真人 2:假人 3:保留)
                               //           由算法 driver.occupant_verify 映射（SDK 无效值 0xFF → 协议 0）
        Uint8 reserved : 6;    // bit7~bit2: 保留，固定 0
#else
        Uint8 reserved[1]; /* OMS2/OMS3：DATA[5] 协议为保留，固定 0 */
#endif
    } data5;

    Uint8 checksum; // 校验和
    Uint8 frameTail; // 帧尾
} WorkInfoFrame;

//void sdSendHeartBeatApi(void);
//void sdSendHeartBeatPowOff(void);

//void sdHeartBeatTimeHandler(void);
//void sdSendCommonDateApi(Uint8 dataLen, Uint8 *dataBuf);

void* sdThreadUartTx(void* vdata);
void* sdThreadUart(void* vdata);

/* 待机模式标志：由 UART 接收线程置位，图像处理线程读取 */
extern volatile Uint8 g_standby_mode;
extern volatile char checkuart;

extern pthread_mutex_t g_uart_buf_mutex;    // 保护 newbuf/oldbuf 及相关 UART 全局变量
extern pthread_mutex_t g_oms_result_mutex;  // 保护 g_oms_result（OMS 前排或后排结果）

/* 乘员分类快照：车门关闭时冻结，车门打开时使用实时值（仅前排） */
extern volatile int vehicle_passenger_door_status;       // 副驾车门（前后排 OMS 共用）
extern volatile int vehicle_driver_door_status;          // 主驾车门
#ifdef OMS_CAMERA_POSITION_FRONT
extern volatile Uint8 g_driver_classification_snapshot;
extern volatile Uint8 g_passenger_classification_snapshot;
extern volatile Uint8 g_driver_classification_status;
extern volatile Uint8 g_passenger_classification_status;
extern volatile Uint8 g_driver_door_just_closed;
extern volatile Uint8 g_passenger_door_just_closed;
#endif

/* ================================================================
 * 车身信息全局变量（MCU 透传，oms_uart 线程更新，oms_service 线程只读）
 * 通过 g_uart_buf_mutex 互斥保护
 * ================================================================ */

/* 后车门（Data[4]：cardoor_right_rear / cardoor_left_rear，0=关 1=开） */
extern volatile int vehicle_rear_left_door_status;
extern volatile int vehicle_rear_right_door_status;

/* 安全带（Data[6]：driver_safety_belt；Data[9]：passenger_seatbelt） */
extern volatile Uint8 vehicle_driver_seatbelt;   /* 主驾安全带（0=未系 1=已系） */
extern volatile Uint8 g_passenger_seatbelt;       /* 副驾安全带（0=未系 1=已系） */

/* 车窗开度（0~100%，Data[9] 类型 + Data[10] 值） */
extern volatile Uint8 g_window_drv;   /* 主驾车窗开度（%） */
extern volatile Uint8 g_window_psg;   /* 副驾车窗开度（%） */
extern volatile Uint8 g_window_rl;    /* 左后车窗开度（%） */
extern volatile Uint8 g_window_rr;    /* 右后车窗开度（%） */

/* 后备箱 / 锁车 / 电源（Data[9] / Data[6] ACC_status） */
extern volatile Uint8 g_trunk_door;
extern volatile Uint8 g_key_alarm_status;
extern volatile Uint8 g_power_status;             /* 电源状态（0=正常 1=下电） */

/* 后排 OMS：后排安全带及就坐状态（Data[11]） */
#ifndef OMS_CAMERA_POSITION_FRONT
extern volatile Uint8 g_RL_belt;
extern volatile Uint8 g_RML_belt;
extern volatile Uint8 g_RMR_belt;
extern volatile Uint8 g_RR_belt;
extern volatile Uint8 g_RL_seat_occupancy;
extern volatile Uint8 g_RML_seat_occupancy;
extern volatile Uint8 g_RMR_seat_occupancy;
extern volatile Uint8 g_RR_seat_occupancy;
#endif

/* ===================================================================
 * OTA 链路（P0-04 / P0-07 修复）
 * =================================================================== */

/* NEW_SDK_REQUEST RX 处理结果（P0-07）：
 * RX 线程在调用 OtaManager_prepareReceive 后，将其返回值缓存到这里；
 * TX 线程读取该字段并据以发送 NEW_SDK_ACK（0x00=就绪，0x01=失败）。
 * 该值仅作为"一次性事件"使用，被 TX 线程消费后清零。 */
extern volatile Uint8 g_new_sdk_prepare_ok; /* 0=尚未请求/已消费；1=成功；2=失败 */

/* SWITCH_SDK_RESULT 发送请求（P0-04）：
 * onApplyResult 回调中置位，TX 线程发送 0xAF 帧后清零。 */
extern volatile Uint8  g_switch_sdk_result_needed;
extern volatile Uint8  g_switch_sdk_count;     /* Data0：切换次数 */
extern volatile Uint8  g_switch_sdk_result;    /* Data1：OtaResult 枚举值 */

/* 发送 SWITCH_SDK_RESULT(0xAF) 帧。供 ota_manager 回调内调用。
 * @param uartFd       UART 文件描述符
 * @param switchCount  切换次数（Data0）
 * @param switchResult OtaResult 枚举值（Data1）
 * @return 0 成功；<0 失败
 */
int SendSwitchSdkResult(int uartFd, Uint8 switchCount, Uint8 switchResult);

#endif

