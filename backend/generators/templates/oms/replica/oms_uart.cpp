#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

/* OMS SDK — 通过 OMS_CAMERA_POSITION_FRONT / OMS_CAMERA_POSITION_BACK 宏选择前排/后排 */
#ifdef OMS_CAMERA_POSITION_FRONT
#include "tx_oms_sdk_front.h"
#else
#include "tx_oms_sdk_back.h"
#endif

#include "oms_app.hpp"
#include "libovt.h"
#include "log.hpp"
#include "ota_manager.h"
#include "oms_uart.h"
#include "oms_protocol_map.hpp"
#include "oms_status.hpp"
#include "oms_uartdrv.h"
#include "mw_algo_version.hpp"
#include "mw_build_version.hpp"

volatile char checkuart = 0;

/* 图像处理线程中分配的 video stream ID（仅 VS5），用于 ovt_vs_set_mirror_flip */
extern int g_vs_id;
volatile int vehicle_speed = 0;           // 全局变量，用于存储车辆速度
volatile int vehicle_gear = 1;            // 全局变量，用于存储车辆档位 (默认 N 档)
volatile int vehicle_turn_light = 0;      // 全局变量，用于存储车辆转向灯状态 (默认关闭)
volatile int vehicle_driver_door_status = 0;   // 全局变量，用于存储主驾驶车门状态 (0=关)
volatile int vehicle_driver_seat_status = 1;   // 全局变量，用于存储主驾驶座位状态 (默认静止)
volatile float vehicle_steer_angle = 0.0f;        // 方向盘转角（弧度）
volatile float vehicle_steer_angle_speed = 0.0f;  // 方向盘转速（弧度/ms）
volatile int vehicle_ldw = 0;       // 车道偏离预警
volatile int vehicle_can_fault = 0; // CAN 故障信息

static int g_uartFd = -1;
#define HEAD 0x02
#define TAIL 0x03

#define VEHICLE_INFO 0x10
#define SHUTDOWN_REQ 0x31
//#define SHUTDOWN_ACK      		0x35
#define PULL_FILE_REQ 0x51
//#define PULL_FILE_ACK     		0x55
#define SET_TIME_REQ 0x61
//#define SET_TIME_ACK      		0x65
//#define WORK_INFO      	  		0xF0
#define READ_SOC_UID 0x71
//#define GET_SOC_UID       		0x75
#define PUSH_ACTIVATE_CODE 0x81
//#define ACTIVATE_CODE_ACK       0x85
#define IMAGE_REQUEST 0x91
#define IMAGE_ACK     0x95
/* 图像传输模式：MCU→SOC 单字节命令 */
#define IMG_CMD_START  0x00  // 请求从 block 0 开始发送
#define IMG_CMD_RETRY  0x55  // 请求重新传输上一个 block
#define IMG_CMD_NEXT   0x88  // 请求传输下一个 block
#define IMG_CMD_STOP   0xAA  // 退出图像传输模式
#define IMG_BLOCK_LAST 0xFFFF // 最后一个 block 的索引值
#define IMG_BLOCK_MULTIPLIER 128 // Image_Block_Size_Res 乘数
#define NEW_SDK_REQUEST 0xA1
//#define NEW_SDK_ACK      		0xA5
#define SWITCH_SDK_REQUEST 0xA8
//#define SWITCH_SDK_RESULT 		0xAF
#define UVC_START_REQ 0xB1
//#define UVC_START_ACK 			0xB2

#define RX_BUF_SIZE 255

Uint8 uart_rx_buf[RX_BUF_SIZE] = {0};
Uint8 rx_uart_index = 0;
Uint8 rx_step = 0;
Uint8 rx_length = 0;
Uint16 rx_timeout = 0;
Uint16 tx_timeout = 0;
Uint16 rx_resettime = 0;
volatile Uint8 g_standby_mode = 0; // 待机模式标志（新协议无此字段，保留兼容）
volatile Uint8 shutdown_requested = 0;       // 标志是否收到关机请求
volatile Uint8 set_time_requested = 0;       // 标志是否收到 SET_TIME_REQ
volatile Uint8 new_sdk_request_received = 0; // 标志是否收到 NEW_SDK_REQUEST
volatile Uint8 read_soc_uid_requested = 0;   // 标志是否收到 READ_SOC_UID
volatile Uint8 set_time_result = 0;          // 时间设置结果

/* 【P0-07 修复】RX 路径 OtaManager_prepareReceive 结果缓存
 *  0 = 空闲 / 已消费（TX 线程读取并清零）
 *  1 = 准备成功（TX 线程发送 NEW_SDK_ACK readyStatus=0x00）
 *  2 = 准备失败（TX 线程发送 NEW_SDK_ACK readyStatus=0x01） */
volatile Uint8 g_new_sdk_prepare_ok = 0;

/* 【P0-04 修复】SWITCH_SDK_RESULT(0xAF) 发送请求缓存
 *  由 onApplyResult 回调置位，TX 线程消费并清零。 */
volatile Uint8 g_switch_sdk_result_needed = 0;
volatile Uint8 g_switch_sdk_count        = 0; /* Data0：切换次数 */
volatile Uint8 g_switch_sdk_result       = 0; /* Data1：OtaResult */
volatile Uint8 uvc_start_requested = 0;      // 标志是否收到 UVC_START_REQ
volatile Uint8 uvc_start_result = 0;         // UVC 启停结果
volatile Uint8 uvc_reboot_requested = 0;     // 标志 UVC 关闭请求需通过重启系统实现

/* ======== 新版 Data[9] 字段全局变量 ======== */
volatile Uint8 g_key_alarm_status = 0;       // 锁车信号
volatile Uint8 g_trunk_door = 0;             // 后备箱门状态
volatile Uint8 g_passenger_seatbelt = 0;     // 副驾安全带状态
volatile Uint8 g_window_open_type = 0;       // 门窗开度类型
/* ======== 新版 Data[10] 字段全局变量 ======== */
volatile Uint8 g_window_open_value = 0;      // 门窗开度值占比

/* ======== 车身信息全局变量（供算法库 CarInfo 使用） ======== */
volatile int   vehicle_rear_left_door_status  = 0;  // 左后车门状态（0=关 1=开）
volatile int   vehicle_rear_right_door_status = 0;  // 右后车门状态（0=关 1=开）
volatile Uint8 vehicle_driver_seatbelt        = 0;  // 主驾安全带（0=未系 1=已系）
/* 车窗开度按门窗开度类型分别维护：0=主驾 1=副驾 2=左后 3=右后 */
volatile Uint8 g_window_drv = 0;                  // 主驾车窗开度（%）
volatile Uint8 g_window_psg = 0;                  // 副驾车窗开度（%）
volatile Uint8 g_window_rl  = 0;                  // 左后车窗开度（%）
volatile Uint8 g_window_rr  = 0;                  // 右后车窗开度（%）
volatile Uint8 g_power_status = 0;                // 电源状态（0=正常 1=下电）
/* ======== 新版 Data[11]~Data[13] 字段全局变量 ======== */
volatile int vehicle_passenger_door_status = 0;       // 副驾车门状态（0=关 1=开），前后排 OMS 共用
#ifdef OMS_CAMERA_POSITION_FRONT
volatile Uint8 g_driver_classification_valid = 0;       // 主驾乘员信息有效性
volatile Uint8 g_driver_classification_status = 0;      // 主驾乘员信息
volatile Uint8 g_passenger_classification_valid = 0;    // 副驾乘员信息有效性
volatile Uint8 g_passenger_classification_status = 0;   // 副驾乘员信息
volatile Uint8 g_dsm_data_type = 0;                     // 座椅调节数据类型
volatile Uint16 g_dsm_data_value = 0;                   // 座椅调节当前数据

/* 乘员分类信息快照：车门关闭时冻结，车门打开时使用实时值 */
volatile Uint8 g_driver_classification_snapshot = 0;     // 主驾乘员关门快照
volatile Uint8 g_passenger_classification_snapshot = 0;  // 副驾乘员关门快照
volatile Uint8 g_driver_door_just_closed = 0;             // 主驾车门刚关闭标志
volatile Uint8 g_passenger_door_just_closed = 0;          // 副驾车门刚关闭标志
#else
volatile Uint8 g_RL_belt = 0;                // 左后安全带状态
volatile Uint8 g_RML_belt = 0;               // 左中后安全带状态
volatile Uint8 g_RMR_belt = 0;               // 右中后安全带状态
volatile Uint8 g_RR_belt = 0;                // 右后安全带状态
volatile Uint8 g_RL_seat_occupancy = 0;      // 左后座位就坐状态
volatile Uint8 g_RML_seat_occupancy = 0;     // 左中后座位就坐状态
volatile Uint8 g_RMR_seat_occupancy = 0;     // 右中后座位就坐状态
volatile Uint8 g_RR_seat_occupancy = 0;      // 右后座位就坐状态
#endif
// 增加激活码 ACK 相关的标志位
volatile Uint8 activate_code_ack_needed =
    0; // 标志是否需要回复 ACTIVATE_CODE_ACK
volatile Uint8 activate_code_ack_index = 0; // 记录需要回复的 Index
// 新增：OTA Block 应答标志位
volatile Uint8 ota_ack_needed = 0;
volatile Uint8 ota_ack_cmd = 0; // 0x88 (VERIFY_OK)或 0x55 (RETRY)
volatile Uint16 ota_ack_index = 0;
// 新增：图像传输请求标志位
volatile Uint8 image_request_received = 0;   // 标志是否收到 IMAGE_REQUEST
volatile Uint8 image_block_size_req = 0;     // Image_Block_Size_Req (Data0 of request)
volatile Uint8 image_index = 0;              // 图像索引（第几张图片）

// 图像传输模式状态变量
volatile Uint8 image_transfer_mode = 0;      // 是否处于图像传输模式
volatile Uint8 image_transfer_cmd = 0;       // MCU 发来的传输命令 (START/RETRY/NEXT/STOP)
struct timeval image_transfer_last_cmd_time; // 最后一次收到命令的时间 (超时检测用)
#define IMG_TRANSFER_TIMEOUT_MS 5000         // 5 秒超时自动退出
Uint8 *image_raw_data = NULL;               // 图像原始数据指针 (指向 FRAME 内存)
Uint32 image_raw_size = 0;                   // 图像原始数据总大小
Uint32 image_block_data_size = 0;            // 每个 Block 的数据大小(= Image_Block_Size_Res * 128)
Uint16 image_total_blocks = 0;              // 总 Block 数量
Uint16 image_current_block = 0;             // 当前待发送的 Block 索引
Uint32 image_remain_size = 0;               // 剩余未发送数据大小
// RETRY 恢复用
Uint16 image_last_block_id = 0;             // 上一次发送的 Block ID
Uint32 image_last_offset = 0;               // 上一次发送的数据偏移
Uint16 image_last_data_len = 0;             // 上一次发送的数据长度
// 保存 FRAME 指针用于释放
FRAME *image_captured_frame = NULL;          // 捕获的帧，在 STOP 时释放

// 增加全局变量存储 Activate Code
#define MAX_ACTIVATE_CODE_LEN 1024
Uint8 global_activate_code[MAX_ACTIVATE_CODE_LEN] = {0};
int global_activate_code_len = 0;
volatile Uint8 activate_code_ready = 0; // 标志激活码是否已完整接收

extern volatile int g_running;
extern OtaManager *manager;
extern OMS_Result g_oms_result;

// 在全局变量区定义互斥量
pthread_mutex_t g_uart_buf_mutex   = PTHREAD_MUTEX_INITIALIZER;
// g_oms_result_mutex 定义在 oms_service.cpp，此处仅通过 oms_uart.h 使用 extern 声明

/**
 * @brief 设置系统时间
 * @param year 年份
 * @param month 月份
 * @param day 日期
 * @param hour 小时
 * @param minute 分钟
 * @param second 秒
 * @return int 返回 0 表示成功，-1 表示失败
 */
int SetSystemTime(int year, int month, int day, int hour, int minute,
                  int second) {
  struct tm timeinfo;
  struct timeval tv;

  // 构造时间结构体
  timeinfo.tm_year = year - 1900; // tm_year 是从 1900 年开始的偏移量
  timeinfo.tm_mon = month - 1; // tm_mon 是从 0 开始的（0 表示 1 月）
  timeinfo.tm_mday = day;
  timeinfo.tm_hour = hour;
  timeinfo.tm_min = minute;
  timeinfo.tm_sec = second;
  timeinfo.tm_isdst = -1; // 自动判断是否为夏令时

  // 转换为 time_t
  time_t rawtime = mktime(&timeinfo);
  if (rawtime == -1) {
    LOG_ERROR("Invalid time provided");
    return -1;
  }

  // 设置系统时间
  tv.tv_sec = rawtime; // 秒
  tv.tv_usec = 0;      // 微秒
  if (settimeofday(&tv, NULL) < 0) {
    perror("settimeofday");
    return -1;
  }

  return 0;
}

/**
 * @brief 执行 UVC 脚本 (/userfs/oms/scripts/S98uvc start / stop)
 * @param action 操作参数："start" 开启 UVC，"stop" 关闭 UVC
 * @return int 返回 0 表示脚本执行成功，返回其他值表示执行失败
 */
static int RunUvcScript(const char *action) {
  char cmd[128];
  snprintf(cmd, sizeof(cmd), "/userfs/oms/scripts/S98uvc %s", action);
  int ret = system(cmd);
  if (ret == -1) {
    LOG_ERROR("Failed to execute UVC %s script: %s", action,
              strerror(errno));
    return -1;
  }
  if (WIFEXITED(ret)) {
    int exit_code = WEXITSTATUS(ret);
    LOG_DEBUG("UVC %s script exited with code %d", action, exit_code);
    return exit_code;
  }
  LOG_ERROR("UVC %s script terminated abnormally (status: %d)", action, ret);
  return -1;
}

// 通过 "tpm -g" 命令读取 SOC 实时温度
// 输出格式：Cnt 0, Temperature is: 48.00
// OMS 协议：factor=1, offset=-60 → stored = round(temp_c) + 60
//
// H4 修复：旧实现只在"成功"路径更新缓存时间戳，一旦板端缺少 tpm 命令
//          （或输出格式变化），s_last_read 永远停在 0，导致本函数被
//          TX 线程以 10Hz 反复调用 popen() —— 即每秒 10 次 fork()+exec()，
//          持续整个运行期；多线程下 fork 还有 malloc arena / elog 锁死锁风险。
//          现改为：
//            - s_last_try 记录"上次尝试"而非"上次成功"，且在 popen 之前更新
//            - 失败后按 BACKOFF_S 退避重试（而不是立即重试）
//            - 连续失败 MAX_FAILS 次判定 tpm 不可用，永久禁用，不再 fork
static int8_t get_soc_temp_byte(void) {
  static int8_t s_cached_byte = 0;
  static time_t s_last_try = 0;   // 上次尝试时间（无论成败）
  static int s_fail_count = 0;    // 连续失败次数
  static bool s_disabled = false; // tpm 不可用，永久禁用

  const int REFRESH_INTERVAL_S = 5; // 正常刷新周期
  const int BACKOFF_S = 60;         // 失败后的退避周期
  const int MAX_FAILS = 3;          // 连续失败达此值即永久禁用

  // 已判定 tpm 不可用：直接返回缓存值，不再 popen/fork
  if (s_disabled) {
    return s_cached_byte;
  }

  time_t now = time(NULL);
  int interval = (s_fail_count > 0) ? BACKOFF_S : REFRESH_INTERVAL_S;
  if (now - s_last_try < interval) {
    return s_cached_byte; // 返回缓存值
  }
  s_last_try = now; // 必须在 popen 之前更新，保证失败也会退避

  FILE *fp = popen("tpm -g", "r");
  if (!fp) {
    LOG_WARN("get_soc_temp_byte: popen(tpm -g) failed");
    if (++s_fail_count >= MAX_FAILS) {
      LOG_WARN("get_soc_temp_byte: tpm unavailable after %d failures, disabled",
               s_fail_count);
      s_disabled = true;
    }
    return s_cached_byte;
  }

  float temp_f = 0.0f;
  int found = 0;
  char line[128];
  while (fgets(line, sizeof(line), fp)) {
    // 匹配 "Temperature is: XX.XX"
    const char *tag = "Temperature is:";
    char *p = strstr(line, tag);
    if (p) {
      if (sscanf(p + strlen(tag), "%f", &temp_f) == 1) {
        found = 1;
        break;
      }
    }
  }
  pclose(fp);

  if (!found) {
    LOG_WARN("get_soc_temp_byte: failed to parse tpm output");
    if (++s_fail_count >= MAX_FAILS) {
      LOG_WARN("get_soc_temp_byte: tpm output unparsable after %d failures, "
               "disabled",
               s_fail_count);
      s_disabled = true;
    }
    return s_cached_byte;
  }

  int stored = (int)(temp_f + 0.5f) + 60; // offset=-60: 实际值 = stored - 60
  if (stored > 127)
    stored = 127;
  if (stored < -128)
    stored = -128;

  s_cached_byte = (int8_t)stored;
  s_fail_count = 0; // 成功：清除连续失败计数，恢复 5s 刷新周期
  return s_cached_byte;
}
#if 1
AVM_ReceiveFrm_U newbuf;
AVM_ReceiveFrm_U oldbuf;
/*====================================================================
函数名称:   BVSUartVerifyChkSum
函数功能:验证校验和是否正确
全局变量:
输入参数:(void *pFrm)
返回结果:成功返回1，失败返回0
修改记录：
====================================================================*/
/*static Uint8 BVSUartVerifyChkSum(void *pFrm) {
  Uint8 bRet = 1; // 默认校验成功
  Uint8 len = 0;  // 数据长度
  Uint8 i = 0;    // 循环变量
  Uint8 sum = 0;  // 校验和

  // 获取数据长度字段（Length）
  len = *((Uint8 *)pFrm + 1);
  // printf("len:%d\n", len);

  // 计算校验和：Length + Code + Data[0] + Data[1] + ... + Data[n-1]
  for (i = 1; i <= len + 2; i++) { // 从 Length 开始，加上 Code 和数据部分
    sum += *((Uint8 *)pFrm + i);
  }

  // 打印调试信息
  // printf("Calculated checksum: %02x, Frame checksum: %02x\n", sum, *((Uint8
  // *)pFrm + len + 3));

  // 比较计算出的校验和与帧中的校验和
  if (sum != *((Uint8 *)pFrm + len + 3)) { // len + 2 是校验和所在位置
    bRet = 0;                              // 校验失败
  }

  return bRet;
}*/
static Uint8 BVSUartVerifyChkSum(void *pFrm) {
  return oms_uart_verify_checksum(pFrm, RX_BUF_SIZE);
}

/* ================================================================
 * MCU 状态推送到 /tmp/oms_status.txt（连续量只进 status）
 * 调用时必须已持有 g_uart_buf_mutex
 * ================================================================ */
static void mcu_push_status(void) {
  OmsStatusSnapshot s;
  memset(&s, 0, sizeof(s));
  s.speed = vehicle_speed;
  s.steer_deg = vehicle_steer_angle;
  s.steer_spd = vehicle_steer_angle_speed;
  s.gear = vehicle_gear;
  s.gear_raw = (int)RX_GEAR_STATUS(newbuf);
  s.turn = vehicle_turn_light;
  s.door_drv = vehicle_driver_door_status;
  s.door_psg = vehicle_passenger_door_status;
  s.door_rl = vehicle_rear_left_door_status;
  s.door_rr = vehicle_rear_right_door_status;
  s.seat = vehicle_driver_seat_status;
  s.belt_drv = (int)vehicle_driver_seatbelt;
  s.belt_psg = (int)g_passenger_seatbelt;
  s.ldw = vehicle_ldw;
  s.can_fault = vehicle_can_fault;
  s.power = (int)g_power_status;
  s.trunk = (int)g_trunk_door;
  s.key_alarm = (int)g_key_alarm_status;
  s.win_drv = (int)g_window_drv;
  s.win_psg = (int)g_window_psg;
  s.win_rl = (int)g_window_rl;
  s.win_rr = (int)g_window_rr;
  s.standby = (int)g_standby_mode;
  s.mirror = (int)RX_MIRROR(newbuf);
  s.flip = (int)RX_FLIP(newbuf);
  s.sdk = (int)RX_SDK_SELECTION(newbuf);
#ifdef OMS_CAMERA_POSITION_FRONT
  s.class_drv = (int)g_driver_classification_status;
  s.class_psg = (int)g_passenger_classification_status;
#else
  s.rl_belt = (int)g_RL_belt;
  s.rml_belt = (int)g_RML_belt;
  s.rmr_belt = (int)g_RMR_belt;
  s.rr_belt = (int)g_RR_belt;
  s.rl_occ = (int)g_RL_seat_occupancy;
  s.rml_occ = (int)g_RML_seat_occupancy;
  s.rmr_occ = (int)g_RMR_seat_occupancy;
  s.rr_occ = (int)g_RR_seat_occupancy;
#endif
  oms_status_update_mcu(&s);
}

/*====================================================================
函数名称:   APP_RX_SYNC_Parse
函数功能:串口数据解析
全局变量:
输入参数:uchar *rCmd, Uint32 rLen
返回结果:无
修改记录：
====================================================================*/
static void APP_RX_SYNC_Parse(uchar *rCmd, Uint32 rLen) {
  Uint8 i = 0;
  Uint8 flag = 0;
  const int do_change = oms_status_mcu_change_enabled();

  // 将对 newbuf/oldbuf 的写操作保护起来
  pthread_mutex_lock(&g_uart_buf_mutex);

  // 上限校验必须前置：原代码置于循环内不仅每次迭代都重复比较，且在 rLen > 16
  // 时直接 return 而未释放 g_uart_buf_mutex，构成 mutex 泄漏与优先级反转风险；
  // 同时后续 Buf 写入以 sizeof(newbuf.Buf) 为上界，超长帧须一律拒绝（P0-02）。
  if (rLen > sizeof(newbuf.Buf)) {
    LOG_ERROR("VEHICLE_INFO len=%u > %zu, dropped", (unsigned)rLen,
              sizeof(newbuf.Buf));
    pthread_mutex_unlock(&g_uart_buf_mutex);
    return;
  }

  // LOG_INFO("Received UART data (len=%d): ", rLen);
  for (i = 0; i < rLen; i++) {
    newbuf.Buf[i] = *(rCmd + i);
    if (newbuf.Buf[i] != oldbuf.Buf[i]) {
      flag = 1;
      if (i != 9 && i != 10 && i != 12 && i != 13) {
        /* 原代码此处有 LOG_INFO 调试输出，当前为静默模式 */
      }
    }
  }

  if (flag == 1) {
    // 判断 SPEED 是否发生变化
    int new_speed = RX_SPEED(newbuf);
    int old_speed = RX_SPEED(oldbuf);

    if (new_speed != old_speed) {
      vehicle_speed = new_speed / 100; // 更新全局变量（连续量仅进 status）
    }
    // 判断方向盘转角
    short new_steer = RX_STEER_ANGLE(newbuf);
    short old_steer = RX_STEER_ANGLE(oldbuf);
    if (new_steer != old_steer) {
      vehicle_steer_angle = (float)new_steer; // 连续量仅进 status
    }
    // 判断方向盘转速
    Uint8 new_steer_spd = RX_STEERING_WHEEL_ROTATION_SPEED(newbuf);
    Uint8 old_steer_spd = RX_STEERING_WHEEL_ROTATION_SPEED(oldbuf);
    if (new_steer_spd != old_steer_spd) {
      vehicle_steer_angle_speed = (float)new_steer_spd; // 连续量仅进 status
    }
    // 判断档位信息
    int new_gear = RX_GEAR_STATUS(newbuf);
    int old_gear = RX_GEAR_STATUS(oldbuf);
    if (new_gear != old_gear) {
      // 档位值：0=倒档 1=N档 2=前进档 3=P档（OMS Front/Back 枚举一致）
      vehicle_gear = (new_gear >= 0 && new_gear <= 3) ? new_gear : 1;
      if (do_change)
        LOG_INFO("[MCU] change gear %d->%d", old_gear, new_gear);
    }
    // 判断转向信息
    int new_turn_light = RX_TURN(newbuf);
    int old_turn_light = RX_TURN(oldbuf);
    if (new_turn_light != old_turn_light) {
      // 转向灯值：0=关闭 1=左转 2=右转 6=双闪（OMS Front/Back 枚举一致）
      switch (new_turn_light) {
      case 0: vehicle_turn_light = 0; break; // 关闭
      case 1: vehicle_turn_light = 1; break; // 左转灯
      case 2: vehicle_turn_light = 2; break; // 右转灯
      case 4: vehicle_turn_light = 6; break; // 双闪→HAZARD=6
      default:
        LOG_WARN("Unknown turn signal value: %d", new_turn_light);
        vehicle_turn_light = 0;
        break;
      }

      if (do_change)
        LOG_INFO("[MCU] change turn %d->%d", old_turn_light, vehicle_turn_light);
    }
    // 判断主驾驶车门状态
    //   左舵车型 (OMS_STEERING_LEFT)  : 主驾对应左前门
    //   右舵车型 (OMS_STEERING_RIGHT) : 主驾对应右前门（默认）
#if defined(OMS_CAMERA_POSITION_FRONT) && defined(OMS_STEERING_LEFT)
    Uint8 new_cardoor = RX_CARDOOR_LEFT_FRONT(newbuf);
    Uint8 old_cardoor = RX_CARDOOR_LEFT_FRONT(oldbuf);
#else
    Uint8 new_cardoor = RX_CARDOOR_RIGHT_FRONT(newbuf);
    Uint8 old_cardoor = RX_CARDOOR_RIGHT_FRONT(oldbuf);
#endif
    if (new_cardoor != old_cardoor) {
      // OMS 车门：0=关闭 1=打开
      Uint8 right_front_door_status = new_cardoor;
#ifdef OMS_CAMERA_POSITION_FRONT
      /* 保存旧值用于检测开→关跳变（必须在 switch 之前） */
      Uint8 prev_driver_door = vehicle_driver_door_status;
#endif
      switch (right_front_door_status) {
      case 0x0: vehicle_driver_door_status = 0; break; // Invalid→关
      case 0x1: vehicle_driver_door_status = 1; break; // Open
      case 0x2: vehicle_driver_door_status = 0; break; // Closed
      default:
        LOG_WARN("Unknown driver door status: %d", right_front_door_status);
        vehicle_driver_door_status = 0;
        break;
      }
#ifdef OMS_CAMERA_POSITION_FRONT
      /* 检测主驾车门由开→关的跳变，标记快照捕获 */
      if (prev_driver_door == 1 && vehicle_driver_door_status == 0) {
        g_driver_door_just_closed = 1;
        LOG_DEBUG("[DoorClosed] driver door just closed, will capture driver classification snapshot");
      }
#endif
      if (do_change)
        LOG_INFO("[MCU] change door_drv %d->%d", old_cardoor, vehicle_driver_door_status);
    }
#ifdef OMS_CAMERA_POSITION_FRONT
    // 判断副驾车门状态
    //   左舵车型 (OMS_STEERING_LEFT)  : 副驾对应右前门
    //   右舵车型 (OMS_STEERING_RIGHT) : 副驾对应左前门（默认）
# if defined(OMS_STEERING_LEFT)
    {
      Uint8 new_left_door = RX_CARDOOR_RIGHT_FRONT(newbuf);
      Uint8 old_left_door = RX_CARDOOR_RIGHT_FRONT(oldbuf);
# else
    {
      Uint8 new_left_door = RX_CARDOOR_LEFT_FRONT(newbuf);
      Uint8 old_left_door = RX_CARDOOR_LEFT_FRONT(oldbuf);
# endif
      if (new_left_door != old_left_door) {
        Uint8 left_front_door_status = new_left_door;
        /* 保存旧值用于检测开→关跳变（必须在 switch 之前） */
        Uint8 prev_psg_door = vehicle_passenger_door_status;
        switch (left_front_door_status) {
        case 0x0: vehicle_passenger_door_status = 0; break; // Invalid→关
        case 0x1: vehicle_passenger_door_status = 1; break; // Open
        case 0x2: vehicle_passenger_door_status = 0; break; // Closed
        default:
          LOG_WARN("Unknown passenger door status: %d", left_front_door_status);
          vehicle_passenger_door_status = 0;
          break;
        }
        /* 检测副驾车门由开→关的跳变，标记快照捕获 */
        if (prev_psg_door == 1 && vehicle_passenger_door_status == 0) {
          g_passenger_door_just_closed = 1;
          LOG_DEBUG("[DoorClosed] passenger door just closed, will capture passenger classification snapshot");
        }
        if (do_change)
          LOG_INFO("[MCU] change door_psg %d->%d", old_left_door,
                   vehicle_passenger_door_status);
      }
    }
#else
    // 后排 OMS：仍需获取副驾车门状态（Data[4]：cardoor_left_front），用于 CarInfo
    {
      Uint8 new_left_door = RX_CARDOOR_LEFT_FRONT(newbuf);
      Uint8 old_left_door = RX_CARDOOR_LEFT_FRONT(oldbuf);
      if (new_left_door != old_left_door) {
        switch (new_left_door) {
        case 0x0: vehicle_passenger_door_status = 0; break;
        case 0x1: vehicle_passenger_door_status = 1; break;
        case 0x2: vehicle_passenger_door_status = 0; break;
        default:
          vehicle_passenger_door_status = 0;
          break;
        }
        if (do_change)
          LOG_INFO("[MCU] change door_psg %d->%d", old_left_door,
                   vehicle_passenger_door_status);
      }
    }
#endif
    // 判断主驾驶座位状态
    Uint8 new_seat_status = RX_DRIVER_SEAT(newbuf);
    Uint8 old_seat_status = RX_DRIVER_SEAT(oldbuf);
    if (new_seat_status != old_seat_status) {
      // 座椅状态值（与 OMS Front DriverSeatStatus 枚举一致）
      switch (new_seat_status) {
      case 0x0: vehicle_driver_seat_status = 0; break; // 无效
      case 0x1: vehicle_driver_seat_status = 1; break; // 静止
      case 0x2: vehicle_driver_seat_status = 2; break; // 电动调节
      case 0x3: vehicle_driver_seat_status = 3; break; // 记忆唤醒
      case 0x4: vehicle_driver_seat_status = 4; break; // 迎宾向前
      case 0x5: vehicle_driver_seat_status = 5; break; // 迎宾后退
      case 0x6: vehicle_driver_seat_status = 6; break; // 防夹
      case 0x7: vehicle_driver_seat_status = 7; break; // 遗留物检测
      case 0x8: vehicle_driver_seat_status = 8; break; // 零重力
      case 0x9: vehicle_driver_seat_status = 9; break; // 零重力退出
      default:
        LOG_WARN("Unknown driver seat status: %d", new_seat_status);
        vehicle_driver_seat_status = 1;
        break;
      }
      if (do_change)
        LOG_INFO("[MCU] change seat %d->%d", old_seat_status,
                 vehicle_driver_seat_status);
    }
    // 判断后车门状态（Data[4]：cardoor_right_rear / cardoor_left_rear）
    {
      Uint8 new_rl_door = RX_CARDOOR_LEFT_REAR(newbuf);
      Uint8 old_rl_door = RX_CARDOOR_LEFT_REAR(oldbuf);
      if (new_rl_door != old_rl_door) {
        // OMS 车门：0=关闭 1=打开
        switch (new_rl_door) {
        case 0x0: vehicle_rear_left_door_status = 0; break;  // Invalid→关
        case 0x1: vehicle_rear_left_door_status = 1; break;  // Open
        case 0x2: vehicle_rear_left_door_status = 0; break;  // Closed
        default:
          LOG_WARN("Unknown rear-left door status: %d", new_rl_door);
          vehicle_rear_left_door_status = 0;
          break;
        }
        if (do_change)
          LOG_INFO("[MCU] change door_rl %d->%d", old_rl_door,
                   vehicle_rear_left_door_status);
      }
      Uint8 new_rr_door = RX_CARDOOR_RIGHT_REAR(newbuf);
      Uint8 old_rr_door = RX_CARDOOR_RIGHT_REAR(oldbuf);
      if (new_rr_door != old_rr_door) {
        switch (new_rr_door) {
        case 0x0: vehicle_rear_right_door_status = 0; break;
        case 0x1: vehicle_rear_right_door_status = 1; break;
        case 0x2: vehicle_rear_right_door_status = 0; break;
        default:
          LOG_WARN("Unknown rear-right door status: %d", new_rr_door);
          vehicle_rear_right_door_status = 0;
          break;
        }
        if (do_change)
          LOG_INFO("[MCU] change door_rr %d->%d", old_rr_door,
                   vehicle_rear_right_door_status);
      }
    }
    // 判断主驾安全带（Data[6]：driver_safety_belt）
    {
      Uint8 new_drv_belt = RX_SAFETY_BELT(newbuf);
      Uint8 old_drv_belt = RX_SAFETY_BELT(oldbuf);
      if (new_drv_belt != old_drv_belt) {
        // OMS 安全带：0=未系 1=已系（其他值归一为 0）
        vehicle_driver_seatbelt = (new_drv_belt ? 1 : 0);
        if (do_change)
          LOG_INFO("[MCU] change belt_drv %d->%d", old_drv_belt,
                   vehicle_driver_seatbelt);
      }
    }
    // 判断 ACC 状态（Data[6]：ACC_status，用于 power_status）
    {
      Uint8 new_acc = RX_ACC_STATUS(newbuf);
      Uint8 old_acc = RX_ACC_STATUS(oldbuf);
      if (new_acc != old_acc) {
        // ACC off (==0) → 下电；ACC on (非0) → 正常
        g_power_status = (new_acc == 0) ? 1 : 0;
        if (do_change)
          LOG_INFO("[MCU] change power %d->%d (acc %d->%d)",
                   (old_acc == 0) ? 1 : 0, g_power_status, old_acc, new_acc);
      }
    }
    // 判断车道偏离预警
    int new_ldw = RX_LDW_STATUS(newbuf);
    int old_ldw = RX_LDW_STATUS(oldbuf);
    if (new_ldw != old_ldw) {
      vehicle_ldw = new_ldw;
      if (do_change)
        LOG_INFO("[MCU] change ldw %d->%d", old_ldw, new_ldw);
    }
    // 判断 CAN 故障
    int new_can_fault = RX_CAN_FAULT(newbuf);
    int old_can_fault = RX_CAN_FAULT(oldbuf);
    if (new_can_fault != old_can_fault) {
      vehicle_can_fault = new_can_fault;
      if (do_change)
        LOG_INFO("[MCU] change can_fault %d->%d", old_can_fault, new_can_fault);
    }
    //判断是否进入待机模式（新协议无此字段，保留兼容不做更新）
    // g_standby_mode 保持为 0，不再从 UART 更新

    /* ======== 新版 Data[9]: 锁车/后备箱/副驾安全带/门窗开度 ======== */
    {
      Uint8 new_key_alarm = RX_KEY_ALARM_STATUS(newbuf);
      Uint8 old_key_alarm = RX_KEY_ALARM_STATUS(oldbuf);
      if (new_key_alarm != old_key_alarm) {
        g_key_alarm_status = new_key_alarm;
        if (do_change)
          LOG_INFO("[MCU] change key_alarm %d->%d", old_key_alarm, new_key_alarm);
      }

      Uint8 new_trunk = RX_TRUNK_DOOR(newbuf);
      Uint8 old_trunk = RX_TRUNK_DOOR(oldbuf);
      if (new_trunk != old_trunk) {
        g_trunk_door = new_trunk;
        if (do_change)
          LOG_INFO("[MCU] change trunk %d->%d", old_trunk, new_trunk);
      }

      Uint8 new_psb = RX_PASSENGER_SEATBELT(newbuf);
      Uint8 old_psb = RX_PASSENGER_SEATBELT(oldbuf);
      if (new_psb != old_psb) {
        g_passenger_seatbelt = new_psb;
        if (do_change)
          LOG_INFO("[MCU] change belt_psg %d->%d", old_psb, new_psb);
      }

      Uint8 new_wo_type = RX_WINDOW_OPEN_TYPE(newbuf);
      Uint8 old_wo_type = RX_WINDOW_OPEN_TYPE(oldbuf);
      if (new_wo_type != old_wo_type) {
        g_window_open_type = new_wo_type;
        // LOG_DEBUG("[WindowOpenType] changed: %d", new_wo_type);
      }
    }
    /* ======== 新版 Data[10]: 门窗开度值 ========
     * MCU 采用 "类型+值" 协议上报车窗开度，每帧同时携带 type 和 value。
     * type=0→主驾, 1→副驾, 2→左后, 3→右后；其他值忽略。
     * 这里将 value 写入对应车窗的全局状态，供 OMS 读取使用。 */
    {
      Uint8 new_wo_type = RX_WINDOW_OPEN_TYPE(newbuf);
      Uint8 new_wo_val  = RX_WINDOW_OPEN_VALUE(newbuf);
      Uint8 old_wo_val  = RX_WINDOW_OPEN_VALUE(oldbuf);
      if (new_wo_val != old_wo_val) {
        g_window_open_value = new_wo_val;
        switch (new_wo_type) {
        case 0: g_window_drv = new_wo_val; break; // 主驾
        case 1: g_window_psg = new_wo_val; break; // 副驾
        case 2: g_window_rl  = new_wo_val; break; // 左后
        case 3: g_window_rr  = new_wo_val; break; // 右后
        default: break; // 未知类型，保留单值缓存即可
        }
        // LOG_DEBUG("[WindowOpen] type=%d value=%d", new_wo_type, new_wo_val);
      }
    }
#ifdef OMS_CAMERA_POSITION_FRONT
    /* ======== 新版 Data[11]: 前排乘员分类信息 ======== */
    {
      Uint8 new_drv_valid = RX_DRIVER_CLASSIFICATION_VALID(newbuf);
      Uint8 old_drv_valid = RX_DRIVER_CLASSIFICATION_VALID(oldbuf);
      if (new_drv_valid != old_drv_valid) {
        g_driver_classification_valid = new_drv_valid;
        if (do_change)
          LOG_INFO("[MCU] change class_drv_valid %d->%d", old_drv_valid,
                   new_drv_valid);
      }

      Uint8 new_drv_status = RX_DRIVER_CLASSIFICATION_STATUS(newbuf);
      Uint8 old_drv_status = RX_DRIVER_CLASSIFICATION_STATUS(oldbuf);
      if (new_drv_status != old_drv_status) {
        g_driver_classification_status = new_drv_status;
        if (do_change)
          LOG_INFO("[MCU] change class_drv %d->%d", old_drv_status,
                   new_drv_status);
      }

      Uint8 new_psg_valid = RX_PASSENGER_CLASSIFICATION_VALID(newbuf);
      Uint8 old_psg_valid = RX_PASSENGER_CLASSIFICATION_VALID(oldbuf);
      if (new_psg_valid != old_psg_valid) {
        g_passenger_classification_valid = new_psg_valid;
        if (do_change)
          LOG_INFO("[MCU] change class_psg_valid %d->%d", old_psg_valid,
                   new_psg_valid);
      }

      Uint8 new_psg_status = RX_PASSENGER_CLASSIFICATION_STATUS(newbuf);
      Uint8 old_psg_status = RX_PASSENGER_CLASSIFICATION_STATUS(oldbuf);
      if (new_psg_status != old_psg_status) {
        g_passenger_classification_status = new_psg_status;
        if (do_change)
          LOG_INFO("[MCU] change class_psg %d->%d", old_psg_status,
                   new_psg_status);
      }
    }
    /* 主驾车门关闭时捕获主驾乘员分类快照 */
    if (g_driver_door_just_closed) {
      g_driver_classification_snapshot = g_driver_classification_status;
      g_driver_door_just_closed = 0;
      LOG_DEBUG("[ClassSnapshot] driver captured: %d",
                g_driver_classification_snapshot);
    }
    /* 副驾车门关闭时捕获副驾乘员分类快照 */
    if (g_passenger_door_just_closed) {
      g_passenger_classification_snapshot = g_passenger_classification_status;
      g_passenger_door_just_closed = 0;
      LOG_DEBUG("[ClassSnapshot] passenger captured: %d",
                g_passenger_classification_snapshot);
    }
    /* ======== 新版 Data[12]~Data[13]: 前排座椅调节数据 ======== */
    {
      Uint8 new_dsm_type = RX_DSM_DATA_TYPE(newbuf);
      Uint8 old_dsm_type = RX_DSM_DATA_TYPE(oldbuf);
      if (new_dsm_type != old_dsm_type) {
        g_dsm_data_type = new_dsm_type;
        //LOG_DEBUG("[DsmDataType] changed: %d", new_dsm_type);
      }

      Uint16 new_dsm_val = RX_DSM_DATA_VALUE(newbuf);
      Uint16 old_dsm_val = RX_DSM_DATA_VALUE(oldbuf);
      if (new_dsm_val != old_dsm_val) {
        g_dsm_data_value = new_dsm_val;
        // LOG_DEBUG("[DsmDataValue] changed: %d (type=%d)", new_dsm_val,
        //           new_dsm_type);
      }
    }
#else
    /* ======== 新版 Data[11]: 后排安全带及座位就坐状态 ======== */
    {
      Uint8 new_rl_belt = RX_RL_BELT(newbuf);
      if (new_rl_belt != RX_RL_BELT(oldbuf)) {
        g_RL_belt = new_rl_belt;
        if (do_change)
          LOG_INFO("[MCU] change RL_belt %d->%d", RX_RL_BELT(oldbuf), new_rl_belt);
      }
      Uint8 new_rml_belt = RX_RML_BELT(newbuf);
      if (new_rml_belt != RX_RML_BELT(oldbuf)) {
        g_RML_belt = new_rml_belt;
        if (do_change)
          LOG_INFO("[MCU] change RML_belt %d->%d", RX_RML_BELT(oldbuf), new_rml_belt);
      }
      Uint8 new_rmr_belt = RX_RMR_BELT(newbuf);
      if (new_rmr_belt != RX_RMR_BELT(oldbuf)) {
        g_RMR_belt = new_rmr_belt;
        if (do_change)
          LOG_INFO("[MCU] change RMR_belt %d->%d", RX_RMR_BELT(oldbuf), new_rmr_belt);
      }
      Uint8 new_rr_belt = RX_RR_BELT(newbuf);
      if (new_rr_belt != RX_RR_BELT(oldbuf)) {
        g_RR_belt = new_rr_belt;
        if (do_change)
          LOG_INFO("[MCU] change RR_belt %d->%d", RX_RR_BELT(oldbuf), new_rr_belt);
      }
      Uint8 new_rl_seat = RX_RL_SEAT_OCCUPANCY(newbuf);
      if (new_rl_seat != RX_RL_SEAT_OCCUPANCY(oldbuf)) {
        g_RL_seat_occupancy = new_rl_seat;
        if (do_change)
          LOG_INFO("[MCU] change RL_occ %d->%d", RX_RL_SEAT_OCCUPANCY(oldbuf),
                   new_rl_seat);
      }
      Uint8 new_rml_seat = RX_RML_SEAT_OCCUPANCY(newbuf);
      if (new_rml_seat != RX_RML_SEAT_OCCUPANCY(oldbuf)) {
        g_RML_seat_occupancy = new_rml_seat;
        if (do_change)
          LOG_INFO("[MCU] change RML_occ %d->%d", RX_RML_SEAT_OCCUPANCY(oldbuf),
                   new_rml_seat);
      }
      Uint8 new_rmr_seat = RX_RMR_SEAT_OCCUPANCY(newbuf);
      if (new_rmr_seat != RX_RMR_SEAT_OCCUPANCY(oldbuf)) {
        g_RMR_seat_occupancy = new_rmr_seat;
        if (do_change)
          LOG_INFO("[MCU] change RMR_occ %d->%d", RX_RMR_SEAT_OCCUPANCY(oldbuf),
                   new_rmr_seat);
      }
      Uint8 new_rr_seat = RX_RR_SEAT_OCCUPANCY(newbuf);
      if (new_rr_seat != RX_RR_SEAT_OCCUPANCY(oldbuf)) {
        g_RR_seat_occupancy = new_rr_seat;
        if (do_change)
          LOG_INFO("[MCU] change RR_occ %d->%d", RX_RR_SEAT_OCCUPANCY(oldbuf),
                   new_rr_seat);
      }
    }
#endif
    // 判断镜像/翻转是否发生变化
    Uint8 new_mirror = RX_MIRROR(newbuf);
    Uint8 new_flip = RX_FLIP(newbuf);
    Uint8 old_mirror = RX_MIRROR(oldbuf);
    Uint8 old_flip = RX_FLIP(oldbuf);
    if (new_mirror != old_mirror || new_flip != old_flip) {
      if (do_change)
        LOG_INFO("[MCU] change mirror %u->%u flip %u->%u", old_mirror,
                 new_mirror, old_flip, new_flip);
      // M1 修复（方案 B）：本平台不支持动态镜像/翻转，故不调用
      //   ovt_vs_set_mirror_flip()。日志必须如实说明"收到但未生效"，
      //   不能写成 "Set mirror_flip=..." 这种暗示已应用的措辞；
      //   对应的 WORK_INFO flipStatus/mirrorStatus 也恒回 0（见 SendWorkInfo）。
      //   若将来启用该功能，需同步改为方案 A：真正调用 + 回显实际生效值
      //   （参数编码 bit0=mirror / bit1=flip，与 libovt/include/media/vs.h
      //    的 ovt_vs_set_mirror_flip 一致，不再本地计算以免产生未使用变量）。
      LOG_WARN("[MCU] mirror/flip command received but NOT applied "
               "(mirror=%u flip=%u vs_id=%d): not supported on this platform",
               new_mirror, new_flip, g_vs_id);
    }

    // M5 修复：原实现逐字段手抄 40+ 行（oldbuf.data.XXX = newbuf.data.XXX）。
    //          AVM_ReceiveFrm_S 新增字段时编译器不会报错，会静默丢失变化检测
    //          → 该信号永远不触发更新；前后排还分 #ifdef 两支，维护易漏改一支。
    //          AVM_ReceiveFrm_U 是 union{uchar Buf[16]; AVM_ReceiveFrm_S data;}，
    //          整体赋值即复制全部 16 字节（Data[0]~Data[15]），比逐字段复制更
    //          完整（覆盖未命名字段），新增字段自动生效，前后排无需再分分支。
    oldbuf = newbuf;
  }

  /* 连续量 + 离散量统一刷新 status（与是否变化无关，保证 age_ms） */
  mcu_push_status();

  pthread_mutex_unlock(&g_uart_buf_mutex);
}

/*====================================================================
函数名称:   sdUartParseFrame_gd
函数功能:串口数据解析
全局变量:
输入参数:(void *pFrame)
返回结果:无
修改记录：
====================================================================*/
Uint32 sdUartParseFrame_gd(void *pFrame) {
  Uint32 nRet = 0;
  Uint8 cmd;
  // Uint32 anlge;
  // Uint8 data[2];
  // int i = 0;
  // static struct tm last_uart_time = {1, 1, 1, 1};
  do {
    // LOG_D("sdUartParseFrame_gd\n");

    // === 前置：帧长上限校验 ===
    // 必须在 BVSUartVerifyChkSum 之前完成。原因：
    //   1. P0-08：状态机 rx_length=dat+1 在 dat=0xFF 时回绕为 0，会绕过 Data 直接
    //      匹配 TAIL，构成"2 字节假帧"进入 BVSUartVerifyChkSum；
    //   2. P0-01：BVSUartVerifyChkSum 内部循环变量为 Uint8，当 len >= 253 时
    //      i <= len+2 恒真死循环；
    //   3. P0-08：合法帧长上限 Length(255)+4=259 > RX_BUF_SIZE(255) 越界。
    // 在此统一拦下 frame_len > 251 的帧，是三条缺陷的单一收敛点。
    Uint16 frame_len = (Uint16)*((unsigned char *)pFrame + 1);
    if (frame_len > (Uint16)(RX_BUF_SIZE - 4)) {
      LOG_ERROR("UART frame length %u exceeds RX_BUF_SIZE-4 (%d), dropped",
                (unsigned)frame_len, RX_BUF_SIZE - 4);
      break;
    }

    if (!BVSUartVerifyChkSum(pFrame)) {
      LOG_WARN("UART checksum error, cmd=0x%02X", *((char *)pFrame + 2));
      break;
    }
    cmd = *((char *)pFrame + 2);
    // LOG_INFO("cmd ====== %x\n",cmd);

    unsigned char *pdata = (unsigned char *)((char *)pFrame + 3);
    // 注：原此处有 `Uint16 total_len = frame_len + 4;`（完整帧长），仅被下方
    //     已注释的调试 printf 使用，故随该变量一并去除，避免出现未使用变量。
    //     若日后恢复该打印，用 (frame_len + 4) 即可复原。

    // ====== 打印完整 MCU 原始帧 ======
    // printf("[MCU_FRAME] total=%u len=%u cmd=0x%02X | RAW: ", frame_len + 4, frame_len, cmd);
    // for (unsigned char i = 0; i < total_len; i++) {
    //     printf("%02X ", *((unsigned char *)pFrame + i));
    // }
    // printf("| DATA: ");
    // for (unsigned char i = 0; i < frame_len; i++) {
    //     printf("%02X ", pdata[i]);
    // }
    // printf("\n");

    switch (cmd) {
    case VEHICLE_INFO: {
      // LOG_D("cmd ====== %x\n",cmd);
      checkuart = VEHICLE_INFO;
      // 复用顶部已校验的 frame_len（Uint16，已 <= RX_BUF_SIZE-4），
      // 避免再次按 signed char 读取并绕过入口上限校验。
      APP_RX_SYNC_Parse(((uchar *)pFrame + 3), (Uint32)frame_len);
      break;
    }
    case SHUTDOWN_REQ: {
      LOG_INFO("SHUTDOWN_REQ received(Delay: %02x %02x seconds)",
               *((char *)pFrame + 3), *((char *)pFrame + 4));
      shutdown_requested = 1; // 设置关机请求标志
      break;
    }
    case PULL_FILE_REQ:
      LOG_DEBUG("PULL_FILE_REQ received, file name: %s", (char *)pFrame + 3);
      break;
    case SET_TIME_REQ: {
      LOG_INFO("SET_TIME_REQ received, time: %02x/%02x/%02x %02x:%02x:%02x",
               *((char *)pFrame + 3),  // 年
               *((char *)pFrame + 4),  // 月
               *((char *)pFrame + 5),  // 日
               *((char *)pFrame + 6),  // 时
               *((char *)pFrame + 7),  // 分
               *((char *)pFrame + 8)); // 秒

      // 提取时间数据
      int year = *((char *)pFrame + 3) + 2000; // 假设年份是 2000 年之后
      int month = *((char *)pFrame + 4);
      int day = *((char *)pFrame + 5);
      int hour = *((char *)pFrame + 6);
      int minute = *((char *)pFrame + 7);
      int second = *((char *)pFrame + 8);

      // 设置系统时间
      if (SetSystemTime(year, month, day, hour, minute, second) == 0) {
        LOG_DEBUG("System time set successfully");
        set_time_result = 0x00; // 成功
      } else {
        LOG_ERROR("Failed to set system time");
        set_time_result = 0x01; // 失败
      }

      // 设置标志，通知 sdThreadUartTx
      set_time_requested = 1;
      break;
    }
    case UVC_START_REQ: {
      // 帧结构：code=0xB1, length=0x01, Data0:
      //   Data0 == 0  请求关闭 UVC：S98uvc stop 无法正常关闭，直接 reboot 整个系统
      //   Data0 != 0  请求开启 UVC（执行 /userfs/oms/scripts/S98uvc start，默认发 1）
      Uint8 uvc_cmd = *((unsigned char *)pFrame + 3); // Data0
      LOG_INFO("UVC_START_REQ received, Data0: 0x%02X", uvc_cmd);

      if (uvc_cmd == 0) {
        // 关闭 UVC：直接重启整个系统来关闭 UVC
        LOG_INFO("UVC stop requested, system will reboot to close UVC...");
        // 先回复 ACK（0x00 = 关闭操作成功），确保 MCU 收到后再重启
        uvc_start_result = 0x00;
        uvc_start_requested = 1;
        // 标记需要重启系统：由 TX 线程发出 ACK 后停止所有线程，
        // 主线程在释放所有资源（DMS_Deinit）后执行 reboot
        uvc_reboot_requested = 1;
      } else {
        // 开启 UVC
        if (RunUvcScript("start") == 0) {
          LOG_DEBUG("UVC start script executed successfully");
          uvc_start_result = 0x01; // 开启成功
        } else {
          LOG_ERROR("Failed to execute UVC start script");
          uvc_start_result = 0x03; // 开启失败
        }
        // 设置标志，通知 sdThreadUartTx 发送 ACK
        uvc_start_requested = 1;
      }
      break;
    }
    case READ_SOC_UID:
      LOG_DEBUG("READ_SOC_UID received");
      read_soc_uid_requested = 1; // 设置标志，通知 sdThreadUartTx
      break;
    case PUSH_ACTIVATE_CODE: {
      // 帧结构：[HEAD][Length=frame_len][Cmd=0x05][index][Data[0..frame_len-2]][ChkSum]
      // Data 至少 1 字节（index）；chunk_len = frame_len - 1 为待追加的数据字节数。
      // 使用无符号运算与显式下限校验，避免 Length=0 时整数下溢为 size_t 后触发巨量 memcpy。
      if (frame_len < 1) {
        LOG_ERROR("PUSH_ACTIVATE_CODE bad length 0, dropped");
        break;
      }
      Uint8 index = *((unsigned char *)pFrame + 3);
      LOG_DEBUG("PUSH_ACTIVATE_CODE chunk start, index: 0x%02x", index);

      // 无符号减法（frame_len 已 >= 1，结果安全）
      Uint32 chunk_len = (Uint32)frame_len - 1u;
      Uint8 *chunk_data = (Uint8 *)pFrame + 4; // 数据的起始位置

      // 如果是第0块，清空之前缓存的数据
      if (index == 0x00) {
        global_activate_code_len = 0;
        memset(global_activate_code, 0, sizeof(global_activate_code));
      }

      // 防止越界：使用 "<=" 允许恰好写满；仅在有数据时执行 memcpy
      if (chunk_len > 0 &&
          (Uint32)global_activate_code_len + chunk_len <=
              (Uint32)MAX_ACTIVATE_CODE_LEN) {
        memcpy(&global_activate_code[global_activate_code_len], chunk_data,
               chunk_len);
        global_activate_code_len += (int)chunk_len;
      } else if (chunk_len > 0) {
        LOG_ERROR("Activate code buffer overflow! (have=%d, add=%zu, max=%d)",
                  global_activate_code_len, (size_t)chunk_len,
                  MAX_ACTIVATE_CODE_LEN);
      }

      // 如果 index 为 0xFF，表示接收完成
      if (index == 0xFF) {
        LOG_INFO("PUSH_ACTIVATE_CODE received completely, total length: %d",
                 global_activate_code_len);
        // 你可以在这里设置一个标志位，通知其他线程已经成功获取到完整的 Activate
        // Code
        activate_code_ready = 1; // 设置激活码接收完成标志

        // 直接保存激活码到
        // /userfs/dms/activate/activate_code.txt（若不存在则创建）
        const char *act_path = "/userfs/oms/activate/activate_code.txt";
        FILE *f = fopen(act_path, "wb");
        if (f) {
          size_t wrote =
              fwrite(global_activate_code, 1, global_activate_code_len, f);
          fflush(f);
#ifdef __linux__
          fsync(fileno(f));
#endif
          fclose(f);
          chmod(act_path, 0644);
          LOG_INFO("Saved activate code to %s (len=%d, wrote=%zu)", act_path,
                   global_activate_code_len, wrote);
        } else {
          LOG_ERROR("fopen %s failed: %s", act_path, strerror(errno));
          // 兜底：尝试使用 open/write 创建文件
          int fd = open(act_path, O_CREAT | O_WRONLY, 0644);
          if (fd >= 0) {
            ssize_t w =
                write(fd, global_activate_code, global_activate_code_len);
            if (w >= 0) {
              fsync(fd);
              LOG_INFO("Saved activate code via open/write to %s (len=%d, "
                       "wrote=%zd)",
                       act_path, global_activate_code_len, w);
            } else {
              LOG_ERROR("write %s failed: %s", act_path, strerror(errno));
            }
            close(fd);
          } else {
            LOG_ERROR("open %s failed: %s", act_path, strerror(errno));
          }
        }
      } else {
        LOG_DEBUG("PUSH_ACTIVATE_CODE chunk received, index: 0x%02x, len: %d",
                  index, chunk_len);
      }

      // 设置标志位，通知 sdThreadUartTx 进行回复
      activate_code_ack_index = index;
      activate_code_ack_needed = 1;
      break;
    }
    case IMAGE_REQUEST:
      LOG_DEBUG("IMAGE_REQUEST received, Block_Size_Req=0x%02X", pdata[0]);
      image_block_size_req = pdata[0];       // 保存块大小请求
      image_request_received = 1;            // 通知 sdThreadUartTx 回复
      break;
    case NEW_SDK_REQUEST:
      LOG_INFO("NEW_SDK_REQUEST received, blockSize=%u, totalSize=%u", pdata[0],
               (pdata[1] << 24) | (pdata[2] << 16) | (pdata[3] << 8) |
                   pdata[4]);
      LOG_DEBUG("NEW_SDK_REQUEST raw: %02x %02x %02x %02x %02x", pdata[0],
                pdata[1], pdata[2], pdata[3], pdata[4]);
      /* 【P0-07 修复】保留 prepareReceive 调用，但记录返回值。
       * 状态机不再被 TX 线程强制覆盖；readyStatus 由返回值决定。 */
      if (OtaManager_prepareReceive(
              manager, pdata[0],
              (pdata[1] << 24) | (pdata[2] << 16) | (pdata[3] << 8) |
                  pdata[4])) {
        g_new_sdk_prepare_ok = 1; /* 成功：TX 线程发 0x00=就绪 */
      } else {
        LOG_WARN("NEW_SDK_REQUEST: OtaManager_prepareReceive failed");
        g_new_sdk_prepare_ok = 2; /* 失败：TX 线程发 0x01=准备失败 */
      }
      new_sdk_request_received = 1; // 设置标志，通知 sdThreadUartTx
      break;
    case SWITCH_SDK_REQUEST:
      LOG_DEBUG("SWITCH_SDK_REQUEST received, SDK selection: 0x%02x",
                *((char *)pFrame + 3));
      break;
    default:
      LOG_WARN("Unknown UART command: 0x%02X", cmd);
      break;
    }
  } while (0);
  return (nRet);
}

/*====================================================================
函数名称:   sdGetUartFrame_gd
函数功能:按照协议获取串口数据
全局变量:
输入参数:(int fd)
返回结果:无
修改记录：
====================================================================*/
void *sdGetUartFrame_gd(int fd) {
  char dat = 0;
  Uint8 bUFrmValid = 0;

  do {
    if (1) {
      int recvd = UART_Recv(fd, &dat, 1);
      // H2: 检查 UART_Recv 返回值
      //   recvd > 0：成功读到一个字节，继续走状态机
      //   recvd == 0：超时本轮无数据，不要用上一次的 dat 推进状态机
      //   recvd < 0：select/read 出错，本轮直接退出
      if (recvd <= 0) {
        break;
      }
      // printf("data:%02x\n", dat);
      if (rx_step == 0) {
        if (dat == HEAD) {
          rx_step = 1;
          rx_uart_index = 0;
          rx_timeout = 20;
          uart_rx_buf[rx_uart_index++] = dat;
        }
      } else {
        uart_rx_buf[rx_uart_index++] = dat;
        if (rx_uart_index >= RX_BUF_SIZE) {
          rx_step = 0;
          rx_uart_index = 0;
        }

        if (rx_step == 1) {
          rx_step = 2;
          rx_length = dat + 1;
          // printf("length:%d\n", rx_length);
        } else if (rx_step == 2) {
          rx_step = 3;
        } else if (rx_step == 3) {
          // printf("rx_step: %d, dat: %02x, rx_length: %d, rx_uart_index:
          // %d\n", rx_step, dat, rx_length, rx_uart_index);
          if (!rx_length--) {
            if (dat == TAIL) {
              // AppTask_SendCmdFromISR(CMD_GET_REMOCON, TASK_MONITOR,
              // TASK_MONITOR, 0, uart_rx_buf+1, rx_uart_index-2);
              bUFrmValid = 1;
              rx_step = 0;
              rx_uart_index = 0;
#if 0
              {
                  Uint8 i = 0;

                  printf("data:\n");
                  for (i = 0; i < uart_rx_buf[1]+5; i++)
                  {
                      printf("%02x ", uart_rx_buf[i]);
                  }
                  printf("\n");
              }
#endif
            } else {
              rx_step = 0;
              rx_uart_index = 0;
            }
          }
        } else {
          rx_step = 0;
          rx_uart_index = 0;
        }
      }
    }
  } while (0);

  if (bUFrmValid)
    return ((void *)uart_rx_buf);
  return 0;
}
#endif

/*====================================================================
函数名称:   BVSUartMakeChkSum
函数功能:计算校验码
全局变量:
输入参数:(void *pFrm)
返回结果:无
修改记录：
====================================================================*/
/*static Uint8 BVSUartMakeChkSum(Uint8 *pFrm)
{
        int i;
        int sum = 0;

        for(i = 1; i < *(pFrm + 1)+2; i++)
        {
                //UF_CHKSUM(pFrm) += UF_ELEM(pFrm, i);
                sum += *(pFrm+i);
        }
        //return (sum ^= 0xff);
        return sum;
}*/
static Uint8 BVSUartMakeChkSum(Uint8 *pFrm) {
  int i;
  Uint8 sum = 0;

  // 加上 Length 和 Code
  sum += *(pFrm + 1); // Length (data[1])
  sum += *(pFrm + 2); // Code (data[2])

  // 加上 Data[0] 到 Data[n-1]
  for (i = 3; i < *(pFrm + 1) + 3; i++) {
    sum += *(pFrm + i);
  }

  return sum;
}

// 解析编译日期 __DATE__（格式 "Mmm DD YYYY"），返回
// year_offset(=year-2000)、month、day
static void GetCompileDateYMD(uint8_t *year_offset, uint8_t *month,
                              uint8_t *day) {
  const char *cd = __DATE__; // e.g. "Apr 18 2026"
  char mon[4] = {0};
  int d = 1, y = 2000;
  if (sscanf(cd, "%3s %d %d", mon, &d, &y) != 3) {
    d = 1;
    y = 2000;
    memcpy(mon, "Jan", 3);
  }
  int m = 1;
  if (strncmp(mon, "Jan", 3) == 0)
    m = 1;
  else if (strncmp(mon, "Feb", 3) == 0)
    m = 2;
  else if (strncmp(mon, "Mar", 3) == 0)
    m = 3;
  else if (strncmp(mon, "Apr", 3) == 0)
    m = 4;
  else if (strncmp(mon, "May", 3) == 0)
    m = 5;
  else if (strncmp(mon, "Jun", 3) == 0)
    m = 6;
  else if (strncmp(mon, "Jul", 3) == 0)
    m = 7;
  else if (strncmp(mon, "Aug", 3) == 0)
    m = 8;
  else if (strncmp(mon, "Sep", 3) == 0)
    m = 9;
  else if (strncmp(mon, "Oct", 3) == 0)
    m = 10;
  else if (strncmp(mon, "Nov", 3) == 0)
    m = 11;
  else if (strncmp(mon, "Dec", 3) == 0)
    m = 12;

  int y_off = y - 2000;
  if (y_off < 0)
    y_off = 0;
  if (y_off > 255)
    y_off = 255;

  if (year_offset)
    *year_offset = (uint8_t)y_off;
  if (month)
    *month = (uint8_t)m;
  if (day)
    *day = (uint8_t)d;
}
/**
 * @brief 发送 SOC 版本信息
 * @param uartFd 串口文件描述符
 * @return int 返回 1 表示继续发送，返回 0 表示停止发送
 */
// 形参名省略：本函数固定使用全局 g_uartFd 发送，入口参数未被使用，
// 保留形参名会触发 -Wunused-parameter（M9 死参数）。
int sendSocVersionInfo(int) {
  // static Uint8 socVersionData[6] = {0x2E, 0x92, 0x02, 0x00, 0x00, 0x00}; //
  // SOC 版本信息数据
  static struct timeval lastSendTime = {0, 0}; // 上次发送时间
  struct timeval currentTime;

  // 获取当前时间
  gettimeofday(&currentTime, NULL);

  // 计算时间差（毫秒）
  long elapsedTime = (currentTime.tv_sec - lastSendTime.tv_sec) * 1000 +
                     (currentTime.tv_usec - lastSendTime.tv_usec) / 1000;

  // 每隔 100ms 发送一次
  if (elapsedTime >= 100) {
    Uint8 data[VERSION_INFO_FRAME_SIZE];

    /* 帧序：Head -> Length -> Code -> Data[0..17] -> Sum -> Trail */
    data[0] = UART_FRAME_HEAD;
    data[1] = VERSION_INFO_DATA_LEN; /* 0x12 = 18 字节 Data */
    data[2] = UART_CMD_VERSION_INFO;

    /* Data[0-1] APP / Data[6-7] ISP / Data[12-13] ALGO(SDK)
     * UINT16 = major*10000 + minor*100 + patch（0x2710 = V1.00.00）
     * 宏定义见 mw_build_version.hpp（正式构建由 build_common -DMW_* 注入） */
    {
      const Uint16 app_u16 = (Uint16)MW_APP_VERSION_U16;
      data[3] = (Uint8)((app_u16 >> 8) & 0xFF);
      data[4] = (Uint8)(app_u16 & 0xFF);
    }
    uint8_t year_off = 0, mon = 0, day = 0;
    GetCompileDateYMD(&year_off, &mon, &day);
    /* Data[2-5] APP Release Year/Month/Day/number */
    data[5] = year_off;
    data[6] = mon;
    data[7] = day;
    data[8] = (Uint8)(((unsigned)MW_APP_VERSION_PATCH) & 0xFF);

    /* Data[6-7] ISP Version UINT16；Data[8-11] ISP Release */
    {
      const Uint16 isp_u16 = (Uint16)MW_ISP_VERSION_U16;
      data[9] = (Uint8)((isp_u16 >> 8) & 0xFF);
      data[10] = (Uint8)(isp_u16 & 0xFF);
    }
    data[11] = year_off;
    data[12] = mon;
    data[13] = day;
    data[14] = 0x01;

    /* Data[12-13] 算法/SDK Version UINT16；优先运行时 GetVersion */
    {
      const Uint16 algo_u16 = (Uint16)mw_algo_version_u16();
      data[15] = (Uint8)((algo_u16 >> 8) & 0xFF);
      data[16] = (Uint8)(algo_u16 & 0xFF);
    }
    data[17] = year_off;
    data[18] = mon;
    data[19] = day;
    data[20] = 0x01;

    data[21] = BVSUartMakeChkSum(data);
    data[22] = UART_FRAME_TAIL;
    UART_Send(g_uartFd, (char *)data, VERSION_INFO_FRAME_SIZE);

    // LOG_INFO("SEND SOC Version:%02x %02x %02x %02x %02x \n", data[0],
    // data[1], data[2], data[3], data[4]);
    /*for (int i = 0; i < 23; i++) {
printf("%02X ", data[i]);
}
    printf("\n");
LOG_INFO("SOC Version Info Sent");*/

    // 更新上次发送时间
    lastSendTime = currentTime;
  }

  return 1; // 继续发送
}

/**
 * @brief 发送关机确认 (SHUTDOWN_ACK) 数据帧
 * @param uartFd 串口文件描述符
 * @return int 返回 0 表示发送成功，返回 -1 表示发送失败
 */
// 形参名省略：本函数固定使用全局 g_uartFd 发送，入口参数未被使用。
int SendShutdownAck(int) {
  Uint8 shutdown_ack_data[5];

  // 构造关机确认数据帧
  shutdown_ack_data[0] = HEAD; // 帧头
  shutdown_ack_data[1] = 0x00; //数据长度
  shutdown_ack_data[2] = 0x35; // 关机确认命令
  shutdown_ack_data[3] = BVSUartMakeChkSum(shutdown_ack_data); // 校验和
  shutdown_ack_data[4] = TAIL;                                 // 帧尾

  UART_Send(g_uartFd, (char *)shutdown_ack_data, 5);

  return 1; // 发送成功
}

/**
 * @brief 发送设置 SOC 时间确认 (SET_TIME_ACK) 数据帧
 * @param uartFd 串口文件描述符
 * @param result 时间设置结果 (0x00: 成功, 0x01~0xFF: 失败)
 * @return int 返回 0 表示发送成功，返回 -1 表示发送失败
 */
int SendSetTimeAck(int uartFd, Uint8 result) {
  Uint8 set_time_ack_data[6];

  // 构造时间设置确认数据帧
  set_time_ack_data[0] = HEAD;   // 帧头
  set_time_ack_data[1] = 0x01;   // 数据长度
  set_time_ack_data[2] = 0x65;   // 命令 (SET_TIME_ACK)
  set_time_ack_data[3] = result; // 时间设置结果
  set_time_ack_data[4] = BVSUartMakeChkSum(set_time_ack_data); // 校验和
  set_time_ack_data[5] = TAIL;                                 // 帧尾

  // 发送数据帧
  if (UART_Send(uartFd, (char *)set_time_ack_data, sizeof(set_time_ack_data)) <
      0) {
    LOG_ERROR("Failed to send SET_TIME_ACK");
    return -1;
  }

  LOG_DEBUG("SET_TIME_ACK sent, result: 0x%02X", result);
  return 0;
}

/**
 * @brief 发送 UVC 启停确认 (UVC_START_ACK) 数据帧
 * @param uartFd 串口文件描述符
 * @param result UVC 启停结果 (0x00: 关闭成功, 0x01: 开启成功, 0x02: 关闭失败, 0x03: 开启失败)
 * @return int 返回 0 表示发送成功，返回 -1 表示发送失败
 */
int SendUvcStartAck(int uartFd, Uint8 result) {
  Uint8 uvc_start_ack_data[6];

  // 构造 UVC 启停确认数据帧
  uvc_start_ack_data[0] = HEAD;   // 帧头
  uvc_start_ack_data[1] = 0x01;   // 数据长度
  uvc_start_ack_data[2] = 0xB2;   // 命令 (UVC_START_ACK)
  uvc_start_ack_data[3] = result; // UVC 启停结果
  uvc_start_ack_data[4] = BVSUartMakeChkSum(uvc_start_ack_data); // 校验和
  uvc_start_ack_data[5] = TAIL;                                 // 帧尾

  // 发送数据帧
  if (UART_Send(uartFd, (char *)uvc_start_ack_data,
                sizeof(uvc_start_ack_data)) < 0) {
    LOG_ERROR("Failed to send UVC_START_ACK");
    return -1;
  }

  LOG_DEBUG("UVC_START_ACK sent, result: 0x%02X", result);
  return 0;
}

/* 将 WORK_INFO 载荷按协议打包为 DATA[0]~DATA[5]（避免位域结构体布局差异） */
static void workinfo_pack_data(const WorkInfoFrame *f,
                               Uint8 out[WORK_INFO_DATA_LEN]) {
  out[0] = (Uint8)((f->data0.socTimeSync & 0x1) << 7) |
           (Uint8)((OMS_MCU_TARGET_TYPE & 0x7) << 4) |
           (Uint8)(f->data0.dmsSelfCheck & 0xF);
  out[1] = (Uint8)f->data1.soc_temp;
  out[2] = (Uint8)((f->data2.sensorStreamReceiveStatus & 0x1) << 7) |
           (Uint8)((f->data2.sensorImageEmptyStatus & 0x1) << 6) |
           (Uint8)((f->data2.sensorSelfCheckStatus & 0x1) << 5) |
           (Uint8)((f->data2.dmsControllerInitStatus & 0x1) << 4) |
           (Uint8)((f->data2.ispInitStatus & 0x1) << 3) |
           (Uint8)((f->data2.flipStatus & 0x1) << 2) |
           (Uint8)((f->data2.mirrorStatus & 0x1) << 1) |
           (Uint8)(f->data2.reserved & 0x1);
#ifdef OMS_CAMERA_POSITION_FRONT
  out[3] = (Uint8)((f->data3.children_exist & 0x1) << 7) |
           (Uint8)((f->data3.drv_presence & 0x1) << 6) |
           (Uint8)((f->data3.driver_seatbelt & 0x3) << 4) |
           (Uint8)((f->data3.drv_occupant_size & 0x3) << 2) |
           (Uint8)(f->data3.oms1_adult_num & 0x3);

  out[4] = (Uint8)((f->data4.pasnger_presence & 0x1) << 7) |
           (Uint8)((f->data4.pasnger_pose_risk & 0x7) << 4) |
           (Uint8)((f->data4.pasnger_occupant_size & 0x3) << 2) |
           (Uint8)(f->data4.oms1_child_num & 0x3);
#else
  out[3] = (Uint8)((f->data3.children_exist & 0x1) << 7) |
           (Uint8)((f->data3.reserved & 0x1) << 6) |
           (Uint8)((f->data3.oms23_cpd_switch_status & 0x1) << 5) |
           (Uint8)((f->data3.oms23_adult_number & 0x3) << 3) |
           (Uint8)(f->data3.oms23_child_number & 0x7);

  /* OMS2/OMS3：协议 DATA[4] 为空/保留，固定填 0 */
  out[4] = 0;
#endif
#ifdef OMS_CAMERA_POSITION_FRONT
  /* DATA[5].bit1~bit0: 真伪人类别 obj_type；bit7~bit2 保留，清零 */
  out[5] = (Uint8)(f->data5.obj_type & 0x3);
#else
  /* OMS2/OMS3：协议 DATA[5] 为保留，固定填 0 */
  out[5] = 0;
#endif
  // LOG_INFO("WORK_INFO sent DATA: [0]=0x%02X [1]=0x%02X [2]=0x%02X [3]=0x%02X [4]=0x%02X [5]=0x%02X",
  //          out[0], out[1], out[2], out[3], out[4], out[5]);
}

/* ================================================================
 * MCU Data[11] 乘员分类 → WORK_INFO / 在位
 *
 * classification_status（3bit）遵循 MCU Data[11] 定义：
 *   0x0 = Classification unknown（未知）
 *   0x1 = Empty（空，无人）
 *   0x2 = Child（儿童）
 *   0x3 = 5% Adult（5% 成人）
 *   0x4 = 50% Adult（50% 成人）
 *   0x5 = 95% Adult（95% 成人）
 *   0x6 = Manual Child（手动：儿童）
 *   0x7 = Manual 5% Adult（手动：5% 成人）
 *
 * 门控：车门打开用实时值，车门关闭用关门瞬间快照。
 * ================================================================ */
/* 协议映射实现见 include/oms_protocol_map.hpp（量产与 host 单测共用） */

/* M2 看门狗告警阈值：算法结果超过该时长未更新，即上报 LinkFail(0x08)。
 * 算法线程正常时每帧都会调用 oms_status_update_algo()（约数十毫秒级），
 * 取 2000ms 足以覆盖偶发抖动，又能及时暴露线程退出/卡死。 */
#define ALGO_STALE_WARN_MS 2000

int SendWorkInfo(int uartFd) {
  // 用 {} 而非 {0}：两者语义等价（都是全零初始化），但 {0} 会被 -Wextra
  //   判定为"部分初始化"而告警 -Wmissing-field-initializers。
  //   零初始化不可省略 —— workinfo_pack_data() 只读 data0~data5 的位域，
  //   任何未被本函数显式赋值的位域若残留栈垃圾，会被直接组包上报给 MCU。
  WorkInfoFrame frame = {};

  // 快照拷贝：先拷贝需要的 UART 状态（newbuf）与 OMS 结果
  AVM_ReceiveFrm_U local_newbuf;
  OMS_Result local_oms;
  Uint8 local_standby = 0;
#ifdef OMS_CAMERA_POSITION_FRONT
  int local_driver_door_status = 0;
  int local_passenger_door_status = 0;
  Uint8 local_drv_class = 0;
  Uint8 local_psg_class = 0;
  Uint8 local_drv_class_rt = 0;
  Uint8 local_psg_class_rt = 0;
  Uint8 local_drv_class_snap = 0;
  Uint8 local_psg_class_snap = 0;
#endif

  pthread_mutex_lock(&g_uart_buf_mutex);
  local_newbuf = newbuf;          // 复制一份 newbuf（结构体赋值）
  local_standby = g_standby_mode; // 复制待机标志
#ifdef OMS_CAMERA_POSITION_FRONT
  local_driver_door_status = vehicle_driver_door_status;       // 主驾车门（0=关 1=开）
  local_passenger_door_status = vehicle_passenger_door_status;  // 副驾车门（0=关 1=开）
  local_drv_class_rt = g_driver_classification_status;
  local_psg_class_rt = g_passenger_classification_status;
  local_drv_class_snap = g_driver_classification_snapshot;
  local_psg_class_snap = g_passenger_classification_snapshot;
#endif
  pthread_mutex_unlock(&g_uart_buf_mutex);

  pthread_mutex_lock(&g_oms_result_mutex);
  local_oms = g_oms_result; // 拷贝 OMS 结果快照
  pthread_mutex_unlock(&g_oms_result_mutex);

  // 填充帧头、命令和数据长度
  frame.frameHead = HEAD;
  frame.dataLength =
      WORK_INFO_DATA_LEN; /* 协议：DATA[0]~DATA[5] 共 6 字节 */
  frame.command = UART_CMD_WORK_INFO;

  // 填充数据字段
  frame.data0.socTimeSync = set_time_result;
  frame.data0.targetType = (Uint8)(OMS_MCU_TARGET_TYPE & 0x7);

  // DATA[0].bit3~bit0: SOC 自检（system_status → 协议枚举）
  frame.data0.dmsSelfCheck = oms_map_selfcheck(
      local_standby, (int)local_oms.system_status,
      (int)local_oms.camera_status);

  // M2 看门狗：仅在「曾经产出过、之后又停更」时强制 LinkFail(0x08)。
  //   背景：DMS_ImageProcessThread 若长期取不到帧（摄像头丢失，常驻降级不退出），
  //   g_oms_result 可能冻结在最后一次成功值，上面算出的 dmsSelfCheck 看起来
  //   完全正常，MCU 无法察觉算法线程已死——这正是需要看门狗的原因。
  //   冷启动：algo_age<0 表示尚未收到首帧算法结果（VS/SDK 初始化窗口），
  //           报 Init(0x02)，禁止把「未就绪」误报成 LinkFail/Fault。
  //   例外：待机态下算法本就允许不产出数据，保持 Standby(0x0A) 语义。
  if (!local_standby) {
    int64_t algo_age = oms_status_algo_age_ms();
    if (algo_age < 0) {
      frame.data0.dmsSelfCheck = 0x02; /* Init：冷启动尚未产出 */
    } else if (algo_age > ALGO_STALE_WARN_MS) {
      LOG_WARN("[WORK] algo stale: age_ms=%lld (threshold=%d) -> LinkFail",
               (long long)algo_age, ALGO_STALE_WARN_MS);
      frame.data0.dmsSelfCheck = 0x08; /* LinkFail */
    }
  }

  int8_t soc_byte = get_soc_temp_byte();
  frame.data1.soc_temp = soc_byte;

  /* DATA[2]：OMS 协议极性（与 DMS 相反）
   *   stream: 0未收到流 / 1正常收到
   *   empty:  0非空 / 1空
   *   ECU/ISP: 0成功 / 1失败
   */
  int oms_sys = (int)local_oms.system_status;
  int stream_ok = !(oms_sys == 0 || oms_sys == 3 || oms_sys == 4);
  frame.data2.sensorStreamReceiveStatus = stream_ok ? 0 : 1;
  frame.data2.sensorImageEmptyStatus = stream_ok ? 0 : 1;
  frame.data2.sensorSelfCheckStatus = 0; /* 0 正常 */
  frame.data2.dmsControllerInitStatus =
      (oms_sys == 2 || oms_sys == 1) ? 1 : 0; /* 1 成功 */
  frame.data2.ispInitStatus = stream_ok ? 1 : 0; /* 1 成功 */
  // M1 修复（方案 B）：SOC 侧不执行动态镜像/翻转（ovt_vs_set_mirror_flip 未调用），
  //   因此回显必须反映"实际未应用"这一事实，而不是回显 MCU 的下行值。
  //   原实现 RX_FLIP/RX_MIRROR(newbuf) 直接回显下行字节，会让 MCU 误以为
  //   方向设置已生效，实际图像朝向未变，排查时极易被误判为算法问题。
  //   这里恒回 0（未翻转/未镜像），MCU 侧据此自行承担标定职责。
  frame.data2.flipStatus = 0;
  frame.data2.mirrorStatus = 0;
  frame.data2.reserved = 0;

  // Data[3]/Data[4]: 按 OMS1 / OMS2·3 填充
#ifdef OMS_CAMERA_POSITION_FRONT
  local_drv_class = oms_door_gated_classification(
      local_driver_door_status, local_drv_class_rt, local_drv_class_snap);
  local_psg_class = oms_door_gated_classification(
      local_passenger_door_status, local_psg_class_rt, local_psg_class_snap);

  frame.data3.children_exist =
      oms_map_children_exist((Uint8)local_oms.children_exist);
  /* 在位：乘员分类为空→无人，非空→有人（不用 SDK presence） */
  frame.data3.drv_presence = oms_class_to_presence(local_drv_class);
  frame.data3.driver_seatbelt =
      oms_map_seatbelt((Uint8)local_oms.driver.seatbelt);
#ifndef OMS_VEHICLE_S20
  /* p20n 1.2.14：体型由算法输出，不再回传 MCU Data[11] 分类 */
  frame.data3.drv_occupant_size = oms_algo_occupant_size_to_proto(
      (Uint8)local_oms.driver.occupant_size);
#else
  frame.data3.drv_occupant_size = oms_class_to_occupant_size(local_drv_class);
#endif
  frame.data3.oms1_adult_num =
      oms_cap_count(local_oms.occupant_count.adultNum, 3);

  frame.data4.pasnger_presence = oms_class_to_presence(local_psg_class);
  frame.data4.pasnger_pose_risk = oms_map_passenger_pose_risk(
      (Uint8)local_oms.passenger.posture_status,
      (Uint8)local_oms.passenger.crs_detect_status);
#ifndef OMS_VEHICLE_S20
  frame.data4.pasnger_occupant_size = oms_algo_occupant_size_to_proto(
      (Uint8)local_oms.passenger.occupant_size);
#else
  frame.data4.pasnger_occupant_size = oms_class_to_occupant_size(local_psg_class);
#endif
  frame.data4.oms1_child_num =
      oms_cap_count(local_oms.occupant_count.childNum, 3);

  /* DATA[5].bit1~bit0: 真伪人类别（主驾）
   * p20n 算法输出 OmsOccupantVerifyFront：1=真人 2=假人 0xFF=无效；
   * MCU 协议无效值为 0（不是 0xFF），必须经 oms_algo_occupant_verify_to_proto()
   * 转换后再上报。S20 SDK 无 occupant_verify 字段，DATA[5] 保持 0（无效）。 */
#ifndef OMS_VEHICLE_S20
  frame.data5.obj_type = oms_algo_occupant_verify_to_proto(
      (Uint8)local_oms.driver.occupant_verify);
#endif
#else
  frame.data3.children_exist =
      oms_map_children_exist((Uint8)local_oms.children_exist);
  frame.data3.reserved = 0;
  frame.data3.oms23_cpd_switch_status = 0; /* 由 MCU 实现，SOC 填 0 */
  frame.data3.oms23_adult_number =
      oms_cap_count(local_oms.occupant_count.adultNum, 3);
  frame.data3.oms23_child_number =
      oms_cap_count(local_oms.occupant_count.childNum, 7);
  /* OMS2/OMS3：DATA[4]、DATA[5] 协议为空/保留，保持 0 */
#endif

  Uint8 tx[WORK_INFO_FRAME_SIZE];
  tx[0] = UART_FRAME_HEAD;
  tx[1] = WORK_INFO_DATA_LEN;
  tx[2] = UART_CMD_WORK_INFO;
  workinfo_pack_data(&frame, &tx[3]);
  tx[WORK_INFO_FRAME_SIZE - 2] = BVSUartMakeChkSum(tx);
  tx[WORK_INFO_FRAME_SIZE - 1] = UART_FRAME_TAIL;

  if (UART_Send(uartFd, (char *)tx, WORK_INFO_FRAME_SIZE) < 0) {
    LOG_ERROR("Failed to send WORK_INFO");
    return -1;
  }

  oms_status_update_work(&tx[3]); /* DATA[0]~DATA[5] */
  return 0;
}

/**
 * @brief 发送 NEW_SDK_ACK 数据帧（P0-07 修复）
 * @param uartFd 串口文件描述符
 * @param readyStatus 准备状态
 *                   0x00 = 准备完成（OtaManager_prepareReceive 成功，可进入 RECEIVING）
 *                   0x01 = 准备失败（blockSize=0 / totalSize 非法 / 状态冲突 / 文件打不开）
 * @return int 返回 0 表示发送成功，返回 -1 表示发送失败
 */
int SendNewSdkAck(int uartFd, Uint8 readyStatus) {
  Uint8 new_sdk_ack_data[6];

  // 构造 NEW_SDK_ACK 数据帧
  new_sdk_ack_data[0] = HEAD;        // 帧头
  new_sdk_ack_data[1] = 0x01;        // 数据长度
  new_sdk_ack_data[2] = 0xA5;        // 命令 (NEW_SDK_ACK)
  new_sdk_ack_data[3] = readyStatus; // 准备状态
  new_sdk_ack_data[4] = BVSUartMakeChkSum(new_sdk_ack_data); // 校验和
  new_sdk_ack_data[5] = TAIL;                                // 帧尾

  // 发送数据帧
  if (UART_Send(uartFd, (char *)new_sdk_ack_data, sizeof(new_sdk_ack_data)) <
      0) {
    LOG_ERROR("Failed to send NEW_SDK_ACK");
    return -1;
  }

  LOG_INFO("NEW_SDK_ACK sent, readyStatus: 0x%02X", readyStatus);
  return 0;
}

/**
 * @brief 发送 OTA 数据块接收应答 (VERIFY_OK / RETRY)
 */
int SendOtaBlockAck(int uartFd, Uint8 cmd, Uint16 blockIndex) {
  Uint8 ack_data[7];

  ack_data[0] = HEAD;                     // 0x02
  ack_data[1] = 0x02;                     // Length: 2 字节的 Index
  ack_data[2] = cmd;                      // 0x88 或 0x55
  ack_data[3] = (blockIndex >> 8) & 0xFF; // Index High
  ack_data[4] = blockIndex & 0xFF;        // Index Low
  ack_data[5] = BVSUartMakeChkSum(ack_data);
  ack_data[6] = TAIL; // 0x03

  if (UART_Send(uartFd, (char *)ack_data, sizeof(ack_data)) < 0) {
    LOG_ERROR("Failed to send OTA Block ACK, cmd: 0x%02X, index: 0x%04X", cmd,
              blockIndex);
    return -1;
  }

  LOG_DEBUG("OTA Block ACK sent, cmd: 0x%02X, index: 0x%04X", cmd, blockIndex);
  return 0;
}

/**
 * @brief 发送 SWITCH_SDK_RESULT(0xAF) 帧（P0-04 修复）
 * @details OTA 安装线程完成后由 onApplyResult 回调触发。
 *          帧格式：Head(0x02) + Length(0x02) + Code(0xAF) +
 *                  Data0(switchCount) + Data1(switchResult) +
 *                  Checksum + Trail(0x03)
 *          switchResult 取 ota_manager.h 的 OtaResult 枚举值：
 *            0x00=SUCCESS, 0x01=NO_PACKAGE, 0x02=VALIDATE_FAILED,
 *            0x03=EXTRACT_FAILED, 0x04=OVERWRITE_FAILED,
 *            0x05=ROLLBACK_OK, 0x06=OTHER_ERROR
 * @param uartFd       UART 文件描述符
 * @param switchCount  切换次数（Data0）
 * @param switchResult OtaResult 枚举值（Data1）
 * @return 0 成功；<0 失败
 */
int SendSwitchSdkResult(int uartFd, Uint8 switchCount, Uint8 switchResult) {
  Uint8 tx[7];

  tx[0] = UART_FRAME_HEAD;
  tx[1] = 0x02;                          /* Length = 2 字节 Data */
  tx[2] = UART_CMD_SWITCH_SDK_RESULT;     /* 0xAF */
  tx[3] = switchCount;
  tx[4] = switchResult;
  tx[5] = BVSUartMakeChkSum(tx);
  tx[6] = UART_FRAME_TAIL;

  if (UART_Send(uartFd, (char *)tx, sizeof(tx)) < 0) {
    LOG_ERROR("Failed to send SWITCH_SDK_RESULT (count=%u, result=0x%02X)",
              switchCount, switchResult);
    return -1;
  }
  LOG_INFO("SWITCH_SDK_RESULT sent: count=%u result=0x%02X",
           switchCount, switchResult);
  return 0;
}

/**
 * @brief 读取并发送 SOC UID (0x75)
 * @param uartFd 串口文件描述符
 */
void SendSocUid(int uartFd) {
  FILE *fp = fopen("/proc/uid", "r");
  if (!fp) {
    LOG_ERROR("Failed to open /proc/uid");
    return;
  }

  char uid_str[256] = {0};
  if (!fgets(uid_str, sizeof(uid_str), fp)) {
    LOG_ERROR("Failed to read /proc/uid");
    fclose(fp);
    return;
  }
  fclose(fp);

  // 去除可能的换行符
  size_t len = strlen(uid_str);
  while (len > 0 && (uid_str[len - 1] == '\n' || uid_str[len - 1] == '\r')) {
    uid_str[len - 1] = '\0';
    len--;
  }

  if (len == 0) {
    LOG_ERROR("UID is empty");
    return;
  }

  int chunk_size = 40; // 每个 index 最多传输 40 字节
  int num_chunks = (len + chunk_size - 1) / chunk_size;

  for (int i = 0; i < num_chunks; i++) {
    Uint8 buf[64] = {0};
    int current_chunk_len =
        (i == num_chunks - 1) ? (len - i * chunk_size) : chunk_size;
    Uint8 index = (i == num_chunks - 1) ? 0xFF : (Uint8)i;

    buf[0] = HEAD;
    buf[1] =
        1 + current_chunk_len; // Length = Data Index (1) + UID Data length (N)
    buf[2] = 0x75;             // Code: 0x75
    buf[3] = index;            // Data0: Data Index
    memcpy(&buf[4], uid_str + i * chunk_size,
           current_chunk_len); // Data1~DataN: UID Data

    buf[4 + current_chunk_len] = BVSUartMakeChkSum(buf);
    buf[5 + current_chunk_len] = TAIL;

    UART_Send(uartFd, (char *)buf, 6 + current_chunk_len);
    usleep(10000); // 略微延时防止 MCU 接收溢出
  }
  LOG_DEBUG("SOC UID sent successfully, len=%zu, chunks=%d", len, num_chunks);
}

/**
 * @brief 发送激活码确认 (ACTIVATE_CODE_ACK) 数据帧
 * @param uartFd 串口文件描述符
 * @param index 接收到的激活码数据块 Index (0xFF表示全部完成)
 * @return int 返回 0 表示发送成功，返回 -1 表示发送失败
 */
int SendActivateCodeAck(int uartFd, Uint8 index) {
  Uint8 ack_data[6];

  ack_data[0] = HEAD;                        // 帧头
  ack_data[1] = 0x01;                        // 数据长度 (Length: 1)
  ack_data[2] = 0x85;                        // 命令 (ACTIVATE_CODE_ACK)
  ack_data[3] = index;                       // Data 0: Data Index
  ack_data[4] = BVSUartMakeChkSum(ack_data); // 校验和
  ack_data[5] = TAIL;                        // 帧尾

  if (UART_Send(uartFd, (char *)ack_data, sizeof(ack_data)) < 0) {
    LOG_ERROR("Failed to send ACTIVATE_CODE_ACK");
    return -1;
  }

  LOG_DEBUG("ACTIVATE_CODE_ACK sent, index: 0x%02X", index);
  return 0;
}

/**
 * @brief 发送图像传输确认 (IMAGE_ACK) 数据帧 (0x95)
 *
 * 协议格式:
 *   Length=7
 *   Data0: Image_Index (传输的图像索引，第几张图片)
 *   Data1: Ready_Status (0x01=SOC 已准备好传输图像数据)
 *   Data2: Image_Block_Size_Res (应与 IMAGE_REQUEST 中的 Data0 一致)
 *   Data3~Data6: Image_File_Size (SOC 准备传输的图像文件大小，大端)
 *
 * @param uartFd         串口文件描述符
 * @param block_size_req 请求的块大小 (Image_Block_Size_Req)
 * @return int 返回 0 表示发送成功，返回 -1 表示发送失败
 */
int SendImageAck(int uartFd, Uint8 block_size_req) {
  Uint32 image_file_size = 0;

  /* 从 OVT 管线捕获一帧，保存数据指针供后续传输使用（不释放）
   * 与 DMS 图像处理线程共享 VS5 池，需加锁互斥，防止帧池状态被并发破坏 */
  if (g_vs_id > 0) {
    pthread_mutex_lock(&g_vs_mutex);
    FRAME *frame = ovt_vs_get_frame_last(g_vs_id, 500);
    if (frame) {
      image_captured_frame = frame;  // 保存帧指针，STOP 时释放
      image_file_size = (Uint32)(frame->size + frame->size1);
      // TODO(H8) — 已知缺陷，暂缓修复（图传功能当前未启用）：
      //   此处直接持有 OVT DMA 帧地址，且 SendImageBlock() 未持 g_vs_mutex 就
      //   跨线程 write() 发送。算法线程随时可能归还并复用该 buffer，
      //   导致发送撕裂数据或 use-after-free；
      //   同时 frame->size + frame->size1 未校验上界，存在越界读。
      //   修复方案：持 g_vs_mutex 取帧 → malloc+memcpy 到自有缓冲 → 立即归还帧
      //   （工程内 oms_service.cpp: pipeline_capture_snapshot 已有正确实现可参照）。
      //   ★ 启用图传功能前必须先修复本处。
      image_raw_data = (Uint8 *)(uintptr_t)frame->addr;
      /* 如果 addr1 也有数据，暂不支持分离式 buffer，仅使用 addr */
      if (frame->addr1 && frame->size1 > 0) {
        LOG_WARN("Frame has split buffers (addr=%p+%u, addr1=%p+%u), "
                 "using only addr for image transfer",
                 (void *)frame->addr, frame->size,
                 (void *)frame->addr1, frame->size1);
      }
      LOG_DEBUG("Captured frame for image transfer: size=%u, addr=%p",
                image_file_size, (void *)image_raw_data);
    } else {
      LOG_WARN("Failed to capture frame for IMAGE_ACK, file_size=0");
    }
    pthread_mutex_unlock(&g_vs_mutex);
  } else {
    LOG_WARN("g_vs_id=%d not ready, IMAGE_ACK file_size=0", g_vs_id);
  }

  /* 计算 Block 传输参数 */
  image_raw_size = image_file_size;
  image_block_data_size = (Uint32)block_size_req * IMG_BLOCK_MULTIPLIER;
  if (image_block_data_size == 0) {
    LOG_ERROR("Invalid block_size_req=%u, block_data_size would be 0",
              block_size_req);
    image_block_data_size = IMG_BLOCK_MULTIPLIER; // 兜底为 128
  }
  image_total_blocks = (image_raw_size > 0)
      ? (Uint16)((image_raw_size + image_block_data_size - 1) / image_block_data_size)
      : 0;
  image_current_block = 0;
  image_remain_size = image_raw_size;

  LOG_INFO("Image transfer params: total_size=%u, block_data_size=%u, "
           "total_blocks=%u",
           image_raw_size, image_block_data_size, image_total_blocks);

  /* 构造 IMAGE_ACK 帧:
   * HEAD + Length(7) + 0x95 + Data[0..6] + Checksum + TAIL = 12 字节 */
  Uint8 ack_data[12];
  Uint8 idx = image_index++;

  ack_data[0]  = HEAD;                           // 帧头
  ack_data[1]  = 0x07;                           // Length = 7
  ack_data[2]  = IMAGE_ACK;                      // 命令 (0x95)
  ack_data[3]  = idx;                            // Data0: Image_Index
  ack_data[4]  = 0x01;                           // Data1: Ready_Status (0x01=已就绪)
  ack_data[5]  = block_size_req;                 // Data2: Image_Block_Size_Res
  ack_data[6]  = (image_file_size >> 24) & 0xFF; // Data3: Image_File_Size[3]
  ack_data[7]  = (image_file_size >> 16) & 0xFF; // Data4: Image_File_Size[2]
  ack_data[8]  = (image_file_size >> 8) & 0xFF;  // Data5: Image_File_Size[1]
  ack_data[9]  = image_file_size & 0xFF;         // Data6: Image_File_Size[0]
  ack_data[10] = BVSUartMakeChkSum(ack_data);    // 校验和
  ack_data[11] = TAIL;                           // 帧尾

  if (UART_Send(uartFd, (char *)ack_data, sizeof(ack_data)) < 0) {
    LOG_ERROR("Failed to send IMAGE_ACK");
    return -1;
  }

  LOG_INFO("IMAGE_ACK sent: idx=%u, ready=0x01, block_sz=%u, file_sz=%u",
           idx, block_size_req, image_file_size);

  /* 0x95 发送完毕后进入图像传输模式，等待 MCU 的 START/RETRY/NEXT/STOP 命令 */
  image_transfer_mode = 1;
  image_transfer_cmd = 0;
  gettimeofday(&image_transfer_last_cmd_time, NULL);  // 启动超时计时

  return 0;
}

/**
 * @brief 发送一个图像 Block 数据帧给 MCU
 *
 * 帧格式（无 HEAD/TAIL 的原始数据）：
 *   byte[0] block_index_h
 *   byte[1] block_index_l    （0xFFFF 表示最后一个 block）
 *   byte[2..n-3] Image Block Data（长度 = data_size）
 *   byte[n-2] chksum_h
 *   byte[n-1] chksum_l        （chksum = sum(byte[0]..byte[n-2]) & 0xFFFF）
 *
 * @param uartFd   串口文件描述符
 * @param blockId  当前 Block 索引（0xFFFF 表示最后一个）
 * @param offset   数据在 image_raw_data 中的起始偏移
 * @param dataSize 图像数据长度
 * @return int 返回 0 成功，-1 失败
 */
static int SendImageBlock(int uartFd, Uint16 blockId, Uint32 offset,
                          Uint16 dataSize) {
  if (!image_raw_data || dataSize == 0) {
    LOG_ERROR("SendImageBlock: invalid state, raw_data=%p, dataSize=%u",
              (void *)image_raw_data, dataSize);
    return -1;
  }

  Uint8 *pData = image_raw_data + offset;
  Uint32 sum = 0;
  Uint8 hdr[2];

  /* 发送 Block Index (2 字节，大端) */
  hdr[0] = (blockId >> 8) & 0xFF;
  hdr[1] = blockId & 0xFF;
  sum = (Uint32)hdr[0] + (Uint32)hdr[1];

  if (UART_Send(uartFd, (char *)hdr, 2) < 0) {
    LOG_ERROR("SendImageBlock: failed to send block index");
    return -1;
  }

  /* 发送图像数据并累加校验和 */
  if (UART_Send(uartFd, (char *)pData, dataSize) < 0) {
    LOG_ERROR("SendImageBlock: failed to send image data");
    return -1;
  }
  for (Uint32 i = 0; i < dataSize; i++) {
    sum += (Uint32)pData[i];
  }

  /* 发送校验和 (2 字节，大端) */
  sum &= 0xFFFF;
  Uint8 chk[2];
  chk[0] = (sum >> 8) & 0xFF;
  chk[1] = sum & 0xFF;
  if (UART_Send(uartFd, (char *)chk, 2) < 0) {
    LOG_ERROR("SendImageBlock: failed to send checksum");
    return -1;
  }

  /* 保存供 RETRY 使用 */
  image_last_block_id = blockId;
  image_last_offset = offset;
  image_last_data_len = dataSize;

  LOG_DEBUG("Image block sent: id=0x%04X, offset=%u, dataSize=%u, sum=0x%04X",
            blockId, offset, dataSize, (Uint16)sum);
  return 0;
}

/**
 * @brief 清理图像传输模式，释放资源
 */
static void CleanupImageTransfer(void) {
  /* 释放捕获的 OVT 帧（与 DMS 图像线程互斥访问 VS5 池） */
  if (image_captured_frame && g_vs_id > 0) {
    pthread_mutex_lock(&g_vs_mutex);
    ovt_vs_remove_frame(g_vs_id, image_captured_frame);
    pthread_mutex_unlock(&g_vs_mutex);
  }

  /* 重置所有状态 */
  image_transfer_mode = 0;
  image_transfer_cmd = 0;
  image_captured_frame = NULL;
  image_raw_data = NULL;
  image_raw_size = 0;
  image_block_data_size = 0;
  image_total_blocks = 0;
  image_current_block = 0;
  image_remain_size = 0;
  image_last_block_id = 0;
  image_last_offset = 0;
  image_last_data_len = 0;

  LOG_INFO("Image transfer mode exited, resources released");
}

/**
 * @brief 处理图像传输模式下的 MCU 命令 (在 sdThreadUartTx 中调用)
 *
 * 图像传输命令流程：
 *   START(0x00): 从 Block 0 开始顺序发送
 *   NEXT(0x88):  发送下一个 Block
 *   RETRY(0x55): 重新发送上一个 Block
 *   STOP(0xAA):  退出图像传输模式
 *
 * @param uartFd 串口文件描述符
 */
static void HandleImageTransferCmd(int uartFd) {
  Uint8 cmd = image_transfer_cmd;
  image_transfer_cmd = 0; // 消费命令
  gettimeofday(&image_transfer_last_cmd_time, NULL);  // 刷新超时计时

  switch (cmd) {
  case IMG_CMD_START: {
    /* 从 Block 0 开始发送 */
    LOG_INFO("IMG_CMD_START: begin image transfer from block 0");
    image_current_block = 0;
    image_remain_size = image_raw_size;

    Uint32 offset = 0;
    Uint16 dataSize =
        (image_remain_size <= image_block_data_size)
            ? (Uint16)image_remain_size
            : (Uint16)image_block_data_size;
    Uint16 blockId = (image_remain_size <= image_block_data_size)
                         ? IMG_BLOCK_LAST
                         : (Uint16)image_current_block;

    SendImageBlock(uartFd, blockId, offset, dataSize);
    image_remain_size -= dataSize;
    image_current_block++;
    break;
  }
  case IMG_CMD_NEXT: {
    /* 发送下一个 Block */
    Uint32 offset = (Uint32)image_current_block * image_block_data_size;
    if (offset >= image_raw_size) {
      LOG_WARN("IMG_CMD_NEXT: offset=%u exceeds raw_size=%u, ignoring",
               offset, image_raw_size);
      break;
    }

    Uint16 dataSize =
        (image_remain_size <= image_block_data_size)
            ? (Uint16)image_remain_size
            : (Uint16)image_block_data_size;
    Uint16 blockId = (image_remain_size <= image_block_data_size)
                         ? IMG_BLOCK_LAST
                         : (Uint16)image_current_block;

    LOG_INFO("IMG_CMD_NEXT: sending block %u/%u (id=0x%04X, size=%u)",
             image_current_block, image_total_blocks, blockId, dataSize);

    SendImageBlock(uartFd, blockId, offset, dataSize);
    image_remain_size -= dataSize;
    image_current_block++;
    break;
  }
  case IMG_CMD_RETRY: {
    /* 重新发送上一个 Block */
    LOG_INFO("IMG_CMD_RETRY: resending block id=0x%04X, offset=%u, size=%u",
             image_last_block_id, image_last_offset, image_last_data_len);
    SendImageBlock(uartFd, image_last_block_id, image_last_offset,
                   image_last_data_len);
    break;
  }
  case IMG_CMD_STOP: {
    /* 退出图像传输模式 */
    LOG_INFO("IMG_CMD_STOP: exiting image transfer mode");
    CleanupImageTransfer();
    break;
  }
  default:
    LOG_WARN("Unknown image transfer cmd: 0x%02X", cmd);
    break;
  }
}

/* uart thread: Special protocol receives serial port data */
// 形参名省略：pthread 线程函数签名固定为 void*(*)(void*)，参数未被使用。
void *sdThreadUartTx(void *) {
  static int vehicle_info_received = 0; // 标志是否收到过 VEHICLE_INFO
  struct timeval lastSendTime = {0, 0}; // 上次发送时间
  struct timeval currentTime;

  while (g_running) {
    // 调用发送 SOC 版本信息的函数
    if (checkuart != VEHICLE_INFO) {
      sendSocVersionInfo(g_uartFd);
    }
    // 检查是否收到关机请求
    if (shutdown_requested) {
      SendShutdownAck(g_uartFd);
      // usleep(10000); // 10ms
      // 清除关机请求标志
      shutdown_requested = 0;
      g_running = 0; // 停止线程运行
      // AVM_Deinit();
      LOG_INFO("Shutdown ACK sent, stopping UART thread");
    }
    // 检查是否收到时间设置请求
    if (set_time_requested) {
      // 发送时间设置确认
      SendSetTimeAck(g_uartFd, set_time_result);
      // 清除标志
      set_time_requested = 0;
    }
    // 检查是否收到 UVC 启停请求
    if (uvc_start_requested) {
      // 发送 UVC 启停确认
      SendUvcStartAck(g_uartFd, uvc_start_result);
      // 清除标志
      uvc_start_requested = 0;

      // UVC 关闭请求通过重启系统实现：确保 0xB2 ACK 已从串口
      // 物理发送完成后，再停止线程，由主线程释放全部资源
      // （DMS_Deinit）后执行 reboot
      if (uvc_reboot_requested) {
        LOG_INFO("UVC stop ACK sent, stopping threads before reboot");
        // 等待 0xB2 ACK 从串口物理发出（115200bps 下 6 字节帧约 0.5ms）
        usleep(500 * 1000);
        g_running = 0;
      }
    }

    // 检查是否收到 NEW_SDK_REQUEST
    if (new_sdk_request_received) {
      /* 【P0-07 修复】readyStatus 由 RX 路径 OtaManager_prepareReceive 的返回值决定：
       *   g_new_sdk_prepare_ok == 1 → 0x00 = 就绪
       *   g_new_sdk_prepare_ok == 2 → 0x01 = 准备失败
       * 同时**禁止** TX 线程覆写 manager->state（状态机由 OtaManager_prepareReceive
       * 单一所有者管理；TX 不再是 RECEIVING 的写入者）。 */
      Uint8 ready_status = (g_new_sdk_prepare_ok == 1) ? 0x00 : 0x01;
      SendNewSdkAck(g_uartFd, ready_status);
      new_sdk_request_received = 0;  // 清除标志
      g_new_sdk_prepare_ok = 0;      // 消费"一次性事件"状态
      if (manager != NULL) {
        LOG_INFO("NEW_SDK_ACK sent, readyStatus=0x%02X, state=%d",
                 ready_status, manager->state);
      }
    }

    // 检查是否收到 READ_SOC_UID
    if (read_soc_uid_requested) {
      SendSocUid(g_uartFd);
      read_soc_uid_requested = 0; // 清除标志
    }

    // 检查是否需要回复激活码确认
    if (activate_code_ack_needed) {
      SendActivateCodeAck(g_uartFd, activate_code_ack_index);
      activate_code_ack_needed = 0; // 清除标志

      // 如果是最终确认帧 (index == 0xFF)，激活码流程完成，通知主线程退出
      if (activate_code_ack_index == 0xFF) {
        LOG_INFO("Activate code flow complete, requesting shutdown...");
        g_running = 0;
      }
    }

    // 新增：检查是否需要回复 OTA Block 应答
    if (ota_ack_needed) {
      SendOtaBlockAck(g_uartFd, ota_ack_cmd, ota_ack_index);
      ota_ack_needed = 0;
    }

    // 【P0-04 修复】检查是否需要回复 SWITCH_SDK_RESULT(0xAF)
    if (g_switch_sdk_result_needed) {
      SendSwitchSdkResult(g_uartFd, g_switch_sdk_count, g_switch_sdk_result);
      g_switch_sdk_result_needed = 0;
    }

    // 新增：检查是否需要回复图像传输确认 (IMAGE_ACK)
    if (image_request_received) {
      SendImageAck(g_uartFd, image_block_size_req);
      image_request_received = 0;  // 清除标志
    }

    // 新增：处理图像传输模式下的 MCU 命令 (START/NEXT/RETRY/STOP)
    if (image_transfer_mode) {
      if (image_transfer_cmd) {
        HandleImageTransferCmd(g_uartFd);
        // 如果是 STOP，image_transfer_mode 已清除，继续正常流程
        if (image_transfer_mode) {
          continue; // 仍在传输模式，跳过正常的 VEHICLE_INFO/WORK_INFO 流程
        }
      } else {
        // 5 秒超时检测：无命令时自动退出图像传输模式
        gettimeofday(&currentTime, NULL);
        long img_elapsed =
            (currentTime.tv_sec - image_transfer_last_cmd_time.tv_sec) * 1000 +
            (currentTime.tv_usec - image_transfer_last_cmd_time.tv_usec) / 1000;
        if (img_elapsed >= IMG_TRANSFER_TIMEOUT_MS) {
          LOG_WARN("Image transfer timeout (%ldms), auto-exiting", img_elapsed);
          CleanupImageTransfer();
        } else {
          continue; // 等待命令中，跳过正常流程
        }
      }
    }

    // 检查是否收到过 VEHICLE_INFO
    if (checkuart == VEHICLE_INFO) {
      vehicle_info_received = 1; // 标记为已收到 VEHICLE_INFO
    }
    // 如果收到过 VEHICLE_INFO，则以 100ms 周期发送 WORK_INFO
    if (vehicle_info_received) {
      gettimeofday(&currentTime, NULL);

      // 计算时间差（毫秒）
      long elapsedTime = (currentTime.tv_sec - lastSendTime.tv_sec) * 1000 +
                         (currentTime.tv_usec - lastSendTime.tv_usec) / 1000;

      if (elapsedTime >= 100) {
        SendWorkInfo(g_uartFd);
        lastSendTime = currentTime; // 更新上次发送时间
      }
    }
    // 添加适当的延迟，避免线程占用过多 CPU
    usleep(1000); // 1ms
  }
  // UART_Close(g_uartFd);

  LOG_DEBUG("UART TX thread exiting");

  return NULL;
}

/* uart thread: Special protocol receives serial port data */
// 形参名省略：pthread 线程函数签名固定为 void*(*)(void*)，参数未被使用。
void *sdThreadUart(void *) {
  int err = 0;
  Uint8 *pFrm = 0;
  Uint8 rx_byte = 0;

  g_uartFd = -1;

  while (g_running) {
    g_uartFd = UART_Open("/dev/ttyS1");
    if (g_uartFd < 0) {
      LOG_ERROR("UART_Open failed\n");
      usleep(200 * 1000);
      continue;
    }

    err = UART_Init(g_uartFd, 115200, 0, 8, 1, 'N');
    if (err == SD_FALSE) {
      LOG_ERROR("UART_Init failed, fd=%d\n", g_uartFd);
      UART_Close(g_uartFd);
      g_uartFd = -1;
      usleep(200 * 1000);
      continue;
    }

    LOG_INFO("UART init success, fd=%d, port=/dev/ttyS1", g_uartFd);
    oms_status_set_link(1, 0, 0);
    break;
  }

  if (!g_running || g_uartFd < 0) {
    LOG_ERROR("UART thread init failed, exit\n");
    oms_status_set_link(0, 0, 0);
    return NULL;
  }

  while (g_running) {
    // TODO(M3) — 已知缺陷，暂缓修复（OTA 功能当前未启用）：
    //   manager 的 state / stagingFile / receivedSize 被 RX、TX、apply、main 多个
    //   线程并发读写且无锁保护；main 线程 OtaManager_destroy() 释放 manager 与
    //   此处解引用之间存在竞争窗口，可能导致 TOCTOU 或 use-after-free。
    //   修复方案：将 state 改为 std::atomic<OtaState>，或在 OtaManager 内部引入
    //   mutex 统一保护上述字段（注意避免与 g_uart_buf_mutex 形成死锁）。
    //   ★ 启用 OTA 功能前必须先修复本处，以及 OM-MW 中其余 manager->state 读取点。
    if (manager != NULL && manager->state == OTA_STATE_RECEIVING) {
      if (UART_Recv(g_uartFd, (char *)&rx_byte, 1) > 0) {
        OtaManager_feedSdkByte(manager, rx_byte);
      }
    } else if (image_transfer_mode) {
      /* 图像传输模式：接收 MCU 的 1 字节命令 (START/RETRY/NEXT/STOP) */
      Uint8 img_cmd;
      if (UART_Recv(g_uartFd, (char *)&img_cmd, 1) > 0) {
        image_transfer_cmd = img_cmd;
        gettimeofday(&image_transfer_last_cmd_time, NULL);  // 刷新超时计时
        LOG_DEBUG("Image transfer cmd received: 0x%02X", img_cmd);
      }
    } else {
      pFrm = (Uint8 *)sdGetUartFrame_gd(g_uartFd);
      if (pFrm) {
        sdUartParseFrame_gd(pFrm);
      }
    }
  }

  if (g_uartFd >= 0) {
    UART_Close(g_uartFd);
    g_uartFd = -1;
  }

  LOG_DEBUG("UART RX thread exiting");
  return NULL;
}