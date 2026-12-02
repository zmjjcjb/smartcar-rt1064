/*********************************************************************************************************************
 * 文件名称          motion_control
 * 功能描述          底盘运动控制模块 — 距离闭环 + 角度旋转 + 麦轮连续运动 + 偏航修正 + PID自动调参
 *
 *                   本模块不包含任何串口收发逻辑, 仅提供运动控制 API。
 *                   串口通信由调用方 (main.c) 通过 uart_protocol 模块自行处理。
 *
 * 硬件平台          RT1064DVL6A (Cortex-M7, 600MHz)
 * 适配驱动          DRV8701E (PH/EN 模式) × 4
 * 适配传感器        IMU660RA (6轴IMU) + 正交编码器 × 4
 *
 * === 控制架构 ===
 *
 *   motion_control_update() [主循环, ~100Hz]
 *     ├─ 状态机: IDLE / DISTANCE / TURNING / CONTINUOUS / DIRECT
 *     ├─ 距离PID → Vx, 偏航PID → Vy + ω
 *     └─ 麦轮逆运动学 → 4轮目标速度 → 下发内环 PID
 *
 *   pid_speed_control_update() [PIT_CH2 ISR, 100Hz]
 *     └─ 编码器反馈 → PID速度闭环 → DRV8701E PH/EN输出
 *
 * === 使用示例 ===
 *
 *   #include "motion_control.h"
 *
 *   int main(void) {
 *       clock_init(SYSTEM_CLOCK_600M);
 *       uart_protocol_init();
 *       system_delay_ms(300);
 *
 *       motion_control_init();                    // 初始化所有子模块
 *       interrupt_global_enable(0);
 *
 *       motor[0].enabled = motor[1].enabled = true;
 *       motor[2].enabled = motor[3].enabled = true;
 *
 *       motion_control_go(500.0f);                // 前进 500mm
 *
 *       while(1) {
 *           // 串口指令解析 (自行实现, 调用 motion_control_xxx)
 *           // ...
 *
 *           motion_control_update();              // 状态机 + 外环更新
 *
 *           if (motion_control_is_done()) {
 *               // 运动完成, 可发送遥测
 *           }
 *
 *           system_delay_ms(10);
 *       }
 *   }
 *
 * 修改记录
 * 日期              作者              备注
 * 2026-07-08        Claude Code       first version: 合并 chassis_control + command_handler, 去除串口
 ********************************************************************************************************************/

#ifndef _motion_control_h_
#define _motion_control_h_

#include "zf_common_headfile.h"

/*============================================================================
 * 机械参数 (根据实际小车修改!)
 *============================================================================*/

#define MOTION_WHEEL_DIAMETER_MM        (63.0f)     /**< 车轮直径 mm                     */
#define MOTION_ENCODER_LINES            (1024)       /**< 编码器线数                       */
#define MOTION_ENCODER_CPR              (MOTION_ENCODER_LINES * 4)  /**< CPR = 线数×4  */
#define MOTION_WHEELBASE_MM             (198.0f)    /**< 轴距 mm (前轴→后轴)              */
#define MOTION_TRACK_MM                 (146.0f)    /**< 轮距 mm (左轮→右轮)              */

/*============================================================================
 * 速度限制
 *============================================================================*/

#define MOTION_MAX_SPEED_MM_S           (1000.0f)    /**< 最大线速度 mm/s                  */
#define MOTION_CRUISE_SPEED_MM_S        (800.0f)    /**< 巡航速度 mm/s (距离控制上限)     */
#define MOTION_MAX_OMEGA_DEG_S          (120.0f)    /**< 最大旋转角速度 °/s               */
#define MOTION_MIN_SPEED_MM_S           (500.0f)     /**< 最小运动速度 (低速截断, 仅X轴)   */
#define MOTION_VX_RAMP_STEP_MM_S       (15.0f)     /**< X轴加速步长: 每10ms最多变化此值 mm/s */
#define MOTION_VX_BRAKE_STEP_MM_S      (40.0f)     /**< X轴刹车步长: 每10ms最多减速此值 mm/s */
#define MOTION_Y_DEADZONE_MM           (10.0f)     /**< Y轴死区 mm: |remaining_y|<此值时不修正 */
#define MOTION_Y_MAX_SPEED_MM_S        (800.0f)    /**< Y轴速度上限 mm/s (测试工程实车标定值) */
#define MOTION_Y_MIN_SPEED_MM_S        (400.0f)    /**< Y轴最低速度 mm/s: 远离目标时强制此值, 克服静摩擦 */
#define MOTION_Y_KI_RATIO              (0.05f)     /**< Y轴积分增益 = dist_kp × 此比例 (降积分, 防拧头时积分顶满) */
#define MOTION_Y_RAMP_STEP_MM_S        (50.0f)     /**< Y轴加速步长 mm/s / 10ms (测试工程实车标定值) */
#define MOTION_Y_BRAKE_STEP_MM_S       (55.0f)     /**< Y轴刹车步长 mm/s / 10ms */
#define MOTION_Y_OMEGA_LIMIT_DEG_S     (60.0f)     /**< 纯横移时偏航修正角速度上限 °/s */
#define MOTION_Y_DECEL_ZONE_MM         (250.0f)    /**< Y轴减速区 mm: 近目标时降低横移速度, 改善到位 */
#define MOTION_DECEL_ZONE_MM           (500.0f)    /**< 减速区起点 mm: 小于此距离开始抛物线限速 */
#define MOTION_DECEL_ACCEL             (1500.0f)   /**< 减速加速度 mm/s² (匹配物理制动能力)  */

/*============================================================================
 * 外环控制增益默认值
 *============================================================================*/

#define MOTION_DIST_KP_DEFAULT          (1.5f)      /**< 距离环 P 增益                    */
#define MOTION_YAW_KP_DEFAULT           (30.0f)     /**< 偏航横移修正 P 增益              */
#define MOTION_YAW_OMEGA_KP_DEFAULT     (8.0f)      /**< 偏航旋转修正 P 增益 (原15, 横移时易抢力矩) */
#define MOTION_TURN_KP_DEFAULT          (1.5f)      /**< 旋转环 P 增益                    */
#define MOTION_TURN_KI_DEFAULT          (0.8f)      /**< 旋转环 I 增益                    */
#define MOTION_TURN_KD_DEFAULT          (0.3f)      /**< 旋转环 D 增益 (微分阻尼, 抑制振荡) */
#define MOTION_TURN_INTEGRAL_LIMIT      (50.0f)     /**< 旋转积分上限 (°/s, 抗饱和)       */
#define MOTION_TURN_INTEGRAL_SEP_DEG    (15.0f)     /**< 旋转积分分离阈值 ° (大角度冻结)   */

/*============================================================================
 * 横移时临时统一PID参数 (四轮不对称导致横移车头偏转)
 *============================================================================*/
#define MOTION_LATERAL_KP               (0.05f)     /**< 横移时统一Kp (取原最大值, 横移需更大推力) */
#define MOTION_LATERAL_KI               (0.002f)    /**< 横移时统一Ki */
#define MOTION_LATERAL_KD               (0.01f)     /**< 横移时统一Kd */

/*============================================================================
 * 阈值与超时
 *============================================================================*/

#define MOTION_DISTANCE_THRESHOLD_MM    (10.0f)     /**< 距离到达阈值 mm (避免低速卡顿区)      */
#define MOTION_ANGLE_THRESHOLD_DEG      (1.0f)      /**< 角度到达阈值 °  (收紧至1°防终点振荡)  */
#define MOTION_DISTANCE_TIMEOUT_S       (30)        /**< 距离控制超时秒 (防堵转)          */
#define MOTION_TURN_TIMEOUT_S           (15)        /**< 旋转控制超时秒                   */
#define MOTION_TURN_AROUND_TIME_S       (10)        /**< 旋转一圈超时秒 (值越大越慢越稳)    */
#define MOTION_TURN_AROUND_STEP_DEG     (30.0f)     /**< 360°旋转每步角度 ° (建议15~60)   */
#define MOTION_TURN_AROUND_INTERVAL     (10)        /**< 360°旋转每步间隔 (×10ms, 50=500ms) */

/*============================================================================
 * 状态机枚举
 *============================================================================*/
typedef enum
{
    MOTION_IDLE         = 0,    /**< 待机: 电机制动, 等待指令                        */
    MOTION_DISTANCE     = 1,    /**< 距离闭环: go 指令执行中                         */
    MOTION_TURNING      = 2,    /**< 原地旋转: turn 指令执行中                       */
    MOTION_CONTINUOUS   = 3,    /**< 连续运动: move 指令执行中                       */
    MOTION_DIRECT       = 4,    /**< 直驱模式: 手动设置4路目标速度                    */
} motion_state_t;

/*============================================================================
 * 调试变量 (extern, 定义在 motion_control.c)
 *============================================================================*/
extern float motion_debug_traveled_x_mm;    /**< X轴实际位移 mm (前后, 前进为正) */
extern float motion_debug_traveled_y_mm;    /**< Y轴实际位移 mm (左右, 右移为正) */
extern float motion_debug_remaining_x_mm;  /**< X轴剩余距离 mm */
extern float motion_debug_remaining_y_mm;  /**< Y轴剩余距离 mm */

/*============================================================================
 * 遥测数据结构 (调用方读取后自行格式化串口输出)
 *============================================================================*/
typedef struct
{
    motion_state_t  state;              /**< 当前状态                                 */
    float           remaining;          /**< 剩余距离(mm) 或 剩余角度(°)               */
    float           yaw_deg;            /**< 当前偏航角 °                             */
    int16           speed[4];           /**< 4路电机当前速度 (脉冲/周期)              */
    bool            imu_ok;             /**< IMU 是否可用                             */
} motion_telem_t;

/*============================================================================
 * API — 初始化与更新
 *============================================================================*/

/**
 * @brief  初始化运动控制模块 (含全部子模块)
 * @return uint8  0=成功, 非0=警告 (bit0=IMU不可用)
 * @note   初始化顺序: PID速度闭环→编码器里程计→麦轮运动学→IMU660RA→偏航校准
 *         调用前需: clock_init(), uart_protocol_init(), system_delay_ms(300)
 */
uint8           motion_control_init             (void);

/** @brief 查询 IMU 是否可用 */
bool            motion_control_imu_available     (void);

/**
 * @brief  运动控制状态机更新 (主循环中调用, ~100Hz)
 * @note   执行外环控制 (距离/旋转/连续运动) + 调参轮询
 *         不包含遥测发送, 调用方自行通过 getter 函数读取数据并发送
 */
void            motion_control_update           (void);

/*============================================================================
 * API — 运动指令
 *============================================================================*/

/** @brief 移动指定距离 (X+Y 双轴, 保持朝向不变)
 *  @param dist_x_mm  X轴距离 mm (正=前进, 负=后退, 0=不动)
 *  @param dist_y_mm  Y轴距离 mm (正=右移, 负=左移, 0=不动)
 *  @return uint8     0=已启动, 1=两个方向距离都太小, 2=IMU不可用
 *  @note   移动过程中通过 IMU 偏航锁定保持车身朝向不变 */
uint8           motion_control_go_xy            (float dist_x_mm, float dist_y_mm);

/** @brief 直线行驶 (前后方向, 等价于 go_xy(dist_mm, 0))
 *  @param dist_mm  距离 mm (正=前进, 负=后退)
 *  @return uint8   0=已启动, 1=距离太小, 2=IMU不可用 */
uint8           motion_control_go               (float dist_mm);

/** @brief 横向移动 (左右方向, 等价于 go_xy(0, dist_mm))
 *  @param dist_mm  距离 mm (正=右移, 负=左移)
 *  @return uint8   0=已启动, 1=距离太小, 2=IMU不可用 */
uint8           motion_control_go_y             (float dist_mm);

/** @brief 原地旋转到绝对偏航角 (需IMU)
 *  @param angle_deg  目标绝对偏航角 ° (0~360°, 上电朝向=0°, 正=CCW方向)
 *  @return uint8     0=已启动, 1=角度太小, 2=IMU不可用 */
uint8           motion_control_turn             (float angle_deg);

/** @brief 匀速旋转 360°
 *  @param direction  1=顺时针, 2=逆时针
 *  @return uint8     0=已启动, 1=参数错误, 2=IMU不可用 */
uint8           motion_turn_around              (uint8 direction);

/** @brief 转向卡死检测: target>30且无速度+角度差>1°时重发目标 (在ISR中调用) */
void            motion_control_turn_stuck_check  (void);

/** @brief 连续麦轮运动 (robot-centric坐标系)
 *  @param vx     前进速度 mm/s (>0=前进)
 *  @param vy     横移速度 mm/s (>0=右移)
 *  @param omega  旋转角速度 °/s (>0=CCW逆时针)
 *  @note   全零参数等同 stop */
void            motion_control_move             (float vx, float vy, float omega);

/** @brief 紧急停止 + 电机制动 */
void            motion_control_stop             (void);

/** @brief 清零编码器里程 + 偏航角归零 */
void            motion_control_reset            (void);

/** @brief 手动直驱4路目标速度 (绕过外环)
 *  @param s1~s4  目标速度 脉冲/PID周期 */
void            motion_control_direct_target    (int16 s1, int16 s2, int16 s3, int16 s4);

/*============================================================================
* API — PID 参数设置 (4路统一)  四个电机初始化时已全部配置个性化参数
 *============================================================================*/

//void            motion_control_set_pid_kp       (float kp);
//void            motion_control_set_pid_ki       (float ki);
//void            motion_control_set_pid_kd       (float kd);
//void            motion_control_set_pid_kf       (float kf);    

/*============================================================================
 * API — 外环增益设置
 *============================================================================*/

void            motion_control_set_dist_kp      (float kp);
void            motion_control_set_yaw_kp       (float kp);
void            motion_control_set_turn_kp      (float kp);
void            motion_control_set_turn_ki      (float ki);
void            motion_control_set_turn_kd      (float kd);
void            motion_control_set_max_speed    (float mm_s);

/** @brief 设置航向保持目标角 ° (运动完成后自动保持此角度, 可运行时随时修改)
 *  @param angle_deg  目标偏航角 ° (0~360°, 上电朝向=0°) */
void            motion_control_set_heading_hold_target (float angle_deg);

/*============================================================================
 * API — 状态查询
 *============================================================================*/

/** @brief 获取当前状态 */
motion_state_t  motion_control_get_state        (void);

/** @brief 运动是否完成 (回到 IDLE) */
bool            motion_control_is_done          (void);

/** @brief 获取剩余距离/角度 (取决于当前状态) */
float           motion_control_get_remaining    (void);

/** @brief 获取当前偏航角 ° */
float           motion_control_get_yaw          (void);

/** @brief 填充遥测数据结构 (调用方自行格式化串口输出) */
void            motion_control_get_telemetry    (motion_telem_t *t);

/*============================================================================
 * API — 横移距离逐档校正
 *============================================================================*/

/** @brief 横移距离兼容接口 (正=右移, 负=左移)
 *  @param target_y_mm  原始目标距离 mm (带符号)
 *  @return float       测试工程标定后的原始目标距离
 *  @note   当前不再叠加旧的逐格查表校正 */
float           motion_control_correct_y_distance(float target_y_mm);

#endif /* _motion_control_h_ */
