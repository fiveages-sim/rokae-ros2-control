/**
 * @file motion_control_rt.h
 * @brief 实时模式运动控制
 * @copyright Copyright (C) 2025 ROKAE (Beijing) Technology Co., LTD. All Rights Reserved.
 * Information in this file is the intellectual property of Rokae Technology Co., Ltd,
 * And may contains trade secrets that must be stored and viewed confidentially.
 */

#ifndef ROKAEAPI_ROKAE_MOTION_CONTROL_RT_H_
#define ROKAEAPI_ROKAE_MOTION_CONTROL_RT_H_

#if defined(_MSC_VER) && (_MSC_VER >= 1200)
#pragma once
#endif // defined(_MSC_VER) && (_MSC_VER >= 1200)

#include <memory>
#include "base.h"
#include "data_types.h"

namespace rokae {

/**
 * @struct ServoBatchStatus
 * @brief servoj 整段下发(sendCommandBatch)的控制器侧状态
 * @note 典型用法：setServoJoint → startMove → sendCommandBatch → 轮询到 recved == 发出点数
 */
struct ServoBatchStatus {
  bool active { false };    ///< 是否处于整段下发模式
  bool finished { false };  ///< 队列已放空、正在收尾
  uint32_t recved { 0 };    ///< 控制器已收到的整段下发点数（指令端口在 start_move 才打开，所以这之前恒为 0）
  uint32_t queued { 0 };    ///< 控制器队列里还没执行的点数
  uint32_t popped { 0 };    ///< 已经执行的点数
  uint32_t overflow { 0 };  ///< 被拒收的点数（>0 = 轨迹被截断）
  uint32_t expected { 0 };  ///< 控制器记下的本批声明总点数（sendCommandBatch 在第一包上带，0 = 未声明）
  uint32_t batch_recved { 0 }; ///< 控制器实时线程已搬进队列的本批点数（发点过程中追着 recved 涨，发完两者相等）
  double period_ms { 0 };   ///< 执行周期 [ms]（= setServoJoint 里声明的 ServoJ_T）
};

 /// @cond DO_NOT_DOCUMENT
 // forward declaration
 class XService;
 class DataReceiver;
 template <MotionControlMode ControlMode>
 class MotionControl;
 template <unsigned short DoF>
 class xMateModel;
 /// @endcond

/**
 * @class BaseMotionControl
 * @brief 运动控制通用类
 */
 class XCORE_API BaseMotionControl : public Base<BaseMotionControl> {
  public:
   /// @cond DO_NOT_DOCUMENT
   explicit BaseMotionControl(std::shared_ptr<XService> comm) noexcept;
   virtual ~BaseMotionControl() noexcept;
   BaseMotionControl(const BaseMotionControl&) = delete;
   BaseMotionControl &operator=(const BaseMotionControl &) = delete;

  XCORESDK_DECLARE_IMPL
   /// @endcond
 };

 /**
  * @class MotionControl<MotionControlMode::RtCommand>
  * @brief 实时模式运动控制通用类
  */
 template <>
 class XCORE_API MotionControl<MotionControlMode::RtCommand> : public BaseMotionControl {
  public:
   /**
    * @brief constructor
    * @throw NetworkException 网络连接错误
    */
   MotionControl(std::shared_ptr<XService> sdkRpc, XService *_rtRpc, DataReceiver *recv, const std::string &localIp);
   virtual ~MotionControl() noexcept;

   // *********************************************************************
   // *******************           网络连接           **********************

   /**
    * @brief 断开与实时控制服务器的连接, 关闭数据接收和指令发送端口。不会断开和机器人的连接。
    * 若机器人在运动，断开后会立即停止运动
    */
   void disconnectNetwork() noexcept;

   /**
    * @brief 重新连接到实时控制服务器
    * @param[out] ec 错误码
    */
   void reconnectNetwork(error_code &ec) noexcept;

   // *********************************************************************
   // *******************           控制方式           **********************

   /**
    * @brief 使用周期调度，设置回调函数。
    * @note 1) 回调函数应按照1毫秒为周期规划运动命令，规划结果为函数的返回值。SDK对返回值进行滤波处理后发送给控制器。
    *       2) JointPosition的关节角度数组长度，和Torque的关节力矩值数组长度应和机器人轴数相同。若不同不会报错，但有可能造成不合理的命令
    *       3) 一次运动循环结束时，可以通过返回的Command.setFinish()的方式来标识，SDK内部会负责停止运动以及停止调用回调函数
    * @tparam Command JointPosition | CartesianPosition | Torque
    * @param[in] callback 回调函数。根据控制模式(RtControllerMode)不同，函数返回值有3种: 关节角度/笛卡尔位姿/力矩。
    * 其中笛卡尔位姿使用旋转矩阵表示旋转量，pos为末端相对于基坐标系的位姿。
    * @param[in] priority 任务优先级, 0为不指定。此参数仅当使用实时操作系统时生效，若无法设置会打印控制台错误信息。
    * @param[in] useStateDataInLoop 是否需要在周期内读取状态数据。当设置为true时：
    *       1) xCore-SDK会在回调函数之前更新实时状态数据(updateStateData()),在回调函数内直接getStateData()即可;
    *       2) 状态数据的发送周期应和控制周期一致, 为1ms: startReceiveRobotState(interval = milliseconds(1));
    */
   template<class Command>
   void setControlLoop(const std::function<Command(void)>& callback, int priority = 0, bool useStateDataInLoop = false) noexcept;

   /**
    * @brief 开始执行回调函数。
    * @param[in] blocking 是否阻塞调用此函数的线程。若为非阻塞线程，需调用stopLoop()停止调度任务，否则无法开始下一次循环周期。
    * @throw RealtimeControlException 命令发送网络异常; 或命令类型与控制模式不匹配; 或控制器执行已发送命令时发生错误
    */
   void startLoop(bool blocking = true);

   /**
    * @brief 停止执行周期性调度任务
    * @throw RealtimeControlException 执行过程中发生异常
    */
   void stopLoop();

   /**
    * @brief 机器人停止运动，停止接收客户端发送的运动指令。
    * @note 另外，JointPosition/CartesianPosition/Torque指令可通过setFinished()标识一次运动循环结束，标识后会机器人停止运动，
    * 呈现的效果和调用stopMove()一样。
    * 此函数仅用于实时控制，不可以用于停止非实时运动指令。
    * @throw RealtimeMotionException 停止运动失败
    */
   void stopMove();

   /**
    * @brief 发送JointPosition/CartesianPosition/Torque命令。适用于不使用调度周期，程序直接发送命令。
    * @note 开始运动后，持续调用此函数发送运动命令。由于控制器执行命令的周期为1ms，发送命令的间隔也需要控制在1ms，
    * 如果发送间隔过长会判断为通信丢包，间隔过短会造成伺服报错。
    * 直接发送命令的话就不需要用调度周期了，setControlLoop(), startLoop(), stopLoop()等相关函数都不需要。
    * 实时运动报错可通过BaseRobot::updateRobotState()获知，有报错会抛出异常；
    * 需要调用Robot_T::startReceiveRobotState()接收数据，建议间隔为1ms，避免报错信息被覆盖
    * @param[in] cmd 根据控制模式(RtControllerMode)不同，有3种运动命令: 关节角度/笛卡尔位姿/力矩
    * @throw ArgumentException 指令数值存在非法值
    * @throw RealtimeStateException 未开始运动
    * @throw RealtimeControlException 命令发送网络异常; 或命令类型与控制模式不匹配; 或控制器执行已发送命令时发生错误
    */
   template<class Command>
   void sendCommand(const Command &cmd);

   /**
    * @brief 批量发送整段关节位置命令，由控制器按 setServoJoint 设置的周期依次执行。
    * @note 与逐点 sendCommand 的区别：逐点下发时"到达时刻即执行时刻"，客户端周期不准就直接进轨迹；
    *       本接口把整段点位先交给控制器入队，再按 ServoJ_T 节拍出队，执行快慢只取决于 ServoJ_T。
    *       调用顺序：setServoJoint() → startMove() → sendCommandBatch() → 查到 recved 齐全。
    *       必须先 startMove：控制器的指令 UDP 端口和字段协商都写在 start_move 里，之前发的包收不到。
    *       本接口为阻塞调用；点位不要调 setFinished()（那会立即结束本段运动）。
    *       **点数量至少 3 个**：控制器需在 servoj 缓存里攒满 3 个点才进入 RUNNING
    * @param[in] cmds 关节位置序列，按执行顺序排列（size() >= 3）
    * @throw RealtimeControlException 命令发送网络异常；点数少于 3；或命令类型与控制模式不匹配
    */
   void sendCommandBatch(const std::vector<JointPosition> &cmds);

   /**
    * @brief 查询整段下发状态（发点后确认点位是否到位、执行中查进度）
    * @param[out] st 状态
    * @param[out] ec 错误码（查询失败时置位）
    */
   void getServoBatchStatus(ServoBatchStatus &st, error_code &ec) noexcept;

   // *********************************************************************
   // *****************        获取机器人实时状态数据        ******************

   /**
    * @brief 让机器人开始发送实时状态数据。阻塞等待收到第一帧消息，超时时间为3秒
    * @param[in] fields 接收的机器人状态数据, 最大总长度为1024个字节
    * @throw RealtimeControlException 设置了不支持的状态数据；或机器人无法开始发送数据；或总长度超过1024
    * @throw RealtimeStateException 已经开始发送数据；或超时后仍未收到第一帧数据
    */
   [[deprecated("Use Robot_T::startReceiveRobotState(interval, fields) instead")]]
   void startReceiveRobotState(const std::vector<std::string>& fields);

   /**
    * @brief 停止接收实时状态数据，同时控制器停止发送。可用于重新设置要接收的状态数据。
    * 调用此函数后，实时运动的错误信息也会停止接收，建议在运动停止时调用。
    */
   [[deprecated("Use BaseRobot::stopReceiveRobotState() instead")]]
   void stopReceiveRobotState() noexcept;

   /**
    * @brief 更新机器人状态数据到当前最新
    * @note 通过setControlLoop()设置的回调在每次执行时会更新一次状态数据，因此不需要在回调函数中调用此接口
    * @throw RealtimeStateException 控制器处理运动命令时出错，错误位被置位
    * @throw RealtimeControlException 无法收到数据；或收到的数据有错误导致无法解析
    */
   [[deprecated("Use BaseRobot::updateRobotState() instead")]]
   void updateRobotState();

   /**
    * @brief 读取机器人状态数据
    * @note 注意传入的data类型要和数据类型一致。
    * @tparam R 数据类型
    * @param[in] fieldName 数据名
    * @param[out] data 数值
    * @return 若无该数据名；或未通过startReceiveRobotState()设置为要接收的数据；或该数据类型和R不符，返回-1。
    * 成功读取返回0。
    * @throw RealtimeStateException 网络错误
    */
   template<typename R>
   [[deprecated("Use BaseRobot::getStateData(fieldName, data) instead")]]
   int getStateData(const std::string &fieldName, R &data);

   // *******************          ServoJ相关          *********************
   /**
    * @brief 启用老 servoJ 下发（三点差分速度 + 位置反馈），3 参数版本
    *
    * @note 与下面 5 参数版本是**重载**关系，靠参数个数区分：
    *         3 个 double → 本接口（老内核）
    *         5 个 double → 二阶跟踪内核
    *       后调用的那个生效。不调用 = 行为与升级前完全一致。
    *       效果：跟得紧、有位置反馈、能抗外力；对命令周期敏感。
    *
    *       **退出方式**：没有自动超时。停发后进减速（前馈置零、Kp 拉回），
    *       但 servo 模式不会自己退出，必须客户调 stopServoJoint()。
    *
    * @param[in] ServoJ_T 用户下发周期
    *                    - 类型：double，单位 s
    *                    - 范围：建议 (0, 0.1]，典型 0.008 ~ 0.033
    *                    - 含义：打算每隔多久调一次 sendCommand。控制器内部按 1ms 跑，
    *                      T 决定滑窗缓冲区的时间尺度，也决定停发减速的阈值：
    *                      连续 2×T 没包进减速。**不再自动退出**。
    *                    - 调整效果：
    *                        调大：正常停顿不容易被误判成减速，但真停发后也要等更久才开始减；
    *                        调小：停发后更快减速；代价是客户正常换向/思考的停顿会被判成减速。
    *                    - 建议：
    *                        实时性要求高：0.008 ~ 0.012
    *                        通用场景：0.020 ~ 0.033
    *                        周期越小延迟越低，但对上位机算力要求越高
    *                    - 注意：声明值要接近实际平均周期。
    * @param[in] ServoJ_Lookahead 前瞻时间
    *                    - 类型：double，单位 s
    *                    - 范围：[0, 0.3]，典型 0 ~ 0.1
    *                    - 含义：算速度时的分母 `v = Δq / lookahead`。
    *                        = 0：用相邻指令的**实际时间间隔**算速度，适合周期稳定的场景；
    *                        > 0：固定用这个值代替实际间隔，相当于假设每帧间距都是它。
    *                    - 调整效果：
    *                        调大：速度被压小、指令更平滑、抗差分噪声；
    *                              代价是跟随更慢，匀速段落后，末端可能到不了位。
    *                        调小：更跟手；代价是包间隔的抖动直接进速度，容易出现毛刺。
    *                    - 建议：
    *                        上位机调度稳定（RT Linux / 专用硬件）：设为 0，真实跟踪
    *                        Windows 等非实时系统：设为 T，或 2×T ~ 3×T
    *                    - 注意：声明值要接近实际平均周期。
    * @param[in] ServoJ_Kp 位置反馈增益
    *                    - 类型：double，无单位
    *                    - 范围：[0, +∞)，典型 0 ~ 5
    *                    - 含义：叠加位置误差反馈 `vel += kp × (target_last − current)`。
    *                        = 0：纯前馈，完全依赖速度插补，运动流畅但末端误差不修正；
    *                        > 0：用编码器反馈拉回累积误差。
    *                    - 调整效果：
    *                        调大：稳态误差消除快、抗外力强、末端更到位；
    *                              代价是编码器噪声直接进速度指令，容易振、有异响。
    *                        调小：指令平滑；代价是误差累积，重载或摩擦大时末端不到位。
    *                    - 建议：默认从 1 开始；出现抖动就降低，位置跟随误差大就适当增大。
    *                      重载、碰撞敏感的场合不要调大。
    *
    * @param[out] ec 错误码
    */
   void setServoJoint(double ServoJ_T, double ServoJ_Lookahead, double ServoJ_Kp, error_code &ec) noexcept;

   /**
    * @brief 关闭servoJ功能，停止使用setServoJoint需要进行关闭
    */
   void stopServoJoint() noexcept;

   // *******************      Servo 二阶跟踪下发     *********************

   /**
    * @brief 启用 servo 二阶跟踪下发（关节与笛卡尔同时生效）
    *
    * @note 与上面 3 参数版本（老 servoJ）是**重载**关系，靠参数个数区分：
    *         3 个 double → 老内核（三点差分速度 + Kp 反馈）
    *         5 个 double → 二阶跟踪内核
    *       后调用的那个生效。不调用 = 行为与升级前完全一致。
    *
    *       效果：客户下发的低频位置点（典型 10~100Hz，周期可以抖）会被二阶系统插补成
    *             1ms 的连续位置指令，关节速度和加速度连续。
    *
    *       **退出方式**：没有自动超时。停发后目标一直保持，二阶项收敛到最后一个点，
    *       servo 模式不会自己退出，必须客户调 stopServoJoint()。
    *       代价：客户进程崩了会一直占着 servo 模式，调用方必须自己保证退出。
    *
    *       代价：不读编码器反馈，重载/碰撞场景不会自动补偿。**不支持 sendCommandBatch**。
    *
    * @param[in] ServoJ_T 用户声明下发周期
    *                    - 类型：double，单位 s
    *                    - 范围：(0, 0.1]，典型 0.008 ~ 0.033
    *                    - 含义：**只用于诊断，不影响运动**。
    *                      停发后目标保持、二阶项自己收敛，**退出只靠 stopServoJoint**。
    *
    * @param[in] tau      跟踪时间常数
    *                    - 类型：double，单位 s
    *                    - 范围：[0.002, 1.0]，典型 0.02 ~ 0.15，默认 0.10
    *                    - 含义：系统带宽 ωn = 1/τ。越小越硬、越跟手；越大越软、越平滑。
    *                    - 调整效果：
    *                        调大：输出更平滑、抗命令噪声、对周期抖动更不敏感；
    *                              代价是跟随滞后变大（≈2ζτ），转弯变圆、末端收敛慢。
    *                        调小：更跟手、滞后小；代价是容易振、对编码器和命令噪声敏感，
    *                              小于 0.02 会明显抖动、有异响。
    *                    - 建议：先 0.10 跑通；要跟手调到 0.03 ~ 0.05；要平滑调到 0.12 ~ 0.15。
    *
    * @param[in] zeta     阻尼比
    *                    - 类型：double，无单位
    *                    - 范围：(0, 5]，典型 1.0 ~ 1.5，默认 1.35
    *                    - 含义：二阶系统的阻尼。1.0 是临界阻尼，越大越钝。
    *                    - 调整效果：
    *                        调大：过阻尼，无超调、更稳；代价是响应变慢、末端更晚到位。
    *                        调小：响应快；代价是小于 1 会超调，远小于 1 会持续振荡。
    *                    - 建议：1.2 ~ 1.4 之间微调；出现末端过冲就往大调，觉得太钝就往小调。
    *
    * @param[in] ffGain   速度前馈增益
    *                    - 类型：double，无单位
    *                    - 范围：[0, 1]，典型 0.7 ~ 1.0，默认 0.75
    *                    - 含义：目标速度里有多少真正当前馈用。1.0 是全前馈，0 是纯 PD。
    *                    - 调整效果：
    *                        调大：匀速跟随误差小、轨迹更贴；代价是前馈冲击大，换向/急停更容易过冲。
    *                        调小：保守、平滑；代价是明显的稳态滞后（匀速段落后目标）。
    *                        = 0：纯 PD，只靠位置误差拉，滞后最大。
    *                    - 建议：先 0.75；匀速段明显落后就加到 0.85 ~ 0.95；换向过冲就降到 0.6 ~ 0.7。
    *
    * @param[in] ffTau    前馈低通时间常数
    *                    - 类型：double，单位 s
    *                    - 范围：(0, 1]，典型 0.01 ~ 0.05，默认 0.025
    *                    - 含义：目标速度进二阶系统前先做一阶低通，时间常数就是它。
    *                    - 调整效果：
    *                        调大：抗单包迟到、抗周期抖动更强，前馈更平滑；
    *                              代价是换向、急停时前馈跟不上，滞后明显。
    *                        调小：换向跟得紧；代价是单包迟到会变成速度尖刺（低通吸不住）。
    *                    - 建议：网络稳定用 0.01 ~ 0.015；WiFi 或跨网段用 0.03 ~ 0.05。
    *
    * @param[out] ec      错误码；参数越界返回 parameter_exceed_limit，控制器不在 IDLE 返回非 0
    *
    * @note 默认值是一套实机验证过的保守参数，推荐先用默认，再按手感调 τ/ζ。
    *       速度/加速度上限直接用机型配置，本接口不开放。
    *       调用顺序与老接口相同：
    *         setMotionControlMode(RtCommand) → setPowerState(true) → 本接口
    *         → startMove(...) → sendCommand
    */
   void setServoJoint(double ServoJ_T, double tau, double zeta,
                      double ffGain, double ffTau, error_code &ec) noexcept;

   /**
    * @brief 启用 servo 二阶跟踪下发，调参用默认值
    *
    * @note 等价于 setServoJoint(ServoJ_T, 0.10, 1.35, 0.75, 0.025, ec)。
    *       没有自动超时，退出必须调 stopServoJoint()。
    *
    * @param[in] ServoJ_T 用户声明下发周期 [s]，范围 (0, 0.1]，**只用于迟到诊断**。
    * @param[out] ec 错误码
    */
   void setServoJoint(double ServoJ_T, error_code &ec) noexcept;

   // *********************************************************************
   // ********************          其他操作            *********************

   /**
    * @brief 实时模式运动是否发生了运动错误
    * @return true - 有报错
    */
   bool hasMotionError() noexcept;

  /**
   * @brief 绑定 _do_loop 实时线程到指定 CPU 核心
   * @param cpu CPU 核心编号 (0 ~ nproc-1), -1 表示不绑核
   * @note 需在 startLoop() 之前调用; 配合 isolcpus 隔离核心使用效果最佳
   */
  void setCpuAffinity(int cpu) noexcept;

   /**
    * @brief 当错误发生后，自动恢复机器人。
    * @param[out] ec 错误码
    */
   void automaticErrorRecovery(error_code &ec) noexcept;

   /**
    * @brief 设置接受数据超时等待时间，初始值为 3ms, 在setCallback() 之前调用生效
    * 说明: 若设备网络情况较好，并出现控制一段时间之后，发送的运动指令有延迟执行的现象，可适当将超时时间调大。
    * 效果与本地配置文件 xcoresdk_config.json "_timeout_" 相同, 会覆盖配置文件中设置的值。
    * @param[in] timeout_ms 超时时间，单位ms, 范围 [2, 20], 建议不要超过10ms
    */
   void setLoopRecvDataTimeout(unsigned timeout_ms) noexcept;

   /// @cond DO_NOT_DOCUMENT
  XCORESDK_DECLARE_IMPLD
  /// @endcond
 };

 /**
  * @class RtMotionControl
  * @brief 实时模式运动控制
  * @tparam DoF 轴数
  */
 template <WorkType Wt, unsigned short DoF>
 class XCORE_API RtMotionControl : public MotionControl<MotionControlMode::RtCommand> {
  public:
   /**
    * @brief constructor
    * @throw NetworkException 网络连接错误
    */
   RtMotionControl(std::shared_ptr<XService> sdkRpc, XService *rtRpc, DataReceiver *recv, const std::string &localIp);

   // **********************************************************************
   // ***************           控制模式 & 发送运动指令          ***************

   /**
    * @brief 指定控制模式，机器人准备开始运动，在每段回调执行前需要先调用此接口。
    * 调用此接口机器人不会立即开始运动, 而是有运动命令发送后才会开始。
    * @param[in] rtMode 控制模式
    * @note 1) 在startMove之前应将参数依次设置好，例如滤波阻抗参数等等，设置完成后再调用startMove()。
    * 在调用startMove后执行其他指令可能会失败，例如下电等操作。正确停止方法是调用stopMove。
    * 2) 指令类型由 setControlLoop / sendCommand 的指令类型自动识别并打包：
    * 关节位置/关节阻抗→JointPosition；笛卡尔位置→CartesianPosition；力矩→Torque。
    * 笛卡尔阻抗额外支持 JointPosition 或 CartesianPosition（需先 setControlLoop 再 startMove）。
    * @throw RealtimeStateException 已经开始运动运动后重复调用
    * @throw RealtimeParameterException 指定了不支持的控制模式，或指令类型与控制模式不匹配
    * @throw RealtimeControlException 控制器无法切换到该控制模式，多出现于切换到力控模式时
    */
   void startMove(RtControllerMode rtMode);

   // *********************************************************************
   // *******************           参数设置           **********************

   /**
    * @brief 设置限幅滤波参数.
    * @param[in] limit_rate true - 限幅开启
    * @param[in] cutoff_frequency 截止频率。范围是0 ~ 1000Hz，建议10~100Hz.
    * @return true - 设定成功
    */
   bool setFilterLimit(bool limit_rate, double cutoff_frequency) noexcept;

   /**
    * @brief 设置笛卡尔空间运动区域，超过设置区域运动会停止。
    * 非力控虚拟墙。若机器人末端或TCP末端超过安全区域，电机同样会做下电处理。
    * @param[in] lengths 安全区域长方体长宽高，对应XYZ, 单位: 米
    * @param[in] frame 安全区域长方体中心相对于基坐标系位姿
    * @param[out] ec 错误码
    */
   void setCartesianLimit(const std::array<double, 3> &lengths, const std::array<double, 16> &frame, error_code &ec) noexcept;

   /**
    * @brief 设置末端执行器相对于机器人法兰的位姿，设置TCP后控制器会保存配置，机器人重启后恢复默认设置。
    * @param[in] frame 末端执行器坐标系相对于法兰坐标系的齐次矩阵，单位: rad, m
    * @param[out] ec 错误码
    */
   void setEndEffectorFrame(const std::array<double, 16> &frame, error_code &ec) noexcept;

   /**
    * @brief 设置工具和负载的质量、质心和惯性矩阵。设置负载后控制器会保存负载配置，机器人重启后恢复默认设置。
    * @param[in] load 负载信息
    * @param[out] ec 错误码
    */
   void setLoad(const Load &load, error_code &ec) noexcept;

   // *************************************************************************
   // *****************            Move指令 (上位机规划)         *****************

   /**
    * @brief MoveJ指令，上位机规划路径，在到达target之前处于处于阻塞状态。如果运动中发生错误将停止阻塞状态并返回。
    * @note 已不建议使用，请使用非实时模式指令MoveAbsJCommand。
    * @param[in] speed 速度比例系数
    * @param[in] start 起始关节角度，需要是机器人当前关节角度，否则可能造成下电。
    * @param[in] target 机器人目标关节角度
    * @throw RealtimeMotionException 机器人运动过程中发生错误
    */
   void MoveJ(double speed, const std::array<double, DoF>& start, const std::array<double, DoF>& target);

   /**
    * @brief MoveL指令，上位机规划路径，在到达target之前处于处于阻塞状态。如果运动中发生错误将停止阻塞状态并返回。
    * @note 已不建议使用，请使用非实时模式指令MoveLCommand。
    * @param[in] speed 速度比例系数, 范围 0 - 1
    * @param[in] start 起始位姿, 需要是机器人当前位姿，否则可能造成下电。如果设置了TCP，那么应该是工具相对于基坐标系的位姿。
    * @param[in] target 机器人目标位姿。同理如果设置了TCP，应是TCP相对于基坐标系的位姿
    * @throw RealtimeParameterException 起始或目标位姿参数错误
    * @throw RealtimeMotionException 机器人运动过程中发生错误
    */
   void MoveL(double speed, CartesianPosition& start, CartesianPosition& target);

   /**
    * @brief MoveC指令，在到达target之前处于阻塞状态。如果运动中发生错误将停止阻塞状态并返回。
    * @note 已不建议使用，请使用非实时模式指令MoveCCommand。
    * @param[in] speed 速度比例系数
    * @param[in] start 机器人起始位姿, 需要是机器人当前位姿。如果设置了TCP，那么应该是工具相对于基坐标系的位姿。
    * @param[in] aux 机器人辅助点位姿。同理如果设置了TCP，应是TCP相对于基坐标系的位姿
    * @param[in] target 机器人目标位姿。同理如果设置了TCP，应是TCP相对于基坐标系的位姿
    * @throw RealtimeParameterException 点位错误, 无法计算出圆弧路径
    * @throw RealtimeMotionException 机器人运动过程中发生错误
    */
   void MoveC(double speed, CartesianPosition& start, CartesianPosition& aux, CartesianPosition& target);

 /**
   * @brief 设置是否启用实时运动的动态软限位提前停车。
   * @param enabled true 开启，false 关闭。
   * @param ec 设置失败时返回错误码。
   * @note 在控制器空闲时调用，设置在下一次 startMove() 时生效。
   */
  void setSoftLimitEnabled(bool enabled, error_code &ec) noexcept;

  private:
       //新增软限位阈值接口
      /**
     * @brief 设置动态软限位提前停车距离，下次启动实时运动时生效。
     * @param min_distance_deg 最小停车距离，单位为度。
     * @param max_distance_deg 最大停车距离，单位为度。
     * @param ec 设置结果。
     * @note 两值均为 0 时关闭动态提前停车。启用时要求 0 < min < max。
     */
    void setSoftLimitStopThreshold(double min_distance_deg,
                                  double max_distance_deg,
                                  error_code &ec) noexcept;



 };

 /**
  * @class RtMotionControlCobot
  * @brief 协作机型实时运动控制类
  * @tparam DoF 轴数
  */
 template <unsigned short DoF>
 class XCORE_API RtMotionControlCobot: public RtMotionControl<WorkType::collaborative, DoF> {
  public:
   using RtMotionControl<WorkType::collaborative, DoF>::RtMotionControl;

   // *********************************************************************
   // *******************           参数设置           **********************

   /**
    * @brief 设置轴空间阻抗控制系数，轴空间阻抗运动时生效
    * @param[in] factor 轴空间阻抗系数，单位: Nm/rad
    * xMateErPro机型最大刚度为 { 3000, 3000, 3000, 3000, 300, 300, 300 }
    * 六轴机型最大刚度为 { 3000, 3000, 3000, 300, 300, 300 }
    * 五轴机型最大刚度为 { 3000, 3000, 3000, 300, 300 }
    * 实际有效的最大值和传感器等硬件状态有关系，如发生抖动等现象，请尝试减小阻抗系数。
    * @param[out] ec 错误码
    */
   void setJointImpedance(const std::array<double, DoF> &factor, error_code &ec) noexcept;

   /**
    * @brief 设置轴空间阻抗阻尼系数，轴空间阻抗运动时生效
    * @param[in] factor 
    * @param[out] ec 错误码
    */
   void setJointImpedanceDamp(const std::array<double, DoF> &factor, error_code &ec) noexcept;

   /**
    * @brief 设置力控关节位置安全限位阈值
    * @param[in] threshold 限位角度，单位: rad，允许范围 [2°, 15°]，即 [2π/180, 15π/180]
    * @param[out] ec 错误码
    */
   void setFcJntPosSafetyThreshold(double threshold, error_code &ec) noexcept;

   /**
    * @brief 设置笛卡尔空间阻抗控制系数, 笛卡尔阻抗运动时生效
    * @param[in] factor 阻抗系数[ X, Y, Z, Rx, Ry, Rz], 最大值为 { 3000, 3000, 3000, 300, 300, 300 }, 单位: N/m, Nm/rad
    * 实际有效的最大值和传感器等硬件状态有关系，如发生抖动等现象，请尝试减小阻抗系数。
    * @param[out] ec 错误码
    */
   void setCartesianImpedance(const std::array<double, 6> &factor, error_code &ec) noexcept;

   /**
    * @brief 设置笛卡尔空间阻抗阻尼系数，笛卡尔阻抗运动时生效。
    * @param[in] factor 
    * @param[out] ec 错误码
    */
   void setCartesianImpedanceDamp(const std::array<double, 6> &factor, error_code &ec) noexcept;

   /**
    * @brief 设置机器人控制器的滤波截止频率，用来平滑指令。允许的范围: 1 ~ 1000Hz, 建议设置为10 ~ 100Hz。
    * @note 1) 不调用本接口时，SDK 会在 startMove() 之前自动按 50 / 50 / 50 Hz 设置一次底层滤波；
    *       2) 调用过本接口则以调用值为准，再次调用会覆盖上一次的设定值；
    *       3) 建议在 startMove() 之前设置， startMove() 之后再设可能不生效。
    * @param[in] jointFrequency 关节位置的滤波截止频率，单位: Hz
    * @param[in] cartesianFrequency 笛卡尔空间位置的滤波截止频率，单位: Hz
    * @param[in] torqueFrequency 关节力矩的滤波截止频率，单位: Hz
    * @param[out] ec 错误码
    */
   void setFilterFrequency(double jointFrequency, double cartesianFrequency, double torqueFrequency, error_code &ec) noexcept;

   /**
    * @brief 设置末端期望力, 在笛卡尔空间阻抗运动时生效
    * @param[in] torque 笛卡尔空间末端期望力, 允许的范围为 { ±60, ±60, ±60, ±30, ±30, ±30 }, 单位: N, N·m
    * @param[out] ec 错误码
    */
   void setCartesianImpedanceDesiredTorque(const std::array<double, 6> &torque, error_code &ec) noexcept;

   /**
    * @brief 设置滤波参数
    * @param[in] frequency 允许的范围 1 ~ 1000Hz
    * @param[out] ec 错误码
    */
   void setTorqueFilterCutOffFrequency(double frequency, error_code &ec) noexcept;

   /**
    * @brief 设置机器人力控坐标系
    * @param[in] frame 力控坐标系相对于法兰坐标系的变换矩阵
    * @param[in] type 类别, 指定哪个坐标系为力控任务坐标系, 支持:
    *     1) 世界坐标系 FrameType::world;
    *     2) 工具坐标系 FrameType::tool;
    *     3) 路径坐标系 FrameType::path (力控任务坐标系需要跟踪轨迹变化的过程)
    * @param[out] ec 错误码
    */
   void setFcCoor(const std::array<double, 16> &frame, FrameType type, error_code &ec) noexcept;

   /**
    * @brief 设置碰撞检测阈值。
    * 碰撞检测只在位置控制时生效，力控时不生效。若检测到碰撞，控制器会下发下电指令，电机抱闸吸合下使能。
    * @param[in] torqueThresholds 关节碰撞检测阈值, 单位N。
    * xMateErPro机型最大值为 { 75, 75, 60, 45, 30, 30, 20 }，
    * 其他机型最大值为{ 75, 75, 45, 30, 30, 20 }
    * 5轴机型最大值为{ 75, 75, 45, 30, 20 }
    * @param[out] ec 错误码
    */
   void setCollisionBehaviour(const std::array<double, DoF> &torqueThresholds, error_code &ec) noexcept;

 };

 /**
  * @class RtMotionControlIndustrial
  * @brief 工业机型实时模式运动控制类
  * @tparam DoF 轴数
  */
 template <unsigned short DoF>
 class XCORE_API RtMotionControlIndustrial: public RtMotionControl<WorkType::industrial, DoF> {
  public:
   using RtMotionControl<WorkType::industrial, DoF>::RtMotionControl;
 };

}
#endif //ROKAEAPI_ROKAE_MOTION_CONTROL_RT_H_
