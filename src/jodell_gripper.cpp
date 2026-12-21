#include "rokae_ros2_control/jodell_gripper.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <thread>
#include <chrono>
#include <system_error>
#include <utility>

namespace rokae_ros2_control {

std::string JodellGripper::detectGripperJoint(const std::vector<hardware_interface::ComponentInfo>& joints) {
    for (const auto& joint : joints) {
        // 检查关节名称中是否包含 gripper 或 hand
        std::string joint_name_lower = joint.name;
        std::transform(joint_name_lower.begin(), joint_name_lower.end(), 
                      joint_name_lower.begin(), tolower);
        
        if (joint_name_lower.find("gripper") != std::string::npos || 
            joint_name_lower.find("hand") != std::string::npos) {
            // 这是夹爪关节
            return joint.name;
        }
    }
    
    return "";  // 未检测到夹爪
}

JodellGripper::JodellGripper(
    rclcpp::Logger logger,
    rclcpp::Clock::SharedPtr clock,
    const std::string& joint_name,
    double normalized_torque,
    double normalized_velocity)
    : logger_(std::move(logger))
    , clock_(std::move(clock))
    , joint_name_(joint_name)
    , command_torque_(static_cast<int>(
          std::clamp(normalized_torque, 0.0, 1.0) * 255.0))
    , command_velocity_(static_cast<int>(
          std::clamp(normalized_velocity, 0.0, 1.0) * 255.0))
    , last_command_{255, command_torque_, command_velocity_, 0.0}
{}

void JodellGripper::setToolDynamics(double normalized_torque, double normalized_velocity) {
    const int next_torque = static_cast<int>(std::clamp(normalized_torque, 0.0, 1.0) * 255.0);
    const int next_velocity = static_cast<int>(std::clamp(normalized_velocity, 0.0, 1.0) * 255.0);
    std::lock_guard lock(queue_mutex_);
    command_torque_ = next_torque;
    command_velocity_ = next_velocity;
}

JodellGripper::~JodellGripper() { stop(); }

void JodellGripper::stop() {
    // 停止后台线程
    {
        std::lock_guard lock(queue_mutex_);
        thread_running_ = false;
        initialized_.store(false, std::memory_order_release);
    }
    queue_cv_.notify_all();
    
    // 等待线程结束
    if (command_thread_.joinable()) {
        command_thread_.join();
    }
    // The worker may have been inside an SDK call. Clear its robot pointer only
    // after joining; the owner can now safely disconnect/destroy that robot.
    robot_ptr_ = nullptr;
    {
        std::lock_guard lock(queue_mutex_);
        pending_command_.reset();
        in_flight_.reset();
        failed_command_.reset();
        retry_delay_slots_ = reads_remaining_ = 0;
    }
    {
        std::lock_guard lock(status_mutex_);
        background_status_valid_ = false;
    }
}


bool JodellGripper::initialize(rokae::ArRobot& robot) {
    using Clock = std::chrono::steady_clock;
    stop();

    // 保存机器人对象指针，供后台线程使用
    robot_ptr_ = &robot;

    uint8_t init_status = 0;
    bool init_finished = false;
    bool init_status_read = false;
    auto last_transaction_start = Clock::now();
    for (int attempt = 1; attempt <= INIT_STATUS_READ_ATTEMPTS; ++attempt) {
        last_transaction_start = Clock::now();
        if (gripGetInitStatus(robot, init_status, init_finished)) {
            init_status_read = true;
            break;
        }
        if (attempt < INIT_STATUS_READ_ATTEMPTS) {
            std::this_thread::sleep_until(
                last_transaction_start + COMMUNICATION_INTERVAL);
        }
    }

    if (!init_status_read) {
        RCLCPP_ERROR(logger_,
                     "Unable to determine Jodell initialization state after %d attempts; "
                     "initialization command will not be sent",
                     INIT_STATUS_READ_ATTEMPTS);
        return false;
    }

    if (init_finished) {
        RCLCPP_INFO(logger_, "Jodell gripper is already initialized");
    }

    if (!init_finished) {
        std::this_thread::sleep_until(last_transaction_start + COMMUNICATION_INTERVAL);
        if (!gripInit(robot)) {
            return false;
        }

        const auto deadline =
            Clock::now() + std::chrono::milliseconds(INIT_TIMEOUT_MS);
        uint8_t previous_status = 0xff;
        while (Clock::now() < deadline) {
            last_transaction_start = Clock::now();
            if (gripGetInitStatus(robot, init_status, init_finished)) {
                if (init_status != previous_status) {
                    RCLCPP_INFO(logger_, "Jodell initialize status: %u", init_status);
                    previous_status = init_status;
                }
                if (init_finished) {
                    std::this_thread::sleep_until(
                        last_transaction_start + COMMUNICATION_INTERVAL);
                    break;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(INIT_POLL_INTERVAL_MS));
        }

        if (!init_finished) {
            RCLCPP_ERROR(logger_, "Jodell initialization timed out after %d ms", INIT_TIMEOUT_MS);
            return false;
        }
    } else {
        std::this_thread::sleep_until(last_transaction_start + COMMUNICATION_INTERVAL);
    }

    // 这里只读取实际位置来同步ROS状态和命令基准，不发送初始位置命令。
    std::vector<int> robot_stats;
    last_transaction_start = Clock::now();
    if (gripGetStatus(robot, robot_stats)) {
        updateStatusFromRegisters(robot_stats);
        copyStatusSnapshot();
    } else {
        RCLCPP_WARN(logger_,
                    "Unable to read Jodell position after initialization; keeping previous state");
    }
    // Never replay a failed target from a previous activation, even if FC04 failed.
    position_command_ = physical_position_;
    {
        std::lock_guard lock(queue_mutex_);
        const int pos = static_cast<int>(std::lround((1.0 - position_) * 255));
        last_command_ = {pos, command_torque_, command_velocity_, physical_position_};
    }

    // 防止后台线程在最终状态读取后立即发起下一笔事务。
    std::this_thread::sleep_until(last_transaction_start + COMMUNICATION_INTERVAL);
    initialized_.store(true, std::memory_order_release);
    thread_running_ = true;
    try {
        command_thread_ = std::thread(&JodellGripper::commandThreadFunction, this);
    } catch (const std::exception& e) {
        stop();
        RCLCPP_ERROR(logger_, "Failed to start Jodell worker: %s", e.what());
        return false;
    }
    RCLCPP_INFO(logger_, "Jodell gripper initialization succeeded");
    return true;
}

bool JodellGripper::readStatusPeriodic() {
    if (!initialized_) {
        return false;
    }

    // Modbus读取由后台线程执行；ros2_control线程只复制完整快照，避免
    // controller_manager与通信线程同时访问导出的状态变量。
    return copyStatusSnapshot();
}

bool JodellGripper::writeCommandPeriodic() {
    if (!initialized_ || !std::isfinite(position_command_)) return false;
    const double position = std::clamp(position_command_, 0.0, MAX_OPENING_DISTANCE);
    const int pos_set = 255 - static_cast<int>(position / MAX_OPENING_DISTANCE * 255);
    {
        std::lock_guard lock(queue_mutex_);
        if (!initialized_) return false;
        const Command target{pos_set, command_torque_, command_velocity_, position};
        // A return to the active target cancels any newer, unsent target.
        // After a lost reply even the previous acknowledged position may need restoring.
        if (in_flight_ ? in_flight_->matches(target)
                       : (!failed_command_ && last_command_.matches(target))) {
            pending_command_.reset();
            return false;
        }
        if (pending_command_ && pending_command_->matches(target)) return false;
        pending_command_ = target;
    }
    queue_cv_.notify_one();
    return true;
}

bool JodellGripper::gripInit(rokae::ArRobot& robot) {
    using Clock = std::chrono::steady_clock;
    std::error_code ec;
    
    // 第一步：写入 0x00 初始化
    int num_write = 1;
    std::vector<int> init_set = {0x00};
    const auto reset_start = Clock::now();
    robot.XPRWModbusRTUReg(SLAVE_ADDRESS, INIT_FUNC_CODE, INIT_REG_ADDR, "int16", 
                           num_write, init_set, false, ec);
    RCLCPP_INFO(logger_, "Jodell初始化执行结果 1: %d, %d", ec.value(), init_set[0]);
    if (ec) {
        RCLCPP_ERROR(logger_, "Failed to reset Jodell initialization: %s", ec.message().c_str());
        return false;
    }

    std::this_thread::sleep_until(reset_start + COMMUNICATION_INTERVAL);

    // 第二步：写入 0x01 启动初始化
    std::vector<int> init_set_up = {0x01};
    const auto activate_start = Clock::now();
    robot.XPRWModbusRTUReg(SLAVE_ADDRESS, INIT_FUNC_CODE, INIT_REG_ADDR, "int16", 
                           num_write, init_set_up, false, ec);
    RCLCPP_INFO(logger_, "Jodell初始化执行结果 2: %d, %d", ec.value(), init_set_up[0]);
    if (ec) {
        RCLCPP_ERROR(logger_, "Failed to start Jodell initialization: %s", ec.message().c_str());
        return false;
    }

    std::this_thread::sleep_until(activate_start + COMMUNICATION_INTERVAL);
    return true;
}

bool JodellGripper::gripMove(rokae::ArRobot& robot, int trq_set, int vel_set, int pos_set) {
    std::error_code ec;
    
    // 构建控制数据
    std::vector<int> trq_set_vec;
    uint16_t trigger = 0x09;
    uint16_t position = pos_set << 8;
    uint16_t speed_force = trq_set << 8 | vel_set;
    trq_set_vec.push_back(trigger);
    trq_set_vec.push_back(position);
    trq_set_vec.push_back(speed_force);

    int num_write = 3;
    robot.XPRWModbusRTUReg(SLAVE_ADDRESS, INIT_FUNC_CODE, INIT_REG_ADDR, "int16", 
                           num_write, trq_set_vec, false, ec);
    // RG75 can start moving even when the first write returns General failure (-1).
    if (ec.value() == -1) {
        bool retry;
        {
            std::lock_guard lock(queue_mutex_);
            retry = failed_command_ && in_flight_ && failed_command_->matches(*in_flight_);
        }
        if (!retry) {
            RCLCPP_DEBUG(logger_, "Jodell initial write not acknowledged (pos=%d): %s",
                         pos_set, ec.message().c_str());
            return false;
        }
    }
    if (ec) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
                             "Jodell write not acknowledged (pos=%d): %s",
                             pos_set, ec.message().c_str());
    }
    return !ec;
}

bool JodellGripper::gripGetInitStatus(
    rokae::ArRobot& robot, uint8_t& init_get, bool& init_finished) {
    std::error_code ec;
    int num_read = 1;
    std::vector init_get_vec = {-1};
    
    robot.XPRWModbusRTUReg(SLAVE_ADDRESS, STATUS_FUNC_CODE, STATUS_REG_ADDR, "int16", 
                           num_read, init_get_vec, false, ec);
    if (ec) {
        init_finished = false;
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
                             "Failed to read Jodell initialization status: %s",
                             ec.message().c_str());
        return false;
    }

    init_get = static_cast<uint8_t>(init_get_vec[0] & 0xff);
    
    int bit4 = init_get >> 4 & 1;
    int bit5 = init_get >> 5 & 1;
    
    // 合并为整数：bit5 作为高位，bit4 作为低位
    int result = (bit5 << 1) | bit4;
    init_finished = (result == 3);
    return true;
}

bool JodellGripper::gripGetStatus(rokae::ArRobot& robot, std::vector<int>& robot_stats) {
    std::error_code ec;
    int num_read = 3;
    robot_stats = {-1, -1, -1};
    
    robot.XPRWModbusRTUReg(SLAVE_ADDRESS, STATUS_FUNC_CODE, STATUS_REG_ADDR, "int16", 
                           num_read, robot_stats, false, ec);
    if (ec) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
                             "Failed to read Jodell state: %s", ec.message().c_str());
        return false;
    }
    return true;
}

void JodellGripper::updateStatusFromRegisters(const std::vector<int>& robot_stats) {
    if (robot_stats.size() < 3) {
        return;
    }

    const uint8_t new_status_byte = static_cast<uint8_t>(robot_stats[0] & 0xff);
    const int pos_now_get = (robot_stats[1] >> 8) & 0xff;
    const uint8_t new_error_code = static_cast<uint8_t>(robot_stats[1] & 0xff);
    const int new_velocity = robot_stats[2] & 0xff;
    const int raw_force = (robot_stats[2] >> 8) & 0xff;
    const double new_position = 1.0 - (static_cast<double>(pos_now_get) / 255.0);
    const double new_physical_position = new_position * MAX_OPENING_DISTANCE;
    const bool new_stopped = ((new_status_byte >> 3) & 1) == 0;
    const uint8_t object_status = (new_status_byte >> 6) & 0x03;
    const bool object_detected = object_status == 0x01 || object_status == 0x02;
    
    StatusSnapshot snapshot;
    snapshot.position = new_position;
    snapshot.physical_position = new_physical_position;
    snapshot.velocity = static_cast<double>(new_velocity);
    // RG75 register 2 high byte is the configured/raw force byte, not a reliable
    // continuous contact force. Expose effort as a contact flag decoded from
    // the gripper object-status bits so adaptive force feedback only triggers
    // on actual object detection.
    snapshot.effort = object_detected ? 1.0 : 0.0;
    snapshot.stopped = new_stopped;
    snapshot.status_byte = new_status_byte;
    snapshot.error_code = new_error_code;

    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        background_status_ = snapshot;
        background_status_valid_ = true;
    }
    (void)raw_force;
}

bool JodellGripper::copyStatusSnapshot() {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (!background_status_valid_) {
        return false;
    }

    position_ = background_status_.position;
    physical_position_ = background_status_.physical_position;
    velocity_ = background_status_.velocity;
    effort_ = background_status_.effort;
    stopped_ = background_status_.stopped;
    status_byte_ = background_status_.status_byte;
    error_code_ = background_status_.error_code;
    return true;
}

bool JodellGripper::readStatusInternal(rokae::ArRobot& robot) {
    std::vector<int> robot_stats;
    if (!gripGetStatus(robot, robot_stats)) {
        return false;
    }
    updateStatusFromRegisters(robot_stats);
    return true;
}

void JodellGripper::readStatusInBackground() {
    if (!initialized_.load(std::memory_order_acquire) || robot_ptr_ == nullptr) {
        return;
    }
    
    try {
        if (!readStatusInternal(*robot_ptr_)) {
            return;
        }
        StatusSnapshot snapshot;
        {
            std::lock_guard<std::mutex> lock(status_mutex_);
            if (!background_status_valid_) {
                return;
            }
            snapshot = background_status_;
        }
        RCLCPP_DEBUG_THROTTLE(
            logger_,
            *clock_,
            1000,
            "Gripper state: position=%.6f m (normalized=%.3f), force=%.0f, velocity=%.0f, status=0x%02x, error=0x%02x",
            snapshot.physical_position,
            snapshot.position,
            snapshot.effort,
            snapshot.velocity,
            snapshot.status_byte,
            snapshot.error_code
        );
    } catch (const std::exception& e) {
        RCLCPP_ERROR_THROTTLE(
            logger_,
            *clock_,
            2000,
            "Failed to read gripper state in background: %s", e.what()
        );
    }
}

bool JodellGripper::takeCommandLocked(Command& cmd) {
    // Use backoff slots for FC04 reads. A changed target can go immediately.
    if (reads_remaining_ > 0) {
        --reads_remaining_;
        if (!pending_command_ || failed_command_->matches(*pending_command_)) return false;
    }
    if (!pending_command_ || in_flight_) return false;
    cmd = *pending_command_;
    in_flight_ = cmd;
    pending_command_.reset();
    return true;
}

void JodellGripper::finishCommand(bool acknowledged) {
    std::lock_guard lock(queue_mutex_);
    if (!in_flight_) return;
    if (acknowledged) {
        last_command_ = *in_flight_;
        failed_command_.reset();
        retry_delay_slots_ = reads_remaining_ = 0;
    } else {
        retry_delay_slots_ = failed_command_ && failed_command_->matches(*in_flight_)
            ? std::min(2 * retry_delay_slots_, MAX_RETRY_DELAY_SLOTS) : 1;
        reads_remaining_ = retry_delay_slots_;
        failed_command_ = *in_flight_;
    }
    // Only the next control cycle can resubmit a failed target. Keep any newer pending one.
    in_flight_.reset();
}

void JodellGripper::commandThreadFunction() {
    using Clock = std::chrono::steady_clock;
    auto next_transaction_time = Clock::now();
    
    while (thread_running_) {
        Command cmd;
        bool has_command = false;

        // 所有运行期Modbus事务按15Hz限频。新命令可以唤醒线程，但不能
        // 绕过下一个事务槽，以保证相邻事务的开始时间至少间隔66.667ms。
        {
            std::unique_lock lock(queue_mutex_);
            while (thread_running_ && Clock::now() < next_transaction_time) {
                queue_cv_.wait_until(lock, next_transaction_time);
            }

            if (!thread_running_) {
                break;
            }

            has_command = takeCommandLocked(cmd);
        }

        const auto transaction_start = Clock::now();
        if (initialized_.load(std::memory_order_acquire) && robot_ptr_ != nullptr) {
            if (has_command) {
                bool acknowledged = false;
                try {
                    acknowledged = gripMove(*robot_ptr_, cmd.trq_set, cmd.vel_set, cmd.pos_set);
                } catch (const std::exception& e) {
                    RCLCPP_ERROR_THROTTLE(logger_, *clock_, 1000,
                                          "Jodell write failed: %s", e.what());
                }
                finishCommand(acknowledged);
            } else {
                readStatusInBackground();
            }
        }

        next_transaction_time = transaction_start + COMMUNICATION_INTERVAL;
    }
}

void JodellGripper::exportStateInterfaces(std::vector<hardware_interface::StateInterface::ConstSharedPtr>& state_interfaces) {
    state_interfaces.push_back(
        std::make_shared<hardware_interface::StateInterface>(
            joint_name_, hardware_interface::HW_IF_POSITION, getPositionPtr()));

    state_interfaces.push_back(
        std::make_shared<hardware_interface::StateInterface>(
            joint_name_, hardware_interface::HW_IF_VELOCITY, getVelocityPtr()));

    state_interfaces.push_back(
        std::make_shared<hardware_interface::StateInterface>(
            joint_name_, hardware_interface::HW_IF_EFFORT, getEffortPtr()));
}

void JodellGripper::exportCommandInterfaces(std::vector<hardware_interface::CommandInterface::SharedPtr>& command_interfaces) {
    command_interfaces.push_back(
        std::make_shared<hardware_interface::CommandInterface>(
            joint_name_, hardware_interface::HW_IF_POSITION, getPositionCommandPtr()));
}

} // namespace rokae_ros2_control
