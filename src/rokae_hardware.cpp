#include "rokae_ros2_control/rokae_hardware.h"
#include "rokae_ros2_control/ag2f90d_gripper.h"
#include "rokae_ros2_control/changingtek_model.h"
#include "rokae_ros2_control/jodell_gripper.h"
#include "rokae_ros2_control/erg32_gripper.h"
#include "rokae_ros2_control/linkerhand.h"
#include "gravity_orientation.h"
#include "cartesian_impedance.h"
#include "shutdown_guard.h"
#include "startup_reset.h"
#include <pluginlib/class_list_macros.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <sstream>
#include <iomanip>
#include <type_traits>
#include <chrono>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <pthread.h>
#include <sched.h>
#include <stdexcept>

namespace rokae_ros2_control {
    namespace {
        constexpr double kRealtimeControlDt = 0.001;
        constexpr double kEpsilon = 1.0e-9;
        constexpr bool kSdkFilterLimitEnable = true;
        constexpr int kSdkFilterLimit = 1000;
        constexpr int kSdkFilterJointFrequency = 10;
        constexpr int kSdkFilterCartesianFrequency = 10;
        constexpr int kSdkFilterTorqueFrequency = 10;
        constexpr auto kStateSnapshotMaxAge = std::chrono::milliseconds(50);

        using GravityPose = geometry_msgs::msg::PoseStamped;
        constexpr auto kGravityStartupTimeout = std::chrono::seconds(5);
        constexpr char kBodyGravityRoot[] = "base_footprint";
        constexpr char kBodyGravityTip[] = "arm_base";

        std::optional<detail::GravityObservation> gravityObservation(
            const geometry_msgs::msg::Quaternion& q, const builtin_interfaces::msg::Time& stamp) {
            const auto orientation = detail::normalizedGravityPose(Eigen::Quaterniond(q.w, q.x, q.y, q.z));
            if (!orientation || stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
                (stamp.sec == 0 && stamp.nanosec == 0)) {
                return std::nullopt;
            }
            return detail::GravityObservation{*orientation,
                static_cast<std::int64_t>(stamp.sec) * 1000000000 + stamp.nanosec,
                std::chrono::steady_clock::now()};
        }

        // Activation can run on the normal ROS executor. Spin just this separate,
        // non-auto-added callback group so the preflight cannot wait on itself.
        class StartupGravityReader {
        public:
            StartupGravityReader(const rclcpp::Node::SharedPtr& node, const std::string& topic)
                : node_(node), context_(node_->get_node_base_interface()->get_context()),
                  group_(node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false)),
                  executor_(executorOptions(context_)) {
                rclcpp::SubscriptionOptions options;
                options.callback_group = group_;
                subscription_ = node_->create_subscription<GravityPose>(
                    topic, rclcpp::QoS(1),
                    [this](const GravityPose& pose) {
                        const auto observation = gravityObservation(pose.pose.orientation, pose.header.stamp);
                        if (observation) {
                            gate_.observe(*observation, node_->now().nanoseconds());
                        } else {
                            gate_.reset();
                        }
                    }, options);
                executor_.add_callback_group(group_, node_->get_node_base_interface());
            }

            detail::GravityObservation waitStable(const char* stage) {
                using Clock = std::chrono::steady_clock;
                const auto deadline = Clock::now() + kGravityStartupTimeout;
                while (rclcpp::ok(context_) && Clock::now() < deadline) {
                    executor_.spin_some();
                    if (const auto sample = gate_.ready(node_->now().nanoseconds(), Clock::now())) {
                        return *sample;
                    }
                    executor_.spin_once(std::chrono::milliseconds(20));
                }
                throw std::runtime_error(std::string("No fresh, stable arm_base pose ") + stage);
            }

        private:
            static rclcpp::ExecutorOptions executorOptions(const rclcpp::Context::SharedPtr& context) {
                rclcpp::ExecutorOptions options;
                options.context = context;
                return options;
            }

            rclcpp::Node::SharedPtr node_;
            rclcpp::Context::SharedPtr context_;
            rclcpp::CallbackGroup::SharedPtr group_;
            detail::GravityStartupGate gate_;
            rclcpp::Subscription<GravityPose>::SharedPtr subscription_;
            rclcpp::executors::SingleThreadedExecutor executor_;
        };

        using Mode = rokae::RtControllerMode;

        std::optional<Mode> parseControlMode(const std::string &mode) {
            std::string normalized = mode;
            std::transform(normalized.begin(), normalized.end(), normalized.begin(),
                           [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            normalized.erase(
                std::remove_if(normalized.begin(), normalized.end(),
                               [](unsigned char c) { return std::isspace(c) || c == '-'; }),
                normalized.end());

            if (normalized == "POSITION") return Mode::jointPosition;
            if (normalized == "JOINT_IMPEDANCE" || normalized == "JOINTIMPEDANCE") {
                return Mode::jointImpedance;
            }
            if (normalized == "CARTESIAN_IMPEDANCE" || normalized == "CARTESIANIMPEDANCE") {
                return Mode::cartesianImpedance;
            }
            return std::nullopt;
        }

        const char *controlModeName(Mode mode) {
            switch (mode) {
                case Mode::jointPosition: return "POSITION";
                case Mode::jointImpedance: return "JOINT_IMPEDANCE";
                case Mode::cartesianImpedance: return "CARTESIAN_IMPEDANCE";
                default: return "UNKNOWN";
            }
        }

        constexpr char kControlModeError[] = "ctrl_mode must be POSITION, JOINT_IMPEDANCE or CARTESIAN_IMPEDANCE";
        constexpr char kCartesianImpedanceError[] =
            "cartesian_impedance must have six finite positive values [X,Y,Z,Rx,Ry,Rz] "
            "with maxima [3000,3000,3000,300,300,300]";

        std::vector<double> parseDoubleArrayLoose(
            const std::string &str,
            const std::vector<double> &default_value) {
            if (str.empty()) {
                return default_value;
            }

            std::string cleaned = str;
            cleaned.erase(std::remove(cleaned.begin(), cleaned.end(), '['), cleaned.end());
            cleaned.erase(std::remove(cleaned.begin(), cleaned.end(), ']'), cleaned.end());
            std::replace(cleaned.begin(), cleaned.end(), ',', ' ');

            std::istringstream iss(cleaned);
            std::vector<double> values;
            double value = 0.0;
            while (iss >> value) {
                values.push_back(value);
            }
            return values.empty() ? default_value : values;
        }

        std::string detectGripperJoint(const std::vector<hardware_interface::ComponentInfo>& joints) {
            for (const auto& joint : joints) {
                std::string joint_name_lower = joint.name;
                std::transform(joint_name_lower.begin(),
                               joint_name_lower.end(),
                               joint_name_lower.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

                if (joint_name_lower.find("gripper") != std::string::npos ||
                    joint_name_lower.find("hand") != std::string::npos) {
                    return joint.name;
                }
            }

            return "";
        }

        bool gripperJointIsRight(const std::string &joint_name) {
            std::string lower = joint_name;
            std::transform(lower.begin(), lower.end(), lower.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return lower.find("right") != std::string::npos;
        }

        double clampToolParam(double value) {
            return std::clamp(value, 0.0, 1.0);
        }
    } // namespace

    int RokaeHardware::DoubleSFilter::sign(double value) {
        if (value > kEpsilon) {
            return 1;
        }
        if (value < -kEpsilon) {
            return -1;
        }
        return 0;
    }

    void RokaeHardware::DoubleSFilter::reset(
        double position, double velocity, double acceleration) {
        q = position;
        qd = velocity;
        qdd = acceleration;
    }

    double RokaeHardware::DoubleSFilter::updateTo(
        double target_position, double target_velocity, double target_acceleration) {
        const double jerk = getJerk(target_position, target_velocity, target_acceleration);
        const double next_acceleration = qdd + dt * jerk;
        const double next_velocity = qd + dt * 0.5 * (next_acceleration + qdd);
        q += dt * 0.5 * (next_velocity + qd);
        qd = next_velocity;
        qdd = next_acceleration;
        return q;
    }

    double RokaeHardware::DoubleSFilter::getJerk(
        double target_position, double target_velocity, double target_acceleration) const {
        const double jerk = std::max(std::abs(jerk_limit), kEpsilon);
        const double ek = (q - target_position) / jerk;
        const double ek_1 = (qd - target_velocity) / jerk;
        const double ek_2 = (qdd - target_acceleration) / jerk;
        const double e_min_1 = (v_min - target_velocity) / jerk;
        const double e_max_1 = (v_max - target_velocity) / jerk;
        const double e_min_2 = (a_min - target_acceleration) / jerk;
        const double e_max_2 = (a_max - target_acceleration) / jerk;

        const double delta = ek_1 + (ek_2 * std::abs(ek_2)) / 2.0;
        const int s_delta = sign(delta);
        const double sqrt_arg = std::max(
            0.0,
            2.0 * std::pow((ek_2 * ek_2) + 2.0 * ek_1 * static_cast<double>(s_delta), 3.0));
        const double sigma =
            ek + ek_1 * ek_2 * static_cast<double>(s_delta) -
            (std::pow(ek_2, 3.0) * (1.0 - 3.0 * std::abs(s_delta))) / 6.0 +
            static_cast<double>(s_delta) * std::sqrt(sqrt_arg) / 4.0;

        const double max_accel_error = std::abs(e_max_2) > kEpsilon ? e_max_2 : kEpsilon;
        const double min_accel_error = std::abs(e_min_2) > kEpsilon ? e_min_2 : -kEpsilon;
        const double positive_brake = (ek_2 * ek_2) - 2.0 * ek_1;
        const double negative_brake = (ek_2 * ek_2) + 2.0 * ek_1;
        const double nu_p =
            ek - max_accel_error * positive_brake / 4.0 -
            (positive_brake * positive_brake) / (8.0 * max_accel_error) -
            ek_2 * (3.0 * ek_1 - (ek_2 * ek_2)) / 3.0;
        const double nu_n =
            ek - min_accel_error * negative_brake / 4.0 -
            (negative_brake * negative_brake) / (8.0 * min_accel_error) +
            ek_2 * (3.0 * ek_1 + (ek_2 * ek_2)) / 3.0;

        double sigma_limited = sigma;
        if (ek_2 <= e_max_2 && ek_1 <= (ek_2 * ek_2) / 2.0 - (e_max_2 * e_max_2)) {
            sigma_limited = nu_p;
        } else if (ek_2 >= e_min_2 && ek_1 >= (e_min_2 * e_min_2) - (ek_2 * ek_2) / 2.0) {
            sigma_limited = nu_n;
        }

        const int sigma_sign = sign(sigma_limited);
        const double control =
            -jerk * sign(
                sigma_limited +
                (1.0 - std::abs(sigma_sign)) *
                    (delta + (1.0 - std::abs(s_delta)) * ek_2));

        return std::max(
            velocityControl(e_min_2, e_max_2, ek_2, ek_1, e_min_1),
            std::min(control, velocityControl(e_min_2, e_max_2, ek_2, ek_1, e_max_1)));
    }

    double RokaeHardware::DoubleSFilter::accelControl(
        double error_acceleration, double acceleration_limit) const {
        return -std::abs(jerk_limit) * sign(error_acceleration - acceleration_limit);
    }

    double RokaeHardware::DoubleSFilter::velocityBoundary(
        double error_acceleration, double error_velocity, double velocity_limit) const {
        const double delta_v =
            error_acceleration * std::abs(error_acceleration) +
            2.0 * (error_velocity - velocity_limit);
        return -std::abs(jerk_limit) *
               sign(delta_v + (1.0 - std::abs(sign(delta_v))) * error_acceleration);
    }

    double RokaeHardware::DoubleSFilter::velocityControl(
        double min_error_acceleration,
        double max_error_acceleration,
        double error_acceleration,
        double error_velocity,
        double velocity_limit) const {
        return std::max(
            accelControl(error_acceleration, min_error_acceleration),
            std::min(
                velocityBoundary(error_acceleration, error_velocity, velocity_limit),
                accelControl(error_acceleration, max_error_acceleration)));
    }

    namespace {
        std::mutex startup_group_mutex;
        std::vector<RokaeHardware*> startup_members;
    }

    void RokaeHardware::registerStartupGroup() {
        std::lock_guard<std::mutex> lock(startup_group_mutex);
        if (std::find(startup_members.begin(), startup_members.end(), this) == startup_members.end()) {
            startup_members.push_back(this);
        }
    }

    void RokaeHardware::unregisterStartupGroup() {
        std::lock_guard<std::mutex> lock(startup_group_mutex);
        startup_members.erase(std::remove(startup_members.begin(), startup_members.end(), this), startup_members.end());
    }

    void RokaeHardware::rollbackStartupGroup() {
        shutdownRobot(true);
    }

    RokaeHardware::RokaeHardware() = default;

    RokaeHardware::~RokaeHardware() {
        unregisterStartupGroup();
        shutdownRobot();
    }

    hardware_interface::CallbackReturn RokaeHardware::on_init(
        const hardware_interface::HardwareComponentInterfaceParams &params) {
        if (SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
            return hardware_interface::CallbackReturn::ERROR;
        }

        // 解析 URDF 配置的关节（直接从 params 读取）
        for (const auto &joint: params.hardware_info.joints) {
            joint_names_.push_back(joint.name);
        }

        // 初始化关节数据存储（根据实际配置的关节数量）
        int joint_count = static_cast<int>(joint_names_.size());
        joint_positions_.resize(joint_count, 0.0);
        joint_velocities_.resize(joint_count, 0.0);
        joint_efforts_.resize(joint_count, 0.0);
        joint_position_commands_.resize(joint_count, 0.0);

        // 初始化插值相关变量

        // 读取配置参数的辅助函数（直接从 params 读取）
        // 支持不同类型的参数读取，自动进行类型转换
        const auto get_hardware_parameter = [&params](const std::string &parameter_name, const auto &default_value) {
            if (auto it = params.hardware_info.hardware_parameters.find(parameter_name);
                it != params.hardware_info.hardware_parameters.end()) {
                if constexpr (std::is_same_v<std::decay_t<decltype(default_value)>, std::string>) {
                    return it->second;
                } else if constexpr (std::is_same_v<std::decay_t<decltype(default_value)>, bool>) {
                    return (it->second == "true" || it->second == "1");
                } else if constexpr (std::is_integral_v<std::decay_t<decltype(default_value)> >) {
                    return static_cast<std::decay_t<decltype(default_value)>>(std::stoi(it->second));
                } else if constexpr (std::is_floating_point_v<std::decay_t<decltype(default_value)> >) {
                    return static_cast<std::decay_t<decltype(default_value)>>(std::stod(it->second));
                }
            }
            return default_value;
        };

        // 读取配置参数
        arm_ip_ = get_hardware_parameter("arm_ip", std::string("192.168.1.160"));
        local_ip_ = get_hardware_parameter("local_ip", std::string("192.168.1.233"));
        const int cpu_affinity = get_hardware_parameter("cpu_affinity", -1);
        rt_cpu_affinity_ = get_hardware_parameter("rt_cpu_affinity", cpu_affinity);
        if (params.hardware_info.hardware_parameters.count("state_cpu_affinity")) {
            RCLCPP_WARN(get_node()->get_logger(),
                        "state_cpu_affinity is ignored; the SDK realtime loop owns state updates");
        }
        std::string command_filter_mode =
            get_hardware_parameter("command_filter_mode", std::string("double_s"));
        std::transform(command_filter_mode.begin(), command_filter_mode.end(), command_filter_mode.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        use_double_s_filter_ =
            !(command_filter_mode == "none" || command_filter_mode == "off" || command_filter_mode == "linear");
        command_filter_max_velocity_ =
            std::abs(get_hardware_parameter("command_filter_max_velocity", command_filter_max_velocity_));
        command_filter_max_acceleration_ =
            std::abs(get_hardware_parameter("command_filter_max_acceleration", command_filter_max_acceleration_));
        command_filter_max_jerk_ =
            std::abs(get_hardware_parameter("command_filter_max_jerk", command_filter_max_jerk_));

        const std::string gripper_joint_name = detectGripperJoint(params.hardware_info.joints);
        if (!gripper_joint_name.empty()) {
            std::string gripper_type = get_hardware_parameter("gripper_type", std::string("ag2f90_d"));
            std::transform(gripper_type.begin(), gripper_type.end(), gripper_type.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

            RCLCPP_INFO(get_node()->get_logger(),
                        "Detected Rokae gripper joint '%s', gripper_type=%s",
                        gripper_joint_name.c_str(),
                        gripper_type.c_str());

            const bool is_right_gripper = gripperJointIsRight(gripper_joint_name);
            const double tool_torque = clampToolParam(get_hardware_parameter(
                "tool_torque", 1.0));
            const double tool_velocity = clampToolParam(get_hardware_parameter(
                "tool_velocity", 1.0));

            if (gripper_type == "jodell" || gripper_type == "rg75" || gripper_type == "dual_rg75") {
                gripper_ = std::make_unique<JodellGripper>(
                    get_node()->get_logger(),
                    get_node()->get_clock(),
                    gripper_joint_name,
                    tool_torque,
                    tool_velocity);
            } else if (gripper_type == "erg32") {
                Erg32Gripper::Config config;
                config.slave_id = get_hardware_parameter("gripper_slave_id", 9);
                config.configure_xpanel = get_hardware_parameter("gripper_configure_xpanel", false);
                config.read_interval_ms = get_hardware_parameter("gripper_read_interval_ms", 100);
                config.feedback_timeout_ms = get_hardware_parameter("gripper_feedback_timeout_ms", 1000);
                config.activation_timeout_ms = get_hardware_parameter("gripper_activation_timeout_ms", 10000);
                config.normalized_torque = tool_torque;
                config.normalized_velocity = tool_velocity;
                try {
                    const auto names = erg32::orderedJoints(joint_names_);
                    if (joint_names_.size() != 9 ||
                        std::find(joint_names_.begin(), joint_names_.begin() + 7, names[0]) != joint_names_.begin() + 7 ||
                        std::find(joint_names_.begin(), joint_names_.begin() + 7, names[1]) != joint_names_.begin() + 7) {
                        throw std::invalid_argument("Expected 7 arm joints followed by 2 ERG32 joints");
                    }
                    gripper_ = std::make_unique<Erg32Gripper>(get_node()->get_logger(),
                        std::vector<std::string>{names[0], names[1]}, config);
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(get_node()->get_logger(), "Invalid ERG32 configuration: %s", e.what());
                    return hardware_interface::CallbackReturn::ERROR;
                }
            } else if (linkerhand::isSupported(gripper_type)) {
                LinkerHand::Config config;
                config.hand_type = gripper_type;
                config.right_hand = is_right_gripper;
                config.slave_id = get_hardware_parameter(
                    "hand_slave_id", is_right_gripper ? 0x27 : 0x28);
                config.configure_xpanel = get_hardware_parameter("hand_configure_xpanel", false);
                config.read_interval_ms = get_hardware_parameter("hand_read_interval_ms", 100);
                config.normalized_torque = tool_torque;
                config.normalized_velocity = tool_velocity;
                try {
                    const auto model = linkerhand::modelFor(gripper_type, is_right_gripper);
                    const auto hand_joints = linkerhand::orderedJoints(model, joint_names_);
                    // Export routines keep arm joints first and export hand interfaces separately.
                    if (joint_names_.size() != 7 + hand_joints.size()) {
                        throw std::invalid_argument("Expected 7 arm joints plus " +
                            std::to_string(hand_joints.size()) + " LinkerHand joints");
                    }
                    for (size_t i = 0; i < joint_names_.size(); ++i) {
                        const bool is_hand = std::find(hand_joints.begin(), hand_joints.end(),
                                                       joint_names_[i]) != hand_joints.end();
                        if (is_hand != (i >= 7)) {
                            throw std::invalid_argument("LinkerHand joints must follow the 7 arm joints");
                        }
                    }
                    gripper_ = std::make_unique<LinkerHand>(
                        get_node()->get_logger(), get_node()->get_clock(), hand_joints, config);
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(get_node()->get_logger(), "Invalid %s configuration: %s",
                                 gripper_type.c_str(), e.what());
                    return hardware_interface::CallbackReturn::ERROR;
                }
            } else if (const auto model = changingtek::modelFor(gripper_type)) {
                Ag2f90dGripper::Config config;
                config.model_name = model->name;
                config.close_pos = model->close_position;
                config.feedback_reg = model->feedback_register;
                config.max_velocity = model->max_velocity;
                config.max_torque = model->max_torque;
                config.slave_id = get_hardware_parameter("gripper_slave_id", 1);
                config.close_pos = get_hardware_parameter("gripper_close_pos", config.close_pos);
                config.max_opening_distance =
                    get_hardware_parameter("gripper_max_opening_distance", 0.09);
                config.configure_xpanel =
                    get_hardware_parameter("gripper_configure_xpanel", false);
                config.read_interval_ms =
                    get_hardware_parameter("gripper_read_interval_ms", 500);
                config.normalized_torque = tool_torque;
                config.normalized_velocity = tool_velocity;
                config.velocity_reg = get_hardware_parameter("gripper_velocity_reg", config.velocity_reg);
                config.torque_reg = get_hardware_parameter("gripper_torque_reg", config.torque_reg);
                config.acceleration_reg = get_hardware_parameter("gripper_acceleration_reg", config.acceleration_reg);
                config.deceleration_reg = get_hardware_parameter("gripper_deceleration_reg", config.deceleration_reg);
                config.default_acceleration =
                    get_hardware_parameter("gripper_default_acceleration", config.default_acceleration);
                config.default_deceleration =
                    get_hardware_parameter("gripper_default_deceleration", config.default_deceleration);
                config.feedback_reg =
                    get_hardware_parameter("gripper_feedback_reg", config.feedback_reg);
                gripper_ = std::make_unique<Ag2f90dGripper>(
                    get_node()->get_logger(),
                    get_node()->get_clock(),
                    gripper_joint_name,
                    config);
            } else {
                RCLCPP_ERROR(get_node()->get_logger(),
                             "Unsupported Rokae gripper_type '%s'; refusing to treat end-effector joints as arm joints",
                             gripper_type.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }
        } else if (linkerhand::isSupported(get_hardware_parameter("gripper_type", std::string{})) ||
                   get_hardware_parameter("gripper_type", std::string{}) == "erg32" ||
                   get_hardware_parameter("gripper_type", std::string{}) == "ERG32") {
            RCLCPP_ERROR(get_node()->get_logger(), "Multi-joint end effector configured without any hand joints");
            return hardware_interface::CallbackReturn::ERROR;
        }

        try {
            configureLoad(params);
        } catch (const std::exception &e) {
            RCLCPP_ERROR(get_node()->get_logger(), "Invalid load configuration: %s", e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }

        RCLCPP_INFO(get_node()->get_logger(), "Found %d joints in configuration", joint_count);

        // 计算机械臂关节数量（排除夹爪）
        int arm_joint_count = joint_count;
        if (gripper_) {
            arm_joint_count = joint_count - static_cast<int>(gripper_->getJointCount());
        }
        if (arm_joint_count != static_cast<int>(JointPositions{}.size())) {
            RCLCPP_ERROR(get_node()->get_logger(), "Expected seven Rokae arm joints, found %d", arm_joint_count);
            return hardware_interface::CallbackReturn::ERROR;
        }
        arm_joint_count_ = static_cast<size_t>(arm_joint_count);
        command_filters_.assign(arm_joint_count_, DoubleSFilter{});
        for (auto &filter : command_filters_) {
            filter.v_min = -command_filter_max_velocity_;
            filter.v_max = command_filter_max_velocity_;
            filter.a_min = -command_filter_max_acceleration_;
            filter.a_max = command_filter_max_acceleration_;
            filter.jerk_limit = command_filter_max_jerk_;
            filter.dt = kRealtimeControlDt;
        }

        // 初始化控制模式标志。启动模式只由 ctrl_mode 参数决定，默认 POSITION。
        std::fill(joint_impedance_.begin(), joint_impedance_.end(), 0.0);

        if (!declareControlParameters(params)) return hardware_interface::CallbackReturn::ERROR;
        declareVersionParameters();

        RCLCPP_INFO(get_node()->get_logger(), "==============================================");
        RCLCPP_INFO(get_node()->get_logger(), "RokaeHardware initialized successfully");
        RCLCPP_INFO(get_node()->get_logger(), "  Arm IP: %s", arm_ip_.c_str());
        RCLCPP_INFO(get_node()->get_logger(), "  Local IP: %s", local_ip_.c_str());
        RCLCPP_INFO(get_node()->get_logger(), "  SDK version: %s", sdk_version_.c_str());
        RCLCPP_INFO(get_node()->get_logger(), "  Number of joints: %d", joint_count);
        RCLCPP_INFO(get_node()->get_logger(), "  Control mode: %s", controlModeName(ctrl_mode_));
        RCLCPP_INFO(get_node()->get_logger(), "  CPU affinity: rt=%d", rt_cpu_affinity_);
        RCLCPP_INFO(get_node()->get_logger(),
                    "  Command filter: %s (v=%.3f rad/s, a=%.3f rad/s^2, j=%.3f rad/s^3)",
                    use_double_s_filter_ ? "double_s" : "off",
                    command_filter_max_velocity_,
                    command_filter_max_acceleration_,
                    command_filter_max_jerk_);
        RCLCPP_INFO(get_node()->get_logger(), "==============================================");

        // Loading a sibling must not change a robot's mode or start its UDP stream.
        // A later activation error can abort controller_manager without destructors.
        startup_group_ = get_hardware_parameter("startup_group", std::string("default"));
        if (get_hardware_parameter("dynamic_gravity_enabled", false)) {
            const auto source = get_hardware_parameter("gravity_pose_source", std::string{"external"});
            if (source == "external") {
                gravity_pose_source_ = GravityPoseSource::External;
                gravity_topic_ = get_hardware_parameter("gravity_pose_topic", std::string{});
                if (gravity_topic_.empty()) {
                    RCLCPP_ERROR(get_node()->get_logger(), "External dynamic gravity requires gravity_pose_topic");
                    return hardware_interface::CallbackReturn::ERROR;
                }
            } else if (source == "body") {
                gravity_pose_source_ = GravityPoseSource::BodyTf;
            } else {
                RCLCPP_ERROR(get_node()->get_logger(), "Unsupported gravity_pose_source: %s", source.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            }

            std::array<double, 3> mount{};
            std::string extra;
            std::istringstream mount_config(
                get_hardware_parameter("gravity_mount_rpy", std::string{}));
            if (!(mount_config >> mount[0] >> mount[1] >> mount[2]) || mount_config >> extra ||
                !std::all_of(mount.begin(), mount.end(), [](double x) { return std::isfinite(x); })) {
                RCLCPP_ERROR(get_node()->get_logger(), "Dynamic gravity requires gravity_mount_rpy (three radians)");
                return hardware_interface::CallbackReturn::ERROR;
            }

            gravity_mount_ = detail::gravityQuaternion(mount);
            get_node()->declare_parameter<bool>("gravity_update_enabled", true);
            if (gravity_pose_source_ == GravityPoseSource::External) {
                gravity_subscription_ = get_node()->create_subscription<GravityPose>(
                    gravity_topic_, rclcpp::QoS(1),
                    [this](const GravityPose& pose) { receiveGravityPose(pose); });
                RCLCPP_INFO(get_node()->get_logger(),
                            "External dynamic gravity: requiring stable startup pose on %s", gravity_topic_.c_str());
            } else {
                // Reuse the hardware node's executor; no extra TF thread or synchronous wait.
                gravity_tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_node()->get_clock());
                gravity_tf_listener_ = std::make_unique<tf2_ros::TransformListener>(
                    *gravity_tf_buffer_, get_node(), false);
                RCLCPP_INFO(get_node()->get_logger(),
                            "Body dynamic gravity: normal startup, then follow live %s -> %s TF",
                            kBodyGravityRoot, kBodyGravityTip);
            }

            // Poll more often than the RPC period to avoid dropping to 5 Hz due to timer jitter.
            gravity_timer_ = get_node()->create_wall_timer(
                std::chrono::milliseconds(20), [this] { updateMountingGravity(); });
        }
        registerStartupGroup();
        param_callback_handle_ = get_node()->add_on_set_parameters_callback(
            std::bind(&RokaeHardware::paramCallback, this, std::placeholders::_1));
        RCLCPP_INFO(get_node()->get_logger(), "Hardware loaded; robot connection deferred until activation");

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    void RokaeHardware::receiveGravityPose(const geometry_msgs::msg::PoseStamped& pose) {
        const auto observation = gravityObservation(pose.pose.orientation, pose.header.stamp);
        if (!observation) {
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                                 "Ignoring gravity pose with invalid stamp or quaternion");
            return;
        }
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        if (!hardware_active_) return;
        recordGravityObservation(observation->orientation, observation->stamp_ns, observation->received);
    }

    // Called with lifecycle_mutex_ held, by the external subscription or body TF timer.
    void RokaeHardware::recordGravityObservation(const Eigen::Quaterniond& orientation,
                                                  std::int64_t stamp_ns,
                                                  std::chrono::steady_clock::time_point received) {
        const auto now = get_node()->now();
        if (!detail::gravityStampFresh(stamp_ns, now.nanoseconds())) return;
        const auto stamp = rclcpp::Time(stamp_ns, now.get_clock_type());
        if (gravity_sample_ && stamp <= gravity_sample_->stamp) return;
        gravity_sample_ = GravitySample{orientation, stamp, received};
    }

    void RokaeHardware::pollBodyGravityTf() {
        try {
            const auto tf = gravity_tf_buffer_->lookupTransform(
                kBodyGravityRoot, kBodyGravityTip, tf2::TimePointZero);
            const auto observation = gravityObservation(tf.transform.rotation, tf.header.stamp);
            if (observation) {
                recordGravityObservation(observation->orientation, observation->stamp_ns, observation->received);
            }
        } catch (const tf2::TransformException&) {
            // The normal freshness check handles absent or disconnected TF.
        }
    }

    void RokaeHardware::updateMountingGravity() {
        std::unique_lock<std::mutex> lock(lifecycle_mutex_, std::try_to_lock);
        if (!lock || !hardware_active_ || rt_control_faulted_ || !arm_robot_) return;
        if (!get_node()->get_parameter("gravity_update_enabled").as_bool()) {
            gravity_applied_.reset();
            return;
        }
        if (gravity_pose_source_ == GravityPoseSource::BodyTf) pollBodyGravityTf();
        const auto now = std::chrono::steady_clock::now();
        const auto ros_now = get_node()->now();
        if (!gravity_sample_ || now - gravity_sample_->received > detail::kGravityPoseMaxAge ||
            !detail::gravityStampFresh(gravity_sample_->stamp.nanoseconds(), ros_now.nanoseconds())) {
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                                 "Gravity %s missing or stale; not sending updateGravity to %s",
                                 gravity_pose_source_ == GravityPoseSource::BodyTf ? "TF base_footprint -> arm_base" : "pose",
                                 arm_ip_.c_str());
            return;
        }
        // Timer jitter must not cause catch-up RPCs.
        if (now - gravity_last_send_ < std::chrono::milliseconds(100)) return;
        constexpr double threshold = 0.0017453292519943296;  // 0.1 degree
        const Eigen::Quaterniond target = (gravity_sample_->orientation * gravity_mount_).normalized();
        if (gravity_applied_ && gravity_applied_->angularDistance(target) < threshold) return;
        sendMountingGravity(target);
    }

    // Called with lifecycle_mutex_ held. The target is the arm base, not arm_base.
    bool RokaeHardware::sendMountingGravity(const Eigen::Quaterniond& target) {
        const auto rpy = detail::gravityRpy(target);
        gravity_last_send_ = std::chrono::steady_clock::now();
        std::error_code ec;
        arm_robot_->updateGravity({rpy[0], rpy[1], rpy[2]}, ec);
        if (ec) {
            RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                                  "updateGravity failed for %s: %d (%s)",
                                  arm_ip_.c_str(), ec.value(), ec.message().c_str());
            return false;
        }
        if (!gravity_applied_) {
            RCLCPP_INFO(get_node()->get_logger(), "updateGravity accepted for %s: [%.6f, %.6f, %.6f] rad",
                        arm_ip_.c_str(), rpy[0], rpy[1], rpy[2]);
        } else {
            RCLCPP_DEBUG(get_node()->get_logger(), "updateGravity accepted for %s: [%.6f, %.6f, %.6f] rad",
                         arm_ip_.c_str(), rpy[0], rpy[1], rpy[2]);
        }
        gravity_applied_ = target;
        return true;
    }

    void RokaeHardware::configureLoad(
        const hardware_interface::HardwareComponentInterfaceParams &params) {
        load_ = rokae::Load {};
        load_profile_ = "zero default";

        bool has_override = false;
        const auto mass_it = params.hardware_info.hardware_parameters.find("load_mass");
        if (mass_it != params.hardware_info.hardware_parameters.end()) {
            load_.mass = std::stod(mass_it->second);
            if (!std::isfinite(load_.mass) || load_.mass < 0.0) {
                throw std::invalid_argument("load_mass must be finite and non-negative");
            }
            has_override = true;
        }

        const auto read_array_override =
            [&params, &has_override](const std::string &name, std::array<double, 3> &target) {
                const auto it = params.hardware_info.hardware_parameters.find(name);
                if (it == params.hardware_info.hardware_parameters.end()) {
                    return;
                }

                const std::vector<double> parsed = parseDoubleArrayLoose(it->second, {});
                if (parsed.size() != target.size()) {
                    throw std::invalid_argument(name + " must contain exactly 3 values");
                }

                std::copy(parsed.begin(), parsed.end(), target.begin());
                has_override = true;
            };

        read_array_override("load_cog", load_.cog);
        read_array_override("load_inertia", load_.inertia);

        if (std::any_of(load_.cog.begin(), load_.cog.end(),
                        [](double cog) { return !std::isfinite(cog); })) {
            throw std::invalid_argument("load_cog values must be finite");
        }

        if (std::any_of(load_.inertia.begin(), load_.inertia.end(),
                        [](double inertia) { return !std::isfinite(inertia) || inertia < 0.0; })) {
            throw std::invalid_argument("load_inertia values must be finite and non-negative");
        }

        if (has_override) {
            load_profile_ = "hardware parameter configuration";
        }

        RCLCPP_INFO(get_node()->get_logger(),
                    "Configured load (%s): mass=%.6f kg, cog=[%.6f, %.6f, %.6f] m, "
                    "inertia=[%.6f, %.6f, %.6f] kg*m^2",
                    load_profile_.c_str(),
                    load_.mass,
                    load_.cog[0], load_.cog[1], load_.cog[2],
                    load_.inertia[0], load_.inertia[1], load_.inertia[2]);
    }

    bool RokaeHardware::declareControlParameters(
        const hardware_interface::HardwareComponentInterfaceParams &params) {
        const auto default_joint_impedance = [this]() {
            std::vector<double> values(arm_joint_count_, 0.0);
            bool has_valid_current = arm_joint_count_ > 0;
            for (size_t i = 0; i < arm_joint_count_ && i < joint_impedance_.size(); ++i) {
                if (joint_impedance_[i] <= 0.0) {
                    has_valid_current = false;
                    break;
                }
                values[i] = joint_impedance_[i];
            }

            if (has_valid_current) {
                return values;
            }

            const std::array<double, 7> fallback = {200.0, 200.0, 200.0, 200.0, 20.0, 20.0, 20.0};
            for (size_t i = 0; i < values.size() && i < fallback.size(); ++i) {
                values[i] = fallback[i];
            }
            return values;
        }();

        std::vector<double> joint_impedance_param = default_joint_impedance;
        if (auto it = params.hardware_info.hardware_parameters.find("joint_impedance");
            it != params.hardware_info.hardware_parameters.end()) {
            joint_impedance_param = parseDoubleArrayLoose(it->second, default_joint_impedance);
        }

        if (joint_impedance_param.size() != arm_joint_count_) {
            RCLCPP_WARN(get_node()->get_logger(),
                        "joint_impedance parameter size (%zu) does not match arm joint count (%zu), using defaults",
                        joint_impedance_param.size(), arm_joint_count_);
            joint_impedance_param = default_joint_impedance;
        }

        for (size_t i = 0; i < joint_impedance_param.size() && i < joint_impedance_.size(); ++i) {
            if (joint_impedance_param[i] <= 0.0) {
                RCLCPP_WARN(get_node()->get_logger(),
                            "joint_impedance contains non-positive values, using defaults");
                joint_impedance_param = default_joint_impedance;
                break;
            }
        }

        if (!get_node()->has_parameter("joint_impedance")) {
            get_node()->declare_parameter<std::vector<double>>("joint_impedance", joint_impedance_param);
        } else if (get_node()->get_parameter("joint_impedance").get_type() ==
                   rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
            joint_impedance_param =
                get_node()->get_parameter("joint_impedance").get_value<std::vector<double>>();
        }

        for (size_t i = 0; i < joint_impedance_param.size() && i < joint_impedance_.size(); ++i) {
            joint_impedance_[i] = joint_impedance_param[i];
        }

        const auto &cartesian_max = detail::kCartesianImpedanceMax;
        std::vector<double> cartesian_impedance_param(cartesian_max.begin(), cartesian_max.end());
        if (auto it = params.hardware_info.hardware_parameters.find("cartesian_impedance");
            it != params.hardware_info.hardware_parameters.end()) {
            const auto parsed = detail::parseCartesianImpedance(it->second);
            if (!parsed) {
                RCLCPP_ERROR(get_node()->get_logger(), "%s", kCartesianImpedanceError);
                return false;
            }
            cartesian_impedance_param.assign(parsed->begin(), parsed->end());
        }

        if (!get_node()->has_parameter("cartesian_impedance")) {
            get_node()->declare_parameter<std::vector<double>>("cartesian_impedance", cartesian_impedance_param);
        }
        const auto cartesian_param = get_node()->get_parameter("cartesian_impedance");
        if (cartesian_param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ||
            !detail::validCartesianImpedance(cartesian_param.as_double_array())) {
            RCLCPP_ERROR(get_node()->get_logger(), "%s", kCartesianImpedanceError);
            return false;
        }
        const auto &values = cartesian_param.as_double_array();
        std::copy(values.begin(), values.end(), cartesian_impedance_.begin());

        if (!get_node()->has_parameter("ctrl_mode")) {
            const auto it = params.hardware_info.hardware_parameters.find("ctrl_mode");
            const auto initial_mode = it == params.hardware_info.hardware_parameters.end()
                ? std::optional<Mode>(Mode::jointPosition) : parseControlMode(it->second);
            if (!initial_mode) {
                RCLCPP_ERROR(get_node()->get_logger(), "%s (got '%s')", kControlModeError, it->second.c_str());
                return false;
            }
            get_node()->declare_parameter<std::string>("ctrl_mode", controlModeName(*initial_mode));
        }
        const auto mode_param = get_node()->get_parameter("ctrl_mode");
        const auto mode = mode_param.get_type() == rclcpp::ParameterType::PARAMETER_STRING
            ? parseControlMode(mode_param.as_string()) : std::nullopt;
        if (!mode) {
            RCLCPP_ERROR(get_node()->get_logger(), "%s", kControlModeError);
            return false;
        }
        ctrl_mode_ = *mode;

        const auto read_hw_double = [&params](const std::string &name, double fallback) {
            const auto it = params.hardware_info.hardware_parameters.find(name);
            if (it == params.hardware_info.hardware_parameters.end()) {
                return fallback;
            }
            try {
                return std::stod(it->second);
            } catch (...) {
                return fallback;
            }
        };
        const double tool_torque = clampToolParam(read_hw_double("tool_torque", 1.0));
        const double tool_velocity = clampToolParam(read_hw_double("tool_velocity", 1.0));

        rcl_interfaces::msg::ParameterDescriptor tool_param_descriptor;
        tool_param_descriptor.dynamic_typing = true;
        tool_param_descriptor.description = "Normalized tool torque/velocity in [0.0, 1.0] for this arm";
        if (!get_node()->has_parameter("tool_torque")) {
            get_node()->declare_parameter<double>("tool_torque", tool_torque, tool_param_descriptor);
        }
        if (!get_node()->has_parameter("tool_velocity")) {
            get_node()->declare_parameter<double>("tool_velocity", tool_velocity, tool_param_descriptor);
        }

        RCLCPP_INFO(get_node()->get_logger(),
                    "Dynamic control parameters ready: ctrl_mode=%s, joint_impedance size=%zu",
                    controlModeName(ctrl_mode_), joint_impedance_param.size());
        return true;
    }

    static bool isVersionParamName(const std::string &name) {
        return name == "sdk_version" || name == "controller_version";
    }

    void RokaeHardware::publishVersionParameter(const std::string &name, const std::string &value) {
        if (!get_node() || !get_node()->has_parameter(name)) {
            return;
        }
        struct WriterGuard {
            std::atomic<std::thread::id> &slot;
            explicit WriterGuard(std::atomic<std::thread::id> &target) : slot(target) {
                slot.store(std::this_thread::get_id(), std::memory_order_release);
            }
            ~WriterGuard() {
                slot.store(std::thread::id{}, std::memory_order_release);
            }
        } guard(version_param_writer_thread_);

        const auto result = get_node()->set_parameter(rclcpp::Parameter(name, value));
        if (!result.successful) {
            RCLCPP_WARN(get_node()->get_logger(),
                        "Failed to update ROS parameter '%s': %s",
                        name.c_str(), result.reason.c_str());
        }
    }

    void RokaeHardware::declareVersionParameters() {
        const std::string sdk_ver = rokae::BaseRobot::sdkVersion();
        sdk_version_ = sdk_ver.empty() ? "unknown" : sdk_ver;
        controller_version_ = "unknown";

        const auto ensure_version_param = [this](const std::string &name, const std::string &value) {
            if (get_node()->has_parameter(name)) {
                if (get_node()->get_parameter(name).get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
                    try { get_node()->undeclare_parameter(name); } catch (...) {}
                } else {
                    publishVersionParameter(name, value);
                    return;
                }
            }
            if (!get_node()->has_parameter(name)) {
                get_node()->declare_parameter<std::string>(
                    name, value, rcl_interfaces::msg::ParameterDescriptor{}, true);
            }
        };

        ensure_version_param("sdk_version", sdk_version_);
        ensure_version_param("controller_version", controller_version_);
    }

    rcl_interfaces::msg::SetParametersResult RokaeHardware::paramCallback(
        const std::vector<rclcpp::Parameter> &params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        bool all_version_params = !params.empty();
        for (const auto &param : params) {
            const std::string &pname = param.get_name();
            if (isVersionParamName(pname)) {
                if (version_param_writer_thread_.load(std::memory_order_acquire) != std::this_thread::get_id()) {
                    result.successful = false;
                    result.reason = pname + " is read-only";
                    return result;
                }
            } else {
                all_version_params = false;
            }
        }
        if (all_version_params) {
            return result;
        }

        std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
        if (rt_control_faulted_) {
            result.successful = false;
            result.reason = "Rokae fault is latched; restart the hardware process";
            return result;
        }

        bool joint_impedance_changed = false;
        bool cartesian_impedance_changed = false;
        bool tool_dynamics_changed = false;
        Mode next_ctrl_mode = ctrl_mode_;
        std::vector<double> next_joint_impedance;
        std::vector<double> next_cartesian_impedance;
        const auto read_tool_param = [this](const std::string &name, double fallback) {
            if (!get_node()->has_parameter(name)) {
                return fallback;
            }
            const auto param = get_node()->get_parameter(name);
            if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
                return static_cast<double>(param.as_int());
            }
            if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
                return param.as_double();
            }
            return fallback;
        };
        double next_tool_torque = read_tool_param("tool_torque", 1.0);
        double next_tool_velocity = read_tool_param("tool_velocity", 1.0);

        for (const auto &param : params) {
            if (param.get_name() == "ctrl_mode") {
                if (param.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
                    result.successful = false;
                    result.reason = "ctrl_mode must be a string";
                    return result;
                }

                const auto mode = parseControlMode(param.as_string());
                if (!mode) {
                    result.successful = false;
                    result.reason = kControlModeError;
                    return result;
                }
                next_ctrl_mode = *mode;
            } else if (param.get_name() == "joint_impedance") {
                if (ctrl_mode_ == Mode::jointImpedance) {
                    result.successful = false;
                    result.reason = "joint_impedance cannot be changed in JOINT_IMPEDANCE mode; "
                                    "switch to POSITION first";
                    return result;
                }
                if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
                    result.successful = false;
                    result.reason = "joint_impedance must be a double array";
                    return result;
                }

                next_joint_impedance = param.as_double_array();
                if (next_joint_impedance.size() != arm_joint_count_) {
                    result.successful = false;
                    result.reason = "joint_impedance must have one value per arm joint";
                    return result;
                }

                if (std::any_of(next_joint_impedance.begin(), next_joint_impedance.end(),
                                [](double value) { return value <= 0.0; })) {
                    result.successful = false;
                    result.reason = "joint_impedance values must be positive";
                    return result;
                }

                joint_impedance_changed = true;
            } else if (param.get_name() == "cartesian_impedance") {
                if (ctrl_mode_ != Mode::jointPosition) {
                    result.successful = false;
                    result.reason = "cartesian_impedance can only be changed in POSITION mode";
                    return result;
                }
                if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
                    result.successful = false;
                    result.reason = "cartesian_impedance must be a double array";
                    return result;
                }

                next_cartesian_impedance = param.as_double_array();
                if (!detail::validCartesianImpedance(next_cartesian_impedance)) {
                    result.successful = false;
                    result.reason = kCartesianImpedanceError;
                    return result;
                }

                cartesian_impedance_changed = true;
            } else if (param.get_name() == "tool_torque" || param.get_name() == "tool_velocity") {
                if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
                    param.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
                    result.successful = false;
                    result.reason = param.get_name() + " must be a number";
                    return result;
                }

                const double value =
                    (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
                        ? static_cast<double>(param.as_int())
                        : param.as_double();
                if (!std::isfinite(value) || value < 0.0 || value > 1.0) {
                    result.successful = false;
                    result.reason = param.get_name() + " must be in [0.0, 1.0]";
                    return result;
                }

                if (param.get_name() == "tool_torque") {
                    next_tool_torque = value;
                } else {
                    next_tool_velocity = value;
                }
                tool_dynamics_changed = true;
            }
        }

        const bool ctrl_mode_changed = next_ctrl_mode != ctrl_mode_;
        if (cartesian_impedance_changed && ctrl_mode_changed) {
            result.successful = false;
            result.reason = "change cartesian_impedance and ctrl_mode in separate requests";
            return result;
        }
        std::unique_lock<std::mutex> control_mode_lock(control_mode_mutex_, std::defer_lock);
        if (ctrl_mode_changed || joint_impedance_changed || cartesian_impedance_changed) control_mode_lock.lock();
        const bool restart_rt_move = rt_control_running_ && ctrl_mode_changed;
        if (restart_rt_move) {
            rt_move_restart_requested_ = true;
            RCLCPP_INFO(get_node()->get_logger(),
                        "Stopping realtime move before applying Rokae ctrl_mode/joint_impedance change");
            try {
                if (rt_controller_) {
                    rt_controller_->stopMove();
                }
            } catch (const std::exception &e) {
                result.successful = false;
                result.reason = std::string("failed to stop realtime move: ") + e.what();
                rt_move_restart_requested_ = false;
                return result;
            }
        }

        if (ctrl_mode_changed && hardware_active_) {
            if (!syncPositionCommandsToCurrentState(restart_rt_move)) {
                // A move already stopped for this switch must not resume with
                // the old commands after failing to obtain a current position.
                if (restart_rt_move) latchRealtimeFault();
                result.successful = false;
                result.reason = "failed to sync position commands before switching control mode";
                return result;
            }
        }

        if (joint_impedance_changed) {
            for (size_t i = 0; i < next_joint_impedance.size() && i < joint_impedance_.size(); ++i) {
                joint_impedance_[i] = next_joint_impedance[i];
            }
            RCLCPP_INFO(get_node()->get_logger(), "joint_impedance parameter updated");
        }
        if (cartesian_impedance_changed) {
            std::copy(next_cartesian_impedance.begin(), next_cartesian_impedance.end(), cartesian_impedance_.begin());
            RCLCPP_INFO(get_node()->get_logger(), "cartesian_impedance parameter updated");
        }
        if (ctrl_mode_changed) {
            ctrl_mode_ = next_ctrl_mode;
            RCLCPP_INFO(get_node()->get_logger(), "Rokae ctrl_mode set to: %s", controlModeName(ctrl_mode_));
        }

        if (tool_dynamics_changed && gripper_) {
            gripper_->setToolDynamics(next_tool_torque, next_tool_velocity);
            // Only the control thread should sample the RG75 position command.
            if (!dynamic_cast<Erg32Gripper*>(gripper_.get()) &&
                !dynamic_cast<JodellGripper*>(gripper_.get())) {
                gripper_->writeCommandPeriodic();
            }
        }

        if (control_mode_lock.owns_lock()) {
            control_mode_lock.unlock();
        }

        return result;
    }

    bool RokaeHardware::syncPositionCommandsToCurrentState(bool stopped_move) {
        if (!stopped_move) {
            const auto snapshot = stateSnapshot();
            const auto now = std::chrono::steady_clock::now();
            if (snapshot.valid && snapshot.updated_at <= now &&
                now - snapshot.updated_at <= kStateSnapshotMaxAge) {
                resetPositionTarget(snapshot.positions, snapshot.velocities);
                return true;
            }
        }

        // A cached frame may predate stopMove(), even if it is still fresh.
        // Query the actual joint angles after stopping, through the non-RT
        // RPC. The SDK scheduler owns the realtime state receiver.
        if (arm_robot_) {
            std::error_code ec;
            try {
                const auto positions = arm_robot_->jointPos(ec);
                if (!ec && positions.size() == arm_joint_count_ &&
                    std::all_of(positions.begin(), positions.end(),
                                [](double value) { return std::isfinite(value); })) {
                    JointPositions target;
                    std::copy(positions.begin(), positions.end(), target.begin());
                    resetPositionTarget(target);
                    return true;
                }
                RCLCPP_ERROR(get_node()->get_logger(),
                             "Invalid or unavailable jointPos during control mode switch: %s",
                             ec.message().c_str());
            } catch (const std::exception &e) {
                RCLCPP_ERROR(get_node()->get_logger(), "jointPos failed during control mode switch: %s", e.what());
            }
        }
        RCLCPP_ERROR(get_node()->get_logger(), "No current joint position available for control mode switch");
        return false;
    }

    void RokaeHardware::resetPositionTarget(const JointPositions &positions, const JointPositions &velocities) {
        position_reset_.command.positions = positions;
        ++position_reset_.command.generation;
        position_reset_.velocities = velocities;
        position_resets_.publish(position_reset_.command);
    }

    void RokaeHardware::publishPositionCommand() {
        PositionCommand command;
        if (position_resets_.take(command)) {
            // Discard commands left in the ROS interfaces by the previous move.
            // Only the controller-manager thread updates these interfaces.
            std::copy(command.positions.begin(), command.positions.end(), joint_position_commands_.begin());
            write_generation_ = command.generation;
        } else {
            std::copy_n(joint_position_commands_.begin(), arm_joint_count_, command.positions.begin());
            command.generation = write_generation_;
        }
        position_commands_.publish(command);
    }

    bool RokaeHardware::reseedPositionCommand(PositionCommand &target) {
        if (target.generation == position_reset_.command.generation) return false;
        target = position_reset_.command;
        resetCommandFilters(position_reset_);
        return true;
    }

    rokae::JointPosition RokaeHardware::buildPositionCommand(PositionCommand &target, bool &send_anchor) {
        rokae::JointPosition command(arm_joint_count_);
        if (send_anchor) {
            // The first command in a newly seeded move is the measured pose,
            // even if ROS has already published a newer target.
            std::copy(target.positions.begin(), target.positions.end(), command.joints.begin());
            send_anchor = false;
            return command;
        }

        PositionCommand next;
        if (position_commands_.take(next) && next.generation == target.generation) target = next;
        for (size_t i = 0; i < arm_joint_count_; ++i) {
            command.joints[i] = use_double_s_filter_
                ? command_filters_[i].updateTo(target.positions[i])
                : target.positions[i];
        }
        return command;
    }

    void RokaeHardware::resetCommandFilters(const PositionReset &reset) {
        for (size_t i = 0; i < command_filters_.size(); ++i) {
            command_filters_[i].reset(reset.command.positions[i], reset.velocities[i], 0.0);
        }
    }

    bool RokaeHardware::publishStateSnapshot(StateSnapshot snapshot) {
        const auto finite = [](const auto &values) {
            return std::all_of(values.begin(), values.end(),
                               [](double value) { return std::isfinite(value); });
        };
        if (!finite(snapshot.positions) || !finite(snapshot.velocities) || !finite(snapshot.efforts)) {
            return false;
        }
        snapshot.updated_at = std::chrono::steady_clock::now();
        snapshot.valid = true;
        snapshot.generation = feedback_generation_.load(std::memory_order_acquire);
        feedback_.publish(snapshot);
        return true;
    }

    RokaeHardware::StateSnapshot RokaeHardware::stateSnapshot() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (state_snapshot_.generation == feedback_generation_.load(std::memory_order_acquire)) {
            return state_snapshot_;
        }
        return {};
    }

    void RokaeHardware::invalidateFeedback() {
        feedback_generation_.fetch_add(1, std::memory_order_release);
    }

    hardware_interface::CallbackReturn
    RokaeHardware::on_activate(const rclcpp_lifecycle::State & /* previous_state */) {
        if (rt_control_faulted_) {
            RCLCPP_ERROR(get_node()->get_logger(),
                         "Rokae fault is latched; restart the hardware process before activating");
            return hardware_interface::CallbackReturn::ERROR;
        }
        RCLCPP_INFO(get_node()->get_logger(), "Activating RokaeHardware...");

        try {
            std::unique_ptr<StartupGravityReader> startup_gravity;
            if (gravity_pose_source_ == GravityPoseSource::External) {
                RCLCPP_INFO(get_node()->get_logger(), "Waiting for stable startup pose on %s",
                            gravity_topic_.c_str());
                startup_gravity = std::make_unique<StartupGravityReader>(get_node(), gravity_topic_);
                startup_gravity->waitStable("before opening the SDK session");
            }

            initializeXCoreSDK();
            if (startup_gravity) startup_gravity->waitStable("before power-on");
            std::error_code ec;

            // 上电
            arm_robot_->setPowerState(true, ec);
            if (ec) {
                throw std::runtime_error("Failed to power on arm: " + ec.message());
            }

            RCLCPP_INFO(get_node()->get_logger(), "✅ Arm powered on");

            // 夹爪初始化（在机械臂上电后）
            if (gripper_) {
                if (gripper_->initialize(*arm_robot_)) {
                    RCLCPP_INFO(get_node()->get_logger(), "✅ Gripper powered on");
                } else {
                    RCLCPP_WARN(get_node()->get_logger(), "⚠️ Gripper initialization failed");
                    if (dynamic_cast<Erg32Gripper*>(gripper_.get())) {
                        throw std::runtime_error("Required ERG32 initialization failed");
                    }
                }
            }

            // 从当前机器人位置初始化命令位置，避免突然跳跃
            auto current_pos = arm_robot_->jointPos(ec);
            if (!ec && current_pos.size() == arm_joint_count_ &&
                std::all_of(current_pos.begin(), current_pos.end(), [](double q) { return std::isfinite(q); })) {
                StateSnapshot initial_state;
                for (size_t i = 0; i < arm_joint_count_; ++i) {
                    initial_state.positions[i] = current_pos[i];
                    joint_positions_[i] = current_pos[i];
                    joint_velocities_[i] = 0.0;
                    joint_efforts_[i] = 0.0;
                    joint_position_commands_[i] = current_pos[i];
                }
                publishStateSnapshot(initial_state);
                {
                    std::lock_guard<std::mutex> lock(control_mode_mutex_);
                    resetPositionTarget(initial_state.positions);
                }

                // 打印初始位置（动态格式化）
                std::stringstream ss;
                ss << "Initial joint positions (rad): [";
                for (size_t i = 0; i < arm_joint_count_ && i < current_pos.size(); ++i) {
                    ss << std::fixed << std::setprecision(3) << current_pos[i];
                    if (i < arm_joint_count_ - 1) ss << ", ";
                }
                ss << "]";
                RCLCPP_INFO(get_node()->get_logger(), "%s", ss.str().c_str());
            } else {
                throw std::runtime_error("Failed to read initial arm position: " + ec.message());
            }

            if (rt_control_faulted_) throw std::runtime_error("Realtime state failed during activation");
            if (startup_gravity) {
                const auto pose = startup_gravity->waitStable("before starting realtime control");
                std::lock_guard<std::mutex> lock(lifecycle_mutex_);
                const Eigen::Quaterniond target = (pose.orientation * gravity_mount_).normalized();
                if (!sendMountingGravity(target)) {
                    throw std::runtime_error("Controller rejected initial updateGravity");
                }
                gravity_sample_ = GravitySample{pose.orientation,
                    rclcpp::Time(pose.stamp_ns, get_node()->get_clock()->get_clock_type()), pose.received};
            }
            hardware_active_ = true;
            RCLCPP_INFO(get_node()->get_logger(), "✅ RokaeHardware activated and ready!");
        } catch (const std::exception &e) {
            RCLCPP_ERROR(get_node()->get_logger(), "Failed to activate arm: %s; rolling back startup group '%s'",
                         e.what(), startup_group_.c_str());
            rollbackStartupGroup();
            return hardware_interface::CallbackReturn::ERROR;
        }

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RokaeHardware::on_deactivate(
        const rclcpp_lifecycle::State & /* previous_state */) {
        RCLCPP_INFO(get_node()->get_logger(), "Deactivating RokaeHardware...");

        if (!shutdownRobot()) return hardware_interface::CallbackReturn::ERROR;

        RCLCPP_INFO(get_node()->get_logger(), "✅ RokaeHardware deactivated");

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RokaeHardware::on_error(const rclcpp_lifecycle::State &) {
        return shutdownRobot(true) ? hardware_interface::CallbackReturn::SUCCESS :
                                     hardware_interface::CallbackReturn::ERROR;
    }

    hardware_interface::CallbackReturn RokaeHardware::on_shutdown(const rclcpp_lifecycle::State &) {
        return shutdownRobot() ? hardware_interface::CallbackReturn::SUCCESS :
                                 hardware_interface::CallbackReturn::ERROR;
    }

    hardware_interface::CallbackReturn RokaeHardware::on_cleanup(const rclcpp_lifecycle::State &) {
        return shutdownRobot() ? hardware_interface::CallbackReturn::SUCCESS :
                                 hardware_interface::CallbackReturn::ERROR;
    }

    std::vector<hardware_interface::StateInterface::ConstSharedPtr> RokaeHardware::on_export_state_interfaces() {
        std::vector<hardware_interface::StateInterface::ConstSharedPtr> state_interfaces;

        // 为所有关节导出状态接口：位置、速度、力矩
        size_t joint_name_sz = joint_names_.size();
        if (gripper_) {
            joint_name_sz = joint_names_.size() - gripper_->getJointCount();
        }

        for (size_t i = 0; i < joint_name_sz; ++i) {
            state_interfaces.push_back(
                std::make_shared<hardware_interface::StateInterface>(
                    joint_names_[i], hardware_interface::HW_IF_POSITION, &joint_positions_[i]));

            state_interfaces.push_back(
                std::make_shared<hardware_interface::StateInterface>(
                    joint_names_[i], hardware_interface::HW_IF_VELOCITY, &joint_velocities_[i]));

            state_interfaces.push_back(
                std::make_shared<hardware_interface::StateInterface>(
                    joint_names_[i], hardware_interface::HW_IF_EFFORT, &joint_efforts_[i]));
        }

        // 导出夹爪状态接口（如果配置了夹爪）
        if (gripper_) {
            gripper_->exportStateInterfaces(state_interfaces);
        }

        // 输出日志
        if (gripper_) {
            RCLCPP_INFO(get_node()->get_logger(),
                        "Exported %zu state interfaces (%zu arm joints + %zu tool joints)",
                        state_interfaces.size(), joint_name_sz, gripper_->getJointCount());
        } else {
            RCLCPP_INFO(get_node()->get_logger(),
                        "Exported %zu state interfaces for %zu joints",
                        state_interfaces.size(), joint_names_.size());
        }

        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface::SharedPtr> RokaeHardware::on_export_command_interfaces() {
        std::vector<hardware_interface::CommandInterface::SharedPtr> command_interfaces;

        // 为所有关节导出命令接口：位置命令
        size_t joint_name_sz = joint_names_.size();
        if (gripper_) {
            joint_name_sz = joint_names_.size() - gripper_->getJointCount();
        }

        for (size_t i = 0; i < joint_name_sz; ++i) {
            command_interfaces.push_back(
                std::make_shared<hardware_interface::CommandInterface>(
                    joint_names_[i], hardware_interface::HW_IF_POSITION, &joint_position_commands_[i]));
        }

        // 导出夹爪命令接口（如果配置了夹爪）
        if (gripper_) {
            gripper_->exportCommandInterfaces(command_interfaces);
        }

        // 输出日志
        if (gripper_) {
            RCLCPP_INFO(get_node()->get_logger(),
                        "Exported %zu command interfaces (%zu arm joints + %zu tool joints)",
                        command_interfaces.size(), joint_name_sz, gripper_->getJointCount());
        } else {
            RCLCPP_INFO(get_node()->get_logger(),
                        "Exported %zu command interfaces for %zu joints",
                        command_interfaces.size(), joint_names_.size());
        }

        return command_interfaces;
    }

    hardware_interface::return_type RokaeHardware::read(
        const rclcpp::Time & /*time*/,
        const rclcpp::Duration & /*period*/) {
        if (rt_control_faulted_) return hardware_interface::return_type::ERROR;

        // No SDK calls here: startup and realtime feedback use the same
        // coherent snapshot, independently of the lifetime of arm_robot_.
        feedback_.take(read_snapshot_);
        if (read_snapshot_.valid &&
            read_snapshot_.generation == feedback_generation_.load(std::memory_order_acquire)) {
            for (size_t i = 0; i < arm_joint_count_; ++i) {
                joint_positions_[i] = read_snapshot_.positions[i];
                joint_velocities_[i] = read_snapshot_.velocities[i];
                joint_efforts_[i] = read_snapshot_.efforts[i];
            }
            std::unique_lock<std::mutex> lock(state_mutex_, std::try_to_lock);
            if (lock.owns_lock()) state_snapshot_ = read_snapshot_;
        }

        // 夹爪状态读取：定期读取（降低读取频率以减少Modbus负载）
        if (gripper_ && gripper_->isInitialized()) {
            const bool ok = gripper_->readStatusPeriodic();
            if (!ok && dynamic_cast<Erg32Gripper*>(gripper_.get())) {
                latchRealtimeFault();
                gripper_->stop();
                return hardware_interface::return_type::ERROR;
            }
        }

        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type RokaeHardware::write(
        const rclcpp::Time & /*time*/,
        const rclcpp::Duration & /*period*/) {
        if (rt_control_faulted_) return hardware_interface::return_type::ERROR;
        if (!hardware_active_) return hardware_interface::return_type::OK;

        // Initial lazy start only: faults remain latched and cannot trigger a restart.
        if (arm_robot_ && !rt_control_running_) {
            startRealtimeControl();
        }
        if (rt_control_faulted_) return hardware_interface::return_type::ERROR;

        publishPositionCommand();

        // 夹爪控制：检测命令变化并发送
        if (gripper_ && gripper_->isInitialized()) {
            const bool ok = gripper_->writeCommandPeriodic();
            if (!ok && dynamic_cast<Erg32Gripper*>(gripper_.get())) {
                latchRealtimeFault();
                gripper_->stop();
                return hardware_interface::return_type::ERROR;
            }
        }

        return hardware_interface::return_type::OK;
    }

    void RokaeHardware::initializeXCoreSDK() {
        try {
            if (arm_robot_ || rt_controller_ || runtime_guard_) {
                throw std::runtime_error("Cannot initialize over a live SDK session");
            }
            RCLCPP_INFO(get_node()->get_logger(),
                        "Resetting previous session for arm %s before creating the new realtime connection",
                        arm_ip_.c_str());
            const auto reset = detail::resetBeforeStartup(
                {arm_ip_, local_ip_}, std::chrono::milliseconds(5000), startup_reset_helper_path_);
            if (reset != detail::StartupResetOutcome::complete) {
                const char* reason = reset == detail::StartupResetOutcome::refused ?
                    "another operation is active; recovery refused without SDK destruction" :
                    reset == detail::StartupResetOutcome::timed_out ?
                    "startup reset timed out; controller state unconfirmed" :
                    reset == detail::StartupResetOutcome::unavailable ?
                    "startup reset helper unavailable" : "startup reset failed; controller state may be unconfirmed";
                throw std::runtime_error(reason);
            }
            RCLCPP_INFO(get_node()->get_logger(), "Startup reset confirmed Idle and power-off for arm %s",
                        arm_ip_.c_str());
            runtime_guard_ = std::make_unique<detail::ShutdownGuard>(
                std::vector<detail::ShutdownEndpoint>{{arm_ip_, local_ip_}},
                std::chrono::milliseconds(0));
            RCLCPP_INFO(get_node()->get_logger(), "Runtime process watchdog armed before power-on for arm %s",
                        arm_ip_.c_str());
            // 初始化机器人
            arm_robot_ = std::make_unique<rokae::ArRobot>();
            arm_robot_->connectToRobot(arm_ip_, local_ip_);

            RCLCPP_INFO(get_node()->get_logger(), "Connected to robot at %s", arm_ip_.c_str());

            {
                std::error_code info_ec;
                const auto info = arm_robot_->robotInfo(info_ec);
                if (!info_ec && !info.version.empty()) {
                    controller_version_ = info.version;
                    publishVersionParameter("controller_version", controller_version_);
                    RCLCPP_INFO(get_node()->get_logger(),
                                "Rokae versions for arm %s: controller=%s, sdk=%s",
                                arm_ip_.c_str(), controller_version_.c_str(), sdk_version_.c_str());
                } else {
                    controller_version_ = "unknown";
                    publishVersionParameter("controller_version", controller_version_);
                    RCLCPP_WARN(get_node()->get_logger(),
                                "Failed to read Rokae controller version for arm %s (sdk=%s): %s",
                                arm_ip_.c_str(), sdk_version_.c_str(),
                                info_ec ? info_ec.message().c_str() : "empty version");
                }
            }

            // 设置机器人操作模式为自动模式
            std::error_code ec;
            arm_robot_->setOperateMode(rokae::OperateMode::automatic, ec);
            if (ec) {
                throw std::runtime_error("Failed to set operate mode: " + ec.message());
            }

            // 设置运动控制模式为实时模式
            arm_robot_->setRtNetworkTolerance(90, ec);
            if (ec) throw std::runtime_error("Failed to set realtime network tolerance: " + ec.message());
            arm_robot_->setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
            if (ec) {
                throw std::runtime_error("Failed to set motion control mode: " + ec.message());
            }

            // 获取实时控制器
            rt_controller_ = arm_robot_->getRtMotionController().lock();

            if (!rt_controller_) {
                throw std::runtime_error("Failed to get realtime motion controller");
            }

            applyLoad();

            rt_controller_->setFilterLimit(kSdkFilterLimitEnable, kSdkFilterLimit);
            if (kSdkFilterLimitEnable) {
                rt_controller_->setFilterFrequency(
                    kSdkFilterJointFrequency,
                    kSdkFilterCartesianFrequency,
                    kSdkFilterTorqueFrequency,
                    ec);
                if (ec) {
                    RCLCPP_WARN(get_node()->get_logger(),
                                "Failed to set SDK filter frequency: %s",
                                ec.message().c_str());
                }
            }

            // 初始化实时控制状态
            rt_control_running_ = false;
            rt_move_restart_requested_ = false;
            state_receive_started_ = false;
            invalidateFeedback();

            // 启动状态接收
            try {
                arm_robot_->startReceiveRobotState(
                    std::chrono::milliseconds(1),
                    {
                        rokae::RtSupportedFields::jointPos_m,
                        rokae::RtSupportedFields::jointVel_m,
                        rokae::RtSupportedFields::tau_m
                    }
                );

                state_receive_started_ = true;
                RCLCPP_INFO(get_node()->get_logger(), "Robot state receiving started");

                // 等待状态接收稳定
                std::this_thread::sleep_for(std::chrono::milliseconds(200));

                // setControlLoop(..., true) owns state updates. Starting a
                // second receiver here can disturb SDK command pacing.
            } catch (const std::exception &e) {
                RCLCPP_WARN(get_node()->get_logger(), "Failed to start robot state receiving: %s", e.what());
                throw;
            }

            RCLCPP_INFO(get_node()->get_logger(), "xCoreSDK initialized for arm: %s", arm_ip_.c_str());
        } catch (const std::exception &e) {
            RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize xCoreSDK: %s", e.what());
            throw;
        }
    }

    void RokaeHardware::applyLoad() {
        std::error_code ec;
        rt_controller_->setLoad(load_, ec);
        if (ec) {
            throw std::runtime_error("Failed to set robot load: " + ec.message());
        }

        RCLCPP_INFO(get_node()->get_logger(), "Applied robot load profile: %s", load_profile_.c_str());
    }

    void RokaeHardware::startRealtimeControl() {
        if (!hardware_active_ || !rt_controller_ || rt_control_running_ || rt_control_faulted_) {
            return;
        }

        if (rt_control_thread_.joinable()) {
            rt_control_thread_.join();
        }

        try {
            // 启动实时控制线程
            rt_control_running_ = true;
            rt_move_restart_requested_ = false;
            rt_controller_->setLoopRecvDataTimeout(8);
            rt_control_thread_ = std::thread(&RokaeHardware::controlLoop, this);
            bindThreadToCpu(rt_control_thread_, rt_cpu_affinity_, "realtime control");

            RCLCPP_INFO(get_node()->get_logger(), "Realtime control started");
        } catch (const std::exception &e) {
            RCLCPP_ERROR(get_node()->get_logger(), "Failed to start realtime control: %s", e.what());
            latchRealtimeFault();
        }
    }

    void RokaeHardware::latchRealtimeFault() {
        // Publish the fault before clearing running, so write() never sees a restartable gap.
        rt_control_faulted_ = true;
        rt_control_running_ = false;
        rt_move_restart_requested_ = false;
        if (rt_controller_) {
            try {
                rt_controller_->stopMove();
            } catch (const std::exception& e) {
                RCLCPP_ERROR(get_node()->get_logger(), "Failed to stop faulted realtime move: %s", e.what());
            }
        }
    }

    bool RokaeHardware::stopRealtimeControl() {
        // A finished-but-unjoined control thread can still leave the controller-side
        // realtime move active. Treat either condition as a session that must be stopped.
        if (!rt_control_running_ && !rt_control_thread_.joinable()) {
            return true;
        }

        bool success = true;
        rt_control_running_ = false;
        rt_move_restart_requested_ = false;

        // 先停止SDK实时运动，释放controlLoop中的startLoop(true)，再等待线程退出。
        if (rt_controller_) {
            std::lock_guard<std::mutex> lock(control_mode_mutex_);
            try {
                rt_controller_->stopMove();
            } catch (const std::exception &e) {
                success = false;
                RCLCPP_ERROR(get_node()->get_logger(),
                             "Error stopping realtime move: %s", e.what());
            } catch (...) {
                success = false;
                RCLCPP_ERROR(get_node()->get_logger(), "Error stopping realtime move: unknown exception");
            }
        }

        if (rt_controller_) {
            try {
                rt_controller_->stopLoop();
            } catch (const std::exception& e) {
                success = false;
                RCLCPP_ERROR(get_node()->get_logger(), "Error stopping SDK scheduler: %s", e.what());
            } catch (...) {
                success = false;
                RCLCPP_ERROR(get_node()->get_logger(), "Error stopping SDK scheduler: unknown exception");
            }
        }

        if (rt_control_thread_.joinable()) {
            rt_control_thread_.join();
        }

        RCLCPP_INFO(get_node()->get_logger(), "Realtime control stopped");
        return success;
    }

    bool RokaeHardware::shutdownRobot(bool fault_group) {
        // Keep peers alive and serialize lifecycle callbacks, including repeated
        // deactivate/shutdown/cleanup and activation rollback. Destruction
        // unregisters first, so explicitly include this instance as well.
        std::lock_guard<std::mutex> group_lock(startup_group_mutex);
        std::vector<RokaeHardware*> members;
        for (auto* member : startup_members) {
            if (member->startup_group_ == startup_group_) members.push_back(member);
        }
        if (std::find(members.begin(), members.end(), this) == members.end()) {
            members.push_back(this);
        }
        std::vector<detail::ShutdownEndpoint> endpoints;
        bool needs_guard = false;
        for (auto* member : members) {
            if (member->arm_robot_ || member->runtime_guard_) endpoints.push_back({member->arm_ip_, member->local_ip_});
            needs_guard = needs_guard || member->runtime_guard_ || member->arm_robot_ || member->rt_controller_ ||
                member->rt_control_thread_.joinable() ||
                (member->gripper_ && !member->gripper_->communicationStopped());
        }
        // Arm the independent watchdog before waiting for callbacks, SDK RPCs,
        // or joins. It uses copied IPs, never pointers into these SDK sessions.
        std::unique_ptr<detail::ShutdownGuard> watchdog;
        if (needs_guard) watchdog = std::make_unique<detail::ShutdownGuard>(endpoints);
        // The group watchdog is already armed and has copied every endpoint.
        // It now covers parent death as well as bounded shutdown, so retiring
        // the running monitors does not open a window without supervision.
        for (auto* member : members) member->runtime_guard_.reset();

        // Cancel realtime callbacks even when a parameter RPC is stuck and the
        // lifecycle thread cannot yet acquire that arm's parameter lock.
        for (auto* member : members) {
            member->hardware_active_ = false;
            member->rt_control_running_ = false;
            member->rt_move_restart_requested_ = false;
            if (fault_group) member->rt_control_faulted_ = true;
        }
        std::vector<std::unique_lock<std::mutex>> parameter_locks;
        parameter_locks.reserve(members.size());
        for (auto* member : members) parameter_locks.emplace_back(member->lifecycle_mutex_);
        for (auto* member : members) {
            member->gravity_sample_.reset();
            member->gravity_applied_.reset();
            member->gravity_last_send_ = {};
        }

        bool success = true;
        const auto cleanup = [&success](RokaeHardware* member, const char* label, const auto& action) {
            try {
                action();
                return true;
            } catch (const std::exception& e) {
                RCLCPP_ERROR(member->get_node()->get_logger(), "%s for arm %s failed: %s",
                             label, member->arm_ip_.c_str(), e.what());
            } catch (...) {
                RCLCPP_ERROR(member->get_node()->get_logger(), "%s for arm %s failed: unknown exception",
                             label, member->arm_ip_.c_str());
            }
            success = false;
            return false;
        };

        bool workers_stopped = true;
        for (auto* member : members) {
            cleanup(member, "Stop realtime control", [member, &success] {
                if (!member->stopRealtimeControl()) success = false;
            });
            if (member->rt_control_thread_.joinable()) workers_stopped = false;
            member->invalidateFeedback();
        }
        for (auto* member : members) {
            if (member->gripper_) {
                cleanup(member, "Stop tool communication", [member] { member->gripper_->stop(); });
                if (!member->gripper_->communicationStopped()) workers_stopped = false;
            }
        }

        // No arm is disconnected until all arms have attempted power-off.
        // Failed Idle/receive operations must not skip either arm's power-off.
        const bool producers_stopped = workers_stopped;
        bool arms_confirmed_off = true;
        for (auto* member : members) {
            if (!member->arm_robot_) continue;
            if (producers_stopped && member->state_receive_started_) {
                if (!cleanup(member, "Stop robot state receiving", [member] {
                    member->arm_robot_->stopReceiveRobotState();
                    member->state_receive_started_ = false;
                    RCLCPP_INFO(member->get_node()->get_logger(), "Robot state receiving stopped");
                })) workers_stopped = false;
            }
            const bool idle_requested = cleanup(member, "Set arm Idle", [member] {
                std::error_code ec;
                member->arm_robot_->setMotionControlMode(rokae::MotionControlMode::Idle, ec);
                if (ec) throw std::runtime_error(ec.message());
            });
            const bool power_off_confirmed = cleanup(member, "Power off arm and verify state", [member] {
                std::error_code ec;
                member->arm_robot_->setPowerState(false, ec);
                if (ec) throw std::runtime_error(ec.message());
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
                for (;;) {
                    const auto power = member->arm_robot_->powerState(ec);
                    if (ec) throw std::runtime_error("powerState: " + ec.message());
                    const auto operation = member->arm_robot_->operationState(ec);
                    if (ec) throw std::runtime_error("operationState: " + ec.message());
                    if (power == rokae::PowerState::off && operation == rokae::OperationState::idle) break;
                    if (std::chrono::steady_clock::now() >= deadline) {
                        throw std::runtime_error("Idle/power-off readback not confirmed: operation=" +
                            std::to_string(static_cast<int>(operation)) + ", power=" +
                            std::to_string(static_cast<int>(power)));
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
                RCLCPP_INFO(member->get_node()->get_logger(), "Arm Idle and power-off confirmed by readback");
            });
            arms_confirmed_off = arms_confirmed_off && idle_requested && power_off_confirmed;
        }

        // Do not return into SDK/thread destructors with unresolved background
        // access. The supervisor gives emergency power-off a separate deadline
        // and then terminates this process without running any destructors.
        if (!workers_stopped || !arms_confirmed_off) {
            RCLCPP_ERROR(get_node()->get_logger(),
                         "Startup group '%s': shutdown/state verification incomplete; invoking emergency exit",
                         startup_group_.c_str());
            watchdog->fail();
        }

        for (auto* member : members) {
            if (member->rt_controller_) {
                const bool disconnected = cleanup(member, "Disconnect realtime network", [member] {
                    member->rt_controller_->disconnectNetwork();
                });
                if (!disconnected) continue;
                member->rt_controller_.reset();
            }
            if (!member->arm_robot_) continue;
            const bool disconnected = cleanup(member, "Disconnect arm", [member] {
                std::error_code ec;
                member->arm_robot_->disconnectFromRobot(ec);
                if (ec) throw std::runtime_error(ec.message());
            });
            if (!disconnected) continue;
            member->arm_robot_.reset();
            member->state_receive_started_ = false;
        }
        for (auto* member : members) {
            if (member->arm_robot_ || member->rt_controller_) watchdog->fail();
        }
        std::vector<RokaeHardware*> version_reset_members;
        version_reset_members.reserve(members.size());
        for (auto* member : members) {
            if (member->controller_version_ != "unknown") {
                member->controller_version_ = "unknown";
                version_reset_members.push_back(member);
            }
        }
        // Release lifecycle_mutex_ before calling rclcpp set_parameter() to avoid
        // AB-BA deadlock with paramCallback() (which holds rclcpp's parameter mutex
        // before acquiring lifecycle_mutex_).
        parameter_locks.clear();
        for (auto* member : version_reset_members) {
            member->publishVersionParameter("controller_version", "unknown");
        }
        return success;
    }

    void RokaeHardware::controlLoop() {
        try {
            PositionCommand target;
            bool send_anchor = false;
            // startLoop(true) runs one move to completion before target and
            // filters can be reseeded for the next move.
            const std::function<rokae::JointPosition()> callback = [this, &target, &send_anchor] {
                // The SDK already updated this frame before entering the callback.
                // Publish a complete frame without waiting for the ROS reader.
                StateSnapshot snapshot;
                if (arm_robot_->getStateData(rokae::RtSupportedFields::jointPos_m, snapshot.positions) != 0 ||
                    arm_robot_->getStateData(rokae::RtSupportedFields::jointVel_m, snapshot.velocities) != 0 ||
                    arm_robot_->getStateData(rokae::RtSupportedFields::tau_m, snapshot.efforts) != 0 ||
                    !publishStateSnapshot(snapshot)) {
                    throw std::runtime_error("Invalid or incomplete realtime state frame");
                }

                auto command = buildPositionCommand(target, send_anchor);

                // A switch or shutdown may race with entry into startLoop().
                if (!hardware_active_ || !rt_control_running_ ||
                    rt_control_faulted_ || rt_move_restart_requested_) command.setFinished();
                return command;
            };

            while (rt_control_running_) {
                {
                    std::lock_guard<std::mutex> lock(control_mode_mutex_);
                    rt_move_restart_requested_ = false;
                    if (reseedPositionCommand(target)) send_anchor = true;

                    const auto start_move_for_current_mode = [this, &callback]() {
                        if (ctrl_mode_ == Mode::cartesianImpedance) {
                            detail::startCartesianImpedance(*rt_controller_, cartesian_impedance_, callback);
                            RCLCPP_INFO(get_node()->get_logger(), "Started Cartesian impedance with joint position commands");
                            return;
                        }
                        rt_controller_->setControlLoop(callback, 50, true);
                        if (ctrl_mode_ == Mode::jointImpedance) {
                            // 阻抗控制模式：先设置阻抗参数，再启动阻抗控制
                            std::error_code ec;
                            rt_controller_->setJointImpedance(joint_impedance_, ec);
                            if (ec) {
                                RCLCPP_ERROR(get_node()->get_logger(),
                                             "Failed to set joint impedance: %s, falling back to position control",
                                             ec.message().c_str());
                                rt_controller_->startMove(rokae::RtControllerMode::jointPosition);
                            } else {
                                RCLCPP_INFO(get_node()->get_logger(), "Starting joint impedance control");
                                rt_controller_->startMove(rokae::RtControllerMode::jointImpedance);
                            }
                        } else {
                            // 位置控制模式
                            rt_controller_->startMove(rokae::RtControllerMode::jointPosition);
                        }
                    };

                    constexpr int kMaxStartMoveAttempts = 5;
                    bool start_move_succeeded = false;
                    for (int attempt = 1; attempt <= kMaxStartMoveAttempts; ++attempt) {
                        if (!rt_control_running_ || rt_control_faulted_) return;
                        try {
                            start_move_for_current_mode();
                            start_move_succeeded = true;
                            break;
                        } catch (const std::exception &e) {
                            if (attempt == kMaxStartMoveAttempts) {
                                throw;
                            }

                            RCLCPP_WARN(get_node()->get_logger(),
                                        "startMove rejected during startup/mode change (attempt %d/%d): %s",
                                        attempt, kMaxStartMoveAttempts, e.what());
                            std::this_thread::sleep_for(std::chrono::milliseconds(100));
                        }
                    }

                    if (!start_move_succeeded) {
                        throw std::runtime_error("Failed to start realtime move");
                    }
                }

                if (!rt_control_running_ || rt_control_faulted_) break;
                try {
                    rt_controller_->startLoop(true);
                } catch (const std::exception &e) {
                    if (rt_control_running_ && rt_move_restart_requested_) {
                        RCLCPP_WARN(get_node()->get_logger(),
                                    "Realtime loop interrupted during requested ctrl_mode change: %s",
                                    e.what());
                    } else {
                        throw;
                    }
                }

                if (!rt_control_running_) {
                    break;
                }

                if (rt_move_restart_requested_) {
                    RCLCPP_INFO(get_node()->get_logger(),
                                "Realtime move stopped for ctrl_mode/joint_impedance change, restarting move");
                    continue;
                }

                RCLCPP_WARN(get_node()->get_logger(), "Realtime move stopped unexpectedly");
                latchRealtimeFault();
                break;
            }
        } catch (const std::exception &e) {
            RCLCPP_ERROR(get_node()->get_logger(), "Control loop error: %s", e.what());
            if (rt_control_running_) latchRealtimeFault();
        }
    }

    void RokaeHardware::bindThreadToCpu(std::thread &thread, int cpu_id, const std::string &thread_name) {
        if (cpu_id < 0) {
            return;
        }

        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(static_cast<unsigned int>(cpu_id), &cpuset);

        const int rc = pthread_setaffinity_np(thread.native_handle(), sizeof(cpu_set_t), &cpuset);
        if (rc != 0) {
            RCLCPP_WARN(get_node()->get_logger(),
                        "Failed to bind %s thread for arm %s to CPU %d: %s",
                        thread_name.c_str(), arm_ip_.c_str(), cpu_id, std::strerror(rc));
            return;
        }

        RCLCPP_INFO(get_node()->get_logger(),
                    "Bound %s thread for arm %s to CPU %d",
                    thread_name.c_str(), arm_ip_.c_str(), cpu_id);
    }
} // namespace rokae_ros2_control

// 导出插件
PLUGINLIB_EXPORT_CLASS(rokae_ros2_control::RokaeHardware, hardware_interface::SystemInterface)
