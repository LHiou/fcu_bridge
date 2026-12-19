#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/u_int64.hpp>

#include "fcu_bridge/conversion.hpp"
#include "fcu_bridge/srv/set_source.hpp"

namespace fcu_bridge {
class Bridge : public rclcpp::Node {
public:
    /**
     * @brief 创建消息桥节点，连接工作由 start 完成
     */
    Bridge() : Node("fcu_bridge") {}

    /**
     * @brief 读取配置并连接话题
     */
    void start() {
        const auto &overrides = get_node_parameters_interface()->get_parameter_overrides();
        for (const auto &entry: overrides) {
            const auto &name = entry.first;
            if (name == "input_topic" || name == "input_type" || name == "output_topic" || name == "output_type" ||
                name == "active_fields" || name == "frame_id" || name.rfind("autonomous_", 0) == 0) {
                throw std::invalid_argument("不支持平铺参数 " + name + "，请使用 aslz 或 fuel 参数组");
            }
        }

        aslz_config_ = readPreset("aslz");
        readManualSettings();
        try {
            fuel_config_ = readPreset("fuel");
            auto_ignore_ = ignoreFields(parameter<std::vector<std::string>>("fuel.active_fields", {}));
        } catch (const std::exception &error) {
            fuel_config_error_ = error.what();
        }

        startLvins();
        activatePreset("aslz");
        source_service_ = create_service<SetSource>(
            "~/set_source", std::bind(&Bridge::onSetSource, this, std::placeholders::_1, std::placeholders::_2));
    }

private:
    using Target          = mavros_msgs::msg::PositionTarget;
    using Joy             = sensor_msgs::msg::Joy;
    using Odometry        = nav_msgs::msg::Odometry;
    using PoseStamped     = geometry_msgs::msg::PoseStamped;
    using LvinsReset      = std_msgs::msg::UInt64;
    using VisionReset     = std_msgs::msg::Empty;
    using Arm             = mavros_msgs::srv::CommandBool;
    using Mode            = mavros_msgs::srv::SetMode;
    using SetSource       = srv::SetSource;

    struct Preset {
        std::string input_topic, output_topic, input_type;
        rclcpp::QoS input_qos{1};
        uint8_t frame{};
    };

    enum Button {
        ArmButton,
        DisarmButton,
        OffboardButton
    };

    struct Axis {
        size_t index;
        double scale;
    };

    /**
     * @brief 声明启动参数
     * @param name 参数名
     * @param value 默认值
     * @return 实际配置值
     */
    template<typename Value>
    Value parameter(const std::string &name, const Value &value) {
        // 禁止运行期间修改而不生效，修改配置后应重新启动节点
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        return declare_parameter<Value>(name, value, descriptor);
    }

    static constexpr const char *kTarget = "mavros_msgs/msg/PositionTarget";

    rclcpp::QoS readQos(const std::string &name, const std::string &fallback, size_t depth = 1) {
        const auto reliability = parameter<std::string>(name, fallback);
        if (reliability == "best_effort") {
            return rclcpp::QoS(depth).best_effort();
        }
        if (reliability == "reliable") {
            return rclcpp::QoS(depth).reliable();
        }
        throw std::invalid_argument(name + " 要求 reliable 或 best_effort");
    }

    // 定位反馈独立于控制源。保留测量时间和 ROS 位姿，由 MAVROS vision_pose 插件转换轴系。
    void startLvins() {
        if (!parameter<bool>("lvins.enabled", true)) {
            return;
        }
        const auto input = parameter<std::string>("lvins.input_topic", "slam/update_nav_state");
        const auto output = parameter<std::string>("lvins.output_topic", "mavros/vision_pose/pose");
        const auto reset_input = parameter<std::string>("lvins.reset_input_topic", "slam/reset");
        const auto reset_output = parameter<std::string>("lvins.reset_output_topic", "mavros/vision_pose/reset");
        const auto input_qos = readQos("lvins.input_reliability", "best_effort");
        const auto output_qos = readQos("lvins.output_reliability", "reliable");
        const auto topics = get_node_topics_interface();
        std::set<std::string> names{topics->resolve_topic_name(input), topics->resolve_topic_name(output)};
        if (names.size() != 2) {
            RCLCPP_ERROR(get_logger(), "LVINS 位姿输入与输出话题重名，跳过 LVINS 转发: %s", names.begin()->c_str());
            return;
        }

        vision_pose_pub_ = create_publisher<PoseStamped>(output, output_qos);
        odom_sub_ = create_subscription<Odometry>(input, input_qos, [this](const Odometry &msg) {
            if (msg.header.frame_id.empty()) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "LVINS 位姿缺少参考坐标系");
                return;
            }
            PoseStamped pose;
            pose.header = msg.header;
            pose.pose = msg.pose.pose;
            vision_pose_pub_->publish(pose);
        });
        RCLCPP_INFO(get_logger(), "lvins: %s -> %s", odom_sub_->get_topic_name(), vision_pose_pub_->get_topic_name());

        for (const auto &topic: {reset_input, reset_output}) {
            const auto name = topics->resolve_topic_name(topic);
            if (!names.insert(name).second) {
                RCLCPP_ERROR(get_logger(), "LVINS reset 话题重名，跳过 reset 转发: %s", name.c_str());
                return;
            }
        }

        // LVINS 每帧发布累计重置次数。首帧只记录基准，之后仅在计数变化时通知 MAVROS
        const auto reset_qos = rclcpp::QoS(1).reliable().durability_volatile();
        vision_reset_pub_ = create_publisher<VisionReset>(reset_output, reset_qos);
        lvins_reset_sub_ = create_subscription<LvinsReset>(
            reset_input, rclcpp::SensorDataQoS(), [this](const LvinsReset &msg) {
                if (last_lvins_reset_count_ && msg.data != *last_lvins_reset_count_) {
                    vision_reset_pub_->publish(VisionReset{});
                }
                last_lvins_reset_count_ = msg.data;
            });
        RCLCPP_INFO(get_logger(), "lvins reset: %s -> %s", lvins_reset_sub_->get_topic_name(),
                    vision_reset_pub_->get_topic_name());
    }

    /**
     * @brief 读取一个预设独立的输入、输出与坐标系参数
     * @param name 预设名
     * @return 经过校验的预设
     */
    Preset readPreset(const std::string &name) {
        const bool manual = name == "aslz";
        const auto input  = parameter<std::string>(name + ".input_topic", manual ? "/joy" : "fuel/position_cmd");
        const auto output = parameter<std::string>(name + ".output_topic", "mavros/setpoint_raw/local");
        const auto type = parameter<std::string>(name + ".input_type",
                                                 manual ? "sensor_msgs/msg/Joy" : "quadrotor_msgs/msg/PositionCommand");
        const auto output_type = parameter<std::string>(name + ".output_type", kTarget);
        const auto frame       = parameter<std::string>(name + ".frame", manual ? "body" : "world");
        const auto qos = readQos(name + ".input_reliability", manual ? "reliable" : "best_effort", manual ? 10 : 1);
        const auto output_reliability = parameter<std::string>(name + ".output_reliability", "best_effort");
        const auto mode = parameter<std::string>(name + ".publish_mode", manual ? "periodic" : "on_input");

        if (output_type != kTarget || output_reliability != "best_effort") {
            throw std::invalid_argument(name + " 设定点输出要求 PositionTarget 和 best_effort");
        }
        if ((manual && (type != "sensor_msgs/msg/Joy" || mode != "periodic")) ||
            (!manual && ((type != kTarget && !canConvert(type, kTarget)) || mode != "on_input"))) {
            throw std::invalid_argument(name + " 不支持该输入类型或发布模式: " + type + ", " + mode);
        }
        if ((frame != "body" && frame != "world") ||
            (type == "quadrotor_msgs/msg/PositionCommand" && frame != "world")) {
            throw std::invalid_argument(name + " 坐标系无效，FUEL PositionCommand 使用 world");
        }

        const auto topics = get_node_topics_interface();
        if (topics->resolve_topic_name(input) == topics->resolve_topic_name(output)) {
            throw std::invalid_argument(name + " 输入与输出不能使用同一话题: " + input);
        }
        return {input, output, type, qos, frame == "body" ? Target::FRAME_BODY_NED : Target::FRAME_LOCAL_NED};
    }

    /**
     * @brief 切换控制源并返回当前生效的输入
     * @param request 指定目标控制源的请求
     * @param response 执行结果、实际控制源和失败原因
     */
    void onSetSource(const SetSource::Request::SharedPtr request, SetSource::Response::SharedPtr response) {
        try {
            activatePreset(request->source);
            response->success = true;
        } catch (const std::exception &error) {
            response->success = false;
            response->message = error.what();
        }
        response->active_source = joy_sub_ ? "aslz" : "fuel";
    }

    /**
     * @brief 建好新端点后替换旧端点，重复选择当前预设时保留输入状态
     * @param name 预设名
     */
    void activatePreset(const std::string &name) {
        if (name != "aslz" && name != "fuel") {
            throw std::invalid_argument("source 要求 aslz 或 fuel: " + name);
        }
        if ((name == "aslz" && joy_sub_) || (name == "fuel" && auto_sub_)) {
            return;
        }
        if (name == "fuel" && fuel_config_error_) {
            throw std::invalid_argument(*fuel_config_error_);
        }
        const auto &preset = name == "aslz" ? aslz_config_ : fuel_config_;
        const auto output = get_node_topics_interface()->resolve_topic_name(preset.output_topic);
        auto publisher = publisher_;
        if (!publisher || output != publisher->get_topic_name()) {
            publisher = create_publisher<Target>(preset.output_topic, rclcpp::QoS(1).best_effort());
        }
        if (name == "aslz") {
            startManual(preset);
            auto_sub_.reset();
        } else {
            auto sub = create_generic_subscription(preset.input_topic, preset.input_type, preset.input_qos,
                                                   std::bind(&Bridge::onAutonomous, this, std::placeholders::_1));
            manual_timer_->cancel();
            manual_timer_.reset();
            joy_sub_.reset();
            arm_client_.reset();
            mode_client_.reset();
            auto_sub_ = std::move(sub);
        }
        publisher_ = std::move(publisher);
        RCLCPP_INFO(get_logger(), "source=%s: %s -> %s", name.c_str(),
                    name == "aslz" ? joy_sub_->get_topic_name() : auto_sub_->get_topic_name(), output.c_str());
    }

    /**
     * @brief 读取 Joy 通道索引
     * @param name 参数名
     * @param fallback 默认索引
     * @return 非负通道索引
     */
    size_t joyIndex(const std::string &name, int fallback) {
        const auto index = parameter<int64_t>(name, fallback);
        if (index < 0) {
            throw std::invalid_argument(name + " 不能为负数");
        }
        return static_cast<size_t>(index);
    }

    /**
     * @brief 加载一个 Joy 轴与实际输出速度之间的映射
     * @param name 轴名称
     * @param index 默认 Joy 索引
     * @return 轴索引和带符号的满量程速度
     */
    Axis readAxis(const std::string &name, int index) {
        const auto prefix = "aslz.axes." + name;
        const auto scale  = parameter<double>(prefix + ".scale", 1.0);
        if (!std::isfinite(scale) || std::abs(scale) > std::numeric_limits<float>::max()) {
            throw std::invalid_argument(prefix + ".scale 无效");
        }
        return {joyIndex(prefix + ".index", index), scale};
    }

    /**
     * @brief 读取 ASLZ 的速度轴、按钮和输出周期
     */
    void readManualSettings() {
        forward_        = readAxis("forward_speed", 3);
        lateral_        = readAxis("lateral_speed", 2);
        vertical_       = readAxis("vertical_speed", 1);
        yaw_rate_       = readAxis("yaw_rate", 0);
        button_indices_ = {
            joyIndex("aslz.buttons.arm", 7), joyIndex("aslz.buttons.disarm", 8), joyIndex("aslz.buttons.offboard", 9)
        };
        if (button_indices_[0] == button_indices_[1] || button_indices_[0] == button_indices_[2] ||
            button_indices_[1] == button_indices_[2]) {
            throw std::invalid_argument("解锁、上锁和 OFFBOARD 按钮索引必须不同");
        }
        const double rate      = parameter<double>("aslz.publish_rate_hz", 20.0);
        const double period_ns = 1e9 / rate;
        if (!std::isfinite(period_ns) || period_ns < 1 || period_ns >= std::numeric_limits<int64_t>::max()) {
            throw std::invalid_argument("aslz.publish_rate_hz 不能生成有效的定时周期");
        }
        manual_period_ = std::chrono::nanoseconds(static_cast<int64_t>(period_ns));
    }

    /**
     * @brief 从零速度启动手控订阅、服务客户端及输出定时器
     * @param preset ASLZ 预设
     */
    void startManual(const Preset &preset) {
        auto arm  = create_client<Arm>("mavros/cmd/arming");
        auto mode = create_client<Mode>("mavros/set_mode");
        auto joy  = create_subscription<Joy>(preset.input_topic, preset.input_qos, [this](Joy::ConstSharedPtr msg) {
            onJoy(*msg);
        });
        auto timer = create_wall_timer(manual_period_, [this] {
            if (joy_received_ && joy_sub_->get_publisher_count() == 0) {
                resetManualInput();
            }
            manual_target_.header.stamp = now();
            publisher_->publish(manual_target_);
        });

        resetManualInput();
        manual_target_.header.frame_id  = preset.frame == Target::FRAME_BODY_NED ? "base_link" : "map";
        manual_target_.coordinate_frame = preset.frame;
        manual_target_.type_mask        = ignoreFields({"vx", "vy", "vz", "yaw_rate"});
        arm_client_   = std::move(arm);
        mode_client_  = std::move(mode);
        joy_sub_      = std::move(joy);
        manual_timer_ = std::move(timer);
    }

    /**
     * @brief 清零手控速度并清除按键和接收状态
     */
    void resetManualInput() {
        manual_target_.velocity = geometry_msgs::msg::Vector3();
        manual_target_.yaw_rate = 0;
        buttons_down_ = {};
        joy_received_ = false;
    }

    /**
     * @brief 按当前 Joy 快照更新全部轴，并在按钮上升沿请求服务
     * @param joy ASLZ 的最新摇杆量与按钮状态
     */
    void onJoy(const Joy &joy) {
        joy_received_ = true;
        const auto previous = buttons_down_;
        for (size_t i = 0; i < buttons_down_.size(); ++i) {
            const auto index = button_indices_[i];
            buttons_down_[i] = index < joy.buttons.size() && joy.buttons[index] > 0;
        }

        const auto value = [&joy](Axis axis) {
            if (axis.index >= joy.axes.size() || !std::isfinite(joy.axes[axis.index])) {
                return 0.0;
            }
            return std::clamp(joy.axes[axis.index], -1.0f, 1.0f) * axis.scale;
        };
        manual_target_.velocity.x = value(forward_);
        manual_target_.velocity.y = value(lateral_);
        manual_target_.velocity.z = value(vertical_);
        manual_target_.yaw_rate   = static_cast<float>(value(yaw_rate_));

        // 同一采样里按下互相冲突的按钮时，上锁优先
        const bool disarm = buttons_down_[DisarmButton] && !previous[DisarmButton];
        const bool arm    = !buttons_down_[DisarmButton] && buttons_down_[ArmButton] && !previous[ArmButton];
        if (arm || disarm) {
            auto request   = std::make_shared<Arm::Request>();
            request->value = arm;
            sendCommand<Arm>(arm_client_, request, &Arm::Response::success);
        }
        if (!buttons_down_[DisarmButton] && buttons_down_[OffboardButton] && !previous[OffboardButton]) {
            auto request         = std::make_shared<Mode::Request>();
            request->custom_mode = "OFFBOARD";
            sendCommand<Mode>(mode_client_, request, &Mode::Response::mode_sent);
        }
    }

    /**
     * @brief 异步请求一次 MAVROS 服务，并记录响应
     * @param client ROS 服务客户端
     * @param request 要发送的请求
     * @param accepted 响应的布尔结果字段
     */
    template<typename Service>
    void sendCommand(const typename rclcpp::Client<Service>::SharedPtr &client,
                     const typename Service::Request::SharedPtr &request, bool Service::Response::*accepted) {
        const std::string name = client->get_service_name();
        if (!client->service_is_ready()) {
            RCLCPP_WARN(get_logger(), "服务未就绪: %s", name.c_str());
            return;
        }
        client->prune_requests_older_than(std::chrono::system_clock::now() - std::chrono::seconds(30));
        client->async_send_request(
            request, [logger = get_logger(), name, accepted](typename rclcpp::Client<Service>::SharedFuture result) {
                const auto response = result.get();
                RCLCPP_INFO(logger, "%s: %s", name.c_str(), (*response).*accepted ? "已接受" : "已拒绝");
            });
    }

    /**
     * @brief 校验单条轨迹并转发到配置的输出话题
     * @param msg 待转换的设定点消息
     */
    void onAutonomous(std::shared_ptr<rclcpp::SerializedMessage> msg) {
        Target target;
        if (!makeTarget(fuel_config_.input_type, *msg, std_msgs::msg::Header(), auto_ignore_, target)) {
            return;
        }
        // 保留上游时间戳，只检查其有效性，不与桥接节点的时钟比较。
        const auto &stamp = target.header.stamp;
        if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000 || (stamp.sec == 0 && stamp.nanosec == 0)) {
            return;
        }
        if (fuel_config_.input_type == kTarget && target.coordinate_frame != fuel_config_.frame) {
            return;
        }
        target.coordinate_frame = fuel_config_.frame;
        publisher_->publish(target);
    }

    rclcpp::Publisher<PoseStamped>::SharedPtr vision_pose_pub_;
    rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<VisionReset>::SharedPtr vision_reset_pub_;
    rclcpp::Subscription<LvinsReset>::SharedPtr lvins_reset_sub_;
    std::optional<std::uint64_t> last_lvins_reset_count_;
    Preset aslz_config_, fuel_config_;
    std::optional<std::string> fuel_config_error_;
    rclcpp::Service<SetSource>::SharedPtr source_service_;
    std::chrono::nanoseconds manual_period_{};
    Axis forward_{}, lateral_{}, vertical_{}, yaw_rate_{};
    std::array<size_t, 3> button_indices_{};
    std::array<bool, 3> buttons_down_{};
    bool joy_received_ = false;
    Target manual_target_;
    rclcpp::Subscription<Joy>::SharedPtr joy_sub_;
    rclcpp::Client<Arm>::SharedPtr arm_client_;
    rclcpp::Client<Mode>::SharedPtr mode_client_;
    rclcpp::TimerBase::SharedPtr manual_timer_;

    uint16_t auto_ignore_ = 0;
    rclcpp::GenericSubscription::SharedPtr auto_sub_;
    rclcpp::Publisher<Target>::SharedPtr publisher_;
};
} // namespace fcu_bridge

/**
 * @brief 启动消息桥
 * @param argc 参数数量
 * @param argv ROS 参数
 * @return 成功为 0，失败为 1
 */
int main(int argc, char **argv) {
    int result = 0;
    try {
        rclcpp::init(argc, argv);
        auto bridge = std::make_shared<fcu_bridge::Bridge>();
        bridge->start();
        rclcpp::spin(bridge);
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("fcu_bridge"), "%s", error.what());
        result = 1;
    }
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return result;
}
