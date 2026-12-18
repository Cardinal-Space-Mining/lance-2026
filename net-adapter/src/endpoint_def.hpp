/*******************************************************************************
*   Copyright (C) 2024-2026 Cardinal Space Mining Club                         *
*                                                                              *
*                                 ;xxxxxxx:                                    *
*                                ;$$$$$$$$$       ...::..                      *
*                                $$$$$$$$$$x   .:::::::::::..                  *
*                             x$$$$$$$$$$$$$$::::::::::::::::.                 *
*                         :$$$$$&X;      .xX:::::::::::::.::...                *
*                 .$$Xx++$$$$+  :::.     :;:   .::::::.  ....  :               *
*                :$$$$$$$$$  ;:      ;xXXXXXXXx  .::.  .::::. .:.              *
*               :$$$$$$$$: ;      ;xXXXXXXXXXXXXx: ..::::::  .::.              *
*              ;$$$$$$$$ ::   :;XXXXXXXXXXXXXXXXXX+ .::::.  .:::               *
*               X$$$$$X : +XXXXXXXXXXXXXXXXXXXXXXXX; .::  .::::.               *
*                .$$$$ :xXXXXXXXXXXXXXXXXXXXXXXXXXXX.   .:::::.                *
*                 X$$X XXXXXXXXXXXXXXXXXXXXXXXXXXXXx:  .::::.                  *
*                 $$$:.XXXXXXXXXXXXXXXXXXXXXXXXXXX  ;; ..:.                    *
*                 $$& :XXXXXXXXXXXXXXXXXXXXXXXX;  +XX; X$$;                    *
*                 $$$: XXXXXXXXXXXXXXXXXXXXXX; :XXXXX; X$$;                    *
*                 X$$X XXXXXXXXXXXXXXXXXXX; .+XXXXXXX; $$$                     *
*                 $$$$ ;XXXXXXXXXXXXXXX+  +XXXXXXXXx+ X$$$+                    *
*               x$$$$$X ;XXXXXXXXXXX+ :xXXXXXXXX+   .;$$$$$$                   *
*              +$$$$$$$$ ;XXXXXXx;;+XXXXXXXXX+    : +$$$$$$$$                  *
*               +$$$$$$$$: xXXXXXXXXXXXXXX+      ; X$$$$$$$$                   *
*                :$$$$$$$$$. +XXXXXXXXX;      ;: x$$$$$$$$$                    *
*                ;x$$$$XX$$$$+ .;+X+      :;: :$$$$$xX$$$X                     *
*               ;;;;;;;;;;X$$$$$$$+      :X$$$$$$&.                            *
*               ;;;;;;;:;;;;;x$$$$$$$$$$$$$$$$x.                               *
*               :;;;;;;;;;;;;.  :$$$$$$$$$$X                                   *
*                .;;;;;;;;:;;    +$$$$$$$$$                                    *
*                  .;;;;;;.       X$$$$$$$:                                    *
*                                                                              *
*   Unless required by applicable law or agreed to in writing, software        *
*   distributed under the License is distributed on an "AS IS" BASIS,          *
*   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.   *
*   See the License for the specific language governing permissions and        *
*   limitations under the License.                                             *
*                                                                              *
*******************************************************************************/

#pragma once

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <zenoh.hxx>
#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float32.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include <net_adapter/msg/bytes.hpp>
#include <net_adapter/msg/net_bandwidth.hpp>

#include <csm_utils/ros_utils.hpp>

#include "util/zenoh_utils.hpp"
#include "core/delay_queue.hpp"
#include "core/bandwidth_monitor.hpp"
#include "core/latency_ping.hpp"

#include "adapters/joy_adapter.hpp"
#include "adapters/talon_adapter.hpp"
#include "adapters/generic_adapter.hpp"
#include "adapters/ms136_imu_adapter.hpp"
#include "adapters/ms136_scan_adapter.hpp"

#include "endpoint_traits.hpp"


#define DEFAULT_ROBOT_HOSTNAME  "10.11.11.15"
#define DEFAULT_CLIENT_HOSTNAME "10.11.11.1"

#ifndef ENABLE_NET_DELAY
    #define ENABLE_NET_DELAY 1
#endif


template<EndPoint E>
class EndPointNode : public rclcpp::Node
{
public:
    EndPointNode();

private:
    using StdInt8Adapter = GenericAdapter<std_msgs::msg::Int8>;
    using StdInt32Adapter = GenericAdapter<std_msgs::msg::Int32>;
    using StdFloat32Adapter = GenericAdapter<std_msgs::msg::Float32>;
    template<int Compression = 0>
    using BytesAdapter = GenericAdapter<net_adapter::msg::Bytes, Compression>;

    struct ClockRateLimit
    {
        static constexpr char const* PARAM_NAME = "max_clock_pub_freq";
        static constexpr float DEFAULT_FREQ = 100.f;
    };
    using ClockAdapter =
        RateLimitedGenericAdapter<rosgraph_msgs::msg::Clock, ClockRateLimit>;

private:
    template<typename AdapterT, DataFlow D>
    using ApTraits = AdapterTraits<AdapterT, D, E>;
    template<typename AdapterT, DataFlow D>
    using Channel = typename ApTraits<AdapterT, D>::ChannelT;

    constexpr static bool Is_Robot = (E == ROBOT_ENDPOINT);
    constexpr static bool Is_Client = (E == CLIENT_ENDPOINT);

private:
    constexpr static char const* NODE_NAME =
        (Is_Robot ? "robot_redux_endpoint" : "client_redux_endpoint");
    constexpr static char const* CONNECTION_PARAM_NAME =
        (Is_Robot ? "client_hostname" : "robot_hostname");
    constexpr static char const* DEFAULT_CONNECTION_HOSTNAME =
        (Is_Robot ? DEFAULT_CLIENT_HOSTNAME : DEFAULT_ROBOT_HOSTNAME);
    constexpr static char const* BANDWIDTH_TOPIC =
        (Is_Robot ? "lance/net_bandwidth/robot" : "lance/net_bandwidth/client");

private:
    class LatencyPublisher
    {
    public:
        LatencyPublisher(rclcpp::Node&, LatencyPing&, const std::string&);

    private:
        rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr latency_pub;
        rclcpp::TimerBase::SharedPtr ping_timer;
    };
    class NoLatencyPublisher
    {
    public:
        inline NoLatencyPublisher(
            rclcpp::Node&,
            LatencyPing&,
            const std::string&)
        {
        }
    };

    using LatencyPublisherT =
        std::conditional_t<Is_Client, LatencyPublisher, NoLatencyPublisher>;

private:
    /* Lidar scans in one of two layouts. Gazebo's sim cloud is a fixed
     * 5040-point dense grid of x, y, z, reflective (MS136SimScanAdapter).
     * The multiScan driver, and LunaSIM, publish the driver's layout with
     * layer, index, range and reflective fields (MS136ScanAdapter). */
    template<DataFlow D>
    class MS136ScanChannel
    {
    public:
        MS136ScanChannel(
            rclcpp::Node&,
            zenoh::Session&,
            const std::string&,
            const rclcpp::QoS&,
            bool use_gazebo_layout,
            DelayQueue* = nullptr,
            BandwidthMonitor* = nullptr);

    private:
        std::shared_ptr<void> data;
    };

    template<DataFlow D>
    class SimClockChannel
    {
    public:
        SimClockChannel(
            rclcpp::Node&,
            zenoh::Session&,
            const std::string&,
            const rclcpp::QoS&,
            bool is_sim,
            DelayQueue* = nullptr,
            BandwidthMonitor* = nullptr);

    private:
        std::shared_ptr<void> data{nullptr};
    };

    template<DataFlow D>
    class TalonDataChannelsGroup
    {
        using InfoChannelT = Channel<TalonInfoAdapter, D>;
        using CtrlsChannelT = Channel<TalonCtrlAdapter, D>;
        using FaultsChannelT = Channel<TalonFaultsAdapter, D>;

    public:
        TalonDataChannelsGroup(
            rclcpp::Node& node,
            zenoh::Session& zsh,
            const std::vector<std::string>& topics,
            const rclcpp::QoS& qos,
            DelayQueue* dq,
            BandwidthMonitor* bw);

    private:
        std::vector<InfoChannelT> info_channels;
        std::vector<CtrlsChannelT> ctrl_channels;
        std::vector<FaultsChannelT> faults_channels;
    };

private:
    /* Reads `sim_scan_format`: which scan layout a sim publishes. "gazebo"
     * (the default, csm-sim) or "driver" (LunaSIM). Real sensors always use
     * the driver layout, so the parameter only matters when is_sim is set.
     * Robot and client must agree, since the two adapters project the
     * dense grid differently. */
    static bool readUseGazeboScanLayout(rclcpp::Node& node, bool is_sim);

    /* Returns a pointer to the delay queue when a delay is configured,
     * nullptr otherwise. Used during member initialisation so that adapters
     * self-wire onto the buffer (non-null) or go direct to zenoh (null). */
    inline DelayQueue* getQueue()
    {
#if ENABLE_NET_DELAY
        return this->delay_queue.getDelay().count() > 0 ? &this->delay_queue
                                                        : nullptr;
#else
        return nullptr;
#endif
    }

private:
    zenoh::Session zsh;
    // Before delay_queue: must outlive queued sends that count into it
    BandwidthMonitor bandwidth;
    DelayQueue delay_queue;

    LatencyPing latency_ping;
    LatencyPublisherT latency_pub;

    const bool is_sim;
    const bool use_gazebo_scan_layout;

    Channel<JoyAdapter, CLIENT_TO_ROBOT> joy;
    Channel<StdInt32Adapter, CLIENT_TO_ROBOT> watchdog_status;
    Channel<BytesAdapter<0>, CLIENT_TO_ROBOT> remote_commands;

    MS136ScanChannel<ROBOT_TO_CLIENT> lidar_scan;
    Channel<MS136ImuAdapter, ROBOT_TO_CLIENT> imu;

    TalonDataChannelsGroup<ROBOT_TO_CLIENT> talon_data;

    Channel<BytesAdapter<15>, ROBOT_TO_CLIENT> telemetry;
    Channel<StdFloat32Adapter, ROBOT_TO_CLIENT> hopper_fullness;
    Channel<StdInt8Adapter, ROBOT_TO_CLIENT> relay_status;

    SimClockChannel<ROBOT_TO_CLIENT> sim_clock;

    // Declared last: every channel has registered with `bandwidth` by now
    rclcpp::Publisher<net_adapter::msg::NetBandwidth>::SharedPtr bandwidth_pub;
    rclcpp::TimerBase::SharedPtr bandwidth_timer;
};



// ---

#define PARAMS_FROM_TOPIC(topic)                                  \
    *this, zsh, topic, rclcpp::SensorDataQoS{}, this->getQueue(), \
        &this->bandwidth
#define PARAMS_FROM_TOPIC_SIM(topic)                          \
    *this, zsh, topic, rclcpp::SensorDataQoS{}, this->is_sim, \
        this->getQueue(), &this->bandwidth
#define PARAMS_FROM_TOPICS(...)                                         \
    *this, zsh, __VA_ARGS__, rclcpp::SensorDataQoS{}, this->getQueue(), \
        &this->bandwidth

template<EndPoint E>
EndPointNode<E>::EndPointNode() :
    Node{NODE_NAME},
    zsh{zenoh::Session::open(
        util::configDirectConnectTo(
            util::declare_and_get_param<std::string>(
                *this,
                CONNECTION_PARAM_NAME,
                DEFAULT_CONNECTION_HOSTNAME),
            util::declare_and_get_param<int>(*this, "net_batch_size", 65535),
            util::declare_and_get_param<int>(
                *this,
                "listen_port",
                util::DEFAULT_PORT)))},
    delay_queue{std::chrono::duration<double>{
        util::declare_and_get_param(*this, "net_delay_s", 0.0)}},

    latency_ping{zsh, this->getQueue(), Is_Client ? 1 : 2},
    latency_pub{*this, this->latency_ping, "lance/net_latency"},

    is_sim{util::declare_and_get_param(*this, "is_sim", false)},
    use_gazebo_scan_layout{readUseGazeboScanLayout(*this, this->is_sim)},

    joy{PARAMS_FROM_TOPIC("lance/joy_ctrl")},
    watchdog_status{PARAMS_FROM_TOPIC("lance/watchdog_status")},
    remote_commands{PARAMS_FROM_TOPIC("lance/remote_cmds")},

    lidar_scan{
        *this,
        zsh,
        "multiscan/lidar_scan",
        rclcpp::SensorDataQoS{},
        this->use_gazebo_scan_layout,
        this->getQueue(),
        &this->bandwidth},
    imu{PARAMS_FROM_TOPIC("multiscan/imu")},

    talon_data{PARAMS_FROM_TOPICS(
        {"lance/track_left",
         "lance/track_right",
         "lance/trencher",
         "lance/hopper_belt",
         "lance/hopper_act"})},

    telemetry{PARAMS_FROM_TOPIC("lance/telemetry")},
    hopper_fullness{PARAMS_FROM_TOPIC("lance/hopper_fullness")},
    relay_status{PARAMS_FROM_TOPIC("lance/relay_status")},

    sim_clock{PARAMS_FROM_TOPIC_SIM("/clock")},

    bandwidth_pub{this->create_publisher<net_adapter::msg::NetBandwidth>(
        BANDWIDTH_TOPIC,
        rclcpp::SensorDataQoS{})},
    bandwidth_timer{this->create_wall_timer(
        std::chrono::duration<double>{
            util::declare_and_get_param(*this, "bandwidth_pub_period_s", 1.0)},
        [this]()
        {
            net_adapter::msg::NetBandwidth msg;
            this->bandwidth.sample(msg);
            msg.stamp = this->now();
            this->bandwidth_pub->publish(msg);
        })}
{
#if ENABLE_NET_DELAY
    this->delay_queue.startThread();
#endif
}

#undef PARAMS_FROM_TOPIC
#undef PARAMS_FROM_TOPIC_SIM
#undef PARAMS_FROM_TOPICS



template<EndPoint E>
bool EndPointNode<E>::readUseGazeboScanLayout(rclcpp::Node& node, bool is_sim)
{
    const std::string format = util::declare_and_get_param<std::string>(
        node,
        "sim_scan_format",
        "gazebo");
    if (format != "gazebo" && format != "driver")
    {
        RCLCPP_ERROR(
            node.get_logger(),
            "sim_scan_format must be \"gazebo\" or \"driver\", not \"%s\"",
            format.c_str());
        throw std::invalid_argument("invalid sim_scan_format");
    }
    return is_sim && format == "gazebo";
}

template<EndPoint E>
EndPointNode<E>::LatencyPublisher::LatencyPublisher(
    rclcpp::Node& node,
    LatencyPing& pinger,
    const std::string& topic) :
    latency_pub{node.create_publisher<std_msgs::msg::Int32>(
        topic,
        rclcpp::SensorDataQoS{})},
    ping_timer{node.create_wall_timer(
        std::chrono::milliseconds{250},
        [&pinger, this]()
        {
            pinger.ping();
            if (pinger.hasResults())
            {
                this->latency_pub->publish(
                    std_msgs::msg::Int32{}.set__data(
                        static_cast<int32_t>(
                            pinger.avgLatency<std::chrono::milliseconds>()
                                .count())));
                pinger.clearResults();
            }
        })}
{
}


template<EndPoint E>
template<DataFlow D>
EndPointNode<E>::MS136ScanChannel<D>::MS136ScanChannel(
    rclcpp::Node& node,
    zenoh::Session& zsh,
    const std::string& topic,
    const rclcpp::QoS& qos,
    bool use_gazebo_layout,
    DelayQueue* dq,
    BandwidthMonitor* bw)
{
    using SimChannelT = Channel<MS136SimScanAdapter, D>;
    using LiveChannelT = Channel<MS136ScanAdapter, D>;

    if (use_gazebo_layout)
    {
        this->data =
            std::make_shared<SimChannelT>(node, zsh, topic, qos, dq, bw);
    }
    else
    {
        this->data =
            std::make_shared<LiveChannelT>(node, zsh, topic, qos, dq, bw);
    }
}

template<EndPoint E>
template<DataFlow D>
EndPointNode<E>::SimClockChannel<D>::SimClockChannel(
    rclcpp::Node& node,
    zenoh::Session& zsh,
    const std::string& topic,
    const rclcpp::QoS& qos,
    bool is_sim,
    DelayQueue* dq,
    BandwidthMonitor* bw)
{
    using ChannelT = Channel<ClockAdapter, D>;

    if (is_sim)
    {
        this->data = std::make_shared<ChannelT>(node, zsh, topic, qos, dq, bw);
    }
}

template<EndPoint E>
template<DataFlow D>
EndPointNode<E>::TalonDataChannelsGroup<D>::TalonDataChannelsGroup(
    rclcpp::Node& node,
    zenoh::Session& zsh,
    const std::vector<std::string>& topics,
    const rclcpp::QoS& qos,
    DelayQueue* dq,
    BandwidthMonitor* bw)
{
    this->info_channels.reserve(topics.size());
    this->ctrl_channels.reserve(topics.size());
    this->faults_channels.reserve(topics.size());
    for (const std::string& base_topic : topics)
    {
        this->info_channels
            .emplace_back(node, zsh, (base_topic + "/info"), qos, dq, bw);
        this->ctrl_channels
            .emplace_back(node, zsh, (base_topic + "/ctrl"), qos, dq, bw);
        this->faults_channels
            .emplace_back(node, zsh, (base_topic + "/faults"), qos, dq, bw);
    }
}
