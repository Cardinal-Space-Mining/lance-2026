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

#include <string>
#include <vector>
#include <cstdint>
#include <cstring>
#include <concepts>
#include <type_traits>

#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

#include <csm_utils/ros_utils.hpp>

#include "base_adapter.hpp"
#include "../util/filtering.hpp"


/* Plain CDR (de)serialization: the state each GenericAdapter channel owns. */
template<typename MsgT>
class CdrCodec
{
public:
    using ByteBuffer = std::vector<uint8_t>;

public:
    inline CdrCodec(rclcpp::Node&) {}

public:
    bool serialize(ByteBuffer&, const MsgT&);
    bool deserialize(MsgT&, const ByteBuffer&);

protected:
    rclcpp::Serialization<MsgT> serializer{};
};

/* A CdrCodec that drops messages sent faster than a maximum rate (Hz).
 * RateLimitT names the node parameter that sets the rate, and its default:
 *
 *     struct ExampleRateLimit
 *     {
 *         static constexpr char const* PARAM_NAME = "max_example_pub_freq";
 *         static constexpr float DEFAULT_FREQ = 10.f;
 *     };
 *
 * A rate of 0 (or less) sends every message. The bytes sent are the same as
 * CdrCodec's, so the receiving side uses a plain CdrCodec. */
template<typename MsgT, typename RateLimitT>
class RateLimitedCdrCodec : public CdrCodec<MsgT>, public FrequencyFilter
{
    static_assert(
        requires {
            { RateLimitT::PARAM_NAME } -> std::convertible_to<std::string>;
            requires !std::is_member_pointer_v<
                decltype(&RateLimitT::PARAM_NAME)>;
        },
        "RateLimitT needs a static PARAM_NAME string, e.g. "
        "`static constexpr char const* PARAM_NAME = \"max_example_pub_freq\";`");
    static_assert(
        requires {
            { RateLimitT::DEFAULT_FREQ } -> std::convertible_to<float>;
            requires !std::is_member_pointer_v<
                decltype(&RateLimitT::DEFAULT_FREQ)>;
        },
        "RateLimitT needs a static numeric DEFAULT_FREQ (Hz), e.g. "
        "`static constexpr float DEFAULT_FREQ = 10.f;`");

    using typename CdrCodec<MsgT>::ByteBuffer;

public:
    RateLimitedCdrCodec(rclcpp::Node&);

public:
    bool serialize(ByteBuffer&, const MsgT&);

protected:
    const bool is_rate_limited;
};


/* Sends any message type as plain CDR. SubCodecT is the sending side's state
 * (CdrCodec, or a RateLimitedCdrCodec); the receiving side always uses a
 * CdrCodec. */
template<
    typename MsgT,
    int Compression = 0,
    typename SubCodecT = CdrCodec<MsgT>>
class GenericAdapter :
    public BaseAdapter<
        MsgT,
        GenericAdapter<MsgT, Compression, SubCodecT>,
        Compression,
        CdrCodec<MsgT>,
        SubCodecT>
{
    using BaseT = BaseAdapter<
        MsgT,
        GenericAdapter<MsgT, Compression, SubCodecT>,
        Compression,
        CdrCodec<MsgT>,
        SubCodecT>;

    friend BaseT;

    using typename BaseT::SubStateT;
    using typename BaseT::PubStateT;
    using typename BaseT::ByteBuffer;

protected:
    GenericAdapter(rclcpp::Node&);

protected:
    static bool serializeMsg(ByteBuffer&, const MsgT&, SubStateT&);
    static bool deserializeMsg(MsgT&, const ByteBuffer&, PubStateT&);
};

/* A GenericAdapter that sends at most RateLimitT's rate (see
 * RateLimitedCdrCodec). */
template<typename MsgT, typename RateLimitT, int Compression = 0>
using RateLimitedGenericAdapter =
    GenericAdapter<MsgT, Compression, RateLimitedCdrCodec<MsgT, RateLimitT>>;



// --- CdrCodec ----------------------------------------------------------------

template<typename M>
bool CdrCodec<M>::serialize(ByteBuffer& bytes, const M& msg)
{
    rclcpp::SerializedMessage serialized_msg;
    try
    {
        this->serializer.serialize_message(&msg, &serialized_msg);
    }
    catch (const std::exception&)
    {
        return false;
    }

    bytes.resize(serialized_msg.size());
    std::memcpy(
        bytes.data(),
        serialized_msg.get_rcl_serialized_message().buffer,
        serialized_msg.size());

    return true;
}

template<typename M>
bool CdrCodec<M>::deserialize(M& msg, const ByteBuffer& bytes)
{
    rclcpp::SerializedMessage serialized_msg(bytes.size());

    auto& rcl_msg = serialized_msg.get_rcl_serialized_message();
    std::memcpy(rcl_msg.buffer, bytes.data(), bytes.size());
    rcl_msg.buffer_length = bytes.size();

    try
    {
        this->serializer.deserialize_message(&serialized_msg, &msg);
    }
    catch (const std::exception&)
    {
        return false;
    }

    return true;
}


// --- RateLimitedCdrCodec -----------------------------------------------------

template<typename M, typename R>
RateLimitedCdrCodec<M, R>::RateLimitedCdrCodec(rclcpp::Node& node) :
    CdrCodec<M>{node},
    FrequencyFilter{util::declare_and_get_param(
        node,
        R::PARAM_NAME,
        static_cast<float>(R::DEFAULT_FREQ))},
    is_rate_limited{this->max_freq > 0.f}
{
}

template<typename M, typename R>
bool RateLimitedCdrCodec<M, R>::serialize(ByteBuffer& bytes, const M& msg)
{
    if (this->is_rate_limited && !this->freqFilterStatus())
    {
        return false;
    }
    return CdrCodec<M>::serialize(bytes, msg);
}


// --- GenericAdapter ----------------------------------------------------------

template<typename M, int C, typename S>
GenericAdapter<M, C, S>::GenericAdapter(rclcpp::Node& n) : BaseT{n}
{
}

template<typename M, int C, typename S>
bool GenericAdapter<M, C, S>::serializeMsg(
    ByteBuffer& bytes,
    const M& msg,
    SubStateT& state)
{
    return state.serialize(bytes, msg);
}

template<typename M, int C, typename S>
bool GenericAdapter<M, C, S>::deserializeMsg(
    M& msg,
    const ByteBuffer& bytes,
    PubStateT& state)
{
    return state.deserialize(msg, bytes);
}
