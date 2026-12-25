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

#include <zenoh.hxx>


namespace util
{

namespace zenoh_aliases
{
using ZenohPub = ::zenoh::Publisher;
using ZenohSub = ::zenoh::Subscriber<void>;
};  // namespace zenoh_aliases

/* A zenoh peer listening on TCP 7447 that also connects to the peer at
 * `hostname`. With an empty hostname it only listens and the other side
 * connects: the robot side then pairs with whichever client connects. */
/* Peers listen on listen_port and connect to hostname on DEFAULT_PORT. Only
 * a robot and client sharing one machine (sim tests) need another
 * listen_port, since both would otherwise bind the same port. */
constexpr int DEFAULT_PORT = 7447;

inline zenoh::Config configDirectConnectTo(
    const std::string& hostname,
    int batch_size = 65535,
    int listen_port = DEFAULT_PORT)
{
    zenoh::Config config = zenoh::Config::create_default();
    config.insert_json5("mode", "\"peer\"");
    config.insert_json5("scouting/multicast/enabled", "false");
    config.insert_json5(
        "listen/endpoints",
        "[\"tcp/0.0.0.0:" + std::to_string(listen_port) + "\"]");
    if (!hostname.empty())
    {
        config.insert_json5(
            "connect/endpoints",
            "[\"tcp/" + hostname + ":" + std::to_string(DEFAULT_PORT) + "\"]");
    }
    config.insert_json5(
        "transport/link/tx/batch_size",
        std::to_string(batch_size));
    return config;
}

};  // namespace util
