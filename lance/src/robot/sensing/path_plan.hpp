/*******************************************************************************
*   Copyright (C) 2025-2026 Cardinal Space Mining Club                         *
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

#include <string_view>

#include <rclcpp/rclcpp.hpp>

#include <Eigen/Core>

#include <nav_msgs/msg/path.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>

#include <cardinal_perception/srv/update_path_planning_mode.hpp>

#include <csm_utils/ros_utils.hpp>


namespace lance
{

class PathPlanInterface : public util::UsingRosAliases
{
public:
    using PathMsg = nav_msgs::msg::Path;
    using PoseStampedMsg = geometry_msgs::msg::PoseStamped;
    using PointStampedMsg = geometry_msgs::msg::PointStamped;
    using UpdatePathPlanSrv = cardinal_perception::srv::UpdatePathPlanningMode;

    using Vec3f = Eigen::Vector3f;

public:
    PathPlanInterface(RclNode&);

public:
    void init(const Vec3f&, std::string_view);
    void init(const PoseStampedMsg&);
    void init(const PointStampedMsg&);
    void cancel();

    /* Sends the last request again (e.g. if it was never answered). */
    void resend();

    bool hasPath() const;
    const PathMsg* getPath() const;
    void clearPath();

    /* Path freshness and origin, by this node's clock at receipt (a clock
     * offset to perception's machine must not matter). nav_msgs/Path carries
     * no request id, so a path counts as answering the current request only
     * if it arrived settle_s after perception acknowledged that request:
     * one still in flight for the previous goal is ignored. */
    bool isPathForCurrentRequest(double settle_s) const;
    /* Perception publishes an empty path when planning fails. */
    bool isPlanFailed() const;
    double pathAge() const;     // infinity if none
    double requestAge() const;  // since the last request; infinity if none

protected:
    void sendRequest(const UpdatePathPlanSrv::Request::SharedPtr& request);
    void receivePath(const PathMsg::ConstSharedPtr& path);

protected:
    RclClock::ConstSharedPtr rcl_clock;

    RclSubPtr<PathMsg> path_sub;
    RclClientPtr<UpdatePathPlanSrv> pplan_control_client;

    PathMsg::ConstSharedPtr last_path{nullptr};
    UpdatePathPlanSrv::Request::SharedPtr last_request{nullptr};

    uint64_t request_number{0};
    double request_time{-1.};
    double acknowledge_time{-1.};
    double path_receive_time{-1.};
};

};  // namespace lance
