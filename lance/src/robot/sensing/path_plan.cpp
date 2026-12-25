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

#include "path_plan.hpp"

#include <limits>

#include "robot/core/ros_interface.hpp"


namespace lance
{

PathPlanInterface::PathPlanInterface(RclNode& node) :
    rcl_clock{node.get_clock()},
    path_sub{node.create_subscription<PathMsg>(
        lance::PERCEPTION_PATH_TOPIC,
        rclcpp::SensorDataQoS{},
        [this](const PathMsg::ConstSharedPtr& msg)
        { this->receivePath(msg); })},
    pplan_control_client{node.create_client<UpdatePathPlanSrv>(
        lance::PERCEPTION_PPLAN_CONTROL_TOPIC)}
{
}


void PathPlanInterface::init(const Vec3f& arena_dest, std::string_view frame_id)
{
    auto req = std::make_shared<UpdatePathPlanSrv::Request>();
    req->target.header.frame_id = frame_id;
    req->target.header.stamp = this->rcl_clock->now();
    req->target.pose.position.x = arena_dest.x();
    req->target.pose.position.y = arena_dest.y();
    req->target.pose.position.z = arena_dest.z();
    req->completed = false;

    this->sendRequest(req);
}
void PathPlanInterface::init(const PoseStampedMsg& dest)
{
    auto req = std::make_shared<UpdatePathPlanSrv::Request>();
    req->target = dest;
    req->completed = false;

    this->sendRequest(req);
}
void PathPlanInterface::init(const PointStampedMsg& dest)
{
    auto req = std::make_shared<UpdatePathPlanSrv::Request>();
    req->target.header = dest.header;
    req->target.pose.position = dest.point;
    req->completed = false;

    this->sendRequest(req);
}
void PathPlanInterface::cancel()
{
    auto req = std::make_shared<UpdatePathPlanSrv::Request>();
    req->completed = true;

    this->last_request.reset();
    this->request_time = -1.;
    this->acknowledge_time = -1.;
    const uint64_t number = ++this->request_number;

    this->pplan_control_client->async_send_request(
        req,
        [this, number](RclClient<UpdatePathPlanSrv>::SharedFuture)
        {
            // a goal requested after this cancel keeps its path
            if (number == this->request_number)
            {
                this->clearPath();
            }
        });
}

void PathPlanInterface::resend()
{
    if (this->last_request)
    {
        this->sendRequest(this->last_request);
    }
}

bool PathPlanInterface::hasPath() const
{
    return this->last_path.operator bool();
}
const PathPlanInterface::PathMsg* PathPlanInterface::getPath() const
{
    return this->last_path ? this->last_path.get() : nullptr;
}

void PathPlanInterface::clearPath()
{
    this->last_path.reset();
    this->path_receive_time = -1.;
}

bool PathPlanInterface::isPathForCurrentRequest(double settle_s) const
{
    return this->last_path && this->acknowledge_time >= 0. &&
           this->path_receive_time >= this->acknowledge_time + settle_s;
}

bool PathPlanInterface::isPlanFailed() const
{
    return this->last_path && this->last_path->poses.empty();
}

double PathPlanInterface::pathAge() const
{
    return this->path_receive_time < 0.
               ? std::numeric_limits<double>::infinity()
               : this->rcl_clock->now().seconds() - this->path_receive_time;
}

double PathPlanInterface::requestAge() const
{
    return this->request_time < 0.
               ? std::numeric_limits<double>::infinity()
               : this->rcl_clock->now().seconds() - this->request_time;
}


void PathPlanInterface::sendRequest(
    const UpdatePathPlanSrv::Request::SharedPtr& request)
{
    this->last_request = request;
    this->request_time = this->rcl_clock->now().seconds();
    this->acknowledge_time = -1.;
    const uint64_t number = ++this->request_number;

    this->pplan_control_client->async_send_request(
        request,
        [this, number](RclClient<UpdatePathPlanSrv>::SharedFuture)
        {
            if (number == this->request_number)
            {
                this->acknowledge_time = this->rcl_clock->now().seconds();
            }
        });
}

void PathPlanInterface::receivePath(const PathMsg::ConstSharedPtr& path)
{
    this->last_path = path;
    this->path_receive_time = this->rcl_clock->now().seconds();
}

};  // namespace lance
