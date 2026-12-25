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

#include "traversal_controller.hpp"

#include <chrono>
#include <memory>
#include <sstream>
#include <iostream>

#include <csm_utils/geometry.hpp>

#include "robot/model/dynamics.hpp"
#include "robot/model/geometry.hpp"
#include "robot/model/kinematics.hpp"


using namespace util::geom::cvt::ops;


/* Compute the radius-per-max-corner-deviation coefficient for a junction
 * with a bend of theta degrees. The radius in this case is that of the arc
 * that is tangent to both path segments. */
template<typename F>
inline F computeJunctionRadiusCoeff(F cos_theta)
{
    const F cos_half_theta =
        std::sqrt(static_cast<F>(0.5) + cos_theta * static_cast<F>(0.5));
    return cos_half_theta / (static_cast<F>(1) - cos_half_theta);
}


namespace lance
{

TraversalController::TraversalController(
    const RobotParams& params,
    SensingInterfaces& sensing_interfaces) :
    params{params},
    tf_cache{sensing_interfaces.tf_cache},
    pplan_interface{sensing_interfaces.path_plan_interface}
{
}


void TraversalController::initializePoint(const Vec2f& dest, const Vec2f& dir)
{
    this->pplan_interface.clearPath();
    this->arena_dest_direction = dir.normalized();
    this->destination_type = dir.squaredNorm() > 0.f ? DestinationType::POSE
                                                     : DestinationType::POINT;

    if (this->updateNeedsTraversal(dest, KeyFrame::ARENA_FRAME))
    {
        this->pplan_interface.init(
            Vec3f{dest.x(), dest.y(), 0.f},
            this->tf_cache.arena_frame_id);
    }

    this->state = State::INITIALIZATION;
}

void TraversalController::initializePoint(
    const PointStampedMsg& dest,
    const Vec2f& dir)
{
    this->pplan_interface.clearPath();
    this->arena_dest_direction = dir.normalized();
    this->destination_type = dir.squaredNorm() > 0.f ? DestinationType::POSE
                                                     : DestinationType::POINT;

    if (this->updateNeedsTraversal(
            Vec2f{dest.point.x, dest.point.y},
            this->tf_cache.resolveKeyFrame(dest.header.frame_id)))
    {
        this->pplan_interface.init(dest);
    }

    this->state = State::INITIALIZATION;
}

void TraversalController::initializePose(const PoseStampedMsg& dest)
{
    this->pplan_interface.clearPath();

    lance::geom::Quatf q;
    q << dest.pose.orientation;
    const KeyFrame k = this->tf_cache.resolveKeyFrame(dest.header.frame_id);
    if (q.squaredNorm() > 0.5f && k == KeyFrame::ARENA_FRAME)
    {
        // TODO: compute target orientation in whatever frame is passed!
        const float theta = lance::geom::quatToYaw(q);

        this->destination_type = DestinationType::POSE;
        this->arena_dest_direction = Vec2f{std::cos(theta), std::sin(theta)};
    }
    else
    {
        this->destination_type = DestinationType::POINT;
        this->arena_dest_direction = Vec2f::Zero();
    }

    if (this->updateNeedsTraversal(
            Vec2f{dest.pose.position.x, dest.pose.position.y},
            k))
    {
        this->pplan_interface.init(dest);
    }

    this->state = State::INITIALIZATION;
}

void TraversalController::initializePose(const Pose3f& dest, KeyFrame frame_id)
{
    this->pplan_interface.clearPath();

    if (dest.quat.squaredNorm() > 0.5f && frame_id == KeyFrame::ARENA_FRAME)
    {
        // TODO: compute target orientation in whatever frame is passed!
        const float theta = lance::geom::quatToYaw(dest.quat);

        this->destination_type = DestinationType::POSE;
        this->arena_dest_direction = Vec2f{std::cos(theta), std::sin(theta)};
    }
    else
    {
        this->destination_type = DestinationType::POINT;
        this->arena_dest_direction = Vec2f::Zero();
    }

    if (this->updateNeedsTraversal(dest.vec.template head<2>(), frame_id))
    {
        this->pplan_interface.init(
            dest.vec,
            this->tf_cache.getFrameId(frame_id));
    }

    this->state = State::INITIALIZATION;
}

void TraversalController::initializeZone(
    const Vec2f& dest_min,
    const Vec2f& dest_max)
{
    this->pplan_interface.clearPath();
    this->arena_dest_zone.min() = dest_min;
    this->arena_dest_zone.max() = dest_max;
    this->arena_dest_direction = Vec2f::Zero();
    this->destination_type = DestinationType::ZONE;
    this->dest_frame = KeyFrame::INVALID_FRAME;
    this->wait_reason = WaitReason::NONE;  // new goal: reset quietly

    if (this->tf_cache.hasTf(ROBOT_TO_ARENA_TF) &&
        this->arena_dest_zone.contains(this->tf_cache.getTf(ROBOT_TO_ARENA_TF)
                                           ->pose.vec.template head<2>()))
    {
        this->state = State::FINISHED;
        return;
    }

    this->pplan_interface.init(
        Vec3f{
            (dest_min.x() + dest_max.x()) * 0.5f,
            (dest_min.y() + dest_max.y()) * 0.5f,
            0.f},
        this->tf_cache.arena_frame_id);

    this->state = State::INITIALIZATION;
}


bool TraversalController::isFinished()
{
    return this->state == State::FINISHED;
}

void TraversalController::setCancelled()
{
    this->pplan_interface.cancel();

    this->state = State::FINISHED;
}

void TraversalController::iterate(
    const RobotMotorStatus& motor_status,
    RobotMotorCommands& commands)
{
    commands.disableAll();

    switch (this->state)
    {
        case State::INITIALIZATION:
        {
            if (motor_status.getHopperActNormalizedValue() <
                this->params.hopper_actuator_traversal_target_val)
            {
                commands.setHopperActSpeed(
                    this->params.hopper_actuator_max_speed);
                break;
            }
            if (this->need_traverse && !this->waitForPath())
            {
                break;
            }

            this->prev_left_velocity =
                static_cast<float>(lance::trackMotorRpsToGroundMps(
                    motor_status.track_left.velocity));
            this->prev_right_velocity =
                static_cast<float>(lance::trackMotorRpsToGroundMps(
                    motor_status.track_right.velocity));

            this->state =
                this->need_traverse ? State::FOLLOW_PATH : State::REORIENT;
            [[fallthrough]];
        }
        case State::FOLLOW_PATH:
        {
            if (!this->iterateTraversal(motor_status, commands))
            {
                break;
            }
            this->state = State::REORIENT;
            [[fallthrough]];
        }
        case State::REORIENT:
        {
            if (!this->iterateReorient(motor_status, commands))
            {
                break;
            }
            this->state = State::FINISHED;
            [[fallthrough]];
        }
        case State::FINISHED:
        {
            this->pplan_interface.cancel();
        }
    }
}



bool TraversalController::updateNeedsTraversal(
    const Vec2f& dest,
    KeyFrame frame)
{
    this->dest_position = dest;
    this->dest_frame = frame;
    this->wait_reason = WaitReason::NONE;  // new goal: reset quietly

    if (this->tf_cache.hasTf(KeyFrame::ROBOT_FRAME, frame) &&
        (this->tf_cache.getTf(KeyFrame::ROBOT_FRAME, frame)
             ->pose.vec.template head<2>() -
         dest)
                .norm() <= this->params.auto_traversal_destination_thresh_m)
    {
        this->need_traverse = false;
    }
    else
    {
        this->need_traverse = true;
    }

    return this->need_traverse;
}


// --- Input checks ------------------------------------------------------------

/* INITIALIZATION: true once a usable path for the current goal is in. Asks
 * again if none arrives within auto_traversal.first_path_timeout_s. */
bool TraversalController::waitForPath()
{
    if (this->checkPathAndTf())
    {
        return true;
    }
    if (this->wait_reason == WaitReason::NO_PATH_YET &&
        this->pplan_interface.requestAge() >
            this->params.auto_traversal_first_path_timeout_s)
    {
        std::cerr << "[TRAVERSAL]: no path within "
                  << this->params.auto_traversal_first_path_timeout_s
                  << " s; requesting again.\n";
        this->pplan_interface.resend();
    }
    return false;
}

/* True if the latest path answers the current goal, is recent and is not a
 * failure report, and odometry is current. Otherwise records why not. */
bool TraversalController::checkPathAndTf()
{
    const PathPlanInterface& pplan = this->pplan_interface;

    if (!pplan.isPathForCurrentRequest(
            this->params.auto_traversal_path_settle_s))
    {
        this->setWaitReason(WaitReason::NO_PATH_YET);
        return false;
    }
    if (pplan.pathAge() > this->params.auto_traversal_path_timeout_s)
    {
        this->setWaitReason(WaitReason::PATH_STALE);
        return false;
    }
    if (pplan.isPlanFailed())
    {
        this->setWaitReason(WaitReason::PLAN_FAILED);
        return false;
    }
    if (!this->isTfFresh())
    {
        return false;
    }

    this->setWaitReason(WaitReason::NONE);
    return true;
}

bool TraversalController::isTfFresh()
{
    if (this->tf_cache.getAge(ODOM_TO_ROBOT_TF) > this->params.tf_timeout_s)
    {
        this->setWaitReason(WaitReason::TF_STALE);
        return false;
    }
    return true;
}

/* Robot within reach of the requested point / pose goal, by TF. True when no
 * goal frame is known (keeps the path-end check alone). */
bool TraversalController::isNearDestination() const
{
    if (this->dest_frame == KeyFrame::INVALID_FRAME)
    {
        return true;
    }
    const auto* tf =
        this->tf_cache.getTf(KeyFrame::ROBOT_FRAME, this->dest_frame);
    if (!tf)
    {
        return false;
    }
    return (tf->pose.vec.template head<2>() - this->dest_position).norm() <=
           this->params.auto_traversal_destination_thresh_m +
               this->params.auto_traversal_goal_tolerance_m;
}

void TraversalController::setWaitReason(WaitReason reason)
{
    if (reason == this->wait_reason)
    {
        return;
    }

    static constexpr const char* REASON_TEXT[]{
        "driving",
        "waiting for a path to the current goal",
        "planning failed, holding until a route is found",
        "path is stale, holding",
        "odometry is stale, holding"};
    std::cerr << "[TRAVERSAL]: " << REASON_TEXT[static_cast<int>(reason)]
              << "\n";

    this->wait_reason = reason;
}


#define K1          (this->params.auto_traversal_stanley_k_coeff)
#define K2          (this->params.auto_traversal_max_path_deviation_m)
#define W_Kp        (this->params.auto_traversal_angular_kp)
#define Dt          (this->params.iteration_period_seconds)
#define V_max       (this->params.auto_traversal_max_track_velocity_mps)
#define A_max       (this->params.auto_traversal_max_track_acceleration_mpss)
#define W_max       (this->params.auto_traversal_max_angular_velocity_rps)
#define Al_max      (this->params.auto_traversal_max_angular_accel_rpss)
#define V_delta_max (A_max * Dt)

bool TraversalController::iterateTraversal(
    const RobotMotorStatus& motor_status,
    RobotMotorCommands& commands)
{
    // stale or failed inputs: hold still (commands start disabled)
    if (!this->checkPathAndTf())
    {
        return false;
    }
    const PathMsg* path = this->pplan_interface.getPath();

    // 1. OBTAIN KEYPOINTS RELATIVE TO BASE LINK -------------------------------
    std::vector<Vec2f> keypoints;
    keypoints.resize(path->poses.size());

    if (path->header.frame_id != this->params.robot_frame_id)
    {
        const auto* tf =
            this->tf_cache.getTf(path->header.frame_id, ROBOT_FRAME);
        if (tf)
        {
            Vec3f tmp;
            for (size_t i = 0; i < keypoints.size(); i++)
            {
                const auto& pt = path->poses[i].pose.position;
                keypoints[i] = (tf->tf * (tmp << pt)).template head<2>();
            }
        }
        else
        {
            return false;
        }
    }
    else
    {
        for (size_t i = 0; i < keypoints.size(); i++)
        {
            const auto& pt = path->poses[i].pose.position;
            keypoints[i].x() = static_cast<float>(pt.x);
            keypoints[i].y() = static_cast<float>(pt.y);
        }
    }

    // 2. Exit if final keypoint has been reached ------------------------------
    switch (this->destination_type)
    {
        case DestinationType::POINT:
        case DestinationType::POSE:
        {
            // the path's end alone isn't enough: a path planned for an
            // earlier goal can end right next to the robot
            if (keypoints.back().norm() <=
                    this->params.auto_traversal_destination_thresh_m &&
                this->isNearDestination())
            {
                commands.disableTracks();
                return true;
            }
            break;
        }
        case DestinationType::ZONE:
        {
            const auto* tf = this->tf_cache.getTf(ROBOT_TO_ARENA_TF);
            if (tf &&
                this->arena_dest_zone.contains(tf->pose.vec.template head<2>()))
            {
                commands.disableTracks();
                return true;
            }
            break;
        }
    }

    // 3. FIND TARGET SEGMENT OR KEYPOINT --------------------------------------
    size_t seg_beg_idx = 0;
    size_t seg_end_idx = 0;
    float seg_proj_t = 0.f;
    for (size_t i = 1; i < keypoints.size(); i++)
    {
        const auto& prev = keypoints[i - 1];
        const auto& curr = keypoints[i];

        // project the robot base onto the segment formed by the current
        // two keypoints
        Vec2f diff = curr - prev;
        seg_proj_t = (diff.dot(-prev)) / diff.squaredNorm();

        // proj_t > 1.f --> "after" second keypoint
        // proj_t = 1.f --> at second keypoint
        // proj_t = 0.f --> at first keypoint
        // proj_t < 0.f --> "before" first keypoint
        if (seg_proj_t < 1.f)  // "before" second keypoint
        {
            seg_end_idx = i;
            seg_beg_idx = i - 1;
            break;
        }
        else
        {
            seg_beg_idx = seg_end_idx = i;
        }
    }

    // 4. ALGO -----------------------------------------------------------------
    this->runStanley(
        motor_status,
        keypoints,
        seg_beg_idx,
        seg_end_idx,
        seg_proj_t,
        commands);

    return false;
}


bool TraversalController::iterateReorient(
    const RobotMotorStatus& motor_status,
    RobotMotorCommands& commands)
{
    (void)motor_status;

    switch (this->destination_type)
    {
        case DestinationType::POINT:
        case DestinationType::ZONE:
        {
            return true;
        }
        case DestinationType::POSE:
        default:
        {
            break;
        }
    }

    if (!this->isTfFresh())
    {
        return false;  // hold still until localization updates again
    }

    Vec2f target = this->arena_dest_direction;
    const auto* tf = this->tf_cache.getTf(ARENA_TO_ROBOT_TF);
    if (tf)
    {
        target = (tf->pose.quat.toRotationMatrix() *
                  Vec3f{target.x(), target.y(), 0.f})
                     .template head<2>();
    }
    else
    {
        return false;
    }

    // angular error
    const float theta = std::atan2(target.y(), target.x());
    const float theta_abs = std::abs(theta);

    if (theta_abs < this->params.auto_traversal_align_angular_thresh_deg *
                        (std::numbers::pi_v<float> / 180.f))
    {
        return true;
    }

    // angular velocity proportional to error, clamped to parmertarized max
    // const float W = std::clamp((theta * W_Kp), -W_max, W_max);
    const float W =
        std::min(util::kmx::maxStartVel(0.f, theta_abs, Al_max), W_max) *
        (std::signbit(theta) ? -1.f : 1.f);

    const float Vl_target = lance::bodyDynamicsToLeftTrackVelocityMps(0.f, W);
    const float Vr_target = lance::bodyDynamicsToRightTrackVelocityMps(0.f, W);

    float Vl_out, Vr_out;
    util::kmx::applyTrackLimits(Vl_target, Vr_target, V_max, Vl_out, Vr_out);

    commands.setTracksVelocity(
        lance::groundMpsToTrackMotorRps(Vl_out),
        lance::groundMpsToTrackMotorRps(Vr_out));

    return false;
}



void TraversalController::runStanley(
    const RobotMotorStatus& motor_status,
    const std::vector<Vec2f>& keypoints,
    size_t seg_beg_idx,
    size_t seg_end_idx,
    float seg_proj_t,
    RobotMotorCommands& commands)
{
    // 1. Aliases --------------------------------------------------------------
    const float theta_V = this->params.auto_traversal_min_theta_window_deg *
                          (std::numbers::pi_v<float> / 180.f);
    const float KR_inv = -std::log(0.5f) / K2;
    const float Vd_max = V_delta_max;

    // 2. Current state from sensors -------------------------------------------
    float Vl_prev, Vr_prev;
    this->getFilteredPrevVelocities(motor_status, Vl_prev, Vr_prev);

    const float V_prev =
        lance::trackVelocitiesToForwardVelocity(Vl_prev, Vr_prev);
    // const float W_prev =
    //     lance::trackVelocitiesToAngularVelocity(Vl_prev, Vr_prev);

    // 3. Get track targets ----------------------------------------------------
    float Vl_target = 0.f, Vr_target = 0.f;
    // a. Target last keypoint ---
    if (seg_beg_idx == seg_end_idx)
    {
        const Vec2f& S = keypoints[seg_end_idx];
        // angular error
        const float theta = std::atan2(S.y(), S.x());
        // angular velocity proportional to error, clamped to parmertarized max
        const float W = std::clamp(W_Kp * theta, -W_max, W_max);
        // accelerate to full velocity if roughly pointed straight at target
        const float Va = (std::fabs(theta) < theta_V) ? V_max : 0.f;
        // TODO: backpropegation max velocity
        const float Vb = util::kmx::maxStartVel(0.f, S.norm(), A_max);
        // apply minimum of two velocities, and clamp initially to min/max
        // acceleration diffs
        const float Vc =
            std::clamp(std::min(Va, Vb), V_prev - Vd_max, V_prev + Vd_max);
        // differential drive kinematics to get left and right velocities
        Vl_target = lance::bodyDynamicsToLeftTrackVelocityMps(Vc, W);
        Vr_target = lance::bodyDynamicsToRightTrackVelocityMps(Vc, W);
    }
    // b. Target current segment ---
    else
    {
        // calculate junction backpropegated velocity limit
        float Vb = std::numeric_limits<float>::infinity();
        {
            const float max_target_vel = std::min(V_max, V_prev + Vd_max);
            const float max_decell_dist =
                util::kmx::decellDist(max_target_vel, A_max);
            Vec2f pt_a = Vec2f::Zero();
            float sum_dist = 0.f;
            for (size_t i = (seg_proj_t < 0.f ? seg_beg_idx : seg_end_idx);
                 i < keypoints.size() && sum_dist < max_decell_dist;
                 i++)
            {
                const Vec2f& pt_b = keypoints[i];
                const Vec2f seg_a = (pt_b - pt_a);
                sum_dist += seg_a.norm();

                if (sum_dist < max_decell_dist)
                {
                    if (i + 1 < keypoints.size())
                    {
                        const Vec2f& pt_c = keypoints[i + 1];
                        const Vec2f seg_b = (pt_c - pt_b);

                        const float cos_theta =
                            seg_a.normalized().dot(seg_b.normalized());
                        // s is the ratio of radius to juction deviation
                        const float s = ::computeJunctionRadiusCoeff(cos_theta);
                        // multiply s by max deviation to get max radius
                        const float r = (s * K2);
                        // radius times max angular velocity equals max
                        // tangential velocity - use this to backprop
                        // what our current velocity limit should be such
                        // that our acceleration limit is respected
                        Vb = std::min(
                            Vb,
                            util::kmx::maxStartVel(
                                (r * W_max),
                                sum_dist,
                                A_max));
                    }
                    else
                    {
                        Vb = std::min(
                            Vb,
                            util::kmx::maxStartVel(0.f, sum_dist, A_max));
                    }
                }
            }
        }

        // stanley >>>
        // REMEMBER: EVERYTHING RELATIVE TO ROBOT FRAME (P is <0, 0>, X+ is <1, 0>)!!

        // segment start point
        const Vec2f& S1 = keypoints[seg_beg_idx];
        // segment end point
        const Vec2f& S2 = keypoints[seg_end_idx];
        // segment raw difference
        const Vec2f Sd = S2 - S1;
        // time along segment (+extrapolation) of closest point to origin
        const float t = seg_proj_t;
        // closest time clamped to segment range
        const float u = std::clamp(t, 0.f, 1.f);
        // closest point
        const Vec2f M = S1 + (Sd * t);
        // closest point actually on segment
        const Vec2f L = S1 + (Sd * u);
        // heading error from direction to closest point on segment
        const float theta_L = std::atan2(L.y(), L.x());
        // stanley validity angular range as a function of distance form segment
        const float theta_R =
            std::numbers::pi_v<float> * std::exp(-L.norm() * KR_inv);
        // full forward velocity if within angular range, otherwise zero
        const float Va = std::min(
            V_max,
            V_max * std::max(theta_R, theta_V) / std::fabs(theta_L));
        // (std::fabs(theta_L) < std::max(theta_R, theta_V)) ? V_max : 0.f;
        // clamp to backpropegation max vel
        const float Vc = std::min(Va, Vb);
        // clamp forward velocity by max acceleration
        const float Vd = std::clamp(Vc, V_prev - Vd_max, V_prev + Vd_max);
        // angular error from the segment forward direction
        const float theta_S = std::atan2(Sd.y(), Sd.x());
        // stanley crosstrack error angular coeff (angular velocity)
        const float theta_E =
            std::atan(K1 * M.norm() / Vd) * (std::signbit(M.y()) ? -1.f : 1.f);
        // stanley controller output angular velocity
        const float Wa = (theta_S + theta_E);
        // proportional controller output angular velocity
        // const float Wb = (W_Kp * theta_L);
        // use stanley if eq pt is within window, otherwise proportional control
        // const float Wc = (std::fabs(theta_E) < theta_R) ? Wa : Wb;
        // ensure target angular velocity is not larger than max
        const float Wd =
            std::clamp(Wa, -W_max, W_max);  // IGNORE PROPORTIONAL CONTROLLER
        // apply kinematics
        Vl_target = lance::bodyDynamicsToLeftTrackVelocityMps(Vd, Wd);
        Vr_target = lance::bodyDynamicsToRightTrackVelocityMps(Vd, Wd);
    }

    // 4. Apply per-track V, A limits ------------------------------------------
    float Vl_out, Vr_out;
    util::kmx::applyTrackLimits(Vl_target, Vr_target, V_max, Vl_out, Vr_out);

    // 5. Apply ----------------------------------------------------------------
    commands.setTracksVelocity(
        lance::groundMpsToTrackMotorRps(Vl_out),
        lance::groundMpsToTrackMotorRps(Vr_out));

    this->prev_left_velocity = Vl_out;
    this->prev_right_velocity = Vr_out;
}


void TraversalController::getFilteredPrevVelocities(
    const RobotMotorStatus& motor_status,
    float& Vl_prev,
    float& Vr_prev)
{
    const float Vd_max = V_delta_max;
    const float Vl_prev_fb = static_cast<float>(
        lance::trackMotorRpsToGroundMps(motor_status.track_left.velocity));
    const float Vr_prev_fb = static_cast<float>(
        lance::trackMotorRpsToGroundMps(motor_status.track_right.velocity));

    // Use previous targets if the feedback data has a large deviation or is OOB
    const float Vl_prev_err = std::abs((Vl_prev_fb - this->prev_left_velocity));
    const float Vr_prev_err =
        std::abs((Vr_prev_fb - this->prev_right_velocity));

    Vl_prev = (Vl_prev_err > Vd_max || std::abs(Vl_prev_fb) > V_max)
                  ? this->prev_left_velocity
                  : Vl_prev_fb;
    Vr_prev = (Vr_prev_err > Vd_max || std::abs(Vr_prev_fb) > V_max)
                  ? this->prev_right_velocity
                  : Vr_prev_fb;
}

#undef K1
#undef K2
#undef W_Kp
#undef Dt
#undef V_max
#undef A_max
#undef W_max

};  // namespace lance
