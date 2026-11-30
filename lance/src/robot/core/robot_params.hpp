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

#include <string>

#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>


namespace lance
{

struct RobotParams
{
    using Box2f = Eigen::AlignedBox2f;

public:
    struct ZoneBounds
    {
        Box2f arena_zone;
        Box2f mining_zone;
        Box2f offload_zone;
        Box2f construction_zone;
    };

public:
    const float default_stick_deadzone;
    const float driving_magnitude_deadzone;
    const float driving_low_scalar;
    const float driving_medium_scalar;
    const float driving_high_scalar;

    const float trencher_max_velocity_rps;
    const float trencher_mining_velocity_rps;
    const float hopper_belt_max_velocity_rps;
    const float hopper_belt_mining_velocity_rps;
    const float tracks_max_velocity_rps;
    const float tracks_mining_max_velocity_rps;
    const float tracks_offload_velocity_rps;

    const float hopper_actuator_max_speed;
    const float hopper_actuator_plunge_speed;
    const float hopper_actuator_extract_speed;

    const float hopper_actuator_offload_target_val;
    const float hopper_actuator_traversal_target_val;
    const float hopper_actuator_transport_target_val;
    const float hopper_actuator_mining_target_val;
    const float hopper_actuator_mining_min_val;
    const float hopper_actuator_targetting_thresh;

    const float hopper_belt_mining_duty_cycle_base_seconds;

    const float collection_model_initial_volume_liters;
    const float collection_model_capacity_volume_liters;
    const float collection_model_initial_belt_footprint_meters;
    const float collection_model_belt_capacity_meters;
    const float collection_model_belt_offload_length_meters;
    const float collection_model_transfer_efficiency;

    const float stall_analyzer_tracks_debounce_time_s;
    const float stall_analyzer_tracks_min_vel_proportion;
    const float stall_analyzer_tracks_command_deadzone_rps;
    const float stall_analyzer_trencher_debounce_time_s;
    const float stall_analyzer_trencher_min_vel_proportion;
    const float stall_analyzer_trencher_command_deadzone_rps;

    const float iteration_period_seconds;

    // Ages are measured with this node's clock at receipt, never against
    // message stamps, so clock offsets between machines don't matter.
    const float perception_result_timeout_s;  // mining-eval results
    const float tf_timeout_s;  // odom -> base_link updates while driving

    const std::string robot_frame_id;
    const std::string odom_frame_id;
    const std::string arena_frame_id;

    ZoneBounds bounds;

    const float preset_mining_vol_l;
    const float preset_offload_backup_m;

    const int auto_localization_min_num_search_samples;
    const float auto_localization_search_angular_velocity_rps;
    const float auto_localization_align_angular_velocity_rps;
    const float auto_localization_align_angular_thresh_deg;
    const float auto_localization_range_target_m;
    const float auto_localization_range_thresh_m;

    const float auto_traversal_max_track_velocity_mps;
    const float auto_traversal_max_track_acceleration_mpss;
    const float auto_traversal_max_angular_velocity_rps;
    const float auto_traversal_max_angular_accel_rpss;
    const float auto_traversal_destination_thresh_m;
    const float auto_traversal_max_path_deviation_m;
    const float auto_traversal_stanley_k_coeff;
    const float auto_traversal_angular_kp;
    const float auto_traversal_min_theta_window_deg;
    const float auto_traversal_align_angular_thresh_deg;
    // no newer path than this: hold still
    const float auto_traversal_path_timeout_s;
    // no path at all this long after a new goal: send the goal again
    const float auto_traversal_first_path_timeout_s;
    // ignore paths this long after perception acknowledges a new goal
    const float auto_traversal_path_settle_s;
    // robot to goal, on top of destination_thresh_m, to count as reached
    const float auto_traversal_goal_tolerance_m;

    const float auto_mining_min_path_length; // The minimum length a mining path must be to be considered valid and added to the list of paths to choose from
    const float auto_mining_min_replan_vol_liters;  // The minimum volume that should be remaining before the mining planner replans a mining path
    const int auto_mining_max_iterations; // The maximum number of times the mining planner will replan a mining path during a single auto mining execution (to prevent infinite replanning loops in edge cases)

public:
    RobotParams(rclcpp::Node&);

};

};  // namespace lance
