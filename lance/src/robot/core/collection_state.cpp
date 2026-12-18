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

#include "collection_state.hpp"

#include "robot/model/dynamics.hpp"

#include <iostream>


namespace lance
{

HopperState::HopperState(
    double initial_volume_l,
    double capacity_volume_l,
    double initial_footprint_m,
    double capacity_len_m,
    double offload_len_m,
    double transfer_efficiency) :
    initial_vol_l(initial_volume_l),
    cap_vol_l(capacity_volume_l),
    initial_footprint_m(initial_footprint_m),
    cap_len_m(capacity_len_m),
    offload_len_m(offload_len_m),
    transfer_efficiency(transfer_efficiency),
    total_vol_l(0),
    belt_pos_m(0),
    high_pos_m(0),
    low_pos_m(0)
{
}

double HopperState::occupied_delta_m() const
{
    return this->high_pos_m - this->low_pos_m;
}
double HopperState::cutoff_pos_m() const
{
    return this->belt_pos_m - this->offload_len_m;
}

double HopperState::volume() const { return this->total_vol_l; }
double HopperState::remainingVolume() const
{
    return this->cap_vol_l - this->total_vol_l;
}
double HopperState::beltPosMeters() const { return this->belt_pos_m; }
double HopperState::startPosMeters() const { return this->high_pos_m; }
double HopperState::endPosMeters() const { return this->low_pos_m; }
double HopperState::beltUsageMeters() const { return this->occupied_delta_m(); }
double HopperState::beltUsagePercent() const
{
    return this->occupied_delta_m() / this->cap_len_m;
}

bool HopperState::isVolCapacity() const
{
    return this->total_vol_l >= this->cap_vol_l;
}
bool HopperState::isBeltCapacity() const
{
    return this->occupied_delta_m() >= this->cap_len_m;
}


void HopperState::update(double delta_volume_l, double belt_rotations)
{
    // std::cout << "pre : " << total_vol_l << std::endl;

    this->belt_pos_m = lance::hopperBeltMotorRpsToBeltMps(belt_rotations);

    // add new material
    if (delta_volume_l > 0.)
    {
        // set initial footprint if starting fresh
        if (this->total_vol_l <= 0.)
        {
            this->low_pos_m = (this->belt_pos_m - this->initial_footprint_m);
            this->high_pos_m = this->belt_pos_m;
        }
        // handle backwards belt
        else if (this->belt_pos_m > this->high_pos_m)
        {
            this->high_pos_m = this->belt_pos_m;
            // Constrain the berm size markers to be shorter or eq to hopper length
            if (occupied_delta_m() > this->cap_len_m)
            {
                this->low_pos_m = this->high_pos_m - this->cap_len_m;
            }
        }
        this->total_vol_l += delta_volume_l * transfer_efficiency;
    }

    if (this->total_vol_l > 0.)
    {
        // belt moved backwards -- shift positions to mitigate bugs
        if (this->high_pos_m > this->belt_pos_m)
        {
            double occ_delta_m = this->occupied_delta_m();
            this->high_pos_m = this->belt_pos_m;
            this->low_pos_m = this->belt_pos_m - occ_delta_m;
        }

        // handle offloading
        double cutoff_pos_m = this->cutoff_pos_m();

        if (this->high_pos_m < cutoff_pos_m)
        {
            this->total_vol_l = 0.;
            this->high_pos_m = this->low_pos_m = this->belt_pos_m;
        }
        else if (this->low_pos_m < cutoff_pos_m)
        {
            double cutoff_delta_m = (cutoff_pos_m - this->low_pos_m);
            double remainder_proportion =
                1. - (cutoff_delta_m / this->occupied_delta_m());

            this->total_vol_l *= remainder_proportion;
            this->low_pos_m = cutoff_pos_m;
        }
    }
    else
    {
        this->high_pos_m = this->low_pos_m = this->belt_pos_m;
    }

    // std::cout << "post : " << total_vol_l << std::endl;
}

double HopperState::miningTargetMotorPosition() const
{
    if (this->total_vol_l < this->initial_vol_l &&
        this->occupied_delta_m() <= this->initial_footprint_m)
    {
        return lance::hopperBeltMpsToMotorRps(this->belt_pos_m);
    }
    else
    {
        return lance::hopperBeltMpsToMotorRps(
            std::max(
                (this->low_pos_m +
                 (std::min(this->total_vol_l / this->cap_vol_l, 1.) *
                  this->cap_len_m)),
                this->belt_pos_m));
    }
}

double HopperState::offloadTargetMotorPosition() const
{
    if (this->occupied_delta_m() > 0.)
    {
        return lance::hopperBeltMpsToMotorRps(
            std::max(this->high_pos_m + this->offload_len_m, this->belt_pos_m));
    }
    else
    {
        return lance::hopperBeltMpsToMotorRps(this->belt_pos_m);
    }
}

double HopperState::calcOffloadTargetMotorPosition(double beg_motor_pos) const
{
    return lance::hopperBeltMpsToMotorRps(
        lance::hopperBeltMotorRpsToBeltMps(beg_motor_pos) +
        this->offload_len_m);
}



CollectionState::CollectionState(
    double initial_volume_l,
    double capacity_volume_l,
    double initial_footprint_m,
    double capacity_len_m,
    double offload_len_m,
    double transfer_efficiency) :
    hopper_state(
        initial_volume_l,
        capacity_volume_l,
        initial_footprint_m,
        capacity_len_m,
        offload_len_m,
        transfer_efficiency)
{
}
void CollectionState::update(const RobotMotorStatus& motors_status)
{
    if (!motors_status.hasValidMotionFeedback())
    {
        // Rebaseline on the next valid sample so gaps do not add odometry.
        this->prev_trencher_rotations.reset();
        this->prev_ltrack_rotations.reset();
        this->prev_rtrack_rotations.reset();
        this->prev_mining_depth.reset();
        this->prev_impact_volume.reset();
        return;
    }

    const double trencher_rotations = motors_status.trencher.position;
    const double belt_rotations = motors_status.hopper_belt.position;
    const double ltrack_rotations = motors_status.track_left.position;
    const double rtrack_rotations = motors_status.track_right.position;

    double curr_mining_depth_m = lance::linearActuatorToMiningDepthClamped(
        motors_status.getHopperActNormalizedValue());
    double curr_impact_volume =
        lance::miningDepthToTrencherImpactVolume(curr_mining_depth_m);

    if (!prev_trencher_rotations.has_value() ||
        !prev_ltrack_rotations.has_value() ||
        !prev_rtrack_rotations.has_value() || !prev_mining_depth.has_value() ||
        !prev_impact_volume.has_value())
    {
        prev_trencher_rotations = trencher_rotations;
        prev_ltrack_rotations = ltrack_rotations;
        prev_rtrack_rotations = rtrack_rotations;
        prev_mining_depth = curr_mining_depth_m;
        prev_impact_volume = curr_impact_volume;
        this->hopper_state.update(0, belt_rotations);
        return;
    }

    // calculate maximum possible volume material transferred given number of trencher rotations
    double delta_trencher_rotations =
        trencher_rotations - this->prev_trencher_rotations.value();
    double trencher_max_delta_volume =
        lance::trencherMotorRpsToMaxVolumeRate(delta_trencher_rotations);
    // ^ f(r/s) -> L/s <=> f(r) -> L

    // calculate maximum possible volume material 'swept' given change in track rotations (linear distance)
    double avg_mining_depth_m =
        (curr_mining_depth_m + this->prev_mining_depth.value()) * 0.5;
    double avg_track_delta_rotations =
        ((ltrack_rotations - this->prev_ltrack_rotations.value()) +
         (rtrack_rotations - this->prev_rtrack_rotations.value())) *
        0.5;
    double delta_sweep_volume = lance::trackMotorRpsToVolumeRate(
        avg_track_delta_rotations,
        avg_mining_depth_m);
    // ^ f(m/s) -> L/s <=> f(m) -> L

    // std::cout << "avg tdr " << avg_track_delta_rotations << std::endl;
    // std::cout << "avg md " << avg_mining_depth_m << std::endl;
    // std::cout << "md " << curr_mining_depth_m << std::endl;

    // calculate the volume which we have dug into the ground just by lowering the trencher
    double delta_impact_volume =
        std::max(curr_impact_volume - this->prev_impact_volume.value(), 0.);
    // ^ TODO: this will break if trencher is continually actuated up and down in the same spot!

    // calculate transmitted material volume
    double transmitted_volume = std::min(
        (delta_impact_volume + delta_sweep_volume),
        trencher_max_delta_volume);

    this->hopper_state.update(transmitted_volume, belt_rotations);

    this->prev_trencher_rotations = trencher_rotations;
    this->prev_ltrack_rotations = ltrack_rotations;
    this->prev_rtrack_rotations = rtrack_rotations;

    this->prev_mining_depth = curr_mining_depth_m;
    this->prev_impact_volume = curr_impact_volume;
}

const HopperState& CollectionState::getHopperState() const
{
    return this->hopper_state;
}


};  // namespace lance
