#ifndef WARTHOG_UNBOUNDED_BOUNDING_POLICY_H
#define WARTHOG_UNBOUNDED_BOUNDING_POLICY_H

// adaptive_bounding_policy.h
//
// Overscanning can be detrimental to search. 
// We employ goal-specific reasoning to bound scan
// adaptively based on deviation from the heuristic-recommended
// path, with a bound calculated as a ratio of the estimated 
// distance-to-go.
//
// Theoretical details:
// [Nobes T. et. al., 2022, The JPS Pathfinding System in 3D, SoCS] 
//
// @author: dharabor, tnobes
// @created: 10/04/2022

#include "bounding_policy.h"

namespace warthog
{

// adaptive scan limit from the JPS-3D SoCS paper
class unbounded_bounding_policy : public bounding_policy
{
    public:
        unbounded_bounding_policy()
        {
            jump_limit_ = warthog::INF32;
        }
        ~unbounded_bounding_policy() {}

        void
        init_jumplimit(double& jumplimit) {}

        void
        set_jumplimit(double jumplimit) {}

        void
        expansion_update(uint32_t current_id, uint32_t goal_id, warthog::jl_tracker& jlt) {}

        void
        update_jumplimit(warthog::jps3D::direction d, double& jumplimit,
                warthog::jl_tracker& jlt, uint32_t* allowed_steps) {}

        bool
        check_overscan_S(uint32_t steps) { return false; }

        bool
        check_overscan_2D(uint32_t steps) { return false; }

        bool
        check_overscan_3D(uint32_t steps) { return false; }

        void
        update_allowed_steps(warthog::jps3D::direction d, double jumplimit,
             warthog::jl_tracker jlt, uint32_t* allowed_steps) {}

        uint32_t&
        get_allowed_steps_S() { return allowed_steps_S_; }

        uint32_t&
        get_allowed_steps_2D() { return allowed_steps_2D_; }

        uint32_t&
        get_allowed_steps_3D() { return allowed_steps_3D_; }


    private:
        double jump_limit_;

        uint32_t allowed_steps_S_;
        uint32_t allowed_steps_2D_;
        uint32_t allowed_steps_3D_;

};

}

#endif