#ifndef WARTHOG_CONSTANT_BOUNDING_POLICY_H
#define WARTHOG_CONSTANT_BOUNDING_POLICY_H

// constant_bounding_policy.h
//
// Overscanning can be detrimental to search. 
// A constant bound can be applied to limit scan
// at the point that the number of steps scanned
// exceeds a set bound. I.e., we ensure that 
// scan depth < bound. This algorithm is called
// Bounded JPS (BJPS).
//
// Theoretical details:
// [Rabin, S., & Sturtevant, N. (2016). Combining Bounding 
// Boxes and JPS to Prune Grid Pathfinding.]
//
// @author: dharabor, tnobes
// @created: 10/04/2022

#include "bounding_policy.h"

namespace warthog
{

class constant_bounding_policy : public bounding_policy
{
    public:
        constant_bounding_policy()
        {
            init_jump_limit_ = warthog::INF32;
        }
        ~constant_bounding_policy() {}

        void
        init_jumplimit(double& jumplimit)
        {
            jumplimit = init_jump_limit_;
        }

        void
        set_jumplimit(double jump_limit)
        {
            init_jump_limit_ = jump_limit;
        }

        void
        expansion_update(uint32_t current_id, uint32_t goal_id, warthog::jl_tracker& jlt) {}

        // updates the jumplimit for an inner jump recursion.
        // for constant bounding, we simply decrement the jumplimit.
        // NB: we assume that scan halts before jumplimit reaches 0.
        void
        update_jumplimit(warthog::jps3D::direction d, double& jumplimit,
                warthog::jl_tracker& jlt, uint32_t* allowed_steps)
        {
            jumplimit--;
        }

        bool
        check_overscan_S(uint32_t steps)
        { 
            return steps > allowed_steps_S_;
        }

        bool
        check_overscan_2D(uint32_t steps)
        { 
            return steps > allowed_steps_2D_;
        }

        bool
        check_overscan_3D(uint32_t steps)
        { 
            return steps > allowed_steps_3D_;
        }

        // updates the number of allowed steps in the current
        // direction before we reach the jumplimit.
        // for constant bounding, this equals the jumplimit.
        void
        update_allowed_steps(warthog::jps3D::direction d, double jumplimit,
                warthog::jl_tracker jlt, uint32_t* allowed_steps)
        {
            *allowed_steps = jumplimit;
        }

        uint32_t&
        get_allowed_steps_S() { return allowed_steps_S_; }

        uint32_t&
        get_allowed_steps_2D() { return allowed_steps_2D_; }

        uint32_t&
        get_allowed_steps_3D() { return allowed_steps_3D_; }

    private:
        uint32_t init_jump_limit_;

        uint32_t allowed_steps_S_;
        uint32_t allowed_steps_2D_;
        uint32_t allowed_steps_3D_;

};

}

#endif