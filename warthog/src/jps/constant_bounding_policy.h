#ifndef WARTHOG_CONSTANT_BOUNDING_POLICY_H
#define WARTHOG_CONSTANT_BOUNDING_POLICY_H

// constant_bounding_policy.h
//
// Overscanning can be detrimental to search.
// A constant bound can be applied to limit scan, such as in BJPS
// [Rabin, S., & Sturtevant, N. (2016). Combining Bounding
// Boxes and JPS to Prune Grid Pathfinding.]
//
// Theoretical details:
// [Rabin, S., & Sturtevant, N. (2016). Combining Bounding
// Boxes and JPS to Prune Grid Pathfinding.]
//
// @author: dharabor, tnobes
// @created: 10/04/2022

#include "jps3D.h"
#include "voxel_heuristic.h"
#include "unbounded_bounding_policy.h"

#include "stdint.h"
#include <vector>

namespace warthog
{

class constant_bounding_policy
{
    public:
        constant_bounding_policy(double jumplimit)
        {
            init_jump_limit_ = jumplimit;
        }
        ~constant_bounding_policy() {}

        void
        expansion_update(uint32_t current_id, uint32_t goal_id,
                warthog::jl_tracker& jlt)
        {
            jlt.jumplimit = init_jump_limit_;
        }

        bool
        check_overscan_S(uint32_t steps)
        {
            return steps > allowed_steps_S_;
        }

        bool
        check_overscan_S(uint32_t val1, uint32_t val2)
        {
            // NB: assume that we subtract val1 from val2
            // to calculate the number of steps taken.
            // We do this here to avoid overhead for unbounded
            // for straight jumps (unknown number of steps)
            return val2 - val1 > allowed_steps_S_;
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
        update_allowed_steps(warthog::jps3D::direction d,
                warthog::jl_tracker jlt, uint32_t* allowed_steps)
        {
            *allowed_steps = jlt.jumplimit;
        }

        uint32_t&
        get_allowed_steps_S() { return allowed_steps_S_; }

        uint32_t&
        get_allowed_steps_2D() { return allowed_steps_2D_; }

        uint32_t&
        get_allowed_steps_3D() { return allowed_steps_3D_; }

        double
        get_bound() { return init_jump_limit_; }

    private:
        uint32_t init_jump_limit_;

        uint32_t allowed_steps_S_;
        uint32_t allowed_steps_2D_;
        uint32_t allowed_steps_3D_;

};

}

#endif