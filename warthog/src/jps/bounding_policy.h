#ifndef WARTHOG_BOUNDING_POLICY_H
#define WARTHOG_BOUNDING_POLICY_H

// bounding_policy.h
//
// Overscanning can be detrimental to search. 
// As such, we can balance performance by bounding scan.
// This can be done as a constand bound limit, such as in BJPS 
// [Rabin, S., & Sturtevant, N. (2016). Combining Bounding 
// Boxes and JPS to Prune Grid Pathfinding.]
// We can also employ goal-specific reasoning to bound scan
// adaptively based on deviation from the heuristic-recommended
// path, with a bound calculated as a ratio of the estimated 
// distance-to-go.
//
// Theoretical details:
// [Harabor D. and Grastien A., 2011, Online Node Pruning for
// Pathfinding On Grid Maps, AAAI] 
// [Nobes T. et. al., 2022, JPS in 3D, SoCS] 
//
// @author: dharabor, tnobes
// @created: 10/04/2022

#include "jps3D.h"
#include "voxel_heuristic.h"

#include<stdint.h>

namespace warthog
{

struct jl_tracker
{
    // used for adaptive bounding:
    // define up to three recommended directions 
    // from node n to the goal as determined from
    // the heuristic. These correspond to 
    // straight, 2D and 3D directions respectively.
    // We also track the remaining number of steps 
    // to be taken in each direction.
    warthog::jps3D::direction rec_dirs[3];
    uint32_t rem_steps[3];
};

class bounding_policy
{
    public:
        bounding_policy() {}
		virtual ~bounding_policy() {}

        virtual void
        reset() {}

        virtual void
        init_jumplimit(double& jumplimit) = 0;

        virtual void
        set_jumplimit(double jumplimit) = 0;

        virtual void
        expansion_update(uint32_t current_id, uint32_t goal_id, warthog::jl_tracker& jlt) = 0;
        
        virtual void
        update_jumplimit(warthog::jps3D::direction d, double& jumplimit,
                warthog::jl_tracker& jlt, uint32_t* allowed_steps) = 0;

        virtual bool
        check_overscan_S(uint32_t steps) = 0;

        virtual bool
        check_overscan_2D(uint32_t steps) = 0;

        virtual bool
        check_overscan_3D(uint32_t steps) = 0;

        virtual void
        update_allowed_steps(warthog::jps3D::direction d, double jumplimit,
                warthog::jl_tracker jlt, uint32_t* allowed_steps) = 0;

        virtual uint32_t&
        get_allowed_steps_S() = 0;

        virtual uint32_t&
        get_allowed_steps_2D() = 0;

        virtual uint32_t&
        get_allowed_steps_3D() = 0;

};

}

#endif