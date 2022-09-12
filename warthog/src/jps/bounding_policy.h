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

class bounding_policy
{
    public:
        bounding_policy() {}
		virtual ~bounding_policy() {}

        virtual void
        reset() {}

        // checks whether we have exceeded the scan limit.
        // returns true if we should stop scan.
        virtual inline bool
        verify_overscan(uint32_t distance) = 0;
        
        // updates the value of the scan limit
        virtual void
        update_scan_lim() {}

        virtual inline void
        update_expansion(uint32_t curr_id, uint32_t goal_id) {}

        virtual void
        update_jump(warthog::jps3D::direction d) {}

        virtual void
        update_jump2D(warthog::jps3D::direction d1,
                warthog::jps3D::direction d2) {}

        virtual bool
        update_opt_dir() { return false; }

        // updates the recommended directions.
        // returns true if the optimal direction has changed.
        // relevant for an adaptive scanning limit from
        // the JPS-3D SoCS paper.
        virtual bool
        update_rec_directions() { return false; }

    private:

};

}

#endif