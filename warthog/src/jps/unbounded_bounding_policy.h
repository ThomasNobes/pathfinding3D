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
        unbounded_bounding_policy() {}
        virtual ~unbounded_bounding_policy() {}

        virtual inline bool
        verify_overscan(uint32_t num_steps) { return false; }

    private:

};

}

#endif