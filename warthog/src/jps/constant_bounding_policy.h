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
            scan_limit_ = warthog::INF32;
        }
        virtual ~constant_bounding_policy() {}

        void
        set_scan_lim(uint32_t scan_limit)
        {
            scan_limit_ = scan_limit;
        }

        virtual inline bool
        verify_overscan(uint32_t num_steps)
        {
            return num_steps >= scan_limit_;
        }

    private:
        uint32_t scan_limit_;

};

}

#endif