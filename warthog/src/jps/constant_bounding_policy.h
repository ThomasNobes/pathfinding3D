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
            jump_limit_ = warthog::INF32;
        }
        virtual ~constant_bounding_policy() {}


        virtual void
        init_jumplimit(uint32_t& jumplimit)
        {
            jumplimit = jump_limit_;
        }

        void
        set_jump_limit(uint32_t jump_limit)
        {
            jump_limit_ = jump_limit;
        }

        virtual inline bool
        check_overscan(uint32_t num_steps)
        {
            return num_steps >= jump_limit_;
        }

        virtual inline bool
        check_overscan_S(uint32_t distance)
        { 
            return distance >= allowed_steps_S_;
        }

        virtual inline bool
        check_overscan_2D(uint32_t distance)
        { 
            return distance >= allowed_steps_2D_;
        }

        virtual inline bool
        check_overscan_3D(uint32_t distance)
        { 
            return distance >= allowed_steps_3D_;
        }

        virtual uint32_t&
        get_allowed_steps_S() { return allowed_steps_S_; }

        virtual uint32_t&
        get_allowed_steps_2D() { return allowed_steps_2D_; }

        virtual uint32_t&
        get_allowed_steps_3D() { return allowed_steps_3D_; }

        virtual void
        update_allowed_steps(warthog::jps3D::direction d, uint32_t num_steps, uint32_t* allowed_steps)
        {
            *allowed_steps = jump_limit_ - num_steps;
        }

    private:
        uint32_t jump_limit_;

        uint32_t allowed_steps_S_;
        uint32_t allowed_steps_2D_;
        uint32_t allowed_steps_3D_;

};

}

#endif