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

        // initialise the jumplimit
        virtual void
        init_jumplimit(uint32_t& jumplimit) = 0;

        // checks whether we have exceeded the scan limit.
        // returns true if we should stop scan.
        virtual inline bool
        check_overscan(uint32_t distance) = 0;

        virtual inline bool
        check_overscan_S(uint32_t distance) = 0;

        virtual inline bool
        check_overscan_2D(uint32_t distance) = 0;

        virtual inline bool
        check_overscan_3D(uint32_t distance) = 0;
        
        // updates the value of the scan limit
        virtual void
        update_jump_limit() {}

        virtual inline void
        update_expansion(uint32_t curr_id, uint32_t goal_id) {}

        virtual void
        update_jump(warthog::jps3D::direction d) {}

        virtual void
        update_allowed_steps(warthog::jps3D::direction d, uint32_t num_steps, uint32_t* allowed_steps) = 0;

        // // updates the current 2D direction and specifies straights 1 & 2 (sets 3 to NONE).
        // virtual void
        // update_jump2D(warthog::jps3D::direction d)
        // {
        //     this->set_diag2(d);
        //     this->set_straight3(warthog::jps3D::NONE);
        //     switch(d)
        //     {
        //         case warthog::jps3D::NORTHEAST:
        //             this->set_straight1(warthog::jps3D::NORTH);
        //             this->set_straight2(warthog::jps3D::EAST);
        //             break;

        //         case warthog::jps3D::NORTHWEST:
        //             this->set_straight1(warthog::jps3D::NORTH);
        //             this->set_straight2(warthog::jps3D::WEST);
        //             break;

        //         case warthog::jps3D::SOUTHEAST:
        //             this->set_straight1(warthog::jps3D::SOUTH);
        //             this->set_straight2(warthog::jps3D::EAST);
        //             break;

        //         case warthog::jps3D::SOUTHWEST:
        //             this->set_straight1(warthog::jps3D::SOUTH);
        //             this->set_straight2(warthog::jps3D::WEST);
        //             break;

        //         case warthog::jps3D::UPNORTH:
        //             this->set_straight1(warthog::jps3D::UP);
        //             this->set_straight2(warthog::jps3D::NORTH);
        //             break;

        //         case warthog::jps3D::UPSOUTH:
        //             this->set_straight1(warthog::jps3D::UP);
        //             this->set_straight2(warthog::jps3D::SOUTH);
        //             break;

        //         case warthog::jps3D::UPEAST:
        //             this->set_straight1(warthog::jps3D::UP);
        //             this->set_straight2(warthog::jps3D::EAST);
        //             break;

        //         case warthog::jps3D::UPWEST:
        //             this->set_straight1(warthog::jps3D::UP);
        //             this->set_straight2(warthog::jps3D::WEST);
        //             break;

        //         case warthog::jps3D::DOWNNORTH:
        //             this->set_straight1(warthog::jps3D::DOWN);
        //             this->set_straight2(warthog::jps3D::NORTH);
        //             break;

        //         case warthog::jps3D::DOWNSOUTH:
        //             this->set_straight1(warthog::jps3D::DOWN);
        //             this->set_straight2(warthog::jps3D::SOUTH);
        //             break;

        //         case warthog::jps3D::DOWNEAST:
        //             this->set_straight1(warthog::jps3D::DOWN);
        //             this->set_straight2(warthog::jps3D::EAST);
        //             break;

        //         case warthog::jps3D::DOWNWEST:
        //             this->set_straight1(warthog::jps3D::DOWN);
        //             this->set_straight2(warthog::jps3D::WEST);
        //             break;

        //         default:
        //             this->set_straight1(warthog::jps3D::NONE);
        //             this->set_straight2(warthog::jps3D::NONE);
        //             this->set_straight3(warthog::jps3D::NONE);
        //             break;
        //     }
        // }

        virtual bool
        update_opt_dir() { return false; }

        // updates the recommended directions.
        // returns true if the optimal direction has changed.
        // relevant for an adaptive scanning limit from
        // the JPS-3D SoCS paper.
        virtual bool
        update_rec_directions() { return false; }

        inline void
        set_straight1(warthog::jps3D::direction d) { s1_ = d; }

        inline void
        set_straight2(warthog::jps3D::direction d) { s2_ = d; }

        inline void
        set_straight3(warthog::jps3D::direction d) { s3_ = d; }

        inline void
        set_diag2(warthog::jps3D::direction d) { diag2_ = d; }

        inline void
        set_diag3(warthog::jps3D::direction d) { diag3_ = d; }

        virtual uint32_t&
        get_allowed_steps_S() = 0;

        virtual uint32_t&
        get_allowed_steps_2D() = 0;

        virtual uint32_t&
        get_allowed_steps_3D() = 0;

    private:
        warthog::jps3D::direction s1_;
        warthog::jps3D::direction s2_;
        warthog::jps3D::direction s3_;
        warthog::jps3D::direction diag2_;
        warthog::jps3D::direction diag3_;

};

}

#endif