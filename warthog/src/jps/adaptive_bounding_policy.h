#ifndef WARTHOG_ADAPTIVE_BOUNDING_POLICY_H
#define WARTHOG_ADAPTIVE_BOUNDING_POLICY_H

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

#include "jps3D.h"
#include "voxel_heuristic.h"
#include "bounding_policy.h"

#include "stdint.h"
#include <vector>


namespace warthog
{

// adaptive scan limit from the JPS-3D SoCS paper
class adaptive_bounding_policy : public bounding_policy
{
    public:
        adaptive_bounding_policy()
        {
            mcost_arr_[0] = warthog::INF32;
            for(int i = 1; i < 7; i++)
            {
                mcost_arr_[i] = 1;
            }
            for(int i = 7; i < 19; i++)
            {
                mcost_arr_[i] = warthog::DBL_ROOT_TWO;
            }
            for(int i = 19; i < 27; i++)
            {
                mcost_arr_[i] = warthog::DBL_ROOT_THREE;
            }
        
            dirmap_east_ = {5, 3, 3, 4, 2, 2, 5, 3, 3, 
                            4, 2, 2, 4, 0, 1, 4, 2, 2,
                            5, 3, 3, 4, 2, 2, 2, 5, 3, 3};
            dirmap_northeast_ = {6, 4, 3, 7, 3, 4, 9, 7, 6,
                                5, 2, 1, 5, 0, 2, 8, 5, 5,
                                6, 4, 3, 7, 3, 4, 9, 7, 6};
            dirmap_upnortheast_ = {6, 5, 3, 6, 3, 5, 7, 6, 6,
                                    5, 2, 2, 4, 0, 2, 6, 4, 5,
                                    3, 2, 1, 4, 2, 2, 6, 4, 3};
            generate_opt_dir_lookup_array();
            generate_penalty_array();
        }
        virtual ~adaptive_bounding_policy() {}

        void
        reset()
        {
            jump_limit_ = curr_id_ = goal_id_ = warthog::INF32;
            rec_dir1_ = rec_dir2_ = rec_dir3_ = warthog::jps3D::NONE;
            prev_opt_d_ = opt_d_ = warthog::jps3D::NONE;
            penalty_sum_ = rem_steps1_ = rem_steps2_ = rem_steps3_ = 0;
        }

        void
        set_heuristic(warthog::voxel_heuristic* heuristic)
        {
            heuristic_ = heuristic;
        }

        void
        set_slack_param(double slack)
        {
            slack_ = slack;
        }

        virtual bool
        check_overscan(uint32_t num_steps)
        {
            // 1. add to penalty_sum
            // 2. check if we overscanned
            //      -> if so, halt search
            // 3. reduce remaining steps
            // 4. update penalties as needed
            // 5.
            uint32_t penalty_sum = add_penalty(num_steps);
            if(penalty_sum >= jump_limit_)
            {
                return true;
            }
            else
            {
                update_opt_dir();
                return false;
            }            
        }

        // adds penalty to relevant penalty sum
        uint32_t
        add_penalty(uint32_t num_steps)
        {
            // we are in a Straight jump
            if(flagS_)
            {
                switch(ordS_)
                {
                    case 1:
                        penalty_sumS_ += penalty1_;
                        break;
                    case 2:
                        penalty_sumS_ += penalty2_;
                        break;
                    case 3:
                        penalty_sumS_ += penalty3_;
                        break;
                    default:
                        assert(false);
                        break;
                }
                return penalty_sumS_;
            }
            // we are in a 2D jump
            else if(flag2D_)
            {
                switch(ord2D_)
                {
                    case 1:
                        penalty_sum2D_ += penalty4_;
                        break;
                    case 2:
                        penalty_sum2D_ += penalty5_;
                        break;
                    case 3:
                        penalty_sum2D_ += penalty6_;
                        break;
                    default:
                        assert(false);
                        break;
                }
                return penalty_sum2D_;
            }
            // we are in a 3D jump
            else // (flag3D_)
            {
                penalty_sum3D_ += penalty7_;
                return penalty_sum3D_;
            }
        }

        virtual void
        update_jump_limit()
        {
            uint32_t h_n = heuristic_->h_info(
                    curr_id_, goal_id_, &rem_steps3_, &rem_steps2_, 
                    &rem_steps1_, &rec_dir3_, &rec_dir2_, &rec_dir1_);
            jump_limit_ = h_n * (slack_ - 1);
        }

        virtual inline void
        update_expansion(uint32_t curr_id, uint32_t goal_id)
        {
            reset();
            curr_id_ = curr_id;
            goal_id_ = goal_id;
        }

        void
        clear()
        {
            flag3D_ = flag2D_ = flagS_ = false;
            ordS_ = ord2D_ = 0;
            penalty1_ = penalty2_ = penalty3_ = 0;
            penalty4_ = penalty5_ = penalty6_ = penalty7_ = 0;
        }

        virtual void
        update_jump(warthog::jps3D::direction d)
        {
            curr_d_ = d;
            clear();
            update_penalty();
        }

        virtual void
        init_jumplimit(uint32_t& jumplimit)
        {
            jumplimit = jump_limit_;
        }

        virtual uint32_t&
        get_allowed_steps_S() { return allowed_steps_S_; }

        virtual uint32_t&
        get_allowed_steps_2D() { return allowed_steps_2D_; }

        virtual uint32_t&
        get_allowed_steps_3D() { return allowed_steps_3D_; }

        // calculates the number of steps allowed before the jump limit is exceeded
        virtual void
        update_allowed_steps(warthog::jps3D::direction d, uint32_t num_steps, uint32_t* allowed_steps)
        {
            // determine the order of each recommended direction's penalty
            uint32_t pen_min, pen_mid, pen_max, num_steps_min, num_steps_mid, num_steps_max, rem_min, rem_mid, rem_max;
            if(penalty1_ < penalty2_)
            {
                if(penalty1_ < penalty3_)
                {
                    if(penalty2_ < penalty3_)
                    {
                        pen_min = penalty1_; rem_min = rem_steps1_; 
                        pen_mid = penalty2_; rem_mid = rem_steps2_;
                        pen_max = penalty3_; rem_max = rem_steps3_;
                    }
                    else
                    {
                        pen_min = penalty1_; rem_min = rem_steps1_;
                        pen_mid = penalty3_; rem_mid = rem_steps3_;
                        pen_max = penalty2_; rem_max = rem_steps2_;
                    }
                }
                else
                {
                    pen_min = penalty3_; rem_min = rem_steps3_;
                    pen_mid = penalty1_; rem_mid = rem_steps1_;
                    pen_max = penalty2_; rem_max = rem_steps2_;
                }
            }
            else if(penalty2_ < penalty3_)
            {
                if(penalty1_ < penalty3_)
                {
                    pen_min = penalty2_; rem_min = rem_steps2_;
                    pen_mid = penalty1_; rem_mid = rem_steps1_;
                    pen_max = penalty3_; rem_max = rem_steps3_;
                }
                else
                {
                    pen_min = penalty2_; rem_min = rem_steps2_;
                    pen_mid = penalty3_; rem_mid = rem_steps3_;
                    pen_max = penalty1_; rem_max = rem_steps1_;
                }
            }
            else
            {
                pen_min = penalty3_; rem_min = rem_steps3_;
                pen_mid = penalty2_; rem_mid = rem_steps2_;
                pen_max = penalty1_; rem_max = rem_steps1_;
            }

            // calculate the maximum number of steps allowed for each penalty
            num_steps_min = jump_limit_ / pen_min;
            if(num_steps_min > rem_min)
            {
                // bound by the remaining steps in the direction
                num_steps_min = rem_min;
            }
            else
            {
                // otherwise we have enough steps to reach the jump limit
                *allowed_steps = num_steps_min;
                return;
            }
            // subtract the steps taken in the previous direction and continue
            num_steps_mid = (jump_limit_ - num_steps_min * pen_min) / pen_mid;
            if(num_steps_mid > rem_mid)
            {
                num_steps_mid = rem_mid;
            }
            else
            {
                *allowed_steps = num_steps_mid + num_steps_min;
                return;
            }
            num_steps_max = (jump_limit_ - num_steps_min * pen_min - num_steps_mid * pen_mid) / pen_max;
            if(num_steps_mid > rem_mid)
            {
                num_steps_mid = rem_mid;
            }
            // allowed steps is capped at the number of steps in recommended directions
            *allowed_steps = num_steps_max + num_steps_mid + num_steps_min;
        }

        // return True for jump termination if current steps exceed the jump limit,
        virtual bool
        check_overscan_S(uint32_t num_steps)
        {
            return num_steps >= allowed_steps_S_;          
        }

        virtual bool
        check_overscan_2D(uint32_t num_steps)
        {
            return num_steps >= allowed_steps_2D_;          
        }

        virtual bool
        check_overscan_3D(uint32_t num_steps)
        {
            return num_steps >= allowed_steps_3D_;          
        }

        // update recommended and optimal directions after a 2D step
        void
        update_step_2D()
        {
            reduce_hsteps();
        }

       void
        update_jump2D()
        {
            flag2D_ = true;
        }

        void
        update_jump3D()
        {
            flag3D_ = true;
        }

        inline bool
        check_dir_change(warthog::jps3D::direction d1,
                warthog::jps3D::direction d2)
        {
            return d1 == d2;
        }

        void
        reduce_hsteps()
        {
            if(opt_d_ == rec_dir3_) { rem_steps3_--; }
            else if(opt_d_ == rec_dir2_) { rem_steps2_--; }
            else if(opt_d_ == rec_dir1_) { rem_steps1_--; }
        }

        inline uint32_t
        calc_penalty(warthog::jps3D::direction d1, warthog::jps3D::direction d2)
        {
            // penalty arr indexed first by recommended direction (i.e., dir.
            // the penalty is relative to), then by direction of travel.
            if(d1 == warthog::jps3D::NONE) { return warthog::INF32; }
            return penalty_arr_[get_dir_ind(d1)][get_dir_ind(d2)];
        }

        uint32_t
        calc_penalty_aux(warthog::jps3D::direction d1, warthog::jps3D::direction d2)
        {
            // We calculate the penalty of moving in direction d2
            // relative to the recommended direction d1
            int x1, y1, z1, x2, y2, z2;
            get_dir_xyz(d1, &x1, &y1, &z1);
            get_dir_xyz(d2, &x2, &y2, &z2);
            return heuristic_->h(1, 1, 1, x2, y2, z2) 
                    + heuristic_->h(x2, y2, z2, x1, y1, z1)
                    - heuristic_->h(1, 1, 1, x1, y1, z1);
        }

        inline int
        read_order(warthog::jps3D::direction d, warthog::jps3D::direction inn_d)
        {
            return opt_dir_arr_[get_dir_ind(d)][get_dir_ind(inn_d)];
        }

        inline int
        get_dir_ind(warthog::jps3D::direction d)
        {
            return __builtin_ffs(d);
        }

        inline uint32_t
        get_mcost(warthog::jps3D::direction dir)
        {
            return (uint32_t)mcost_arr_[get_dir_ind(dir)];
        }
            
        warthog::jps3D::direction
        get_opt_dir()
        {
            assert(rec_dir1_ & rec_dir2_ & rec_dir2_ != warthog::jps3D::NONE);

            // repeat for each heuristic recommended direction
            int ord3 = std::numeric_limits<int>::max();
            int ord2 = std::numeric_limits<int>::max();
            int ord1 = std::numeric_limits<int>::max();
            if(rem_steps3_ > 0)
            {
                ord3 = read_order(curr_d_, rec_dir3_);
            }
            if(rem_steps2_ > 0)
            {
                ord2 = read_order(curr_d_, rec_dir2_);
            }
            if(rem_steps1_ > 0)
            {
                ord1 = read_order(curr_d_, rec_dir1_);
            }
            if(rem_steps3_ == 0 && rem_steps2_ == 0 && rem_steps1_ == 0)
            {
                return warthog::jps3D::NONE;
            }
            // determine index of direction with the highest order priority
            int index = 3;
            int best_ord = ord3;
            if (ord2 < best_ord) { index = 2; best_ord = ord2; }
            if (ord1 < best_ord) { index = 1; best_ord = ord1; }
            
            if(index == 3) { return rec_dir3_;}
            else if(index == 2) { return rec_dir2_;}
            else { return rec_dir1_;} // if index == 1
        }

        void
        update_penalty()
        // remove this comment: need to make sure that if 
        // opt_dir changed, that we redefine penalty1/2
        // also need to recalculate the penalty if it has changed.
        // along the way, this needs to keep a sum of the penalty.
        {
            // calculate the optimal direction realtive to current dir
            opt_d_ = get_opt_dir();
            // we assume the following penalty associations:
            // X = 1, Y = 2, Z = 3, XY = 4, XZ = 5, YZ = 6, XYZ = 7
            switch(curr_d_)
            {
                case warthog::jps3D::EAST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::EAST);
                    break;
                case warthog::jps3D::WEST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::WEST);
                    break;
                case warthog::jps3D::NORTH:
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::NORTH);
                    break;
                case warthog::jps3D::SOUTH:
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::SOUTH);
                    break;
                case warthog::jps3D::DOWN:
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::DOWN);
                    break;
                case warthog::jps3D::UP:
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::UP);
                    break;
                case warthog::jps3D::NORTHEAST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::EAST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::NORTH);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::NORTHEAST);
                    break;
                case warthog::jps3D::NORTHWEST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::WEST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::NORTH);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::NORTHWEST);
                    break;
                case warthog::jps3D::SOUTHEAST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::EAST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::SOUTH);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::SOUTHEAST);
                    break;
                case warthog::jps3D::SOUTHWEST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::WEST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::SOUTH);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::SOUTHWEST);
                    break;
                case warthog::jps3D::DOWNNORTH:
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::NORTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::DOWN);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::DOWNNORTH);
                    break;
                case warthog::jps3D::DOWNSOUTH:
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::SOUTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::DOWN);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::DOWNSOUTH);
                    break;
                case warthog::jps3D::DOWNEAST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::EAST);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::DOWN);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::DOWNEAST);
                    break;
                case warthog::jps3D::DOWNWEST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::WEST);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::DOWN);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::DOWNWEST);
                    break;
                case warthog::jps3D::UPNORTH:
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::NORTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::UP);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::UPNORTH);
                    break;
                case warthog::jps3D::UPSOUTH:
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::SOUTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::UP);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::UPSOUTH);
                    break;
                case warthog::jps3D::UPEAST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::EAST);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::UP);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::UPEAST);
                    break;
                case warthog::jps3D::UPWEST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::WEST);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::UP);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::UPWEST);
                    break;
                case warthog::jps3D::DOWNNORTHEAST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::EAST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::NORTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::DOWN);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::NORTHEAST);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::DOWNEAST);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::DOWNNORTH);
                    penalty7_ = calc_penalty(opt_d_, warthog::jps3D::DOWNNORTHEAST);
                    break;
                case warthog::jps3D::DOWNNORTHWEST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::WEST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::NORTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::DOWN);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::NORTHWEST);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::DOWNWEST);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::DOWNNORTH);
                    penalty7_ = calc_penalty(opt_d_, warthog::jps3D::DOWNNORTHWEST);
                    break;
                case warthog::jps3D::DOWNSOUTHEAST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::EAST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::SOUTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::DOWN);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::SOUTHEAST);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::DOWNEAST);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::DOWNSOUTH);
                    penalty7_ = calc_penalty(opt_d_, warthog::jps3D::DOWNSOUTHEAST);
                    break;
                case warthog::jps3D::DOWNSOUTHWEST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::WEST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::SOUTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::DOWN);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::SOUTHWEST);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::DOWNWEST);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::DOWNSOUTH);
                    penalty7_ = calc_penalty(opt_d_, warthog::jps3D::DOWNSOUTHWEST);
                    break;
                case warthog::jps3D::UPNORTHEAST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::EAST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::NORTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::UP);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::NORTHEAST);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::UPEAST);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::UPNORTH);
                    penalty7_ = calc_penalty(opt_d_, warthog::jps3D::UPNORTHEAST);
                    break;
                case warthog::jps3D::UPNORTHWEST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::WEST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::NORTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::UP);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::NORTHWEST);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::UPWEST);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::UPNORTH);
                    penalty7_ = calc_penalty(opt_d_, warthog::jps3D::UPNORTHWEST);
                    break;
                case warthog::jps3D::UPSOUTHEAST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::EAST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::SOUTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::UP);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::SOUTHEAST);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::UPEAST);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::UPSOUTH);
                    penalty7_ = calc_penalty(opt_d_, warthog::jps3D::UPSOUTHEAST);
                    break;
                case warthog::jps3D::UPSOUTHWEST:
                    penalty1_ = calc_penalty(opt_d_, warthog::jps3D::WEST);
                    penalty2_ = calc_penalty(opt_d_, warthog::jps3D::SOUTH);
                    penalty3_ = calc_penalty(opt_d_, warthog::jps3D::UP);
                    penalty4_ = calc_penalty(opt_d_, warthog::jps3D::SOUTHWEST);
                    penalty5_ = calc_penalty(opt_d_, warthog::jps3D::UPWEST);
                    penalty6_ = calc_penalty(opt_d_, warthog::jps3D::UPSOUTH);
                    penalty7_ = calc_penalty(opt_d_, warthog::jps3D::UPSOUTHWEST);
                    break;
                default:
                    break;
            }  
        }

        void
        get_dir_xyz(warthog::jps3D::direction d, int* x, int* y, int* z)
        {
            switch (d) 
            {
                case warthog::jps3D::DOWNNORTHWEST:
                    *x = 0; *y = 0; *z = 0;
                    break;
                case warthog::jps3D::DOWNNORTH:
                    *x = 1; *y = 0; *z = 0;
                    break;
                case warthog::jps3D::DOWNNORTHEAST:
                    *x = 2; *y = 0; *z = 0;
                    break;
                case warthog::jps3D::DOWNWEST:
                    *x = 0; *y = 1; *z = 0;
                    break;
                case warthog::jps3D::DOWN:
                    *x = 1; *y = 1; *z = 0;
                    break;
                case warthog::jps3D::DOWNEAST:
                    *x = 2; *y = 1; *z = 0;
                    break;
                case warthog::jps3D::DOWNSOUTHWEST:
                    *x = 0; *y = 2; *z = 0;
                    break;
                case warthog::jps3D::DOWNSOUTH:
                    *x = 1; *y = 2; *z = 0;
                    break;
                case warthog::jps3D::DOWNSOUTHEAST:
                    *x = 2; *y = 2; *z = 0;
                    break;
                case warthog::jps3D::NORTHWEST:
                    *x = 0; *y = 0; *z = 1;
                    break;
                case warthog::jps3D::NORTH:
                    *x = 1; *y = 0; *z = 1;
                    break;
                case warthog::jps3D::NORTHEAST:
                    *x = 2; *y = 0; *z = 1;
                    break;
                case warthog::jps3D::WEST:
                    *x = 0; *y = 1; *z = 1;
                    break;
                // skip center of the 3x3x3 expansion
                case warthog::jps3D::EAST:
                    *x = 2; *y = 1; *z = 1;
                    break;
                case warthog::jps3D::SOUTHWEST:
                    *x = 0; *y = 2; *z = 1;
                    break;
                case warthog::jps3D::SOUTH:
                    *x = 1; *y = 2; *z = 1;
                    break;
                case warthog::jps3D::SOUTHEAST:
                    *x = 2; *y = 2; *z = 1;
                    break;
                case warthog::jps3D::UPNORTHWEST:
                    *x = 0; *y = 0; *z = 2;
                    break;
                case warthog::jps3D::UPNORTH:
                    *x = 1; *y = 0; *z = 2;
                    break;
                case warthog::jps3D::UPNORTHEAST:
                    *x = 2; *y = 0; *z = 2;
                    break;
                case warthog::jps3D::UPWEST:
                    *x = 0; *y = 1; *z = 2;
                    break;
                case warthog::jps3D::UP:
                    *x = 1; *y = 1; *z = 2;
                    break;
                case warthog::jps3D::UPEAST:
                    *x = 2; *y = 1; *z = 2;
                    break;
                case warthog::jps3D::UPSOUTHWEST:
                    *x = 0; *y = 2; *z = 2;
                    break;
                case warthog::jps3D::UPSOUTH:
                    *x = 1; *y = 2; *z = 2;
                    break;
                case warthog::jps3D::UPSOUTHEAST:
                    *x = 2; *y = 2; *z = 2;
                    break;
                default:
                    *x = 0; *y = 0; *z = 0;
                    break;
            }
        }


        void
        generate_opt_dir_lookup_array()
        {
            // loop through each direction
            for(uint32_t i = 0; i < 26; i++)
            {
                warthog::jps3D::direction d = (warthog::jps3D::direction) (1 << i);
                
                // loop through each inner direction 
                for(uint32_t j = 0; j < 26; j++)
                {
                    warthog::jps3D::direction inn_d = (warthog::jps3D::direction) (1 << j);
                    int ord;

                    // determine if the direction is straight, 2D or 3D diagonal
                    if(j < 6)
                    {
                        // find its relative penalty 
                        ord = get_rotated_penalty(d, inn_d, dirmap_east_);
                    }
                    else if(j < 18)
                    {
                        // find its relative penalty 
                        ord = get_rotated_penalty(d, inn_d, dirmap_northeast_);
                    }
                    else
                    {
                        // find its relative penalty 
                        ord = get_rotated_penalty(d, inn_d, dirmap_upnortheast_);
                    }

                    // add each direction and relative penalty to inner dictionary
                    opt_dir_arr_[i][j] = ord;
                }
            }
        }

        inline int
        get_rotated_penalty(warthog::jps3D::direction curr_d, warthog::jps3D::direction opt_d, std::vector<uint8_t> map)
        {
            std::vector<int> coords = dir_to_coords(opt_d); // convert direction to coordinate transform
            std::vector<int> rotated_coords = rotate_coords(coords, curr_d); // apply rotation to the coordinate transform to match correct orientation
            int order = coords_to_label(coords, map); // track the priority order defined by the new location
            // warthog::jps3D::direction d = coords_to_dir(coords); // convert new coordinate transform into correct direction
            return order;
        }

        void
        generate_penalty_array()
        {
            // loop through each direction
            for(uint32_t i = 0; i < 26; i++)
            {
                warthog::jps3D::direction d = (warthog::jps3D::direction) (1 << i);

                // loop through each inner direction 
                for(uint32_t j = 0; j < 26; j++)
                {
                    warthog::jps3D::direction inn_d = (warthog::jps3D::direction) (1 << j);

                    // find its relative penalty 
                    uint32_t pen = calc_penalty_aux(d, inn_d);

                    // add each direction and relative penalty to inner dictionary
                    penalty_arr_[i][j] = pen;
                }
            }
        }

        std::vector<int>
        dir_to_coords(warthog::jps3D::direction d)
        {
            std::vector<int> coords = {0, 0, 0}; // {x, y, z}
            switch(d)
            {
                case warthog::jps3D::NORTH:
                    coords[1]--;
                    break;
                case warthog::jps3D::SOUTH:
                    coords[1]++;
                    break;
                case warthog::jps3D::EAST:
                    coords[0]++;
                    break;
                case warthog::jps3D::WEST:
                    coords[0]--;
                    break;
                case warthog::jps3D::UP:
                    coords[2]++;
                    break;
                case warthog::jps3D::DOWN:
                    coords[2]--;
                    break;
                case warthog::jps3D::NORTHEAST:
                    coords[1]--;
                    coords[0]++;
                    break;
                case warthog::jps3D::NORTHWEST:
                    coords[1]--;
                    coords[0]--;
                    break;
                case warthog::jps3D::SOUTHEAST:
                    coords[1]++;
                    coords[0]++;
                    break;
                case warthog::jps3D::SOUTHWEST:
                    coords[1]++;
                    coords[0]--;
                    break;
                case warthog::jps3D::UPNORTH:
                    coords[2]++;
                    coords[1]--;
                    break;
                case warthog::jps3D::UPSOUTH:
                    coords[2]++;
                    coords[1]++;
                    break;
                case warthog::jps3D::UPEAST:
                    coords[2]++;
                    coords[0]++;
                    break;
                case warthog::jps3D::UPWEST:
                    coords[2]++;
                    coords[0]--;
                    break;
                case warthog::jps3D::DOWNNORTH:
                    coords[2]--;
                    coords[1]--;
                    break;
                case warthog::jps3D::DOWNSOUTH:
                    coords[2]--;
                    coords[1]++;
                    break;
                case warthog::jps3D::DOWNEAST:
                    coords[2]--;
                    coords[0]++;
                    break;
                case warthog::jps3D::DOWNWEST:
                    coords[2]--;
                    coords[0]--;
                    break;
                case warthog::jps3D::UPNORTHEAST:
                    coords[2]++;
                    coords[1]--;
                    coords[0]++;
                    break;
                case warthog::jps3D::UPNORTHWEST:
                    coords[2]++;
                    coords[1]--;
                    coords[0]--;
                    break;
                case warthog::jps3D::UPSOUTHEAST:
                    coords[2]++;
                    coords[1]++;
                    coords[0]++;
                    break;
                case warthog::jps3D::UPSOUTHWEST:
                    coords[2]++;
                    coords[1]++;
                    coords[0]--;
                    break;
                case warthog::jps3D::DOWNNORTHEAST:
                    coords[2]--;
                    coords[1]--;
                    coords[0]++;
                    break;
                case warthog::jps3D::DOWNNORTHWEST:
                    coords[2]--;
                    coords[1]--;
                    coords[0]--;
                    break;
                case warthog::jps3D::DOWNSOUTHEAST:
                    coords[2]--;
                    coords[1]++;
                    coords[0]++;
                    break;
                case warthog::jps3D::DOWNSOUTHWEST:
                    coords[2]--;
                    coords[1]++;
                    coords[0]--;
                    break;
                default:
                    break;
            }
            return coords;
        }

        warthog::jps3D::direction
        coords_to_dir(std::vector<int> coords)
        {
            switch(coords[2])
            {
                case 1: // Up
                    switch(coords[1])
                    {
                        case 1: // South
                            switch(coords[0])
                            {
                                case 1: // East
                                    return warthog::jps3D::UPSOUTHEAST;
                                case 2: // West
                                    return warthog::jps3D::UPSOUTHWEST;
                                default:
                                    return warthog::jps3D::UPSOUTH;
                            }
                        case -1: // North
                            switch(coords[0])
                            {
                                case 1: // East
                                    return warthog::jps3D::UPNORTHEAST;
                                case 2: // West
                                    return warthog::jps3D::UPNORTHWEST;
                                default:
                                    return warthog::jps3D::UPNORTH;
                            }
                        default:
                            switch(coords[0])
                            {
                                case 1: // East
                                    return warthog::jps3D::UPEAST;
                                case 2: // West
                                    return warthog::jps3D::UPWEST;
                                default:
                                    return warthog::jps3D::UP;
                            }
                    }
                case -1: // Down
                    switch(coords[1])
                    {
                        case 1: // South
                            switch(coords[0])
                            {
                                case 1: // East
                                    return warthog::jps3D::DOWNSOUTHEAST;
                                case 2: // West
                                    return warthog::jps3D::DOWNSOUTHWEST;
                                default:
                                    return warthog::jps3D::DOWNSOUTH;
                            }
                        case -1: // North
                            switch(coords[0])
                            {
                                case 1: // East
                                    return warthog::jps3D::DOWNNORTHEAST;
                                case 2: // West
                                    return warthog::jps3D::DOWNNORTHWEST;
                                default:
                                    return warthog::jps3D::DOWNNORTH;
                            }
                        default:
                            switch(coords[0])
                            {
                                case 1: // East
                                    return warthog::jps3D::DOWNEAST;
                                case 2: // West
                                    return warthog::jps3D::DOWNWEST;
                                default:
                                    return warthog::jps3D::DOWN;
                            }
                    }
                default:
                    switch(coords[1])
                        {
                            case 1: // South
                                switch(coords[0])
                                {
                                    case 1: // East
                                        return warthog::jps3D::SOUTHEAST;
                                    case 2: // West
                                        return warthog::jps3D::SOUTHWEST;
                                    default:
                                        return warthog::jps3D::SOUTH;
                                }
                            case -1: // North
                                switch(coords[0])
                                {
                                    case 1: // East
                                        return warthog::jps3D::NORTHEAST;
                                    case 2: // West
                                        return warthog::jps3D::NORTHWEST;
                                    default:
                                        return warthog::jps3D::NORTH;
                                }
                            default:
                                switch(coords[0])
                                {
                                    case 1: // East
                                        return warthog::jps3D::EAST;
                                    case 2: // West
                                        return warthog::jps3D::WEST;
                                    default:
                                        return warthog::jps3D::NONE;
                                }
                        }
                }
        }

        inline void
        flip_axis(std::vector<int>* coords, uint8_t axis, uint8_t w)
        {
            (*coords)[axis] = w - (*coords)[axis] - 1;
        }

        inline void
        flip_diag_axis(std::vector<int>* coords, uint8_t w)
        {
            (*coords)[0] = w - (*coords)[0] - 1;
            (*coords)[1] = w - (*coords)[1] - 1;
        }

        inline void
        rotate_counterclockwise(std::vector<int>* coords, uint8_t w)
        {
            uint8_t tmp = (*coords)[1];
            (*coords)[1] = (*coords)[0];
            (*coords)[0] = w - tmp - 1;
        }

        inline void
        rotate_clockwise(std::vector<int>* coords, uint8_t w)
        {
            uint8_t tmp = (*coords)[1];
            (*coords)[1] = (*coords)[0];
            (*coords)[0] = tmp;
        }

        inline void
        rotate_up(std::vector<int>* coords, uint8_t w)
        {
            uint8_t tmp = (*coords)[2];
            (*coords)[2] = (*coords)[0];
            (*coords)[0] = tmp;
        }

        inline void
        rotate_down(std::vector<int>* coords, uint8_t w)
        {
            uint8_t tmp = (*coords)[0];
            (*coords)[0] = (*coords)[2];
            (*coords)[2] = w - tmp - 1;
        }

        std::vector<int>
        rotate_coords(std::vector<int> coords, warthog::jps3D::direction d)
        {
            uint8_t w = 3;
            uint8_t xaxis = 0;
            uint8_t yaxis = 1;
            uint8_t zaxis = 2;
            switch(d)
            {
                case warthog::jps3D::NORTH:
                    rotate_counterclockwise(&coords, w);
                    break;
                case warthog::jps3D::SOUTH:
                    rotate_clockwise(&coords, w);
                    break;
                case warthog::jps3D::EAST:
                    break;
                case warthog::jps3D::WEST:
                    flip_axis(&coords, xaxis, w);
                    break;
                case warthog::jps3D::UP:
                    rotate_up(&coords, w);
                    break;
                case warthog::jps3D::DOWN:
                    rotate_down(&coords, w);
                    break;
                case warthog::jps3D::NORTHEAST:
                    break;
                case warthog::jps3D::NORTHWEST:
                    rotate_counterclockwise(&coords, w);
                    break;
                case warthog::jps3D::SOUTHEAST:
                    rotate_clockwise(&coords, w);
                    break;
                case warthog::jps3D::SOUTHWEST:
                    flip_diag_axis(&coords, w);
                    break;
                case warthog::jps3D::UPNORTH:
                    rotate_up(&coords, w);
                    break;
                case warthog::jps3D::UPSOUTH:
                    rotate_up(&coords, w);
                    flip_axis(&coords, yaxis, w);
                    break;
                case warthog::jps3D::UPEAST:
                    rotate_up(&coords, w);
                    rotate_clockwise(&coords, w);
                    break;
                case warthog::jps3D::UPWEST:
                    rotate_up(&coords, w);
                    rotate_counterclockwise(&coords, w);
                    break;
                case warthog::jps3D::DOWNNORTH:
                    rotate_down(&coords, w);
                    break;
                case warthog::jps3D::DOWNSOUTH:
                    rotate_down(&coords, w);
                    flip_axis(&coords, yaxis, w);
                    break;
                case warthog::jps3D::DOWNEAST:
                    rotate_up(&coords, w);
                    rotate_clockwise(&coords, w);
                    break;
                case warthog::jps3D::DOWNWEST:
                    rotate_up(&coords, w);
                    rotate_counterclockwise(&coords, w);
                    break;
                case warthog::jps3D::UPNORTHEAST:
                    break;
                case warthog::jps3D::UPNORTHWEST:
                    rotate_counterclockwise(&coords, w);
                    break;
                case warthog::jps3D::UPSOUTHEAST:
                    rotate_clockwise(&coords, w);
                    break;
                case warthog::jps3D::UPSOUTHWEST:
                    flip_diag_axis(&coords, w);
                    break;
                case warthog::jps3D::DOWNNORTHEAST:
                    flip_axis(&coords, zaxis, w);
                    break;
                case warthog::jps3D::DOWNNORTHWEST:
                    flip_axis(&coords, zaxis, w);
                    rotate_counterclockwise(&coords, w);
                    break;
                case warthog::jps3D::DOWNSOUTHEAST:
                    flip_axis(&coords, zaxis, w);
                    rotate_clockwise(&coords, w);
                    break;
                case warthog::jps3D::DOWNSOUTHWEST:
                    flip_axis(&coords, zaxis, w);
                    flip_diag_axis(&coords, w);
                    break;
                default:
                    return coords;
            }
            return coords;
        }

        inline int
        coords_to_label(std::vector<int> coords, std::vector<uint8_t> map)
        {
            return (int)map[(coords[0] + 1) + (coords[1] + 1) * 3 + (coords[2] + 1) * 3 * 3]; // x + w*y + w*w*z
        }

    private:
        uint32_t jump_limit_;
        uint32_t allowed_steps_S_;
        uint32_t allowed_steps_2D_;
        uint32_t allowed_steps_3D_;
    
        // below variables relevant to an adaptive scan limit
        // from the JPS-3D SoCS paper.
        warthog::voxel_heuristic* heuristic_;
        uint32_t penalty_sum_;
        uint32_t penalty_sum3D_;
        uint32_t penalty_sum2D_;
        uint32_t penalty_sumS_;
        uint32_t slack_;

        uint32_t curr_id_;
        uint32_t goal_id_;

        // define up to three recommended directions 
        // from node n to the goal as determined from
        // the heuristic. These correspond to 
        // straight, 2D and 3D directions respectively.
        // We also track the remaining number of steps 
        // to be taken in each direction.
        warthog::jps3D::direction rec_dir1_;
        warthog::jps3D::direction rec_dir2_;
        warthog::jps3D::direction rec_dir3_;
        uint32_t rem_steps1_;
        uint32_t rem_steps2_;
        uint32_t rem_steps3_;

        warthog::jps3D::direction curr_d_;
        warthog::jps3D::direction prev_opt_d_;
        warthog::jps3D::direction opt_d_;

        // uint32_t curr_penalty_;
        // uint32_t mcost1_;
        // uint32_t mcost2_;
        // uint32_t mcost3_;
        // uint32_t mcost4_;
        // uint32_t mcost5_;
        // uint32_t mcost6_;
        uint32_t penalty1_;
        uint32_t penalty2_;
        uint32_t penalty3_;
        uint32_t penalty4_;
        uint32_t penalty5_;
        uint32_t penalty6_;
        uint32_t penalty7_;
        bool flag3D_;
        bool flag2D_;
        bool flagS_;
        uint8_t ordS_;
        uint8_t ord2D_;

        uint32_t mcost_arr_[27];
        std::vector<uint8_t> dirmap_east_;
        std::vector<uint8_t> dirmap_northeast_;
        std::vector<uint8_t> dirmap_upnortheast_;
        int opt_dir_arr_[26][26];
        uint32_t penalty_arr_[26][26];

};

}

#endif