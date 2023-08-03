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
            uint32_t jump_limit_ = h_n * (slack_ - 1);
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
        get_allowed_steps_S() { return get_allowed_steps_S_; }

        virtual void
        get_allowed_steps_2D() { return get_allowed_steps_2D_; }

        virtual void
        get_allowed_steps_3D() { return get_allowed_steps_3D_; }

        // calculates the number of steps allowed before the jump limit is exceeded
        virtual void
        update_allowed_steps(warthog::jps3D::direction d, uint32_t& allowed_steps)
        {
            // determine the order of each recommended direction's penalty
            uint32_t pen_min, pen_mid, pen_max, num_steps_min, num_steps_mid, num_steps_max;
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
            if(num_steps_min > rem_steps_min)
            {
                // bound by the remaining steps in the direction
                num_steps_min = rem_steps_min;
            }
            else
            {
                // otherwise we have enough steps to reach the jump limit
                allowed_steps = num_steps_min;
                break;
            }
            // subtract the steps taken in the previous direction and continue
            num_steps_mid = (jump_limit_ - num_steps_min * pen_min) / pen_mid;
            if(num_steps_mid > rem_steps_mid)
            {
                num_steps_mid = rem_steps_mid;
            }
            else
            {
                allowed_steps = num_steps_mid + num_steps_min;
                break;
            }
            num_steps_max = (jump_limit_ - num_steps_min * pen_min - num_steps_mid * pen_mid) / pen_max;
            if(num_steps_mid > rem_steps_mid)
            {
                num_steps_mid = rem_steps_mid;
            }
            // allowed steps is capped at the number of steps in recommended directions
            allowed_steps = num_steps_max + num_steps_mid + num_steps_min;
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
        virtual void
        update_step_2D()
        {
            reduce_hsteps();
        }

        virtual void
        update_jump2D()
        {
            flag2D_ = true;
        }

        virtual void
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

        bool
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
                `   penalty1_ = calc_penalty(opt_d_, warthog::jps3D::EAST);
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

    private:
        uint32_t jump_limit_;
        uint32_t allowed_steps_S_;
        uint32_t allowed_steps_2D_;
        uint32_t allowed_steps_3D_;
    
        // below variables relevant to an adaptive scan limit
        // from the JPS-3D SoCS paper.
        warthog::voxel_heuristic* heuristic_;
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

        uint32_t curr_penalty_;
        uint32_t mcost1_;
        uint32_t mcost2_;
        uint32_t mcost3_;
        uint32_t mcost4_;
        uint32_t mcost5_;
        uint32_t mcost6_;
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