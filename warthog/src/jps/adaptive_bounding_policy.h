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
#include "unbounded_bounding_policy.h"

#include "stdint.h"
#include <vector>


namespace warthog
{

// adaptive scan limit from the JPS-3D SoCS paper
class adaptive_bounding_policy
{
    public:
        adaptive_bounding_policy(warthog::voxel_heuristic* heuristic, double slack)
        {
            heuristic_ = heuristic;
            slack_ = slack;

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
        ~adaptive_bounding_policy() {}

        void
        expansion_update(uint32_t current_id, uint32_t goal_id, warthog::jl_tracker& jlt)
        {
            current_id_ = current_id;
            goal_id_ = goal_id;
            double h_n = heuristic_->h_info(
                    current_id_, goal_id_, jlt.rem_steps[0], jlt.rem_steps[1],
                    jlt.rem_steps[2], jlt.rec_dirs[0], jlt.rec_dirs[1], jlt.rec_dirs[2]);
            jlt.jumplimit = h_n * (slack_ - 1);
        }

        // return True for jump termination if current steps exceed the jump limit,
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
        // for adaptive bounding, we calculate cumulative penalties
        // as we move in heuristic-recommended directions while
        // there remain steps to be taken in that direction.
        void
        update_allowed_steps(warthog::jps3D::direction d,
                warthog::jl_tracker jlt, uint32_t* allowed_steps)
        {
            // updates penalties for current direction
            update_penalties(d, jlt);
            // determine the order of each recommended direction's penalty
            double pen_min, pen_mid, pen_max;
            uint32_t num_steps_min, num_steps_mid, num_steps_max, rem_min, rem_mid, rem_max;
            uint32_t rem_steps1 = jlt.rem_steps[0], rem_steps2 = jlt.rem_steps[1], rem_steps3 = jlt.rem_steps[2];
            if(penalty1_ < penalty2_)
            {
                if(penalty1_ < penalty3_)
                {
                    if(penalty2_ < penalty3_)
                    {
                        pen_min = penalty1_; rem_min = rem_steps1;
                        pen_mid = penalty2_; rem_mid = rem_steps2;
                        pen_max = penalty3_; rem_max = rem_steps3;
                    }
                    else
                    {
                        pen_min = penalty1_; rem_min = rem_steps1;
                        pen_mid = penalty3_; rem_mid = rem_steps3;
                        pen_max = penalty2_; rem_max = rem_steps2;
                    }
                }
                else
                {
                    pen_min = penalty3_; rem_min = rem_steps3;
                    pen_mid = penalty1_; rem_mid = rem_steps1;
                    pen_max = penalty2_; rem_max = rem_steps2;
                }
            }
            else if(penalty2_ < penalty3_)
            {
                if(penalty1_ < penalty3_)
                {
                    pen_min = penalty2_; rem_min = rem_steps2;
                    pen_mid = penalty1_; rem_mid = rem_steps1;
                    pen_max = penalty3_; rem_max = rem_steps3;
                }
                else
                {
                    pen_min = penalty2_; rem_min = rem_steps2;
                    pen_mid = penalty3_; rem_mid = rem_steps3;
                    pen_max = penalty1_; rem_max = rem_steps1;
                }
            }
            else
            {
                pen_min = penalty3_; rem_min = rem_steps3;
                pen_mid = penalty2_; rem_mid = rem_steps2;
                pen_max = penalty1_; rem_max = rem_steps1;
            }

            // calculate the maximum number of steps allowed for each penalty
            num_steps_min = jlt.jumplimit / pen_min;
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
            num_steps_mid = (jlt.jumplimit - num_steps_min * pen_min) / pen_mid;
            if(num_steps_mid > rem_mid)
            {
                num_steps_mid = rem_mid;
            }
            else
            {
                *allowed_steps = num_steps_mid + num_steps_min;
                return;
            }
            num_steps_max = (jlt.jumplimit - num_steps_min * pen_min - num_steps_mid * pen_mid) / pen_max;
            if(num_steps_mid > rem_mid)
            {
                num_steps_mid = rem_mid;
            }
            // allowed steps is capped at the number of steps in recommended directions
            *allowed_steps = num_steps_max + num_steps_mid + num_steps_min;
        }

        uint32_t&
        get_allowed_steps_S() { return allowed_steps_S_; }

        uint32_t&
        get_allowed_steps_2D() { return allowed_steps_2D_; }

        uint32_t&
        get_allowed_steps_3D() { return allowed_steps_3D_; }

        double
        get_slack() { return slack_; }

        void
        update_penalties(warthog::jps3D::direction curr_d, warthog::jl_tracker jlt)
        {
            warthog::jps3D::direction rec_dir1 = jlt.rec_dirs[0],
                rec_dir2 = jlt.rec_dirs[1], rec_dir3 = jlt.rec_dirs[2];
            penalty1_ = calc_penalty(curr_d, rec_dir1);
            penalty2_ = calc_penalty(curr_d, rec_dir2);
            penalty3_ = calc_penalty(curr_d, rec_dir3);
        }

        double
        calc_penalty(warthog::jps3D::direction rec_d, warthog::jps3D::direction curr_d)
        {
            // penalty arr is indexed first by recommended direction,
            // then second by current direction of travel
            if(rec_d == warthog::jps3D::NONE) { return warthog::INF32; }
            else { return penalty_arr_[get_dir_ind(rec_d)][get_dir_ind(curr_d)]; }
        }

        double
        calc_penalty_aux(warthog::jps3D::direction d1, warthog::jps3D::direction d2)
        {
            // We calculate the penalty of moving in direction d2
            // relative to the recommended direction d1
            int x1, y1, z1, x2, y2, z2;
            get_dir_xyz(d1, x1, y1, z1);
            get_dir_xyz(d2, x2, y2, z2);
            return heuristic_->h(1, 1, 1, x2, y2, z2)
                    + heuristic_->h(x2, y2, z2, x1, y1, z1)
                    - heuristic_->h(1, 1, 1, x1, y1, z1);
        }

        inline int
        get_dir_ind(warthog::jps3D::direction d)
        {
            return __builtin_ffs(d) - 1;
        }

        void
        get_dir_xyz(warthog::jps3D::direction d, int& x, int& y, int& z)
        {
            switch (d)
            {
                case warthog::jps3D::DOWNNORTHWEST:
                    x = 0; y = 0; z = 0;
                    break;
                case warthog::jps3D::DOWNNORTH:
                    x = 1; y = 0; z = 0;
                    break;
                case warthog::jps3D::DOWNNORTHEAST:
                    x = 2; y = 0; z = 0;
                    break;
                case warthog::jps3D::DOWNWEST:
                    x = 0; y = 1; z = 0;
                    break;
                case warthog::jps3D::DOWN:
                    x = 1; y = 1; z = 0;
                    break;
                case warthog::jps3D::DOWNEAST:
                    x = 2; y = 1; z = 0;
                    break;
                case warthog::jps3D::DOWNSOUTHWEST:
                    x = 0; y = 2; z = 0;
                    break;
                case warthog::jps3D::DOWNSOUTH:
                    x = 1; y = 2; z = 0;
                    break;
                case warthog::jps3D::DOWNSOUTHEAST:
                    x = 2; y = 2; z = 0;
                    break;
                case warthog::jps3D::NORTHWEST:
                    x = 0; y = 0; z = 1;
                    break;
                case warthog::jps3D::NORTH:
                    x = 1; y = 0; z = 1;
                    break;
                case warthog::jps3D::NORTHEAST:
                    x = 2; y = 0; z = 1;
                    break;
                case warthog::jps3D::WEST:
                    x = 0; y = 1; z = 1;
                    break;
                // skip center of the 3x3x3 expansion
                case warthog::jps3D::EAST:
                    x = 2; y = 1; z = 1;
                    break;
                case warthog::jps3D::SOUTHWEST:
                    x = 0; y = 2; z = 1;
                    break;
                case warthog::jps3D::SOUTH:
                    x = 1; y = 2; z = 1;
                    break;
                case warthog::jps3D::SOUTHEAST:
                    x = 2; y = 2; z = 1;
                    break;
                case warthog::jps3D::UPNORTHWEST:
                    x = 0; y = 0; z = 2;
                    break;
                case warthog::jps3D::UPNORTH:
                    x = 1; y = 0; z = 2;
                    break;
                case warthog::jps3D::UPNORTHEAST:
                    x = 2; y = 0; z = 2;
                    break;
                case warthog::jps3D::UPWEST:
                    x = 0; y = 1; z = 2;
                    break;
                case warthog::jps3D::UP:
                    x = 1; y = 1; z = 2;
                    break;
                case warthog::jps3D::UPEAST:
                    x = 2; y = 1; z = 2;
                    break;
                case warthog::jps3D::UPSOUTHWEST:
                    x = 0; y = 2; z = 2;
                    break;
                case warthog::jps3D::UPSOUTH:
                    x = 1; y = 2; z = 2;
                    break;
                case warthog::jps3D::UPSOUTHEAST:
                    x = 2; y = 2; z = 2;
                    break;
                default:
                    x = 0; y = 0; z = 0;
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

                    // determine if the direction is a straight
                    if(inn_d == warthog::jps3D::direction::NORTH || inn_d == warthog::jps3D::direction::SOUTH
                        || inn_d == warthog::jps3D::direction::EAST || inn_d == warthog::jps3D::direction::WEST
                        || inn_d == warthog::jps3D::direction::UP || inn_d == warthog::jps3D::direction::DOWN)
                    {
                        // find its relative penalty
                        ord = get_rotated_penalty(d, inn_d, dirmap_east_);
                    }
                    // or a 2D diagonal
                    else if(inn_d == warthog::jps3D::direction::NORTHEAST || inn_d == warthog::jps3D::direction::NORTHWEST
                        || inn_d == warthog::jps3D::direction::SOUTHEAST || inn_d == warthog::jps3D::direction::SOUTHWEST
                        || inn_d == warthog::jps3D::direction::DOWNNORTH || inn_d == warthog::jps3D::direction::DOWNSOUTH
                        || inn_d == warthog::jps3D::direction::DOWNEAST || inn_d == warthog::jps3D::direction::DOWNWEST
                        || inn_d == warthog::jps3D::direction::UPNORTH || inn_d == warthog::jps3D::direction::UPSOUTH
                        || inn_d == warthog::jps3D::direction::UPEAST || inn_d == warthog::jps3D::direction::UPWEST)
                    {
                        // find its relative penalty
                        ord = get_rotated_penalty(d, inn_d, dirmap_northeast_);
                    }
                    // or a 3D diagonal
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

        int
        get_rotated_penalty(warthog::jps3D::direction curr_d, warthog::jps3D::direction opt_d, std::vector<uint8_t> map)
        {
            std::vector<int> coords = dir_to_coords(opt_d); // convert direction to coordinate transform
            std::vector<int> rotated_coords = rotate_coords(coords, curr_d); // apply rotation to the coordinate transform to match correct orientation
            int order = coords_to_label(coords, map); // track the priority order defined by the new location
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
                    double pen = calc_penalty_aux(d, inn_d);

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
        uint32_t allowed_steps_S_;
        uint32_t allowed_steps_2D_;
        uint32_t allowed_steps_3D_;

        // below variables relevant to an adaptive scan limit
        // from the JPS-3D SoCS paper.
        warthog::voxel_heuristic* heuristic_;
        double slack_;

        double penalty1_;
        double penalty2_;
        double penalty3_;

        uint32_t current_id_;
        uint32_t goal_id_;

        std::vector<uint8_t> dirmap_east_;
        std::vector<uint8_t> dirmap_northeast_;
        std::vector<uint8_t> dirmap_upnortheast_;
        int opt_dir_arr_[26][26];
        double penalty_arr_[26][26];

};

}

#endif