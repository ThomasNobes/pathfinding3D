#ifndef WARTHOG_ONLINE_JUMP_POINT_LOCATOR6C_H
#define WARTHOG_ONLINE_JUMP_POINT_LOCATOR6C_H

// online_jump_point_locator6c.h
//
// A class wrapper around some code that finds, online, jump point
// successors of an arbitrary node in a uniform-cost voxel map.
//
// For theoretical details see:
// [Harabor D. and Grastien A, 2011,
// Online Graph Pruning Pathfinding on Grid Maps, AAAI]
// [Nobes T. et. al., 2022, JPS in 3D, SoCS]
//
// @author: dharabor, tnobes
// @created: 10/04/2022
//

#include "jps3D.h"
#include "voxelmap.h"
#include "voxel_heuristic.h"
#include "unbounded_bounding_policy.h"
#include "constant_bounding_policy.h"
#include "adaptive_bounding_policy.h"

#include <boost/multiprecision/cpp_int.hpp>
#include <unordered_map>
#include <limits>

namespace warthog
{

template< class B = warthog::unbounded_bounding_policy >
class online_jump_point_locator6c
{
    public:
        online_jump_point_locator6c(warthog::voxelmap* map,
                B* jumplimit): map_(map), bounding_policy_(jumplimit)
        {
            rmap_ = create_rmap();
            zmap_ = create_zmap();
        }

        ~online_jump_point_locator6c()
        {
            delete rmap_;
            delete zmap_;
        }

        // Finds a jump point successor of node (x, y, z) in Direction d.
        // Also given is the location of the goal node (goalx, goaly, goalz) for a particular
        // search instance. If encountered, the goal node is always returned as a
        // jump point successor.
        //
        // @return: the id of a jump point successor or warthog::INF32 if no jp exists.
        void
        jump(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt, uint32_t& nodes_scanned)
        {
            // reset nodes scanned
            nodes_scanned_ = 0;
            switch(d)
            {
                case warthog::jps3D::NORTH:
                    jump_north(node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::SOUTH:
                    jump_south(node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::EAST:
                    jump_east(node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::WEST:
                    jump_west(node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::DOWN:
                    jump_down(node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::UP:
                    jump_up(node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                default:
                    break;
            }
            nodes_scanned = nodes_scanned_;
        }

        uint32_t
        mem()
        {
            return sizeof(this) +
                rmap_->mem() +
                zmap_->mem();
        }

    private:

        void
        jump_up(uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            uint32_t mapw = map_->width();
            uint32_t mapd = map_->height();

            uint32_t jp_n_id;
            uint32_t jp_s_id;
            uint32_t jp_w_id;
            uint32_t jp_e_id;
            warthog::cost_t jp_n_cost;
            warthog::cost_t jp_s_cost;
            warthog::cost_t jp_w_cost;
            warthog::cost_t jp_e_cost;

            uint32_t next_id = node_id;
            while(!bounding_policy_->check_overscan_S(num_steps))
            {
                next_id += (mapw * mapd);
                num_steps++;

                // verify the next location is traversable
                if(!map_->get_label(next_id))
                { next_id = warthog::INF32; break; }

                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_east(next_id, goal_id, jp_e_id, jp_e_cost, jlt);
                if(jp_e_id != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_west(next_id, goal_id, jp_w_id, jp_w_cost, jlt);
                if(jp_w_id != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_north(next_id, goal_id, jp_n_id, jp_n_cost, jlt);
                if(jp_n_id != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_south(next_id, goal_id, jp_s_id, jp_s_cost, jlt);
                if(jp_s_id != warthog::INF32) { break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps;

            // adjust num_steps if we stopped due to a deadend
            // (we return the distance to the last traversable tile)
            num_steps -= (1 * (next_id == warthog::INF32));
        }

        void
        jump_down(uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            uint32_t mapw = map_->width();
            uint32_t mapd = map_->height();

            uint32_t jp_n_id;
            uint32_t jp_s_id;
            uint32_t jp_w_id;
            uint32_t jp_e_id;
            warthog::cost_t jp_n_cost;
            warthog::cost_t jp_s_cost;
            warthog::cost_t jp_w_cost;
            warthog::cost_t jp_e_cost;

            uint32_t next_id = node_id;
            while(!bounding_policy_->check_overscan_S(num_steps))
            {
                next_id -= (mapw * mapd);
                num_steps++;

                // verify the next location is traversable
                if(!map_->get_label(next_id))
                { next_id = warthog::INF32; break; }

                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_east(next_id, goal_id, jp_e_id, jp_e_cost, jlt);
                if(jp_e_id != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_west(next_id, goal_id, jp_w_id, jp_w_cost, jlt);
                if(jp_w_id != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_north(next_id, goal_id, jp_n_id, jp_n_cost, jlt);
                if(jp_n_id != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_south(next_id, goal_id, jp_s_id, jp_s_cost, jlt);
                if(jp_s_id != warthog::INF32) { break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps;

            // adjust num_steps if we stopped due to a deadend
            // (we return the distance to the last traversable tile)
            num_steps -= (1 * (next_id == warthog::INF32));
        }

        void
        jump_north(uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            uint32_t mapw = map_->width();

            uint32_t jp_w_id;
            uint32_t jp_e_id;
            warthog::cost_t jp_w_cost;
            warthog::cost_t jp_e_cost;

            uint32_t next_id = node_id;

            // early return if the first step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 514) != 514) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            while(!bounding_policy_->check_overscan_S(num_steps))
            {
                next_id -= mapw;
                num_steps++;

                // verify the next location is traversable
                if(!map_->get_label(next_id))
                { next_id = warthog::INF32; break; }

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & 2207613190144) == 8589934592) {break;} // D forced
                if((neis & warthog::lnum_US_forcedN) == 144115188075855872) {break;} // U forced

                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_east(next_id, goal_id, jp_e_id, jp_e_cost, jlt);
                if(jp_e_id != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_west(next_id, goal_id, jp_w_id, jp_w_cost, jlt);
                if(jp_w_id != warthog::INF32) { break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps;

            // adjust num_steps if we stopped due to a deadend
            // (we return the distance to the last traversable tile)
            num_steps -= (1 * (next_id == warthog::INF32));
        }

        void
        jump_south(uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            uint32_t mapw = map_->width();

            uint32_t jp_w_id;
            uint32_t jp_e_id;
            warthog::cost_t jp_w_cost;
            warthog::cost_t jp_e_cost;

            uint32_t next_id = node_id;

            // early return if the first step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 131584) != 131584) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            while(!bounding_policy_->check_overscan_S(num_steps))
            {
                next_id += mapw;
                num_steps++;

                // verify the next location is traversable
                if(!map_->get_label(next_id))
                { next_id = warthog::INF32; break; }

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & 8623489024) == 8589934592) {break;} // D forced
                if((neis & 144678138029277184) == 144115188075855872) {break;} // U forced

                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_east(next_id, goal_id, jp_e_id, jp_e_cost, jlt);
                if(jp_e_id != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST,
                    jlt, &bounding_policy_->get_allowed_steps_S());
                jump_west(next_id, goal_id, jp_w_id, jp_w_cost, jlt);
                if(jp_w_id != warthog::INF32) { break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps;

            // adjust num_steps if we stopped due to a deadend
            // (we return the distance to the last traversable tile)
            num_steps -= (1 * (next_id == warthog::INF32));
        }

        void
        jump_east(uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint64_t neis[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
            bool deadend = false;

            // read tiles from the grid:
            // - along the row of node_id
            // - from the row above node_id
            // - from the row below node_id
            // NB: the jump direction (here, EAST) corresponds to moving from the
            // low bit of the tileset and towards the high bit
            map_->get_neighbours_64bit(node_id, neis);

            // extract the bit position of node_id in the tileset
            uint32_t bit_offset = node_id & 63;

            // look for tiles with forced neighbours in the rows above and below
            // A forced neighbour can be identified as a non-obstacle tile that
            // follows immediately  after an obstacle tile.
            // we ignore forced tiles which are at offsets >= bit_offset
            // (i.e., all tiles in {WEST of, above, below} the current location)
            uint64_t
            forced_bits =  (~neis[0] << 1) & neis[0];    // row above
            forced_bits |= (~neis[2] << 1) & neis[2];    // row below
            forced_bits |= (~neis[4] << 1) & neis[4];    // same row, plane below
            forced_bits |= (~neis[7] << 1) & neis[7];    // same row, plane above
            forced_bits &= ~((1LL << bit_offset) | ((1LL << bit_offset)-1));

            // look for obstacles tiles in the current row
            // we ignore obstacles at offsets > bit_offset
            uint64_t deadend_bits = ~neis[1];
            deadend_bits &= ~((1LL << bit_offset)-1);

            nodes_scanned_ += 64 - bit_offset;

            // stop jumping if any forced or deadend locations are found
            uint64_t stop_bits = (forced_bits | deadend_bits);
            if(stop_bits)
            {
                // figure out how far we jumped (we count trailing zeroes)
                // we then subtract -1 because we want to know how many
                // steps from the bit offset to the stop bit
                int stop_pos = __builtin_ctzll(stop_bits);
                uint32_t num_steps = (stop_pos - bit_offset);

                // don't jump over the target
                uint32_t goal_dist = goal_id - node_id;
                if(num_steps > goal_dist)
                {
                    jumpnode_id = goal_id;
                    jumpcost = goal_dist ;
                    return;
                }

                // did we reach a jump point or a dead-end?
                deadend = (deadend_bits & (1LL << stop_pos));
                if(deadend)
                {
                    jumpcost = num_steps - (1 && num_steps);
                    jumpnode_id = warthog::INF32;
                    return;
                }

                jumpnode_id = node_id + num_steps;
                jumpcost = num_steps;
                return;
            }

            // don't jump over the target
            uint32_t goal_dist = goal_id - node_id;
            uint32_t num_steps = 64 - bit_offset;
            if(num_steps > goal_dist)
            {
                jumpnode_id = goal_id;
                jumpcost = goal_dist ;
                return;
            }

            jumpnode_id = node_id + num_steps;

            // also stop jumping if we have exceeded the jumplimit
            if(bounding_policy_->check_overscan_S(num_steps))
            {
                // NB: need to check that the last node in the current window
                // is free. Otherwise we can return a "jump point" at the edge
                // of the jumplimit outside of the map
                if(map_->get_label(jumpnode_id) == 0) { jumpnode_id = warthog::INF32; }
                jumpcost = num_steps;
                return;
            }

            // keep jumping. the procedure below is implemented
            // similarly to the above. but now the stride is a
            // fixed 64bit and the jumps are word-aligned.
            while(true)
            {
                // forced neighbours might occur across
                // 64bit boundaries. to check for these we keep the
                // high-byte of the previous set of neighbours
                uint64_t high_ra = neis[0] >> 63;
                uint64_t high_rb = neis[2] >> 63;
                uint64_t high_pb = neis[4] >> 63;
                uint64_t high_pa = neis[7] >> 63;

                // read next 64bit set of tile data
                map_->get_neighbours_64bit(jumpnode_id, neis);

                // identity forced neighbours and deadend tiles.
                uint64_t
                forced_bits =  ~((neis[0] << 1) | high_ra) & neis[0];    // row above
                forced_bits |= ~((neis[2] << 1) | high_rb) & neis[2];    // row below
                forced_bits |= ~((neis[4] << 1) | high_pb) & neis[4];    // same row, plane below
                forced_bits |= ~((neis[7] << 1) | high_pa) & neis[7];    // same row, plane above
                uint64_t deadend_bits = ~neis[1];

                // stop if we found any forced or dead-end tiles
                uint64_t stop_bits = (forced_bits | deadend_bits);
                if(stop_bits)
                {
                    int stop_pos = __builtin_ctzll(stop_bits);
                    jumpnode_id += stop_pos;
                    deadend = deadend_bits & (1LL << stop_pos);
                    break;
                }
                jumpnode_id += 64;

                // halt if we exceed the jumplimit
                if(bounding_policy_->check_overscan_S(node_id, jumpnode_id))
                {
                    // NB: need to check that the last node in the current window
                    // is free. Otherwise we can return a "jump point" at the edge
                    // of the jumplimit outside of the map
                    if(map_->get_label(jumpnode_id) == 0)
                    {
                        // don't jump over the target
                        goal_dist = goal_id - node_id;
                        if(jumpnode_id - node_id > goal_dist)
                        {
                            jumpnode_id = goal_id;
                            jumpcost = goal_dist;
                            return;
                        }
                        jumpnode_id = warthog::INF32;
                        jumpcost = jumpnode_id - node_id;
                        return;
                    }
                    break;
                }
            }

            // figure out how far we jumped
            num_steps = jumpnode_id - node_id;
            nodes_scanned_ += num_steps;

            // don't jump over the target
            goal_dist = goal_id - node_id;
            if(num_steps > goal_dist)
            {
                jumpnode_id = goal_id;
                jumpcost = goal_dist ;
                return;
            }

            // did we hit a dead-end?
            if(deadend)
            {
                // in this case we want to return the number of steps to
                // the last traversable tile (not to the obstacle)
                // need -1 to fix it.
                num_steps -= (1 && num_steps);
                jumpnode_id = warthog::INF32;
            }

            // return the number of steps to reach the jump point or deadend
            jumpcost = num_steps;
        }

        void
        jump_west(uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint64_t neis[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
            bool deadend = false;

            // read sets of 64 tiles from the grid:
            // - along the row of node_id
            // - from the row above node_id
            // - from the row below node_id
            // NB: the jump direction (here, WEST) corresponds to moving from the
            // high bit of the tileset and towards the low bit
            map_->get_neighbours_64bit(node_id, neis);

            // extract the bit position of node_id in the tileset
            uint32_t bit_offset = node_id & 63;

            // look for tiles with forced neighbours in the rows above and below
            // A forced neighbour can be identified as a non-obstacle tile that
            // follows immediately  after an obstacle tile.
            // NB: we ignore forced tiles which are at offsets <= bit_offset
            // (i.e., all tiles in {EAST of, above, below} the current location)
            uint64_t
            forced_bits =  (~neis[0] >> 1) & neis[0];    // row above
            forced_bits |= (~neis[2] >> 1) & neis[2];    // row below
            forced_bits |= (~neis[4] >> 1) & neis[4];    // same row, plane below
            forced_bits |= (~neis[7] >> 1) & neis[7];    // same row, plane above
            forced_bits &= ~(UINT64_MAX << bit_offset);

            // look for obstacles tiles in the current row
            // NB: we ignore obstacles at offsets < bit_offset
            uint64_t deadend_bits = ~neis[1];
            deadend_bits &= (1LL << bit_offset) | ((1LL << bit_offset)-1);

            nodes_scanned_ += bit_offset + 1;

            // stop jumping if any forced or deadend locations are found
            uint64_t stop_bits = (forced_bits | deadend_bits);
            if(stop_bits)
            {
                // figure out how far we jumped (we count leading zeroes)
                // we then subtract -1 because we want to know how many
                // steps from the bit offset to the stop bit
                uint64_t stop_pos = __builtin_clzll(stop_bits);
                uint32_t num_steps = (stop_pos - (63 - bit_offset));

                // don't jump over the target
                uint32_t goal_dist = node_id - goal_id;
                if(num_steps > goal_dist)
                {
                    jumpnode_id = goal_id;
                    jumpcost = goal_dist ;
                    return;
                }

                // did we reach a jump point or a dead-end?
                deadend = deadend_bits & (0x8000000000000000 >> stop_pos);
                if(deadend)
                {
                    // number of steps to reach the deadend tile is not
                    // correct here since we just inverted neis[1] and then
                    // counted leading zeroes. need -1 to fix it.
                    jumpcost = num_steps - (1 && num_steps);
                    jumpnode_id = warthog::INF32;
                    return;
                }

                jumpnode_id = node_id - num_steps;
                jumpcost = num_steps ;
                return;
            }

            // don't jump over the target
            uint32_t goal_dist = node_id - goal_id;
            uint32_t num_steps = bit_offset + 1;
            if(num_steps > goal_dist)
            {
                jumpnode_id = goal_id;
                jumpcost = goal_dist ;
                return;
            }

            jumpnode_id = node_id - num_steps;

            // also stop jumping if we have exceeded the jumplimit
            if(bounding_policy_->check_overscan_S(num_steps))
            {
                // NB: need to check that the last node in the current window
                // is free. Otherwise we could return a "jump point" at the edge
                // of the jumplimit outside of the map
                if(map_->get_label(jumpnode_id) == 0) { jumpnode_id = warthog::INF32; }
                jumpcost = num_steps;
                return;
            }

            // keep jumping. the procedure below is implemented
            // similarly to the above. but now the stride is a
            // fixed 64bit and the jumps are word-aligned.
            while(true)
            {
                // forced neighbours might occur across
                // 64bit boundaries. To check for these we keep the
                // low-byte of the previous set of neighbours
                uint64_t low_ra = neis[0] << 63;
                uint64_t low_rb = neis[2] << 63;
                uint64_t low_pb = neis[4] << 63;
                uint64_t low_pa = neis[7] << 63;

                // read next 64 bit set of tile data
                map_->get_neighbours_64bit(jumpnode_id, neis);

                // identify forced and dead-end nodes
                uint64_t
                forced_bits =  ~((neis[0] >> 1) | low_ra) & neis[0];   // row above
                forced_bits |= ~((neis[2] >> 1) | low_rb) & neis[2];   // row below
                forced_bits |= ~((neis[4] >> 1) | low_pb) & neis[4];   // same row, plane below
                forced_bits |= ~((neis[7] >> 1) | low_pa) & neis[7];   // same row, plane above
                uint64_t deadend_bits = ~neis[1];

                // stop if we encounter any forced or deadend nodes
                uint64_t stop_bits = (forced_bits | deadend_bits);
                if(stop_bits)
                {
                    uint64_t stop_pos = (uint64_t)__builtin_clzll(stop_bits);
                    jumpnode_id -= stop_pos;
                    deadend = deadend_bits & (0x8000000000000000 >> stop_pos);
                    break;
                }
                jumpnode_id -= 64;

                // halt if we exceed the jumplimit
                if(bounding_policy_->check_overscan_S(jumpnode_id, node_id))
                {
                    // NB: need to check that the last node in the current window
                    // is free. Otherwise we can return a "jump point" at the edge
                    // of the jumplimit outside of the map
                    if(map_->get_label(jumpnode_id) == 0)
                    {
                        // don't jump over the target
                        goal_dist = node_id - goal_id;
                        if(node_id - jumpnode_id > goal_dist)
                        {
                            jumpnode_id = goal_id;
                            jumpcost = goal_dist;
                            return;
                        }
                        jumpnode_id = warthog::INF32;
                        jumpcost = node_id - jumpnode_id;
                        return;
                    }
                    break;
                }
            }

            // figure out how far we jumped
            num_steps = node_id - jumpnode_id;
            nodes_scanned_ += num_steps;

            // don't jump over the target
            goal_dist = node_id - goal_id;
            if(num_steps > goal_dist)
            {
                jumpnode_id = goal_id;
                jumpcost = goal_dist ;
                return;
            }

            // did we hit a dead-end?
            if(deadend)
            {
                // in this case we want to return the number of steps to
                // the last traversable tile (not to the obstacle)
                // need -1 to fix it.
                num_steps -= (1 && num_steps);
                jumpnode_id = warthog::INF32;
            }

            // return the number of steps to reach the jump point or deadend
            jumpcost = num_steps;
        }


        // create a copy of the grid map which is rotated by 90 degrees clockwise.
        // this version will be used when jumping North or South.
        warthog::voxelmap*
        create_rmap()
        {
            uint32_t mapd = map_->header_depth();
            uint32_t mapw = map_->header_width();
            uint32_t maph = map_->header_height();
            uint32_t rmaph = mapw;
            uint32_t rmapw = maph;
            uint32_t rmapd = mapd;
            warthog::voxelmap* rmap = new warthog::voxelmap(rmapw, rmaph, rmapd);

            for (uint32_t z = 0; z < mapd; z++)
            {
                for(uint32_t x = 0; x < mapw; x++)
                {
                    for(uint32_t y = 0; y < maph; y++)
                    {
                        uint32_t label = map_->get_label(map_->to_padded_id(x, y, z));
                        uint32_t rx = ((rmapw-1) - y);
                        uint32_t ry = x;
                        uint32_t rz = z;
                        uint32_t rid = rmap->to_padded_id(rx, ry, rz);
                        rmap->set_label(rid, label);
                    }
                }
            }

            return rmap;
        }

        // create a copy of the grid map which is rotated by 90 degrees such that the XZ plane is now the bottom of the cube
        // and is then rotated 90 degrees in the new XY plane
        // this version will be used when jumping Down or Up and North or South.
        warthog::voxelmap*
        create_zmap()
        {
            uint32_t mapd = map_->header_depth();
            uint32_t mapw = map_->header_width();
            uint32_t maph = map_->header_height();
            // we swap the map depth and width
            uint32_t zmaph = maph;
            uint32_t zmapw = mapd;
            uint32_t zmapd = mapw;
            warthog::voxelmap* zmap = new warthog::voxelmap(zmapw, zmaph, zmapd);

            for (uint32_t z = 0; z < mapd; z++)
            {
                for(uint32_t x = 0; x < mapw; x++)
                {
                    for(uint32_t y = 0; y < maph; y++)
                    {
                        uint32_t label = map_->get_label(map_->to_padded_id(x, y, z));
                        uint32_t rx = z;
                        uint32_t ry = y;
                        uint32_t rz = x;
                        uint32_t rid = zmap->to_padded_id(rx, ry, rz);
                        zmap->set_label(rid, label);
                    }
                }
            }

            return zmap;
        }

        inline uint32_t
        map_id_to_rmap_id(uint32_t mapid)
        {
            if(mapid == warthog::INF32) { return mapid; }

            uint32_t x, y, z;
            uint32_t rx, ry, rz;
            map_->to_unpadded_xyz(mapid, x, y, z);
            rx = map_->header_height() - y - 1;
            ry = x;
            rz = z;
            return rmap_->to_padded_id(rx, ry, rz);
        }

        inline uint32_t
        rmap_id_to_map_id(uint32_t rmapid)
        {
            if(rmapid == warthog::INF32) { return rmapid; }

            uint32_t x, y, z;
            uint32_t rx, ry, rz;
            rmap_->to_unpadded_xyz(rmapid, rx, ry, rz);
            x = ry;
            y = rmap_->header_width() - rx - 1;
            z = rz;
            return map_->to_padded_id(x, y, z);
        }

        inline uint32_t
        map_id_to_zmap_id(uint32_t mapid)
        {
            if(mapid == warthog::INF32) { return mapid; }

            uint32_t x, y, z;
            uint32_t rx, ry, rz;
            map_->to_unpadded_xyz(mapid, x, y, z);
            rx = z;
            ry = y;
            rz = x;
            return zmap_->to_padded_id(rx, ry, rz);
        }

        inline uint32_t
        zmap_id_to_map_id(uint32_t zmapid)
        {
            if(zmapid == warthog::INF32) { return zmapid; }

            uint32_t x, y, z;
            uint32_t rx, ry, rz;
            zmap_->to_unpadded_xyz(zmapid, rx, ry, rz);
            x = rz;
            y = ry;
            z = rx;
            return map_->to_padded_id(x, y, z);
        }

        warthog::voxelmap* map_;
        warthog::voxelmap* rmap_;
        warthog::voxelmap* zmap_;

        uint32_t nodes_scanned_;

        B* bounding_policy_;
};

}

#endif

