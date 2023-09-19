#ifndef WARTHOG_ONLINE_JUMP_POINT_LOCATOR26C_H
#define WARTHOG_ONLINE_JUMP_POINT_LOCATOR26C_H

// online_jump_point_locator26c.h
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
#include "unbounded_bounding_policy.h"
#include "constant_bounding_policy.h"
#include "adaptive_bounding_policy.h"

#include <boost/multiprecision/cpp_int.hpp>
#include <unordered_map>
#include <limits>

namespace warthog
{

template< class B = warthog::unbounded_bounding_policy >
class online_jump_point_locator26c
{
    public:
        online_jump_point_locator26c(warthog::voxelmap* map,
                B* jumplimit): map_(map), bounding_policy_(jumplimit)
        {
            rmap_ = create_rmap();
            zmap_ = create_zmap();
        }

        ~online_jump_point_locator26c()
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
        jump(warthog::jps3D::direction d, uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt, uint32_t& nodes_scanned)
        {
            // reset nodes scanned
            nodes_scanned_ = 0;
            switch(d)
            {
                case warthog::jps3D::NORTH:
                    jump_north(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::SOUTH:
                    jump_south(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::EAST:
                    jump_east(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::WEST:
                    jump_west(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::NORTHEAST:
                    jump_northeast(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::NORTHWEST:
                    jump_northwest(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::SOUTHEAST:
                    jump_southeast(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::SOUTHWEST:
                    jump_southwest(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::DOWN:
                    jump_down(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::DOWNNORTH:
                    jump_downnorth(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::DOWNSOUTH:
                    jump_downsouth(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::DOWNEAST:
                    jump_downeast(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::DOWNWEST:
                    jump_downwest(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::DOWNNORTHEAST:
                    jump_downnortheast(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::DOWNNORTHWEST:
                    jump_downnorthwest(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::DOWNSOUTHEAST:
                    jump_downsoutheast(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::DOWNSOUTHWEST:
                    jump_downsouthwest(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::UP:
                    jump_up(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::UPNORTH:
                    jump_upnorth(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::UPSOUTH:
                    jump_upsouth(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::UPEAST:
                    jump_upeast(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::UPWEST:
                    jump_upwest(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::UPNORTHEAST:
                    jump_upnortheast(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::UPNORTHWEST:
                    jump_upnorthwest(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::UPSOUTHEAST:
                    jump_upsoutheast(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
                    break;
                case warthog::jps3D::UPSOUTHWEST:
                    jump_upsouthwest(d, node_id, goal_id, jumpnode_id, jumpcost, jlt);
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
        jump_north(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_S());

            node_id = this->map_id_to_rmap_id(node_id);
            goal_id = this->map_id_to_rmap_id(goal_id);
            __jump_north(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, rmap_);
            jumpnode_id = this->rmap_id_to_map_id(jumpnode_id);
        }

        void
        __jump_north(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt, warthog::voxelmap* mymap)
        {
            // jumping north in the original map is the same as jumping
            // east when we use a version of the map rotated 90 degrees.
            __jump_east(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, mymap);
        }

        void
        jump_south(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_S());

            node_id = this->map_id_to_rmap_id(node_id);
            goal_id = this->map_id_to_rmap_id(goal_id);
            __jump_south(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, rmap_);
            jumpnode_id = this->rmap_id_to_map_id(jumpnode_id);
        }

        void
        __jump_south(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt, warthog::voxelmap* mymap)
        {
            // jumping north in the original map is the same as jumping
            // west when we use a version of the map rotated 90 degrees.
            __jump_west(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, mymap);
        }

        void
        jump_east(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_S());

            __jump_east(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, map_);
        }


        void
        __jump_east(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt, warthog::voxelmap* mymap)
        {
            uint64_t neis[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
            bool deadend = false;

            // read tiles from the grid:
            // - along the row of node_id
            // - from the row above node_id
            // - from the row below node_id
            // NB: the jump direction (here, EAST) corresponds to moving from the
            // low bit of the tileset and towards the high bit
            mymap->get_neighbours_64bit(node_id, neis);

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
            // diagonal obstacle checks
            forced_bits |= (~neis[3] << 1) & neis[3];    // row above, plane below
            forced_bits |= (~neis[5] << 1) & neis[5];    // row below, plane below
            forced_bits |= (~neis[6] << 1) & neis[6];    // row above, plane above
            forced_bits |= (~neis[8] << 1) & neis[8];    // row below, plane above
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
                if(mymap->get_label(jumpnode_id) == 0) { jumpnode_id = warthog::INF32; }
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
                uint64_t high_pbra = neis[3] >> 63;
                uint64_t high_pbrb = neis[5] >> 63;
                uint64_t high_para = neis[6] >> 63;
                uint64_t high_parb = neis[8] >> 63;

                // read next 64bit set of tile data
                mymap->get_neighbours_64bit(jumpnode_id, neis);

                // identity forced neighbours and deadend tiles.
                uint64_t
                forced_bits =  ~((neis[0] << 1) | high_ra) & neis[0];    // row above
                forced_bits |= ~((neis[2] << 1) | high_rb) & neis[2];    // row below
                forced_bits |= ~((neis[4] << 1) | high_pb) & neis[4];    // same row, plane below
                forced_bits |= ~((neis[7] << 1) | high_pa) & neis[7];    // same row, plane above
                // diagonal obstacle checks:
                forced_bits |= ~((neis[3] << 1) | high_pbra) & neis[3];  // row above, plane below
                forced_bits |= ~((neis[5] << 1) | high_pbrb) & neis[5];  // row below, pkane below
                forced_bits |= ~((neis[6] << 1) | high_para) & neis[6];  // row above, plane above
                forced_bits |= ~((neis[8] << 1) | high_parb) & neis[8];   // row below, plane above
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
                    if(mymap->get_label(jumpnode_id) == 0)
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
                jumpcost = goal_dist;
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

        // analogous to ::jump_east
        void
        jump_west(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_S());

            __jump_west(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, map_);
        }

        void
        __jump_west(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt, warthog::voxelmap* mymap)
        {
            uint64_t neis[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
            bool deadend = false;

            // read sets of 64 tiles from the grid:
            // NB: the jump direction (here, WEST) corresponds to moving from the
            // high bit of the tileset and towards the low bit
            mymap->get_neighbours_64bit(node_id, neis);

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
            // diagonal obstacle checks
            forced_bits |= (~neis[3] >> 1) & neis[3];    // row above, plane below
            forced_bits |= (~neis[5] >> 1) & neis[5];    // row below, plane below
            forced_bits |= (~neis[6] >> 1) & neis[6];    // row above, plane above
            forced_bits |= (~neis[8] >> 1) & neis[8];    // row below, plane above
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
                jumpcost = num_steps;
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
                if(mymap->get_label(jumpnode_id) == 0) { jumpnode_id = warthog::INF32; }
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
                uint64_t low_pbra = neis[3] << 63;
                uint64_t low_pbrb = neis[5] << 63;
                uint64_t low_para = neis[6] << 63;
                uint64_t low_parb = neis[8] << 63;

                // read next 64 bit set of tile data
                mymap->get_neighbours_64bit(jumpnode_id, neis);

                // identify forced and dead-end nodes
                uint64_t
                forced_bits =  ~((neis[0] >> 1) | low_ra) & neis[0];   // row above
                forced_bits |= ~((neis[2] >> 1) | low_rb) & neis[2];   // row below
                forced_bits |= ~((neis[4] >> 1) | low_pb) & neis[4];   // same row, plane below
                forced_bits |= ~((neis[7] >> 1) | low_pa) & neis[7];   // same row, plane above
                // diagonal obstacle checks:
                forced_bits |= ~((neis[3] >> 1) | low_pbra) & neis[3];   // row above, plane below
                forced_bits |= ~((neis[5] >> 1) | low_pbrb) & neis[5];   // row below, plane below
                forced_bits |= ~((neis[6] >> 1) | low_para) & neis[6];   // row above, plane above
                forced_bits |= ~((neis[8] >> 1) | low_parb) & neis[8];   // row below, plane above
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
                    if(mymap->get_label(jumpnode_id) == 0)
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
                jumpcost = goal_dist;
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
        jump_down(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_S());

            // jumping down in the original map is the same as jumping
            // west when we use the rotated zmap
            node_id = this->map_id_to_zmap_id(node_id);
            goal_id = this->map_id_to_zmap_id(goal_id);
            __jump_down(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, zmap_);
            jumpnode_id = this->zmap_id_to_map_id(jumpnode_id);
        }

        void
        __jump_down(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt, warthog::voxelmap* mymap)
        {
            // jumping down in the original map is the same as jumping
            // east when we use a version of the map rotated
            __jump_west(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, mymap);
        }

        // analogous to ::jump_down
        void
        jump_up(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_S());

            // jumping down in the original map is the same as jumping
            // east when we use the rotated zmap
            node_id = this->map_id_to_zmap_id(node_id);
            goal_id = this->map_id_to_zmap_id(goal_id);
            __jump_up(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, zmap_);
            jumpnode_id = this->zmap_id_to_map_id(jumpnode_id);
        }

        void
        __jump_up(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt, warthog::voxelmap* mymap)
        {
            // jumping up in the original map is the same as jumping
            // west when we use a version of the map rotated
            __jump_east(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, mymap);
        }

        void
        jump_northeast(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 1542) != 1542) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id - mapw + 1;
                rnext_id = rnext_id + rmapw + 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & warthog::lnum_US_forcedNE) == 144115188075855872) {break;}
                if((neis & warthog::lnum_US_forcedN) == 144115188075855872) {break;}
                if((neis & 216172782113783808) == 144115188075855872) {break;}
                if((neis & 1108101562368) == 8589934592)  {break;}
                if((neis & 2207613190144) == 8589934592) {break;}
                if((neis & 12884901888) == 8589934592) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                // uint32_t jp_id1, jp_id2;
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_north(warthog::jps3D::direction::NORTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_east(warthog::jps3D::direction::EAST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_northwest(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();

            // early termination (invalid first step)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 771) != 771) { jumpnode_id = warthog::INF32; jumpcost = 0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id - mapw - 1;
                rnext_id = rnext_id - rmapw + 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & warthog::lnum_US_forcedNW) == 144115188075855872) {break;}
                if((neis & warthog::lnum_US_forcedN) == 144115188075855872) {break;}
                if((neis & 432345564227567616) == 144115188075855872) {break;}
                if((neis & 4406636445696) == 8589934592) {break;}
                if((neis & 2207613190144) == 8589934592) {break;}
                if((neis & 25769803776) == 8589934592) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_north(warthog::jps3D::direction::NORTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_west(warthog::jps3D::direction::WEST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }

            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_southeast(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 394752) != 394752) { jumpnode_id = warthog::INF32; jumpcost = 0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id + mapw + 1;
                rnext_id = rnext_id + rmapw - 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & 144396663052566528) == 144115188075855872) {break;}
                if((neis & 144678138029277184) == 144115188075855872) {break;}
                if((neis & 216172782113783808) == 144115188075855872) {break;}
                if((neis & 8606711808) == 8589934592) {break;}
                if((neis & 8623489024) == 8589934592) {break;}
                if((neis & 12884901888) == 8589934592) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_south(warthog::jps3D::direction::SOUTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_east(warthog::jps3D::direction::EAST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }

            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_southwest(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            boost::multiprecision::uint128_t neis = 0;
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();

            // early termination (first step is invalid)
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 197376) != 197376) { jumpnode_id = warthog::INF32; jumpcost = 0; return; }

            // jump a single step (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id + mapw - 1;
                rnext_id = rnext_id - rmapw - 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & 145241087982698496) == 144115188075855872) {break;}
                if((neis & 144678138029277184) == 144115188075855872) {break;}
                if((neis & 432345564227567616) == 144115188075855872) {break;}
                if((neis & 8657043456) == 8589934592) {break;}
                if((neis & 8623489024) == 8589934592) {break;}
                if((neis & 25769803776) == 8589934592) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_south(warthog::jps3D::direction::SOUTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_west(warthog::jps3D::direction::WEST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_downnorth(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 8623489538) != 8623489538) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw = zmap_->width();

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id - mapw*maph - mapw;
                rnext_id = rnext_id - rmapw*rmaph + 1;
                znext_id = znext_id - zmapw - 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & warthog::lnum_US_forcedDNE) == 1024) {break;}
                if((neis & 288230376151712768) == 1024) {break;}
                if((neis & 263168) == 1024) {break;}
                if((neis & warthog::lnum_US_forcedDNW) == 256) {break;}
                if((neis & 72057594037928192) == 256) {break;}
                if((neis & 65792) == 256) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_north(warthog::jps3D::direction::NORTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_down(warthog::jps3D::direction::DOWN, znext_id, zgoal_id, jp_id2, cost2, jlt, zmap_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_downsouth(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 2207613321728) != 2207613321728) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw = zmap_->width();

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id - mapw*maph + mapw;
                rnext_id = rnext_id - rmapw*rmaph - 1;
                znext_id = znext_id + zmapw - 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & 1125899906843648) == 1024) {break;}
                if((neis & 288230376151712768) == 1024) {break;}
                if((neis & 1028) == 1024) {break;}
                if((neis & 281474976710912) == 256) {break;}
                if((neis & 72057594037928192) == 256) {break;}
                if((neis & 257) == 256) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_south(warthog::jps3D::direction::SOUTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_down(warthog::jps3D::direction::DOWN, znext_id, zgoal_id, jp_id2, cost2, jlt, zmap_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_downeast(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 25769805312) != 25769805312) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw = zmap_->width();
            uint32_t zmaph = zmap_->height();

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id - mapw*maph + 1;
                znext_id = znext_id + zmapw*zmaph - 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & 281474976710658) == 2) {break;}
                if((neis & 562949953421314) == 2) {break;}
                if((neis & 3) == 2) {break;}
                if((neis & warthog::lnum_US_forcedDE) == 131072) {break;}
                if((neis & warthog::lnum_US_forcedU) == 131072) {break;}
                if((neis & 196608) == 131072) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_east(warthog::jps3D::direction::EAST, next_id, goal_id, jp_id1, cost1, jlt, map_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_down(warthog::jps3D::direction::DOWN, znext_id, zgoal_id, jp_id2, cost2, jlt, zmap_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_downwest(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 12884902656) != 12884902656) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw = zmap_->width();
            uint32_t zmaph = zmap_->height();

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id - mapw*maph - 1;
                znext_id = znext_id - zmapw*zmaph - 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & 1125899906842626) == 2) {break;}
                if((neis & 562949953421314) == 2) {break;}
                if((neis & 6) == 2) {break;}
                if((neis & warthog::lnum_US_forcedDW) == 131072) {break;}
                if((neis & warthog::lnum_US_forcedU) == 131072) {break;}
                if((neis & 393216) == 131072) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_west(warthog::jps3D::direction::WEST, next_id, goal_id, jp_id1, cost1, jlt, map_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_down(warthog::jps3D::direction::DOWN, znext_id, zgoal_id, jp_id2, cost2, jlt, zmap_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_upnorth(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 144678138029277698) != 144678138029277698) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw = zmap_->width();

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id + mapw*maph - mapw;
                rnext_id = rnext_id + rmapw*rmaph + 1;
                znext_id = znext_id - zmapw + 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & 4398046512128) == 1024) {break;}
                if((neis & 17179870208) == 1024) {break;}
                if((neis & 263168) == 1024) {break;}
                if((neis & 1099511628032) == 256) {break;}
                if((neis & 4294967552) == 256) {break;}
                if((neis & 65792) == 256) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_north(warthog::jps3D::direction::NORTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_up(warthog::jps3D::direction::UP, znext_id, zgoal_id, jp_id2, cost2, jlt, zmap_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_upsouth(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & warthog::lnum_US_wc) != warthog::lnum_US_wc) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw = zmap_->width();

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id + mapw*maph + mapw;
                rnext_id = rnext_id + rmapw*rmaph - 1;
                znext_id = znext_id + zmapw + 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & 67109888) == 1024) {break;}
                if((neis & 17179870208) == 1024) {break;}
                if((neis & 1028) == 1024) {break;}
                if((neis & 16777472) == 256) {break;}
                if((neis & 4294967552) == 256) {break;}
                if((neis & 257) == 256) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_south(warthog::jps3D::direction::SOUTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_up(warthog::jps3D::direction::UP, znext_id, zgoal_id, jp_id2, cost2, jlt, zmap_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_upeast(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 432345564227569152) != 432345564227569152) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw = zmap_->width();
            uint32_t zmaph = zmap_->height();

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id + mapw*maph + 1;
                znext_id = znext_id + zmapw*zmaph + 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & 16777218) == 2) {break;}
                if((neis & 33554434) == 2) {break;}
                if((neis & 3) == 2) {break;}
                if((neis & 1099511758848) == 131072) {break;}
                if((neis & 2199023386624) == 131072) {break;}
                if((neis & 196608) == 131072) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_east(warthog::jps3D::direction::EAST, next_id, goal_id, jp_id1, cost1, jlt, map_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_up(warthog::jps3D::direction::UP, znext_id, zgoal_id, jp_id2, cost2, jlt, zmap_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_upwest(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_2D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 216172782113784576) != 216172782113784576) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw = zmap_->width();
            uint32_t zmaph = zmap_->height();

            // halt if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_2D(num_steps))
            {
                num_steps++;
                next_id = next_id + mapw*maph - 1;
                znext_id = znext_id - zmapw*zmaph + 1;

                // before searching further, we must identify if the current node
                // has any forced neighbours -- if so, we do not need to recurse
                boost::multiprecision::uint128_t neis = 0;
                map_->get_neighbours(next_id, (uint8_t*)&neis);
                if((neis & 67108866) == 2) {break;}
                if((neis & 33554434) == 2) {break;}
                if((neis & 6) == 2) {break;}
                if((neis & 4398046642176) == 131072) {break;}
                if((neis & 2199023386624) == 131072) {break;}
                if((neis & 393216) == 131072) {break;}

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2;
                warthog::cost_t cost1, cost2;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_west(warthog::jps3D::direction::WEST, next_id, goal_id, jp_id1, cost1, jlt, map_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_up(warthog::jps3D::direction::UP, znext_id, zgoal_id, jp_id2, cost2, jlt, zmap_);
                if(jp_id2 != warthog::INF32) { break; }

                // couldn't move in either straight dir; node_id is an obstacle
                if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_TWO;
        }

        void
        jump_downnortheast(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_3D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 25870468614) != 25870468614) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw = zmap_->width();
            uint32_t zmaph = zmap_->height();

            // halt scan if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_3D(num_steps))
            {
                num_steps++;
                next_id = next_id - mapw*maph - mapw + 1;
                rnext_id = rnext_id - rmapw*rmaph + rmapw + 1;
                znext_id = znext_id + zmapw*zmaph - zmapw - 1;

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
                warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_north(warthog::jps3D::direction::NORTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_east(warthog::jps3D::direction::EAST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_down(warthog::jps3D::direction::DOWN, znext_id, zgoal_id, jp_id3, cost3, jlt, zmap_);
                if(jp_id3 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTHEAST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_northeast(warthog::jps3D::direction::NORTHEAST, next_id, goal_id, jp_id4, cost4, jlt);
                if(jp_id4 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNNORTH, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_downnorth(warthog::jps3D::direction::DOWNNORTH, next_id, goal_id, jp_id5, cost5, jlt);
                if(jp_id5 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNEAST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_downeast(warthog::jps3D::direction::DOWNEAST, next_id, goal_id, jp_id6, cost6, jlt);
                if(jp_id6 != warthog::INF32) { break; }

                // couldn't move in any lessor straight or diagonal; node_id is an obstacle
                if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_THREE;
        }

        void
        jump_downnorthwest(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_3D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 12935234307) != 12935234307) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw = zmap_->width();
            uint32_t zmaph = zmap_->height();

            // halt scan if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_3D(num_steps))
            {
                num_steps++;
                next_id = next_id - mapw*maph - mapw - 1;
                rnext_id = rnext_id - rmapw*rmaph - rmapw + 1;
                znext_id = znext_id - zmapw*zmaph - zmapw - 1;

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
                warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_north(warthog::jps3D::direction::DOWN, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_west(warthog::jps3D::direction::WEST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_down(warthog::jps3D::direction::DOWN, znext_id, zgoal_id, jp_id3, cost3, jlt, zmap_);
                if(jp_id3 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTHWEST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_northwest(warthog::jps3D::direction::NORTHWEST, next_id, goal_id, jp_id4, cost4, jlt);
                if(jp_id4 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNNORTH, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_downnorth(warthog::jps3D::direction::DOWNNORTH, next_id, goal_id, jp_id5, cost5, jlt);
                if(jp_id5 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNWEST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_downwest(warthog::jps3D::direction::DOWNWEST, next_id, goal_id, jp_id6, cost6, jlt);
                if(jp_id6 != warthog::INF32) { break; }

                // couldn't move in any lessor straight or diagonal; node_id is an obstacle
                if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_THREE;
        }

        void
        jump_downsoutheast(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_3D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 6622839965184) != 6622839965184) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw= zmap_->width();
            uint32_t zmaph= zmap_->height();

            // halt scan if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_3D(num_steps))
            {
                num_steps++;
                next_id = next_id - mapw*maph + mapw + 1;
                rnext_id = rnext_id - rmapw*rmaph + rmapw - 1;
                znext_id = znext_id + zmapw*zmaph + zmapw - 1;

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
                warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_south(warthog::jps3D::direction::SOUTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_east(warthog::jps3D::direction::EAST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_down(warthog::jps3D::direction::DOWN, znext_id, zgoal_id, jp_id3, cost3, jlt, zmap_);
                if(jp_id3 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTHEAST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_southeast(warthog::jps3D::direction::SOUTHEAST, next_id, goal_id, jp_id4, cost4, jlt);
                if(jp_id4 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNSOUTH, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_downsouth(warthog::jps3D::direction::DOWNSOUTH, next_id, goal_id, jp_id5, cost5, jlt);
                if(jp_id5 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNEAST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_downeast(warthog::jps3D::direction::DOWNEAST, next_id, goal_id, jp_id6, cost6, jlt);
                if(jp_id6 != warthog::INF32) { break; }

                // couldn't move in any lessor straight or diagonal; node_id is an obstacle
                if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_THREE;
        }

        void
        jump_downsouthwest(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_3D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 3311419982592) != 3311419982592) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw= zmap_->width();
            uint32_t zmaph= zmap_->height();

            // halt scan if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_3D(num_steps))
            {
                num_steps++;
                next_id = next_id - mapw*maph + mapw - 1;
                rnext_id = rnext_id - rmapw*rmaph - rmapw - 1;
                znext_id = znext_id - zmapw*zmaph + zmapw - 1;

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
                warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_south(warthog::jps3D::direction::SOUTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_west(warthog::jps3D::direction::WEST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_down(warthog::jps3D::direction::DOWN, znext_id, zgoal_id, jp_id3, cost3, jlt, zmap_);
                if(jp_id3 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTHWEST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_southwest(warthog::jps3D::direction::SOUTHWEST, next_id, goal_id, jp_id4, cost4, jlt);
                if(jp_id4 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNSOUTH, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_downsouth(warthog::jps3D::direction::DOWNSOUTH, next_id, goal_id, jp_id5, cost5, jlt);
                if(jp_id5 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNWEST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_downwest(warthog::jps3D::direction::DOWNWEST, next_id, goal_id, jp_id6, cost6, jlt);
                if(jp_id6 != warthog::INF32) { break; }

                // couldn't move in any lessor straight or diagonal; node_id is an obstacle
                if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_THREE;
        }

        void
        jump_upnortheast(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_3D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 434034414087833094) != 434034414087833094) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw= zmap_->width();
            uint32_t zmaph= zmap_->height();

            // halt scan if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_3D(num_steps))
            {
                num_steps++;
                next_id = next_id + mapw*maph - mapw + 1;
                rnext_id = rnext_id + rmapw*rmaph + rmapw + 1;
                znext_id = znext_id + zmapw*zmaph - zmapw + 1;

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
                warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_north(warthog::jps3D::direction::NORTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_east(warthog::jps3D::direction::EAST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_up(warthog::jps3D::direction::UP, znext_id, zgoal_id, jp_id3, cost3, jlt, zmap_);
                if(jp_id3 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTHEAST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_northeast(warthog::jps3D::direction::NORTHEAST, next_id, goal_id, jp_id4, cost4, jlt);
                if(jp_id4 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPNORTH, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_upnorth(warthog::jps3D::direction::UPNORTH, next_id, goal_id, jp_id5, cost5, jlt);
                if(jp_id5 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPEAST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_upeast(warthog::jps3D::direction::UPEAST, next_id, goal_id, jp_id6, cost6, jlt);
                if(jp_id6 != warthog::INF32) { break; }

                // couldn't move in any lessor straight or diagonal; node_id is an obstacle
                if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_THREE;
        }

        void
        jump_upnorthwest(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_3D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & 217017207043916547) != 217017207043916547) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw= zmap_->width();
            uint32_t zmaph= zmap_->height();

            // halt scan if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_3D(num_steps))
            {
                num_steps++;
                next_id = next_id + mapw*maph - mapw - 1;
                rnext_id = rnext_id + rmapw*rmaph - rmapw + 1;
                znext_id = znext_id - zmapw*zmaph - zmapw + 1;

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
                warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_north(warthog::jps3D::direction::NORTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_west(warthog::jps3D::direction::WEST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_up(warthog::jps3D::direction::UP, znext_id, zgoal_id, jp_id3, cost3, jlt, zmap_);
                if(jp_id3 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTHWEST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_northwest(warthog::jps3D::direction::NORTHWEST, next_id, goal_id, jp_id4, cost4, jlt);
                if(jp_id4 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPNORTH, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_upnorth(warthog::jps3D::direction::UPNORTH, next_id, goal_id, jp_id5, cost5, jlt);
                if(jp_id5 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPWEST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_upwest(warthog::jps3D::direction::UPWEST, next_id, goal_id, jp_id6, cost6, jlt);
                if(jp_id6 != warthog::INF32) { break; }

                // couldn't move in any lessor straight or diagonal; node_id is an obstacle
                if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_THREE;
        }

        void
        jump_upsoutheast(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_3D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis & warthog::lnum_USE_wc) != warthog::lnum_USE_wc) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw= zmap_->width();
            uint32_t zmaph= zmap_->height();

            // halt scan if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_3D(num_steps))
            {
                num_steps++;
                next_id = next_id + mapw*maph + mapw + 1;
                rnext_id = rnext_id + rmapw*rmaph + rmapw - 1;
                znext_id = znext_id + zmapw*zmaph + zmapw + 1;

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
                warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_south(warthog::jps3D::direction::SOUTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_east(warthog::jps3D::direction::EAST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_up(warthog::jps3D::direction::UP, znext_id, zgoal_id, jp_id3, cost3, jlt, zmap_);
                if(jp_id3 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTHEAST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_southeast(warthog::jps3D::direction::SOUTHEAST, next_id, goal_id, jp_id4, cost4, jlt);
                if(jp_id4 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPSOUTH, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_upsouth(warthog::jps3D::direction::UPSOUTH, next_id, goal_id, jp_id5, cost5, jlt);
                if(jp_id5 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPEAST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_upeast(warthog::jps3D::direction::UPEAST, next_id, goal_id, jp_id6, cost6, jlt);
                if(jp_id6 != warthog::INF32) { break; }

                // couldn't move in any lessor straight or diagonal; node_id is an obstacle
                if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_THREE;
        }

        void
        jump_upsouthwest(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id,
                uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                warthog::jl_tracker jlt)
        {
            uint32_t num_steps = 0;
            // calculate a step bound according to jumplimit policy
            bounding_policy_->update_allowed_steps(d, jlt, &bounding_policy_->get_allowed_steps_3D());

            // first 3 bits of first 3 bytes represent a 3x3 cell of tiles
            // from the grid. next_id at centre. Assume little endian format.
            uint32_t next_id = node_id;
            uint32_t mapw = map_->width();
            uint32_t maph = map_->height();

            // early return if the first diagonal step is invalid
            // (validity of subsequent steps is checked by straight jump functions)
            boost::multiprecision::uint128_t neis = 0;
            map_->get_neighbours(next_id, (uint8_t*)&neis);
            if((neis &warthog::lnum_USW_wc) != warthog::lnum_USW_wc) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

            // jump a single step at a time (no corner cutting)
            uint32_t rnext_id = map_id_to_rmap_id(next_id);
            uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
            uint32_t rmapw = rmap_->width();
            uint32_t rmaph = rmap_->height();
            uint32_t znext_id = map_id_to_zmap_id(next_id);
            uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
            uint32_t zmapw= zmap_->width();
            uint32_t zmaph= zmap_->height();

            // halt scan if we exceed the jumplimit
            while(!bounding_policy_->check_overscan_3D(num_steps))
            {
                num_steps++;
                next_id = next_id + mapw*maph + mapw - 1;
                rnext_id = rnext_id + rmapw*rmaph - rmapw - 1;
                znext_id = znext_id - zmapw*zmaph + zmapw + 1;

                // recurse straight before stepping again diagonally;
                // (ensures we do not miss any optimal turning points)
                uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
                warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_south(warthog::jps3D::direction::SOUTH, rnext_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
                if(jp_id1 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_west(warthog::jps3D::direction::WEST, next_id, goal_id, jp_id2, cost2, jlt, map_);
                if(jp_id2 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, &bounding_policy_->get_allowed_steps_S());
                __jump_up(warthog::jps3D::direction::UP, znext_id, zgoal_id, jp_id3, cost3, jlt, zmap_);
                if(jp_id3 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTHWEST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_southwest(warthog::jps3D::direction::SOUTHWEST, next_id, goal_id, jp_id4, cost4, jlt);
                if(jp_id4 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPSOUTH, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_upsouth(warthog::jps3D::direction::UPSOUTH, next_id, goal_id, jp_id5, cost5, jlt);
                if(jp_id5 != warthog::INF32) { break; }
                bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPWEST, jlt, &bounding_policy_->get_allowed_steps_2D());
                jump_upwest(warthog::jps3D::direction::UPWEST, next_id, goal_id, jp_id6, cost6, jlt);
                if(jp_id6 != warthog::INF32) { break; }

                // couldn't move in any lessor straight or diagonal; node_id is an obstacle
                if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
            }
            nodes_scanned_ += num_steps;
            jumpnode_id = next_id;
            jumpcost = num_steps * warthog::DBL_ROOT_THREE;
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

