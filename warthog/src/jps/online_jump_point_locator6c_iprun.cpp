#include "voxelmap.h"
#include "jps3D.h"
#include "online_jump_point_locator6c_iprun.h"
#include "helpers.h"

#include <cassert>
#include <climits>
#include <bitset>
#include <cmath>


warthog::online_jump_point_locator6c_iprun::online_jump_point_locator6c_iprun(warthog::voxelmap* map)
	: map_(map)
{
	rmap_ = create_rmap();
	zmap_ = create_zmap();
	xmap_ = create_xmap();
}

warthog::online_jump_point_locator6c_iprun::~online_jump_point_locator6c_iprun()
{
	delete rmap_;
	delete zmap_;
    delete xmap_;
}

// create a copy of the grid map which is rotated by 90 degrees clockwise.
// this version will be used when jumping North or South. 
warthog::voxelmap*
warthog::online_jump_point_locator6c_iprun::create_rmap()
{
	uint32_t maph = map_->header_depth();
	uint32_t mapwx = map_->header_width();
	uint32_t mapwy = map_->header_height();
	uint32_t rmapwy = mapwx;
	uint32_t rmapwx = mapwy;
    uint32_t rmaph = maph;
	warthog::voxelmap* rmap = new warthog::voxelmap(rmapwx, rmapwy, rmaph);

    for (uint32_t z = 0; z < maph; z++)
    {
        for(uint32_t x = 0; x < mapwx; x++) 
        {
            for(uint32_t y = 0; y < mapwy; y++)
            {
                uint32_t label = map_->get_label(map_->to_padded_id(x, y, z));
                uint32_t rx = ((rmapwx-1) - y);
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
warthog::online_jump_point_locator6c_iprun::create_zmap()
{
	uint32_t maph = map_->header_depth();
	uint32_t mapwx = map_->header_width();
	uint32_t mapwy = map_->header_height();
    // we swap the map depth and width
	uint32_t zmapwy = mapwy;
	uint32_t zmapwx = maph;
    uint32_t zmaph = mapwx; 
	warthog::voxelmap* zmap = new warthog::voxelmap(zmapwx, zmapwy, zmaph);

    for (uint32_t z = 0; z < maph; z++)
    {
        for(uint32_t x = 0; x < mapwx; x++) 
        {
            for(uint32_t y = 0; y < mapwy; y++)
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

// create a copy of the grid map which is rotated by 90 degrees such that the XZ plane is now the bottom of the cube
// and is then rotated 90 degrees in the new XY plane
// this version will be used when jumping Down or Up and North or South.
warthog::voxelmap*
warthog::online_jump_point_locator6c_iprun::create_xmap()
{
	uint32_t maph = map_->header_depth();
	uint32_t mapwx = map_->header_width();
	uint32_t mapwy = map_->header_height();
    // we swap the map depth and width
	uint32_t xmapwy = mapwy;
	uint32_t xmapwx = maph;
    uint32_t xmaph = mapwx; 
	warthog::voxelmap* xmap = new warthog::voxelmap(xmapwx, xmapwy, xmaph);

    for (uint32_t z = 0; z < maph; z++)
    {
        for(uint32_t x = 0; x < mapwx; x++) 
        {
            for(uint32_t y = 0; y < mapwy; y++)
            {
                uint32_t label = map_->get_label(map_->to_padded_id(x, y, z));
                uint32_t rx = x;
                uint32_t ry = z;
                uint32_t rz = y;
                uint32_t rid = xmap->to_padded_id(rx, ry, rz);
                xmap->set_label(rid, label);
            }
        }
    }
	
	return xmap;
}

// Finds a jump point successor of node (x, y, z) in Direction d.
// Also given is the location of the goal node (goalx, goaly, goalz) for a particular
// search instance. If encountered, the goal node is always returned as a 
// jump point successor.
//
// @return: the id of a jump point successor or warthog::INF32 if no jp exists.
void
warthog::online_jump_point_locator6c_iprun::jump(warthog::jps3D::direction d,
        uint32_t node_id, uint32_t goal_id,
        std::vector<uint32_t>& jpoints,
        std::vector<warthog::cost_t>& costs,
        uint32_t* nodes_scanned)
{
    // reset nodes scanned
    nodes_scanned_ = 0;
    // used only inside Up/Down jumps - set to 0 otherwise
    warthog::cost_t cost_to_nodeid = 0;

    // cache node and goal ids so we don't need to convert all the time
	if(goal_id != current_goal_id_)
	{
		current_goal_id_ = goal_id;
		current_rgoal_id_ = map_id_to_rmap_id(goal_id);
		current_zgoal_id_ = map_id_to_zmap_id(goal_id);
		current_xgoal_id_ = map_id_to_xmap_id(goal_id);
	}

	if(node_id != current_node_id_)
	{
		current_node_id_ = node_id;
		current_rnode_id_ = map_id_to_rmap_id(node_id);
		current_znode_id_ = map_id_to_zmap_id(node_id);
		current_xnode_id_ = map_id_to_xmap_id(node_id);
	}
    
	switch(d)
	{
		case warthog::jps3D::NORTH:
			jump_north(current_node_id_, current_rnode_id_, cost_to_nodeid, jpoints, costs);
			break;
		case warthog::jps3D::SOUTH:
			jump_south(current_node_id_, current_rnode_id_, cost_to_nodeid, jpoints, costs);
			break;
		case warthog::jps3D::EAST:
			jump_east(current_node_id_, cost_to_nodeid, jpoints, costs);
			break;
		case warthog::jps3D::WEST:
			jump_west(current_node_id_, cost_to_nodeid, jpoints, costs);
			break;
        case warthog::jps3D::DOWN:
            jump_down(jpoints, costs);
            break;
        case warthog::jps3D::UP:
            jump_up(jpoints, costs);
            break;
		default:
			break;
	}
    (*nodes_scanned) = nodes_scanned_;
}

void
warthog::online_jump_point_locator6c_iprun::jump_north(
        uint32_t node_id, uint32_t rnode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints, 
        std::vector<warthog::cost_t>& costs)
{
    uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

	uint32_t goal_id = current_goal_id_;

    while(node_id != warthog::INF32)
	{
		__jump_north(
				node_id, goal_id,
				jumpnode_id, jumpcost, 
                jp1_id, jp1_cost, 
				jp2_id, jp2_cost,
                jp3_id);
        
        if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
		}
		node_id = jumpnode_id;
        cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator6c_iprun::__jump_north(
		uint32_t& node_id, uint32_t goal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
    uint32_t mapw = map_->width();
    while(true)
    {
        num_steps++;
        node_id -= mapw;

        // verify the next location is traversable
		if(!map_->get_label(node_id))
        { node_id = jp_id1 = jp_id2 = jp_id3 = warthog::INF32; break; }

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 2207613190144) == 8589934592) { jp_id3 = node_id; break; } // D forced
        if((neis & warthog::lnum_US_forcedN) == 144115188075855872) { jp_id3 = node_id; break; } // U forced

        // recurse E/W before stepping again N/S;
		// (ensures we do not miss any optimal turning points)
        __jump_east(node_id, goal_id, jp_id1, cost1);
        __jump_west(node_id, goal_id, jp_id2, cost2);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }
    }
    jumpnode_id = node_id;
    jumpcost = num_steps;
}

void
warthog::online_jump_point_locator6c_iprun::jump_south(
        uint32_t node_id, uint32_t rnode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints, 
        std::vector<warthog::cost_t>& costs)
{	
    uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

	uint32_t goal_id = current_goal_id_;

    while(node_id != warthog::INF32)
	{
		__jump_south(
				node_id, goal_id,
				jumpnode_id, jumpcost, 
                jp1_id, jp1_cost, 
				jp2_id, jp2_cost,
                jp3_id);

        if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
		}
		node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator6c_iprun::__jump_south(
		uint32_t& node_id, uint32_t goal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
    uint32_t mapw = map_->width();
    while(true)
    {
        num_steps++;
        node_id += mapw;

        // verify the next location is traversable
		if(!map_->get_label(node_id))
        { node_id = jp_id1 = jp_id2 = jp_id3 = warthog::INF32; break; }

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 8623489024) == 8589934592) { jp_id3 = node_id; break; } // D forced
        if((neis & 144678138029277184) == 144115188075855872) { jp_id3 = node_id; break; } // U forced

        // recurse E/W before stepping again N/S;
		// (ensures we do not miss any optimal turning points)
        __jump_east(node_id, goal_id, jp_id1, cost1);
        __jump_west(node_id, goal_id, jp_id2, cost2);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }
    }
    jumpnode_id = node_id;
    jumpcost = num_steps;
}

void
warthog::online_jump_point_locator6c_iprun::jump_east(
        uint32_t node_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints, 
        std::vector<warthog::cost_t>& costs)
{
    uint32_t goal_id = current_goal_id_;
	uint32_t jumpnode_id;
	warthog::cost_t jumpcost;

    __jump_east(node_id, goal_id, jumpnode_id, jumpcost);

	if(jumpnode_id != warthog::INF32)
	{
		jpoints.push_back(jumpnode_id);
		costs.push_back(cost_to_nodeid + jumpcost);
	}
}

void
warthog::online_jump_point_locator6c_iprun::__jump_east(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost)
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

    // keep jumping. the procedure below is implemented
    // similarly to the above. but now the stride is a 
    // fixed 64bit and the jumps are word-aligned.
    jumpnode_id = node_id + 64 - bit_offset;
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
    }

    // figure out how far we jumped 
	uint32_t num_steps = jumpnode_id - node_id;
    nodes_scanned_ += num_steps;

    // don't jump over the target
	uint32_t goal_dist = goal_id - node_id;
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
warthog::online_jump_point_locator6c_iprun::jump_west(
        uint32_t node_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints, 
        std::vector<warthog::cost_t>& costs)
{
    uint32_t goal_id = current_goal_id_;
	uint32_t jumpnode_id;
	warthog::cost_t jumpcost;

    __jump_west(node_id, goal_id, jumpnode_id, jumpcost);

	if(jumpnode_id != warthog::INF32)
	{
		jpoints.push_back(jumpnode_id);
		costs.push_back(cost_to_nodeid + jumpcost);
	}
}

void
warthog::online_jump_point_locator6c_iprun::__jump_west(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost)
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

	// keep jumping. the procedure below is implemented
    // similarly to the above. but now the stride is a 
    // fixed 64bit and the jumps are word-aligned.
    jumpnode_id = node_id - (bit_offset+1);
	while(true)
	{
        // forced neighbours might occur across 
        // 64bit boundaries. To check for these we keep the
        // low-byte of the previous set of neighbours
        uint64_t low_ra = neis[0] << 63;
        uint64_t low_rb = neis[2] << 63;
        uint64_t low_pb = neis[4] >> 63;
        uint64_t low_pa = neis[7] >> 63;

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
	}

    // figure out how far we jumped 
	uint32_t num_steps = node_id - jumpnode_id;
    nodes_scanned_ += num_steps;

    // don't jump over the target
	uint32_t goal_dist = node_id - goal_id;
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
warthog::online_jump_point_locator6c_iprun::jump_up(
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
	warthog::cost_t jumpcost, cost_to_nodeid;
	jumpcost = cost_to_nodeid = 0;

	uint32_t node_id = current_node_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t mapw = map_->width();
	uint32_t maph = map_->height();
	uint32_t rmapw = rmap_->width();
	uint32_t rmaph = rmap_->height();

    uint32_t num_steps = 0;
    while(node_id != warthog::INF32)
	{
        num_steps++;
        cost_to_nodeid++;
        node_id = node_id + mapw * maph;
        rnode_id = rnode_id + rmapw * rmaph;

        // verify the next location is traversable
		if(!map_->get_label(node_id))
        { node_id = warthog::INF32; break; }
        
        // recurse in 4 canonical directions before stepping again;
        // (ensures we do not miss any optimal turning points)
        jump_east(node_id, cost_to_nodeid, jpoints, costs);
        jump_west(node_id, cost_to_nodeid, jpoints, costs);
        jump_north(node_id, rnode_id, cost_to_nodeid, jpoints, costs);
        jump_south(node_id, rnode_id, cost_to_nodeid, jpoints, costs);
	}
}

void
warthog::online_jump_point_locator6c_iprun::jump_down(
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
	warthog::cost_t jumpcost, cost_to_nodeid;
	jumpcost = cost_to_nodeid = 0;

	uint32_t node_id = current_node_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t mapw = map_->width();
	uint32_t maph = map_->height();
	uint32_t rmapw = rmap_->width();
	uint32_t rmaph = rmap_->height();

    uint32_t num_steps = 0;
    while(node_id != warthog::INF32)
	{
        num_steps++;
        cost_to_nodeid++;
        node_id = node_id - mapw * maph;
        rnode_id = rnode_id - rmapw * rmaph;

        // verify the next location is traversable
		if(!map_->get_label(node_id))
        { node_id = warthog::INF32; break; }
        
        // recurse in 4 canonical directions before stepping again;
        // (ensures we do not miss any optimal turning points)
        jump_east(node_id, cost_to_nodeid, jpoints, costs);
        jump_west(node_id, cost_to_nodeid, jpoints, costs);
        jump_north(node_id, rnode_id, cost_to_nodeid, jpoints, costs);
        jump_south(node_id, rnode_id, cost_to_nodeid, jpoints, costs);
	}
}
