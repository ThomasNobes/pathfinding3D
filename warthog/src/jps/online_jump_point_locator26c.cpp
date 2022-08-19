#include "voxelmap.h"
#include "jps3D.h"
#include "online_jump_point_locator26c.h"
#include "helpers.h"

#include <cassert>
#include <climits>
#include <bitset>
#include <cmath>


warthog::online_jump_point_locator26c::online_jump_point_locator26c(warthog::voxelmap* map)
	: map_(map)
{
	rmap_ = create_rmap();
	zmap_ = create_zmap();
	xmap_ = create_xmap();
}

warthog::online_jump_point_locator26c::~online_jump_point_locator26c()
{
	delete rmap_;
	delete zmap_;
    delete xmap_;
}

// create a copy of the grid map which is rotated by 90 degrees clockwise.
// this version will be used when jumping North or South. 
warthog::voxelmap*
warthog::online_jump_point_locator26c::create_rmap()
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
warthog::online_jump_point_locator26c::create_zmap()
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

// create a copy of the grid map which is rotated by 90 degrees such that the XZ plane is now the bottom of the cube
// and is then rotated 90 degrees in the new XY plane
// this version will be used when jumping Down or Up and North or South.
warthog::voxelmap*
warthog::online_jump_point_locator26c::create_xmap()
{
	uint32_t mapd = map_->header_depth();
	uint32_t mapw = map_->header_width();
	uint32_t maph = map_->header_height();
    // we swap the map depth and width
	uint32_t xmaph = maph;
	uint32_t xmapw = mapd;
    uint32_t xmapd = mapw; 
	warthog::voxelmap* xmap = new warthog::voxelmap(xmapw, xmaph, xmapd);

    for (uint32_t z = 0; z < mapd; z++)
    {
        for(uint32_t x = 0; x < mapw; x++) 
        {
            for(uint32_t y = 0; y < maph; y++)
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
warthog::online_jump_point_locator26c::jump(warthog::jps3D::direction d,
        uint32_t node_id, uint32_t goal_id,
        std::vector<uint32_t>& jpoints,
        std::vector<warthog::cost_t>& costs,
        uint32_t* nodes_scanned)
{
    // reset nodes scanned
    nodes_scanned_ = 0;
    // used only inside 3d jumps - set to true arbitrarily
    bool blocked = true;
    // used only inside 3d jumps - set to 0 otherwise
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
			jump_north(current_node_id_, current_rnode_id_, cost_to_nodeid, jpoints, costs, blocked);
			break;
		case warthog::jps3D::SOUTH:
			jump_south(current_node_id_, current_rnode_id_, cost_to_nodeid, jpoints, costs, blocked);
			break;
		case warthog::jps3D::EAST:
			jump_east(current_node_id_, cost_to_nodeid, jpoints, costs, blocked);
			break;
		case warthog::jps3D::WEST:
			jump_west(current_node_id_, cost_to_nodeid, jpoints, costs, blocked);
			break;
        case warthog::jps3D::DOWN:
            jump_down(current_node_id_, current_znode_id_, cost_to_nodeid, jpoints, costs, blocked);
            break;
        case warthog::jps3D::UP:
            jump_up(current_node_id_, current_znode_id_, cost_to_nodeid, jpoints, costs, blocked);
            break;
		case warthog::jps3D::NORTHEAST:
			jump_northeast(current_node_id_, current_rnode_id_, cost_to_nodeid,
                    jpoints, costs, blocked);
			break;
		case warthog::jps3D::NORTHWEST:
			jump_northwest(current_node_id_, current_rnode_id_, cost_to_nodeid,
                    jpoints, costs, blocked);
			break;
		case warthog::jps3D::SOUTHEAST:
			jump_southeast(current_node_id_, current_rnode_id_, cost_to_nodeid,
                    jpoints, costs, blocked);
			break;
		case warthog::jps3D::SOUTHWEST:
			jump_southwest(current_node_id_, current_rnode_id_, cost_to_nodeid,
                    jpoints, costs, blocked);
			break;
        case warthog::jps3D::DOWNNORTH:
            jump_downnorth(current_node_id_, current_rnode_id_,
                    current_znode_id_, cost_to_nodeid, jpoints, costs, blocked);
            break;
        case warthog::jps3D::DOWNSOUTH:
            jump_downsouth(current_node_id_, current_rnode_id_,
                    current_znode_id_, cost_to_nodeid,  jpoints, costs, blocked);
            break;
        case warthog::jps3D::DOWNEAST:
            jump_downeast(current_node_id_, current_znode_id_, cost_to_nodeid,
                      jpoints, costs, blocked);
            break;
        case warthog::jps3D::DOWNWEST:
            jump_downwest(current_node_id_, current_znode_id_, cost_to_nodeid,
                      jpoints, costs, blocked);
            break;
        case warthog::jps3D::UPNORTH:
            jump_upnorth(current_node_id_, current_rnode_id_,
                    current_znode_id_, cost_to_nodeid, jpoints, costs, blocked);
            break;
        case warthog::jps3D::UPSOUTH:
            jump_upsouth(current_node_id_, current_rnode_id_,
                    current_znode_id_, cost_to_nodeid, jpoints, costs, blocked);
            break;
        case warthog::jps3D::UPEAST:
            jump_upeast(current_node_id_, current_znode_id_, cost_to_nodeid,
                      jpoints, costs, blocked);
            break;
        case warthog::jps3D::UPWEST:
            jump_upwest(current_node_id_, current_znode_id_, cost_to_nodeid,
                      jpoints, costs, blocked);
            break;
        case warthog::jps3D::DOWNNORTHEAST:
            jump_downnortheast(jpoints, costs);
            break;
        case warthog::jps3D::DOWNNORTHWEST:
            jump_downnorthwest(jpoints, costs);
            break;
        case warthog::jps3D::DOWNSOUTHEAST:
            jump_downsoutheast(jpoints, costs);
            break;
        case warthog::jps3D::DOWNSOUTHWEST:
            jump_downsouthwest(jpoints, costs);
            break;
        case warthog::jps3D::UPNORTHEAST:
            jump_upnortheast(jpoints, costs);
            break;
        case warthog::jps3D::UPNORTHWEST:
            jump_upnorthwest(jpoints, costs);
            break;
        case warthog::jps3D::UPSOUTHEAST:
            jump_upsoutheast(jpoints, costs);
            break;
        case warthog::jps3D::UPSOUTHWEST:
            jump_upsouthwest(jpoints, costs);
            break;
		default:
			break;
	}
    (*nodes_scanned) = nodes_scanned_;
}

void
warthog::online_jump_point_locator26c::jump_north(
        uint32_t node_id, uint32_t rnode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t rgoal_id = current_rgoal_id_;
	uint32_t jumpnode_id;
    warthog::cost_t jumpcost;

	__jump_north(rnode_id, rgoal_id, jumpnode_id, jumpcost, rmap_);

    if(jumpnode_id != warthog::INF32)
	{
		jumpnode_id = node_id - (uint32_t)(jumpcost) * map_->width();
		jpoints.push_back(jumpnode_id);
		costs.push_back(cost_to_nodeid + jumpcost);
	}
    if(jumpcost == 0) { blocked = false; }
}

void
warthog::online_jump_point_locator26c::__jump_north(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap)
{
	// jumping north in the original map is the same as jumping
	// east when we use a version of the map rotated 90 degrees.
	__jump_east(node_id, goal_id, jumpnode_id, jumpcost, mymap);
}

void
warthog::online_jump_point_locator26c::jump_south(
        uint32_t node_id, uint32_t rnode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t rgoal_id = current_rgoal_id_;
	uint32_t jumpnode_id;
	warthog::cost_t jumpcost;

	__jump_south(rnode_id, rgoal_id, jumpnode_id, jumpcost, rmap_);

	if(jumpnode_id != warthog::INF32)
	{
		jumpnode_id = node_id + (uint32_t)(jumpcost) * map_->width();
		jpoints.push_back(jumpnode_id);
		costs.push_back(cost_to_nodeid + jumpcost);
	}
    if(jumpcost == 0) { blocked = false; }
}

void
warthog::online_jump_point_locator26c::__jump_south(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap)
{
	// jumping north in the original map is the same as jumping
	// west when we use a version of the map rotated 90 degrees.
	__jump_west(node_id, goal_id, jumpnode_id, jumpcost, mymap);
}

void
warthog::online_jump_point_locator26c::jump_east(
        uint32_t node_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t goal_id = current_goal_id_;
	uint32_t jumpnode_id;
	warthog::cost_t jumpcost;

    __jump_east(node_id, goal_id, jumpnode_id, jumpcost, map_);

	if(jumpnode_id != warthog::INF32)
	{
		jpoints.push_back(jumpnode_id);
		costs.push_back(cost_to_nodeid + jumpcost);
	}
    if(jumpcost == 0) { blocked = false; }
}


void
warthog::online_jump_point_locator26c::__jump_east(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap)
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
            jumpcost = goal_dist;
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

// analogous to ::jump_east 
void
warthog::online_jump_point_locator26c::jump_west(
        uint32_t node_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t goal_id = current_goal_id_;
	uint32_t jumpnode_id;
	warthog::cost_t jumpcost;

    __jump_west(node_id, goal_id, jumpnode_id, jumpcost, map_);

	if(jumpnode_id != warthog::INF32)
	{
		jpoints.push_back(jumpnode_id);
		costs.push_back(cost_to_nodeid + jumpcost);
	}
    if(jumpcost == 0) { blocked = false; }
}

void
warthog::online_jump_point_locator26c::__jump_west(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap)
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
warthog::online_jump_point_locator26c::jump_down(
        uint32_t node_id, uint32_t znode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t zgoal_id = current_zgoal_id_;
	uint32_t jumpnode_id;
	warthog::cost_t jumpcost;

    __jump_down(znode_id, zgoal_id, jumpnode_id, jumpcost, zmap_);

	if(jumpnode_id != warthog::INF32)
	{
		jumpnode_id = node_id - (uint32_t)(jumpcost) * map_->width() * map_->height();
		jpoints.push_back(jumpnode_id);
		costs.push_back(cost_to_nodeid + jumpcost);
	}
    if(jumpcost == 0) { blocked = false; }
}

void
warthog::online_jump_point_locator26c::__jump_down(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap)
{
	// jumping down in the original map is the same as jumping
	// east when we use a version of the map rotated
	__jump_west(node_id, goal_id, jumpnode_id, jumpcost, mymap);
}

// analogous to ::jump_down
void
warthog::online_jump_point_locator26c::jump_up(
        uint32_t node_id, uint32_t znode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t zgoal_id = current_zgoal_id_;
	uint32_t jumpnode_id;
	warthog::cost_t jumpcost;

    __jump_up(znode_id, zgoal_id, jumpnode_id, jumpcost, zmap_);

	if(jumpnode_id != warthog::INF32)
	{
		jumpnode_id = node_id + (uint32_t)(jumpcost) * map_->width() * map_->height();
		jpoints.push_back(jumpnode_id);
		costs.push_back(cost_to_nodeid + jumpcost);
	}
    if(jumpcost == 0) { blocked = false; }
}

void
warthog::online_jump_point_locator26c::__jump_up(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap)
{
	// jumping up in the original map is the same as jumping
	// west when we use a version of the map rotated
	__jump_east(node_id, goal_id, jumpnode_id, jumpcost, mymap);
}

void
warthog::online_jump_point_locator26c::jump_northeast(
        uint32_t node_id, uint32_t rnode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
    uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
	uint32_t rgoal_id = current_rgoal_id_;
    uint32_t mapw = map_->width();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 1542) != 1542) { jumpnode_id = warthog::INF32; jumpcost=0; blocked = false; return; }

	while(node_id != warthog::INF32)
	{
		__jump_northeast(
				node_id, rnode_id,
				goal_id, rgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

		if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id - (uint32_t)(jp1_cost) * mapw;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_northeast(
		uint32_t& node_id, uint32_t& rnode_id, 
		uint32_t goal_id, uint32_t rgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t rmapw = rmap_->width();
	uint32_t mapw = map_->width();
	while(true)
	{
		num_steps++;
		node_id = node_id - mapw + 1;
		rnode_id = rnode_id + rmapw + 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & warthog::lnum_US_forcedNE) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & warthog::lnum_US_forcedN) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & 216172782113783808) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & 1108101562368) == 8589934592)  {jp_id3 = node_id; break;}
        if((neis & 2207613190144) == 8589934592) {jp_id3 = node_id; break;}
        if((neis & 12884901888) == 8589934592) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		__jump_north(rnode_id, rgoal_id, jp_id1, cost1, rmap_);
        __jump_east(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
    nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_northwest(
        uint32_t node_id, uint32_t rnode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
    uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
	uint32_t rgoal_id = current_rgoal_id_;
    uint32_t mapw = map_->width();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 771) != 771) { jumpnode_id = warthog::INF32; jumpcost = 0; return; }

	while(node_id != warthog::INF32)
	{
		__jump_northwest(
				node_id, rnode_id,
				goal_id, rgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

		if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id - (uint32_t)(jp1_cost) * mapw;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_northwest(
		uint32_t& node_id, uint32_t& rnode_id, 
		uint32_t goal_id, uint32_t rgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t rmapw = rmap_->width();
	uint32_t mapw = map_->width();
	while(true)
	{
		num_steps++;
		node_id = node_id - mapw - 1;
		rnode_id = rnode_id - rmapw + 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & warthog::lnum_US_forcedNW) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & warthog::lnum_US_forcedN) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & 432345564227567616) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & 4406636445696) == 8589934592) {jp_id3 = node_id; break;}
        if((neis & 2207613190144) == 8589934592) {jp_id3 = node_id; break;}
        if((neis & 25769803776) == 8589934592) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
        __jump_north(rnode_id, rgoal_id, jp_id1, cost1, rmap_);
		__jump_west(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_southeast(
        uint32_t node_id, uint32_t rnode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
	uint32_t rgoal_id = current_rgoal_id_;
    uint32_t mapw = map_->width();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);
	
	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 394752) != 394752) { jumpnode_id = warthog::INF32; jumpcost = 0; return; }

    while(node_id != warthog::INF32)
	{
		__jump_southeast(
				node_id, rnode_id,
				goal_id, rgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

		if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id + (uint32_t)(jp1_cost) * mapw;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_southeast(
		uint32_t& node_id, uint32_t& rnode_id, 
		uint32_t goal_id, uint32_t rgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t rmapw = rmap_->width();
	uint32_t mapw = map_->width();
	while(true)
	{
		num_steps++;
		node_id = node_id + mapw + 1;
		rnode_id = rnode_id + rmapw - 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 144396663052566528) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & 144678138029277184) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & 216172782113783808) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & 8606711808) == 8589934592) {jp_id3 = node_id; break;}
        if((neis & 8623489024) == 8589934592) {jp_id3 = node_id; break;}
        if((neis & 12884901888) == 8589934592) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		__jump_south(rnode_id, rgoal_id, jp_id1, cost1, rmap_);
		__jump_east(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_southwest(
        uint32_t node_id, uint32_t rnode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
	uint32_t rgoal_id = current_rgoal_id_;
    uint32_t mapw = map_->width();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 197376) != 197376) { jumpnode_id = warthog::INF32; jumpcost = 0; return; }

	while(node_id != warthog::INF32)
	{
		__jump_southwest(
				node_id, rnode_id,
				goal_id, rgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

		if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id + (uint32_t)(jp1_cost) * mapw;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_southwest(
		uint32_t& node_id, uint32_t& rnode_id, 
		uint32_t goal_id, uint32_t rgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t rmapw = rmap_->width();
	uint32_t mapw = map_->width();
	while(true)
	{
		num_steps++;
		node_id = node_id + mapw - 1;
		rnode_id = rnode_id - rmapw - 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 145241087982698496) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & 144678138029277184) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & 432345564227567616) == 144115188075855872) {jp_id3 = node_id; break;}
        if((neis & 8657043456) == 8589934592) {jp_id3 = node_id; break;}
        if((neis & 8623489024) == 8589934592) {jp_id3 = node_id; break;}
        if((neis & 25769803776) == 8589934592) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		__jump_south(rnode_id, rgoal_id, jp_id1, cost1, rmap_);
		__jump_west(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_downnorth(
        uint32_t node_id, uint32_t rnode_id, uint32_t znode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
	uint32_t rgoal_id = current_rgoal_id_;
    uint32_t zgoal_id = current_zgoal_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 8623489538) != 8623489538) { jumpnode_id = warthog::INF32; jumpcost=0; blocked = false; return; }

    while(node_id != warthog::INF32)
	{
		__jump_downnorth(
				node_id, rnode_id, znode_id,
				goal_id, rgoal_id, zgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

		if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id - (uint32_t)(jp1_cost) * mapw * maph;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
            jp2_id = node_id - (uint32_t)(jp2_cost) * mapw;
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_downnorth(
		uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
		uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t zmapw = zmap_->width();
	uint32_t rmapw = rmap_->width();
	uint32_t rmaph = rmap_->height();
	uint32_t mapw = map_->width();
	uint32_t maph = map_->height();
	while(true)
	{
		num_steps++;
		node_id = node_id - mapw * maph - mapw;
		rnode_id = rnode_id - rmapw * rmaph + 1;
        znode_id = znode_id - zmapw - 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & warthog::lnum_US_forcedDNE) == 1024) {jp_id3 = node_id; break;}
        if((neis & 288230376151712768) == 1024) {jp_id3 = node_id; break;}
        if((neis & 263168) == 1024) {jp_id3 = node_id; break;}
        if((neis & warthog::lnum_US_forcedDNW) == 256) {jp_id3 = node_id; break;}
        if((neis & 72057594037928192) == 256) {jp_id3 = node_id; break;}
        if((neis & 65792) == 256) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
        __jump_down(znode_id, zgoal_id, jp_id1, cost1, zmap_);
		__jump_north(rnode_id, rgoal_id, jp_id2, cost2, rmap_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_downsouth(
        uint32_t node_id, uint32_t rnode_id, uint32_t znode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
	uint32_t rgoal_id = current_rgoal_id_;
    uint32_t zgoal_id = current_zgoal_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 2207613321728) != 2207613321728) { jumpnode_id = warthog::INF32; jumpcost=0; blocked = false; return; }

	while(node_id != warthog::INF32)
	{
		__jump_downsouth(
				node_id, rnode_id, znode_id,
				goal_id, rgoal_id, zgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

		if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id - (uint32_t)(jp1_cost) * mapw * maph;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
            jp2_id = node_id + (uint32_t)(jp2_cost) * mapw;
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_downsouth(
		uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
		uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t zmapw = zmap_->width();
	uint32_t rmapw = rmap_->width();
	uint32_t rmaph = rmap_->height();
	uint32_t mapw = map_->width();
	uint32_t maph = map_->height();
	while(true)
	{
		num_steps++;
        node_id = node_id - mapw * maph + mapw;
		rnode_id = rnode_id - rmapw * rmaph - 1;
        znode_id = znode_id + zmapw - 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 1125899906843648) == 1024) {jp_id3 = node_id; break;}
        if((neis & 288230376151712768) == 1024) {jp_id3 = node_id; break;}
        if((neis & 1028) == 1024) {jp_id3 = node_id; break;}
        if((neis & 281474976710912) == 256) {jp_id3 = node_id; break;}
        if((neis & 72057594037928192) == 256) {jp_id3 = node_id; break;}
        if((neis & 257) == 256) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
        __jump_down(znode_id, zgoal_id, jp_id1, cost1, zmap_);
		__jump_south(rnode_id, rgoal_id, jp_id2, cost2, rmap_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_downeast(
        uint32_t node_id, uint32_t znode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
    uint32_t zgoal_id = current_zgoal_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 25769805312) != 25769805312) { jumpnode_id = warthog::INF32; jumpcost=0; blocked = false; return; }

	while(node_id != warthog::INF32)
	{
		__jump_downeast(
				node_id, znode_id,
				goal_id, zgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

		if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id - (uint32_t)(jp1_cost) * mapw * maph;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_downeast(
		uint32_t& node_id, uint32_t& znode_id,
		uint32_t goal_id, uint32_t zgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t zmapw = zmap_->width();
	uint32_t zmaph = zmap_->height();
	uint32_t mapw = map_->width();
	uint32_t maph = map_->height();
	while(true)
	{
		num_steps++;
		node_id = node_id - mapw * maph + 1;
        znode_id = znode_id + zmapw * zmaph - 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 281474976710658) == 2) {jp_id3 = node_id; break;}
        if((neis & 562949953421314) == 2) {jp_id3 = node_id; break;}
        if((neis & 3) == 2) {jp_id3 = node_id; break;}
        if((neis & warthog::lnum_US_forcedDE) == 131072) {jp_id3 = node_id; break;}
        if((neis & warthog::lnum_US_forcedU) == 131072) {jp_id3 = node_id; break;}
        if((neis & 196608) == 131072) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
        __jump_down(znode_id, zgoal_id, jp_id1, cost1, zmap_);
		__jump_east(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_downwest(
        uint32_t node_id, uint32_t znode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
    uint32_t zgoal_id = current_zgoal_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 12884902656) != 12884902656) { jumpnode_id = warthog::INF32; jumpcost=0; blocked = false; return; }

	while(node_id != warthog::INF32)
	{
		__jump_downwest(
				node_id, znode_id,
				goal_id, zgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

		if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id - (uint32_t)(jp1_cost) * mapw * maph;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_downwest(
		uint32_t& node_id, uint32_t& znode_id,
		uint32_t goal_id, uint32_t zgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t zmapw = zmap_->width();
	uint32_t zmaph = zmap_->height();
	uint32_t mapw = map_->width();
	uint32_t maph = map_->height();
	while(true)
	{
		num_steps++;
        node_id = node_id - mapw * maph - 1;
        znode_id = znode_id - zmapw * zmaph - 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 1125899906842626) == 2) {jp_id3 = node_id; break;}
        if((neis & 562949953421314) == 2) {jp_id3 = node_id; break;}
        if((neis & 6) == 2) {jp_id3 = node_id; break;}
        if((neis & warthog::lnum_US_forcedDW) == 131072) {jp_id3 = node_id; break;}
        if((neis & warthog::lnum_US_forcedU) == 131072) {jp_id3 = node_id; break;}
        if((neis & 393216) == 131072) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
        __jump_down(znode_id, zgoal_id, jp_id1, cost1, zmap_);
		__jump_west(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_upnorth(
        uint32_t node_id, uint32_t rnode_id, uint32_t znode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
	uint32_t rgoal_id = current_rgoal_id_;
    uint32_t zgoal_id = current_zgoal_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 144678138029277698) != 144678138029277698) { jumpnode_id = warthog::INF32; jumpcost=0; blocked = false; return; }

	while(node_id != warthog::INF32)
	{
		__jump_upnorth(
				node_id, rnode_id, znode_id,
				goal_id, rgoal_id, zgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

		if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id + (uint32_t)(jp1_cost) * mapw * maph;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
            jp2_id = node_id - (uint32_t)(jp2_cost) * mapw;
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_upnorth(
		uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
		uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t zmapw = zmap_->width();
	uint32_t rmapw = rmap_->width();
	uint32_t rmaph = rmap_->height();
	uint32_t mapw = map_->width();
	uint32_t maph = map_->height();
	while(true)
	{
		num_steps++;
		node_id = node_id + mapw * maph - mapw;
		rnode_id = rnode_id + rmapw * rmaph + 1;
        znode_id = znode_id - zmapw + 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 4398046512128) == 1024) {jp_id3 = node_id; break;}
        if((neis & 17179870208) == 1024) {jp_id3 = node_id; break;}
        if((neis & 263168) == 1024) {jp_id3 = node_id; break;}
        if((neis & 1099511628032) == 256) {jp_id3 = node_id; break;}
        if((neis & 4294967552) == 256) {jp_id3 = node_id; break;}
        if((neis & 65792) == 256) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
        __jump_up(znode_id, zgoal_id, jp_id1, cost1, zmap_);
		__jump_north(rnode_id, rgoal_id, jp_id2, cost2, rmap_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_upsouth(
        uint32_t node_id, uint32_t rnode_id, uint32_t znode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
	uint32_t rgoal_id = current_rgoal_id_;
    uint32_t zgoal_id = current_zgoal_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & warthog::lnum_US) != warthog::lnum_US) { jumpnode_id = warthog::INF32; jumpcost=0; blocked = false; return; }

    // if(node_id == 52749872) {std::cout << "Jumping US from A': (752, 296, 135)\n";}
	while(node_id != warthog::INF32)
	{
		__jump_upsouth(
				node_id, rnode_id, znode_id,
				goal_id, rgoal_id, zgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

        // if(node_id == 53130992) {std::cout << "Have stepped once to B: (752, 297, 136)\n";}
        // std::cout << "have stepped US\n";
        if(jp3_id != warthog::INF32)
        {
            // if(node_id == 53130992) {std::cout << "Generating forced B: (752, 297, 136)\n";}
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id + (uint32_t)(jp1_cost) * mapw * maph;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
            // if(jp1_id == 3511152) {std::cout << "Generating U: (752, 297, 137)\n";}
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
            // if(node_id == 3511152) {std::cout << "Generating S: (752, 297, 137)\n";}
            jp2_id = node_id + (uint32_t)(jp2_cost) * mapw;
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_upsouth(
		uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
		uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t zmapw = zmap_->width();
	uint32_t rmapw = rmap_->width();
	uint32_t rmaph = rmap_->height();
	uint32_t mapw = map_->width();
	uint32_t maph = map_->height();
	while(true)
	{
		num_steps++;
		node_id = node_id + mapw * maph + mapw;
		rnode_id = rnode_id + rmapw * rmaph - 1;
        znode_id = znode_id + zmapw + 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 67109888) == 1024) {jp_id3 = node_id; break;}
        if((neis & 17179870208) == 1024) {jp_id3 = node_id; break;}
        if((neis & 1028) == 1024) {jp_id3 = node_id; break;}
        if((neis & 16777472) == 256) {jp_id3 = node_id; break;}
        if((neis & 4294967552) == 256) {jp_id3 = node_id; break;}
        if((neis & 257) == 256) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
        __jump_up(znode_id, zgoal_id, jp_id1, cost1, zmap_);
		__jump_south(rnode_id, rgoal_id, jp_id2, cost2, rmap_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_upeast(
        uint32_t node_id, uint32_t znode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
    uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
    uint32_t zgoal_id = current_zgoal_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 432345564227569152) != 432345564227569152) { jumpnode_id = warthog::INF32; jumpcost=0; blocked = false; return; }

	while(node_id != warthog::INF32)
	{
		__jump_upeast(
				node_id, znode_id,
				goal_id, zgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

		if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id + (uint32_t)(jp1_cost) * mapw * maph;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_upeast(
		uint32_t& node_id, uint32_t& znode_id,
		uint32_t goal_id, uint32_t zgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t zmapw = zmap_->width();
	uint32_t zmaph = zmap_->height();
	uint32_t mapw = map_->width();
	uint32_t maph = map_->height();
	while(true)
	{
		num_steps++;
		node_id = node_id + mapw * maph + 1;
        znode_id = znode_id + zmapw * zmaph + 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 16777218) == 2) {jp_id3 = node_id; break;}
        if((neis & 33554434) == 2) {jp_id3 = node_id; break;}
        if((neis & 3) == 2) {jp_id3 = node_id; break;}
        if((neis & 1099511758848) == 131072) {jp_id3 = node_id; break;}
        if((neis & 2199023386624) == 131072) {jp_id3 = node_id; break;}
        if((neis & 196608) == 131072) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
        __jump_up(znode_id, zgoal_id, jp_id1, cost1, zmap_);
		__jump_east(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_upwest(
        uint32_t node_id, uint32_t znode_id,
        warthog::cost_t cost_to_nodeid,
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs,
        bool& blocked)
{
    uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = 0;
    jp3_id = warthog::INF32;

    uint32_t goal_id = current_goal_id_;
    uint32_t zgoal_id = current_zgoal_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 216172782113784576) != 216172782113784576) { jumpnode_id = warthog::INF32; jumpcost=0; blocked = false; return; }

	while(node_id != warthog::INF32)
	{
		__jump_upwest(
				node_id, znode_id,
				goal_id, zgoal_id,
				jumpnode_id, jumpcost, jp1_id, jp1_cost, 
				jp2_id, jp2_cost, jp3_id);

		if(jp3_id != warthog::INF32)
        {
            jpoints.push_back(jp3_id);
            costs.push_back(cost_to_nodeid + jumpcost);
            break;
        }

		if(jp1_id != warthog::INF32)
		{
			jp1_id = node_id + (uint32_t)(jp1_cost) * mapw * maph;
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
			if(jp2_cost == 0) { break; } // no corner cutting
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
			if(jp1_cost == 0) { break; } // no corner cutting
		}

        node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::online_jump_point_locator26c::__jump_upwest(
		uint32_t& node_id, uint32_t& znode_id,
		uint32_t goal_id, uint32_t zgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp_id3)
{
    uint32_t num_steps = 0;

    // jump a single step at a time (no corner cutting)
	uint32_t zmapw = zmap_->width();
	uint32_t zmaph = zmap_->height();
	uint32_t mapw = map_->width();
	uint32_t maph = map_->height();
	while(true)
	{
		num_steps++;
		node_id = node_id + mapw * maph - 1;
        znode_id = znode_id - zmapw * zmaph + 1;

        // before searching further, we must identify if the current node 
        // has any forced neighbours -- if so, we do not need to recurse
        boost::multiprecision::uint128_t neis = 0;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 67108866) == 2) {jp_id3 = node_id; break;}
        if((neis & 33554434) == 2) {jp_id3 = node_id; break;}
        if((neis & 6) == 2) {jp_id3 = node_id; break;}
        if((neis & 4398046642176) == 131072) {jp_id3 = node_id; break;}
        if((neis & 2199023386624) == 131072) {jp_id3 = node_id; break;}
        if((neis & 393216) == 131072) {jp_id3 = node_id; break;}

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
        __jump_up(znode_id, zgoal_id, jp_id1, cost1, zmap_);
		__jump_west(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in a straight dir; next step is an obstacle
        if(!((uint64_t)cost1 && (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	nodes_scanned_ += num_steps;
	jumpnode_id = node_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c::jump_downnortheast(
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
    uint32_t jumpnode_id = 0;
	warthog::cost_t jumpcost, cost_to_nodeid;
	jumpcost = cost_to_nodeid = 0;
    bool block1, block2, block3, block4, block5, block6;

	uint32_t node_id = current_node_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t znode_id = current_znode_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();
    uint32_t zmapw = zmap_->width();
    uint32_t zmaph = zmap_->height();
    uint32_t rmapw = rmap_->width();
    uint32_t rmaph = rmap_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 25870468614) != 25870468614) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

    uint32_t num_steps = 0;
	while(node_id != warthog::INF32)
	{
        num_steps++;
        cost_to_nodeid += warthog::DBL_ROOT_THREE;
        node_id = node_id - mapw * maph - mapw + 1;
        rnode_id = rnode_id - rmapw * rmaph + rmapw + 1;
        znode_id = znode_id + zmapw * zmaph - zmapw - 1;

        // recurse in 6 canonical directions before stepping again;
        // (ensures we do not miss any optimal turning points)
        block1 = block2 = block3 = block4 = block5 = block6 = true;
        jump_north(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block1);
        jump_east(node_id, cost_to_nodeid, jpoints, costs, block2);
        jump_down(node_id, znode_id, cost_to_nodeid, jpoints, costs, block3);
        jump_northeast(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block4);
        jump_downnorth(node_id, rnode_id, znode_id, cost_to_nodeid, jpoints, costs, block5);
        jump_downeast(node_id, znode_id, cost_to_nodeid, jpoints, costs, block6);

        // couldn't move in any lessor straight or diagonal; node_id is an obstacle
        if(!(block1 && block2 && block3 && block4 && block5 && block6))
        {
            node_id = warthog::INF32;
        }
	}
    nodes_scanned_ += num_steps;
}

void
warthog::online_jump_point_locator26c::jump_downnorthwest(
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
    uint32_t jumpnode_id = 0;
	warthog::cost_t jumpcost, cost_to_nodeid;
	jumpcost = cost_to_nodeid = 0;
    bool block1, block2, block3, block4, block5, block6;

	uint32_t node_id = current_node_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t znode_id = current_znode_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();
    uint32_t zmapw = zmap_->width();
    uint32_t zmaph = zmap_->height();
    uint32_t rmapw = rmap_->width();
    uint32_t rmaph = rmap_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

    // early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 12935234307) != 12935234307) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

    uint32_t num_steps = 0;
    while(node_id != warthog::INF32)
	{
        num_steps++;
        cost_to_nodeid += warthog::DBL_ROOT_THREE;
		node_id = node_id - mapw * maph - mapw - 1;
        rnode_id = rnode_id - rmapw * rmaph - rmapw + 1;
        znode_id = znode_id - zmapw * zmaph - zmapw - 1;

        // recurse in 6 canonical directions before stepping again;
        // (ensures we do not miss any optimal turning points)
        block1 = block2 = block3 = block4 = block5 = block6 = true;
        jump_north(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block1);
        jump_west(node_id, cost_to_nodeid, jpoints, costs, block2);
        jump_down(node_id, znode_id, cost_to_nodeid, jpoints, costs, block3);
        jump_northwest(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block4);
        jump_downnorth(node_id, rnode_id, znode_id, cost_to_nodeid, jpoints, costs, block5);
        jump_downwest(node_id, znode_id, cost_to_nodeid, jpoints, costs, block6);

        // couldn't move in any lessor straight or diagonal; node_id is an obstacle
        if(!(block1 && block2 && block3 && block4 && block5 && block6))
        {
            node_id = warthog::INF32;
        }
	}
    nodes_scanned_ += num_steps;
}

void
warthog::online_jump_point_locator26c::jump_downsoutheast(
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
    uint32_t jumpnode_id = 0;
	warthog::cost_t jumpcost, cost_to_nodeid;
	jumpcost = cost_to_nodeid = 0;
    bool block1, block2, block3, block4, block5, block6;

	uint32_t node_id = current_node_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t znode_id = current_znode_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();
    uint32_t zmapw = zmap_->width();
    uint32_t zmaph = zmap_->height();
    uint32_t rmapw = rmap_->width();
    uint32_t rmaph = rmap_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

    // early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 6622839965184) != 6622839965184) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

    uint32_t num_steps = 0;
    while(node_id != warthog::INF32)
	{
        num_steps++;
        cost_to_nodeid += warthog::DBL_ROOT_THREE;
		node_id = node_id - mapw * maph + mapw + 1;
        rnode_id = rnode_id - rmapw * rmaph + rmapw - 1;
        znode_id = znode_id + zmapw * zmaph + zmapw - 1;

        // recurse in 6 canonical directions before stepping again;
        // (ensures we do not miss any optimal turning points)
        block1 = block2 = block3 = block4 = block5 = block6 = true;
        jump_south(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block1);
        jump_east(node_id, cost_to_nodeid, jpoints, costs, block2);
        jump_down(node_id, znode_id, cost_to_nodeid, jpoints, costs, block3);
        jump_southeast(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block4);
        jump_downsouth(node_id, rnode_id, znode_id, cost_to_nodeid, jpoints, costs, block5);
        jump_downeast(node_id, znode_id, cost_to_nodeid, jpoints, costs, block6);

        // couldn't move in any lessor straight or diagonal; node_id is an obstacle
        if(!(block1 && block2 && block3 && block4 && block5 && block6))
        {
            node_id = warthog::INF32;
        }
	}
    nodes_scanned_ += num_steps;         
}

void
warthog::online_jump_point_locator26c::jump_downsouthwest(
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
    uint32_t jumpnode_id = 0;
	warthog::cost_t jumpcost, cost_to_nodeid;
	jumpcost = cost_to_nodeid = 0;
    bool block1, block2, block3, block4, block5, block6;

	uint32_t node_id = current_node_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t znode_id = current_znode_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();
    uint32_t zmapw = zmap_->width();
    uint32_t zmaph = zmap_->height();
    uint32_t rmapw = rmap_->width();
    uint32_t rmaph = rmap_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

    // early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 3311419982592) != 3311419982592) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

    uint32_t num_steps = 0;
    while(node_id != warthog::INF32)
	{
        num_steps++;
        cost_to_nodeid += warthog::DBL_ROOT_THREE;
		node_id = node_id - mapw * maph + mapw - 1;
        rnode_id = rnode_id - rmapw * rmaph - rmapw - 1;
        znode_id = znode_id - zmapw * zmaph + zmapw - 1;

        // recurse in 6 canonical directions before stepping again;
        // (ensures we do not miss any optimal turning points)
        block1 = block2 = block3 = block4 = block5 = block6 = true;
        jump_south(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block1);
        jump_west(node_id, cost_to_nodeid, jpoints, costs, block2);
        jump_down(node_id, znode_id, cost_to_nodeid, jpoints, costs, block3);
        jump_southwest(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block4);
        jump_downsouth(node_id, rnode_id, znode_id, cost_to_nodeid, jpoints, costs, block5);
        jump_downwest(node_id, znode_id, cost_to_nodeid, jpoints, costs, block6);

        // couldn't move in any lessor straight or diagonal; node_id is an obstacle
        if(!(block1 && block2 && block3 && block4 && block5 && block6))
        {
            node_id = warthog::INF32;
        }
	}
    nodes_scanned_ += num_steps;
}

void
warthog::online_jump_point_locator26c::jump_upnortheast(
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
    uint32_t jumpnode_id = 0;
	warthog::cost_t jumpcost, cost_to_nodeid;
	jumpcost = cost_to_nodeid = 0;
    bool block1, block2, block3, block4, block5, block6;

	uint32_t node_id = current_node_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t znode_id = current_znode_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();
    uint32_t zmapw = zmap_->width();
    uint32_t zmaph = zmap_->height();
    uint32_t rmapw = rmap_->width();
    uint32_t rmaph = rmap_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

    // early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 434034414087833094) != 434034414087833094) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

    uint32_t num_steps = 0;
    while(node_id != warthog::INF32)
	{
        num_steps++;
        cost_to_nodeid += warthog::DBL_ROOT_THREE;
		node_id = node_id + mapw * maph - mapw + 1;
        rnode_id = rnode_id + rmapw * rmaph + rmapw + 1;
        znode_id = znode_id + zmapw * zmaph - zmapw + 1;

        // recurse in 6 canonical directions before stepping again;
        // (ensures we do not miss any optimal turning points)
        block1 = block2 = block3 = block4 = block5 = block6 = true;
        jump_north(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block1);
        jump_east(node_id, cost_to_nodeid, jpoints, costs, block2);
        jump_up(node_id, znode_id, cost_to_nodeid, jpoints, costs, block3);
        jump_northeast(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block4);
        jump_upnorth(node_id, rnode_id, znode_id, cost_to_nodeid, jpoints, costs, block5);
        jump_upeast(node_id, znode_id, cost_to_nodeid, jpoints, costs, block6);

        // couldn't move in any lessor straight or diagonal; node_id is an obstacle
        if(!(block1 && block2 && block3 && block4 && block5 && block6))
        {
            node_id = warthog::INF32;
        }
	}
    nodes_scanned_ += num_steps;      
}

void
warthog::online_jump_point_locator26c::jump_upnorthwest(
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
    uint32_t jumpnode_id = 0;
	warthog::cost_t jumpcost, cost_to_nodeid;
	jumpcost = cost_to_nodeid = 0;
    bool block1, block2, block3, block4, block5, block6;

	uint32_t node_id = current_node_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t znode_id = current_znode_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();
    uint32_t zmapw = zmap_->width();
    uint32_t zmaph = zmap_->height();
    uint32_t rmapw = rmap_->width();
    uint32_t rmaph = rmap_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

    // early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & 217017207043916547) != 217017207043916547) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

    uint32_t num_steps = 0;
    while(node_id != warthog::INF32)
	{
        num_steps++;
        cost_to_nodeid += warthog::DBL_ROOT_THREE;
		node_id = node_id + mapw * maph - mapw - 1;
        rnode_id = rnode_id + rmapw * rmaph - rmapw + 1;
        znode_id = znode_id - zmapw * zmaph - zmapw + 1;

        // recurse in 6 canonical directions before stepping again;
        // (ensures we do not miss any optimal turning points)
        block1 = block2 = block3 = block4 = block5 = block6 = true;
        jump_north(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block1);
        jump_west(node_id, cost_to_nodeid, jpoints, costs, block2);
        jump_up(node_id, znode_id, cost_to_nodeid, jpoints, costs, block3);
        jump_northwest(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block4);
        jump_upnorth(node_id, rnode_id, znode_id, cost_to_nodeid, jpoints, costs, block5);
        jump_upwest(node_id, znode_id, cost_to_nodeid, jpoints, costs, block6);

        // couldn't move in any lessor straight or diagonal; node_id is an obstacle
        if(!(block1 && block2 && block3 && block4 && block5 && block6))
        {
            node_id = warthog::INF32;
        }
	}
    nodes_scanned_ += num_steps;                   
}

void
warthog::online_jump_point_locator26c::jump_upsoutheast(
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
    uint32_t jumpnode_id = 0;
	warthog::cost_t jumpcost, cost_to_nodeid;
	jumpcost = cost_to_nodeid = 0;
    bool block1, block2, block3, block4, block5, block6;

	uint32_t node_id = current_node_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t znode_id = current_znode_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();
    uint32_t zmapw = zmap_->width();
    uint32_t zmaph = zmap_->height();
    uint32_t rmapw = rmap_->width();
    uint32_t rmaph = rmap_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

    // early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis & warthog::lnum_USE) != warthog::lnum_USE) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

    uint32_t num_steps = 0;
    while(node_id != warthog::INF32)
	{
        num_steps++;
        cost_to_nodeid += warthog::DBL_ROOT_THREE;
		node_id = node_id + mapw * maph + mapw + 1;
        rnode_id = rnode_id + rmapw * rmaph + rmapw - 1;
        znode_id = znode_id + zmapw * zmaph + zmapw + 1; 

        // recurse in 6 canonical directions before stepping again;
        // (ensures we do not miss any optimal turning points)
        block1 = block2 = block3 = block4 = block5 = block6 = true;
        jump_south(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block1);
        jump_east(node_id, cost_to_nodeid, jpoints, costs, block2);
        jump_up(node_id, znode_id, cost_to_nodeid, jpoints, costs, block3);
        jump_southeast(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block4);
        jump_upsouth(node_id, rnode_id, znode_id, cost_to_nodeid, jpoints, costs, block5);
        jump_upeast(node_id, znode_id, cost_to_nodeid, jpoints, costs, block6);

        // couldn't move in any lessor straight or diagonal; node_id is an obstacle
        if(!(block1 && block2 && block3 && block4 && block5 && block6))
        {
            node_id = warthog::INF32;
        }
	}
    nodes_scanned_ += num_steps;                    
}

void
warthog::online_jump_point_locator26c::jump_upsouthwest(
        std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
    uint32_t jumpnode_id = 0;
	warthog::cost_t jumpcost, cost_to_nodeid;
	jumpcost = cost_to_nodeid = 0;
    bool block1, block2, block3, block4, block5, block6;

	uint32_t node_id = current_node_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t znode_id = current_znode_id_;
    uint32_t mapw = map_->width();
    uint32_t maph = map_->height();
    uint32_t zmapw = zmap_->width();
    uint32_t zmaph = zmap_->height();
    uint32_t rmapw = rmap_->width();
    uint32_t rmaph = rmap_->height();

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. node_id at centre. Assume little endian format.
    boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(node_id, (uint8_t*)&neis);

    // early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	if((neis &warthog::lnum_USW) != warthog::lnum_USW) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

    uint32_t num_steps = 0;
    while(node_id != warthog::INF32)
	{
        num_steps++;
        cost_to_nodeid += warthog::DBL_ROOT_THREE;
		node_id = node_id + mapw * maph + mapw - 1;
        rnode_id = rnode_id + rmapw * rmaph - rmapw - 1;
        znode_id = znode_id - zmapw * zmaph + zmapw + 1;

        // recurse in 6 canonical directions before stepping again;
        // (ensures we do not miss any optimal turning points)
        block1 = block2 = block3 = block4 = block5 = block6 = true;
        jump_south(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block1);
        jump_west(node_id, cost_to_nodeid, jpoints, costs, block2);
        jump_up(node_id, znode_id, cost_to_nodeid, jpoints, costs, block3);
        jump_southwest(node_id, rnode_id, cost_to_nodeid, jpoints, costs, block4);
        jump_upsouth(node_id, rnode_id, znode_id, cost_to_nodeid, jpoints, costs, block5);
        jump_upwest(node_id, znode_id, cost_to_nodeid, jpoints, costs, block6);

        // couldn't move in any lessor straight or diagonal; node_id is an obstacle
        if(!(block1 && block2 && block3 && block4 && block5 && block6))
        {
            node_id = warthog::INF32;
        }
	}
    nodes_scanned_ += num_steps;                     
}
