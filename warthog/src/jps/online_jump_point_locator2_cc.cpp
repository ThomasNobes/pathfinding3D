#include "gridmap.h"
#include "jps.h"
#include "online_jump_point_locator2_cc.h"

#include <cassert>
#include <climits>

warthog::jps::online_jump_point_locator2_cc::online_jump_point_locator2_cc(
        warthog::gridmap* map) : map_(map)//, jumplimit_(UINT32_MAX)
{
	rmap_ = create_rmap();
	current_node_id_ = current_rnode_id_ = warthog::INF32;
	current_goal_id_ = current_rgoal_id_ = warthog::INF32;
}

warthog::jps::online_jump_point_locator2_cc::~online_jump_point_locator2_cc()
{
	delete rmap_;
}

// create a copy of the grid map which is rotated by 90 degrees clockwise.
// this version will be used when jumping North or South. 
warthog::gridmap*
warthog::jps::online_jump_point_locator2_cc::create_rmap()
{
	uint32_t maph = map_->header_height();
	uint32_t mapw = map_->header_width();
	uint32_t rmaph = mapw;
	uint32_t rmapw = maph;
	warthog::gridmap* rmap = new warthog::gridmap(rmaph, rmapw);

	for(uint32_t x = 0; x < mapw; x++) 
	{
		for(uint32_t y = 0; y < maph; y++)
		{
			uint32_t label = map_->get_label(map_->to_padded_id(x, y));
			uint32_t rx = ((rmapw-1) - y);
			uint32_t ry = x;
			uint32_t rid = rmap->to_padded_id(rx, ry);
			rmap->set_label(rid, label);
		}
	}
	return rmap;
}


// Finds a jump point successor of node (x, y) in Direction d.
// Also given is the location of the goal node (goalx, goaly) for a particular
// search instance. If encountered, the goal node is always returned as a 
// jump point successor.
//
// @return: the id of a jump point successor or warthog::INF if no jp exists.
void
warthog::jps::online_jump_point_locator2_cc::jump(warthog::jps::direction d,
	   	uint32_t node_id, uint32_t goal_id, 
		std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
    __jump_east_fp = &warthog::jps::online_jump_point_locator2_cc::__jump_east;
    __jump_west_fp = &warthog::jps::online_jump_point_locator2_cc::__jump_west;

	// cache node and goal ids so we don't need to convert all the time
	if(goal_id != current_goal_id_)
	{
		current_goal_id_ = goal_id;
		current_rgoal_id_ = map_id_to_rmap_id(goal_id);
	}

	if(node_id != current_node_id_)
	{
		current_node_id_ = node_id;
		current_rnode_id_ = map_id_to_rmap_id(node_id);
	}

	switch(d)
	{
		case warthog::jps::NORTH:
			jump_north(jpoints, costs);
			break;
		case warthog::jps::SOUTH:
			jump_south(jpoints, costs);
			break;
		case warthog::jps::EAST:
			jump_east(jpoints, costs);
			break;
		case warthog::jps::WEST:
			jump_west(jpoints, costs);
			break;
		case warthog::jps::NORTHEAST:
			jump_northeast(jpoints, costs);
			break;
		case warthog::jps::NORTHWEST:
			jump_northwest(jpoints, costs);
			break;
		case warthog::jps::SOUTHEAST:
			jump_southeast(jpoints, costs);
			break;
		case warthog::jps::SOUTHWEST:
			jump_southwest(jpoints, costs);
			break;
		default:
			break;
	}
}

// Similar to ::jump. The main difference is that, when jumping, the parent
// is assumed to be reversed; i.e. in the opposite direction to the jump 
// direction (usually the parent and the jump direction are the same)
//
// @return: the id of a jump point successor or warthog::INF if no jp exists.
void
warthog::jps::online_jump_point_locator2_cc::rjump(warthog::jps::direction d,
	   	uint32_t node_id, uint32_t goal_id, 
		std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
    __jump_east_fp = &warthog::jps::online_jump_point_locator2_cc::__rjump_east;
    __jump_west_fp = &warthog::jps::online_jump_point_locator2_cc::__rjump_west;

	// cache node and goal ids so we don't need to convert all the time
	if(goal_id != current_goal_id_)
	{
		current_goal_id_ = goal_id;
		current_rgoal_id_ = map_id_to_rmap_id(goal_id);
	}

	if(node_id != current_node_id_)
	{
		current_node_id_ = node_id;
		current_rnode_id_ = map_id_to_rmap_id(node_id);
	}

	switch(d)
	{
		case warthog::jps::NORTH:
			jump_north(jpoints, costs);
			break;
		case warthog::jps::SOUTH:
			jump_south(jpoints, costs);
			break;
		case warthog::jps::EAST:
			jump_east(jpoints, costs);
			break;
		case warthog::jps::WEST:
			jump_west(jpoints, costs);
			break;
		case warthog::jps::NORTHEAST:
			jump_northeast(jpoints, costs);
			break;
		case warthog::jps::NORTHWEST:
			jump_northwest(jpoints, costs);
			break;
		case warthog::jps::SOUTHEAST:
			jump_southeast(jpoints, costs);
			break;
		case warthog::jps::SOUTHWEST:
			jump_southwest(jpoints, costs);
			break;
		default:
			break;
	}
}

void
warthog::jps::online_jump_point_locator2_cc::jump_north(
		std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
	uint32_t rnode_id = current_rnode_id_;
	uint32_t rgoal_id = current_rgoal_id_;
	uint32_t jumpnode_id;
	warthog::cost_t jumpcost;

	__jump_north(rnode_id, rgoal_id, jumpnode_id, jumpcost, rmap_);

	if(jumpnode_id != warthog::INF32)
	{
		jumpnode_id = current_node_id_ - (uint32_t)(jumpcost) * map_->width();
		jpoints.push_back(jumpnode_id);
		costs.push_back(jumpcost);
	}
}

void
warthog::jps::online_jump_point_locator2_cc::__jump_north(uint32_t node_id, 
		uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
		warthog::gridmap* mymap)
{
	// jumping north in the original map is the same as jumping
	// east when we use a version of the map rotated 90 degrees.
	(this->*(__jump_east_fp))(node_id, goal_id, jumpnode_id, jumpcost, mymap);
}

void
warthog::jps::online_jump_point_locator2_cc::jump_south(
		std::vector<uint32_t>& jpoints, 
		std::vector<warthog::cost_t>& costs)
{
	uint32_t rnode_id = current_rnode_id_;
	uint32_t rgoal_id = current_rgoal_id_;
	uint32_t jumpnode_id;
	warthog::cost_t jumpcost;

	__jump_south(rnode_id, rgoal_id, jumpnode_id, jumpcost, rmap_);

	if(jumpnode_id != warthog::INF32)
	{
		jumpnode_id = current_node_id_ + (uint32_t)(jumpcost ) * map_->width();
		jpoints.push_back(jumpnode_id);
		costs.push_back(jumpcost);
	}
}

void
warthog::jps::online_jump_point_locator2_cc::__jump_south(uint32_t node_id, 
		uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
		warthog::gridmap* mymap)
{
	// jumping north in the original map is the same as jumping
	// west when we use a version of the map rotated 90 degrees.
	(this->*(__jump_west_fp))(node_id, goal_id, jumpnode_id, jumpcost, mymap);
}

void
warthog::jps::online_jump_point_locator2_cc::jump_east(
		std::vector<uint32_t>& jpoints, 
		std::vector<warthog::cost_t>& costs)
{
	uint32_t node_id = current_node_id_;
	uint32_t goal_id = current_goal_id_;
	uint32_t jumpnode_id;
	warthog::cost_t jumpcost;

	(this->*(__jump_east_fp))(node_id, goal_id, jumpnode_id, jumpcost, map_);

	if(jumpnode_id != warthog::INF32)
	{
		jpoints.push_back(jumpnode_id);
		costs.push_back(jumpcost);
	}
}


void
warthog::jps::online_jump_point_locator2_cc::__jump_east(uint32_t node_id, 
		uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		warthog::gridmap* mymap)
{
	uint32_t neis[3] = {0, 0, 0};
	bool deadend = false;
    bool first_call = true;

	jumpnode_id = node_id;
	while(true)
	{
		// read in tiles from 3 adjacent rows. the curent node 
		// is in the low byte of the middle row
		mymap->get_neighbours_32bit(jumpnode_id, neis);

		// identify forced neighbours and deadend tiles. 
		// forced neighbours are found in the top or bottom row. they 
		// can be identified as a non-obstacle tile that follows
		// immediately  after an obstacle tile. A dead-end tile is
		// an obstacle found  on the middle row; 
		uint32_t 
		forced_bits = (~neis[0]) & (neis[0] >> 1); // adjusted >> 1 for both to allow corner-cutting
		forced_bits |= (~neis[2]) & (neis[2] >> 1); // adjusted >> 1 for both to allow corner-cutting
		if(first_call) { forced_bits &= ~1; }
        uint32_t 
		deadend_bits = ~neis[1];

		// stop if we found any forced or dead-end tiles
		int stop_bits = (int)(forced_bits | deadend_bits);
		if(stop_bits)
		{
			int stop_pos = __builtin_ffs(stop_bits)-1; // returns idx+1
			jumpnode_id += (uint32_t)stop_pos; 
			deadend = deadend_bits & (1 << stop_pos);
			break;
		}

		// jump to the last position in the cache. we do not jump past the end
		// in case the last tile from the row above or below is an obstacle.
		// Such a tile, followed by a non-obstacle tile, would yield a forced 
		// neighbour that we don't want to miss.
		jumpnode_id += 31;
        first_call = false;
	}

	uint32_t num_steps = jumpnode_id - node_id;
	uint32_t goal_dist = goal_id - node_id;
	if(num_steps > goal_dist)
	{
		jumpnode_id = goal_id;
		jumpcost = goal_dist ;
		return;
	}

	if(deadend)
	{
		// number of steps to reach the deadend tile is not
		// correct here since we just inverted neis[1] and then
		// looked for the first set bit. need -1 to fix it.
		num_steps -= (1 && num_steps);
		jumpnode_id = warthog::INF32;
	}
	jumpcost = num_steps ;
	
}

void
warthog::jps::online_jump_point_locator2_cc::__rjump_east(uint32_t node_id, 
		uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		warthog::gridmap* mymap)
{
    uint32_t neis[3] = {0, 0, 0};
	bool deadend = false;
    bool first_call = true;

	jumpnode_id = node_id;
	while(true)
	{
		// read in tiles from 3 adjacent rows. the curent node 
		// is in the low byte of the middle row
		mymap->get_neighbours_32bit(jumpnode_id, neis);

		// identify forced neighbours and deadend tiles. 
		// forced neighbours are found in the top or bottom row. they 
		// can be identified as a non-obstacle tile that follows
		// immediately  after an obstacle tile. A dead-end tile is
		// an obstacle found  on the middle row; 
		uint32_t 
		forced_bits =  (~neis[0]) & (neis[0] << 1); // adjusted << 1 for both to allow corner-cutting
		forced_bits |= (~neis[2]) & (neis[2] << 1); // adjusted << 1 for both to allow corner-cutting
        if(first_call) { forced_bits &= ~1; }
		uint32_t 
		deadend_bits = ~neis[1];

        // hacky: yields false positives without this
        deadend_bits = deadend_bits >> 1;

		// stop if we found any forced or dead-end tiles
		int stop_bits = (int)(forced_bits | deadend_bits);
		if(stop_bits)
		{
			int stop_pos = __builtin_ffs(stop_bits)-1; // returns idx+1
			jumpnode_id += (uint32_t)stop_pos; 
			deadend = deadend_bits & (1 << stop_pos);
			break;
		}

		// jump to the last position in the cache. we do not jump past the end
		// in case the last tile from the row above or below is an obstacle.
		// Such a tile, followed by a non-obstacle tile, would yield a forced 
		// neighbour that we don't want to miss.
		jumpnode_id += 31;
	}

	uint32_t num_steps = jumpnode_id - node_id;
	uint32_t goal_dist = goal_id - node_id;
	if(num_steps > goal_dist)
	{
		jumpnode_id = goal_id;
		jumpcost = goal_dist ;
		return;
	}

	if(deadend)
	{
		// number of steps to reach the deadend tile is not
		// correct here since we just inverted neis[1] and then
		// looked for the first set bit. need -1 to fix it.
		num_steps -= (1 && num_steps);
        //num_steps++; // fix sideeffect of previous hacky fix
		jumpnode_id = warthog::INF32;
	}
	jumpcost = num_steps ;
	
}

// analogous to ::jump_east 
void
warthog::jps::online_jump_point_locator2_cc::jump_west(
		std::vector<uint32_t>& jpoints, 
		std::vector<warthog::cost_t>& costs)
{
	uint32_t node_id = current_node_id_;
	uint32_t goal_id = current_goal_id_;
	uint32_t jumpnode_id;
	warthog::cost_t jumpcost;

	(this->*(__jump_west_fp))(node_id, goal_id, jumpnode_id, jumpcost, map_);

	if(jumpnode_id != warthog::INF32)
	{
		jpoints.push_back(jumpnode_id);
		costs.push_back(jumpcost);
	}
}

void
warthog::jps::online_jump_point_locator2_cc::__jump_west(uint32_t node_id, 
		uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		warthog::gridmap* mymap)
{
	bool deadend = false;
    bool first_call = true;
	uint32_t neis[3] = {0, 0, 0};

	jumpnode_id = node_id;
	while(true)
	{
		// cache 32 tiles from three adjacent rows.
		// current tile is in the high byte of the middle row
		mymap->get_neighbours_upper_32bit(jumpnode_id, neis);

		// identify forced and dead-end nodes
		uint32_t 
		forced_bits = (~neis[0]) & (neis[0] << 1); // adjusted << 1 for both to allow corner-cutting
		forced_bits |= (~neis[2]) & (neis[2] << 1); // adjusted << 1 for both to allow corner-cutting
		if(first_call) { forced_bits &= ~0x80000000; }
        uint32_t 
		deadend_bits = ~neis[1];

		// stop if we encounter any forced or deadend nodes
		uint32_t stop_bits = (forced_bits | deadend_bits);
		if(stop_bits)
		{
			uint32_t stop_pos = (uint32_t)__builtin_clz(stop_bits);
			jumpnode_id -= stop_pos;
			deadend = deadend_bits & (0x80000000 >> stop_pos);
			break;
		}
		// jump to the end of cache. jumping +32 involves checking
		// for forced neis between adjacent sets of contiguous tiles
		jumpnode_id -= 31;
        first_call = false;
	}

	uint32_t num_steps = node_id - jumpnode_id;
	uint32_t goal_dist = node_id - goal_id;
	if(num_steps > goal_dist)
	{
		jumpnode_id = goal_id;
		jumpcost = goal_dist ;
 		return;
	}

	if(deadend)
	{
		// number of steps to reach the deadend tile is not
		// correct here since we just inverted neis[1] and then
		// counted leading zeroes. need -1 to fix it.
		num_steps -= (1 && num_steps);
		jumpnode_id = warthog::INF32;
	}
	jumpcost = num_steps ;
}

void
warthog::jps::online_jump_point_locator2_cc::__rjump_west(uint32_t node_id, 
		uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		warthog::gridmap* mymap)
{
	bool deadend = false;
    bool first_call = true;
	uint32_t neis[3] = {0, 0, 0};

	jumpnode_id = node_id;
	while(true)
	{
		// cache 32 tiles from three adjacent rows.
		// current tile is in the high byte of the middle row
		mymap->get_neighbours_upper_32bit(jumpnode_id, neis);

		// identify forced and dead-end nodes
		uint32_t 
		forced_bits = (~neis[0]) & (neis[0] >> 1); // adjusted >> 1 for both to allow corner-cutting
		forced_bits |= (~neis[2]) & (neis[2] >> 1); // adjusted >> 1 for both to allow corner-cutting
		if(first_call) { forced_bits &= ~0x80000000; }
        uint32_t 
		deadend_bits = ~neis[1];

        // hacky: need this to avoid false positives
        deadend_bits = deadend_bits << 1; 

		// stop if we encounter any forced or deadend nodes
		uint32_t stop_bits = (forced_bits | deadend_bits);
		if(stop_bits)
		{
			uint32_t stop_pos = (uint32_t)__builtin_clz(stop_bits);
			jumpnode_id -= stop_pos;
			deadend = deadend_bits & (0x80000000 >> stop_pos);
			break;
		}
		// jump to the end of cache. jumping +32 involves checking
		// for forced neis between adjacent sets of contiguous tiles
		jumpnode_id -= 31;
	}

	uint32_t num_steps = node_id - jumpnode_id;
	uint32_t goal_dist = node_id - goal_id;
	if(num_steps > goal_dist)
	{
		jumpnode_id = goal_id;
		jumpcost = goal_dist ;
 		return;
	}

	if(deadend)
	{
		// number of steps to reach the deadend tile is not
		// correct here since we just inverted neis[1] and then
		// counted leading zeroes. need -1 to fix it.
		num_steps -= (1 && num_steps);
        //num_steps++;  // fix sideeffect of hacky fix
		jumpnode_id = warthog::INF32;
	}
	jumpcost = num_steps ;
}

void
warthog::jps::online_jump_point_locator2_cc::jump_northeast(
		std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost, cost_to_nodeid;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = cost_to_nodeid = 0;
    jp3_id = warthog::INF32;

	uint32_t node_id = current_node_id_;
	uint32_t goal_id = current_goal_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t rgoal_id = current_rgoal_id_;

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
			jp1_id = node_id - (uint32_t)(jp1_cost ) * map_->width();
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
		}
        
        if((jp1_cost == 0) && (jp2_cost == 0)) { break; }
		node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::jps::online_jump_point_locator2_cc::__jump_northeast(
		uint32_t& node_id, uint32_t& rnode_id, 
		uint32_t goal_id, uint32_t rgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
		uint32_t& jp_id1, warthog::cost_t& cost1,
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp3_id)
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

        // before searching further, we identify any forced neighbours 
        // -- if so, we must stop here (forced nei trumps int. pruning) 
        uint32_t neis;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 259) == 2) { jp3_id = node_id; break; } // W blocked, N & NW free
        if((neis & 394240) == 263168) { jp3_id = node_id; break; } // S blocked, SE & E free

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		__jump_north(rnode_id, rgoal_id, jp_id1, cost1, rmap_);
		(this->*(__jump_east_fp))(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in both straight dir; next step is an obstacle
		if(!((uint64_t)cost1 || (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}

	}
	jumpnode_id = node_id;
	jumpcost = num_steps*warthog::DBL_ROOT_TWO;
}

void
warthog::jps::online_jump_point_locator2_cc::jump_northwest(
		std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost, cost_to_nodeid;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = cost_to_nodeid = 0;
    jp3_id = warthog::INF32;

	uint32_t node_id = current_node_id_;
	uint32_t goal_id = current_goal_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t rgoal_id = current_rgoal_id_;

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
			jp1_id = node_id - (uint32_t)(jp1_cost ) * map_->width();
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
		}
        
        if((jp1_cost == 0) && (jp2_cost == 0)) { break; }
		node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::jps::online_jump_point_locator2_cc::__jump_northwest(
		uint32_t& node_id, uint32_t& rnode_id, 
		uint32_t goal_id, uint32_t rgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
		uint32_t& jp_id1, warthog::cost_t& cost1, 
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp3_id)

{
	uint32_t num_steps = 0;

	// jump a single step at a time (no corner cutting)
	uint32_t rmapw = rmap_->width();
	uint32_t mapw = map_->width();
	while(true)
	{
		num_steps++;
		node_id = node_id - mapw - 1;
		rnode_id = rnode_id - (rmapw - 1);

        // before searching further, we identify any forced neighbours 
        // -- if so, we must stop here (forced nei trumps int. pruning) 
        uint32_t neis;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 1030) == 6) { jp3_id = node_id; break; } // E blocked, N & NE free
        if((neis & 196864) == 65792) { jp3_id = node_id; break; } // S blocked, W & SW free

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		__jump_north(rnode_id, rgoal_id, jp_id1, cost1, rmap_);
		(this->*(__jump_west_fp))(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in both straight dir; next step is an obstacle
		if(!((uint64_t)cost1 || (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32;
		   	break; 
		}
	}
	jumpnode_id = node_id;
	jumpcost = num_steps*warthog::DBL_ROOT_TWO;
}

void
warthog::jps::online_jump_point_locator2_cc::jump_southeast(
		std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost, cost_to_nodeid;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = cost_to_nodeid = 0;
    jp3_id = warthog::INF32;

	uint32_t node_id = current_node_id_;
	uint32_t goal_id = current_goal_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t rgoal_id = current_rgoal_id_;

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
			jp1_id = node_id + (uint32_t)(jp1_cost ) * map_->width();
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
		}
        
        if((jp1_cost == 0) && (jp2_cost == 0)) { break; }
		node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::jps::online_jump_point_locator2_cc::__jump_southeast(
		uint32_t& node_id, uint32_t& rnode_id, 
		uint32_t goal_id, uint32_t rgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
		uint32_t& jp_id1, warthog::cost_t& cost1, 
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp3_id)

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

        // before searching further, we identify any forced neighbours 
        // -- if so, we must stop here (forced nei trumps int. pruning) 
        uint32_t neis;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 1030) == 1028) { jp3_id = node_id; break; } // N blocked, NE & E free
        if((neis & 196864) == 196608) { jp3_id = node_id; break; } // W blocked, S & SW free

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		__jump_south(rnode_id, rgoal_id, jp_id1, cost1, rmap_);
		(this->*(__jump_east_fp))(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in both straight dir; next step is an obstacle
		if(!((uint64_t)cost1 || (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32; 
			break; 
		}
	}
	jumpnode_id = node_id;
	jumpcost = num_steps*warthog::DBL_ROOT_TWO;
}

void
warthog::jps::online_jump_point_locator2_cc::jump_southwest(
		std::vector<uint32_t>& jpoints,
		std::vector<warthog::cost_t>& costs)
{
	uint32_t jumpnode_id, jp1_id, jp2_id, jp3_id;
	warthog::cost_t jumpcost, jp1_cost, jp2_cost, cost_to_nodeid;
	jumpnode_id = jp1_id = jp2_id = 0;
	jumpcost = jp1_cost = jp2_cost = cost_to_nodeid = 0;
    jp3_id = warthog::INF32;

	uint32_t node_id = current_node_id_;
	uint32_t goal_id = current_goal_id_;
	uint32_t rnode_id = current_rnode_id_;
	uint32_t rgoal_id = current_rgoal_id_;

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
			jp1_id = node_id + (uint32_t)(jp1_cost ) * map_->width();
			jpoints.push_back(jp1_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
		}

		if(jp2_id != warthog::INF32)
		{
			jpoints.push_back(jp2_id);
			costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
		}
        
        if((jp1_cost == 0) && (jp2_cost == 0)) { break; }
		node_id = jumpnode_id;
		cost_to_nodeid += jumpcost;
	}
}

void
warthog::jps::online_jump_point_locator2_cc::__jump_southwest(
		uint32_t& node_id, uint32_t& rnode_id, 
		uint32_t goal_id, uint32_t rgoal_id,
		uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
		uint32_t& jp_id1, warthog::cost_t& cost1, 
		uint32_t& jp_id2, warthog::cost_t& cost2,
        uint32_t& jp3_id)
{
	// jump a single step (no corner cutting)
	uint32_t num_steps = 0;
	uint32_t mapw = map_->width();
	uint32_t rmapw = rmap_->width();
	while(true)
	{
		num_steps++;
		node_id = node_id + mapw - 1;
		rnode_id = rnode_id - (rmapw + 1);

        // before searching further, we identify any forced neighbours 
        // -- if so, we must stop here (forced nei trumps int. pruning) 
        uint32_t neis;
        map_->get_neighbours(node_id, (uint8_t*)&neis);
        if((neis & 259) == 257) { jp3_id = node_id; break; } // N blocked, NW & W free
        if((neis & 394240) == 393216) { jp3_id = node_id; break; } // S blocked, SE & E free

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		__jump_south(rnode_id, rgoal_id, jp_id1, cost1, rmap_);
		(this->*(__jump_west_fp))(node_id, goal_id, jp_id2, cost2, map_);
		if((jp_id1 & jp_id2) != warthog::INF32) { break; }

		// couldn't move in both straight dir; next step is an obstacle
		if(!((uint64_t)cost1 || (uint64_t)cost2)) 
		{ 
			node_id = jp_id1 = jp_id2 = warthog::INF32;
		   	break; 
		}
	}
	jumpnode_id = node_id;
	jumpcost = num_steps*warthog::DBL_ROOT_TWO;
}
