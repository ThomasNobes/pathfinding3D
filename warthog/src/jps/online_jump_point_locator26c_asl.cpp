#include "voxelmap.h"
#include "jps3D.h"
#include "online_jump_point_locator26c_asl.h"
#include "helpers.h"

#include <cassert>
#include <climits>
#include <bitset>
#include <cmath>

void 
print_arr(int arr[26][26])
{
    for(int i = 0; i < 26; i++)
    {
        for(int j = 0; j < 26; j++)
        {
            std::cout << "{" << i << ": " << j << ": " << arr[i][j] << "}\n";
        }
    }
}

warthog::online_jump_point_locator26c_asl::online_jump_point_locator26c_asl(warthog::voxelmap* map, warthog::voxel_heuristic* heuristic)
	: map_(map), heuristic_(heuristic) //, jumplimit_(UINT32_MAX)
{
	rmap_ = create_rmap();
	zmap_ = create_zmap();
	xmap_ = create_xmap();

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
    // print_arr(opt_dir_arr_);
    // print_arr(penalty_arr_);
}

warthog::online_jump_point_locator26c_asl::~online_jump_point_locator26c_asl()
{
	delete rmap_;
	delete zmap_;
    delete xmap_;
    dirmap_east_.clear();
    dirmap_east_.shrink_to_fit();
    dirmap_northeast_.clear();
    dirmap_northeast_.shrink_to_fit();
    dirmap_upnortheast_.clear();
    dirmap_upnortheast_.shrink_to_fit();
    // delete opt_dir_arr_;
    // delete penalty_arr_;
    // delete mcost_arr;
}

// create a copy of the grid map which is rotated by 90 degrees clockwise.
// this version will be used when jumping North or South. 
warthog::voxelmap*
warthog::online_jump_point_locator26c_asl::create_rmap()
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
warthog::online_jump_point_locator26c_asl::create_zmap()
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
warthog::online_jump_point_locator26c_asl::create_xmap()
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
warthog::online_jump_point_locator26c_asl::jump(warthog::jps3D::direction d, uint32_t node_id, uint32_t goal_id, 
        uint32_t& jumpnode_id, warthog::cost_t& jumpcost, uint32_t steps_root3, 
        uint32_t steps_root2, uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1, uint32_t scan_lim, 
        uint32_t penalty_sum, uint32_t mcost, uint32_t* nodes_scanned)
{
    warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
    uint32_t penalty = calc_penalty(opt_d, d); 
	switch(d)
	{
		case warthog::jps3D::NORTH:
			jump_north(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
			break;
		case warthog::jps3D::SOUTH:
			jump_south(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
			break;
		case warthog::jps3D::EAST:
			jump_east(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
			break;
		case warthog::jps3D::WEST:
			jump_west(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
			break;
		case warthog::jps3D::NORTHEAST:
			jump_northeast(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
			break;
		case warthog::jps3D::NORTHWEST:
			jump_northwest(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
			break;
		case warthog::jps3D::SOUTHEAST:
			jump_southeast(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
			break;
		case warthog::jps3D::SOUTHWEST:
			jump_southwest(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
			break;
        case warthog::jps3D::DOWN:
            jump_down(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::DOWNNORTH:
            jump_downnorth(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::DOWNSOUTH:
            jump_downsouth(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::DOWNEAST:
            jump_downeast(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::DOWNWEST:
            jump_downwest(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::DOWNNORTHEAST:
            jump_downnortheast(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::DOWNNORTHWEST:
            jump_downnorthwest(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::DOWNSOUTHEAST:
            jump_downsoutheast(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::DOWNSOUTHWEST:
            jump_downsouthwest(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::UP:
            jump_up(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::UPNORTH:
            jump_upnorth(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::UPSOUTH:
            jump_upsouth(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::UPEAST:
            jump_upeast(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::UPWEST:
            jump_upwest(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::UPNORTHEAST:
            jump_upnortheast(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::UPNORTHWEST:
            jump_upnorthwest(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::UPSOUTHEAST:
            jump_upsoutheast(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
        case warthog::jps3D::UPSOUTHWEST:
            jump_upsouthwest(node_id, goal_id, jumpnode_id, jumpcost, 
                    steps_root3, steps_root2, steps_1, dir_root3, dir_root2,
                    dir_1, mcost, d, scan_lim, penalty, penalty_sum, opt_d, nodes_scanned);
            break;
		default:
			break;
	}
}

void
warthog::online_jump_point_locator26c_asl::jump_north(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	node_id = this->map_id_to_rmap_id(node_id);
	goal_id = this->map_id_to_rmap_id(goal_id);
	__jump_north(node_id, goal_id, jumpnode_id, jumpcost, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, mcost, d, scan_lim, penalty, penalty_sum,
                prev_opt_d, nodes_scanned);
	jumpnode_id = this->rmap_id_to_map_id(jumpnode_id);
}

void
warthog::online_jump_point_locator26c_asl::__jump_north(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, 
        uint32_t penalty_sum, warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	// jumping north in the original map is the same as jumping
	// east when we use a version of the map rotated 90 degrees.
	__jump_east(node_id, goal_id, jumpnode_id, jumpcost, mymap, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, mcost, d, scan_lim, penalty, penalty_sum,
                prev_opt_d, nodes_scanned);
}

void
warthog::online_jump_point_locator26c_asl::jump_south(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	node_id = this->map_id_to_rmap_id(node_id);
	goal_id = this->map_id_to_rmap_id(goal_id);
	__jump_south(node_id, goal_id, jumpnode_id, jumpcost, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, mcost, d, scan_lim, penalty, penalty_sum,
                prev_opt_d, nodes_scanned);
	jumpnode_id = this->rmap_id_to_map_id(jumpnode_id);
}

void
warthog::online_jump_point_locator26c_asl::__jump_south(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, 
        uint32_t penalty_sum, warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	// jumping north in the original map is the same as jumping
	// west when we use a version of the map rotated 90 degrees.
	__jump_west(node_id, goal_id, jumpnode_id, jumpcost, mymap, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, mcost, d, scan_lim, penalty, penalty_sum,
                prev_opt_d, nodes_scanned);
}

void
warthog::online_jump_point_locator26c_asl::jump_east(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	__jump_east(node_id, goal_id, jumpnode_id, jumpcost, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, mcost, d, scan_lim, penalty, penalty_sum,
                prev_opt_d, nodes_scanned);
}


void
warthog::online_jump_point_locator26c_asl::__jump_east(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, 
        uint32_t penalty_sum, warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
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

        // stop if we scan too far
        penalty_sum += 64 * penalty;
        if(penalty_sum > scan_lim) 
        {
            int stop_pos = get_stop_steps(penalty, penalty_sum, scan_lim);
			jumpnode_id += stop_pos; 
            break; 
        }
		jumpnode_id += 64;
	}

    // figure out how far we jumped 
	uint32_t num_steps = jumpnode_id - node_id;
    (*nodes_scanned) += num_steps;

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
warthog::online_jump_point_locator26c_asl::jump_west(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	__jump_west(node_id, goal_id, jumpnode_id, jumpcost, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, mcost, d, scan_lim, penalty, penalty_sum,
                prev_opt_d, nodes_scanned);
}

void
warthog::online_jump_point_locator26c_asl::__jump_west(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, 
        uint32_t penalty_sum, warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	bool deadend = false;
	uint64_t neis[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};

    // read sets of 64 tiles from the grid: 
    // - along the row of node_id
    // - from the row above node_id
    // - from the row below node_id 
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
        uint64_t low_pbra = neis[3] >> 63;
        uint64_t low_pbrb = neis[5] >> 63;
        uint64_t low_para = neis[6] >> 63;
        uint64_t low_parb = neis[8] >> 63;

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

        // stop if we scan too far
        penalty_sum += 64 * penalty;
        if(penalty_sum  > scan_lim) 
        {
            int stop_pos = get_stop_steps(penalty, penalty_sum, scan_lim);
			jumpnode_id -= stop_pos;
            break;
        }

		// jump to the end of cache. jumping +32 involves checking
		// for forced neis between adjacent sets of contiguous tiles
		jumpnode_id -= 64;
	}

    // figure out how far we jumped 
	uint32_t num_steps = node_id - jumpnode_id;
    (*nodes_scanned) += num_steps;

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
warthog::online_jump_point_locator26c_asl::jump_down(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    // jumping down in the original map is the same as jumping
    // west when we use the rotated zmap
    node_id = this->map_id_to_zmap_id(node_id);
	goal_id = this->map_id_to_zmap_id(goal_id);
	__jump_down(node_id, goal_id, jumpnode_id, jumpcost, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, mcost, d, scan_lim, penalty, penalty_sum,
                prev_opt_d, nodes_scanned);
	jumpnode_id = this->zmap_id_to_map_id(jumpnode_id);
}

void
warthog::online_jump_point_locator26c_asl::__jump_down(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, 
        uint32_t penalty_sum, warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	// jumping down in the original map is the same as jumping
	// east when we use a version of the map rotated
	__jump_west(node_id, goal_id, jumpnode_id, jumpcost, mymap, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, mcost, d, scan_lim, penalty, penalty_sum,
                prev_opt_d, nodes_scanned);
}

// analogous to ::jump_down
void
warthog::online_jump_point_locator26c_asl::jump_up(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    // jumping down in the original map is the same as jumping
    // east when we use the rotated zmap
	node_id = this->map_id_to_zmap_id(node_id);
	goal_id = this->map_id_to_zmap_id(goal_id);
	__jump_up(node_id, goal_id, jumpnode_id, jumpcost, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, mcost, d, scan_lim, penalty, penalty_sum,
                prev_opt_d, nodes_scanned);
	jumpnode_id = this->zmap_id_to_map_id(jumpnode_id);
}

void
warthog::online_jump_point_locator26c_asl::__jump_up(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
        warthog::voxelmap* mymap,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, 
        uint32_t penalty_sum, warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	// jumping up in the original map is the same as jumping
	// west when we use a version of the map rotated
	__jump_east(node_id, goal_id, jumpnode_id, jumpcost, mymap, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, mcost, d, scan_lim, penalty, penalty_sum,
                prev_opt_d, nodes_scanned);
}

void
warthog::online_jump_point_locator26c_asl::jump_northeast(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapw = map_->width();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 1542) != 1542) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
	uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapw = rmap_->width();

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::NORTH);
    new_mcost2 = get_mcost(warthog::jps3D::EAST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::NORTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::EAST);

	while(true)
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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) { new_penalty1 = calc_penalty(opt_d, warthog::jps3D::NORTH); }
		__jump_north(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::NORTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::EAST); }
        __jump_east(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::EAST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
    (*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_northwest(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	uint32_t num_steps = 0;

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

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::NORTH);
    new_mcost2 = get_mcost(warthog::jps3D::WEST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::NORTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::WEST);

	while(true)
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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::NORTH); }
        __jump_north(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::NORTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::WEST); }
		__jump_west(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::WEST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
        
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_southeast(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	uint32_t num_steps = 0;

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

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::SOUTH);
    new_mcost2 = get_mcost(warthog::jps3D::EAST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::EAST);

	while(true)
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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::SOUTH); }
        __jump_south(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::SOUTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::EAST); }
		__jump_east(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::EAST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_southwest(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	uint32_t num_steps = 0;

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

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::SOUTH);
    new_mcost2 = get_mcost(warthog::jps3D::WEST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::WEST);

	while(true)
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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::SOUTH); }
        __jump_south(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::SOUTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::WEST); }
		__jump_west(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::WEST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_downnorth(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 8623489538) != 8623489538) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

    // jump a single step at a time (no corner cutting)
	uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapw = zmap_->width();

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::NORTH);
    new_mcost2 = get_mcost(warthog::jps3D::DOWN);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::NORTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::DOWN);

	while(true)
	{
		num_steps++;
		next_id = next_id - mapwx*mapwy - mapwx;
		rnext_id = rnext_id - rmapwx*rmapwy + 1;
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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::NORTH); }
        __jump_north(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::NORTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::DOWN); }
		__jump_down(znext_id, zgoal_id, jp_id2, cost2, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::DOWN, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_downsouth(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 2207613321728) != 2207613321728) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
	uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapw = zmap_->width();

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::SOUTH);
    new_mcost2 = get_mcost(warthog::jps3D::DOWN);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::DOWN);

	while(true)
	{
		num_steps++;
        next_id = next_id - mapwx*mapwy + mapwx;
		rnext_id = rnext_id - rmapwx*rmapwy - 1;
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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::SOUTH); }
        __jump_south(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::SOUTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::DOWN); }
		__jump_down(znext_id, zgoal_id, jp_id2, cost2, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::DOWN, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_downeast(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 25769805312) != 25769805312) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx = zmap_->width();
	uint32_t zmapwy = zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::EAST);
    new_mcost2 = get_mcost(warthog::jps3D::DOWN);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::EAST);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::DOWN);

	while(true)
	{
		num_steps++;
		next_id = next_id - mapwx*mapwy + 1;
        znext_id = znext_id + zmapwx*zmapwy - 1;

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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::EAST); }
        __jump_east(next_id, goal_id, jp_id1, cost1, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::EAST, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::DOWN); }
		__jump_down(znext_id, zgoal_id, jp_id2, cost2, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::DOWN, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_downwest(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 12884902656) != 12884902656) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx = zmap_->width();
	uint32_t zmapwy = zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::WEST);
    new_mcost2 = get_mcost(warthog::jps3D::DOWN);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::WEST);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::DOWN);

	while(true)
	{
		num_steps++;
        next_id = next_id - mapwx*mapwy - 1;
        znext_id = znext_id - zmapwx*zmapwy - 1;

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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::WEST); }
        __jump_west(next_id, goal_id, jp_id1, cost1, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::WEST, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::DOWN); }
		__jump_down(znext_id, zgoal_id, jp_id2, cost2, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::DOWN, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_upnorth(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 144678138029277698) != 144678138029277698) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
	uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapw = zmap_->width();

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::NORTH);
    new_mcost2 = get_mcost(warthog::jps3D::UP);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::NORTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::UP);

	while(true)
	{
		num_steps++;
		next_id = next_id + mapwx*mapwy - mapwx;
		rnext_id = rnext_id + rmapwx*rmapwy + 1;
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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::NORTH); }
        __jump_north(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::NORTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::UP); }
		__jump_up(znext_id, zgoal_id, jp_id2, cost2, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::UP, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_upsouth(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
	uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & warthog::lnum_US) != warthog::lnum_US) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
	uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapw = zmap_->width();

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::SOUTH);
    new_mcost2 = get_mcost(warthog::jps3D::UP);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::UP);

	while(true)
	{
		num_steps++;
		next_id = next_id + mapwx*mapwy + mapwx;
		rnext_id = rnext_id + rmapwx*rmapwy - 1;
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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::SOUTH); }
        __jump_south(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::SOUTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::UP); }
		__jump_up(znext_id, zgoal_id, jp_id2, cost2, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::UP, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_upeast(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 432345564227569152) != 432345564227569152) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx = zmap_->width();
	uint32_t zmapwy = zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::EAST);
    new_mcost2 = get_mcost(warthog::jps3D::UP);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::EAST);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::UP);

	while(true)
	{
		num_steps++;
		next_id = next_id + mapwx*mapwy + 1;
        znext_id = znext_id + zmapwx*zmapwy + 1;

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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::EAST); }
        __jump_east(next_id, goal_id, jp_id1, cost1, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::EAST, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::UP); }
		__jump_up(znext_id, zgoal_id, jp_id2, cost2, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::UP, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_upwest(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 216172782113784576) != 216172782113784576) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx = zmap_->width();
	uint32_t zmapwy = zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_penalty1, new_penalty2;
    new_mcost1 = get_mcost(warthog::jps3D::NORTH);
    new_mcost2 = get_mcost(warthog::jps3D::WEST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::NORTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::WEST);

	while(true)
	{
		num_steps++;
		next_id = next_id + mapwx*mapwy - 1;
        znext_id = znext_id - zmapwx*zmapwy + 1;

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
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::WEST); }
        __jump_west(next_id, goal_id, jp_id1, cost1, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::WEST, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::UP); }
		__jump_up(znext_id, zgoal_id, jp_id2, cost2, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::UP, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);
		if(jp_id2 != warthog::INF32) { break; }

		// couldn't move in either straight dir; node_id is an obstacle
		if(!(cost1 && cost2)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps * warthog::DBL_ROOT_TWO;
}

void
warthog::online_jump_point_locator26c_asl::jump_downnortheast(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 25870468614) != 25870468614) { jumpnode_id = warthog::INF32; jumpcost=0; return; }


	// jump a single step at a time (no corner cutting)
    uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx = zmap_->width();
	uint32_t zmapwy = zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_mcost3, new_mcost4, new_mcost5, new_mcost6;
    uint32_t new_penalty1, new_penalty2, new_penalty3, new_penalty4, new_penalty5, new_penalty6;
    new_mcost1 = get_mcost(warthog::jps3D::NORTH);
    new_mcost2 = get_mcost(warthog::jps3D::EAST);
    new_mcost3 = get_mcost(warthog::jps3D::DOWN);
    new_mcost4 = get_mcost(warthog::jps3D::NORTHEAST);
    new_mcost5 = get_mcost(warthog::jps3D::DOWNNORTH);
    new_mcost6 = get_mcost(warthog::jps3D::DOWNEAST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::NORTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::EAST);
    new_penalty3 = calc_penalty(prev_opt_d, warthog::jps3D::DOWN);
    new_penalty4 = calc_penalty(prev_opt_d, warthog::jps3D::NORTHEAST);
    new_penalty5 = calc_penalty(prev_opt_d, warthog::jps3D::DOWNNORTH);
    new_penalty6 = calc_penalty(prev_opt_d, warthog::jps3D::DOWNEAST);

	while(true)
	{
		num_steps++;
		next_id = next_id - mapwx*mapwy - mapwx + 1;
        rnext_id = rnext_id - rmapwx*rmapwy + rmapwx + 1;
        znext_id = znext_id + zmapwx*zmapwy - zmapwx - 1;

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
		warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::NORTH); }
		__jump_north(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::NORTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);            
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::EAST); }
		__jump_east(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::EAST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id2 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty3 = calc_penalty(opt_d, warthog::jps3D::DOWN); }
        __jump_down(znext_id, zgoal_id, jp_id3, cost3, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost3, warthog::jps3D::DOWN, 
                scan_lim, new_penalty3, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id3 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty4 = calc_penalty(opt_d, warthog::jps3D::NORTHEAST); }
        jump_northeast(next_id, goal_id, jp_id4, cost4, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost4, warthog::jps3D::NORTHEAST, 
                scan_lim, new_penalty4, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id4 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty5 = calc_penalty(opt_d, warthog::jps3D::DOWNNORTH); }
        jump_downnorth(next_id, goal_id, jp_id5, cost5, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost5, warthog::jps3D::DOWNNORTH, 
                scan_lim, new_penalty5, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id5 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty6 = calc_penalty(opt_d, warthog::jps3D::DOWNEAST); }
        jump_downeast(next_id, goal_id, jp_id6, cost6, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost6, warthog::jps3D::DOWNEAST, 
                scan_lim, new_penalty6, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id6 != warthog::INF32) { break; }

		// couldn't move in any lessor straight or diagonal; node_id is an obstacle
		if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps*warthog::DBL_ROOT_THREE;                     
}

void
warthog::online_jump_point_locator26c_asl::jump_downnorthwest(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 12935234307) != 12935234307) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
    uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx = zmap_->width();
	uint32_t zmapwy = zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_mcost3, new_mcost4, new_mcost5, new_mcost6;
    uint32_t new_penalty1, new_penalty2, new_penalty3, new_penalty4, new_penalty5, new_penalty6;
    new_mcost1 = get_mcost(warthog::jps3D::NORTH);
    new_mcost2 = get_mcost(warthog::jps3D::WEST);
    new_mcost3 = get_mcost(warthog::jps3D::DOWN);
    new_mcost4 = get_mcost(warthog::jps3D::NORTHWEST);
    new_mcost5 = get_mcost(warthog::jps3D::DOWNNORTH);
    new_mcost6 = get_mcost(warthog::jps3D::DOWNWEST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::NORTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::WEST);
    new_penalty3 = calc_penalty(prev_opt_d, warthog::jps3D::DOWN);
    new_penalty4 = calc_penalty(prev_opt_d, warthog::jps3D::NORTHWEST);
    new_penalty5 = calc_penalty(prev_opt_d, warthog::jps3D::DOWNNORTH);
    new_penalty6 = calc_penalty(prev_opt_d, warthog::jps3D::DOWNWEST);

	while(true)
	{
		num_steps++;
		next_id = next_id - mapwx*mapwy - mapwx - 1;
        rnext_id = rnext_id - rmapwx*rmapwy - rmapwx + 1;
        znext_id = znext_id - zmapwx*zmapwy - zmapwx - 1;

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
		warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::NORTH); }
		__jump_north(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::NORTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);            
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::WEST); }
		__jump_west(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::WEST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id2 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty3 = calc_penalty(opt_d, warthog::jps3D::DOWN); }
        __jump_down(znext_id, zgoal_id, jp_id3, cost3, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost3, warthog::jps3D::DOWN, 
                scan_lim, new_penalty3, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id3 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty4 = calc_penalty(opt_d, warthog::jps3D::NORTHWEST); }
        jump_northwest(next_id, goal_id, jp_id4, cost4, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost4, warthog::jps3D::NORTHWEST, 
                scan_lim, new_penalty4, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id4 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty5 = calc_penalty(opt_d, warthog::jps3D::DOWNNORTH); }
        jump_downnorth(next_id, goal_id, jp_id5, cost5, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost5, warthog::jps3D::DOWNNORTH, 
                scan_lim, new_penalty5, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id5 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty6 = calc_penalty(opt_d, warthog::jps3D::DOWNWEST); }
        jump_downwest(next_id, goal_id, jp_id6, cost6, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost6, warthog::jps3D::DOWNWEST, 
                scan_lim, new_penalty6, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id6 != warthog::INF32) { break; }

		// couldn't move in any lessor straight or diagonal; node_id is an obstacle
		if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps*warthog::DBL_ROOT_THREE;                     
}

void
warthog::online_jump_point_locator26c_asl::jump_downsoutheast(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 6622839965184) != 6622839965184) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
    uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx= zmap_->width();
	uint32_t zmapwy= zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_mcost3, new_mcost4, new_mcost5, new_mcost6;
    uint32_t new_penalty1, new_penalty2, new_penalty3, new_penalty4, new_penalty5, new_penalty6;
    new_mcost1 = get_mcost(warthog::jps3D::SOUTH);
    new_mcost2 = get_mcost(warthog::jps3D::EAST);
    new_mcost3 = get_mcost(warthog::jps3D::DOWN);
    new_mcost4 = get_mcost(warthog::jps3D::SOUTHEAST);
    new_mcost5 = get_mcost(warthog::jps3D::DOWNSOUTH);
    new_mcost6 = get_mcost(warthog::jps3D::DOWNEAST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::EAST);
    new_penalty3 = calc_penalty(prev_opt_d, warthog::jps3D::DOWN);
    new_penalty4 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTHEAST);
    new_penalty5 = calc_penalty(prev_opt_d, warthog::jps3D::DOWNSOUTH);
    new_penalty6 = calc_penalty(prev_opt_d, warthog::jps3D::DOWNEAST);

	while(true)
	{
		num_steps++;
		next_id = next_id - mapwx*mapwy + mapwx + 1;
        rnext_id = rnext_id - rmapwx*rmapwy + rmapwx - 1;
        znext_id = znext_id + zmapwx*zmapwy + zmapwx - 1;

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
		warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::SOUTH); }
		__jump_south(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::SOUTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);            
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::EAST); }
		__jump_east(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::EAST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id2 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty3 = calc_penalty(opt_d, warthog::jps3D::DOWN); }
        __jump_down(znext_id, zgoal_id, jp_id3, cost3, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost3, warthog::jps3D::DOWN, 
                scan_lim, new_penalty3, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id3 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty4 = calc_penalty(opt_d, warthog::jps3D::SOUTHEAST); }
        jump_southeast(next_id, goal_id, jp_id4, cost4, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost4, warthog::jps3D::SOUTHEAST, 
                scan_lim, new_penalty4, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id4 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty5 = calc_penalty(opt_d, warthog::jps3D::DOWNSOUTH); }
        jump_downsouth(next_id, goal_id, jp_id5, cost5, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost5, warthog::jps3D::DOWNSOUTH, 
                scan_lim, new_penalty5, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id5 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty6 = calc_penalty(opt_d, warthog::jps3D::DOWNEAST); }
        jump_downeast(next_id, goal_id, jp_id6, cost6, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost6, warthog::jps3D::DOWNEAST, 
                scan_lim, new_penalty6, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id6 != warthog::INF32) { break; }

		// couldn't move in any lessor straight or diagonal; node_id is an obstacle
		if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps*warthog::DBL_ROOT_THREE;                     
}

void
warthog::online_jump_point_locator26c_asl::jump_downsouthwest(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 3311419982592) != 3311419982592) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
    uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx= zmap_->width();
	uint32_t zmapwy= zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_mcost3, new_mcost4, new_mcost5, new_mcost6;
    uint32_t new_penalty1, new_penalty2, new_penalty3, new_penalty4, new_penalty5, new_penalty6;
    new_mcost1 = get_mcost(warthog::jps3D::SOUTH);
    new_mcost2 = get_mcost(warthog::jps3D::WEST);
    new_mcost3 = get_mcost(warthog::jps3D::DOWN);
    new_mcost4 = get_mcost(warthog::jps3D::SOUTHWEST);
    new_mcost5 = get_mcost(warthog::jps3D::DOWNSOUTH);
    new_mcost6 = get_mcost(warthog::jps3D::DOWNWEST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::WEST);
    new_penalty3 = calc_penalty(prev_opt_d, warthog::jps3D::DOWN);
    new_penalty4 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTHWEST);
    new_penalty5 = calc_penalty(prev_opt_d, warthog::jps3D::DOWNSOUTH);
    new_penalty6 = calc_penalty(prev_opt_d, warthog::jps3D::DOWNWEST);

	while(true)
	{
		num_steps++;
		next_id = next_id - mapwx*mapwy + mapwx - 1;
        rnext_id = rnext_id - rmapwx*rmapwy - rmapwx - 1;
        znext_id = znext_id - zmapwx*zmapwy + zmapwx - 1;

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
		warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::SOUTH); }
		__jump_south(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::SOUTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);            
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::WEST); }
		__jump_west(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::WEST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id2 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty3 = calc_penalty(opt_d, warthog::jps3D::DOWN); }
        __jump_down(znext_id, zgoal_id, jp_id3, cost3, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost3, warthog::jps3D::DOWN, 
                scan_lim, new_penalty3, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id3 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty4 = calc_penalty(opt_d, warthog::jps3D::SOUTHWEST); }
        jump_southwest(next_id, goal_id, jp_id4, cost4, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost4, warthog::jps3D::SOUTHWEST, 
                scan_lim, new_penalty4, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id4 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty5 = calc_penalty(opt_d, warthog::jps3D::DOWNSOUTH); }
        jump_downsouth(next_id, goal_id, jp_id5, cost5, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost5, warthog::jps3D::DOWNSOUTH, 
                scan_lim, new_penalty5, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id5 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty6 = calc_penalty(opt_d, warthog::jps3D::DOWNWEST); }
        jump_downwest(next_id, goal_id, jp_id6, cost6, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost6, warthog::jps3D::DOWNWEST, 
                scan_lim, new_penalty6, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id6 != warthog::INF32) { break; }

		// couldn't move in any lessor straight or diagonal; node_id is an obstacle
		if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps*warthog::DBL_ROOT_THREE;                     
}

void
warthog::online_jump_point_locator26c_asl::jump_upnortheast(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 434034414087833094) != 434034414087833094) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
    uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx= zmap_->width();
	uint32_t zmapwy= zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_mcost3, new_mcost4, new_mcost5, new_mcost6;
    uint32_t new_penalty1, new_penalty2, new_penalty3, new_penalty4, new_penalty5, new_penalty6;
    new_mcost1 = get_mcost(warthog::jps3D::NORTH);
    new_mcost2 = get_mcost(warthog::jps3D::EAST);
    new_mcost3 = get_mcost(warthog::jps3D::UP);
    new_mcost4 = get_mcost(warthog::jps3D::NORTHEAST);
    new_mcost5 = get_mcost(warthog::jps3D::UPNORTH);
    new_mcost6 = get_mcost(warthog::jps3D::UPEAST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::NORTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::EAST);
    new_penalty3 = calc_penalty(prev_opt_d, warthog::jps3D::UP);
    new_penalty4 = calc_penalty(prev_opt_d, warthog::jps3D::NORTHEAST);
    new_penalty5 = calc_penalty(prev_opt_d, warthog::jps3D::UPNORTH);
    new_penalty6 = calc_penalty(prev_opt_d, warthog::jps3D::UPEAST);

	while(true)
	{
		num_steps++;
		next_id = next_id + mapwx*mapwy - mapwx + 1;
        rnext_id = rnext_id + rmapwx*rmapwy + rmapwx + 1;
        znext_id = znext_id + zmapwx*zmapwy - zmapwx + 1;

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
		warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::NORTH); }
		__jump_north(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::NORTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);            
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::EAST); }
		__jump_east(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::EAST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id2 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty3 = calc_penalty(opt_d, warthog::jps3D::UP); }
        __jump_up(znext_id, zgoal_id, jp_id3, cost3, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost3, warthog::jps3D::UP, 
                scan_lim, new_penalty3, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id3 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty4 = calc_penalty(opt_d, warthog::jps3D::NORTHEAST); }
        jump_northeast(next_id, goal_id, jp_id4, cost4, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost4, warthog::jps3D::NORTHEAST, 
                scan_lim, new_penalty4, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id4 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty5 = calc_penalty(opt_d, warthog::jps3D::UPNORTH); }
        jump_upnorth(next_id, goal_id, jp_id5, cost5, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost5, warthog::jps3D::UPNORTH, 
                scan_lim, new_penalty5, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id5 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty6 = calc_penalty(opt_d, warthog::jps3D::UPEAST); }
        jump_upeast(next_id, goal_id, jp_id6, cost6, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost6, warthog::jps3D::UPEAST, 
                scan_lim, new_penalty6, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id6 != warthog::INF32) { break; }

		// couldn't move in any lessor straight or diagonal; node_id is an obstacle
		if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps*warthog::DBL_ROOT_THREE;                     
}

void
warthog::online_jump_point_locator26c_asl::jump_upnorthwest(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & 217017207043916547) != 217017207043916547) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
    uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx= zmap_->width();
	uint32_t zmapwy= zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_mcost3, new_mcost4, new_mcost5, new_mcost6;
    uint32_t new_penalty1, new_penalty2, new_penalty3, new_penalty4, new_penalty5, new_penalty6;
    new_mcost1 = get_mcost(warthog::jps3D::NORTH);
    new_mcost2 = get_mcost(warthog::jps3D::WEST);
    new_mcost3 = get_mcost(warthog::jps3D::UP);
    new_mcost4 = get_mcost(warthog::jps3D::NORTHWEST);
    new_mcost5 = get_mcost(warthog::jps3D::UPNORTH);
    new_mcost6 = get_mcost(warthog::jps3D::UPWEST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::NORTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::WEST);
    new_penalty3 = calc_penalty(prev_opt_d, warthog::jps3D::UP);
    new_penalty4 = calc_penalty(prev_opt_d, warthog::jps3D::NORTHWEST);
    new_penalty5 = calc_penalty(prev_opt_d, warthog::jps3D::UPNORTH);
    new_penalty6 = calc_penalty(prev_opt_d, warthog::jps3D::UPWEST);

	while(true)
	{
		num_steps++;
		next_id = next_id + mapwx*mapwy - mapwx - 1;
        rnext_id = rnext_id + rmapwx*rmapwy - rmapwx + 1;
        znext_id = znext_id - zmapwx*zmapwy - zmapwx + 1;

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
		warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::NORTH); }
		__jump_north(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::NORTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);            
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::WEST); }
		__jump_west(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::WEST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id2 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty3 = calc_penalty(opt_d, warthog::jps3D::UP); }
        __jump_up(znext_id, zgoal_id, jp_id3, cost3, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost3, warthog::jps3D::UP, 
                scan_lim, new_penalty3, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id3 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty4 = calc_penalty(opt_d, warthog::jps3D::NORTHWEST); }
        jump_northwest(next_id, goal_id, jp_id4, cost4, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost4, warthog::jps3D::NORTHWEST, 
                scan_lim, new_penalty4, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id4 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty5 = calc_penalty(opt_d, warthog::jps3D::UPNORTH); }
        jump_upnorth(next_id, goal_id, jp_id5, cost5, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost5, warthog::jps3D::UPNORTH, 
                scan_lim, new_penalty5, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id5 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty6 = calc_penalty(opt_d, warthog::jps3D::UPWEST); }
        jump_upwest(next_id, goal_id, jp_id6, cost6, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost6, warthog::jps3D::UPWEST, 
                scan_lim, new_penalty6, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id6 != warthog::INF32) { break; }

		// couldn't move in any lessor straight or diagonal; node_id is an obstacle
		if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
	(*nodes_scanned) += num_steps;
	jumpnode_id = next_id;
	jumpcost = num_steps*warthog::DBL_ROOT_THREE;                     
}

void
warthog::online_jump_point_locator26c_asl::jump_upsoutheast(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis & warthog::lnum_USE) != warthog::lnum_USE) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
    uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx= zmap_->width();
	uint32_t zmapwy= zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_mcost3, new_mcost4, new_mcost5, new_mcost6;
    uint32_t new_penalty1, new_penalty2, new_penalty3, new_penalty4, new_penalty5, new_penalty6;
    new_mcost1 = get_mcost(warthog::jps3D::SOUTH);
    new_mcost2 = get_mcost(warthog::jps3D::EAST);
    new_mcost3 = get_mcost(warthog::jps3D::UP);
    new_mcost4 = get_mcost(warthog::jps3D::SOUTHEAST);
    new_mcost5 = get_mcost(warthog::jps3D::UPSOUTH);
    new_mcost6 = get_mcost(warthog::jps3D::UPEAST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::EAST);
    new_penalty3 = calc_penalty(prev_opt_d, warthog::jps3D::UP);
    new_penalty4 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTHEAST);
    new_penalty5 = calc_penalty(prev_opt_d, warthog::jps3D::UPSOUTH);
    new_penalty6 = calc_penalty(prev_opt_d, warthog::jps3D::UPEAST);

	while(true)
	{
		num_steps++;
		next_id = next_id + mapwx*mapwy + mapwx + 1;
        rnext_id = rnext_id + rmapwx*rmapwy + rmapwx - 1;
        znext_id = znext_id + zmapwx*zmapwy + zmapwx + 1;

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
		warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::SOUTH); }
		__jump_south(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::SOUTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);            
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::EAST); }
		__jump_east(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::EAST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id2 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty3 = calc_penalty(opt_d, warthog::jps3D::UP); }
        __jump_up(znext_id, zgoal_id, jp_id3, cost3, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost3, warthog::jps3D::UP, 
                scan_lim, new_penalty3, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id3 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty4 = calc_penalty(opt_d, warthog::jps3D::SOUTHEAST); }
        jump_southeast(next_id, goal_id, jp_id4, cost4, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost4, warthog::jps3D::SOUTHEAST, 
                scan_lim, new_penalty4, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id4 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty5 = calc_penalty(opt_d, warthog::jps3D::UPSOUTH); }
        jump_upsouth(next_id, goal_id, jp_id5, cost5, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost5, warthog::jps3D::UPSOUTH, 
                scan_lim, new_penalty5, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id5 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty6 = calc_penalty(opt_d, warthog::jps3D::UPEAST); }
        jump_upeast(next_id, goal_id, jp_id6, cost6, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost6, warthog::jps3D::UPEAST, 
                scan_lim, new_penalty6, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id6 != warthog::INF32) { break; }
        
        // couldn't move in any lessor straight or diagonal; node_id is an obstacle
		if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
    (*nodes_scanned) += num_steps;
	jumpnode_id = next_id; 
	jumpcost = num_steps*warthog::DBL_ROOT_THREE;                       
}

void
warthog::online_jump_point_locator26c_asl::jump_upsouthwest(uint32_t node_id,
        uint32_t goal_id, uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
        uint32_t steps_root3, uint32_t steps_root2, 
        uint32_t steps_1, warthog::jps3D::direction dir_root3, 
        warthog::jps3D::direction dir_root2, warthog::jps3D::direction dir_1,
        uint32_t mcost, warthog::jps3D::direction d, uint32_t scan_lim, uint32_t penalty, uint32_t penalty_sum,
        warthog::jps3D::direction prev_opt_d, uint32_t* nodes_scanned)
{
    uint32_t num_steps = 0;

	// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
	// from the grid. next_id at centre. Assume little endian format.
	uint32_t next_id = node_id;
	uint32_t mapwx = map_->width();
	uint32_t mapwy = map_->height();

	// early return if the first diagonal step is invalid
	// (validity of subsequent steps is checked by straight jump functions)
	boost::multiprecision::uint128_t neis = 0;
	map_->get_neighbours(next_id, (uint8_t*)&neis);
	if((neis &warthog::lnum_USW) != warthog::lnum_USW) { jumpnode_id = warthog::INF32; jumpcost=0; return; }

	// jump a single step at a time (no corner cutting)
    uint32_t rnext_id = map_id_to_rmap_id(next_id);
	uint32_t rgoal_id = map_id_to_rmap_id(goal_id);
	uint32_t rmapwx = rmap_->width();
	uint32_t rmapwy = rmap_->height();
	uint32_t znext_id = map_id_to_zmap_id(next_id);
	uint32_t zgoal_id = map_id_to_zmap_id(goal_id);
	uint32_t zmapwx= zmap_->width();
	uint32_t zmapwy= zmap_->height();

    uint32_t new_mcost1, new_mcost2, new_mcost3, new_mcost4, new_mcost5, new_mcost6;
    uint32_t new_penalty1, new_penalty2, new_penalty3, new_penalty4, new_penalty5, new_penalty6;
    new_mcost1 = get_mcost(warthog::jps3D::SOUTH);
    new_mcost2 = get_mcost(warthog::jps3D::WEST);
    new_mcost3 = get_mcost(warthog::jps3D::UP);
    new_mcost4 = get_mcost(warthog::jps3D::SOUTHWEST);
    new_mcost5 = get_mcost(warthog::jps3D::UPSOUTH);
    new_mcost6 = get_mcost(warthog::jps3D::UPWEST);
    new_penalty1 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTH);
    new_penalty2 = calc_penalty(prev_opt_d, warthog::jps3D::WEST);
    new_penalty3 = calc_penalty(prev_opt_d, warthog::jps3D::UP);
    new_penalty4 = calc_penalty(prev_opt_d, warthog::jps3D::SOUTHWEST);
    new_penalty5 = calc_penalty(prev_opt_d, warthog::jps3D::UPSOUTH);
    new_penalty6 = calc_penalty(prev_opt_d, warthog::jps3D::UPWEST);

	while(true)
	{
		num_steps++;
		next_id = next_id + mapwx*mapwy + mapwx - 1;
        rnext_id = rnext_id + rmapwx*rmapwy - rmapwx - 1;
        znext_id = znext_id - zmapwx*zmapwy + zmapwx + 1;

		// recurse straight before stepping again diagonally;
		// (ensures we do not miss any optimal turning points)
		uint32_t jp_id1, jp_id2, jp_id3, jp_id4, jp_id5, jp_id6;
		warthog::cost_t cost1, cost2, cost3, cost4, cost5, cost6;
        warthog::jps3D::direction opt_d = get_opt_dir(d, dir_1, dir_root2, dir_root3, steps_1, steps_root2, steps_root3);
        bool opt_d_changed = check_dir_change(prev_opt_d, opt_d);
        if(opt_d_changed) {new_penalty1 = calc_penalty(opt_d, warthog::jps3D::SOUTH); }
		__jump_south(rnext_id, rgoal_id, jp_id1, cost1, rmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost1, warthog::jps3D::SOUTH, 
                scan_lim, new_penalty1, penalty_sum, opt_d, nodes_scanned);            
		if(jp_id1 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty2 = calc_penalty(opt_d, warthog::jps3D::WEST); }
		__jump_west(next_id, goal_id, jp_id2, cost2, map_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost2, warthog::jps3D::WEST, 
                scan_lim, new_penalty2, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id2 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty3 = calc_penalty(opt_d, warthog::jps3D::UP); }
        __jump_up(znext_id, zgoal_id, jp_id3, cost3, zmap_, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost3, warthog::jps3D::UP, 
                scan_lim, new_penalty3, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id3 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty4 = calc_penalty(opt_d, warthog::jps3D::SOUTHWEST); }
        jump_southwest(next_id, goal_id, jp_id4, cost4, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost4, warthog::jps3D::SOUTHWEST, 
                scan_lim, new_penalty4, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id4 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty5 = calc_penalty(opt_d, warthog::jps3D::UPSOUTH); }
        jump_upsouth(next_id, goal_id, jp_id5, cost5, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost5, warthog::jps3D::UPSOUTH, 
                scan_lim, new_penalty5, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id5 != warthog::INF32) { break; }
        if(opt_d_changed) {new_penalty6 = calc_penalty(opt_d, warthog::jps3D::UPWEST); }
        jump_upwest(next_id, goal_id, jp_id6, cost6, 
                steps_root3, steps_root2, steps_1, 
                dir_root3, dir_root2, dir_1, new_mcost6, warthog::jps3D::UPWEST, 
                scan_lim, new_penalty6, penalty_sum, opt_d, nodes_scanned);     
		if(jp_id6 != warthog::INF32) { break; }

		// couldn't move in any lessor straight or diagonal; node_id is an obstacle
		if(!(cost1 && cost2 && cost3 && cost4 && cost5 && cost6)) { next_id = warthog::INF32; break; }
        // only recalculate the scanning limit if the optimal direction has changed
        if(opt_d_changed) 
        {
            penalty = calc_penalty(opt_d, d);
            prev_opt_d = opt_d;
        }
        penalty_sum += penalty;
        // stop scanning and return current node at the defined limit
        reduce_hsteps(&steps_root3, &steps_root2, &steps_1, dir_root3, dir_root2, dir_1, opt_d);
        if(penalty_sum > scan_lim) { break; }
	}
    (*nodes_scanned) += num_steps;
	jumpnode_id = next_id; 
	jumpcost = num_steps*warthog::DBL_ROOT_THREE;                       
}
