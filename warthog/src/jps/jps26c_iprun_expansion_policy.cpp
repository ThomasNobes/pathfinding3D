#include "jps26c_iprun_expansion_policy.h"
#include "timer.h"

template< class B >
warthog::jps26c_iprun_expansion_policy<B>::jps26c_iprun_expansion_policy(warthog::voxelmap* map, B* bounding_policy)
    : expansion_policy(map->width()*map->height()*map->depth())
{
	map_ = map;
	jpl_ = new warthog::online_jump_point_locator26c_iprun<B>(map, bounding_policy);
    bounding_policy_ = bounding_policy;
    jp_ids_.reserve(100);
}

template< class B >
warthog::jps26c_iprun_expansion_policy<B>::~jps26c_iprun_expansion_policy<B>()
{
	delete jpl_;
}

template< class B >
void 
warthog::jps26c_iprun_expansion_policy<B>::expand(
		warthog::search_node* current, warthog::problem_instance* problem)
{
    reset();
    jp_ids_.clear();
    jp_costs_.clear();
    uint32_t nodes_scanned = 0;

	// compute the direction of travel used to reach the current node.
    uint32_t goal_id = (uint32_t)problem->target_;
    uint32_t parent_id = (uint32_t)current->get_parent();
    uint32_t current_id = (uint32_t)current->get_id();
	warthog::jps3D::direction dir_c =
	   	this->compute_direction(parent_id, current_id);

	// get the tiles around the current node c
	boost::multiprecision::uint128_t c_tiles = 0;
	map_->get_neighbours(current_id, (uint8_t*)&c_tiles);

    // updates jumplimit for current expansion
    warthog::jl_tracker jlt;
    bounding_policy_->expansion_update(current_id, goal_id, jlt);
    
	// look for jump points in the direction of each natural 
	// and forced neighbour
	uint32_t succ_dirs = warthog::jps3D::compute_successors(dir_c, c_tiles);
	for(uint32_t i = 0; i < 26; i++)
	{
		warthog::jps3D::direction d = (warthog::jps3D::direction) (1 << i);
		if(succ_dirs & d)
		{
            warthog::timer jumptimer;
			jumptimer.start();
            jpl_->jump(d, current_id, goal_id, jp_ids_, jp_costs_, jlt, nodes_scanned);
            jump_time_ += jumptimer.elapsed_time_nano();
            nodes_scanned_ += nodes_scanned;
		}
	}

    for(uint32_t i = 0; i < jp_ids_.size(); i++)
    {
        uint32_t jp_id = jp_ids_.at(i);
        warthog::cost_t jp_cost = jp_costs_.at(i);

        warthog::search_node* mynode = generate(jp_id);
        add_neighbour(mynode, jp_cost);
    }
}

template< class B >
void
warthog::jps26c_iprun_expansion_policy<B>::get_xyz(
        warthog::sn_id_t node_id, int32_t& x, int32_t& y, int32_t& z)
{
    map_->to_unpadded_xyz((uint32_t)node_id, (uint32_t&)x, (uint32_t&)y, (uint32_t&)z);
}

template< class B >
warthog::search_node* 
warthog::jps26c_iprun_expansion_policy<B>::generate_start_node(
        warthog::problem_instance* pi)
{ 
    uint32_t max_id = map_->header_width() * map_->header_height() * map_->header_depth();
    if((uint32_t)pi->start_ >= max_id) { return 0; }
    uint32_t padded_id = map_->to_padded_id((uint32_t)pi->start_);
    if(map_->get_label(padded_id) == 0) { return 0; }
    return generate(padded_id);
}

template< class B >
warthog::search_node*
warthog::jps26c_iprun_expansion_policy<B>::generate_target_node(
        warthog::problem_instance* pi)
{
    uint32_t max_id = map_->header_width() * map_->header_height() * map_->header_depth();
    if((uint32_t)pi->target_ >= max_id) { return 0; }
    uint32_t padded_id = map_->to_padded_id((uint32_t)pi->target_);
    if(map_->get_label(padded_id) == 0) { return 0; }
    return generate(padded_id);
}

// computes the direction of travel; from a node n1
// to a node n2.
template< class B >
inline warthog::jps3D::direction
warthog::jps26c_iprun_expansion_policy<B>::compute_direction(
        uint32_t n1_id, uint32_t n2_id)
{
    if(n1_id == warthog::GRID_ID_MAX) { return warthog::jps3D::NONE; }

    int32_t x, y, z, x2, y2, z2;
    warthog::helpers::index_to_xyz(n1_id, map_->width(), map_->height(), x, y, z);
    warthog::helpers::index_to_xyz(n2_id, map_->width(), map_->height(), x2, y2, z2);
    warthog::jps3D::direction dir = warthog::jps3D::NONE;

    int32_t diffx = std::abs(x2 - x);
    int32_t diffy = std::abs(y2 - y);
    int32_t diffz = std::abs(z2 - z);

    if(z2 == z)
    {
        if(y2 == y)
        {
            if(x2 > x)
            {
                dir = warthog::jps3D::EAST;
            }
            else
            {
                dir = warthog::jps3D::WEST;
            }
        }
        else if(y2 < y)
        {
            if(x2 == x)
            {
                dir = warthog::jps3D::NORTH;
            }
            else if(x2 > x)
            {
                // additional checks for intermediate jumpnode pruning
                if(diffy > diffx)
                {
                    dir = warthog::jps3D::NORTH;
                }
                else if(diffy < diffx)
                {
                    dir = warthog::jps3D::EAST;
                }
                else // diffx == diffy
                {
                    dir = warthog::jps3D::NORTHEAST;
                }
            }
            else // x2 < x
            {
                // additional check for intermediate jumpnode pruning
                if(diffy > diffx)
                {
                    dir = warthog::jps3D::NORTH;
                }
                else if(diffy < diffx)
                {
                    dir = warthog::jps3D::WEST;
                }
                else // diffx == diffy
                {
                    dir = warthog::jps3D::NORTHWEST;
                }
            }
        }
        else // y2 > y 
        {
            if(x2 == x)
            {
                dir = warthog::jps3D::SOUTH;
            }
            else if(x2 < x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffy > diffx)
                {
                    dir = warthog::jps3D::SOUTH;
                }
                else if(diffy < diffx)
                {
                    dir = warthog::jps3D::WEST;
                }
                else // diffx == diffy
                {
                    dir = warthog::jps3D::SOUTHWEST;
                }
            }
            else // x2 > x
            {
                // additional check for intermediate jumpnode pruning
                if(diffy > diffx)
                {
                    dir = warthog::jps3D::SOUTH;
                }
                else if(diffy < diffx)
                {
                    dir = warthog::jps3D::EAST;
                }
                else // diffx == diffy
                {
                    dir = warthog::jps3D::SOUTHEAST;
                }
            }
        }
    }
    else if(z2 < z)
    {
        if(y2 == y)
        {
            if(x2 > x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffx)
                {
                    dir = warthog::jps3D::DOWN;
                }
                else if(diffz < diffx)
                {
                    dir = warthog::jps3D::EAST;
                }
                else // diffz == diffx
                {
                    dir = warthog::jps3D::DOWNEAST;
                }
            }
            else if(x2 < x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffx)
                {
                    dir = warthog::jps3D::DOWN;
                }
                else if(diffz < diffx)
                {
                    dir = warthog::jps3D::WEST;
                }
                else // diffz == diffx
                {
                    dir = warthog::jps3D::DOWNWEST;
                }
            }
            else
            {
                dir = warthog::jps3D::DOWN;
            }
        }
        else if(y2 < y)
        {
            if(x2 == x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy)
                {
                    dir = warthog::jps3D::DOWN;
                }
                else if(diffz < diffy)
                {
                    dir = warthog::jps3D::NORTH;
                }
                else // diffz == diffy
                {
                    dir = warthog::jps3D::DOWNNORTH;
                }
            }
            else if(x2 < x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy && diffz > diffx)
                {
                    dir = warthog::jps3D::DOWN;
                }
                else if(diffy > diffx && diffy > diffz)
                {
                    dir = warthog::jps3D::NORTH;
                }
                else if(diffx > diffy && diffx > diffz)
                {
                    dir = warthog::jps3D::WEST;
                }
                else if(diffz > diffy && diffz == diffx)
                {
                    dir = warthog::jps3D::DOWNWEST;
                }
                else if(diffz > diffx && diffz == diffy)
                {
                    dir = warthog::jps3D::DOWNNORTH;
                }
                else if(diffy > diffz && diffy == diffx)
                {
                    dir = warthog::jps3D::NORTHWEST;
                }
                else // difx = diffy = diffz
                {
                    dir = warthog::jps3D::DOWNNORTHWEST;
                }
            }
            else // x2 > x
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy && diffz > diffx)
                {
                    dir = warthog::jps3D::DOWN;
                }
                else if(diffy > diffx && diffy > diffz)
                {
                    dir = warthog::jps3D::NORTH;
                }
                else if(diffx > diffy && diffx > diffz)
                {
                    dir = warthog::jps3D::EAST;
                }
                else if(diffz > diffy && diffz == diffx)
                {
                    dir = warthog::jps3D::DOWNEAST;
                }
                else if(diffz > diffx && diffz == diffy)
                {
                    dir = warthog::jps3D::DOWNNORTH;
                }
                else if(diffy > diffz && diffy == diffx)
                {
                    dir = warthog::jps3D::NORTHEAST;
                }
                else // difx = diffy = diffz
                {
                    dir = warthog::jps3D::DOWNNORTHEAST;
                }
            }
        }
        else // y2 > y 
        {
            if(x2 == x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy)
                {
                    dir = warthog::jps3D::DOWN;
                }
                else if(diffz < diffy)
                {
                    dir = warthog::jps3D::SOUTH;
                }
                else // diffz == diffy
                {
                    dir = warthog::jps3D::DOWNSOUTH;
                }
            }
            else if(x2 < x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy && diffz > diffx)
                {
                    dir = warthog::jps3D::DOWN;
                }
                else if(diffy > diffx && diffy > diffz)
                {
                    dir = warthog::jps3D::SOUTH;
                }
                else if(diffx > diffy && diffx > diffz)
                {
                    dir = warthog::jps3D::WEST;
                }
                else if(diffz > diffy && diffz == diffx)
                {
                    dir = warthog::jps3D::DOWNWEST;
                }
                else if(diffz > diffx && diffz == diffy)
                {
                    dir = warthog::jps3D::DOWNSOUTH;
                }
                else if(diffy > diffz && diffy == diffx)
                {
                    dir = warthog::jps3D::SOUTHWEST;
                }
                else // difx = diffy = diffz
                {
                    dir = warthog::jps3D::DOWNSOUTHWEST;
                }
            }
            else // x2 > x
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy && diffz > diffx)
                {
                    dir = warthog::jps3D::DOWN;
                }
                else if(diffy > diffx && diffy > diffz)
                {
                    dir = warthog::jps3D::SOUTH;
                }
                else if(diffx > diffy && diffx > diffz)
                {
                    dir = warthog::jps3D::EAST;
                }
                else if(diffz > diffy && diffz == diffx)
                {
                    dir = warthog::jps3D::DOWNEAST;
                }
                else if(diffz > diffx && diffz == diffy)
                {
                    dir = warthog::jps3D::DOWNSOUTH;
                }
                else if(diffy > diffz && diffy == diffx)
                {
                    dir = warthog::jps3D::SOUTHEAST;
                }
                else // difx = diffy = diffz
                {
                    dir = warthog::jps3D::DOWNSOUTHEAST;
                }
            }
        }
    }
    else // z2 > z
    {
        if(y2 == y)
        {
            if(x2 > x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffx)
                {
                    dir = warthog::jps3D::UP;
                }
                else if(diffz < diffx)
                {
                    dir = warthog::jps3D::EAST;
                }
                else // diffz == diffx
                {
                    dir = warthog::jps3D::UPEAST;
                }
            }
            else if(x2 < x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffx)
                {
                    dir = warthog::jps3D::UP;
                }
                else if(diffz < diffx)
                {
                    dir = warthog::jps3D::WEST;
                }
                else // diffz == diffx
                {
                    dir = warthog::jps3D::UPWEST;
                }
            }
            else
            {
                dir = warthog::jps3D::UP;
            }
        }
        else if(y2 < y)
        {
            if(x2 == x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy)
                {
                    dir = warthog::jps3D::UP;
                }
                else if(diffz < diffy)
                {
                    dir = warthog::jps3D::NORTH;
                }
                else // diffz == diffy
                {
                    dir = warthog::jps3D::UPNORTH;
                }
            }
            else if(x2 < x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy && diffz > diffx)
                {
                    dir = warthog::jps3D::UP;
                }
                else if(diffy > diffx && diffy > diffz)
                {
                    dir = warthog::jps3D::NORTH;
                }
                else if(diffx > diffy && diffx > diffz)
                {
                    dir = warthog::jps3D::WEST;
                }
                else if(diffz > diffy && diffz == diffx)
                {
                    dir = warthog::jps3D::UPWEST;
                }
                else if(diffz > diffx && diffz == diffy)
                {
                    dir = warthog::jps3D::UPNORTH;
                }
                else if(diffy > diffz && diffy == diffx)
                {
                    dir = warthog::jps3D::NORTHWEST;
                }
                else // difx = diffy = diffz
                {
                    dir = warthog::jps3D::UPNORTHWEST;
                }
            }
            else // x2 > x
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy && diffz > diffx)
                {
                    dir = warthog::jps3D::UP;
                }
                else if(diffy > diffx && diffy > diffz)
                {
                    dir = warthog::jps3D::NORTH;
                }
                else if(diffx > diffy && diffx > diffz)
                {
                    dir = warthog::jps3D::EAST;
                }
                else if(diffz > diffy && diffz == diffx)
                {
                    dir = warthog::jps3D::UPEAST;
                }
                else if(diffz > diffx && diffz == diffy)
                {
                    dir = warthog::jps3D::UPNORTH;
                }
                else if(diffy > diffz && diffy == diffx)
                {
                    dir = warthog::jps3D::NORTHEAST;
                }
                else // difx = diffy = diffz
                {
                    dir = warthog::jps3D::UPNORTHEAST;
                }
            }
        }
        else // y2 > y 
        {
            if(x2 == x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy)
                {
                    dir = warthog::jps3D::UP;
                }
                else if(diffz < diffy)
                {
                    dir = warthog::jps3D::SOUTH;
                }
                else // diffz == diffy
                {
                    dir = warthog::jps3D::UPSOUTH;
                }
            }
            else if(x2 < x)
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy && diffz > diffx)
                {
                    dir = warthog::jps3D::UP;
                }
                else if(diffy > diffx && diffy > diffz)
                {
                    dir = warthog::jps3D::SOUTH;
                }
                else if(diffx > diffy && diffx > diffz)
                {
                    dir = warthog::jps3D::WEST;
                }
                else if(diffz > diffy && diffz == diffx)
                {
                    dir = warthog::jps3D::UPWEST;
                }
                else if(diffz > diffx && diffz == diffy)
                {
                    dir = warthog::jps3D::UPSOUTH;
                }
                else if(diffy > diffz && diffy == diffx)
                {
                    dir = warthog::jps3D::SOUTHWEST;
                }
                else // difx = diffy = diffz
                {
                    dir = warthog::jps3D::UPSOUTHWEST;
                }
            }
            else // x2 > x
            {
                // additional check for intermediate jumpnode pruning
                if(diffz > diffy && diffz > diffx)
                {
                    dir = warthog::jps3D::UP;
                }
                else if(diffy > diffx && diffy > diffz)
                {
                    dir = warthog::jps3D::SOUTH;
                }
                else if(diffx > diffy && diffx > diffz)
                {
                    dir = warthog::jps3D::EAST;
                }
                else if(diffz > diffy && diffz == diffx)
                {
                    dir = warthog::jps3D::UPEAST;
                }
                else if(diffz > diffx && diffz == diffy)
                {
                    dir = warthog::jps3D::UPSOUTH;
                }
                else if(diffy > diffz && diffy == diffx)
                {
                    dir = warthog::jps3D::SOUTHEAST;
                }
                else // difx = diffy = diffz
                {
                    dir = warthog::jps3D::UPSOUTHEAST;
                }
            }
        }
    }
    assert(dir != warthog::jps3D::NONE);
    return dir;
}