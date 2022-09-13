#include "jps6c_iprun_expansion_policy.h"
#include "timer.h"

warthog::jps6c_iprun_expansion_policy::jps6c_iprun_expansion_policy(warthog::voxelmap* map)
    : expansion_policy(map->width()*map->height()*map->depth())
{
	map_ = map;
	jpl_ = new warthog::online_jump_point_locator6c_iprun(map);
	jp_ids_.reserve(100);
}

warthog::jps6c_iprun_expansion_policy::~jps6c_iprun_expansion_policy()
{
	delete jpl_;
}

void 
warthog::jps6c_iprun_expansion_policy::expand(
		warthog::search_node* current, warthog::problem_instance* problem)
{
    reset();
    jp_ids_.clear();
    jp_costs_.clear();

    // compute the direction of travel used to reach the current node.
    uint32_t current_id = (uint32_t)current->get_id();
    uint32_t parent_id = (uint32_t)current->get_parent();
	warthog::jps3D::direction dir_c =
	   	this->compute_direction(parent_id, current_id);
    assert( dir_c == warthog::jps3D::NONE  ||
            dir_c == warthog::jps3D::NORTH || dir_c == warthog::jps3D::SOUTH ||
            dir_c == warthog::jps3D::EAST  || dir_c == warthog::jps3D::WEST ||
            dir_c == warthog::jps3D::UP    || dir_c == warthog::jps3D::DOWN);

	// get the tiles around the current node c
	boost::multiprecision::uint128_t c_tiles = 0;
	map_->get_neighbours(current_id, (uint8_t*)&c_tiles);

    uint32_t nodes_scanned = 0;
    
	// look for jump points in the direction of each natural 
	// and forced neighbour
	uint32_t succ_dirs = warthog::jps3D::compute_successors_6c(dir_c, c_tiles);
    uint32_t goal_id = (uint32_t)problem->target_;
	for(uint32_t i = 0; i < 26; i++)
	{
		warthog::jps3D::direction d = (warthog::jps3D::direction) (1 << i);
		if(succ_dirs & d)
		{
            warthog::timer jumptimer;
			jumptimer.start();
            jpl_->jump(d, current_id, goal_id, jp_ids_, jp_costs_, &nodes_scanned);
            jump_time_ += jumptimer.elapsed_time_micro();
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

void
warthog::jps6c_iprun_expansion_policy::get_xyz(
        warthog::sn_id_t node_id, int32_t& x, int32_t& y, int32_t& z)
{
    map_->to_unpadded_xyz((uint32_t)node_id, (uint32_t&)x, (uint32_t&)y, (uint32_t&)z);
}

warthog::search_node* 
warthog::jps6c_iprun_expansion_policy::generate_start_node(
        warthog::problem_instance* pi)
{ 
    uint32_t max_id = map_->header_width() * map_->header_height() * map_->header_depth();
    if((uint32_t)pi->start_ >= max_id) { return 0; }
    uint32_t padded_id = map_->to_padded_id((uint32_t)pi->start_);
    if(map_->get_label(padded_id) == 0) { return 0; }
    return generate(padded_id);
}

warthog::search_node*
warthog::jps6c_iprun_expansion_policy::generate_target_node(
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
inline warthog::jps3D::direction
warthog::jps6c_iprun_expansion_policy::compute_direction(
        uint32_t n1_id, uint32_t n2_id)
{
    if(n1_id == warthog::GRID_ID_MAX) { return warthog::jps3D::NONE; }

    int32_t x, y, z, x2, y2, z2;
    warthog::helpers::index_to_xyz(n1_id, map_->width(), map_->height(), x, y, z);
    warthog::helpers::index_to_xyz(n2_id, map_->width(), map_->height(), x2, y2, z2);
    warthog::jps3D::direction dir = warthog::jps3D::NONE;

    // if dx != 0, then scan ended in the x-axis.
    if(x2 > x)
    {
        dir = warthog::jps3D::EAST;
    }
    else if(x2 < x)
    {
        dir = warthog::jps3D::WEST;
    }
    else
    {
        // if dx != 0 & dy != 0, then scan ended in the y-axis.
        if(y2 > y)
        {
            dir = warthog::jps3D::SOUTH;
        }
        else if(y2 < y)
        {
            dir = warthog::jps3D::NORTH;
        }
        else
        {
            // if there was only change in the z-axis, we have found the goal
            if(z2 > z)
            {
                dir = warthog::jps3D::UP;
            }
            else if(z2 < z)
            {
                dir = warthog::jps3D::DOWN;
            }
            // else there is no change in any direction: dir = warthog::jps3D::NONE
        }
    }
    assert(dir != warthog::jps3D::NONE);
    return dir;
}