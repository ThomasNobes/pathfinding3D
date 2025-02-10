#include "constants.h"
#include "gridmap.h"
#include "jps.h"
#include "online_jump_point_locator2.h"
#include "xy_graph.h"

// computes the forced neighbours of a node.
// for a neighbour to be forced we must check that 
// (a) the alt path from the parent is blocked and
// (b) the neighbour is not an obstacle.
// if the test succeeds, we set a bit to indicate 
// the direction from the current node (tiles[4])
// to the forced neighbour.
//
// @return an integer value whose lower 8 bits indicate
// the directions of forced neighbours
//
// NB: the first 3 bits of the first 3 bytes of @param tiles represent
// a 3x3 block of nodes. the current node is at the centre of
// the block.
// its NW neighbour is bit 0
// its N neighbour is bit 1
// its NE neighbour is bit 2
// its W neighbour is bit 8
// ...
// its SE neighbour is bit 18 
// There are optimisations below that use bitmasks in order
// to speed up forced neighbour computation. 
// We use the revised forced neighbour rules described in
// [Harabor and Grastien, The JPS Pathfinding System, SoCS, 2012]
// These rules do not allow diagonal transitions that cut corners.
uint32_t
warthog::jps::compute_forced(warthog::jps::direction d, uint32_t tiles)
{
	// NB: to avoid branching statements, bit operations are
	// used below to determine which neighbours are traversable
    // and which are obstacles
	uint32_t ret = 0;
	switch(d)
	{
		case warthog::jps::NORTH:
        {
            bool branch_w = ((tiles & 65792) == 256);
            if(branch_w)
            {
                ret |= ((uint32_t)branch_w << 3); // force west
                ret |= ((tiles & 65795) == 259) << 5; // force northwest
            }

            bool branch_e = ((tiles & 263168) == 1024);
            if(branch_e)
            {
                ret |= ((uint32_t)branch_e << 2); // force east
                ret |= ((tiles & 263174) == 1030) << 4; // force northeast
            }
			break;
        }
		case warthog::jps::SOUTH:
        {
            bool branch_w = ((tiles & 257) == 256);
            if(branch_w)
            {
                ret |= ((uint32_t)branch_w << 3); // force west
                ret |= ((tiles & 196865) == 196864) << 7; // force southwest
            }

            bool branch_e = ((tiles & 1028) == 1024);
            if(branch_e)
            {
                ret |= ((uint32_t)branch_e << 2); // force east
                ret |= ((tiles & 394244) == 394240) << 6; // force southeast
            }
            break;
        }
		case warthog::jps::EAST:
        {
            bool branch_n = ((tiles & 3) == 2);
            if (branch_n)
            {
                ret |= ((uint32_t)branch_n); // force north
                ret |= ((tiles & 1031) == 1030) << 4; // force northeast
            }            

            bool branch_s = ((tiles & 196608) == 131072);
            if (branch_s)
            {
                ret |= ((uint32_t)branch_s << 1); // force south
                ret |= ((tiles & 459776) == 394240) << 6; // force southeast
            }
			break;
        }
		case warthog::jps::WEST:
        {
            bool branch_n = ((tiles & 6) == 2);
            if (branch_n)
            {
                ret |= ((uint32_t)branch_n); // force north
                ret |= ((tiles & 263) == 259) << 5; // force northwest
            }

            bool branch_s = ((tiles & 393216) == 131072);
            if (branch_s)
            {
                ret |= ((uint32_t)branch_s << 1); // force south
                ret |= ((tiles & 459008) == 196864) << 7; // force southwest
            }
			break;
        }
		default:
			break;
	}
	return ret;
}

// Computes the natural neighbours of a node. 
//
// NB: the first 3 bits of the first 3 bytes of @param tiles represent
// a 3x3 block of nodes. the current node is at the centre of
// the block.
// its NW neighbour is bit 0
// its N neighbour is bit 1
// its NE neighbour is bit 2
// its W neighbour is bit 8
// ...
// its SE neighbour is bit 18 
// There are optimisations below that use bitmasks in order
// to speed up forced neighbour computation. 
uint32_t 
warthog::jps::compute_natural(warthog::jps::direction d, uint32_t tiles)
{
	// In the shift operations below the constant values
	// correspond to bit offsets for warthog::jps::direction
	uint32_t ret = 0;
	switch(d)
	{
		case warthog::jps::NORTH:
			ret |= (uint32_t)((tiles & 2) == 2) << 0;
			break;
		case warthog::jps::SOUTH:
			ret |= (uint32_t)((tiles & 131072) == 131072) << 1;
			break;
		case warthog::jps::EAST: 
			ret |= (uint32_t)((tiles & 1024) == 1024) << 2;
			break;
		case warthog::jps::WEST:
			ret |= (uint32_t)((tiles & 256) == 256) << 3;
			break;
		case warthog::jps::NORTHWEST:
			ret |= (uint32_t)((tiles & 2) == 2) << 0;
			ret |= (uint32_t)((tiles & 256) == 256) << 3;
			ret |= (uint32_t)((tiles & 259) == 259) << 5;
			break;
		case warthog::jps::NORTHEAST:
			ret |= (uint32_t)((tiles & 2) == 2) << 0;
			ret |= (uint32_t)((tiles & 1024) == 1024) << 2;
			ret |= (uint32_t)((tiles & 1030) == 1030) << 4;
			break;
		case warthog::jps::SOUTHWEST:
			ret |= (uint32_t)((tiles & 131072) == 131072) << 1;
			ret |= (uint32_t)((tiles & 256) == 256) << 3;
			ret |= (uint32_t)((tiles & 196864) == 196864) << 7;
			break;
		case warthog::jps::SOUTHEAST:
			ret |= (uint32_t)((tiles & 131072) == 131072) << 1;
			ret |= (uint32_t)((tiles & 1024) == 1024) << 2;
			ret |= (uint32_t)((tiles & 394240) == 394240) << 6;
			break;
		default:
			ret |= (uint32_t)((tiles & 2) == 2) << 0;
			ret |= (uint32_t)((tiles & 131072) == 131072) << 1;
			ret |= (uint32_t)((tiles & 1024) == 1024) << 2;
			ret |= (uint32_t)((tiles & 256) == 256) << 3;
			ret |= (uint32_t)((tiles & 259) == 259) << 5;
			ret |= (uint32_t)((tiles & 1030) == 1030) << 4;
			ret |= (uint32_t)((tiles & 196864) == 196864) << 7;
			ret |= (uint32_t)((tiles & 394240) == 394240) << 6;
			break;
	}
	return ret;
}

uint32_t
warthog::jps::compute_forced_cc(warthog::jps::direction d, uint32_t tiles)
{
	// NB: to avoid branching statements, bit operations are
	// used below to determine which neighbours are traversable
    // and which are obstacles
	uint32_t ret = 0;
	switch(d)
	{
		case warthog::jps::NORTH:
        {
            uint32_t branch_nw = ((tiles & 259) == 3); // W blocked, NW & N free
            ret |= (branch_nw << 5); // force northwest

            uint32_t branch_ne = ((tiles & 1030) == 6); // E blocked, NE & N free
            ret |= (branch_ne << 4); // force northeast
			break;
        }
		case warthog::jps::SOUTH:
        {
            uint32_t branch_sw = ((tiles & 196864) == 196608); // W blocked, SW & S free
            ret |= (branch_sw << 7); // force southwest

            uint32_t branch_se = ((tiles & 394240) == 393216); // E blocked, SE & S free
            ret |= (branch_se << 6); // force southeast
            break;
        }
		case warthog::jps::EAST:
        {
			uint32_t branch_ne = ((tiles & 1030) == 1028); // N blocked, NE & E free
            ret |= (branch_ne << 4); // force northeast

            uint32_t branch_se= ((tiles & 394240) == 263168); // S blocked, SE & E free
            ret |= (branch_se << 6); // force southeast
			break;
        }
		case warthog::jps::WEST:
        {
            uint32_t force_nw = ((tiles & 259) == 257); // N blocked, NW & W free
            ret |= (force_nw << 5); // force northwest

			uint32_t force_sw = ((tiles & 196864) == 65792); // S blocked, SW & W free
            ret |= (force_sw << 7); // force southwest
			break;
        }
        case warthog::jps::NORTHEAST:
        {
            uint32_t branch_nw = ((tiles & 259) == 2); // W blocked, N & NW free
            ret |= (branch_nw << 5); // force northwest

            uint32_t branch_se = ((tiles & 394240) == 263168); // S blocked, SE & E free
            ret |= (branch_se << 6); // force southeast
            break;
        }
        case warthog::jps::NORTHWEST:
        {
            uint32_t branch_ne = ((tiles & 1030) == 6); // E blocked, N & NE free
            ret |= (branch_ne << 4); // force northeast

            uint32_t branch_sw = ((tiles & 196864) == 65792); // S blocked, W & SW free
            ret |= (branch_sw << 7); // force southwest
            break;
        }
        case warthog::jps::SOUTHEAST:
        {
            uint32_t branch_ne = ((tiles & 1030) == 1028); // N blocked, NE & E free
            ret |= (branch_ne << 4); // force northeast

            uint32_t branch_sw = ((tiles & 196864) == 196608); // W blocked, S & SW free
            ret |= (branch_sw << 7); // force southwest
            break;
        }
        case warthog::jps::SOUTHWEST:
        {
            uint32_t branch_nw = ((tiles & 259) == 257); // N blocked, NW & W free
            ret |= (branch_nw << 5); // force northwest

            uint32_t branch_se = ((tiles & 394240) == 393216); // S blocked, SE & E free
            ret |= (branch_se << 6); // force southeast
            break;
        }
		default:
			break;
	}
	return ret;
}

// Computes the natural neighbours of a node. 
//
// NB: the first 3 bits of the first 3 bytes of @param tiles represent
// a 3x3 block of nodes. the current node is at the centre of
// the block.
// its NW neighbour is bit 0
// its N neighbour is bit 1
// its NE neighbour is bit 2
// its W neighbour is bit 8
// ...
// its SE neighbour is bit 18 
// There are optimisations below that use bitmasks in order
// to speed up forced neighbour computation. 
uint32_t 
warthog::jps::compute_natural_cc(warthog::jps::direction d, uint32_t tiles)
{
	// In the shift operations below the constant values
	// correspond to bit offsets for warthog::jps::direction
	uint32_t ret = 0;
	switch(d)
	{
		case warthog::jps::NORTH:
			ret |= (uint32_t)((tiles & 2) == 2) << 0;
			break;
		case warthog::jps::SOUTH:
			ret |= (uint32_t)((tiles & 131072) == 131072) << 1;
			break;
		case warthog::jps::EAST: 
			ret |= (uint32_t)((tiles & 1024) == 1024) << 2;
			break;
		case warthog::jps::WEST:
			ret |= (uint32_t)((tiles & 256) == 256) << 3;
			break;
		case warthog::jps::NORTHWEST:
			ret |= (uint32_t)((tiles & 2) == 2) << 0;
			ret |= (uint32_t)((tiles & 256) == 256) << 3;
			ret |= (uint32_t)((tiles & 3) == 3) << 5; // N, NW free
			ret |= (uint32_t)((tiles & 257) == 257) << 5; // W, NW free
			break;
		case warthog::jps::NORTHEAST:
			ret |= (uint32_t)((tiles & 2) == 2) << 0;
			ret |= (uint32_t)((tiles & 1024) == 1024) << 2;
			ret |= (uint32_t)((tiles & 6) == 6) << 4; // N, NE free
			ret |= (uint32_t)((tiles & 1028) == 1028) << 4; // E, NE free
			break;
		case warthog::jps::SOUTHWEST:
			ret |= (uint32_t)((tiles & 131072) == 131072) << 1;
			ret |= (uint32_t)((tiles & 256) == 256) << 3;
			ret |= (uint32_t)((tiles & 196608) == 196608) << 7; // S, SW free
			ret |= (uint32_t)((tiles & 65792) == 65792) << 7; // W, SW free
			break;
		case warthog::jps::SOUTHEAST:
			ret |= (uint32_t)((tiles & 131072) == 131072) << 1;
			ret |= (uint32_t)((tiles & 1024) == 1024) << 2;
			ret |= (uint32_t)((tiles & 393216) == 393216) << 6; // S, SE free
			ret |= (uint32_t)((tiles & 263168) == 263168) << 6; // E, SE free
			break;
		default:
			ret |= (uint32_t)((tiles & 2) == 2) << 0; // N
			ret |= (uint32_t)((tiles & 131072) == 131072) << 1; // S
			ret |= (uint32_t)((tiles & 1024) == 1024) << 2; // E
			ret |= (uint32_t)((tiles & 256) == 256) << 3; // W
			ret |= (uint32_t)((tiles & 3) == 3) << 5; // N, NW free
			ret |= (uint32_t)((tiles & 257) == 257) << 5; // W, NW free
			ret |= (uint32_t)((tiles & 6) == 6) << 4; // N, NE free
			ret |= (uint32_t)((tiles & 1028) == 1028) << 4; // E, NE free
			ret |= (uint32_t)((tiles & 196608) == 196608) << 7; // S, SW free
			ret |= (uint32_t)((tiles & 65792) == 65792) << 7; // W, SW free
			ret |= (uint32_t)((tiles & 393216) == 393216) << 6; // S, SE free
			ret |= (uint32_t)((tiles & 263168) == 263168) << 6; // E, SE free
			break;
	}
	return ret;
}

warthog::graph::xy_graph*
warthog::jps::create_jump_point_graph(warthog::gridmap* gm) 
{
    warthog::graph::xy_graph* graph = new warthog::graph::xy_graph();
    warthog::jps::online_jump_point_locator2 jpl(gm);
    uint32_t mapwidth = gm->header_width();
    uint32_t mapheight = gm->header_height();
    std::unordered_map<uint32_t, uint32_t> id_map;

    // add nodes to graph
    for(uint32_t y = 0; y < mapheight; y++)
    {
        for(uint32_t x = 0; x < mapwidth; x++)
        {
            uint32_t from_id = gm->to_padded_id(y*mapwidth+x);
            if(!gm->get_label(gm->to_padded_id(x, y))) { continue; } 

            uint32_t w_id = from_id - 1;
            uint32_t e_id = from_id + 1;
            uint32_t s_id = from_id + gm->width();
            uint32_t n_id = from_id - gm->width();
            uint32_t nw_id = (from_id - gm->width()) - 1;
            uint32_t ne_id = (from_id - gm->width()) + 1;
            uint32_t sw_id = (from_id + gm->width()) - 1;
            uint32_t se_id = (from_id + gm->width()) + 1;
            
            // detect all corner turning points (== jump points) 
            // and add them to the jump point graph
            uint32_t tiles;
            gm->get_neighbours(from_id, (uint8_t*)&tiles);
            if( (!gm->get_label(nw_id) && 
                    gm->get_label(w_id) && gm->get_label(n_id)) ||
                (!gm->get_label(ne_id) && 
                    gm->get_label(e_id) && gm->get_label(n_id)) ||
                (!gm->get_label(se_id) && 
                    gm->get_label(e_id) && gm->get_label(s_id)) ||
                (!gm->get_label(sw_id) && 
                    gm->get_label(w_id) && gm->get_label(s_id)) )
            {
                uint32_t graph_id = graph->add_node((int32_t)x, (int32_t)y);
                id_map.insert(
                        std::pair<uint32_t, uint32_t>(from_id, graph_id));
            }
        }
    }

    // add edges to graph
    for(uint32_t from_id = 0; from_id < graph->get_num_nodes(); from_id++)
    {
        int32_t x, y;
        graph->get_xy(from_id, x, y);
        uint32_t gm_id = gm->to_padded_id((uint32_t)y*mapwidth+(uint32_t)x);
        warthog::graph::node* from = graph->get_node(from_id);

        for(uint32_t i = 0; i < 8; i++)
        {
            warthog::jps::direction d = (warthog::jps::direction)(1 << i);
            std::vector<uint32_t> jpoints;
            std::vector<double> jcosts;
            jpl.jump(d, gm_id, warthog::INF32, jpoints, jcosts);
            for(uint32_t idx = 0; idx < jpoints.size(); idx++)
            {
                uint32_t jp_id = jpoints[idx] & ((1 << 24) - 1);
                //warthog::jps::direction d = (warthog::jps::direction)(jpoints[idx] >> 24);
                std::unordered_map<uint32_t, uint32_t>::iterator it_to_id; 
                it_to_id = id_map.find(jp_id);
                assert(it_to_id != id_map.end());
                uint32_t to_id = it_to_id->second;
                warthog::graph::node* to = graph->get_node(to_id);
                from->add_outgoing(warthog::graph::edge(to_id, (uint32_t)jcosts[idx]));
                to->add_outgoing(warthog::graph::edge(from_id, (uint32_t)jcosts[idx]));
            }
        }
    }
    return graph;
}

warthog::gridmap*
warthog::jps::create_corner_map(warthog::gridmap* gm)
{
    uint32_t mapwidth = gm->header_width();
    uint32_t mapheight = gm->header_height();
    warthog::gridmap* corner_map = new warthog::gridmap(mapheight, mapwidth);

    // add nodes to graph
    for(uint32_t y = 0; y < mapheight; y++)
    {
        for(uint32_t x = 0; x < mapwidth; x++)
        {
            uint32_t from_id = gm->to_padded_id(y*mapwidth+x);
            if(!gm->get_label(from_id)) { continue; } 

            uint32_t w_id = from_id - 1;
            uint32_t e_id = from_id + 1;
            uint32_t s_id = from_id + gm->width();
            uint32_t n_id = from_id - gm->width();
            uint32_t nw_id = (from_id - gm->width()) - 1;
            uint32_t ne_id = (from_id - gm->width()) + 1;
            uint32_t sw_id = (from_id + gm->width()) - 1;
            uint32_t se_id = (from_id + gm->width()) + 1;
            
            // detect all corner turning points (== jump points) 
            // and add them to the jump point graph
            uint32_t tiles;
            gm->get_neighbours(from_id, (uint8_t*)&tiles);
            if( (!gm->get_label(nw_id) && 
                    gm->get_label(w_id) && gm->get_label(n_id)) ||
                (!gm->get_label(ne_id) && 
                    gm->get_label(e_id) && gm->get_label(n_id)) ||
                (!gm->get_label(se_id) && 
                    gm->get_label(e_id) && gm->get_label(s_id)) ||
                (!gm->get_label(sw_id) && 
                    gm->get_label(w_id) && gm->get_label(s_id)) )
            {
                corner_map->set_label(from_id, true);
            }
        }
    }
    return corner_map;
}

