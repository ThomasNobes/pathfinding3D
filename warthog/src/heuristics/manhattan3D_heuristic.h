#ifndef WARTHOG_MANHATTAN3D_HEURISTIC_H
#define WARTHOG_MANHATTAN3D_HEURISTIC_H

// manhattan3D_heuristic3D.h
//
// Analogue of the Manhattan Heuristic but for 26C grids.
//
// @author: dharabor, tnobes
// @created: 10/04/2022
//

#include "constants.h"
#include "helpers.h"
#include "jps3D.h"

#include <cstdlib>

namespace warthog
{

class manhattan3D_heuristic
{
	public:
		manhattan3D_heuristic(uint32_t mapwidth, uint32_t mapheight, uint32_t mapdepth)
			: mapwidth_(mapwidth), mapheight_(mapheight), hscale_(1.0)
            {
				dxyz_to_dir_[1][1][0] = warthog::jps3D::DOWN;
				dxyz_to_dir_[1][0][1] = warthog::jps3D::NORTH;
				dxyz_to_dir_[0][1][1] = warthog::jps3D::WEST;
				dxyz_to_dir_[1][1][1] = warthog::jps3D::NONE;
				dxyz_to_dir_[2][1][1] = warthog::jps3D::EAST;
				dxyz_to_dir_[1][2][1] = warthog::jps3D::SOUTH;
				dxyz_to_dir_[1][1][2] = warthog::jps3D::UP;
            }
		~manhattan3D_heuristic() { }

		inline double
		h(int32_t x, int32_t y, int32_t z, int32_t x2, int32_t y2, int32_t z2)
		{
			// NB: precision loss when warthog::cost_t is an integer
			return (abs(x-x2) + abs(y-y2)  + abs(z-z2)) * hscale_;
		}

		inline double
		h(warthog::sn_id_t id, warthog::sn_id_t id2)
		{
			int32_t x, x2;
			int32_t y, y2;
			int32_t z, z2;
			warthog::helpers::index_to_xyz((uint32_t)id, mapwidth_, mapheight_, x, y, z);
			warthog::helpers::index_to_xyz((uint32_t)id2, mapwidth_, mapheight_, x2, y2, z2);
			return this->h(x, y, z, x2, y2, z2);
		}

        double
		h_info(warthog::sn_id_t id, warthog::sn_id_t id2, uint32_t& steps_1,
			uint32_t& steps_root2, uint32_t& steps_root3,
			warthog::jps3D::direction& dir_1, warthog::jps3D::direction& dir_root2,
			warthog::jps3D::direction& dir_root3)
		{
            int32_t x, x2;
			int32_t y, y2;
			int32_t z, z2;
			warthog::helpers::index_to_xyz((uint32_t)id, mapwidth_, mapheight_, x, y, z);
			warthog::helpers::index_to_xyz((uint32_t)id2, mapwidth_, mapheight_, x2, y2, z2);
            int dx, dy, dz, sdx, sdy, sdz;
			sdx = x-x2;
            sdy = y-y2;
            sdz = z-z2;
            dx = abs(sdx);
            dy = abs(sdy);
            dz = abs(sdz);

            // terminology below is borrowed from 26c.
            // logic progresses similarly, but root3 moves are our highest ordering priority,
            // root2 the second, and subsequently straight moves are the lowest priority.
            // for Z > Y > X priority ordering, root3 = Z, root2 = Y, 1 = X.

			// define number of steps in each move type
			steps_root3 = dz;
			steps_root2 = dy;
			steps_1 = dx;
			// define direction of each move type
			dir_root3 = dxyz_to_dir_[pos_neg_flatten(sdx)][pos_neg_flatten(sdy)][pos_neg_flatten(sdz)];
			dir_root2 = dxyz_to_dir_[pos_neg_flatten(sdx)][pos_neg_flatten(sdy)][pos_neg_flatten(sdz)];
			dir_1 = dxyz_to_dir_[pos_neg_flatten(sdx)][pos_neg_flatten(sdy)][pos_neg_flatten(sdz)];
			// return total heuristic estimate of distance
			return (dx + dy + dz) * hscale_;
		}

		inline void
		reduce_sdxyz(int32_t* sd, uint32_t sub_value)
		{
			if((*sd) > 0) { (*sd) -= sub_value; }
			else if((*sd) < 0) { (*sd) += sub_value; }
		}

		inline int
		pos_neg_flatten(int32_t n)
		{
			if(n > 0) { return 2; }
			else if(n < 0) { return 0; }
			else { return 1; }
		}

		inline uint32_t
		get_mapwidth()
		{
			return mapwidth_;
		}

		inline uint32_t
		get_mapheight()
		{
			return mapheight_;
		}

        inline void
		set_hscale(double hscale) { hscale_ = hscale; }

		inline double
		get_hscale() { return hscale_; }

		size_t
		mem() { return sizeof(this); }

	private:
		uint32_t mapwidth_;
		uint32_t mapheight_;
        warthog::jps3D::direction dxyz_to_dir_[3][3][3];
		double hscale_;
};

}

#endif

