#ifndef WARTHOG_VOXEL_HEURISTIC_H
#define WARTHOG_VOXEL_HEURISTIC_H

// voxel_heuristic3D.h
//
// Analogue of the Octile Distance heuristic but for 26C grids.
//
// @author: dharabor, tnobes
// @created: 10/04/2022
//

#include "constants.h"
#include "helpers.h"

#include <cstdlib>

namespace warthog
{

class voxel_heuristic
{
	public:
		voxel_heuristic(uint32_t mapwidth, uint32_t mapheight, uint32_t mapdepth)
			: mapwidth_(mapwidth), mapheight_(mapheight), hscale_(1.0)
			{ }

		~voxel_heuristic() { }

		inline double
		h(int32_t x, int32_t y, int32_t z, int32_t x2, int32_t y2, int32_t z2)
		{
			// NB: precision loss when warthog::cost_t is an integer
			int32_t dx = abs(x-x2);
			int32_t dy = abs(y-y2);
			int32_t dz = abs(z-z2);
			int32_t delta_min, delta_mid, delta_max;
			if(dx < dy)
			{
				if(dx < dz)
				{
					delta_min = dx;
					if(dy < dz)
					{
						delta_mid = dy;
						delta_max = dz;
					}
					else
					{
						delta_mid = dz;
						delta_max = dy;
					}
				}
				else
				{
					delta_min = dz;
					delta_mid = dx;
					delta_max = dy;
				}
			}
			else // dy < dx
			{
				if(dy < dz)
				{
					delta_min = dy;
					if(dx < dz)
					{
						delta_mid = dx;
						delta_max = dz;
					}
					else
					{
						delta_mid = dz;
						delta_max = dx;
					}
				}
				else
				{
					delta_min = dz;
					delta_mid = dy;
					delta_max = dx;
				}
			}
			return ((warthog::DBL_ROOT_THREE - warthog::DBL_ROOT_TWO) * delta_min +
					(warthog::DBL_ROOT_TWO - warthog::DBL_ONE) * delta_mid +
					delta_max) * hscale_;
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
		double hscale_;
};

}

#endif

