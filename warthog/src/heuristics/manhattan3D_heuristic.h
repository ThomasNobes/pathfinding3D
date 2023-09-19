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
            : mapwidth_(mapwidth), mapheight_(mapheight), hscale_(1.0) { }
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

        size_t
        mem() { return sizeof(this); }

    private:
        uint32_t mapwidth_;
        uint32_t mapheight_;
        double hscale_;
};

}

#endif

