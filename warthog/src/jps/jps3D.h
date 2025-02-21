#ifndef WARTHOG_JPS3D_H
#define WARTHOG_JPS3D_H

// jps3D.h
//
// This file contains the namespace for common definitions
// required by the various classes that use Jump Points in 3D.
// Note that by default, corner-cutting is disallowed.
//
// For details see:
// [D Harabor and A Grastien, The JPS+ Pathfinding System, SoCS, 2012]
// [Nobes T. et. al., 2022, JPS in 3D, SoCS]
//
// @author: dharabor, tnobes
// @created: 10/04/2022
//

#include "forward.h"
#include "helpers.h"

#include "stdint.h"
#include <boost/multiprecision/cpp_int.hpp>

namespace warthog
{

namespace jps3D
{

typedef enum
{
	NONE = 0,                   // 00000000 00000000 00000000 00000000
	NORTH = 1,                  // 00000000 00000000 00000000 00000001
	SOUTH = 2,                  // 00000000 00000000 00000000 00000010
	EAST = 4,                   // 00000000 00000000 00000000 00000100
	WEST = 8,                   // 00000000 00000000 00000000 00001000
	NORTHEAST = 16,             // 00000000 00000000 00000000 00010000
	NORTHWEST = 32,             // 00000000 00000000 00000000 00100000
	SOUTHEAST = 64,             // 00000000 00000000 00000000 01000000
	SOUTHWEST = 128,            // 00000000 00000000 00000000 10000000

	DOWN = 256,                 // 00000000 00000000 00000001 00000000
	DOWNNORTH = 512,            // 00000000 00000000 00000010 00000000
	DOWNSOUTH = 1024,           // 00000000 00000000 00000100 00000000
	DOWNEAST = 2048,            // 00000000 00000000 00001000 00000000
	DOWNWEST = 4096,            // 00000000 00000000 00010000 00000000
	DOWNNORTHEAST = 8192,       // 00000000 00000000 00100000 00000000
	DOWNNORTHWEST = 16384,      // 00000000 00000000 01000000 00000000
	DOWNSOUTHEAST = 32768,      // 00000000 00000000 10000000 00000000
	DOWNSOUTHWEST = 65536,      // 00000000 00000001 00000000 00000000

	UP = 131072,                // 00000000 00000010 00000000 00000000
	UPNORTH = 262144,           // 00000000 00000100 00000010 00000000
	UPSOUTH = 524288,           // 00000000 00001000 00000000 00000000
	UPEAST = 1048576,           // 00000000 00010000 00000000 00000000
	UPWEST = 2097152,           // 00000000 00100000 00000000 00000000
	UPNORTHEAST = 4194304,      // 00000000 01000000 00000000 00000000
	UPNORTHWEST = 8388608,      // 00000000 10000000 00000000 00000000
	UPSOUTHEAST = 16777216,     // 00000001 00000000 00000000 00000000
	UPSOUTHWEST = 33554432,     // 00000010 00000000 00000000 00000000

	ALL = 67108864,             // 00000100 00000000 00000000 00000000
} direction;

typedef enum
{
	SHIFT_N = 0,
	SHIFT_S = 1,
	SHIFT_E = 2,
	SHIFT_W = 3,
	SHIFT_NE = 4,
	SHIFT_NW = 5,
	SHIFT_SE = 6,
	SHIFT_SW = 7,

	SHIFT_D = 8,
	SHIFT_DN = 9,
	SHIFT_DS = 10,
	SHIFT_DE = 11,
	SHIFT_DW = 12,
	SHIFT_DNE = 13,
	SHIFT_DNW = 14,
	SHIFT_DSE = 15,
	SHIFT_DSW = 16,

	SHIFT_U = 17,
	SHIFT_UN = 18,
	SHIFT_US = 19,
	SHIFT_UE = 20,
	SHIFT_UW = 21,
	SHIFT_UNE = 22,
	SHIFT_UNW = 23,
	SHIFT_USE = 24,
	SHIFT_USW = 25,
} shift;

// defines locations of directions in neighbours tile
// key positions are in the first 3 bits of each byte.
// See voxelmap.h get_neighbours for details.
typedef enum
{
	NW = 0,
	N = 1,
	NE = 2,
    
    W = 8,
    C = 9,
    E = 10,
    
    SW = 16,
    S = 17,
    SE = 18,
    
    DNW = 24,
    DN = 25,
    DNE = 26,
    
    DW = 32,
    D = 33,
    DE = 34,
    
    DSW = 40,
    DS = 41,
    DSE = 42,
    
    UNW = 48,
    UN = 49,
    UNE = 50,
    
    UW = 56,
    U = 57,
    UE = 58,
    
    USW = 64,
    US = 65,
    USE = 66
} dmask;

typedef
const std::vector<warthog::jps3D::dmask> vmask;

// The following constexpr function converts a 
// series of directions into a corresponding bitmask.
// E.g. {N, W, D, UE} -> 00000000 00010000 00000001 00001001
// Compare with jps3D.h direction enum.
// NB: find and replace regex: (use $1 for replace)
//      dbm\(vmask\(\{(([A-Z]){1,3}(, ([A-Z]){1,3})*)\}\)\)\)  
constexpr boost::multiprecision::uint128_t
dbm(const vmask& dir_shifts)
{
    boost::multiprecision::uint128_t bitmask = 0;
    for (warthog::jps3D::dmask shift : dir_shifts)
    {
        bitmask |= ((boost::multiprecision::uint128_t)1 << (int)shift);
    }
    return bitmask;
}

// Computes the set of "forced" directions in which to search for jump points
// from a given location (x, y, z).
// A neighbour is forced if it cannot be proven that there is at least one
// alternative optimal path that does not pass through the node (x, y, z).
uint32_t
compute_forced(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles);

// Computes the set of "natural" neighbours for a given location (x, y, z).
uint32_t
compute_natural(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles);

// Computes all successors (forced \union natural) of a node (x, y, z).
// This function is specialised for uniform cost grid maps.
//
// @param d: the direction of travel used to reach (x, y, z)
// @param tiles: the 3x3x3 square of cells having (x, y, z) at its centre.
//
// @return an integer representing the set of forced directions.
// Each of the first 26 bits of the returned value, when set, correspond to a
// direction, as defined in warthog::jps3D::direction
inline uint32_t
compute_successors(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles)
{
	return warthog::jps3D::compute_forced(d, tiles) |
		warthog::jps3D::compute_natural(d, tiles);
}

// These rules ALLOW diagonal transitions that cut corners.
uint32_t
compute_forced_cc(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles);

// These rules ALLOW diagonal transitions that cut corners.
uint32_t
compute_natural_cc(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles);

// These rules ALLOW diagonal transitions that cut corners.
inline uint32_t
compute_successors_cc(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles)
{
	return warthog::jps3D::compute_forced_cc(d, tiles) |
		warthog::jps3D::compute_natural_cc(d, tiles);
}

// Modified rules for a 6-connected voxel map.
uint32_t
compute_forced_6c(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles);

// Modified rules for a 6-connected voxel map.
uint32_t
compute_natural_6c(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles);

// Computes all the natural and forced directions of a node (x, y, z)
// This function is specialised for 6-connected uniform cost voxel maps.
//
// @param d: the direction of travel used to reach (x, y, z)
// @param tiles: the 3x3x3 cube of cells having (x, y, z) at its centre.
//
// @return an integer representing the set of forced and natural directions.
// The bits of the lowest byte, when set, each correspond to a specific direction,
// as defined in warthog::jps::directioninline uint32_t
inline uint32_t
compute_successors_6c(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles)
{
	uint32_t retval = 0;
	switch(d)
	{
		case warthog::jps3D::UP:
		{
			// all natural, nothing forced
			retval =
				warthog::jps3D::UP |
				warthog::jps3D::NORTH | warthog::jps3D::SOUTH |
				warthog::jps3D::EAST | warthog::jps3D::WEST;
			break;
		}
		case warthog::jps3D::DOWN:
		{
			// all natural, nothing forced
			retval =
				warthog::jps3D::DOWN |
				warthog::jps3D::NORTH | warthog::jps3D::SOUTH |
				warthog::jps3D::EAST | warthog::jps3D::WEST;
			break;
		}
		case warthog::jps3D::NORTH:
		{
			// natural
			retval =
				warthog::jps3D::NORTH |
				warthog::jps3D::EAST | warthog::jps3D::WEST;

			// forced
			if((tiles & 2207613190144) == 8589934592) // Down of p is blocked
			{
				retval |= (warthog::jps3D::DOWN);
			}
			if((tiles & warthog::lnum_US_forcedN) == 144115188075855872) // Up of p is blocked
			{
				retval |= (warthog::jps3D::UP);
			}
			break;
		}
		case warthog::jps3D::SOUTH:
		{
			// natural
			retval =
				warthog::jps3D::SOUTH |
				warthog::jps3D::EAST | warthog::jps3D::WEST;

			// forced
			if((tiles & 8623489024) == 8589934592) // Down of p is blocked
			{
				retval |= (warthog::jps3D::DOWN);
			}
			if((tiles & 144678138029277184) == 144115188075855872) // Up of p is blocked
			{
				retval |= (warthog::jps3D::UP);
			}
			break;
		}
		case warthog::jps3D::EAST:
		{
			// natural
			retval = warthog::jps3D::EAST;

			// forced
			if((tiles & 3) == 2) // North of p is blocked
			{
				retval |= (warthog::jps3D::NORTH);
			}
			if((tiles & 196608) == 131072) // South of p is blocked
			{
				retval |= (warthog::jps3D::SOUTH);
			}
			if((tiles & 12884901888) == 8589934592) // Down of p is blocked
			{
				retval |= (warthog::jps3D::DOWN);
			}
			if((tiles & 216172782113783808) == 144115188075855872) // Up of p is blocked
			{
				retval |= (warthog::jps3D::UP);
			}
			break;
		}
		case warthog::jps3D::WEST:
		{
			// natural
			retval = warthog::jps3D::WEST;

			// forced
			if((tiles & 6) == 2) // North of p is blocked
			{
				retval |= (warthog::jps3D::NORTH);
			}
			if((tiles & 393216) == 131072) // South of p is blocked
			{
				retval |= (warthog::jps3D::SOUTH);
			}
			if((tiles & 25769803776) == 8589934592) // Down of p is blocked
			{
				retval |= (warthog::jps3D::DOWN);
			}
			if((tiles & 432345564227567616) == 144115188075855872) // Up of p is blocked
			{
				retval |= (warthog::jps3D::UP);
			}
			break;
		}
		case warthog::jps3D::NONE:
		{
			// all natural, nothing forced
			retval =
				warthog::jps3D::DOWN | warthog::jps3D::UP |
				warthog::jps3D::NORTH | warthog::jps3D::SOUTH |
				warthog::jps3D::EAST | warthog::jps3D::WEST;
			break;
		}
		default:
			break;
	}
	return retval;
}

}
}

#endif

