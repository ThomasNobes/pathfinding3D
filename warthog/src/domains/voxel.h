#ifndef WARTHOG_VOXEL_H
#define WARTHOG_VOXEL_H

// domains/voxel.h
//
// A place for voxel-related curios
//
// @author: dharabor, tnobes
// @created: 2024-04-10
//

#include <boost/multiprecision/cpp_int.hpp>

namespace warthog
{

namespace voxel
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


// JPS large bitmasks (over 64bit)
inline void
inner_store_large_num(uint8_t tiles[9], uint8_t given[9])
{
    tiles[0] = given[0];
    tiles[1] = given[1];
    tiles[2] = given[2];
    tiles[3] = given[3];
    tiles[4] = given[4];
    tiles[5] = given[5];
    tiles[6] = given[6];
    tiles[7] = given[7];
    tiles[8] = given[8];
}

inline boost::multiprecision::uint128_t 
store_large_num(uint8_t large_num[9])
{
    boost::multiprecision::uint128_t tiles;
    inner_store_large_num((uint8_t*)&tiles, large_num);    
    return tiles;
}

// below integers store respective bitmasks for checking 3D movement validity

// 55556405003242636032
    // tiles[8] tiles[7] tiles[6] tiles[5] tiles[4] tiles[3] tiles[2] tiles[1] tiles[0]
    // 00000011 00000011 00000000 00000000 00000000 00000000 00000011 00000011 00000000 
static uint8_t num_components1[9] = {0, 3, 3, 0, 0, 0, 0, 3, 3};
static const boost::multiprecision::uint128_t lnum_USW_wc = store_large_num(num_components1);

// 37037603335495090688
    // tiles[8] tiles[7] tiles[6] tiles[5] tiles[4] tiles[3] tiles[2] tiles[1] tiles[0]
    // 00000010 00000010 00000000 00000000 00000000 00000000 00000010 00000010 00000000
static uint8_t num_components3[9] = {0, 2, 2, 0, 0, 0, 0, 2, 2};
static const boost::multiprecision::uint128_t lnum_US_wc = store_large_num(num_components3);


// 111112810006485272064
    // tiles[8] tiles[7] tiles[6] tiles[5] tiles[4] tiles[3] tiles[2] tiles[1] tiles[0]
    // 00000110 00000110 00000000 00000000 00000000 00000000 00000110 00000110 00000000
static uint8_t num_components4[9] = {0, 6, 6, 0, 0, 0, 0, 6, 6};
static const boost::multiprecision::uint128_t lnum_USE_wc = store_large_num(num_components4);

}

}

#endif
