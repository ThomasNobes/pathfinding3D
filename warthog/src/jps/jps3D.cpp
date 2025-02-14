#include "jps3D.h"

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
// a 3x3x3 block of nodes. the current node is at the centre of
// the block.
// its NW neighbour is bit 0
// its N neighbour is bit 1
// its NE neighbour is bit 2
// its W neighbour is bit 8
// ...
// its SE neighbour is bit 18
// ...
// its DNW neighbour is bit 24
// its DSE neighbour is bit 42
// ...
// its UNW neighbour is bit 48
// There are optimisations below that use bitmasks in order
// to speed up forced neighbour computation.
// We use the revised forced neighbour rules described in
// [Nobes T., et. al., JPS in 3D, SoCS, 2022]
// These rules do not allow diagonal transitions that cut corners.
uint32_t
warthog::jps3D::compute_forced(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles)
{
	// NB: to avoid branching statements, shift operations are
	// used below. The values of the shift constants correspond to
	// direction values.
	uint32_t ret = 0;
	switch(d)
	{
		case warthog::jps3D::NORTH:
			// Direct Obstacles
			if((tiles & dbm(vmask({W, SW}))) == dbm(vmask({W}))) // if West of p is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::NORTHWEST |
						warthog::jps3D::UPWEST | warthog::jps3D::DOWNWEST |
						warthog::jps3D::UPNORTHWEST | warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({E, SE}))) == dbm(vmask({E}))) // if East of p is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::NORTHEAST |
						warthog::jps3D::UPEAST | warthog::jps3D::DOWNEAST |
						warthog::jps3D::UPNORTHEAST | warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({D, DS}))) == dbm(vmask({D}))) // if below (Down) oxf p is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNNORTH |
						warthog::jps3D::DOWNEAST | warthog::jps3D::DOWNWEST |
						warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({U, US}))) == dbm(vmask({U}))) // if above (Up) of p is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPNORTH |
						warthog::jps3D::UPEAST | warthog::jps3D::UPWEST |
						warthog::jps3D::UPNORTHEAST | warthog::jps3D::UPNORTHWEST);
			}
			// Diagonal Obstacles
			if((tiles & dbm(vmask({UE, USE}))) == dbm(vmask({UE}))) // if USE is blocked
			{
				ret |= (warthog::jps3D::UPEAST | warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({UW, USW}))) == dbm(vmask({UW}))) // if USW is blocked
			{
				ret |= (warthog::jps3D::UPWEST | warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({DE, DSE}))) == dbm(vmask({DE}))) // if DSE is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST | warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({DW, DSW}))) == dbm(vmask({DW}))) // if DSW is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST | warthog::jps3D::DOWNNORTHWEST);
			}
			break;
		case warthog::jps3D::SOUTH:
			// Direct obstacles
			if((tiles & dbm(vmask({W, NW}))) == dbm(vmask({W}))) // if West of p is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::SOUTHWEST |
						warthog::jps3D::UPWEST | warthog::jps3D::DOWNWEST |
						warthog::jps3D::UPSOUTHWEST | warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({E, NE}))) == dbm(vmask({E}))) // if East of p is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::SOUTHEAST |
						warthog::jps3D::UPEAST | warthog::jps3D::DOWNEAST |
						warthog::jps3D::UPSOUTHEAST | warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({D, DN}))) == dbm(vmask({D}))) // if below (Down) of p is blocked
			{
				ret |= (warthog::jps3D::DOWN| warthog::jps3D::DOWNSOUTH |
						warthog::jps3D::DOWNEAST | warthog::jps3D::DOWNWEST |
						warthog::jps3D::DOWNSOUTHEAST | warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({U, UN}))) == dbm(vmask({U}))) // if above (Up) of p is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPSOUTH |
						warthog::jps3D::UPEAST | warthog::jps3D::UPWEST |
						warthog::jps3D::UPSOUTHEAST | warthog::jps3D::UPSOUTHWEST);
			}
			// Diagonal obstacles
			if((tiles & dbm(vmask({UE, UNE}))) == dbm(vmask({UE}))) // if UNE is blocked
			{
				ret |= (warthog::jps3D::UPEAST | warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({UW, UNW}))) == dbm(vmask({UW}))) // if UNW is blocked
			{
				ret |= (warthog::jps3D::UPWEST | warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({DE, DNE}))) == dbm(vmask({DE}))) // if DNE is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST | warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({DW, DNW}))) == dbm(vmask({DW}))) // if DNW is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST | warthog::jps3D::DOWNSOUTHWEST);
			}
			break;
		case warthog::jps3D::EAST:
			// Direct obstacles
			if((tiles & dbm(vmask({N, NW}))) == dbm(vmask({N}))) // if North of p is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::NORTHEAST |
						warthog::jps3D::UPNORTH | warthog::jps3D::DOWNNORTH |
						warthog::jps3D::UPNORTHEAST | warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({S, SW}))) == dbm(vmask({S}))) // if South of p is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::SOUTHEAST |
						warthog::jps3D::UPSOUTH | warthog::jps3D::DOWNSOUTH|
						warthog::jps3D::UPSOUTHEAST | warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({D, DW}))) == dbm(vmask({D}))) // if below (Down) of p is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNEAST |
						warthog::jps3D::DOWNNORTH | warthog::jps3D::DOWNSOUTH |
						warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({U, UW}))) == dbm(vmask({U}))) // if above (Up) of p is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPEAST |
						warthog::jps3D::UPNORTH | warthog::jps3D::UPSOUTH |
						warthog::jps3D::UPNORTHEAST | warthog::jps3D::UPSOUTHEAST);
			}
			// Diagonal obstacles
			if((tiles & dbm(vmask({UN, UNW}))) == dbm(vmask({UN}))) // if UNW is blocked
			{
				ret |= (warthog::jps3D::UPNORTH | warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({US, USW}))) == dbm(vmask({US}))) // if USW is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH | warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({DN, DNW}))) == dbm(vmask({DN}))) // if DNW is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTH | warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({DS, DSW}))) == dbm(vmask({DS}))) // if DSW is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH | warthog::jps3D::DOWNSOUTHEAST);
			}
			break;
		case warthog::jps3D::WEST:
			// Direct obstacles
			if((tiles & dbm(vmask({N, NE}))) == dbm(vmask({N})))
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::NORTHWEST |
						warthog::jps3D::UPNORTH | warthog::jps3D::DOWNNORTH |
						warthog::jps3D::UPNORTHWEST | warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({S, SE}))) == dbm(vmask({S})))
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::SOUTHWEST |
						warthog::jps3D::UPSOUTH | warthog::jps3D::DOWNSOUTH|
						warthog::jps3D::UPSOUTHWEST | warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({D, DE}))) == dbm(vmask({D})))
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNWEST |
						warthog::jps3D::DOWNNORTH | warthog::jps3D::DOWNSOUTH |
						warthog::jps3D::DOWNNORTHWEST | warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({U})))
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPWEST |
						warthog::jps3D::UPNORTH | warthog::jps3D::UPSOUTH |
						warthog::jps3D::UPNORTHWEST | warthog::jps3D::UPSOUTHWEST);
			}
			// Diagonal obstacles
			if((tiles & dbm(vmask({UN, UNE}))) == dbm(vmask({UN}))) // if UNE is blocked
			{
				ret |= (warthog::jps3D::UPNORTH | warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({US, USE}))) == dbm(vmask({US}))) // if USE is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH | warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({DN, DNE}))) == dbm(vmask({DN}))) // if DNE is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTH | warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({DS, DSE}))) == dbm(vmask({DS}))) // if DSE is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH | warthog::jps3D::DOWNSOUTHWEST);
			}
			break;
		case warthog::jps3D::UP:
			// Direct obstacles
			if((tiles & dbm(vmask({N, DN}))) == dbm(vmask({N}))) // if North of p is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::UPNORTH |
						warthog::jps3D::NORTHEAST | warthog::jps3D::NORTHWEST |
						warthog::jps3D::UPNORTHEAST | warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({E, DE}))) == dbm(vmask({E}))) // if East of p is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::UPEAST |
						warthog::jps3D::NORTHEAST | warthog::jps3D::SOUTHEAST |
						warthog::jps3D::UPNORTHEAST | warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({S, DS}))) == dbm(vmask({S}))) // if South of p is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::UPSOUTH |
						warthog::jps3D::SOUTHEAST | warthog::jps3D::SOUTHWEST |
						warthog::jps3D::UPSOUTHEAST | warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({W, DW}))) == dbm(vmask({W}))) // if West of p is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::UPWEST |
						warthog::jps3D::NORTHWEST | warthog::jps3D::SOUTHWEST |
						warthog::jps3D::UPNORTHWEST | warthog::jps3D::UPSOUTHWEST);
			}
			// Diagonal obstacles
			if((tiles & dbm(vmask({NE, DNE}))) == dbm(vmask({NE}))) // if DNE is blocked
			{
				ret |= (warthog::jps3D::NORTHEAST | warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({NW, DNW}))) == dbm(vmask({NW}))) // if DNW is blocked
			{
				ret |= (warthog::jps3D::NORTHWEST | warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({SE, DSE}))) == dbm(vmask({SE}))) // if DSE is blocked
			{
				ret |= (warthog::jps3D::SOUTHEAST | warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({SW, DSW}))) == dbm(vmask({SW}))) // if DSW is blocked
			{
				ret |= (warthog::jps3D::SOUTHWEST | warthog::jps3D::UPSOUTHWEST);
			}
			break;
		case warthog::jps3D::DOWN:
			if((tiles & dbm(vmask({N, UN}))) == dbm(vmask({N}))) // if North of p is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::DOWNNORTH |
						warthog::jps3D::NORTHEAST | warthog::jps3D::NORTHWEST |
						warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({E, UE}))) == dbm(vmask({E}))) // if East of p is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::DOWNEAST |
						warthog::jps3D::NORTHEAST | warthog::jps3D::SOUTHEAST |
						warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({S, US}))) == dbm(vmask({S}))) // if South of p is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::DOWNSOUTH |
						warthog::jps3D::SOUTHEAST | warthog::jps3D::SOUTHWEST |
						warthog::jps3D::DOWNSOUTHEAST | warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({W, UW}))) == dbm(vmask({W}))) // if West of p is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::DOWNWEST |
						warthog::jps3D::NORTHWEST | warthog::jps3D::SOUTHWEST |
						warthog::jps3D::DOWNNORTHWEST | warthog::jps3D::DOWNSOUTHWEST);
			}
			// Diagonal obstacles
			if((tiles & dbm(vmask({NE, UNE}))) == dbm(vmask({NE}))) // if UNE is blocked
			{
				ret |= (warthog::jps3D::NORTHEAST | warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({NW, UNW}))) == dbm(vmask({NW}))) // if UNW is blocked
			{
				ret |= (warthog::jps3D::NORTHWEST | warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({SE, USE}))) == dbm(vmask({SE}))) // if USE is blocked
			{
				ret |= (warthog::jps3D::SOUTHEAST | warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({SW, USW}))) == dbm(vmask({SW}))) // if USW is blocked
			{
				ret |= (warthog::jps3D::SOUTHWEST | warthog::jps3D::DOWNSOUTHWEST);
			}
			break;
		case warthog::jps3D::NORTHEAST:
			if((tiles & dbm(vmask({U, USW}))) == dbm(vmask({U}))) // USW is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPNORTHEAST | warthog::jps3D::UPEAST | warthog::jps3D::UPNORTH);
			}
			else if((tiles & dbm(vmask({U, US}))) == dbm(vmask({U}))) // US is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPNORTHEAST | warthog::jps3D::UPEAST | warthog::jps3D::UPNORTH);
			}
			else if((tiles & dbm(vmask({U, UW}))) == dbm(vmask({U}))) // UW is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPNORTHEAST | warthog::jps3D::UPNORTH | warthog::jps3D::UPEAST);
			}
			if((tiles & dbm(vmask({D, DSW}))) == dbm(vmask({D}))) // DSW is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::DOWNEAST | warthog::jps3D::DOWNNORTH);
			}
			else if((tiles & dbm(vmask({D, DS}))) == dbm(vmask({D}))) // DS is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::DOWNEAST | warthog::jps3D::DOWNNORTH);
			}
			else if((tiles & dbm(vmask({D, DW}))) == dbm(vmask({D}))) // DW is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::DOWNNORTH | warthog::jps3D::DOWNEAST);
			}
			break;
		case warthog::jps3D::NORTHWEST:
			if((tiles & dbm(vmask({U, USE}))) == dbm(vmask({U}))) // USE is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPNORTHWEST | warthog::jps3D::UPWEST | warthog::jps3D::UPNORTH);
			}
			else if((tiles & dbm(vmask({U, US}))) == dbm(vmask({U}))) // US is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPNORTHWEST | warthog::jps3D::UPWEST | warthog::jps3D::UPNORTH);
			}
			else if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({U}))) // UE is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPNORTHWEST | warthog::jps3D::UPNORTH | warthog::jps3D::UPWEST);
			}
			if((tiles & dbm(vmask({D, DSE}))) == dbm(vmask({D}))) // DSE is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNNORTHWEST | warthog::jps3D::DOWNWEST | warthog::jps3D::DOWNNORTH);
			}
			else if((tiles & dbm(vmask({D, DS}))) == dbm(vmask({D}))) // DS is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNNORTHWEST | warthog::jps3D::DOWNWEST | warthog::jps3D::DOWNNORTH);
			}
			else if((tiles & dbm(vmask({D, DE}))) == dbm(vmask({D}))) // DE is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNNORTHWEST | warthog::jps3D::DOWNNORTH | warthog::jps3D::DOWNWEST);
			}
			break;
		case warthog::jps3D::SOUTHEAST:
			if((tiles & dbm(vmask({U, UNW}))) == dbm(vmask({U}))) // UNW is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPSOUTHEAST | warthog::jps3D::UPEAST | warthog::jps3D::UPSOUTH);
			}
			else if((tiles & dbm(vmask({U, UN}))) == dbm(vmask({U}))) // UN is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPSOUTHEAST | warthog::jps3D::UPEAST | warthog::jps3D::UPSOUTH);
			}
			else if((tiles & dbm(vmask({U, UW}))) == dbm(vmask({U}))) // UW is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPSOUTHEAST | warthog::jps3D::UPSOUTH | warthog::jps3D::UPEAST);
			}
			if((tiles & dbm(vmask({D, DNW}))) == dbm(vmask({D}))) // DNW is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNSOUTHEAST | warthog::jps3D::DOWNEAST | warthog::jps3D::DOWNSOUTH);
			}
			else if((tiles & dbm(vmask({D, DN}))) == dbm(vmask({D}))) // DN is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNSOUTHEAST | warthog::jps3D::DOWNEAST | warthog::jps3D::DOWNSOUTH);
			}
			else if((tiles & dbm(vmask({D, DW}))) == dbm(vmask({D}))) // DW is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNSOUTHEAST | warthog::jps3D::DOWNSOUTH | warthog::jps3D::DOWNEAST);
			}
			break;
		case warthog::jps3D::SOUTHWEST:
			if((tiles & dbm(vmask({U, UNE}))) == dbm(vmask({U}))) // UNE is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPSOUTHWEST | warthog::jps3D::UPWEST | warthog::jps3D::UPSOUTH);
			}
			else if((tiles & dbm(vmask({U, UN}))) == dbm(vmask({U}))) // UN is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPSOUTHWEST | warthog::jps3D::UPWEST | warthog::jps3D::UPSOUTH);
			}
			else if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({U}))) // UE is blocked
			{
				ret |= (warthog::jps3D::UP | warthog::jps3D::UPSOUTHWEST | warthog::jps3D::UPSOUTH | warthog::jps3D::UPWEST);
			}
			if((tiles & dbm(vmask({D, DNE}))) == dbm(vmask({D}))) // DNE is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNSOUTHWEST | warthog::jps3D::DOWNWEST | warthog::jps3D::DOWNSOUTH);
			}
			else if((tiles & dbm(vmask({D, DN}))) == dbm(vmask({D}))) // DN is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNSOUTHWEST | warthog::jps3D::DOWNWEST | warthog::jps3D::DOWNSOUTH);
			}
			else if((tiles & dbm(vmask({D, DE}))) == dbm(vmask({D}))) // DE is blocked
			{
				ret |= (warthog::jps3D::DOWN | warthog::jps3D::DOWNSOUTHWEST | warthog::jps3D::DOWNSOUTH | warthog::jps3D::DOWNWEST);
			}
			break;
		case warthog::jps3D::UPNORTH:
			if((tiles & dbm(vmask({E, DSE}))) == dbm(vmask({E}))) // DSE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::UPNORTHEAST | warthog::jps3D::NORTHEAST | warthog::jps3D::UPEAST);
			}
			else if((tiles & dbm(vmask({E, DE}))) == dbm(vmask({E}))) // DE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::UPNORTHEAST | warthog::jps3D::NORTHEAST | warthog::jps3D::UPEAST);
			}
			else if((tiles & dbm(vmask({E, SE}))) == dbm(vmask({E}))) // SE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::UPNORTHEAST | warthog::jps3D::UPEAST | warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({W, DSW}))) == dbm(vmask({W}))) // DSW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::UPNORTHWEST | warthog::jps3D::NORTHWEST | warthog::jps3D::UPWEST);
			}
			else if((tiles & dbm(vmask({W, DW}))) == dbm(vmask({W}))) // DW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::UPNORTHWEST | warthog::jps3D::NORTHWEST | warthog::jps3D::UPWEST);
			}
			else if((tiles & dbm(vmask({W, SW}))) == dbm(vmask({W}))) // SW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::UPNORTHWEST | warthog::jps3D::UPWEST | warthog::jps3D::NORTHWEST);
			}
			break;
		case warthog::jps3D::UPSOUTH:
			if((tiles & dbm(vmask({E, DNE}))) == dbm(vmask({E}))) // DNE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::UPSOUTHEAST | warthog::jps3D::SOUTHEAST | warthog::jps3D::UPEAST);
			}
			else if((tiles & dbm(vmask({E, DE}))) == dbm(vmask({E}))) // DE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::UPSOUTHEAST | warthog::jps3D::SOUTHEAST | warthog::jps3D::UPEAST);
			}
			else if((tiles & dbm(vmask({E, NE}))) == dbm(vmask({E}))) // NE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::UPSOUTHEAST | warthog::jps3D::UPEAST | warthog::jps3D::SOUTHEAST);
			}
			if((tiles & dbm(vmask({W, DNW}))) == dbm(vmask({W}))) // DNW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::UPSOUTHWEST | warthog::jps3D::SOUTHWEST | warthog::jps3D::UPWEST);
			}
			else if((tiles & dbm(vmask({W, DW}))) == dbm(vmask({W}))) // DW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::UPSOUTHWEST | warthog::jps3D::SOUTHWEST | warthog::jps3D::UPWEST);
			}
			else if((tiles & dbm(vmask({W, NW}))) == dbm(vmask({W}))) // NW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::UPSOUTHWEST | warthog::jps3D::UPWEST | warthog::jps3D::SOUTHWEST);
			}
			break;
		case warthog::jps3D::UPEAST:
			if((tiles & dbm(vmask({N, DNW}))) == dbm(vmask({N}))) // DNW is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::UPNORTHEAST | warthog::jps3D::NORTHEAST | warthog::jps3D::UPNORTH);
			}
			else if((tiles & dbm(vmask({N, DN}))) == dbm(vmask({N}))) // DN is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::UPNORTHEAST | warthog::jps3D::NORTHEAST | warthog::jps3D::UPNORTH);
			}
			else if((tiles & dbm(vmask({N, NW}))) == dbm(vmask({N}))) // NW is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::UPNORTHEAST | warthog::jps3D::UPNORTH | warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({S, DSW}))) == dbm(vmask({S}))) // DSW is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::UPSOUTHEAST | warthog::jps3D::SOUTHEAST | warthog::jps3D::UPSOUTH);
			}
			else if((tiles & dbm(vmask({S, DS}))) == dbm(vmask({S}))) // DS is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::UPSOUTHEAST | warthog::jps3D::SOUTHEAST | warthog::jps3D::UPSOUTH);
			}
			else if((tiles & dbm(vmask({S, SW}))) == dbm(vmask({S}))) // SW is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::UPSOUTHEAST | warthog::jps3D::UPSOUTH | warthog::jps3D::SOUTHEAST);
			}
			break;
		case warthog::jps3D::UPWEST:
			if((tiles & dbm(vmask({N, DNE}))) == dbm(vmask({N}))) // DNE is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::UPNORTHWEST | warthog::jps3D::NORTHWEST | warthog::jps3D::UPNORTH);
			}
			else if((tiles & dbm(vmask({N, DN}))) == dbm(vmask({N}))) // DN is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::UPNORTHWEST | warthog::jps3D::NORTHWEST | warthog::jps3D::UPNORTH);
			}
			else if((tiles & dbm(vmask({N, NE}))) == dbm(vmask({N}))) // NE is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::UPNORTHWEST | warthog::jps3D::UPNORTH | warthog::jps3D::NORTHWEST);
			}
			if((tiles & dbm(vmask({S, DSE}))) == dbm(vmask({S}))) // DSE is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::UPSOUTHWEST | warthog::jps3D::SOUTHWEST | warthog::jps3D::UPSOUTH);
			}
			else if((tiles & dbm(vmask({S, DS}))) == dbm(vmask({S}))) // DS is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::UPSOUTHWEST | warthog::jps3D::SOUTHWEST | warthog::jps3D::UPSOUTH);
			}
			else if((tiles & dbm(vmask({S, SE}))) == dbm(vmask({S}))) // SE is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::UPSOUTHWEST | warthog::jps3D::UPSOUTH | warthog::jps3D::SOUTHWEST);
			}
			break;
		case warthog::jps3D::DOWNNORTH:
			if((tiles & dbm(vmask({E, USE}))) == dbm(vmask({E}))) // USE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::NORTHEAST | warthog::jps3D::DOWNEAST);
			}
			else if((tiles & dbm(vmask({E, UE}))) == dbm(vmask({E}))) // UE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::NORTHEAST | warthog::jps3D::DOWNEAST);
			}
			else if((tiles & dbm(vmask({E, SE}))) == dbm(vmask({E}))) // SE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::DOWNEAST | warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({W, USW}))) == dbm(vmask({W}))) // USW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::DOWNNORTHWEST | warthog::jps3D::NORTHWEST | warthog::jps3D::DOWNWEST);
			}
			else if((tiles & dbm(vmask({W, UW}))) == dbm(vmask({W}))) // UW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::DOWNNORTHWEST | warthog::jps3D::NORTHWEST | warthog::jps3D::DOWNWEST);
			}
			else if((tiles & dbm(vmask({W, SW}))) == dbm(vmask({W}))) // SW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::DOWNNORTHWEST | warthog::jps3D::DOWNWEST | warthog::jps3D::NORTHWEST);
			}
			break;
		case warthog::jps3D::DOWNSOUTH:
			if((tiles & dbm(vmask({E, UNE}))) == dbm(vmask({E}))) // UNE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::DOWNSOUTHEAST | warthog::jps3D::SOUTHEAST | warthog::jps3D::DOWNEAST);
			}
			else if((tiles & dbm(vmask({E, UE}))) == dbm(vmask({E}))) // UE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::DOWNSOUTHEAST | warthog::jps3D::SOUTHEAST | warthog::jps3D::DOWNEAST);
			}
			else if((tiles & dbm(vmask({E, NE}))) == dbm(vmask({E}))) // NE is blocked
			{
				ret |= (warthog::jps3D::EAST | warthog::jps3D::DOWNSOUTHEAST | warthog::jps3D::DOWNEAST | warthog::jps3D::SOUTHEAST);
			}
			if((tiles & dbm(vmask({W, UNW}))) == dbm(vmask({W}))) // UNW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::DOWNSOUTHWEST | warthog::jps3D::SOUTHWEST | warthog::jps3D::DOWNWEST);
			}
			else if((tiles & dbm(vmask({W, UW}))) == dbm(vmask({W}))) // UW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::DOWNSOUTHWEST | warthog::jps3D::SOUTHWEST | warthog::jps3D::DOWNWEST);
			}
			else if((tiles & dbm(vmask({W, NW}))) == dbm(vmask({W}))) // NW is blocked
			{
				ret |= (warthog::jps3D::WEST | warthog::jps3D::DOWNSOUTHWEST | warthog::jps3D::DOWNWEST | warthog::jps3D::SOUTHWEST);
			}
			break;
		case warthog::jps3D::DOWNEAST:
			if((tiles & dbm(vmask({N, UNW}))) == dbm(vmask({N}))) // UNW is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::NORTHEAST | warthog::jps3D::DOWNNORTH);
			}
			else if((tiles & dbm(vmask({N, UN}))) == dbm(vmask({N}))) // UN is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::NORTHEAST | warthog::jps3D::DOWNNORTH);
			}
			else if((tiles & dbm(vmask({N, NW}))) == dbm(vmask({N}))) // NW is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::DOWNNORTHEAST | warthog::jps3D::DOWNNORTH | warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({S, USW}))) == dbm(vmask({S}))) // USW is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::DOWNSOUTHEAST | warthog::jps3D::SOUTHEAST | warthog::jps3D::DOWNSOUTH);
			}
			else if((tiles & dbm(vmask({S, US}))) == dbm(vmask({S}))) // US is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::DOWNSOUTHEAST | warthog::jps3D::SOUTHEAST | warthog::jps3D::DOWNSOUTH);
			}
			else if((tiles & dbm(vmask({S, SW}))) == dbm(vmask({S}))) // SW is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::DOWNSOUTHEAST | warthog::jps3D::DOWNSOUTH | warthog::jps3D::SOUTHEAST);
			}
			break;
		case warthog::jps3D::DOWNWEST:
			if((tiles & dbm(vmask({N, UNE}))) == dbm(vmask({N}))) // UNE is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::DOWNNORTHWEST | warthog::jps3D::NORTHWEST | warthog::jps3D::DOWNNORTH);
			}
			else if((tiles & dbm(vmask({N, UN}))) == dbm(vmask({N}))) // UN is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::DOWNNORTHWEST | warthog::jps3D::NORTHWEST | warthog::jps3D::DOWNNORTH);
			}
			else if((tiles & dbm(vmask({N, NE}))) == dbm(vmask({N}))) // NE is blocked
			{
				ret |= (warthog::jps3D::NORTH | warthog::jps3D::DOWNNORTHWEST | warthog::jps3D::DOWNNORTH | warthog::jps3D::NORTHWEST);
			}
			if((tiles & dbm(vmask({S, USE}))) == dbm(vmask({S}))) // USE is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::DOWNSOUTHWEST | warthog::jps3D::SOUTHWEST | warthog::jps3D::DOWNSOUTH);
			}
			else if((tiles & dbm(vmask({S, US}))) == dbm(vmask({S}))) // US is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::DOWNSOUTHWEST | warthog::jps3D::SOUTHWEST | warthog::jps3D::DOWNSOUTH);
			}
			else if((tiles & dbm(vmask({S, SE}))) == dbm(vmask({S}))) // SE is blocked
			{
				ret |= (warthog::jps3D::SOUTH | warthog::jps3D::DOWNSOUTHWEST | warthog::jps3D::DOWNSOUTH | warthog::jps3D::SOUTHWEST);
			}
			break;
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
warthog::jps3D::compute_natural(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles)
{
	// In the shift operations below the constant values
	// correspond to bit offsets for warthog::jps::direction
	uint32_t ret = 0;
	switch(d)
	{
		case warthog::jps3D::NORTH:
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N;
			break;
		case warthog::jps3D::SOUTH:
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S;
			break;
		case warthog::jps3D::EAST:
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E;
			break;
		case warthog::jps3D::WEST:
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W;
			break;
		case warthog::jps3D::DOWN:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D;
			break;
		case warthog::jps3D::UP:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U;
			break;
		case warthog::jps3D::NORTHWEST:
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
			ret |= ((tiles & dbm(vmask({N, W, NW}))) == dbm(vmask({N, W, NW}))) << SHIFT_NW; // NW
			break;
		case warthog::jps3D::NORTHEAST:
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N;
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E;
			ret |= ((tiles & dbm(vmask({N, E, NE}))) == dbm(vmask({N, E, NE}))) << SHIFT_NE;
			break;
		case warthog::jps3D::SOUTHWEST:
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S;
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W;
			ret |= ((tiles & dbm(vmask({W, S, SW}))) == dbm(vmask({W, S, SW}))) << SHIFT_SW;
			break;
		case warthog::jps3D::SOUTHEAST:
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S;
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E;
			ret |= ((tiles & dbm(vmask({E, S, SE}))) == dbm(vmask({E, S, SE}))) << SHIFT_SE;
			break;
		case warthog::jps3D::DOWNNORTH:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D;
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N;
			ret |= ((tiles & dbm(vmask({N, D, DN}))) == dbm(vmask({N, D, DN}))) << SHIFT_DN;
			break;
		case warthog::jps3D::DOWNSOUTH:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D;
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S;
			ret |= ((tiles & dbm(vmask({S, D, DS}))) == dbm(vmask({S, D, DS}))) << SHIFT_DS;
			break;
		case warthog::jps3D::DOWNEAST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D;
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E;
			ret |= ((tiles & dbm(vmask({E, D, DE}))) == dbm(vmask({E, D, DE}))) << SHIFT_DE;
			break;
		case warthog::jps3D::DOWNWEST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D;
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W;
			ret |= ((tiles & dbm(vmask({W, D, DW}))) == dbm(vmask({W, D, DW}))) << SHIFT_DW;
			break;
		case warthog::jps3D::UPNORTH:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U;
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N;
			ret |= ((tiles & dbm(vmask({N, U, UN}))) == dbm(vmask({N, U, UN}))) << SHIFT_UN;
			break;
		case warthog::jps3D::UPSOUTH:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U;
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S;
			ret |= ((tiles & dbm(vmask({S, U, US}))) == dbm(vmask({S, U, US}))) << SHIFT_US;
			break;
		case warthog::jps3D::UPEAST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U;
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E;
			ret |= ((tiles & dbm(vmask({E, U, UE}))) == dbm(vmask({E, U, UE}))) << SHIFT_UE;
			break;
		case warthog::jps3D::UPWEST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U;
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W;
			ret |= ((tiles & dbm(vmask({W, U, UW}))) == dbm(vmask({W, U, UW}))) << SHIFT_UW;
			break;
		case warthog::jps3D::DOWNNORTHEAST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D; // D
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
			ret |= ((tiles & dbm(vmask({N, D, DN}))) == dbm(vmask({N, D, DN}))) << SHIFT_DN; // DN
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E; // E
			ret |= ((tiles & dbm(vmask({E, D, DE}))) == dbm(vmask({E, D, DE}))) << SHIFT_DE; // DE
			ret |= ((tiles & dbm(vmask({N, E, NE}))) == dbm(vmask({N, E, NE}))) << SHIFT_NE; // NE
			ret |= ((tiles & dbm(vmask({N, E, D, NE, DN, DE, DNE}))) == dbm(vmask({N, E, D, NE, DN, DE, DNE}))) << SHIFT_DNE; // DNE
			break;
		case warthog::jps3D::DOWNNORTHWEST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D; // D
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
			ret |= ((tiles & dbm(vmask({N, D, DN}))) == dbm(vmask({N, D, DN}))) << SHIFT_DN; // DN
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
			ret |= ((tiles & dbm(vmask({W, D, DW}))) == dbm(vmask({W, D, DW}))) << SHIFT_DW; // DW
			ret |= ((tiles & dbm(vmask({N, W, NW}))) == dbm(vmask({N, W, NW}))) << SHIFT_NW; // NW
			ret |= ((tiles & dbm(vmask({N, W, D, NW, DN, DW, DNW}))) == dbm(vmask({N, W, D, NW, DN, DW, DNW}))) << SHIFT_DNW; // DNW
			break;
		case warthog::jps3D::DOWNSOUTHEAST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D; // D
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S; // S
			ret |= ((tiles & dbm(vmask({S, D, DS}))) == dbm(vmask({S, D, DS}))) << SHIFT_DS; // DS
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E; // E
			ret |= ((tiles & dbm(vmask({E, D, DE}))) == dbm(vmask({E, D, DE}))) << SHIFT_DE; // DE
			ret |= ((tiles & dbm(vmask({E, S, SE}))) == dbm(vmask({E, S, SE}))) << SHIFT_SE; // SE
			ret |= ((tiles & dbm(vmask({S, E, D, SE, DS, DE, DSE}))) == dbm(vmask({S, E, D, SE, DS, DE, DSE}))) << SHIFT_DSE; // DSE
			break;
		case warthog::jps3D::DOWNSOUTHWEST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D; // D
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S; // S
			ret |= ((tiles & dbm(vmask({S, D, DS}))) == dbm(vmask({S, D, DS}))) << SHIFT_DS; // DS
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
			ret |= ((tiles & dbm(vmask({W, D, DW}))) == dbm(vmask({W, D, DW}))) << SHIFT_DW; // DW
			ret |= ((tiles & dbm(vmask({W, S, SW}))) == dbm(vmask({W, S, SW}))) << SHIFT_SW; // SW
			ret |= ((tiles & dbm(vmask({W, S, D, SW, DW, DSW}))) == dbm(vmask({W, S, D, SW, DW, DSW}))) << SHIFT_DSW; // DSW
			break;
		case warthog::jps3D::UPNORTHEAST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U; // U
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
			ret |= ((tiles & dbm(vmask({N, U, UN}))) == dbm(vmask({N, U, UN}))) << SHIFT_UN; // UN
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E; // E
			ret |= ((tiles & dbm(vmask({E, U, UE}))) == dbm(vmask({E, U, UE}))) << SHIFT_UE; // UE
			ret |= ((tiles & dbm(vmask({N, E, NE}))) == dbm(vmask({N, E, NE}))) << SHIFT_NE; // NE
			ret |= ((tiles & dbm(vmask({N, E, U, NE, UN, UE, UNE}))) == dbm(vmask({N, E, U, NE, UN, UE, UNE}))) << SHIFT_UNE; // UNE
			break;
		case warthog::jps3D::UPNORTHWEST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U; // U
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
			ret |= ((tiles & dbm(vmask({N, U, UN}))) == dbm(vmask({N, U, UN}))) << SHIFT_UN; // UN
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
			ret |= ((tiles & dbm(vmask({W, U, UW}))) == dbm(vmask({W, U, UW}))) << SHIFT_UW; // UW
			ret |= ((tiles & dbm(vmask({N, W, NW}))) == dbm(vmask({N, W, NW}))) << SHIFT_NW; // NW
			ret |= ((tiles & dbm(vmask({N, W, U, NW, UN, UW, UNW}))) == dbm(vmask({N, W, U, NW, UN, UW, UNW}))) << SHIFT_UNW; // UNW
			break;
		case warthog::jps3D::UPSOUTHEAST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U; // U
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S; // S
			ret |= ((tiles & dbm(vmask({S, U, US}))) == dbm(vmask({S, U, US}))) << SHIFT_US;  // US
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E; // E
			ret |= ((tiles & dbm(vmask({E, U, UE}))) == dbm(vmask({E, U, UE}))) << SHIFT_UE; // UE
			ret |= ((tiles & dbm(vmask({E, S, SE}))) == dbm(vmask({E, S, SE}))) << SHIFT_SE; // SE
			ret |= ((tiles & dbm(vmask({E, S, U, SE, US, UE, USE}))) == dbm(vmask({E, S, U, SE, US, UE, USE}))) << SHIFT_USE; // USE
			break;
		case warthog::jps3D::UPSOUTHWEST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U; // U
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S; // S
			ret |= ((tiles & dbm(vmask({S, U, US}))) == dbm(vmask({S, U, US}))) << SHIFT_US;  // US
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
			ret |= ((tiles & dbm(vmask({W, U, UW}))) == dbm(vmask({W, U, UW}))) << SHIFT_UW; // UW
			ret |= ((tiles & dbm(vmask({W, S, SW}))) == dbm(vmask({W, S, SW}))) << SHIFT_SW; // SW
			ret |= ((tiles & dbm(vmask({W, S, U, SW, US, UW, USW}))) == dbm(vmask({W, S, U, SW, US, UW, USW}))) << SHIFT_USW; // USW
			break;
		default:
            ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
            ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S; // S
            ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E; // E
            ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
            ret |= ((tiles & dbm(vmask({N, E, NE}))) == dbm(vmask({N, E, NE}))) << SHIFT_NE; // NE
            ret |= ((tiles & dbm(vmask({N, W, NW}))) == dbm(vmask({N, W, NW}))) << SHIFT_NW; // NW
			ret |= ((tiles & dbm(vmask({E, S, SE}))) == dbm(vmask({E, S, SE}))) << SHIFT_SE; // SE
			ret |= ((tiles & dbm(vmask({W, S, SW}))) == dbm(vmask({W, S, SW}))) << SHIFT_SW; // SW
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D; // D
			ret |= ((tiles & dbm(vmask({N, D, DN}))) == dbm(vmask({N, D, DN}))) << SHIFT_DN; // DN
			ret |= ((tiles & dbm(vmask({S, D, DS}))) == dbm(vmask({S, D, DS}))) << SHIFT_DS; // DS
			ret |= ((tiles & dbm(vmask({E, D, DE}))) == dbm(vmask({E, D, DE}))) << SHIFT_DE; // DE
			ret |= ((tiles & dbm(vmask({W, D, DW}))) == dbm(vmask({W, D, DW}))) << SHIFT_DW; // DW
			ret |= ((tiles & dbm(vmask({N, E, D, NE, DN, DE, DNE}))) == dbm(vmask({N, E, D, NE, DN, DE, DNE}))) << SHIFT_DNE; // DNE
			ret |= ((tiles & dbm(vmask({N, W, D, NW, DN, DW, DNW}))) == dbm(vmask({N, W, D, NW, DN, DW, DNW}))) << SHIFT_DNW; // DNW
			ret |= ((tiles & dbm(vmask({S, E, D, SE, DS, DE, DSE}))) == dbm(vmask({S, E, D, SE, DS, DE, DSE}))) << SHIFT_DSE; // DSE
			ret |= ((tiles & dbm(vmask({W, S, D, SW, DW, DSW}))) == dbm(vmask({W, S, D, SW, DW, DSW}))) << SHIFT_DSW; // DSW
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U; // U
			ret |= ((tiles & dbm(vmask({N, U, UN}))) == dbm(vmask({N, U, UN}))) << SHIFT_UN; // UN
			ret |= ((tiles & dbm(vmask({S, U, US}))) == dbm(vmask({S, U, US}))) << SHIFT_US; // US
			ret |= ((tiles & dbm(vmask({E, U, UE}))) == dbm(vmask({E, U, UE}))) << SHIFT_UE; // UE
			ret |= ((tiles & dbm(vmask({W, U, UW}))) == dbm(vmask({W, U, UW}))) << SHIFT_UW; // UW
			ret |= ((tiles & dbm(vmask({N, E, U, NE, UN, UE, UNE}))) == dbm(vmask({N, E, U, NE, UN, UE, UNE}))) << SHIFT_UNE; // UNE
			ret |= ((tiles & dbm(vmask({N, W, U, NW, UN, UW, UNW}))) == dbm(vmask({N, W, U, NW, UN, UW, UNW}))) << SHIFT_UNW; // UNW
			ret |= ((tiles & dbm(vmask({E, S, U, SE, US, UE, USE}))) == dbm(vmask({E, S, U, SE, US, UE, USE}))) << SHIFT_USE; // USE
			ret |= ((tiles & dbm(vmask({W, S, U, SW, US, UW, USW}))) == dbm(vmask({W, S, U, SW, US, UW, USW}))) << SHIFT_USW; // USW
			break;
	}
	return ret;
}

// These rules ALLOW diagonal transitions that cut corners.
uint32_t
warthog::jps3D::compute_forced_cc(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles)
{
	// NB: to avoid branching statements, shift operations are
	// used below. The values of the shift constants correspond to
	// direction values.
	uint32_t ret = 0;
	switch(d)
	{
		case warthog::jps3D::NORTH:
			if((tiles & dbm(vmask({E, NE}))) == dbm(vmask({E}))) // if East of x is blocked
			{
				ret |= (warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({W, NW}))) == dbm(vmask({W}))) // if West of x is blocked
			{
				ret |= (warthog::jps3D::NORTHWEST);
			}
			if((tiles & dbm(vmask({UE, UNE}))) == dbm(vmask({UNE}))) // if UpEast of x is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({UW, UNW}))) == dbm(vmask({UNW}))) // if UpWest of x is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({DE, DNE}))) == dbm(vmask({DNE}))) // if DownEast of x is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({DW, DNW}))) == dbm(vmask({DNW}))) // if DownWest of x is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({U, UN}))) == dbm(vmask({UN}))) // if Up of x is blocked
			{
				ret |= (warthog::jps3D::UPNORTH);
			}
			if((tiles & dbm(vmask({D, DN}))) == dbm(vmask({DN}))) // if Down of x is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTH);
			}
			break;
		case warthog::jps3D::SOUTH:
			if((tiles & dbm(vmask({E, SE}))) == dbm(vmask({SE}))) // if E of x is blocked
			{
				ret |= (warthog::jps3D::SOUTHEAST);
			}
			if((tiles & dbm(vmask({W, SW}))) == dbm(vmask({SW}))) // if W of x is blocked
			{
				ret |= (warthog::jps3D::SOUTHWEST);
			}
			if((tiles & dbm(vmask({UE, USE}))) == dbm(vmask({USE}))) // if UE of x is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({UW, USW}))) == dbm(vmask({USW}))) // if UW of x is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({DE, DSE}))) == dbm(vmask({DSE}))) // if DE of x is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({DW, DSW}))) == dbm(vmask({DSW}))) // if DW of x is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({U, US}))) == dbm(vmask({US}))) // if U of x is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH);
			}
			if((tiles & dbm(vmask({D, DS}))) == dbm(vmask({DS}))) // if D of x is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH);
			}
			break;
		case warthog::jps3D::EAST:
			if((tiles & dbm(vmask({N, NE}))) == dbm(vmask({NE}))) // if N of x is blocked
			{
				ret |= (warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({S, SE}))) == dbm(vmask({SE}))) // if S of x is blocked
			{
				ret |= (warthog::jps3D::SOUTHEAST);
			}
			if((tiles & dbm(vmask({UN, UNE}))) == dbm(vmask({UN}))) // if UN of x is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({US, USE}))) == dbm(vmask({USE}))) // if US of x is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({DN, DNE}))) == dbm(vmask({DNE}))) // if DN of x is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({DS, DSE}))) == dbm(vmask({DSE}))) // if DS of x is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({UE}))) // if U of x is blocked
			{
				ret |= (warthog::jps3D::UPEAST);
			}
			if((tiles & dbm(vmask({D, DE}))) == dbm(vmask({DE}))) // if D of x is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST);
			}
			break;
		case warthog::jps3D::WEST:
			if((tiles & dbm(vmask({N, NW}))) == dbm(vmask({NW}))) // if N of x is blocked
			{
				ret |= (warthog::jps3D::NORTHWEST);
			}
			if((tiles & dbm(vmask({S, SW}))) == dbm(vmask({SW}))) // if S of x is blocked
			{
				ret |= (warthog::jps3D::SOUTHWEST);
			}
			if((tiles & dbm(vmask({UN, UNW}))) == dbm(vmask({UNW}))) // if UN of x is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({US, USW}))) == dbm(vmask({USE}))) // if US of x is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({DN, DNW}))) == dbm(vmask({DNW}))) // if DN of x is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({DS, DSW}))) == dbm(vmask({DSW}))) // if DS of x is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({U, UW}))) == dbm(vmask({UW}))) // if U of x is blocked
			{
				ret |= (warthog::jps3D::UPWEST);
			}
			if((tiles & dbm(vmask({D, DW}))) == dbm(vmask({DW}))) // if D of x is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST);
			}
			break;
		case warthog::jps3D::UP:
			if((tiles & dbm(vmask({N, UN}))) == dbm(vmask({UN}))) // if N of x is blocked
			{
				ret |= (warthog::jps3D::UPNORTH);
			}
			if((tiles & dbm(vmask({S, US}))) == dbm(vmask({US}))) // if S of x is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH);
			}
			if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({UE}))) // if E of x is blocked
			{
				ret |= (warthog::jps3D::UPEAST);
			}
			if((tiles & dbm(vmask({W, UW}))) == dbm(vmask({UW}))) // if W of x is blocked
			{
				ret |= (warthog::jps3D::UPWEST);
			}
			if((tiles & dbm(vmask({NE, UNE}))) == dbm(vmask({UNE}))) // if NE of x is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({NW, UNW}))) == dbm(vmask({UNW}))) // if NW of x is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({SE, USE}))) == dbm(vmask({USE}))) // if SE of x is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({SW, USW}))) == dbm(vmask({USW}))) // if SW of x is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			break;
		case warthog::jps3D::DOWN:
			if((tiles & dbm(vmask({N, DN}))) == dbm(vmask({DN}))) // if N of x is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTH);
			}
			if((tiles & dbm(vmask({S, DS}))) == dbm(vmask({DS}))) // if S of x is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH);
			}
			if((tiles & dbm(vmask({E, DE}))) == dbm(vmask({DE}))) // if E of x is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST);
			}
			if((tiles & dbm(vmask({W, DW}))) == dbm(vmask({DW}))) // if W of x is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST);
			}
			if((tiles & dbm(vmask({NE, DNE}))) == dbm(vmask({DNE}))) // if NE of x is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({NW, DNW}))) == dbm(vmask({DNW}))) // if NW of x is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({SE, DSE}))) == dbm(vmask({DSE}))) // if SE of x is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({SW, DSW}))) == dbm(vmask({DSW}))) // if SW of x is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			break;
		case warthog::jps3D::NORTHEAST:
			if((tiles & dbm(vmask({W, NW}))) == dbm(vmask({NW}))) // W is blocked
			{
				ret |= (warthog::jps3D::NORTHWEST);
			}
			if((tiles & dbm(vmask({S, SE}))) == dbm(vmask({SE}))) // S is blocked
			{
				ret |= (warthog::jps3D::SOUTHEAST);
			}
			if((tiles & dbm(vmask({US, USE}))) == dbm(vmask({USE}))) // US is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({UW, UNW}))) == dbm(vmask({UNW}))) // UW is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({U, UN}))) == dbm(vmask({UN}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPNORTH);
			}
			if((tiles & dbm(vmask({U, UNE}))) == dbm(vmask({UNE}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({UE}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPEAST);
			}
			if((tiles & dbm(vmask({DS, DSE}))) == dbm(vmask({DSE}))) // DS is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({DW, DNW}))) == dbm(vmask({DNW}))) // DW is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({D, DN}))) == dbm(vmask({DN}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTH);
			}
			if((tiles & dbm(vmask({D, DNE}))) == dbm(vmask({DNE}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({D, DE}))) == dbm(vmask({DE}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST);
			}
			break;
		case warthog::jps3D::NORTHWEST:
			if((tiles & dbm(vmask({E, NE}))) == dbm(vmask({NE}))) // E is blocked
			{
				ret |= (warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({S, SE}))) == dbm(vmask({SE}))) // S is blocked
			{
				ret |= (warthog::jps3D::SOUTHWEST);
			}
			if((tiles & dbm(vmask({US, USW}))) == dbm(vmask({USW}))) // US is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({UE, UNE}))) == dbm(vmask({UNE}))) // UE is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({U, UN}))) == dbm(vmask({UN}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPNORTH);
			}
			if((tiles & dbm(vmask({U, UNW}))) == dbm(vmask({UNW}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({U, UW}))) == dbm(vmask({UW}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPWEST);
			}
			if((tiles & dbm(vmask({DS, DSW}))) == dbm(vmask({DSW}))) // DS is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({DE, DNE}))) == dbm(vmask({DNE}))) // DE is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({D, DN}))) == dbm(vmask({DN}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTH);
			}
			if((tiles & dbm(vmask({D, DNW}))) == dbm(vmask({DNW}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({D, DW}))) == dbm(vmask({DW}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST);
			}
			break;
		case warthog::jps3D::SOUTHEAST:
			if((tiles & dbm(vmask({N, NE}))) == dbm(vmask({NE}))) // N is blocked
			{
				ret |= (warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({W, SW}))) == dbm(vmask({SW}))) // W is blocked
			{
				ret |= (warthog::jps3D::SOUTHWEST);
			}
			if((tiles & dbm(vmask({UN, UNE}))) == dbm(vmask({UNE}))) // UN is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({UW, USW}))) == dbm(vmask({USW}))) // UW is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({UE}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPEAST);
			}
			if((tiles & dbm(vmask({U, USE}))) == dbm(vmask({USE}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({U, US}))) == dbm(vmask({US}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH);
			}
			if((tiles & dbm(vmask({DN, DNE}))) == dbm(vmask({DNE}))) // DN is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({DW, DSW}))) == dbm(vmask({DSW}))) // DW is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({D, DE}))) == dbm(vmask({DE}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST);
			}
			if((tiles & dbm(vmask({D, DSE}))) == dbm(vmask({DSE}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({D, DS}))) == dbm(vmask({DS}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH);
			}
			break;
		case warthog::jps3D::SOUTHWEST:
			if((tiles & dbm(vmask({N, NW}))) == dbm(vmask({NW}))) // N is blocked
			{
				ret |= (warthog::jps3D::NORTHWEST);
			}
			if((tiles & dbm(vmask({E, SE}))) == dbm(vmask({SE}))) // E is blocked
			{
				ret |= (warthog::jps3D::SOUTHEAST);
			}
			if((tiles & dbm(vmask({SE}))) == dbm(vmask({SE}))) // UN is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({UE, USE}))) == dbm(vmask({USE}))) // UE is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({U, UW}))) == dbm(vmask({UW}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPWEST);
			}
			if((tiles & dbm(vmask({U, USW}))) == dbm(vmask({USW}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({U, US}))) == dbm(vmask({US}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH);
			}
			if((tiles & dbm(vmask({DN, DNW}))) == dbm(vmask({DNW}))) // DN is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({DE, DSE}))) == dbm(vmask({DSE}))) // DE is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({D, DW}))) == dbm(vmask({DW}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST);
			}
			if((tiles & dbm(vmask({D, DSW}))) == dbm(vmask({DSW}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({D, DS}))) == dbm(vmask({DS}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH);
			}
			break;
		case warthog::jps3D::UPNORTH:
			if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({UE}))) // E is blocked
			{
				ret |= (warthog::jps3D::UPEAST);
			}
			if((tiles & dbm(vmask({E, UNE}))) == dbm(vmask({UNE}))) // E is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({E, NE}))) == dbm(vmask({NE}))) // E is blocked
			{
				ret |= (warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({W, UW}))) == dbm(vmask({UW}))) // W is blocked
			{
				ret |= (warthog::jps3D::UPWEST);
			}
			if((tiles & dbm(vmask({W, UNW}))) == dbm(vmask({UNW}))) // W is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({W, NW}))) == dbm(vmask({NW}))) // W is blocked
			{
				ret |= (warthog::jps3D::NORTHWEST);
			}
			if((tiles & dbm(vmask({SE, USE}))) == dbm(vmask({USE}))) // SE is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({S, US}))) == dbm(vmask({US}))) // S is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH);
			}
			if((tiles & dbm(vmask({SW, USW}))) == dbm(vmask({USW}))) // SW is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({DE, DSE}))) == dbm(vmask({DSE}))) // DE is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({D, DS}))) == dbm(vmask({DS}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH);
			}
			if((tiles & dbm(vmask({DW, DSW}))) == dbm(vmask({DSW}))) // DW is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			break;
		case warthog::jps3D::UPSOUTH:
			if((tiles & dbm(vmask({E, SE}))) == dbm(vmask({SE}))) // E is blocked
			{
				ret |= (warthog::jps3D::SOUTHEAST);
			}
			if((tiles & dbm(vmask({E, USE}))) == dbm(vmask({USW}))) // E is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({UE}))) // E is blocked
			{
				ret |= (warthog::jps3D::UPEAST);
			}
			if((tiles & dbm(vmask({W, SW}))) == dbm(vmask({SW}))) // W is blocked
			{
				ret |= (warthog::jps3D::SOUTHWEST);
			}
			if((tiles & dbm(vmask({W, USW}))) == dbm(vmask({USW}))) // W is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({W, UW}))) == dbm(vmask({UW}))) // W is blocked
			{
				ret |= (warthog::jps3D::UPWEST);
			}
			if((tiles & dbm(vmask({NE, UNE}))) == dbm(vmask({UNE}))) // NE is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({N, UN}))) == dbm(vmask({UN}))) // N is blocked
			{
				ret |= (warthog::jps3D::UPNORTH);
			}
			if((tiles & dbm(vmask({NW, UNW}))) == dbm(vmask({UNW}))) // NW is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({DE, DSE}))) == dbm(vmask({DSE}))) // DE is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({D, DS}))) == dbm(vmask({DS}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH);
			}
			if((tiles & dbm(vmask({DW, DSW}))) == dbm(vmask({DSW}))) // DW is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			break;
		case warthog::jps3D::UPEAST:
			if((tiles & dbm(vmask({N, NE}))) == dbm(vmask({NE}))) // N is blocked
			{
				ret |= (warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({N, UNE}))) == dbm(vmask({UNE}))) // N is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({N, UN}))) == dbm(vmask({UN}))) // N is blocked
			{
				ret |= (warthog::jps3D::UPNORTH);
			}
			if((tiles & dbm(vmask({S, SE}))) == dbm(vmask({SE}))) // S is blocked
			{
				ret |= (warthog::jps3D::SOUTHEAST);
			}
			if((tiles & dbm(vmask({S, USE}))) == dbm(vmask({USE}))) // S is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({S, US}))) == dbm(vmask({US}))) // S is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH);
			}
			if((tiles & dbm(vmask({NW, UNW}))) == dbm(vmask({UNW}))) // NW is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({W, UW}))) == dbm(vmask({UW}))) // W is blocked
			{
				ret |= (warthog::jps3D::UPWEST);
			}
			if((tiles & dbm(vmask({SW, USW}))) == dbm(vmask({USW}))) // SW is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({DN, DNE}))) == dbm(vmask({DNE}))) // DN is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({D, DE}))) == dbm(vmask({DE}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST);
			}
			if((tiles & dbm(vmask({DS, DSE}))) == dbm(vmask({DSE}))) // DS is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			break;
		case warthog::jps3D::UPWEST:
			if((tiles & dbm(vmask({N, NW}))) == dbm(vmask({NW}))) // N is blocked
			{
				ret |= (warthog::jps3D::NORTHWEST);
			}
			if((tiles & dbm(vmask({N, UNW}))) == dbm(vmask({UNW}))) // N is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({N, UN}))) == dbm(vmask({UN}))) // N is blocked
			{
				ret |= (warthog::jps3D::UPNORTH);
			}
			if((tiles & dbm(vmask({S, SW}))) == dbm(vmask({SW}))) // S is blocked
			{
				ret |= (warthog::jps3D::SOUTHWEST);
			}
			if((tiles & dbm(vmask({S, USW}))) == dbm(vmask({USW}))) // S is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({S, US}))) == dbm(vmask({US}))) // S is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH);
			}
			if((tiles & dbm(vmask({NE, UNE}))) == dbm(vmask({UNE}))) // NE is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({UE}))) // E is blocked
			{
				ret |= (warthog::jps3D::UPEAST);
			}
			if((tiles & dbm(vmask({SE, USE}))) == dbm(vmask({USE}))) // SE is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({DN, DNW}))) == dbm(vmask({DNW}))) // DN is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({D, DW}))) == dbm(vmask({DW}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST);
			}
			if((tiles & dbm(vmask({DS, DSW}))) == dbm(vmask({DSW}))) // DS is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			break;
		case warthog::jps3D::DOWNNORTH:
			if((tiles & dbm(vmask({E, DE}))) == dbm(vmask({DE}))) // E is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST);
			}
			if((tiles & dbm(vmask({E, DNE}))) == dbm(vmask({DNE}))) // E is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({E, NE}))) == dbm(vmask({NE}))) // E is blocked
			{
				ret |= (warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({W, DW}))) == dbm(vmask({DW}))) // W is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST);
			}
			if((tiles & dbm(vmask({W, DNW}))) == dbm(vmask({DNW}))) // W is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({W, NW}))) == dbm(vmask({NW}))) // W is blocked
			{
				ret |= (warthog::jps3D::NORTHWEST);
			}
			if((tiles & dbm(vmask({SE, DSE}))) == dbm(vmask({DSE}))) // SE is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({S, DS}))) == dbm(vmask({DS}))) // S is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH);
			}
			if((tiles & dbm(vmask({SW, DSW}))) == dbm(vmask({DSW}))) // SW is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({UE, USE}))) == dbm(vmask({USE}))) // UE is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({U, US}))) == dbm(vmask({US}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH);
			}
			if((tiles & dbm(vmask({UW, USW}))) == dbm(vmask({USW}))) // UW is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			break;
		case warthog::jps3D::DOWNSOUTH:
			if((tiles & dbm(vmask({E, SE}))) == dbm(vmask({SE}))) // E is blocked
			{
				ret |= (warthog::jps3D::SOUTHEAST);
			}
			if((tiles & dbm(vmask({E, DSE}))) == dbm(vmask({DSE}))) // E is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({E, DE}))) == dbm(vmask({DE}))) // E is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST);
			}
			if((tiles & dbm(vmask({W, SW}))) == dbm(vmask({SW}))) // W is blocked
			{
				ret |= (warthog::jps3D::SOUTHWEST);
			}
			if((tiles & dbm(vmask({W, DSW}))) == dbm(vmask({DSW}))) // W is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({W, DW}))) == dbm(vmask({DW}))) // W is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST);
			}
			if((tiles & dbm(vmask({NE, DNE}))) == dbm(vmask({DNE}))) // NE is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({N, DN}))) == dbm(vmask({DN}))) // N is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTH);
			}
			if((tiles & dbm(vmask({NW, DNW}))) == dbm(vmask({DNW}))) // NW is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({UE, USE}))) == dbm(vmask({USE}))) // UE is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({U, US}))) == dbm(vmask({US}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH);
			}
			if((tiles & dbm(vmask({UW, USW}))) == dbm(vmask({USW}))) // UW is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			break;
		case warthog::jps3D::DOWNEAST:
			if((tiles & dbm(vmask({N, NE}))) == dbm(vmask({NE}))) // N is blocked
			{
				ret |= (warthog::jps3D::NORTHEAST);
			}
			if((tiles & dbm(vmask({N, DNE}))) == dbm(vmask({DNE}))) // N is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({N, DN}))) == dbm(vmask({DN}))) // N is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTH);
			}
			if((tiles & dbm(vmask({S, SE}))) == dbm(vmask({SE}))) // S is blocked
			{
				ret |= (warthog::jps3D::SOUTHEAST);
			}
			if((tiles & dbm(vmask({S, DSE}))) == dbm(vmask({DSE}))) // S is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({S, DS}))) == dbm(vmask({DS}))) // S is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH);
			}
			if((tiles & dbm(vmask({NW, DNW}))) == dbm(vmask({DNW}))) // NW is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({W, DW}))) == dbm(vmask({DW}))) // W is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST);
			}
			if((tiles & dbm(vmask({SW, DSW}))) == dbm(vmask({DSW}))) // SW is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({UN, UNE}))) == dbm(vmask({UNE}))) // UN is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({UE}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPEAST);
			}
			if((tiles & dbm(vmask({US, USE}))) == dbm(vmask({USE}))) // US is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			break;
		case warthog::jps3D::DOWNWEST:
			if((tiles & dbm(vmask({N, NW}))) == dbm(vmask({NW}))) // N is blocked
			{
				ret |= (warthog::jps3D::NORTHWEST);
			}
			if((tiles & dbm(vmask({N, DNW}))) == dbm(vmask({DNW}))) // N is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({N, DN}))) == dbm(vmask({DN}))) // N is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTH);
			}
			if((tiles & dbm(vmask({S, SW}))) == dbm(vmask({SW}))) // S is blocked
			{
				ret |= (warthog::jps3D::SOUTHWEST);
			}
			if((tiles & dbm(vmask({S, DSW}))) == dbm(vmask({DSW}))) // S is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({S, DS}))) == dbm(vmask({DS}))) // S is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH);
			}
			if((tiles & dbm(vmask({NE, DNE}))) == dbm(vmask({DNE}))) // NE is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({E, DE}))) == dbm(vmask({DE}))) // E is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST);
			}
			if((tiles & dbm(vmask({SE, DSE}))) == dbm(vmask({DSE}))) // SE is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({UN, UNW}))) == dbm(vmask({UNW}))) // UN is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({U, UW}))) == dbm(vmask({UW}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPWEST);
			}
			if((tiles & dbm(vmask({US, USW}))) == dbm(vmask({USW}))) // US is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			break;
		case warthog::jps3D::UPNORTHEAST:
			if((tiles & dbm(vmask({DW, DNW}))) == dbm(vmask({DNW}))) // DW is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({DS, DSE}))) == dbm(vmask({DSE}))) // DS is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({D, DN}))) == dbm(vmask({DN}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTH);
			}
			if((tiles & dbm(vmask({D, DNE}))) == dbm(vmask({DNE}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({D, DE}))) == dbm(vmask({DE}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST);
			}
		case warthog::jps3D::UPNORTHWEST:
			if((tiles & dbm(vmask({DE, DNE}))) == dbm(vmask({DNE}))) // DE is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({DS, DSW}))) == dbm(vmask({DSW}))) // DS is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({D, DN}))) == dbm(vmask({DN}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTH);
			}
			if((tiles & dbm(vmask({D, DNW}))) == dbm(vmask({DNW}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({D, DW}))) == dbm(vmask({DW}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST);
			}
		case warthog::jps3D::UPSOUTHEAST:
			if((tiles & dbm(vmask({N, DNE}))) == dbm(vmask({DNE}))) // N is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHEAST);
			}
			if((tiles & dbm(vmask({DW, DSW}))) == dbm(vmask({DSW}))) // DW is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({D, DE}))) == dbm(vmask({DE}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNEAST);
			}
			if((tiles & dbm(vmask({D, DSE}))) == dbm(vmask({DSE}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({D, DS}))) == dbm(vmask({DS}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH);
			}
		case warthog::jps3D::UPSOUTHWEST:
			if((tiles & dbm(vmask({DN, DNW}))) == dbm(vmask({DNW}))) // DN is blocked
			{
				ret |= (warthog::jps3D::DOWNNORTHWEST);
			}
			if((tiles & dbm(vmask({DE, DSE}))) == dbm(vmask({DSE}))) // DE is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHEAST);
			}
			if((tiles & dbm(vmask({D, DW}))) == dbm(vmask({DW}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNWEST);
			}
			if((tiles & dbm(vmask({D, DSW}))) == dbm(vmask({DSW}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTHWEST);
			}
			if((tiles & dbm(vmask({D, DS}))) == dbm(vmask({DS}))) // D is blocked
			{
				ret |= (warthog::jps3D::DOWNSOUTH);
			}
		case warthog::jps3D::DOWNNORTHEAST:
			if((tiles & dbm(vmask({UW, UNW}))) == dbm(vmask({UNW}))) // UW is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({US, USE}))) == dbm(vmask({USE}))) // US is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({U, UN}))) == dbm(vmask({UN}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPNORTH);
			}
			if((tiles & dbm(vmask({U, UNE}))) == dbm(vmask({UNE}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({UE}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPEAST);
			}
		case warthog::jps3D::DOWNNORTHWEST:
			if((tiles & dbm(vmask({UE, UNE}))) == dbm(vmask({UE}))) // UE is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({US, USW}))) == dbm(vmask({USW}))) // US is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({U, UN}))) == dbm(vmask({UN}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPNORTH);
			}
			if((tiles & dbm(vmask({U, UNW}))) == dbm(vmask({UNW}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({U, UW}))) == dbm(vmask({UW}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPWEST);
			}
		case warthog::jps3D::DOWNSOUTHEAST:
			if((tiles & dbm(vmask({UN, UNE}))) == dbm(vmask({UNE}))) // UN is blocked
			{
				ret |= (warthog::jps3D::UPNORTHEAST);
			}
			if((tiles & dbm(vmask({UW, USW}))) == dbm(vmask({USW}))) // UW is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({U, UE}))) == dbm(vmask({UE}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPEAST);
			}
			if((tiles & dbm(vmask({U, USE}))) == dbm(vmask({USE}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({U, US}))) == dbm(vmask({US}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH);
			}
		case warthog::jps3D::DOWNSOUTHWEST:
			if((tiles & dbm(vmask({UN, UNW}))) == dbm(vmask({UNW}))) // UN is blocked
			{
				ret |= (warthog::jps3D::UPNORTHWEST);
			}
			if((tiles & dbm(vmask({UE, USE}))) == dbm(vmask({USE}))) // UE is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHEAST);
			}
			if((tiles & dbm(vmask({U, UW}))) == dbm(vmask({UW}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPWEST);
			}
			if((tiles & dbm(vmask({U, USW}))) == dbm(vmask({USW}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPSOUTHWEST);
			}
			if((tiles & dbm(vmask({U, US}))) == dbm(vmask({US}))) // U is blocked
			{
				ret |= (warthog::jps3D::UPSOUTH);
			}
		default:
			break;
	}
	return ret;
}

// These rules ALLOW diagonal transitions that cut corners.
uint32_t
warthog::jps3D::compute_natural_cc(warthog::jps3D::direction d, boost::multiprecision::uint128_t tiles)
{
	// In the shift operations below the constant values
	// correspond to bit offsets for warthog::jps::direction
	uint32_t ret = 0;
	switch(d)
	{
		case warthog::jps3D::NORTH:
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N;
			break;
		case warthog::jps3D::SOUTH:
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S;
			break;
		case warthog::jps3D::EAST:
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E;
			break;
		case warthog::jps3D::WEST:
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W;
			break;
		case warthog::jps3D::DOWN:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D;
			break;
		case warthog::jps3D::UP:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U;
			break;
		case warthog::jps3D::NORTHWEST:
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
			ret |= ((tiles & dbm(vmask({NW}))) == dbm(vmask({NW}))) << SHIFT_NW; // NW
			ret |= ((tiles & dbm(vmask({NW}))) == dbm(vmask({NW}))) << SHIFT_NW; // NW
			break;
		case warthog::jps3D::NORTHEAST:
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N;
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E;
			ret |= ((tiles & dbm(vmask({NE}))) == dbm(vmask({NE}))) << SHIFT_NE;
			break;
		case warthog::jps3D::SOUTHWEST:
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S;
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W;
			ret |= ((tiles & dbm(vmask({SW}))) == dbm(vmask({SW}))) << SHIFT_SW;
			break;
		case warthog::jps3D::SOUTHEAST:
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S;
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E;
			ret |= ((tiles & dbm(vmask({SE}))) == dbm(vmask({SE}))) << SHIFT_SE;
			break;
		case warthog::jps3D::DOWNNORTH:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D;
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N;
			ret |= ((tiles & dbm(vmask({DN}))) == dbm(vmask({DN}))) << SHIFT_DN;
			break;
		case warthog::jps3D::DOWNSOUTH:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D;
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S;
			ret |= ((tiles & dbm(vmask({DS}))) == dbm(vmask({DS}))) << SHIFT_DS;
			break;
		case warthog::jps3D::DOWNEAST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D;
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E;
			ret |= ((tiles & dbm(vmask({DE}))) == dbm(vmask({DE}))) << SHIFT_DE;
			break;
		case warthog::jps3D::DOWNWEST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D;
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W;
			ret |= ((tiles & dbm(vmask({DW}))) == dbm(vmask({DW}))) << SHIFT_DW;
			break;
		case warthog::jps3D::UPNORTH:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U;
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N;
			ret |= ((tiles & dbm(vmask({UN}))) == dbm(vmask({UN}))) << SHIFT_UN;
			break;
		case warthog::jps3D::UPSOUTH:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U;
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S;
			ret |= ((tiles & dbm(vmask({US}))) == dbm(vmask({US}))) << SHIFT_US;
			break;
		case warthog::jps3D::UPEAST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U;
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E;
			ret |= ((tiles & dbm(vmask({UE}))) == dbm(vmask({UE}))) << SHIFT_UE;
			break;
		case warthog::jps3D::UPWEST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U;
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W;
			ret |= ((tiles & dbm(vmask({UW}))) == dbm(vmask({UW}))) << SHIFT_UW;
			break;
		case warthog::jps3D::DOWNNORTHEAST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D; // D
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
			ret |= ((tiles & dbm(vmask({DN}))) == dbm(vmask({DN}))) << SHIFT_DN; // DN
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E; // E
			ret |= ((tiles & dbm(vmask({DE}))) == dbm(vmask({DE}))) << SHIFT_DE; // DE
			ret |= ((tiles & dbm(vmask({NE}))) == dbm(vmask({NE}))) << SHIFT_NE; // NE
			ret |= ((tiles & dbm(vmask({DNE}))) == dbm(vmask({DNE}))) << SHIFT_DNE; // DNE
			break;
		case warthog::jps3D::DOWNNORTHWEST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D; // D
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
			ret |= ((tiles & dbm(vmask({DN}))) == dbm(vmask({DN}))) << SHIFT_DN; // DN
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
			ret |= ((tiles & dbm(vmask({DW}))) == dbm(vmask({DW}))) << SHIFT_DW; // DW
			ret |= ((tiles & dbm(vmask({NW}))) == dbm(vmask({NW}))) << SHIFT_NW; // NW
			ret |= ((tiles & dbm(vmask({DNW}))) == dbm(vmask({DNW}))) << SHIFT_DNW; // DNW
			break;
		case warthog::jps3D::DOWNSOUTHEAST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D; // D
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S; // S
			ret |= ((tiles & dbm(vmask({DS}))) == dbm(vmask({DS}))) << SHIFT_DS; // DS
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E; // E
			ret |= ((tiles & dbm(vmask({DE}))) == dbm(vmask({DE}))) << SHIFT_DE; // DE
			ret |= ((tiles & dbm(vmask({SE}))) == dbm(vmask({SE}))) << SHIFT_SE; // SE
			ret |= ((tiles & dbm(vmask({DSE}))) == dbm(vmask({DSE}))) << SHIFT_DSE; // DSE
			break;
		case warthog::jps3D::DOWNSOUTHWEST:
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D; // D
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S; // S
			ret |= ((tiles & dbm(vmask({DS}))) == dbm(vmask({DS}))) << SHIFT_DS; // DS
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
			ret |= ((tiles & dbm(vmask({DW}))) == dbm(vmask({DW}))) << SHIFT_DW; // DW
			ret |= ((tiles & dbm(vmask({SW}))) == dbm(vmask({SW}))) << SHIFT_SW; // SW
			ret |= ((tiles & dbm(vmask({DS}))) == dbm(vmask({DSW}))) << SHIFT_DSW; // DSW
			break;
		case warthog::jps3D::UPNORTHEAST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U; // U
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
			ret |= ((tiles & dbm(vmask({UN}))) == dbm(vmask({UN}))) << SHIFT_UN; // UN
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E; // E
			ret |= ((tiles & dbm(vmask({UE}))) == dbm(vmask({UE}))) << SHIFT_UE; // UE
			ret |= ((tiles & dbm(vmask({NE}))) == dbm(vmask({NE}))) << SHIFT_NE; // NE
			ret |= ((tiles & dbm(vmask({UNE}))) == dbm(vmask({UNE}))) << SHIFT_UNE; // UNE
			break;
		case warthog::jps3D::UPNORTHWEST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U; // U
			ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
			ret |= ((tiles & dbm(vmask({UN}))) == dbm(vmask({UN}))) << SHIFT_UN; // UN
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
			ret |= ((tiles & dbm(vmask({UW}))) == dbm(vmask({UW}))) << SHIFT_UW; // UW
			ret |= ((tiles & dbm(vmask({NW}))) == dbm(vmask({NW}))) << SHIFT_NW; // NW
			ret |= ((tiles & dbm(vmask({UNW}))) == dbm(vmask({UNW}))) << SHIFT_UNW; // UNW
			break;
		case warthog::jps3D::UPSOUTHEAST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U; // U
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S; // S
			ret |= ((tiles & dbm(vmask({US}))) == dbm(vmask({US}))) << SHIFT_US;  // US
			ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E; // E
			ret |= ((tiles & dbm(vmask({UE}))) == dbm(vmask({UE}))) << SHIFT_UE; // UE
			ret |= ((tiles & dbm(vmask({SE}))) == dbm(vmask({SE}))) << SHIFT_SE; // SE
			ret |= ((tiles & dbm(vmask({USE}))) == dbm(vmask({USE}))) << SHIFT_USE; // USE
			break;
		case warthog::jps3D::UPSOUTHWEST:
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U; // U
			ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S; // S
			ret |= ((tiles & dbm(vmask({US}))) == dbm(vmask({US}))) << SHIFT_US;  // US
			ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
			ret |= ((tiles & dbm(vmask({UW}))) == dbm(vmask({UW}))) << SHIFT_UW; // UW
			ret |= ((tiles & dbm(vmask({SW}))) == dbm(vmask({SW}))) << SHIFT_SW; // SW
			ret |= ((tiles & dbm(vmask({USW}))) == dbm(vmask({USW}))) << SHIFT_USW; // USW
			break;
		default:
            ret |= ((tiles & dbm(vmask({N}))) == dbm(vmask({N}))) << SHIFT_N; // N
            ret |= ((tiles & dbm(vmask({S}))) == dbm(vmask({S}))) << SHIFT_S; // S
            ret |= ((tiles & dbm(vmask({E}))) == dbm(vmask({E}))) << SHIFT_E; // E
            ret |= ((tiles & dbm(vmask({W}))) == dbm(vmask({W}))) << SHIFT_W; // W
            ret |= ((tiles & dbm(vmask({NE}))) == dbm(vmask({NE}))) << SHIFT_NE; // NE
            ret |= ((tiles & dbm(vmask({NW}))) == dbm(vmask({NW}))) << SHIFT_NW; // NW
			ret |= ((tiles & dbm(vmask({SE}))) == dbm(vmask({SE}))) << SHIFT_SE; // SE
			ret |= ((tiles & dbm(vmask({SW}))) == dbm(vmask({SW}))) << SHIFT_SW; // SW
			ret |= ((tiles & dbm(vmask({D}))) == dbm(vmask({D}))) << SHIFT_D; // D
			ret |= ((tiles & dbm(vmask({DN}))) == dbm(vmask({DN}))) << SHIFT_DN; // DN
			ret |= ((tiles & dbm(vmask({DS}))) == dbm(vmask({DS}))) << SHIFT_DS; // DS
			ret |= ((tiles & dbm(vmask({DE}))) == dbm(vmask({DE}))) << SHIFT_DE; // DE
			ret |= ((tiles & dbm(vmask({DW}))) == dbm(vmask({DW}))) << SHIFT_DW; // DW
			ret |= ((tiles & dbm(vmask({DNE}))) == dbm(vmask({DNE}))) << SHIFT_DNE; // DNE
			ret |= ((tiles & dbm(vmask({DNW}))) == dbm(vmask({DNW}))) << SHIFT_DNW; // DNW
			ret |= ((tiles & dbm(vmask({DSE}))) == dbm(vmask({DSE}))) << SHIFT_DSE; // DSE
			ret |= ((tiles & dbm(vmask({DSW}))) == dbm(vmask({DSW}))) << SHIFT_DSW; // DSW
			ret |= ((tiles & dbm(vmask({U}))) == dbm(vmask({U}))) << SHIFT_U; // U
			ret |= ((tiles & dbm(vmask({UN}))) == dbm(vmask({UN}))) << SHIFT_UN; // UN
			ret |= ((tiles & dbm(vmask({US}))) == dbm(vmask({US}))) << SHIFT_US; // US
			ret |= ((tiles & dbm(vmask({UE}))) == dbm(vmask({UE}))) << SHIFT_UE; // UE
			ret |= ((tiles & dbm(vmask({UW}))) == dbm(vmask({UW}))) << SHIFT_UW; // UW
			ret |= ((tiles & dbm(vmask({UNE}))) == dbm(vmask({UNE}))) << SHIFT_UNE; // UNE
			ret |= ((tiles & dbm(vmask({UNW}))) == dbm(vmask({UNW}))) << SHIFT_UNW; // UNW
			ret |= ((tiles & dbm(vmask({USE}))) == dbm(vmask({USE}))) << SHIFT_USE; // USE
			ret |= ((tiles & dbm(vmask({USW}))) == dbm(vmask({USW}))) << SHIFT_USW; // USW
			break;
	}
	return ret;
}