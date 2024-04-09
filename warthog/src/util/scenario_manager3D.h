#ifndef WARTHOG_SCENARIO_MANAGER_3D_H
#define WARTHOG_SCENARIO_MANAGER_3D_H

// scenario_manager3D.h
//
// Read and generate/write scenario files
//
//	Supported formats for read:
//      - Nathan Sturtevant's MovingAI voxelmap format (https://movingai.com/benchmarks/voxels.html)
//		  (fields: mapwidth,mapheight,mapdepth,sx,sy,sz,gx,gy,gz,distance,ratio)
//
// @author: tnobes, dharabor
// @created: 2024-04-10
//

#include "experiment.h"
#include "gridmap.h"
#include "gridmap_expansion_policy.h"
#include "octile_heuristic.h"
#include "voxelmap.h"
#include "voxelmap_expansion_policy.h"
#include "voxel_heuristic.h"

#include <vector>
#include <fstream>
#include <iostream>

namespace warthog
{

class scenario_manager3D 
{
	public:
		scenario_manager3D();
		~scenario_manager3D();

		inline warthog::experiment* 
		get_experiment(unsigned int which) 
		{ 
			if(which < experiments_.size())
			{
				return experiments_[which]; 
		   	}
			return 0;
		}

		inline void 
		add_experiment(warthog::experiment* newexp) 
		{ 
			experiments_.push_back(newexp); 
		}

		inline uint32_t 
		num_experiments() 
		{ 
			return (uint32_t)experiments_.size(); 
		}

		inline size_t 
		mem()
		{
			return sizeof(*this) + 
				sizeof(warthog::experiment) * experiments_.size();
		}

		inline std::string last_file_loaded() { return sfile_; }
		inline void clear() { experiments_.clear(); }
		
		void generate_experiments(warthog::gridmap*, int num);
		void load_scenario(const char* filelocation);
		void write_scenario(std::ostream& out);
		void sort(); // organise by increasing solution length


	private:
		experiment* generate_single_experiment(warthog::gridmap*);
        void load_movingai_voxel_scenario(std::ifstream& infile, std::string map);
        void load_spl_voxel_scenario(std::ifstream& infile, std::string map);

		std::vector<warthog::experiment*> experiments_;
        std::vector<warthog::experiment*> pr_experiments_;
		std::string sfile_;
};

}

#endif

