#ifndef WARTHOG_SCENARIO_MANAGER_H
#define WARTHOG_SCENARIO_MANAGER_H

// scenario_manager.h
//
// Read and generate/write scenario files
//
//	Supported formats for read:
//	    - GPPC 1.0 format (as at 2012 Grid-based Path Planning Competition)
//		  (fields: bucket,map,mapwidth,mapheight,sx,sy,gx,gy,distance)
//      - Nathan Sturtevant's MovingAI voxelmap format (https://movingai.com/benchmarks/voxels.html)
//		  (fields: mapwidth,mapheight,mapdepth,sx,sy,sz,gx,gy,gz,distance,ratio)
//	    - DIMACS format (as at the 9th DIMACS Implementation Challenge)
//	      (fields: q [source-id] [target-id])
//
//	Supported formats for generate/write:
//	    - GPPC 1.0 format (as at 2012 Grid-based Path Planning Competition)
//
// @author: dharabor
// @created: 21/08/2012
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
    
struct search_output
{
    std::vector<int> ids;
    std::vector<double> diams;
    std::vector<std::vector<uint32_t>> spaths;
};

class scenario_manager 
{
	public:
		scenario_manager();
		~scenario_manager();

		inline warthog::experiment* 
		get_experiment(unsigned int which) 
		{ 
			if(which < experiments_.size())
			{
				return experiments_[which]; 
		   	}
			return 0;
		}

        inline warthog::experiment* 
		get_pr_experiment(unsigned int which) 
		{ 
			if(which < pr_experiments_.size())
			{
				return pr_experiments_[which]; 
		   	}
			return 0;
		}
        
        inline warthog::search_output
		get_search_output() 
		{ 
			return search_output_;
		}

        inline warthog::experiment* 
		get_skirt_bounding_box(unsigned int which) 
		{ 
			if(which < skirt_bounding_boxes_.size())
			{
				return skirt_bounding_boxes_[which]; 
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
		void load_scenario(const char* filelocation, bool sanity_check=true);
		void write_scenario(std::ostream& out);
		void load_search_output(const char* filelocation);
		void sort(); // organise by increasing solution length


	private:
		experiment* generate_single_experiment(warthog::gridmap*);
		void load_gppc_scenario(std::ifstream& infile);
        void load_movingai_voxel_scenario(std::ifstream& infile, std::string map);
        void load_spl_voxel_scenario(std::ifstream& infile, std::string map);
        void load_pr_voxel_scenario(std::ifstream& infile, std::string map);

		std::vector<warthog::experiment*> experiments_;
        std::vector<warthog::experiment*> pr_experiments_;
        std::vector<warthog::experiment*> skirt_bounding_boxes_;
		std::string sfile_;
        warthog::search_output search_output_;
        
        bool sanity_check_;
        
    public:
        
        std::vector<std::pair<std::string, std::vector<std::string>>>
        read_csv(std::string filename, char delimiter='\t')
        {
            // Reads a CSV file into a vector of <string, vector<string>> pairs where
            // each pair represents <column name, column values>

            // Create a vector of <string, string vector> pairs to store the result
            std::vector<std::pair<std::string, std::vector<std::string>>> result;

            // Create an input filestream
            std::ifstream myFile(filename);
            if(!myFile.is_open()) throw std::runtime_error("Could not open file");

            std::string line, colname;
            std::string val;

            // Read the column names
            if(myFile.good())
            {
                // Extract the first line in the file
                std::getline(myFile, line);
                std::stringstream ss(line);

                // Extract each column name and add to result
                while(std::getline(ss, colname, delimiter)){
                    result.push_back({colname, std::vector<std::string> {}});
                }
            }

            // Read data, line by line
            while(std::getline(myFile, line))
            {
                std::stringstream ss(line);
                int colIdx = 0;
                
                while(std::getline(ss, val, delimiter)){
                    // Add the current integer to the 'colIdx' column's values vector
                    result.at(colIdx).second.push_back(val);
                    
                    // If the next token is a comma, ignore it and move on
                    if(ss.peek() == delimiter) ss.ignore();
                    
                    colIdx++;
                }
            }
            myFile.close();

            return result;
        }

};

}

#endif

