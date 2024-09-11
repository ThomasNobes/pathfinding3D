#include "dummy_listener.h"
#include "flexible_astar.h"
#include "scenario_manager.h"
#include "problem_instance.h"

#include <cstdlib>
#include <cstring>

static uint32_t head_offset = 0;
static uint32_t tail_offset = 0;
static const int MAXTRIES=10000000;

warthog::scenario_manager::scenario_manager() 
{
}

warthog::scenario_manager::~scenario_manager()
{
	for(unsigned int i=0; i < experiments_.size(); i++)
	{
		delete experiments_[i];
	}
	experiments_.clear();
}

void 	
warthog::scenario_manager::generate_experiments(
		warthog::gridmap* map, int num) 
{
	assert(map); // need a test here; throw exception if absMap is null
	
	head_offset = tail_offset = 0;
	int tries=0;
	int generated=0;
	while(generated < num)
	{	
		if(tries >= MAXTRIES)
		{
			std::cerr << "err; scenario_manager::generate_experiments"
				<< " tried "<<tries << " times but could not generate "
				"a valid experiment. giving up.\n";
			exit(1);
		}
		
		experiment* exp = generate_single_experiment(map); 
		if(exp != NULL) 
		{
			this->add_experiment(exp);
			generated++;
			if((generated % 10) == 0)
			{
				head_offset += 10;
				tail_offset += 20;
				std::cerr << "\rgenerated: "<< generated << "/" << num;
				std::cerr << std::flush;
			}
		}
		tries++;
		if((tries % 5) == 0)
		{
			head_offset += 5;
			tail_offset += 10;
		}
	}
	std::cerr << " experiments." << std::endl;
	sort();
}

warthog::experiment* 
warthog::scenario_manager::generate_single_experiment(warthog::gridmap* map)
{
	warthog::gridmap_expansion_policy expander(map);
	warthog::octile_heuristic heuristic(map->width(), map->height());
    warthog::pqueue_min open;
    warthog::dummy_listener listener;
	warthog::flexible_astar<
		warthog::octile_heuristic,
	   	warthog::gridmap_expansion_policy, 
        warthog::pqueue_min, warthog::dummy_listener>
            astar(&heuristic, &expander, &open, &listener);

	warthog::experiment* newexp;
	uint32_t raw_mapsize = map->header_height() * map->header_width();

	uint32_t window_size = (uint32_t)(raw_mapsize * 0.01);
	if(head_offset + window_size >= raw_mapsize)
		head_offset = 0;
	if(tail_offset + window_size >= raw_mapsize)
		tail_offset = 0;

	uint32_t id1 = 
        map->to_padded_id(
            (((uint32_t)rand() % window_size) + head_offset) % raw_mapsize);
	uint32_t id2 = 
        map->to_padded_id(
            (raw_mapsize - (((uint32_t)rand() % window_size) + tail_offset)) % raw_mapsize);
    warthog::problem_instance pi(id1, id2);
    warthog::solution sol;
	astar.get_path(pi, sol);

	if(sol.sum_of_edge_costs_ == warthog::INF32)
	{
	//	std::cout << " no path;" <<std::endl;
		return 0;
	}
	//std::cout << " found path;" << std::endl;
		
	uint32_t x1, x2, y1, y2;
	map->to_unpadded_xy(id1,x1,y1);
	map->to_unpadded_xy(id2, x2, y2);
	newexp = new experiment(x1, y1, x2, y2, 
			map->header_width(), map->header_height(), 
			sol.sum_of_edge_costs_, std::string(map->filename()));
	return newexp;
}


void 
warthog::scenario_manager::load_search_output(const char* filelocation)
{
	std::ifstream infile;
	infile.open(filelocation,std::ios::in);

	if(!infile.good())
	{
		std::cerr << "err; scenario_manager::load_search_output "
		<< "Invalid search output file: "<<filelocation << std::endl;
		infile.close();
		exit(1);
	}

	sfile_ = filelocation;
    std::string str_filelocation = filelocation;

    char buf[1024];
    infile.getline(buf, 1024);
    if(strstr(buf, "id\t")) // light check
	{
        // read tsv file into data
        std::vector<std::pair<std::string, std::vector<std::string>>> data = read_csv(str_filelocation, '\t');
        
        std::string id, diam, spath;
        std::vector<int> ids;
        std::vector<double> diams;
        std::vector<std::vector<uint32_t>> spaths;
        // loop through each key in the data and check it matches the corresponding variable
        for(unsigned int i = 0; i < data.size(); i++)
        {
            if(data.at(i).first == "id")
            {
                for(unsigned int j = 0; j < data.at(i).second.size(); j++)
                {
                    ids.push_back(std::stoi(data.at(i).second.at(j)));
                }
            }
            if(data.at(i).first == "diam")
            {
                for(unsigned int j = 0; j < data.at(i).second.size(); j++)
                {
                    diams.push_back(std::stod(data.at(i).second.at(j)));
                }
            }
            if(data.at(i).first == "solpath")
            {
                for(unsigned int j = 0; j < data.at(i).second.size(); j++)
                {
                    std::vector<uint32_t> spath;
                    std::string str = data.at(i).second.at(j);
                    std::string delimiter = " "; // NB: node ids separated by spaces in solpath
                    size_t pos = 0;
                    std::string token;
                    while ((pos = str.find(delimiter)) != std::string::npos) {
                        token = str.substr(0, pos);
                        // need to remove "path=" from first token
                        if (token.find("path=") != std::string::npos)
                        {
                            token.erase(0, 5);
                        }
                        spath.push_back(std::stoi(token));
                        str.erase(0, pos + delimiter.length());
                    }
                    spaths.push_back(spath);
                }
            }
        }
        search_output_ = search_output();
        search_output_.ids = ids;
        search_output_.diams = diams;
        search_output_.spaths = spaths;
	}
	else
	{
		std::cerr << "err; scenario_manager::load_search_output "
			<< " search output file file not in warthog(tsv) format\n";
		infile.close();
		exit(1);
	}
	infile.close();
}

void 
warthog::scenario_manager::load_scenario(const char* filelocation, bool sanity_check)
{
	std::ifstream infile;
	infile.open(filelocation,std::ios::in);
    sanity_check_ = sanity_check;

	if(!infile.good())
	{
		std::cerr << "err; scenario_manager::load_scenario "
		<< "Invalid scenario file: "<<filelocation << std::endl;
		infile.close();
		exit(1);
	}

	sfile_ = filelocation;
    std::string str_filelocation = filelocation;

    char buf[1024];
    infile.getline(buf, 1024);
    if(strstr(buf, "version 1"))
	{
        int oldpos = infile.tellg();  // stores the line position
        char buf2[1024];
        infile.getline(buf2, 1024);
        char *tmp = strstr(buf2, ".3dmap");
        if (tmp)
        {
            // Moving AI format voxel scenarios
            char ch = '/';
            std::string maplocation = 
                str_filelocation.substr(0, str_filelocation.rfind(ch)+1)
                + (std::string)buf2;
            load_movingai_voxel_scenario(infile, maplocation);
        }
        else
        {
            infile.seekg(oldpos); // return to previous line
            // GPPC format scenarios
		    load_gppc_scenario(infile);
        }
	}
    else if(strstr(buf, "version 2"))
	{
        int oldpos = infile.tellg();  // stores the line position
        char buf2[1024];
        infile.getline(buf2, 1024);
        char *tmp = strstr(buf2, ".3dmap");
        if (tmp) // we assume that MovingAI formats do not have a version 2
        {
            // ShortestPathLab format voxel scenarios (include directional bias)
            char ch = '/';
            std::string maplocation = 
                str_filelocation.substr(0, str_filelocation.rfind(ch)+1)
                + (std::string)buf2;
            load_spl_voxel_scenario(infile, maplocation);
        }
        else
        {
            infile.seekg(oldpos); // return to previous line
            // GPPC format scenarios
		    load_gppc_scenario(infile);
        }
	}
    else if(strstr(buf, "version PR"))
    {
        int oldpos = infile.tellg();  // stores the line position
        char buf2[1024];
        infile.getline(buf2, 1024);
        char *tmp = strstr(buf2, ".3dmap");
        if (tmp)
        {
            // SPL PipeRouting (PR) format voxel scenarios
            // includes additional info---pipe diameter and touch points
            char ch = '/';
            std::string maplocation = 
                str_filelocation.substr(0, str_filelocation.rfind(ch)+1)
                + (std::string)buf2;
            load_pr_voxel_scenario(infile, maplocation);
        }
        else
        {
            infile.seekg(oldpos); // return to previous line
            // GPPC format scenarios
		    load_gppc_scenario(infile);
        }
    }
	else
	{
		std::cerr << "err; scenario_manager::load_scenario "
			<< " scenario file not in GPPC format\n";
		infile.close();
		exit(1);
	}
	infile.close();
}

// V1.0 is the version officially supported by HOG
void 
warthog::scenario_manager::load_gppc_scenario(std::ifstream& infile)
{
	uint32_t sizeX = 0, sizeY = 0; 
	uint32_t bucket;
	std::string map;  
	uint32_t xs, ys, xg, yg;
	std::string dist;

	while(infile>>bucket>>map>>sizeX>>sizeY>>xs>>ys>>xg>>yg>>dist)
	{
		double dbl_dist = strtod(dist.c_str(),0);
		experiments_.push_back(
				new experiment(xs,ys,xg,yg,sizeX,sizeY,dbl_dist,map));

		int32_t precision = 0;
		if(dist.find(".") != std::string::npos)
		{
			precision = ((int32_t)dist.size() - (int32_t)(dist.find(".")+1));
		}
		experiments_.back()->set_precision(precision);
	}
}

void 
warthog::scenario_manager::load_movingai_voxel_scenario(std::ifstream& infile, std::string map)
{
    std::cout << "map: " << map << "\n";
    // obtain the map size
    unsigned int sizeX, sizeY, sizeZ;
    std::ifstream mapfile;
    mapfile.open(map,std::ios::in);
	if(!mapfile.good())
	{
		std::cerr << "err; scenario_manager::load_scenario "
		<< "Invalid map file: "<< map << std::endl;
		mapfile.close();
		exit(1);
	}

    unsigned int sx, sy, sz, gx, gy, gz;
	std::string dist, h_error;

    std::string type;
    mapfile >> type >> sizeX >> sizeY >> sizeZ;
    mapfile.close();

	while(infile>>sx>>sy>>sz>>gx>>gy>>gz>>dist>>h_error)
	{
		double dbl_dist = strtod(dist.c_str(),0);
		experiments_.push_back(
				new experiment(sx,sy,sz,gx,gy,gz,sizeX,sizeY,sizeZ,dbl_dist,map));

		int precision = 0;
		if(dist.find(".") != std::string::npos)
		{
			precision = dist.size() - (dist.find(".")+1);
		}
		experiments_.back()->set_precision(precision);
	}

    // sanity check
    if(experiments_.size() == 0) { return; }

    warthog::voxelmap vm(experiments_.at(0)->map().c_str());
    for(uint32_t i = 0; i < experiments_.size(); i++)
    {
        if(experiments_.at(i)->map() != experiments_.at(0)->map())
        {
            std::cerr << "err; scenario file contains instances for multiple different maps\n";
            exit(EINVAL);
        }
        if(vm.header_width() != experiments_.at(i)->mapwidth())
        {
            std::cerr << "err; instance " << i+1 << " map-width value doesn't match actual map width\n";
            exit(EINVAL);
        }
        if(vm.header_height() != experiments_.at(i)->mapheight())
        {
            std::cerr << "err; instance " << i+1 << " map-height value doesn't match actual map height\n";
            exit(EINVAL);
        }
        if(vm.header_depth() != experiments_.at(i)->mapdepth())
        {
            std::cerr << "err; instance " << i+1 << " map-depth value doesn't match actual map depth\n";
            exit(EINVAL);
        }
        if(vm.get_label(vm.to_padded_id(experiments_.at(i)->startx(), experiments_.at(i)->starty(), experiments_.at(i)->startz())) == 0)
        {
            std::cerr << "err; instance " << i+1 << " has non-traversable start location\n";
            exit(EINVAL);
        }
        if(vm.get_label(vm.to_padded_id(experiments_.at(i)->goalx(), experiments_.at(i)->goaly(), experiments_.at(i)->goalz())) == 0)
        {
            std::cerr << "err; instance " << i+1 << " has non-traversable goal location\n";
            exit(EINVAL);
        }
    }
}

void 
warthog::scenario_manager::load_spl_voxel_scenario(std::ifstream& infile, std::string map)
{
    // differs from movingai_voxel_scenarios in that it includes directional bias ratios
    std::cout << "map: " << map << "\n";
    // obtain the map size
    unsigned int sizeX, sizeY, sizeZ;
    std::ifstream mapfile;
    mapfile.open(map,std::ios::in);
	if(!mapfile.good())
	{
		std::cerr << "err; scenario_manager::load_scenario "
		<< "Invalid map file: "<< map << std::endl;
		mapfile.close();
		exit(1);
	}

    unsigned int sx, sy, sz, gx, gy, gz;
	std::string dist, h_error, d_bias;

    std::string type;
    mapfile >> type >> sizeX >> sizeY >> sizeZ;
    mapfile.close();

	while(infile>>sx>>sy>>sz>>gx>>gy>>gz>>dist>>h_error>>d_bias)
	{
		double dbl_dist = strtod(dist.c_str(),0);
		experiments_.push_back(
				new experiment(sx,sy,sz,gx,gy,gz,sizeX,sizeY,sizeZ,dbl_dist,map));

		int precision = 0;
		if(dist.find(".") != std::string::npos)
		{
			precision = dist.size() - (dist.find(".")+1);
		}
		experiments_.back()->set_precision(precision);
	}

    // sanity check
    if(experiments_.size() == 0) { return; }

    warthog::voxelmap vm(experiments_.at(0)->map().c_str());
    for(uint32_t i = 0; i < experiments_.size(); i++)
    {
        if(experiments_.at(i)->map() != experiments_.at(0)->map())
        {
            std::cerr << "err; scenario file contains instances for multiple different maps\n";
            exit(EINVAL);
        }
        if(vm.header_width() != experiments_.at(i)->mapwidth())
        {
            std::cerr << "err; instance " << i+1 << " map-width value doesn't match actual map width\n";
            exit(EINVAL);
        }
        if(vm.header_height() != experiments_.at(i)->mapheight())
        {
            std::cerr << "err; instance " << i+1 << " map-height value doesn't match actual map height\n";
            exit(EINVAL);
        }
        if(vm.header_depth() != experiments_.at(i)->mapdepth())
        {
            std::cerr << "err; instance " << i+1 << " map-depth value doesn't match actual map depth\n";
            exit(EINVAL);
        }
        if(vm.get_label(vm.to_padded_id(experiments_.at(i)->startx(), experiments_.at(i)->starty(), experiments_.at(i)->startz())) == 0)
        {
            std::cerr << "err; instance " << i+1 << " has non-traversable start location\n";
            exit(EINVAL);
        }
        if(vm.get_label(vm.to_padded_id(experiments_.at(i)->goalx(), experiments_.at(i)->goaly(), experiments_.at(i)->goalz())) == 0)
        {
            std::cerr << "err; instance " << i+1 << " has non-traversable goal location\n";
            exit(EINVAL);
        }
    }
}

void 
warthog::scenario_manager::load_pr_voxel_scenario(std::ifstream& infile, std::string map)
{
    // differs from .3dscen format in that it includes pipe diameter and touch points
    std::cout << "map: " << map << "\n";
    // obtain the map size
    unsigned int sizeX, sizeY, sizeZ;
    std::ifstream mapfile;
    mapfile.open(map,std::ios::in);
	if(!mapfile.good())
	{
		std::cerr << "err; scenario_manager::load_scenario "
		<< "Invalid map file: "<< map << std::endl;
		mapfile.close();
		exit(1);
	}

    unsigned int sx, sy, sz, gx, gy, gz, stx, sty, stz, etx, ety, etz, bx, by, bz, bx2, by2, bz2;
    double diam;
    bool in_skirt;
	std::string dist = "1.00000"; // hardcoded for 5 decimal places (we do not know optimal sol)

    std::string type;
    mapfile >> type >> sizeX >> sizeY >> sizeZ;
    mapfile.close();

	while(infile>>sx>>sy>>sz>>gx>>gy>>gz>>diam>>stx>>sty>>stz>>etx>>ety>>etz>>in_skirt)
	{
        bx = by = bz = bx2 = by2 = bz2 = 0;
        if(in_skirt)
        {
            infile>>bx>>by>>bz>>bx2>>by2>>bz2;
        }
		experiments_.push_back(
				new experiment(sx,sy,sz,gx,gy,gz,sizeX,sizeY,sizeZ,(double)diam,map));
        pr_experiments_.push_back(
                new experiment(stx,sty,stz,etx,ety,etz,sizeX,sizeY,sizeZ,(double)diam,map));
        skirt_bounding_boxes_.push_back(
                new experiment(bx,by,bz,bx2,by2,bz2,sizeX,sizeY,sizeZ,(double)in_skirt,map));

		int precision = 0;
		if(dist.find(".") != std::string::npos)
		{
			precision = dist.size() - (dist.find(".")+1);
		}
		experiments_.back()->set_precision(precision);
		pr_experiments_.back()->set_precision(precision);
	}

    // sanity check
    if(experiments_.size() == 0) { return; }

    if(sanity_check_)
    {
        warthog::voxelmap vm(experiments_.at(0)->map().c_str());
        for(uint32_t i = 0; i < experiments_.size(); i++)
        {
            if(experiments_.at(i)->map() != experiments_.at(0)->map())
            {
                std::cerr << "err; scenario file contains instances for multiple different maps\n";
                exit(EINVAL);
            }
            if(vm.header_width() != experiments_.at(i)->mapwidth())
            {
                std::cerr << "err; instance " << i+1 << " map-width value doesn't match actual map width\n";
                exit(EINVAL);
            }
            if(vm.header_height() != experiments_.at(i)->mapheight())
            {
                std::cerr << "err; instance " << i+1 << " map-height value doesn't match actual map height\n";
                exit(EINVAL);
            }
            if(vm.header_depth() != experiments_.at(i)->mapdepth())
            {
                std::cerr << "err; instance " << i+1 << " map-depth value doesn't match actual map depth\n";
                exit(EINVAL);
            }
            if(vm.get_label(vm.to_padded_id(experiments_.at(i)->startx(), experiments_.at(i)->starty(), experiments_.at(i)->startz())) == 0)
            {
                std::cerr << "err; instance " << i+1 << " has non-traversable start location\n";
                exit(EINVAL);
            }
            if(vm.get_label(vm.to_padded_id(experiments_.at(i)->goalx(), experiments_.at(i)->goaly(), experiments_.at(i)->goalz())) == 0)
            {
                std::cerr << "err; instance " << i+1 << " has non-traversable goal location\n";
                exit(EINVAL);
            }
        }
    }
}

void 
warthog::scenario_manager::write_scenario(std::ostream& scenariofile)
{

	std::cerr << "dumping scenario file..\n";
	if(experiments_.size() == 0) // nothing to write
		return;

	//std::ofstream scenariofile;
	scenariofile.precision(16);
	//scenariofile.open(filelocation, std::ios::out);
	scenariofile << "version 1" << std::endl;

	for(unsigned int i=0; i<experiments_.size(); i++)
	{	
		experiment*	cur = experiments_.at(i);
		cur->print(scenariofile);
		scenariofile << std::endl;
	}
	//scenariofile.close();		
}

void 
warthog::scenario_manager::sort()
{
	for(unsigned int i=0; i < experiments_.size(); i++)
	{
		for(unsigned int j = i; j < experiments_.size(); j++)
		{
			if(experiments_.at(j)->distance() <
				   	experiments_.at(i)->distance())
			{
				experiment* tmp = experiments_.at(i);
				experiments_.at(i) = experiments_.at(j);
				experiments_.at(j) = tmp;
			}
		}
	}
}
