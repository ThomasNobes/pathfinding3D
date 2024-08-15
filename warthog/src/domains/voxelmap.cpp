#include "voxelmap.h"

#include <cassert>
#include <cstring>

warthog::voxelmap::voxelmap(uint32_t w, uint32_t h, uint32_t d)
	: header_(w, h, d, "voxel")
{
	this->init_db();
}

warthog::voxelmap::voxelmap(const char* filename)
{
	strcpy(filename_, filename);
	warthog::vm_parser parser(filename);
	this->header_ = parser.get_header();

	init_db();
	// populate matrix
	for(unsigned int i = 0; i < parser.get_num_tiles(); i++)
	{
		char c = parser.get_tile_at(i);
		switch(c)
		{
			case 'O': // these terrain types are obstacles
				this->set_label(to_padded_id(i), 0);
				assert(this->get_label(to_padded_id(i)) == 0);
				this->increment_obstacles();
				break;
			default: // everything else is traversable
				this->set_label(to_padded_id(i), 1);
				assert(this->get_label(to_padded_id(i)) == 1);
				break;
		}
	}
}

warthog::voxelmap::voxelmap(const warthog::voxelmap& other)
{
    this->header_.type_ = other.header_.type_;
    this->header_.width_ = other.header_.width_;
    this->header_.height_ = other.header_.height_;
    this->header_.depth_ = other.header_.depth_;
    init_db();
    std::memcpy(db_, other.db_, (size_t)db_size_);
    this->num_obstacles_ = other.num_obstacles_;
}

void
warthog::voxelmap::init_db()
{
	// when storing the grid we pad the edges of the map with
	// zeroes. this eliminates the need for bounds checking when
	// fetching the neighbours of a node.
	this->padded_rows_before_first_row_ = 3;
	this->padded_rows_after_last_row_ = 3;
	this->padded_planes_before_first_plane_ = 3;
	this->padded_planes_after_last_plane_ = 3;

	this->padded_height_ = this->header_.height_ +
		this->padded_rows_after_last_row_ +
		this->padded_rows_before_first_row_;

	this->padded_depth_ = this->header_.depth_ +
		this->padded_planes_before_first_plane_ +
		this->padded_planes_after_last_plane_;

	// calculate # of extra/redundant padding bits required,
	// per row, to align map width with dbword size
	this->padded_width_  = this->header_.width_ + 1;
	if((padded_width_ % 64) != 0)
	{
		padded_width_ = (this->header_.width_ / 64 + 1) * 64;
	}
	this->padding_per_row_ = this->padded_width_ - this->header_.width_;

	this->dbdepth_ = padded_depth_;
	this->dbheight_ = padded_height_;
	// reduces the width of the array to be the number of dbwords that fit in a row
	this->dbwidth_ = padded_width_ >> warthog::LOG2_DBWORD_BITS;
	this->dbwidth64_ = padded_width_ >> 6;

	this->db_size_ = this->dbwidth_ * this->dbheight_ * this->dbdepth_;

	// create a one dimensional dbword array to store the grid
	this->db_ = new warthog::dbword[db_size_];
	for(unsigned int i=0; i < db_size_; i++)
	{
		db_[i] = 0;
	}

	max_id_ = db_size_-1;
}

warthog::voxelmap::~voxelmap()
{
	delete [] db_;
}

void
warthog::voxelmap::print(std::ostream& out)
{
	out << "printing padded map" << std::endl;
	out << "-------------------" << std::endl;
	out << "type "<< header_.type_ << std::endl;
	out << "width "<< this->width() << std::endl;
	out << "height "<< this->height() << std::endl;
	out << "depth "<< this->depth() << std::endl;
	out << "map" << std::endl;
	for(unsigned int z=0; z < this->depth(); z++)
	{
		for(unsigned int y=0; y < this->height(); y++)
		{
			for(unsigned int x=0; x < this->width(); x++)
			{
				char c = this->get_label(y*this->width()+x+z*this->width()*this->height());
				out << (c ? '.' : '@');
			}
		}
		out << std::endl;
	}
}

void
warthog::voxelmap::write_3dmap(const char* filename)
{
    std::ofstream out(filename);
    if(!out.is_open())
    {
        std::cerr << "err; could not open file " << filename << std::endl;
        exit(1);
    }
    
    std::string header = "voxel " + std::to_string(this->header_width()) + " " + std::to_string(this->header_height()) + " " + std::to_string(this->header_depth()) + "\n";
    out << header;
    for(unsigned int z=0; z < this->header_depth(); z++)
    {
        for(unsigned int y=0; y < this->header_height(); y++)
        {
            for(unsigned int x=0; x < this->header_width(); x++)
            {
                // adjust x, y, z to account for padding
                int px = x;
                // int px = x + padding_per_row_;
                int py = y + padded_rows_before_first_row_;
                int pz = z + padded_planes_before_first_plane_;
                // write (x, y, z) to file if it is an obstacle
                bool val = this->get_label(py*this->width()+px+pz*this->width()*this->height());
                if(!val)
                {
                    out << x << " " << y << " " << z << "\n";
                }
            }
        }
    }
    out.close();
}
