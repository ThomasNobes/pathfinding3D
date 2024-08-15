#ifndef WARTHOG_MORPHOLOGY_H
#define WARTHOG_MORPHOLOGY_H

// morphology.h
//
// Implements morpohlogy operations such as
// dilation & erosion on a gridmap.
//
// @author: tnobes
// @created: 2024-04-29
//
#include "constants.h"

#include <vector>


namespace warthog
{

namespace morphology
{

class Matrix
{
    public:
        Matrix(int width, int height, int depth, bool free=true)
                : inplace_(false), width_(width), height_(height), depth_(depth)
        {
            int size = width * height * depth;
            data_ = new warthog::dbword[size];
            int val; 
            if(free) { val = 255; } // default: everything is traversable - max byte value
            else { val = 0; } // nothing is traversable (obstacles)
            // initialise data_
            for(unsigned int i=0; i < size; i++)
            {
                data_[i] = val;
            }
            max_id_ = size - 1;
        }
        
        Matrix(warthog::dbword* data, int width, int height, int depth, bool inplace=false)
                : inplace_(inplace), width_(width), height_(height), depth_(depth)
        {
            // default is to create a new copy of the data
            if(!inplace_)
            {
                int size = (width >> warthog::LOG2_DBWORD_BITS) * height * depth;
                data_ = new warthog::dbword[size];
                std::memcpy(data_, data, size*sizeof(warthog::dbword));
                max_id_ = width * height * depth - 1;
            }
            // we can also create a matrix that uses the data in-place
            else
            {
                data_ = data;
                max_id_ = width * height * depth - 1;
            }
        }

        ~Matrix()
        {
            if(!inplace_)
            {
                delete[] data_;
            }
        }

        inline warthog::dbword
        get_label(int x, int y, int z)
        {
            return this->get_label(x + y * width_ + z * width_ * height_);
        }

        inline warthog::dbword
		get_label(uint32_t padded_id)
		{
			// now we can fetch the label
			warthog::dbword bitmask = 1;
			bitmask <<= (padded_id & warthog::DBWORD_BITS_MASK);
			uint32_t dbindex = padded_id >> warthog::LOG2_DBWORD_BITS;
			if(dbindex > max_id_) { return 0; }
			return (data_[dbindex] & bitmask) != 0;
		}

        inline void
        set_label(int x, int y, int z, bool label)
        {
            this->set_label(x + y * width_ + z * width_ * height_, label);
        }

        inline void
		set_label(uint32_t padded_id, bool label)
		{
			warthog::dbword bitmask =
				(1 << (padded_id & warthog::DBWORD_BITS_MASK));
			uint32_t dbindex = padded_id >> warthog::LOG2_DBWORD_BITS;
			if(dbindex > max_id_) { return; }

			if(label)
			{
				data_[dbindex] |= bitmask;
			}
			else
			{
				data_[dbindex] &= ~bitmask;
			}
		}

        Matrix
        block(int x, int y, int z, int width, int height, int depth)
        {
            Matrix mblock(width, height, depth);
            for(int i = 0; i < width; ++i) 
            {
                for(int j = 0; j < height; ++j) 
                {
                    for(int k = 0; k < depth; ++k) 
                    {
                        bool val = get_label(x + i, y + j, z + k);
                        if(!val) { mblock.set_label(i, j, k, val); }
                    }
                }
            }
            return mblock;
        }

        int width() const { return width_; }
        int height() const { return height_; }
        int depth() const { return depth_; }
        
        warthog::dbword* data() { return data_; }

    private:
        bool inplace_;
        warthog::dbword* data_;
        int width_;
        int height_;
        int depth_;
        uint32_t max_id_;
};

// NB: we assume binary cwise product
bool
cwiseProduct(Matrix &input, Matrix &kernel, int sx, int sy, int sz, int width, int height, int depth);

void
Convolution3D(Matrix &input, Matrix &base_input, Matrix &kernel, const int padding,
            int padding_per_row, int padded_rows_before_first_row, int padded_planes_before_first_plane);

void
dilate3D(warthog::dbword* input, uint32_t width, uint32_t height, uint32_t depth, int diameter,
            int padding_per_row, int padded_rows_before_first_row, int padded_planes_before_first_plane);

}

}

#endif

