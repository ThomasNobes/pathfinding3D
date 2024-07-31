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
        Matrix(int width, int height, int depth, bool fill=false)
                : width_(width), height_(height), depth_(depth)
        {
            data_ = new warthog::dbword[width * height * depth];
            if(fill) { std::fill(data_, data_ + width * height * depth, 1); }
        }
        
        Matrix(warthog::dbword* data, int width, int height, int depth)
                : width_(width), height_(height), depth_(depth)
        {
            data_ = data;
        }

        ~Matrix()
        {
            delete[] data_;
        }

        double
        get(int x, int y, int z) const
        {
            return data_[x + y * width_ + z * width_ * height_];
        }

        void
        set(int x, int y, int z, double value)
        {
            data_[x + y * width_ + z * width_ * height_] = value;
        }

        Matrix
        block(int x, int y, int z, int width, int height, int depth) const
        {
            Matrix block(width, height, depth);
            for(int i = 0; i < width; ++i) 
            {
                for(int j = 0; j < height; ++j) 
                {
                    for(int k = 0; k < depth; ++k) 
                    {
                        bool val = get(x + i, y + j, z + k);
                        if(val) { block.set(i, j, k, val); }
                    }
                }
            }
            return block;
        }

        int width() const { return width_; }
        int height() const { return height_; }
        int depth() const { return depth_; }
        
        warthog::dbword* data() { return data_; }

    private:
        warthog::dbword* data_;
        int width_;
        int height_;
        int depth_;
};

// NB: we assume binary cwise product (if any element is non-zero, return true)
bool
cwiseProduct(const Matrix &input, const Matrix &kernel, int sx, int sy, int sz, int width, int height, int depth);


warthog::dbword*
Convolution3D(const Matrix &input, const Matrix &kernel, const int padding);

warthog::dbword*
dilate3D(warthog::dbword* input, uint32_t width, uint32_t height, uint32_t depth, int diameter);

}

}

#endif

