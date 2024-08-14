#include "morphology.h"

bool
warthog::morphology::cwiseProduct(Matrix &input, Matrix &kernel, int sx, int sy, int sz, int width, int height, int depth)
{
    for(int i = 0; i < width; i++) 
    {
        for(int j = 0; j < height; j++) 
        {
            for(int k = 0; k < depth; k++) 
            {
                if(!input.get_label(i, j, k) && !kernel.get_label(i, j, k))
                {
                    return false; // any obstacle (zero = non-traversable) element means we want to lock this cell
                }
            }
        }
    }
    return true;
}

warthog::dbword*
warthog::morphology::Convolution3D(Matrix &input, Matrix &kernel, const int padding)
{
    const int kernel_width = kernel.width();
    const int kernel_height = kernel.height();
    const int kernel_depth = kernel.depth();
    const int input_width = input.width();
    const int input_height = input.height();
    const int input_depth = input.depth();
    const int width = input.width() - kernel_width + 2*padding + 1;
    const int height = input.height() - kernel_height + 2*padding + 1;
    const int depth = input.depth() - kernel_depth + 2*padding + 1;

    Matrix result = Matrix(width, height, depth); // everything is traversable by default

    // used to avoid having to copy all of the input data
    // when padding would be applied
    auto fit_dims = [&padding](int pos, int a, int length) 
    {
        int input = pos - padding;
        int kernel = 0;
        int size = a;
        if(input < 0) 
        {
            kernel = -input;
            size += input;
            input = 0;
        }
        if(input + size > length) 
        {
            size = length - input;
        }
        return std::make_tuple(input, kernel, size);
    };

    // slide the kernel over the input (across each axis).
    // check that the kernel fits within the input bounds (i.e., size > 0)
    for(int i = 0; i < width; ++i)
    {
        const auto [input_i, kernel_i, size_i] = fit_dims(i, kernel_width, input_width);
        for(int j = 0; size_i > 0 && j < height; ++j) 
        {
            const auto [input_j, kernel_j, size_j] = fit_dims(j, kernel_height, input_height);
            for(int k = 0; size_j > 0 && k < depth; ++k) 
            {
                const auto [input_k, kernel_k, size_k] = fit_dims(k, kernel_depth, input_depth);
                if(size_k > 0)
                {
                    // the kernel is centered over a box of the input (same size)
                    // perform the coefficient-wise product of the matrices (checks overlap of non-zero elements)
                    Matrix input_kernel = kernel.block(kernel_i, kernel_j, kernel_k, size_i, size_j, size_k);
                    Matrix input_tile = input.block(input_i, input_j, input_k, size_i, size_j, size_k);
                    bool val = warthog::morphology::cwiseProduct(input_tile, input_kernel, input_i, input_j, input_k, size_i, size_j, size_k);
                    if(!val) { result.set_label(i, j, k, val); }
                    input_kernel.free(); // NB: avoid memory explosion along strides
                    input_tile.free();
                }
            }
        }
    }

    kernel.free();
    return result.data();
}

warthog::dbword*
warthog::morphology::dilate3D(warthog::dbword* input, uint32_t width, uint32_t height, uint32_t depth, int size)
{
    Matrix kernel(1+2*size, 1+2*size, 1+2*size, false);
    Matrix input_matrix(input, width, height, depth);
    return warthog::morphology::Convolution3D(input_matrix, kernel, kernel.width() - 2);
}
