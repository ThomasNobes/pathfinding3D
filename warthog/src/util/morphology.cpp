#include "morphology.h"

bool
warthog::morphology::cwiseProduct(const Matrix &input, const Matrix &kernel, int sx, int sy, int sz, int width, int height, int depth)
{
    for(int i = 0; i < width; ++i) 
    {
        for(int j = 0; j < height; ++j) 
        {
            for(int k = 0; k < depth; ++k) 
            {
                if(input.get(sx + i, sy + j, sz + k) && kernel.get(i, j, k)) // for binary we use && instead of *
                {
                    return true; // any non-zero element means we want to fill this cell
                }
            }
        }
    }
    return false;
}

warthog::dbword*
warthog::morphology::Convolution3D(const Matrix &input, const Matrix &kernel, const int padding)
{
    const int input_width = input.width();
    const int input_height = input.height();
    const int input_depth = input.depth();
    const int kernel_width = kernel.width();
    const int kernel_height = kernel.height();
    const int kernel_depth = kernel.depth();
    const int width = input.width() - kernel_width + 2*padding + 1;
    const int height = input.height() - kernel_height + 2*padding + 1;
    const int depth = input.depth() - kernel_depth + 2*padding + 1;

    Matrix result = Matrix(width, height, depth);
    
    // used to avoid having to copy all of the input data
    // when padding would be applied
    auto fit_dims = [&padding](int pos, int k, int length) 
    {
        int input = pos - padding;
        int kernel = 0;
        int size = k;
        if (input < 0) 
        {
            kernel = -input;
            size += input;
            input = 0;
        }
        if (input + size > length) 
        {
            size = length - input;
        }
        return std::make_tuple(input, kernel, size);
    };


    // slide the kernel over the input (ac ross each axis).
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
                    auto input_tile = input.block(input_i, input_j, input_k, input.width(), input.height(), input.depth());
                    auto input_kernel = kernel.block(kernel_i, kernel_j, kernel_k, kernel.width(), kernel.height(), kernel.depth());
                    bool val = warthog::morphology::cwiseProduct(input_tile, input_kernel, i, j, k, kernel_width, kernel_height, kernel_depth);
                    if(val) { result.set(i, j, k, val); }
                }
            }
        }
    }

    return result.data();
}

warthog::dbword*
warthog::morphology::dilate3D(warthog::dbword* input, uint32_t width, uint32_t height, uint32_t depth, int diameter)
{
    Matrix kernel(diameter, diameter, diameter, true);
    Matrix input_matrix(input, width, height, depth);
    return warthog::morphology::Convolution3D(input_matrix, kernel, kernel.width() - 2);
}
