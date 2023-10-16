#include <vtkImageActor.h>
#include <vtkImageDilateErode3D.h>
#include <vtkImageMapper3D.h>
#include <vtkInteractorStyleImage.h>
#include <vtkNamedColors.h>
#include <vtkNew.h>
#include <vtkPNGReader.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>


// Takes in a .3dmap file, a radius, and dilates it by the radius
int dilate(std::istream& input, std::ostream& output, int radius)
{
    // first, we read the obstacles from the .3dmap file
    // (header = voxel [width] [height] [depth])
    // (body = [obstacle X] [obstacle Y] [obstacle Z]
    //  ...)
    int width, height, depth;
    // std::vector<bool> obstacles = read_obstacles(input, width, height, depth);
    std::vector<bool> obstacles;
    std::string line;
    std::getline(input, line);
    std::istringstream iss(line);
    std::string voxel;
    iss >> voxel >> width >> height >> depth;
    if (voxel != "voxel")
    {
        std::cerr << "Error: invalid .3dmap file" << std::endl;
        exit(0);
    }
    obstacles.resize(width * height * depth);
    for (int i = 0; i < obstacles.size(); i++)
    {
        obstacles[i] = false;
    }
    while (std::getline(input, line))
    {
        std::istringstream iss(line);
        int x, y, z;
        iss >> x >> y >> z;
        obstacles[x + y * width + z * width * height] = true;
    }

    // second, we convert the obstacles to a vtkImageData
    vtkNew<vtkImageData> obstaclesImage;
    obstaclesImage->SetDimensions(width, height, depth);
    obstaclesImage->AllocateScalars(VTK_UNSIGNED_CHAR, 1);
    for (int z = 0; z < depth; z++)
    {
        for (int y = 0; y < height; y++)
        {
            for (int x = 0; x < width; x++)
            {
            unsigned char* pixel = static_cast<unsigned char*>(obstaclesImage->GetScalarPointer(x, y, z));
            pixel[0] = obstacles[x + y * width + z * width * height] ? 255 : 0;
            }
        }
    }

    // third, we dilate the obstacles using vtkImageDilateErode3D
    vtkNew<vtkImageDilateErode3D> dilatedMap;
    dilatedMap->SetInputData(obstaclesImage);
    dilatedMap->SetDilateValue(255);
    dilatedMap->SetErodeValue(0);
    dilatedMap->SetKernelSize(radius, radius, radius);
    dilatedMap->Update();
    obstaclesImage = dilatedMap->GetOutput();

    // fourth, we convert the dilated obstacles back to a .3dmap file
    // fifth, we write the dilated obstacles to a new .3dmap file
    // (header = voxel [width] [height] [depth])
    // (body = [obstacle X] [obstacle Y] [obstacle Z]
    //  ...)
    output << "voxel " << width << " " << height << " " << depth << "\n";
    // for each obstacle in the dilated map, write the X Y Z coordinates to a new line in the .3dmap file
    for (int z = 0; z < depth; z++)
    {
        for (int y = 0; y < height; y++)
        {
            for (int x = 0; x < width; x++)
            {
            unsigned char* pixel = static_cast<unsigned char*>(obstaclesImage->GetScalarPointer(x, y, z));
            if (pixel[0] == 255)
            {
                output << x << " " << y << " " << z << "\n";
            }
            }
        }
    }

}