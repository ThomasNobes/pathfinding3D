import cc3d
import numpy as np
from data_parser import read_map_obs


def map_to_bitdata(mapdata, mapwidthx, mapwidthy, mapheight):
    bitarray = np.zeros((mapwidthx+2, mapwidthy+2, mapheight+2), dtype=np.int8)
    for i in range(len(mapdata)):
        x, y, z = mapdata[i]
        bitarray[x, y, z] = 1
    return bitarray


def map_to_bitdata_rev(mapdata, mapwidthx, mapwidthy, mapheight):
    bitarray = np.ones((mapwidthx+2, mapwidthy+2, mapheight+2), dtype=np.int8)
    for i in range(len(mapdata)):
        x, y, z = mapdata[i]
        bitarray[x, y, z] = 0
    return bitarray


def prep_label_vis(num_labels, labels):
    """ returns a np.array where each index corresponds to the similarly
        named connected component. The inner list for each index is 
        a list of voxels that compose the connected component"""
    from time import time
    voxels = [[] for _ in range(num_labels)]
    start = time()
    for x in range(len(labels)):
        if x % 20 == 0:
          print(f"{round(x/len(labels)*100, 2)}% | t: {round((time() - start) / 60, 2)} mins")
        for y in range(len(labels[x])):
            for z in range(len(labels[x][y])):
                label = labels[x][y][z] - 1 # labels start at 1 not 0
                voxels[label].append([x, y, z])
    return np.array(voxels)


def prep_label_vis_space(labels):
    """ returns a np.array where each index corresponds to the similarly
        named connected component. The inner list for each index is 
        a list of voxels that compose the connected component"""
    from time import time
    voxels = []
    start = time()
    for x in range(len(labels)):
        if x % 20 == 0:
          print(f"{round(x/len(labels)*100, 2)}% | t: {round((time() - start) / 60, 2)} mins")
        for y in range(len(labels[x])):
            for z in range(len(labels[x][y])):
                label = labels[x][y][z] - 1 # labels start at 1 not 0
                if label == 0:
                    voxels.append([x, y, z])
    return np.array(voxels)


def get_space_voxels(map_dir):
    # loading in the map
    print("loading map...")
    mapdata, mapwidthx, mapwidthy, mapheight = read_map_obs(map_dir)
    
    # converting osbtacles to bitdata
    print("converting map data to open space data...")
    labels_in = map_to_bitdata_rev(mapdata, mapwidthx, mapwidthy, mapheight)
    del mapdata # memory saving
    
    # connected component analysis
    connectivity = 26
    print("SPACE running connected components...")
    volumes, N = cc3d.connected_components(labels_in, connectivity=connectivity, return_N=True)
    print("SPACE num. labels =", N)
    
    # converting label data into voxels
    print("converting open space to voxels...")
    voxels = prep_label_vis_space(volumes)
    return voxels

