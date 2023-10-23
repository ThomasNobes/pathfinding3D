#!/bin/bash

# Check if the user provided a directory as an argument
if [ -z "$1" ]; then
    echo "Please provide a directory as an argument"
    exit 1
fi

# Find all .3dscen files within the provided directory and its subdirectories
find "$1" -name "*.scen" | while read file; do
    # Run warthog for each .3dscen file
    echo "$file"
    ./build/fast/bin/warthog --alg $2 --scen "$file" --checkopt --sol >> "../../data/data/reverse_2D/$3"
done
