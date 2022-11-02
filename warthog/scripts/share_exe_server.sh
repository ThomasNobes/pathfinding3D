#!/bin/bash

. ~/.bash_profile

stamp=`date "+%d/%m/%y %H:%M:%S"`" $1"
echo "$stamp $0"

function help
{
	echo "Syntax: ./$0 \"[name of exe]\" "
	echo "NB:"
	echo "Quotation marks are important. Don't omit them!"
    echo "default location is nobes/pathfinding/scripts/"
}

if [ $# -le 0 ]
then
	echo "Error: Invalid syntax. $0 $1"
	help
	exit 1
fi

othercmd "scp nuc-aniseed:nobes/pathfinding/warthog/build/fast/bin/warthog nobes/pathfinding/scripts/$1"
