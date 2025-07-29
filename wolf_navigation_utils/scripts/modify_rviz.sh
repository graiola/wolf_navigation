#!/bin/bash

# Initialize variables
RVIZ_CONFIG_FILE=""
TF_PREFIX=""
OUTPUT_FILE=""

# Loop through all provided arguments
while [[ $# -gt 0 ]]; do
    case $1 in
        -c)
            RVIZ_CONFIG_FILE="$2"
            shift 2
            ;;
        -t)
            if [[ "$2" != __* ]]; then
                TF_PREFIX="$2"
            fi
            shift 2
            ;;
        -o)
            OUTPUT_FILE="$2"
            shift 2
            ;;
        __*)
            shift
            ;;
        *) 
            echo "Error: Invalid option or argument '$1'" 1>&2
            exit 1
            ;;
    esac
done

# Checks
if [[ -z $RVIZ_CONFIG_FILE ]]; then
    echo "Error: RVIZ_CONFIG_FILE is not provided."
    exit 1
fi

if [[ ! -f $RVIZ_CONFIG_FILE ]]; then
    echo "Error: RVIZ_CONFIG_FILE does not exist."
    exit 1
fi

# Update TF Prefix line
if [[ -n $OUTPUT_FILE ]]; then
    sed "s/TF Prefix: .*/TF Prefix: ${TF_PREFIX}/" "$RVIZ_CONFIG_FILE" > "$OUTPUT_FILE"
else
    sed -i "s/TF Prefix: .*/TF Prefix: ${TF_PREFIX}/" "$RVIZ_CONFIG_FILE"
fi
