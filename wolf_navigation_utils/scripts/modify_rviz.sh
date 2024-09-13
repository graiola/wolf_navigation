#!/bin/bash

# Arguments: rviz config file, tf_prefix
RVIZ_CONFIG_FILE=$1
TF_PREFIX=$2

# Replace the placeholders in the RViz config file
sed -i "s/TF Prefix: .*/TF Prefix: ${TF_PREFIX}/" $RVIZ_CONFIG_FILE
