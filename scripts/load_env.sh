#!/usr/bin/env bash

# Load SmartCane/NavCane local environment variables.
# Usage:
#   source ~/abros_ws/scripts/load_env.sh

WORKSPACE_ENV="$HOME/abros_ws/.env"

if [ -f "$WORKSPACE_ENV" ]; then
  set -a
  source "$WORKSPACE_ENV"
  set +a
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

if [ -n "$CYCLONEDDS_URI" ]; then
  export CYCLONEDDS_URI="$CYCLONEDDS_URI"
fi
