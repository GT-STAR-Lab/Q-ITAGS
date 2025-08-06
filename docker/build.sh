#
# Graphically Recursive Simultaneous Task Allocation, Planning,
# Scheduling, and Execution
#
# Copyright (C) 2020-2025
#
# Author: Andrew Messing
# Author: Glen Neville
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.
#
NUM_CORES="$(nproc --all)"
NUM_BUILD_CORES="$((NUM_CIRES > 32 ? 30 : NUM_CORES - 2))"

echo "Building docker image '${REGISTRY_BRANCH_IMAGE_NAME}'"
DOCKER_BUILDKIT=0 docker build \
  --build-arg NUM_BUILD_CORES="${NUM_BUILD_CORES}" \
  -f Dockerfile \
  -t grstapse_dev . || { echo "Build docker image failed"; exit 1; }