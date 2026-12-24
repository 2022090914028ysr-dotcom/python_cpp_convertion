#!/bin/sh

# Copyright 2019 The Cartographer Authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
ABSL_SOURCE_DIR="$SCRIPT_DIR/../abseil-cpp"
BUILD_DIR="$ABSL_SOURCE_DIR/build"

if [ ! -d "$ABSL_SOURCE_DIR" ]; then
  git clone https://github.com/abseil/abseil-cpp.git "$ABSL_SOURCE_DIR"
  git -C "$ABSL_SOURCE_DIR" checkout 215105818dfde3174fe799600bb0f3cae233d0bf # 20211102.0
fi

if [ ! -f "$ABSL_SOURCE_DIR/CMakeLists.txt" ]; then
  echo "Abseil source directory is missing CMakeLists.txt: $ABSL_SOURCE_DIR" >&2
  exit 1
fi

cmake \
  -S "$ABSL_SOURCE_DIR" -B "$BUILD_DIR" \
  -G "Unix Makefiles" \
  -DCMAKE_C_COMPILER=gcc \
  -DCMAKE_CXX_COMPILER=g++ \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_STANDARD:STRING=14 \
  -DCMAKE_CXX_STANDARD_REQUIRED=ON \
  -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
  -DABSL_ENABLE_INSTALL=ON \
  -DCMAKE_INSTALL_PREFIX=/usr/local/stow/absl \
  -DABSL_BUILD_TESTING=OFF

cmake --build "$BUILD_DIR" --parallel 2
sudo cmake --install "$BUILD_DIR"

