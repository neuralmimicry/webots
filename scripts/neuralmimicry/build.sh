#!/usr/bin/env bash
# Copyright 2026 neuralmimicry.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Build the neuralmimicry Webots fork (R2025a + simulated acoustics) and package the runnable tree.
# Runs inside the image of Containerfile.build with the checkout mounted at /w/webots:
#
#   podman build --network=host -t localhost/webots-nm-build:r2025a -f scripts/neuralmimicry/Containerfile.build .
#   systemd-run --user --scope -q -p MemoryMax=12G -p MemorySwapMax=0 \
#     podman run --rm --network=host -e JOBS=6 -v "$PWD/..:/w" -w /w/webots \
#     localhost/webots-nm-build:r2025a scripts/neuralmimicry/build.sh [package]
#
# Incremental: objects stay in the checkout. Same script on linux/amd64 and linux/arm64 (the
# dependencies come from Ubuntu packages, WEBOTS_SYSTEM_DEPENDENCIES=1).
# With "package": also writes /w/webots-nm-R2025a-<arch>.tar.xz (extracts to webots/, install as
# /usr/local/webots) and its .sha256.
set -euo pipefail
N=${JOBS:-6}
cd /w/webots
export WEBOTS_HOME=/w/webots WEBOTS_SYSTEM_DEPENDENCIES=1
chmod +x scripts/install/linux_system_dependencies.sh
stamp() { echo "### $(date -u +%FT%TZ) $*"; }
# dependencies (system packages), ODE, glad, wren, Webots core
stamp webots_target; make -j"$N" webots_target
# libController, libCppController, webots-controller launcher (Java and MATLAB skip themselves without their SDKs;
# the Python API in lib/controller/python is pure Python on top of libController)
stamp controller; make -j"$N" -C src/controller release
# translations, generic robot window, qt_utils, physics plugin, generic controller
stamp resources; make -j"$N" -C resources release
# default controllers, libraries and plugins
stamp projects/default; make -j"$N" -C projects/default release
stamp built
file bin/webots-bin lib/controller/libController.so
if [ "${1:-}" = package ]; then
  ARCH=$(uname -m)
  OUT=/w/webots-nm-R2025a-$ARCH.tar.xz
  stamp package
  cd /w
  # Objects stay in the excluded build/ directories. The one object outside them,
  # resources/projects/plugins/physics/physics.o, is shipped as upstream does: physics plugins link it.
  stray=$(find webots/bin webots/lib webots/include webots/resources webots/projects \
    \( -name '*.o' -o -name '*.d' \) -not -path '*/build/*' -not -path 'webots/resources/projects/plugins/physics/physics.o')
  if [ -n "$stray" ]; then echo "unexpected objects outside build/:"; echo "$stray"; exit 1; fi
  tar -cf - --exclude='*/build' --exclude='*/.gitignore' \
    webots/webots webots/webots-controller webots/bin webots/lib webots/include webots/resources \
    webots/projects webots/LICENSE \
    | xz -T"$N" -6 > "$OUT.part"
  mv "$OUT.part" "$OUT"
  sha256sum "$(basename "$OUT")" > "$OUT.sha256"
  ls -la "$OUT"
fi
stamp done
