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

# Build the neuralmimicry Webots fork (R2027a + simulated acoustics) and package the runnable tree.
# Runs inside the image of Containerfile.build with the checkout mounted at /w/webots:
#
#   podman build --network=host -t localhost/webots-nm-build:r2027a -f scripts/neuralmimicry/Containerfile.build .
#   systemd-run --user --scope -q -p MemoryMax=12G -p MemorySwapMax=0 \
#     podman run --rm --network=host -e JOBS=6 -v "$PWD/..:/w" -w /w/webots \
#     localhost/webots-nm-build:r2027a scripts/neuralmimicry/build.sh [package]
#
# Incremental: objects stay in the checkout. Same script on linux/amd64 and linux/arm64 (the
# dependencies come from Ubuntu packages, WEBOTS_SYSTEM_DEPENDENCIES=1).
# With "package": also writes /w/webots-nm-<version>-<arch>.tar.xz, the version coming from resources/version.txt
# (e.g. webots-nm-R2027a-x86_64.tar.xz; extracts to webots/, install as /usr/local/webots), and its .sha256.
set -euo pipefail
N=${JOBS:-6}
cd /w/webots
export WEBOTS_HOME=/w/webots WEBOTS_SYSTEM_DEPENDENCIES=1
# Java controller library (src/controller/java skips itself without a JDK)
JAVA_HOME=$(ls -d /usr/lib/jvm/java-21-openjdk-* 2>/dev/null | head -1 || true)
[ -n "$JAVA_HOME" ] && export JAVA_HOME PATH="$JAVA_HOME/bin:$PATH"
chmod +x scripts/install/linux_system_dependencies.sh
stamp() { echo "### $(date -u +%FT%TZ) $*"; }
# dependencies (system packages), ODE, glad, wren, Webots core
stamp webots_target; make -j"$N" webots_target
# libController, libCppController, webots-controller launcher (Java and MATLAB skip themselves without their SDKs;
# the Python API in lib/controller/python is pure Python on top of libController)
stamp controller; make -j"$N" -C src/controller release
# translations, generic robot window, qt_utils, physics plugin, generic controller
stamp resources; make -j"$N" -C resources release
# every project (controllers, libraries, plugins, robot windows), as upstream's release target builds them,
# so that the sample worlds run from the package
stamp projects; make -j"$N" -C projects release
stamp built
file bin/webots-bin lib/controller/libController.so
if [ "${1:-}" = package ]; then
  ARCH=$(uname -m)
  # The release name comes from resources/version.txt (first word, e.g. R2027a)
  VERSION=$(head -n1 resources/version.txt | cut -d' ' -f1)
  OUT=/w/webots-nm-$VERSION-$ARCH.tar.xz
  stamp package
  cd /w
  # Build objects are left out, except resources/projects/plugins/physics/physics.o, which upstream ships
  # because every physics plugin links it.
  EXCL=$(mktemp)
  find webots/bin webots/lib webots/include webots/resources webots/projects \( -name '*.o' -o -name '*.d' \) \
    -not -path '*/build/*' -not -path 'webots/resources/projects/plugins/physics/physics.o' > "$EXCL"
  echo "leaving out $(wc -l < "$EXCL") objects outside build/"
  # Leave out what upstream's Linux package leaves out, e.g. the Windows-only a4 portal and picaxe robots, whose
  # sample worlds cannot run here (their controllers are only built on Windows).
  sed -e '/^[[:space:]]*$/d' -e 's#/$##' -e 's#^#webots/#' \
    webots/scripts/packaging/omit_in_projects.txt webots/scripts/packaging/omit_in_projects_linux.txt >> "$EXCL"
  tar -cf - --exclude='*/build' --exclude='*/.gitignore' -X "$EXCL" \
    webots/webots webots/webots-controller webots/bin webots/lib webots/include webots/resources \
    webots/projects webots/LICENSE \
    | xz -T"$N" -6 > "$OUT.part"
  mv "$OUT.part" "$OUT"
  rm -f "$EXCL"
  sha256sum "$(basename "$OUT")" > "$OUT.sha256"
  ls -la "$OUT"
fi
stamp done
