#!/bin/sh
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

# Builds src/ode/tests/island_threads.cpp against the built lib/webots/libode.so and checks that
# WEBOTS_ODE_ISLAND_THREADS=1, 2 and 4 give the same digest, and that the threaded runs used their workers.
# Run from the root of a built checkout.
set -eu
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
g++ -O2 -std=c++11 -Wall -Wextra -Werror -I include/ode src/ode/tests/island_threads.cpp -L lib/webots -lode \
  -Wl,-rpath,"$PWD/lib/webots" -o "$out/island_threads"
for t in 1 2 4; do
  WEBOTS_ODE_ISLAND_THREADS=$t "$out/island_threads" > "$out/$t.txt"
  echo "threads $t: $(cat "$out/$t.txt")"
done
digest() { awk '{print $2}' "$out/$1.txt"; }
field() { awk -v k="$2" '{for (i = 1; i < NF; i++) if ($i == k) print $(i + 1)}' "$out/$1.txt"; }
status=0
for t in 2 4; do
  if [ "$(digest $t)" != "$(digest 1)" ]; then
    echo "FAIL: $t threads gave digest $(digest $t), serial gave $(digest 1)"
    status=1
  fi
  if [ "$(field $t workers)" != "$((t - 1))" ] || [ "$(field $t worker_cpu_ticks)" -le 0 ]; then
    echo "FAIL: $t threads ran $(field $t workers) island workers for $(field $t worker_cpu_ticks) ticks"
    status=1
  fi
done
[ "$(field 1 workers)" = 0 ] || { echo "FAIL: the serial run started island workers"; status=1; }
[ $status = 0 ] && echo "island threads: identical results for 1, 2 and 4 threads"
exit $status
