# neuralmimicry Webots build (R2027a + simulated acoustics)

This builds the fork in a container from Ubuntu packages. The same files work on linux/amd64 and linux/arm64, and on Ubuntu 24.04 (the default) and 26.04.

Branch `nm-r2027a` is upstream R2027a plus the fork's changes. The previous base, `nm-r2025a` (release `nm-r2025a-acoustics-1`), is kept for rollback.

| File | Purpose |
|---|---|
| `Containerfile.build` | Build image, `localhost/webots-nm-build:r2027a`. It also runs the headless tests. |
| `build.sh` | Builds the core, the controller libraries (C, C++, Python and Java), `resources/` and every project incrementally in the checkout, like upstream's release target. With `package`, it also writes `webots-nm-R2027a-<arch>.tar.xz` (`webots-nm-R2027a-<arch>-ubuntu26.04.tar.xz` in the 26.04 image) and its `.sha256`. |
| `Containerfile.runtime` | Headless runtime image with the tarball at `/usr/local/webots`, plus Xvfb, Mesa, Python 3 and ffmpeg. Its package list is also what a native install needs. |

## Build

Run these from the checkout. `..` must be writable, because objects stay in the checkout and the tarball goes to `..`.

```sh
podman build --network=host -t localhost/webots-nm-build:r2027a -f scripts/neuralmimicry/Containerfile.build .
systemd-run --user --scope -q -p MemoryMax=12G -p MemorySwapMax=0 \
  podman run --rm --network=host --memory=12g -e JOBS=6 -v "$PWD/..:/w" -w /w/webots \
  localhost/webots-nm-build:r2027a scripts/neuralmimicry/build.sh package
```

Measured on an 8-core x86_64 laptop (i9-9880H) at `JOBS=6`, under a 12 GB memory cap, while the host ran other jobs:

- the core (`src/webots`) builds from scratch in 18 minutes;
- an incremental rebuild of the controller libraries, `resources/` and `projects/default` took 3 minutes; building every project takes longer;
- the checkout with objects takes 2.5 GB, and the build image 1.6 GB.

## Tests

The acoustics tests are `tests/api/worlds/acoustics_*.wbt`. Run them headless in the build image.
`--network=none` isolates port 1234, which the test suite uses. Without network access, `tests/cache/cache_environment.py` fails at import, so either set `BRANCH_HASH` and allow network access, or stub that module.

```sh
podman run --rm --network=none -v "$PWD/..:/w" -w /w/webots/tests -e WEBOTS_HOME=/w/webots \
  localhost/webots-nm-build:r2027a sh -c '
    for c in acoustics_propagation acoustics_contact speaker; do make -s -C api/controllers/$c release; done &&
    xvfb-run -a -s "-screen 0 1280x1024x24" python3 test_suite.py --nomake \
      api/worlds/acoustics_propagation.wbt api/worlds/acoustics_contact.wbt api/worlds/speaker.wbt'
```

Run `xvfb-run` under a shell, as above, and not as the container's PID 1: as PID 1, it never gets the ready signal from Xvfb.

## Physics on several threads (`WEBOTS_ODE_ISLAND_THREADS`)

ODE splits the world at every step into islands: groups of bodies linked by joints and contacts. Robots that do not touch each other are separate islands. Upstream ODE steps the islands one after the other on the simulation thread. With the environment variable `WEBOTS_ODE_ISLAND_THREADS=N`, set before Webots starts, the fork steps them on up to `N` threads: the simulation thread and `N-1` workers. The default, 1, is upstream's serial stepping.

- **The results are identical to serial stepping, byte for byte.** Each island is stepped by the same code in its own scratch memory, and touches only its own bodies and joints. Whatever islands share is put back in the serial order once all islands are stepped: the notifications that tell the collision spaces which geometries moved (they decide the order of the next contacts), and ODE's messages.
- It helps worlds with several articulated robots apart from each other: two NAOs, a hexapod and flies, for example. An island needs at least 8 joints to be handed to another thread; a step with fewer such islands than two stays serial. Worlds where a body has a moved callback also stay serial, and so does `dWorldQuickStep`, which draws random numbers.
- `WorldInfo.optimalThreadCount` above 1 selects ODE's own clustering instead, which splits the world into regions of space, and was slower than one thread on our shared world. Leave it at 1 when using island threads: a clustered step takes the island workers only when no other cluster holds them.

`src/ode/tests/island_threads.sh`, run from a built checkout, steps a world of colliding robots on 1, 2 and 4 threads and checks that the results match. `build.sh` runs it after building ODE, so every build, CI's included, fails if they differ.

## Making up for late real-time steps (`WEBOTS_REALTIME_CATCHUP_MS`)

In real-time mode, upstream Webots starts the steps from a periodic timer at the basic time step. Time lost by a late step is never made up for: the timer drops a tick that is more than one period late, and a tick that comes while a step waits for its controllers is taken by that step. A world whose steps take 7 ms on average with a basic time step of 8 ms ran at 0.87 of real time in real-time mode, though it reached 1.1 in fast mode.

With `WEBOTS_REALTIME_CATCHUP_MS=W`, set before Webots starts, step `n` is due at `t0 + n * basicTimeStep` on a monotonic clock. A step that ends after the next one is due is followed by that step at once, until the simulation is back on time; a step is never started before it is due. The default, 0 or unset, keeps the periodic timer.

- **`W` bounds the catch-up.** A step more than `W` milliseconds late starts a new schedule from now instead, so a stall (loading, a slow controller, a host that froze for 2 s) never causes a burst of steps. Any change of mode (pause, step, fast, reset, reload), a restart after waiting for an extern controller and a change of the basic time step also start a new schedule.
- While catching up, the simulation runs as fast as it does in fast mode, so it can make up for lost time only if its steps are faster than real time on average.
- The physics is unchanged: catching up changes when steps run, not what they compute.
- Simulated sound is computed from the simulation time, so microphones hear the same samples. A web viewer plays the streamed sound from a jitter buffer of 0.15 s and resynchronises, with an audible skip, when more than 0.6 s is queued (`AcousticListener.js`), so `W` up to about 0.45 s cannot overflow it; 100 to 200 ms is a good value. Updates of the 3D view and of the multimedia stream are limited by wall-clock time, so catching up sends no extra frames.

## Ubuntu 26.04

The 24.04 tarballs link Ubuntu 24.04's libraries, among them `libassimp.so.5`, which 26.04 does not have (it ships assimp 6 and Qt 6.10), so they do not run natively on 26.04. For a host that runs 26.04 natively, such as sm00, build in a 26.04 image:

```sh
podman build --network=host --build-arg BASE=docker.io/library/ubuntu:26.04 \
  -t localhost/webots-nm-build:r2027a-ubuntu26.04 -f scripts/neuralmimicry/Containerfile.build .
```

Then run `build.sh package` in that image as above. It writes `webots-nm-R2027a-x86_64-ubuntu26.04.tar.xz`. For its runtime image, or a native install, use `Containerfile.runtime` with the same `BASE`. CI builds this tarball too, runs the acoustics tests and a smoke run on it, and releases it with the 24.04 ones; the full test suite and the images use the 24.04 builds.

## linux/arm64

The recipe is the same. Build the image and run `build.sh` on an arm64 host, for example a qc node under Slurm as in `simulation_environment/scripts/dphys/aarch64`. `dependencies/Makefile.linux` selects the Ubuntu packages automatically on non-x86_64 hosts, so no other change is needed. The tarball is `webots-nm-R2027a-aarch64.tar.xz`. 64k-page kernels are fine.

### Known issue: the aarch64 test suite (open)

CI runs the whole test suite on both architectures. On aarch64 it is informational (`continue-on-error`) until this is fixed. Upstream never runs its suite on aarch64.

On R2027a (run 48973758364, 12 Dec 2026, at commit 5a0bcfc9), upstream's new test harness fixed the R2025a problems: the suite exits as soon as it prints `Test suite complete`, and the rendering group finds the port warning. One upstream test bug remains:
- `physics/determinism.wbt` hangs on its second run, so the test suite stops that Webots after 10 minutes (`FAILURE: Webots has been terminated by the test suite script`), and the 22 physics worlds after it do not run;
- the cause is `compare_file_content()` in `tests/lib/file_utils.h`: it stores `fgetc()` in a `char` and loops until it equals `EOF`. `char` is unsigned on aarch64, so the loop never ends. The function also opens its first file twice, so it never compares the two files;
- every other group passed.

This is in upstream's test code and is left as it is in the fork. The aarch64 suite can become blocking once upstream fixes it.

On R2025a (run 48839687197, 11 Dec 2026), every test passed, but the rendering group missed the "1234 ... 1235" port warning and `test_suite.py` never exited after `Test suite complete`.

### Known issue: `cache/cache.wbt` failing on some x86_64 runners (fixed)

`cache/cache.wbt` sometimes failed at test 1 on x86_64 (wrong texture colour, `(165, 193, 221)` instead of `(27, 43, 221)`, then a timeout) and passed on re-run, on R2025a and on R2027a. Cause, verified on 15 Dec 2026 (diagnostic run 49640612418): its controller sets texture and mesh URLs to assets on cyberbotics.com while the simulation runs, and some GitHub-hosted runners cannot open any connection to that server (only AWS us-east-1 runners so far, and GitHub stays reachable from them). Webots pauses the simulation during the download, gives up after 60 seconds (`Cannot download '...', error code: 4: Socket operation timed out`) and removes the texture, and meanwhile the 30 second timeout of the test supervisor expires.

`test_suite.py` now serves these two assets from `tests/cache/test_suite_assets` with a local HTTP server during the cache group, and gives its URL to the controller in `WEBOTS_TEST_SUITE_ASSETS_URL` (without that variable, the controller still downloads them from cyberbotics.com). The downloads go through the same Webots code as before.

`api/robot_window_html`, which failed together with it on R2025a, is skipped on Linux since R2027a: the suite runs with `GITHUB_ACTIONS` set, as upstream's CI does, and the build image no longer installs a web browser.

## Selecting this build in simulation_environment

Production installs stock Webots from the Cyberbotics apt repository as `/usr/local/webots`, through the `webots_shared_world` role. In December 2026 sm00 runs R2025a, and that repository serves only 2027a.

To select this build instead (not deployed):

1. Publish the tarball and its `.sha256`, for example as a release asset of `neuralmimicry/webots`, tag `nm-r2027a-acoustics-<n>`.
2. In `ansible/roles/webots_shared_world`, add variables and make the task skip the apt install when the build is `neuralmimicry`:
   - `simulation_environment_webots_build: stock | neuralmimicry`;
   - `simulation_environment_webots_tarball_url`;
   - `simulation_environment_webots_tarball_sha256`.

   The task then unpacks the tarball to `/opt/webots-nm/<tag>/webots` and sets `simulation_environment_webots_home_dir` to that path. `WEBOTS_HOME` already follows that variable.
3. A native install needs the tarball built for the host's Ubuntu release (`webots-nm-R2027a-x86_64-ubuntu26.04.tar.xz` on 26.04 hosts such as sm00, `webots-nm-R2027a-<arch>.tar.xz` on 24.04) and the runtime libraries listed in `Containerfile.runtime` for that release. Otherwise, run the service in the runtime image with `WEBOTS_HOME=/usr/local/webots`.
4. Worlds opt in to non-default acoustics with `WorldInfo { acoustics Acoustics { ... } }`. Microphones start hearing once a controller enables them. Worlds without microphones cost nothing extra.
5. Web sound needs no change to the Webots page served by cyberbotics.com. `webots_service/app.py` serves `resources/web/wwi/AcousticListener.js` and adds a sound button that connects it to the same stream URL. See `docs/reference/acoustics.md`, "Web Viewers".

The fork reads worlds as upstream R2027a does: worlds and PROTOs whose header is older than R2025b load unchanged, and their default-scale `Transform` nodes are still converted to `Pose` (upstream #7065). Microphones now deliver real sound. Their default `sensitivity` changed from the unused −50 to −26 dBFS.
