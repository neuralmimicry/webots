## Acoustics

Derived from [Node](node.md). Added by the neuralmimicry fork of Webots R2025a (simulated acoustics).

```
Acoustics {
  SFBool  enabled               TRUE   # {TRUE, FALSE}
  SFFloat speedOfSound          343    # [0, inf)
  SFFloat maxDistance           50     # [0, inf)
  SFFloat minDistance           0.02   # [0, inf)
  SFFloat airAbsorption         0.15   # [0, inf)
  SFBool  occlusion             TRUE   # {TRUE, FALSE}
  SFFloat occlusionAttenuation  6      # [0, inf)
  SFFloat occlusionCutoff       1500   # [0, inf)
  SFBool  reflections           TRUE   # {TRUE, FALSE}
  SFFloat reflectionCoefficient 0.7    # [0, 1]
  SFFloat reflectionRange       10     # [0, inf)
  SFFloat reverberationTime     0.3    # [0, inf)
  SFFloat reverberationLevel    -18    # (-inf, inf)
  SFFloat contactSoundLevel     80     # (-inf, inf)
  SFFloat motorSoundLevel       55     # (-inf, inf)
  SFFloat bridgeLatency         0      # [0, inf)
}
```

### Description

The simulated acoustics compute, inside the physics step, the sound pressure that every enabled [Microphone](#microphone) receives from every sound source of the world.
Microphones deliver this signal as PCM samples through the standard Microphone API.
The computation does not use the audio device: it runs headless, in `--batch --no-rendering` mode and in containers.
For a given world, random seed and basic time step, it is deterministic.

The `Acoustics` node goes in the `acoustics` field of [WorldInfo](worldinfo.md).
Without it, the default values below apply.
The engine does no work unless at least one microphone (or a web listener) is enabled.

Sound sources:

- [Speaker](speaker.md) devices:
  - sound files (`wb_speaker_play_sound`, WAV or MP3 through `ffmpeg`);
  - text-to-speech (`wb_speaker_speak`);
  - PCM streamed by the controller (`wb_speaker_stream_samples`);
  - ambient sounds started by the Speaker itself (`sound` and `trigger` fields, no controller needed).
- Contact sounds: the bump, roll and slide sounds of [ContactProperties](contactproperties.md), emitted at the contact point.
- Motor sounds: the `sound` field of the motors, emitted at the motor.
- Sources simulated by other Webots processes (see [Distributed simulations](#distributed-simulations)).

### Field Summary

- `enabled`: world switch. When FALSE, microphones keep their timing but deliver silence.
- `speedOfSound`: in m/s. Sound emitted at time *t* reaches a point at distance *d* at *t + d / speedOfSound*.
- `maxDistance`: sources farther than this from a microphone are not rendered. They fade out over the last 20 % of the range.
- `minDistance`: near-field clamp of the *1 / r* law. A robot hearing its own speaker 1 cm away gets the level at 2 cm.
- `airAbsorption`: in dB per meter at 10 kHz, modelled as a one-pole low-pass filter that depends on distance.
- `occlusion`: when TRUE, a ray from the microphone to each source is cast against the collision geometry (bounding objects) every step.
- `occlusionAttenuation`: in dB, the loss for each distinct occluding [Solid](solid.md) (counted up to 4).
- `occlusionCutoff`: in Hz, the cut-off of the low-pass filter behind one occluding Solid. It is divided by the number of occluders. This is a simple diffraction model.
- `reflections`: when TRUE, first-order image sources are rendered on the static surfaces around each microphone.
  - Six axis-aligned probe rays per microphone and step find the nearest static surfaces (geometries without physics) within `reflectionRange`.
  - Each surface is treated as an infinite plane.
- `reflectionCoefficient`: pressure reflection coefficient of these surfaces.
- `reflectionRange`: in m, the search range of reflecting surfaces.
- `reverberationTime`: RT60 in seconds of the late reverberation. It uses a 4-line feedback delay network per microphone (Householder matrix, 6 kHz damping). 0 disables it.
- `reverberationLevel`: in dB, the energy of the reverberation tail relative to the direct sound at 1 m.
- `contactSoundLevel` and `motorSoundLevel`: in dB SPL at 1 m, the level of full-scale contact and motor sounds.
- `bridgeLatency`: in s, the extra delay applied to sources received from other processes (see below).

### Model

Each source keeps a short history of the pressure it emits, in pascals at 1 m.
Each microphone reads every history at its own sample rate, at the propagation delay of the current step.
It uses a fractional-delay (Catmull-Rom) read, with the delay interpolated across the step.
As a result:

- arrival times keep their sub-sample part, so time and level differences between microphones are physical;
- moving sources and microphones produce the Doppler shift naturally.

For each source-microphone pair and step:

- **Direct path:**
  ```
  p = s(t - d / c) · g_source(θs) · g_mic(θm) · 10^(-occlusionAttenuation · n / 20) / max(d, minDistance)
  ```
  It is then low-pass filtered (air absorption and diffraction). Here *n* is the number of occluders, and *g* = *a* + (1 − *a*) cos θ is a first-order polar pattern.
- **Early reflections:** one image source per reflecting plane, with `reflectionCoefficient` and the same patterns.
- **Late reverberation:** the source signal, faded with `maxDistance`, feeds the microphone's reverberator. The reverberant field is diffuse: its level does not depend on distance, and it is weighted by the diffuse-field response of the microphone pattern.

The microphone output is `p · 0.7071 · 10^(sensitivity / 20)` (full scale 1.0), plus the optional self noise.

Levels:

- A Speaker with `soundLevel` *L* playing a full-scale sine produces *L* dB SPL at 1 m on its axis.
- A microphone with `sensitivity` *S* outputs *S* dBFS for a 1 Pa rms (94 dB SPL) tone on its axis. dBFS follows AES17: a full-scale sine is 0 dBFS, so that tone has a peak of 10^(*S*/20).
- Together, the peak at distance *r* is about `2e-5 · 10^((L + S) / 20) / r`. With the defaults (85 dB, −26 dBFS), that is 0.0178 full scale at 1 m.

Polar patterns, as the value of *a*:

| Pattern | *a* |
|---|---|
| omnidirectional | 1 |
| subcardioid | 0.7 |
| cardioid | 0.5 |
| supercardioid | 0.37 |
| hypercardioid | 0.25 |
| figure-eight | 0 |

The acoustic axis is the +x axis of the device.

Occlusion ignores some geometry:

- the bounding object of the Speaker or Microphone Solid itself (the rest of the robot does occlude: a head or body shadows the sound coming from behind it);
- the two geometries of a contact sound;
- fluids;
- geometries that enclose an end point;
- hits within 1 cm of either end.

### Cost

The cost grows with the number of enabled source-microphone pairs within `maxDistance`.
Each pair costs one ray cast and one filtered fractional-delay read per sample, plus one read per reflecting plane.
Each microphone adds 6 probe rays and its reverberator, per step.
Set `WEBOTS_ACOUSTICS_PROFILE=1` to print the measured cost to stderr every 10 s of simulated time and when the world is closed.
Measured on an x86_64 laptop (Intel Core i9-9880H, 2.3 GHz) with 16 kHz microphones and a basic time step of 8 ms (128 samples per step).
The world was a 6 m arena with a pillar, with looping sources and one robot carrying the microphones. The container was limited to 2 CPUs, and the host was busy with other jobs, so these numbers are upper bounds:

| Configuration | Pairs | Acoustics time per step | Per pair and step | Share of an 8 ms real-time step |
|---|---|---|---|---|
| 1 source, 1 microphone, defaults | 1 | 58 µs | 58 µs (mostly the microphone's probe rays and reverberator) | 0.7 % |
| 8 sources, 8 microphones, defaults | 64 | 1.80 ms | 28 µs | 23 % |
| same, `reflections FALSE` | 64 | 0.60 ms | 9.3 µs | 7.5 % |
| same, direct path only (no occlusion, reflections or reverberation) | 64 | 0.51 ms | 8.0 µs | 6.4 % |
| 8 sources, 8 microphones at 48 kHz, defaults | 64 | 5.04 ms | 79 µs | 63 % |

With the defaults, one source-microphone pair costs about 0.22 µs per output sample. That is 3.5 ms of CPU per simulated second, or 0.35 % of a core at real time.

With the defaults, the acoustics cost scales linearly with pairs.
For large worlds, limit it with `maxDistance`, fewer or lower-rate microphones, `reflections FALSE`, or `enabled FALSE`.

### Microphone

```
Microphone {
  SFFloat  aperture      -1                  # [0, 2*pi] or -1
  SFFloat  sensitivity   -26                 # dBFS for 1 Pa rms on axis
  SFInt32  sampleRate    16000               # [8000, 96000]
  SFString sampleFormat  "int16"             # {"int16", "float32"}
  SFString polarPattern  "omnidirectional"   # see the table above
  SFFloat  selfNoise     0                   # dB SPL equivalent input noise, 0 = off
}
```

The device API is unchanged: `wb_microphone_enable`, `wb_microphone_get_sample_data` and `wb_microphone_get_sample_size` (in bytes).
The C++ class `webots::Microphone` and the Python class `controller.Microphone` provide `enable`, `disable`, `getSamplingPeriod`, `getSampleData` and `getSampleSize`.
In Python, `getSampleData` returns `bytes`. Decode them with `array('h', data)` (int16) or `array('f', data)` (float32).

Buffer semantics:

- Each Microphone is one mono channel. Samples are signed 16-bit little endian (full scale 32767) or 32-bit float (full scale 1.0, no clipping).
- After a step that returns at time *t*, if at least one sampling period has elapsed since the previous delivery, the buffer holds all the samples captured since that delivery, oldest first. Otherwise its size is 0.
  - Deliveries are contiguous: no gaps and no overlaps.
  - The first delivery comes one period after `wb_microphone_enable`.
- Sample *n* corresponds to simulation time *n / sampleRate*. A delivery at time *t* covers `[floor(t_prev · fs), floor(t · fs))`.
- All microphones share this clock, so same-rate blocks from several microphones are sample-aligned.
- `aperture` is the full cone angle around +x outside which direct sound is not received. -1 means no cone.
- `selfNoise` adds deterministic Gaussian noise, seeded from `WorldInfo.randomSeed` and the device.

### Speaker additions

New fields:

```
Speaker {
  SFFloat  soundLevel       85                # dB SPL at 1 m on axis for a full-scale sine at volume 1
  SFString polarPattern     "omnidirectional"
  SFString sound            ""                # ambient sound file played by the Speaker itself
  SFString trigger          "none"            # {"none", "start", "loop", "periodic", "contact"}
  SFFloat  triggerPeriod    1                 # s, for "periodic"
  SFFloat  triggerThreshold 0.1               # m/s impact speed, for "contact"
}
```

With `sound` and a `trigger`, a Speaker is an ambient source that needs no controller.
Like every device, a Speaker needs a [Robot](robot.md) ancestor. For a world object, wrap it in a `Robot { controller "<none>" }`, which can also carry the object's shape, bounding object and physics:

- `start` plays the sound once at the start of the simulation;
- `loop` plays it in a loop;
- `periodic` plays it every `triggerPeriod` seconds;
- `contact` plays it when its Solid hits something faster than `triggerThreshold`.
  - The gain grows with the impact speed.
  - A new trigger is ignored within 50 ms of the previous one.

Controller PCM stream:

```c
#include <webots/speaker.h>

void wb_speaker_stream_samples(WbDeviceTag tag, const float *samples, int count, int sample_rate);
int wb_speaker_get_stream_queue(WbDeviceTag tag);
```

```cpp
void webots::Speaker::streamSamples(const float *samples, int count, int sampleRate);
int webots::Speaker::getStreamQueue() const;
```

```python
speaker.streamSamples(samples, sampleRate)  # any float sequence, array('f') or numpy float32 array
speaker.getStreamQueue()
```

The stream works as follows:

- Samples are mono floats, full scale ±1.0, with the same level calibration as `wb_speaker_play_sound` at volume 1.
- They are queued after anything already queued and sent with the next `wb_robot_step`. Emission begins at the start of the step that carries the first samples.
- Writing exactly one step's worth per step (for example 512 samples per 32 ms at 16 kHz) gives a gapless stream with one step of latency.
- When the queue runs dry, the speaker is silent.
- `wb_speaker_get_stream_queue` returns the samples not yet emitted: those queued in Webots as of the last step, plus those written since.
- Changing `sample_rate` flushes the queue. The queue is capped at 10 s. `wb_speaker_stop(tag, NULL)` clears it.
- Stream at the microphone rate (16 kHz) to avoid resampling.
- The stream is heard by simulated microphones and web listeners, but not by the desktop OpenAL output.

The WAV-file route still works. `wb_speaker_play_sound` uploads a local file again whenever its content changes, so a controller can rewrite the same file each step.

### Web Viewers

The W3D streaming server (`--stream`) sends the simulated sound to web clients that ask for it.
A client sends text messages on a WebSocket to the streaming port. This can be the viewer's own socket or a separate one:

- `audio:on[;rate=<Hz>]` gives the client a stereo listener. It has two subcardioid ears 18 cm apart, pointing ±90° from the forward direction. The rate defaults to 24000 Hz.
- `audio:pose:x,y,z,fx,fy,fz,ux,uy,uz` sets the listener position and its forward and up vectors in world coordinates, for example from the browser camera.
- `audio:pose:viewpoint` follows the world Viewpoint. This is the default.
- `audio:off`.

The server answers with binary frames, all little endian:

1. `"WBAU"`;
2. uint32 version (1);
3. uint32 sample rate;
4. uint32 channels (2);
5. uint32 frames;
6. uint32 reserved;
7. float64 simulation time of the first frame, in ms;
8. int64 global index of the first frame;
9. the frames as interleaved int16 samples (left, right).

Frames hold 20 ms or more. The listener's sensitivity is −20 dBFS for 1 Pa rms. Each listener costs as much as two microphones.

`resources/web/wwi/AcousticListener.js` is a standalone ES module that opens its own socket and plays these frames with WebAudio, through a jitter buffer.
Because it is standalone, it works next to the `WebotsView.js` served by cyberbotics.com. A page adds a sound button:

```js
import AcousticListener from './AcousticListener.js';
const listener = new AcousticListener(streamUrl);  // the URL given to WebotsView.connect
soundButton.onclick = () => listener.socket ? listener.stop() : listener.start();
```

Browsers start audio only after a user gesture.
When the simulation runs faster than real time, the listener drops audio to keep its latency under `maxLatency` (0.6 s).
When the simulation is slower or paused, there are gaps.

### Distributed Simulations

A world split across several Webots processes runs one acoustic engine per process. The processes exchange the emitted signals through a bridge, `src/webots/sound/WbAcousticBridge.hpp`:

```cpp
class WbAcousticBridge {
public:
  struct Emission {
    uint64_t id;                 // unique across processes
    WbVector3 position, direction;
    double pattern;
    int rate;
    int64_t firstSample;         // global sample index at this rate
    const float *samples;        // pascals at 1 m
    int count;
  };
  virtual void publish(double t0, double t1, const std::vector<Emission> &local) = 0;
  virtual void collect(double t0, double t1, std::vector<Emission> &remote) = 0;
};
```

Install a bridge with `WbAcousticEngine::setBridge()`. On every step, for each active microphone rate, the engine:

1. publishes the emission of its local sources;
2. collects the remote ones;
3. renders those like local sources (remote ghost emitters), with their own pose, pattern and history.

Remote samples are written `bridgeLatency` seconds late. A bridge that cannot deliver within the step sets `bridgeLatency` to its clock window, so remote sound is delayed rather than lost.

For the distributed physics design (one coordinator, several physics workers, lock-step clock windows), see the plan below. It is not implemented:

- each worker publishes the emissions of the sources it simulates;
- the coordinator forwards them to the workers that hold microphones within `maxDistance`;
- occlusion and reflections use the receiving worker's geometry, including ghost bodies of the other workers;
- the bandwidth is one mono stream per source and rate, for example 64 kB/s for a 16 kHz float stream, sent only to workers with microphones in range.

### Limits

- Reflections:
  - only first-order reflections are modelled;
  - planes come from six axis-aligned probe rays per microphone;
  - each plane is treated as infinite, without checking that the reflection point lies on the surface;
  - reflections are not occluded.
- Occlusion uses one straight ray: there is no path around obstacles, and diffraction is only a low-pass filter.
- Contact-trigger impact speeds use the velocities after the physics step.
- Meshes and elevation grids never count as enclosing an end point.
- The controller PCM stream is not played on the desktop audio output.
