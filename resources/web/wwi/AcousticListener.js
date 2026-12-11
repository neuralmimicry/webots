// Copyright 2026 neuralmimicry.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Plays the simulated sound field of a world streamed by a Webots build with simulated acoustics.
// Standalone: it opens its own WebSocket to the streaming server (the URL given to WebotsView.connect),
// so it works next to any WebotsView.js, including the one served by cyberbotics.com.
//
//   import AcousticListener from './AcousticListener.js';
//   const listener = new AcousticListener('ws://host:1234');
//   button.onclick = () => listener.start();  // browsers start audio only after a user gesture
//
// Protocol: see docs/reference/acoustics.md ("Web viewers").
export default class AcousticListener {
  constructor(url, options = {}) {
    this.url = url;
    this.rate = options.rate || 24000; // Hz, requested from the server
    this.latency = options.latency || 0.15; // s, jitter buffer
    this.maxLatency = options.maxLatency || 0.6; // s, beyond: the simulation runs faster than real time, resynchronise
    this.volume = typeof options.volume === 'number' ? options.volume : 1.0;
    this.socket = undefined;
    this.context = undefined;
    this.gain = undefined;
    this._next = 0;
    this.onstatechange = undefined; // optional callback(state): 'connecting', 'playing', 'closed'
  }

  start() {
    if (this.socket)
      return;
    const AudioContextClass = window.AudioContext || window.webkitAudioContext;
    this.context = new AudioContextClass();
    this.gain = this.context.createGain();
    this.gain.gain.value = this.volume;
    this.gain.connect(this.context.destination);
    this._next = 0;
    this.socket = new WebSocket(this.url);
    this.socket.binaryType = 'arraybuffer';
    this._state('connecting');
    this.socket.onopen = () => {
      this.socket.send('audio:on;rate=' + this.rate);
      this._state('playing');
    };
    this.socket.onmessage = (event) => {
      if (typeof event.data !== 'string')
        this._play(event.data);
    };
    this.socket.onclose = () => this.stop();
  }

  stop() {
    if (this.socket) {
      const socket = this.socket;
      this.socket = undefined;
      if (socket.readyState === WebSocket.OPEN)
        socket.send('audio:off');
      socket.close();
    }
    if (this.context) {
      this.context.close();
      this.context = undefined;
    }
    this._state('closed');
  }

  setVolume(volume) {
    this.volume = volume;
    if (this.gain)
      this.gain.gain.value = volume;
  }

  // Listener pose in world coordinates, e.g. the browser camera: position, forward and up vectors.
  setPose(position, forward, up) {
    if (this.socket && this.socket.readyState === WebSocket.OPEN)
      this.socket.send('audio:pose:' + [...position, ...forward, ...up].join(','));
  }

  // Listen from the world Viewpoint (default).
  followViewpoint() {
    if (this.socket && this.socket.readyState === WebSocket.OPEN)
      this.socket.send('audio:pose:viewpoint');
  }

  _play(buffer) {
    if (!this.context || buffer.byteLength < 40)
      return;
    const view = new DataView(buffer);
    if (view.getUint32(0, true) !== 0x55414257) // 'WBAU'
      return;
    const rate = view.getUint32(8, true);
    const channels = view.getUint32(12, true);
    const frames = view.getUint32(16, true);
    if (frames === 0 || buffer.byteLength < 40 + 2 * frames * channels)
      return;
    const pcm = new Int16Array(buffer, 40, frames * channels);
    const audio = this.context.createBuffer(channels, frames, rate);
    for (let c = 0; c < channels; ++c) {
      const out = audio.getChannelData(c);
      for (let i = 0; i < frames; ++i)
        out[i] = pcm[i * channels + c] / 32768;
    }
    const now = this.context.currentTime;
    // underrun (simulation slower than real time or paused) or too far ahead (faster than real time): resynchronise
    if (this._next < now + 0.01 || this._next > now + this.maxLatency)
      this._next = now + this.latency;
    const source = this.context.createBufferSource();
    source.buffer = audio;
    source.connect(this.gain);
    source.start(this._next);
    this._next += frames / rate;
  }

  _state(state) {
    if (typeof this.onstatechange === 'function')
      this.onstatechange(state);
  }
}
