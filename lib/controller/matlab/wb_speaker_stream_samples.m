function wb_speaker_stream_samples(tag, samples, sample_rate)
% Usage: wb_speaker_stream_samples(tag, samples, sample_rate)
% samples: vector of mono PCM samples in [-1, 1]
% Matlab API for Webots (neuralmimicry fork)
% Online documentation is available <a href="https://github.com/neuralmimicry/webots/blob/nm-r2025a/docs/reference/acoustics.md#speaker-additions">here</a>

samples = single(samples(:));
calllib('libController', 'wb_speaker_stream_samples', tag, samples, numel(samples), sample_rate);
