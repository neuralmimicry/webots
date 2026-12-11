function result = wb_speaker_get_stream_queue(tag)
% Usage: wb_speaker_get_stream_queue(tag)
% Matlab API for Webots (neuralmimicry fork)
% Online documentation is available <a href="https://github.com/neuralmimicry/webots/blob/nm-r2027a/docs/reference/acoustics.md#speaker-additions">here</a>

result = calllib('libController', 'wb_speaker_get_stream_queue', tag);
