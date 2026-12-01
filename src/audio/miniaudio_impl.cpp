// The single translation unit that compiles miniaudio (third_party/miniaudio, tag 0.11.25).
// Only device playback is used, so decoders, encoders, resource manager, node graph, engine and
// generators are compiled out. Keep these defines identical to the ones in audio.cpp.
#define MA_NO_DECODING
#define MA_NO_ENCODING
#define MA_NO_RESOURCE_MANAGER
#define MA_NO_NODE_GRAPH
#define MA_NO_ENGINE
#define MA_NO_GENERATION
#define MA_NO_WAV
#define MA_NO_FLAC
#define MA_NO_MP3
#define MA_ENABLE_ONLY_SPECIFIC_BACKENDS   // Windows: WASAPI first, DirectSound / WinMM as fallbacks
#define MA_ENABLE_WASAPI
#define MA_ENABLE_DSOUND
#define MA_ENABLE_WINMM
#define MINIAUDIO_IMPLEMENTATION
#pragma warning(push, 0)
#include "../../third_party/miniaudio/miniaudio.h"
#pragma warning(pop)
