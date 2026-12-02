#pragma once
// Procedural car audio (no samples): engine (twin-turbo I6), tyres, road, wind, transmission, impacts.
// The synth runs in miniaudio's device callback thread. The sim thread publishes an AudioFrame every
// physics tick through a seqlock (never blocks the 1 kHz loop; the callback retries a torn read).
// The same synth can render offline (no device) for tests: tools/audio_test.cpp.
// Fill an AudioFrame from the car with AudioFrameFromCar() in audio_frame.h (kept separate so this
// header does not pull the physics headers into everything).
#include <atomic>
#include <cstdint>

// Plain data (copied with memcpy through the seqlock): no pointers, no std types.
struct AudioSettings {
    static constexpr int kEqBands = 31;   // = geq::kBands (graphic_eq.h)
    double master = 0.8, engine = 1.0, tyres = 1.0, ambient = 1.0; // 0..1.5 each
    double road = 1.0, wind = 1.0;        // 0..1.5: road roar and wind inside the ambient group
    bool enabled = true;
    // master graphic EQ (after the mix, before the limiter): ISO 1/3-octave bands 20 Hz..20 kHz, dB +-12
    bool eqOn = true;
    double eqPre = 0;                     // dB -12..+12, output gain applied with the EQ
    double eq[kEqBands] = {};
};

// Everything the synth needs, sampled from the car at 1 kHz. Plain floats so it can be memcpy'd.
struct AudioFrame {
    // engine / drivetrain
    float rpm = 0;              // crank rpm
    float throttle = 0;         // throttle the engine actually gets 0..1 (after TC / cut / blip)
    float pedal = 0;            // driver's throttle pedal 0..1
    float engineTorque = 0;     // Nm at the crank (negative = engine braking / overrun)
    float boost = 0;            // 0..1 turbo boost
    float tcCut = 0;            // 0..1 TC torque cut
    int   gear = 0;             // -1 R, 0 N, 1..6
    int   gearChanges = 0;      // increments on each completed shift (clunk)
    bool  limiter = false;      // on the rev limiter
    bool  shifting = false, shiftingUp = false; // inside a shift: upshift = ignition cut, downshift = blip
    // chassis
    float speed = 0;            // m/s
    float latG = 0, longG = 0;
    bool  abs = false;          // ABS modulating
    // per wheel FL FR RL RR
    float slipSpeed[4] = {};    // contact-patch sliding speed (m/s)
    float rho[4] = {};          // combined normalised slip (1 = peak grip)
    float kappa[4] = {};        // slip ratio (- = locking, + = wheelspin)
    float alphaDeg[4] = {};     // slip angle (deg)
    float fz[4] = {};           // vertical load (N)
    float travelVel[4] = {};    // suspension velocity (m/s), road/kerb texture
    float wheelSpeed[4] = {};   // rolling speed omega*r (m/s)
    int   surface[4] = {};      // SURF_ASPHALT, SURF_KERB, SURF_GRASS, SURF_GRAVEL, SURF_DIRT
    bool  contact[4] = {};
    // events
    int   impacts = 0;          // increments per wall impact
    float impactSpeed = 0;      // m/s normal speed of the last impact
    bool  wallContact = false;  // scraping a wall
    bool  paused = false;       // sim paused: engine idles quietly, tyres/wind silent
    // ---- added for the synth (all filled by AudioFrameFromCar) ----
    float propRpm = 0;          // gearbox output / pinion rpm (rear wheel rpm x final drive): gear-mesh whine
    float brake = 0;            // brake pedal 0..1
    float idleRpm = 1500, limiterRpm = 7400, maxTorque = 665; // engine scale (from CarParams)
    // |travelVel| peak-hold (decays ~25 ms). The callback only sees one snapshot per ~10 ms buffer, so a
    // 2-3 ms suspension spike would usually be missed; the hold makes knocks/kerb thumps reliable.
    // Needs the SAME AudioFrame object passed to AudioFrameFromCar every tick (it reads its old value).
    float bumpPeak[4] = {};
    // ---- M7 road surface map (asphalt contact only) ----
    float roadRough[4] = {1, 1, 1, 1}; // texture roughness 0.5..1.8 (old patched surface > fresh asphalt)
    int   seamHits[4] = {};           // increments when the wheel rolls over a paving joint (thump)
    float seamDepth[4] = {};          // 0..1 how deep the last joint was
    // ---- body rumble (structure-borne road vibration, filled by AudioFrameFromCar) ----
    float bodyVib = 0;                // m/s^2 RMS (~50 ms) of the 15-120 Hz part of the four suspension forces / car mass
    float vibHp1 = 0, vibHp2 = 0, vibPrev = 0, vibE = 0;   // its filter state (persistent frame)
};

// Offline diagnostics (tests): counted since the last reset.
struct AudioStats {
    uint64_t samples = 0, nanCount = 0;  // non-finite samples caught (and replaced by silence)
    uint64_t clipPre = 0, clipPost = 0;  // |x| >= 0.999 before / after the master limiter
    float peakPre = 0, peakPost = 0;
    int samplesLoaded = 0;               // optional recordings in use (0 = pure synth)
    uint64_t popsFired = 0;              // overrun pops / cracks started (procedural or recorded)
};

class AudioSynth;  // implementation detail (audio.cpp)

class Audio {
public:
    // Opens the default playback device. Returns false (and stays silent, never crashes) if there is
    // no device or miniaudio fails; Push/SetSettings are still safe to call.
    // Optional recordings are loaded here (all file I/O + allocation happens now, never in the
    // callback) from soundsDir, default DataDir() + "sounds\\"; missing files = pure synth, silently.
    bool Init(const char* soundsDir = nullptr);
    int SamplesLoaded() const;  // recordings in use by the device synth (0 = pure synth)
    void Shutdown();            // safe to call repeatedly and before Init
    bool Running() const { return device_ != nullptr; }
    bool Healthy() const;       // device open and still started (false after the output device went away)
    void SetSettings(const AudioSettings& s);           // any ONE thread (single writer)
    void Push(const AudioFrame& f);                      // sim thread, every tick (lock-free, single writer)
    // Offline: render n stereo frames (interleaved L R float) at `rate` using frame f (no device).
    // Used by tools/audio_test.cpp; call repeatedly with the evolving frame.
    static AudioSynth* CreateOffline(int rate, const char* soundsDir = nullptr); // soundsDir: optional recordings
    static void RenderOffline(AudioSynth* s, const AudioFrame& f, const AudioSettings& set, float* out, int n);
    static void DestroyOffline(AudioSynth* s);
    static AudioStats OfflineStats(AudioSynth* s, bool reset);
    static int OfflineEqActiveBands(AudioSynth* s);        // tests: EQ bands currently processing (0 = bypassed)
    static void OfflineWindOnly(AudioSynth* s, bool on);   // tests: the ambient bus renders only the synth wind
    ~Audio() { Shutdown(); }

    // internal (called from the device callback)
    void Callback(float* out, unsigned frames);
private:
    void* device_ = nullptr;     // ma_device*
    AudioSynth* synth_ = nullptr;
    // seqlock-published frame
    std::atomic<uint32_t> seq_{0};
    AudioFrame shared_;
    AudioFrame cur_;             // callback-thread copy
    std::atomic<uint32_t> setSeq_{0};
    AudioSettings setShared_, setCur_;
};
