#include <SDL2/SDL.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SAMPLE_RATE   48000
#define COMB_MAX      2400
#define STUTTER_LEN   48000
#define DELAY_MAX     96000
#define SCREEN_W      640
#define SCREEN_H      480
#define TWO_PI        6.28318530717958647692f
#define MAX_WPS       16
#define NUM_LAYERS    4
#define NUM_TABS      5
#define VOC_BANDS     8

static const char *NOTE_NAMES[12] = {
    "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
};
static const int SCALE_SEMITONES[8] = { 0, 2, 3, 5, 7, 8, 10, 12 };

static const char *PERC_NAMES[8] = {
    "KICK", "RIM", "SNARE", "CLANG", "HAT", "ZAP", "TOM", "REST"
};
static const char *NOISE_NAMES[8] = {
    "RUMBLE", "STEAM", "GRIT", "METAL", "AIR", "SIZZLE", "WHISTLE", "REST"
};

typedef struct { float hz; float q; int crush; } NoisePreset;
static const NoisePreset NOISE_PRESETS[8] = {
    { 120.0f,  0.45f, 1  },
    { 480.0f,  0.75f, 1  },
    { 950.0f,  0.55f, 14 },
    { 1900.0f, 0.24f, 22 },
    { 3200.0f, 0.80f, 1  },
    { 7400.0f, 0.40f, 3  },
    { 1400.0f, 0.14f, 1  },
    { 440.0f,  0.50f, 1  }
};

static const float FM_RATIOS[10] = {
    1.5f, 1.25f, 1.2f, 0.5f, 2.0f, 1.414f, 2.73f, 3.1415f, 4.19f, 7.31f
};
static const char *FM_LABELS[10] = {
    "1.5", "1.25", "1.2", "0.5", "2.0", "1.41", "2.73", "3.14", "4.19", "7.31"
};
static const float DIV_BEATS[4] = { 2.0f, 1.0f, 0.5f, 0.25f };
static const char *DIV_NAMES[4] = { "1/2", "1/4", "1/8", "1/16" };
static const char *FX_NAMES[4]  = { "OFF", "PING-PONG", "VOC SHIFT", "VOC INV" };

static const char *TAB_NAMES[NUM_TABS] = {
    "FM SUB", "FM LEAD", "PERC", "NOISE", "MASTER"
};
static const SDL_Color TAB_COLORS[NUM_TABS] = {
    {  80, 255, 140, 255 }, // SUB
    {  60, 220, 255, 255 }, // LEAD
    { 255, 220,  50, 255 }, // PERC
    { 255,  60, 110, 255 }, // NOISE
    { 200, 120, 255, 255 }  // MASTER
};
static const int DEFAULT_MIDI[NUM_LAYERS] = { 33, 45, 38, 69 };
static const int DEFAULT_DIVS[NUM_LAYERS] = { 0, 1, 2, 2 };
static const float VOC_FREQS[VOC_BANDS] = {
    120.0f, 220.0f, 380.0f, 650.0f, 1100.0f, 1900.0f, 3300.0f, 5800.0f
};

typedef struct { float x, y; } LWaypoint;
typedef struct {
    int note;
    bool rgate_on;
    float rg_x, rg_y;
} RWaypoint;

typedef struct {
    int type;
    float lx, ly, lvx, lvy;
    float prev_lx, prev_ly;
    bool l_audition, r_audition;

    float pitch_semi, pitch_vel;
    int scale_idx;

    LWaypoint l_wps[MAX_WPS];
    int l_count, l_idx;
    RWaypoint r_wps[MAX_WPS];
    int r_count, r_idx;
    int last_step;

    float comb_x, comb_y;
    float rgate_x, rgate_y;
    bool rgate_active;
    float rgate_phase;

    int base_midi;
    int ratio_idx;
    int div_idx;
    bool wavefold_on;
    bool muted;

    float car_phase, mod_phase;
    float car_phase_r, mod_phase_r;
    float whip_env, gate_env;
    float comb_buf[COMB_MAX];
    int comb_idx;

    float lead_env;
    int lead_last_step;
    float lead_lp_l, lead_lp_r;

    float perc_env, perc_p_env;
    int perc_last_step;
    float perc_hp_prev;

    float noise_env;
    int noise_last_step;
    float svf_low, svf_band;
    float sh_val;
    int sh_cnt;

    // Per-block cached DSP params
    float _base_freq, _pitch_mult, _fm_index, _fm_ratio;
    float _lead_lp_a;
    int _comb_delay;
    float _comb_fb, _rgate_hz, _rgate_duty;
    float _perc_pitch_scale, _perc_decay_scale;
    float _svf_f, _svf_q;
    int _sh_period;
    bool _noise_wash;
    float _noise_decay;
    int _base_open;
} Layer;

typedef struct {
    Layer layers[NUM_LAYERS];
    int active;
    float bpm;
    double beat_pos;
    int last_beat_int;
    uint32_t last_tap;

    int metro_clicks;
    float metro_env, metro_phase, metro_freq;

    float raw_lx, raw_ly, raw_rx, raw_ry;
    bool comb_hold, rgate_hold;
    bool l2_down, r2_down;

    uint32_t l3_down_at, r3_down_at;
    bool l3_cleared, r3_cleared;

    float dj_x, dj_y;
    float dj_low_l, dj_band_l;
    float dj_low_r, dj_band_r;
    float dj_low_sub, dj_band_sub;
    bool repeat_active;
    float rep_x, rep_y;
    float stutter_buf_l[STUTTER_LEN];
    float stutter_buf_r[STUTTER_LEN];
    float stutter_buf_sub[STUTTER_LEN];
    int stutter_write;
    float stutter_read;

    int fx_mode;
    float delay_buf_l[DELAY_MAX];
    float delay_buf_r[DELAY_MAX];
    int delay_idx;

    float voc_low[VOC_BANDS];
    float voc_band[VOC_BANDS];
    float voc_env[VOC_BANDS];
    float voc_f[VOC_BANDS];

    float scope[SCREEN_W];
    int scope_idx;

    uint32_t rng;
} Machine;

static Machine m;

static inline float fast_rand(Machine *st) {
    uint32_t x = st->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    st->rng = x;
    return ((float)(x & 0x00FFFFFF) / 8388608.0f) - 1.0f;
}

static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float midi_to_freq(int midi) {
    return 440.0f * powf(2.0f, (midi - 69) / 12.0f);
}

static void midi_to_name(int midi, char *buf, size_t sz) {
    int n = ((midi % 12) + 12) % 12;
    int oct = (midi / 12) - 1;
    snprintf(buf, sz, "%s%d", NOTE_NAMES[n], oct);
}

static void trigger_perc(Layer *s) {
    s->perc_env = 1.0f;
    s->perc_p_env = 1.0f;
    s->car_phase = 0.0f;
    s->mod_phase = 0.0f;
}

static int angle_to_slice8(float rx, float ry) {
    float a = atan2f(ry, rx) + (float)(M_PI * 0.5);
    if (a < 0.0f) a += TWO_PI;
    float shifted = fmodf(a + (float)(M_PI / 8.0), TWO_PI);
    int idx = (int)(shifted / (TWO_PI / 8.0f));
    if (idx < 0) idx = 0;
    if (idx > 7) idx = 7;
    return idx;
}

static void toggle_solo(int target) {
    bool already = true;
    for (int i = 0; i < NUM_LAYERS; i++) {
        if ((i == target && m.layers[i].muted) || (i != target && !m.layers[i].muted)) {
            already = false;
            break;
        }
    }
    for (int i = 0; i < NUM_LAYERS; i++) {
        m.layers[i].muted = already ? false : (i != target);
    }
}

static void init_machine(void) {
    memset(&m, 0, sizeof(m));
    m.bpm = 120.0f;
    m.last_beat_int = -1;
    m.metro_freq = 900.0f;
    m.rng = 0x12345678u;

    for (int b = 0; b < VOC_BANDS; b++) {
        m.voc_f[b] = 2.0f * sinf((float)M_PI * VOC_FREQS[b] / (float)SAMPLE_RATE);
    }
    for (int i = 0; i < NUM_LAYERS; i++) {
        Layer *s = &m.layers[i];
        s->type = i;
        s->last_step = -1;
        s->lead_last_step = -1;
        s->perc_last_step = -1;
        s->noise_last_step = -1;
        s->comb_x = -0.4f;
        s->comb_y = 0.4f;
        s->base_midi = DEFAULT_MIDI[i];
        s->ratio_idx = (i == 2) ? 5 : 0;
        s->div_idx = DEFAULT_DIVS[i];
        s->wavefold_on = true;
    }
}

/* ---------------- AUDIO CALLBACK ---------------- */
static void audio_callback(void *userdata, Uint8 *stream, int len) {
    (void)userdata;
    float *out = (float *)stream;
    int samples = len / (int)(sizeof(float) * 2);
    const float sr = (float)SAMPLE_RATE;
    const float voc_q = 0.25f;
    const double beat_inc = ((double)m.bpm / 60.0) / (double)SAMPLE_RATE;

    int pp_delay = (int)((60.0f / m.bpm) * 0.75f * sr);
    if (pp_delay < 1000) pp_delay = 1000;
    if (pp_delay >= DELAY_MAX) pp_delay = DELAY_MAX - 1;

    for (int l = 0; l < NUM_LAYERS; l++) {
        Layer *s = &m.layers[l];
        float vel = hypotf(s->lx - s->prev_lx, s->ly - s->prev_ly);
        if (vel > 0.18f && s->type == 0) s->whip_env = 1.0f;
        s->prev_lx = s->lx;
        s->prev_ly = s->ly;

        float bend_semi = (s->type == 0 && fabsf(s->ly) > 0.12f) ? -s->ly * 12.0f : 0.0f;
        s->_base_freq = midi_to_freq(s->base_midi);
        s->_pitch_mult = powf(2.0f, (s->pitch_semi + bend_semi) / 12.0f);
        s->_fm_index = fmaxf(0.0f, (s->lx + 1.0f) * (s->type == 1 ? 2.4f : 4.5f));
        s->_fm_ratio = FM_RATIOS[s->ratio_idx];

        float lead_cut_hz = 260.0f * powf(32.0f, (1.0f - s->ly) * 0.5f);
        s->_lead_lp_a = fminf(0.85f, 1.0f - expf(-TWO_PI * lead_cut_hz / sr));

        s->_comb_delay = (int)(48.0f + ((s->comb_x + 1.0f) * 0.5f) * 1150.0f);
        s->_comb_fb = ((1.0f - s->comb_y) * 0.5f) * 0.90f;
        s->_rgate_hz = 2.0f + ((s->rgate_x + 1.0f) * 0.5f) * 38.0f;
        s->_rgate_duty = 0.05f + ((1.0f - s->rgate_y) * 0.5f) * 0.85f;

        float norm_y_up = clampf((1.0f - s->ly) * 0.5f, 0.0f, 1.0f);
        s->_perc_pitch_scale = powf(2.0f, s->lx * 0.65f);
        s->_perc_decay_scale = 0.35f + norm_y_up * 1.55f;

        float norm_x = clampf((s->lx + 1.0f) * 0.5f, 0.0f, 1.0f);
        NoisePreset np = NOISE_PRESETS[s->scale_idx];
        float cutoff_hz = clampf(np.hz * powf(2.0f, s->lx * 2.5f), 70.0f, sr * 0.30f);
        s->_svf_f = fminf(0.90f, 2.0f * sinf((float)M_PI * cutoff_hz / (sr * 2.0f)));
        s->_svf_q = clampf(np.q, 0.14f, 0.92f);
        int shp = (int)(np.crush * (1.2f - norm_x * 0.7f));
        s->_sh_period = shp < 1 ? 1 : shp;
        s->_noise_wash = (s->ly < -0.65f);
        s->_noise_decay = 0.9920f + norm_y_up * 0.0077f;

        bool has_loop = (s->l_count > 0 || s->r_count > 0);
        bool is_touched = (l == m.active) &&
            (hypotf(s->lx, s->ly) > 0.15f || hypotf(m.raw_rx, m.raw_ry) > 0.15f);
        s->_base_open = (!s->muted && (has_loop || is_touched)) ? 1 : 0;
    }

    float dj_abs = fabsf(m.dj_x);
    float dj_f = 0.5f;
    if (m.dj_x < -0.08f) {
        float t = fminf(1.0f, (-m.dj_x - 0.08f) / 0.92f);
        float hz = 12000.0f * powf(140.0f / 12000.0f, t);
        dj_f = fminf(0.88f, 2.0f * sinf((float)M_PI * hz / (sr * 2.0f)));
    } else if (m.dj_x > 0.08f) {
        float t = fminf(1.0f, (m.dj_x - 0.08f) / 0.92f);
        float hz = 60.0f * powf(5500.0f / 60.0f, t);
        dj_f = fminf(0.88f, 2.0f * sinf((float)M_PI * hz / (sr * 2.0f)));
    }
    float dj_drive = 1.0f + fmaxf(0.0f, -m.dj_y - 0.08f) * 3.8f;
    int grain_size = (int)(384.0f + ((m.rep_x + 1.0f) * 0.5f) * 14000.0f);
    if (grain_size < 256) grain_size = 256;
    if (grain_size >= STUTTER_LEN) grain_size = STUTTER_LEN - 1;
    float rep_speed = powf(2.0f, -m.rep_y);

    for (int i = 0; i < samples; i++) {
        m.beat_pos += beat_inc;
        int cur_beat = (int)floor(m.beat_pos);
        if (cur_beat != m.last_beat_int) {
            m.last_beat_int = cur_beat;
            if (m.metro_clicks > 0) {
                m.metro_clicks--;
                m.metro_env = 1.0f;
                m.metro_freq = (cur_beat % 4 == 0) ? 1400.0f : 900.0f;
                m.metro_phase = 0.0f;
            }
        }

        float subMono = 0.0f;
        float mixL = 0.0f;
        float mixR = 0.0f;

        for (int l = 0; l < NUM_LAYERS; l++) {
            Layer *s = &m.layers[l];
            int target_open = s->_base_open;

            // LAYER 3: PERCUSSIVE KIT
            if (s->type == 2) {
                bool is_rest = (s->scale_idx == 7);
                int p_step = (int)floor(m.beat_pos / (double)DIV_BEATS[s->div_idx]);
                bool fire = false;

                if (p_step != s->perc_last_step) {
                    s->perc_last_step = p_step;
                    if (target_open && !is_rest) fire = true;
                }
                if (s->rgate_active && target_open && !is_rest) {
                    s->rgate_phase += s->_rgate_hz / sr;
                    if (s->rgate_phase >= 1.0f) {
                        s->rgate_phase -= 1.0f;
                        fire = true;
                    }
                } else {
                    s->rgate_phase = 0.0f;
                }

                if (fire) trigger_perc(s);
                if (s->perc_env < 0.0005f) continue;

                int kit = s->scale_idx;
                float ps = s->_perc_pitch_scale;
                float base_dec = 0.9980f, p_dec = 0.995f, sig = 0.0f;

                if (kit == 0) { // KICK
                    base_dec = 0.9988f; p_dec = 0.994f;
                    float freq = (48.0f + s->perc_p_env * 210.0f) * ps;
                    sig = tanhf(sinf(s->car_phase) * 2.8f);
                    s->car_phase += (TWO_PI * freq) / sr;
                } else if (kit == 1) { // RIM
                    base_dec = 0.9935f; p_dec = 0.990f;
                    float freq = (720.0f + s->perc_p_env * 400.0f) * ps;
                    float mod = sinf(s->mod_phase) * 2.5f;
                    sig = sinf(s->car_phase + mod);
                    s->car_phase += (TWO_PI * freq) / sr;
                    s->mod_phase += (TWO_PI * freq * 2.73f) / sr;
                } else if (kit == 2) { // SNARE
                    base_dec = 0.9980f; p_dec = 0.993f;
                    float freq = (185.0f + s->perc_p_env * 120.0f) * ps;
                    float body = sinf(s->car_phase) * 0.65f;
                    float n = fast_rand(&m) * 0.75f;
                    sig = tanhf((body + n) * 1.8f);
                    s->car_phase += (TWO_PI * freq) / sr;
                } else if (kit == 3) { // CLANG
                    base_dec = 0.9986f; p_dec = 0.996f;
                    float freq = (240.0f + s->perc_p_env * 90.0f) * ps;
                    float mod = sinf(s->mod_phase) * (s->perc_env * 7.0f);
                    sig = sinf(sinf(s->car_phase + mod) * 2.4f);
                    s->car_phase += (TWO_PI * freq) / sr;
                    s->mod_phase += (TWO_PI * freq * s->_fm_ratio) / sr;
                } else if (kit == 4) { // HAT
                    base_dec = 0.9945f; p_dec = 0.995f;
                    float raw = fast_rand(&m);
                    float hp = raw - s->perc_hp_prev;
                    s->perc_hp_prev = raw;
                    sig = tanhf(hp * 1.5f);
                } else if (kit == 5) { // ZAP
                    base_dec = 0.9978f; p_dec = 0.9955f;
                    float freq = (85.0f + s->perc_p_env * 1700.0f) * ps;
                    sig = sinf(sinf(s->car_phase) * (1.4f + s->perc_p_env * 2.0f));
                    s->car_phase += (TWO_PI * freq) / sr;
                } else { // TOM
                    base_dec = 0.9985f; p_dec = 0.995f;
                    float freq = (110.0f + s->perc_p_env * 130.0f) * ps;
                    sig = tanhf(sinf(s->car_phase) * 2.0f);
                    s->car_phase += (TWO_PI * freq) / sr;
                }

                if (s->car_phase >= TWO_PI) s->car_phase -= TWO_PI;
                if (s->mod_phase >= TWO_PI) s->mod_phase -= TWO_PI;

                float eff_dec = 1.0f - (1.0f - base_dec) / s->_perc_decay_scale;
                s->perc_env *= clampf(eff_dec, 0.985f, 0.9997f);
                s->perc_p_env *= p_dec;

                if (!s->wavefold_on) sig = tanhf(sig * 1.6f);

                int ridx = s->comb_idx - s->_comb_delay;
                if (ridx < 0) ridx += COMB_MAX;
                float out_s = tanhf(sig * s->perc_env + s->comb_buf[ridx] * (s->_comb_fb * 0.45f));
                if (!isfinite(out_s)) out_s = 0.0f;
                s->comb_buf[s->comb_idx] = out_s;
                s->comb_idx = (s->comb_idx + 1) % COMB_MAX;

                float panL = (kit == 4 || kit == 1) ? 0.58f : (kit == 3 ? 0.42f : 0.5f);
                mixL += out_s * 0.46f * panL;
                mixR += out_s * 0.46f * (1.0f - panL);
                continue;
            }

            if (s->rgate_active) {
                s->rgate_phase += s->_rgate_hz / sr;
                if (s->rgate_phase >= 1.0f) s->rgate_phase -= 1.0f;
                if (s->rgate_phase > s->_rgate_duty) target_open = 0;
            }

            // LAYER 4: ENVELOPED NOISE
            if (s->type == 3) {
                bool is_rest = (s->scale_idx == 7);
                int n_step = (int)floor(m.beat_pos / (double)DIV_BEATS[s->div_idx]);
                if (n_step != s->noise_last_step) {
                    s->noise_last_step = n_step;
                    if (target_open && !is_rest) s->noise_env = 1.0f;
                }
                if (s->_noise_wash && target_open && !is_rest) {
                    s->noise_env += (1.0f - s->noise_env) * 0.008f;
                } else {
                    s->noise_env *= s->_noise_decay;
                }
                if (is_rest || !target_open) s->noise_env *= 0.992f;
                if (s->noise_env < 0.0005f) continue;

                float raw = fast_rand(&m);
                if (s->wavefold_on || NOISE_PRESETS[s->scale_idx].crush > 1) {
                    if (--s->sh_cnt <= 0) {
                        s->sh_cnt = s->_sh_period;
                        s->sh_val = raw;
                    }
                    raw = s->sh_val;
                }
                for (int os = 0; os < 2; os++) {
                    s->svf_low += s->_svf_f * s->svf_band;
                    float high = raw - s->svf_low - s->_svf_q * s->svf_band;
                    s->svf_band += s->_svf_f * high;
                }
                if (!isfinite(s->svf_low) || !isfinite(s->svf_band)) {
                    s->svf_low = 0.0f; s->svf_band = 0.0f;
                }
                float sig = tanhf(s->svf_band * 2.2f) * s->noise_env;
                mixL += sig * 0.28f;
                mixR += sig * 0.42f;
                continue;
            }

            // LAYER 2: STEREO LEAD (Pluck -> Sustain -> Release)
            if (s->type == 1) {
                int l_step = (int)floor(m.beat_pos / (double)DIV_BEATS[s->div_idx]);
                if (l_step != s->lead_last_step) {
                    s->lead_last_step = l_step;
                    if (target_open) s->lead_env = 1.0f;
                }
                if (target_open) {
                    float sustain = s->r_audition ? 0.75f : 0.45f;
                    if (s->lead_env > sustain)
                        s->lead_env += (sustain - s->lead_env) * 0.00025f;
                    else
                        s->lead_env += (sustain - s->lead_env) * 0.003f;
                } else {
                    s->lead_env *= 0.9994f;
                }
                if (s->lead_env < 0.0005f) continue;

                float freq = s->_base_freq * s->_pitch_mult;
                float detune = 1.006f;

                float modL = sinf(s->mod_phase) * s->_fm_index * s->lead_env;
                float modR = sinf(s->mod_phase_r) * s->_fm_index * s->lead_env;
                float sigL = sinf(s->car_phase + modL);
                float sigR = sinf(s->car_phase_r + modR);

                s->car_phase   += (TWO_PI * freq) / sr;
                s->mod_phase   += (TWO_PI * freq * s->_fm_ratio) / sr;
                s->car_phase_r += (TWO_PI * freq * detune) / sr;
                s->mod_phase_r += (TWO_PI * freq * detune * s->_fm_ratio) / sr;
                if (s->car_phase >= TWO_PI) s->car_phase -= TWO_PI;
                if (s->mod_phase >= TWO_PI) s->mod_phase -= TWO_PI;
                if (s->car_phase_r >= TWO_PI) s->car_phase_r -= TWO_PI;
                if (s->mod_phase_r >= TWO_PI) s->mod_phase_r -= TWO_PI;

                if (s->wavefold_on) {
                    sigL = sinf(sigL * (1.2f + s->_fm_index * 0.35f));
                    sigR = sinf(sigR * (1.2f + s->_fm_index * 0.35f));
                } else {
                    sigL = tanhf(sigL * 1.8f);
                    sigR = tanhf(sigR * 1.8f);
                }

                s->lead_lp_l += s->_lead_lp_a * (sigL - s->lead_lp_l);
                s->lead_lp_r += s->_lead_lp_a * (sigR - s->lead_lp_r);

                mixL += s->lead_lp_l * s->lead_env * 0.36f;
                mixR += s->lead_lp_r * s->lead_env * 0.36f;
                continue;
            }

            // LAYER 1: FM SUB (Mono Bus -> bypasses Stereo FX)
            s->gate_env += ((target_open ? 1.0f : 0.0f) - s->gate_env) * 0.006f;
            if (s->gate_env < 0.0001f && target_open == 0) continue;

            s->whip_env *= 0.9992f;
            float freq = s->_base_freq * s->_pitch_mult * (1.0f + s->whip_env * 3.5f);
            float mod = sinf(s->mod_phase) * s->_fm_index;
            float sig = sinf(s->car_phase + mod);

            s->car_phase += (TWO_PI * freq) / sr;
            s->mod_phase += (TWO_PI * freq * s->_fm_ratio) / sr;
            if (s->car_phase >= TWO_PI) s->car_phase -= TWO_PI;
            if (s->mod_phase >= TWO_PI) s->mod_phase -= TWO_PI;

            sig = s->wavefold_on ? sinf(sig * (1.5f + s->_fm_index * 0.6f)) : tanhf(sig * 2.5f);

            int ridx = s->comb_idx - s->_comb_delay;
            if (ridx < 0) ridx += COMB_MAX;
            float comb_out = tanhf(sig + s->comb_buf[ridx] * s->_comb_fb);
            if (!isfinite(comb_out)) comb_out = 0.0f;
            s->comb_buf[s->comb_idx] = comb_out;
            s->comb_idx = (s->comb_idx + 1) % COMB_MAX;

            subMono = comb_out * s->gate_env * 0.38f;
        }

        float sigL = isfinite(mixL) ? mixL : 0.0f;
        float sigR = isfinite(mixR) ? mixR : 0.0f;
        float sigSub = isfinite(subMono) ? subMono : 0.0f;

        // 1) MASTER BEAT REPEAT
        if (!m.repeat_active) {
            m.stutter_buf_l[m.stutter_write] = sigL;
            m.stutter_buf_r[m.stutter_write] = sigR;
            m.stutter_buf_sub[m.stutter_write] = sigSub;
            m.stutter_write = (m.stutter_write + 1) % STUTTER_LEN;
            m.stutter_read = (float)m.stutter_write;
        } else {
            int start_pos = (m.stutter_write - grain_size + STUTTER_LEN) % STUTTER_LEN;
            int idx = ((int)m.stutter_read) % STUTTER_LEN;
            if (idx < 0) idx += STUTTER_LEN;
            sigL = m.stutter_buf_l[idx];
            sigR = m.stutter_buf_r[idx];
            sigSub = m.stutter_buf_sub[idx];
            m.stutter_read += rep_speed;
            if (m.stutter_read >= (float)STUTTER_LEN) m.stutter_read -= (float)STUTTER_LEN;
            int offset = (((int)m.stutter_read) - start_pos + STUTTER_LEN) % STUTTER_LEN;
            if (offset >= grain_size) m.stutter_read = (float)start_pos;
        }

        // 2) MASTER DJ FILTER + DRIVE (Post-Stutter)
        sigL = tanhf(sigL * dj_drive);
        sigR = tanhf(sigR * dj_drive);
        sigSub = tanhf(sigSub * dj_drive);

        if (dj_abs > 0.08f) {
            float highL = 0.0f, highR = 0.0f, highSub = 0.0f;
            for (int os = 0; os < 2; os++) {
                m.dj_low_l += dj_f * m.dj_band_l;
                highL = sigL - m.dj_low_l - 0.65f * m.dj_band_l;
                m.dj_band_l += dj_f * highL;

                m.dj_low_r += dj_f * m.dj_band_r;
                highR = sigR - m.dj_low_r - 0.65f * m.dj_band_r;
                m.dj_band_r += dj_f * highR;

                m.dj_low_sub += dj_f * m.dj_band_sub;
                highSub = sigSub - m.dj_low_sub - 0.65f * m.dj_band_sub;
                m.dj_band_sub += dj_f * highSub;
            }
            if (!isfinite(m.dj_low_l) || !isfinite(m.dj_band_l)) { m.dj_low_l = 0; m.dj_band_l = 0; }
            if (!isfinite(m.dj_low_r) || !isfinite(m.dj_band_r)) { m.dj_low_r = 0; m.dj_band_r = 0; }
            if (!isfinite(m.dj_low_sub) || !isfinite(m.dj_band_sub)) { m.dj_low_sub = 0; m.dj_band_sub = 0; }

            float wetL = (m.dj_x < 0.0f) ? m.dj_low_l : highL;
            float wetR = (m.dj_x < 0.0f) ? m.dj_low_r : highR;
            float wetSub = (m.dj_x < 0.0f) ? m.dj_low_sub : highSub;
            float blend = fminf(1.0f, (dj_abs - 0.08f) * 6.0f);
            sigL = sigL * (1.0f - blend) + tanhf(wetL) * blend;
            sigR = sigR * (1.0f - blend) + tanhf(wetR) * blend;
            sigSub = sigSub * (1.0f - blend) + tanhf(wetSub) * blend;
        }

        // 3) MASTER STEREO FX (Layers 2-4 ONLY; Sub bypasses)
        if (m.fx_mode == 1) {
            int rIdx = m.delay_idx - pp_delay;
            if (rIdx < 0) rIdx += DELAY_MAX;
            float dL = m.delay_buf_l[rIdx];
            float dR = m.delay_buf_r[rIdx];
            m.delay_buf_l[m.delay_idx] = tanhf(sigL + dR * 0.52f);
            m.delay_buf_r[m.delay_idx] = tanhf(sigR + dL * 0.52f);
            m.delay_idx = (m.delay_idx + 1) % DELAY_MAX;
            sigL = tanhf(sigL + dL * 0.45f);
            sigR = tanhf(sigR + dR * 0.45f);
        } else if (m.fx_mode >= 2) {
            float mono = (sigL + sigR) * 0.5f;
            for (int b = 0; b < VOC_BANDS; b++) {
                float f = m.voc_f[b];
                m.voc_low[b] += f * m.voc_band[b];
                float high = mono - m.voc_low[b] - voc_q * m.voc_band[b];
                m.voc_band[b] += f * high;
                if (!isfinite(m.voc_low[b]) || !isfinite(m.voc_band[b])) {
                    m.voc_low[b] = 0.0f; m.voc_band[b] = 0.0f;
                }
                float ab = fabsf(m.voc_band[b]);
                float coef = (ab > m.voc_env[b]) ? 0.015f : 0.0008f;
                m.voc_env[b] += (ab - m.voc_env[b]) * coef;
            }
            float vocL = 0.0f, vocR = 0.0f;
            for (int b = 0; b < VOC_BANDS; b++) {
                int src = (m.fx_mode == 2) ? ((b + 2) % VOC_BANDS) : (VOC_BANDS - 1 - b);
                float bs = m.voc_band[b] * m.voc_env[src];
                if ((b & 1) == 0) { vocL += bs * 1.25f; vocR += bs * 0.45f; }
                else              { vocL += bs * 0.45f; vocR += bs * 1.25f; }
            }
            sigL = tanhf(vocL * 2.6f);
            sigR = tanhf(vocR * 2.6f);
        }

        // Sum Mono Sub dead-center
        float finalL = tanhf(sigL + sigSub) * 0.65f;
        float finalR = tanhf(sigR + sigSub) * 0.65f;

        float click = 0.0f;
        if (m.metro_env > 0.001f) {
            click = sinf(m.metro_phase) * m.metro_env * 0.25f;
            m.metro_phase += (TWO_PI * m.metro_freq) / sr;
            m.metro_env *= 0.996f;
        }

        out[i * 2 + 0] = finalL + click;
        out[i * 2 + 1] = finalR + click;

        if ((i & 1) == 0) {
            m.scope[m.scope_idx] = (finalL + finalR) * 0.5f;
            m.scope_idx = (m.scope_idx + 1) % SCREEN_W;
        }
    }
}

/* ---------------- TINY 5x7 BITMAP FONT ---------------- */
static const uint8_t *get_glyph(char c) {
    static const uint8_t G_SPACE[7] = {0,0,0,0,0,0,0};
    static const uint8_t G_0[7] = {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E};
    static const uint8_t G_1[7] = {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E};
    static const uint8_t G_2[7] = {0x0E,0x11,0x01,0x06,0x08,0x10,0x1F};
    static const uint8_t G_3[7] = {0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E};
    static const uint8_t G_4[7] = {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02};
    static const uint8_t G_5[7] = {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E};
    static const uint8_t G_6[7] = {0x0E,0x10,0x1E,0x11,0x11,0x11,0x0E};
    static const uint8_t G_7[7] = {0x1F,0x01,0x02,0x04,0x08,0x08,0x08};
    static const uint8_t G_8[7] = {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E};
    static const uint8_t G_9[7] = {0x0E,0x11,0x11,0x0F,0x01,0x02,0x1C};
    static const uint8_t G_A[7] = {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11};
    static const uint8_t G_B[7] = {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E};
    static const uint8_t G_C[7] = {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E};
    static const uint8_t G_D[7] = {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C};
    static const uint8_t G_E[7] = {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F};
    static const uint8_t G_F[7] = {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10};
    static const uint8_t G_G[7] = {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F};
    static const uint8_t G_H[7] = {0x11,0x11,0x11,0x1F,0x11,0x11,0x11};
    static const uint8_t G_I[7] = {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E};
    static const uint8_t G_J[7] = {0x07,0x02,0x02,0x02,0x02,0x12,0x0C};
    static const uint8_t G_K[7] = {0x11,0x12,0x14,0x18,0x14,0x12,0x11};
    static const uint8_t G_L[7] = {0x10,0x10,0x10,0x10,0x10,0x10,0x1F};
    static const uint8_t G_M[7] = {0x11,0x1B,0x15,0x15,0x11,0x11,0x11};
    static const uint8_t G_N[7] = {0x11,0x19,0x15,0x13,0x11,0x11,0x11};
    static const uint8_t G_O[7] = {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E};
    static const uint8_t G_P[7] = {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10};
    static const uint8_t G_Q[7] = {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D};
    static const uint8_t G_R[7] = {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11};
    static const uint8_t G_S[7] = {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E};
    static const uint8_t G_T[7] = {0x1F,0x04,0x04,0x04,0x04,0x04,0x04};
    static const uint8_t G_U[7] = {0x11,0x11,0x11,0x11,0x11,0x11,0x0E};
    static const uint8_t G_V[7] = {0x11,0x11,0x11,0x11,0x11,0x0A,0x04};
    static const uint8_t G_W[7] = {0x11,0x11,0x11,0x15,0x15,0x1B,0x11};
    static const uint8_t G_X[7] = {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11};
    static const uint8_t G_Y[7] = {0x11,0x11,0x0A,0x04,0x04,0x04,0x04};
    static const uint8_t G_Z[7] = {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F};
    static const uint8_t G_COLON[7] = {0x00,0x04,0x04,0x00,0x04,0x04,0x00};
    static const uint8_t G_SLASH[7] = {0x01,0x01,0x02,0x04,0x08,0x10,0x10};
    static const uint8_t G_HASH[7]  = {0x0A,0x0A,0x1F,0x0A,0x1F,0x0A,0x0A};
    static const uint8_t G_PLUS[7]  = {0x00,0x04,0x04,0x1F,0x04,0x04,0x00};
    static const uint8_t G_MINUS[7] = {0x00,0x00,0x00,0x1F,0x00,0x00,0x00};
    static const uint8_t G_DOT[7]   = {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C};
    static const uint8_t G_LP[7]    = {0x02,0x04,0x08,0x08,0x08,0x04,0x02};
    static const uint8_t G_RP[7]    = {0x08,0x04,0x02,0x02,0x02,0x04,0x08};

    if (c >= 'a' && c <= 'z') c -= 32;
    switch (c) {
        case '0': return G_0; case '1': return G_1; case '2': return G_2;
        case '3': return G_3; case '4': return G_4; case '5': return G_5;
        case '6': return G_6; case '7': return G_7; case '8': return G_8;
        case '9': return G_9;
        case 'A': return G_A; case 'B': return G_B; case 'C': return G_C;
        case 'D': return G_D; case 'E': return G_E; case 'F': return G_F;
        case 'G': return G_G; case 'H': return G_H; case 'I': return G_I;
        case 'J': return G_J; case 'K': return G_K; case 'L': return G_L;
        case 'M': return G_M; case 'N': return G_N; case 'O': return G_O;
        case 'P': return G_P; case 'Q': return G_Q; case 'R': return G_R;
        case 'S': return G_S; case 'T': return G_T; case 'U': return G_U;
        case 'V': return G_V; case 'W': return G_W; case 'X': return G_X;
        case 'Y': return G_Y; case 'Z': return G_Z;
        case ':': return G_COLON; case '/': return G_SLASH;
        case '#': return G_HASH;  case '+': return G_PLUS;
        case '-': return G_MINUS; case '.': return G_DOT;
        case '(': return G_LP;    case ')': return G_RP;
        default:  return G_SPACE;
    }
}

static void draw_text(SDL_Renderer *ren, int x, int y, const char *str, int scale, bool center) {
    int len = (int)strlen(str);
    if (center) {
        x -= (len * 6 * scale) / 2;
        y -= (7 * scale) / 2;
    }
    for (int i = 0; i < len; i++) {
        const uint8_t *g = get_glyph(str[i]);
        for (int row = 0; row < 7; row++) {
            for (int col = 0; col < 5; col++) {
                if (g[row] & (1 << (4 - col))) {
                    SDL_Rect px = { x + col * scale, y + row * scale, scale, scale };
                    SDL_RenderFillRect(ren, &px);
                }
            }
        }
        x += 6 * scale;
    }
}

static void draw_circle(SDL_Renderer *ren, int cx, int cy, int r) {
    const int segs = 48;
    int px = cx + r, py = cy;
    for (int i = 1; i <= segs; i++) {
        float a = (TWO_PI * i) / segs;
        int nx = cx + (int)(cosf(a) * r);
        int ny = cy + (int)(sinf(a) * r);
        SDL_RenderDrawLine(ren, px, py, nx, ny);
        px = nx; py = ny;
    }
}

static void draw_fill_drain_squares(SDL_Renderer *ren, int x, int y, int total, int active, SDL_Color col, const RWaypoint *rwps, int rcount) {
    const int qSize = 8, gap = 2, sqW = qSize * 2 + gap;
    bool drain = (active >= 8);
    int local = active % 8;

    for (int sq = 0; sq < 2; sq++) {
        int sx = x + sq * (sqW + 6);
        for (int q = 0; q < 4; q++) {
            int qNum = sq * 4 + q;
            int qx = sx + (q % 2) * (qSize + gap);
            int qy = y + (q / 2) * (qSize + gap);
            SDL_Rect r = { qx, qy, qSize, qSize };

            bool exists = drain ? (qNum + 8 < total) : (qNum < total);
            int stepDot = drain ? (qNum + 8) : qNum;
            bool hasRatchet = (rwps && stepDot < rcount && rwps[stepDot].rgate_on);

            if (!drain) {
                if (qNum < total) {
                    if (qNum == local) {
                        SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
                    } else if (qNum < local) {
                        SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
                    } else {
                        SDL_SetRenderDrawColor(ren, 38, 38, 52, 255);
                    }
                    SDL_RenderFillRect(ren, &r);
                } else {
                    SDL_SetRenderDrawColor(ren, 30, 30, 42, 255);
                    SDL_RenderDrawRect(ren, &r);
                }
            } else {
                if (qNum == local) {
                    SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
                    SDL_RenderFillRect(ren, &r);
                } else if (qNum > local) {
                    SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
                    SDL_RenderFillRect(ren, &r);
                } else {
                    SDL_SetRenderDrawColor(ren, exists ? 58 : 30, exists ? 58 : 30, exists ? 76 : 42, 255);
                    SDL_RenderDrawRect(ren, &r);
                }
            }

            if (hasRatchet) {
                SDL_Rect dot = { qx + 2, qy + 2, 4, 4 };
                SDL_SetRenderDrawColor(ren, 160, 255, 50, 255);
                SDL_RenderFillRect(ren, &dot);
            }
        }
    }
}

/* ---------------- MAIN LOOP ---------------- */
int main(int argc, char **argv) {
    (void)argc; (void)argv;
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMECONTROLLER) < 0) {
        fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }

    init_machine();

    SDL_Window *win = SDL_CreateWindow("ARCA_BOX v8.2",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        SCREEN_W, SCREEN_H, SDL_WINDOW_SHOWN);
    SDL_Renderer *ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);

    SDL_GameController *pad = NULL;
    for (int i = 0; i < SDL_NumJoysticks(); i++) {
        if (SDL_IsGameController(i)) {
            pad = SDL_GameControllerOpen(i);
            break;
        }
    }

    SDL_AudioSpec want = {0}, have = {0};
    want.freq = SAMPLE_RATE;
    want.format = AUDIO_F32SYS;
    want.channels = 2;
    want.samples = 512;
    want.callback = audio_callback;

    SDL_AudioDeviceID dev = SDL_OpenAudioDevice(NULL, 0, &want, &have, 0);
    if (!dev) {
        fprintf(stderr, "SDL_OpenAudioDevice failed: %s\n", SDL_GetError());
        return 1;
    }
    SDL_PauseAudioDevice(dev, 0);

    bool running = true;
    bool prev_btn[SDL_CONTROLLER_BUTTON_MAX] = {0};
    uint32_t last_ticks = SDL_GetTicks();

    while (running) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT) running = false;
            if (ev.type == SDL_KEYDOWN && ev.key.keysym.sym == SDLK_ESCAPE) running = false;
            if (ev.type == SDL_CONTROLLERDEVICEADDED && !pad) {
                pad = SDL_GameControllerOpen(ev.cdevice.which);
            }
            if (ev.type == SDL_CONTROLLERDEVICEREMOVED && pad) {
                if (ev.cdevice.which == SDL_JoystickInstanceID(SDL_GameControllerGetJoystick(pad))) {
                    SDL_GameControllerClose(pad);
                    pad = NULL;
                }
            }
        }

        uint32_t now = SDL_GetTicks();
        float dt = fminf(0.05f, (now - last_ticks) / 1000.0f);
        last_ticks = now;

        float raw_lx = 0.0f, raw_ly = 0.0f, raw_rx = 0.0f, raw_ry = 0.0f;

        SDL_LockAudioDevice(dev);

        if (pad) {
            bool cur_btn[SDL_CONTROLLER_BUTTON_MAX];
            for (int b = 0; b < SDL_CONTROLLER_BUTTON_MAX; b++) {
                cur_btn[b] = SDL_GameControllerGetButton(pad, (SDL_GameControllerButton)b) != 0;
            }
            #define DOWN(b) (cur_btn[b])
            #define JP(b)   (cur_btn[b] && !prev_btn[b])
            #define JR(b)   (!cur_btn[b] && prev_btn[b])

            // Start + Select = Quit on R36S
            if (DOWN(SDL_CONTROLLER_BUTTON_START) && DOWN(SDL_CONTROLLER_BUTTON_BACK)) {
                running = false;
            }

            raw_lx = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_LEFTX)  / 32767.0f;
            raw_ly = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_LEFTY)  / 32767.0f;
            raw_rx = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_RIGHTX) / 32767.0f;
            raw_ry = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_RIGHTY) / 32767.0f;
            m.raw_lx = raw_lx; m.raw_ly = raw_ly;
            m.raw_rx = raw_rx; m.raw_ry = raw_ry;

            bool l2_now = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_TRIGGERLEFT)  > 12000;
            bool r2_now = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_TRIGGERRIGHT) > 12000;
            if (l2_now && !m.l2_down) m.active = (m.active - 1 + NUM_TABS) % NUM_TABS;
            if (r2_now && !m.r2_down) m.active = (m.active + 1) % NUM_TABS;
            m.l2_down = l2_now;
            m.r2_down = r2_now;

            m.comb_hold  = DOWN(SDL_CONTROLLER_BUTTON_LEFTSHOULDER);
            m.rgate_hold = DOWN(SDL_CONTROLLER_BUTTON_RIGHTSHOULDER);

            // Select = Tap Tempo
            if (JP(SDL_CONTROLLER_BUTTON_BACK)) {
                uint32_t gap = now - m.last_tap;
                if (gap > 200 && gap < 2000) {
                    m.bpm = clampf(roundf(60000.0f / (float)gap), 40.0f, 240.0f);
                    m.metro_clicks = 8;
                }
                m.last_tap = now;
            }

            if (m.active == 4) {
                // MASTER PERFORM TAB
                if (JP(SDL_CONTROLLER_BUTTON_A)) m.comb_hold ? toggle_solo(0) : (m.layers[0].muted = !m.layers[0].muted);
                if (JP(SDL_CONTROLLER_BUTTON_B)) m.comb_hold ? toggle_solo(1) : (m.layers[1].muted = !m.layers[1].muted);
                if (JP(SDL_CONTROLLER_BUTTON_X)) m.comb_hold ? toggle_solo(2) : (m.layers[2].muted = !m.layers[2].muted);
                if (JP(SDL_CONTROLLER_BUTTON_Y)) m.comb_hold ? toggle_solo(3) : (m.layers[3].muted = !m.layers[3].muted);
                if (JP(SDL_CONTROLLER_BUTTON_DPAD_UP))    m.bpm = fminf(240.0f, m.bpm + 1.0f);
                if (JP(SDL_CONTROLLER_BUTTON_DPAD_DOWN))  m.bpm = fmaxf(40.0f,  m.bpm - 1.0f);
                if (JP(SDL_CONTROLLER_BUTTON_DPAD_RIGHT)) m.fx_mode = (m.fx_mode + 1) % 4;
                if (JP(SDL_CONTROLLER_BUTTON_DPAD_LEFT))  m.fx_mode = (m.fx_mode + 3) % 4;

                m.dj_x = raw_lx;
                m.dj_y = raw_ly;
                m.repeat_active = (hypotf(raw_rx, raw_ry) > 0.20f) || m.rgate_hold;
                m.rep_x = raw_rx;
                m.rep_y = raw_ry;
            } else {
                // SYNTH TABS (0..3)
                m.dj_x = 0.0f; m.dj_y = 0.0f;
                m.repeat_active = false;
                Layer *cur = &m.layers[m.active];

                // L3
                if (JP(SDL_CONTROLLER_BUTTON_LEFTSTICK)) { m.l3_down_at = now; m.l3_cleared = false; }
                if (DOWN(SDL_CONTROLLER_BUTTON_LEFTSTICK) && !m.l3_cleared && (now - m.l3_down_at > 500)) {
                    cur->l_count = 0; cur->l_idx = 0; m.l3_cleared = true;
                }
                if (JR(SDL_CONTROLLER_BUTTON_LEFTSTICK) && !m.l3_cleared && cur->l_count < MAX_WPS) {
                    if (cur->l_count == 0) m.metro_clicks = 8;
                    cur->l_wps[cur->l_count].x = raw_lx;
                    cur->l_wps[cur->l_count].y = raw_ly;
                    cur->l_idx = cur->l_count;
                    cur->l_count++;
                }

                // R3 (Non-blocking live R1 stamp)
                if (JP(SDL_CONTROLLER_BUTTON_RIGHTSTICK)) { m.r3_down_at = now; m.r3_cleared = false; }
                if (DOWN(SDL_CONTROLLER_BUTTON_RIGHTSTICK) && !m.r3_cleared && (now - m.r3_down_at > 500)) {
                    cur->r_count = 0; cur->r_idx = 0; m.r3_cleared = true;
                }
                if (JR(SDL_CONTROLLER_BUTTON_RIGHTSTICK) && !m.r3_cleared) {
                    if (m.rgate_hold) {
                        if (cur->r_count > 0) {
                            RWaypoint *wp = &cur->r_wps[cur->r_idx];
                            wp->rgate_on = true;
                            wp->rg_x = raw_rx;
                            wp->rg_y = raw_ry;
                        } else {
                            m.metro_clicks = 8;
                            cur->r_wps[0] = (RWaypoint){ cur->scale_idx, true, raw_rx, raw_ry };
                            cur->r_count = 1; cur->r_idx = 0;
                        }
                    } else if (cur->r_count < MAX_WPS) {
                        if (cur->r_count == 0) m.metro_clicks = 8;
                        int sl = (hypotf(raw_rx, raw_ry) > 0.25f) ? angle_to_slice8(raw_rx, raw_ry) : cur->scale_idx;
                        cur->r_wps[cur->r_count] = (RWaypoint){ sl, false, cur->rgate_x, cur->rgate_y };
                        cur->r_idx = cur->r_count;
                        cur->r_count++;
                    }
                }

                if (JP(SDL_CONTROLLER_BUTTON_A)) cur->div_idx = (cur->div_idx + 1) % 4;
                if (JP(SDL_CONTROLLER_BUTTON_B)) cur->wavefold_on = !cur->wavefold_on;
                if (JP(SDL_CONTROLLER_BUTTON_X)) cur->muted = !cur->muted;
                if (JP(SDL_CONTROLLER_BUTTON_Y)) m.fx_mode = (m.fx_mode + 1) % 4;
                if (JP(SDL_CONTROLLER_BUTTON_DPAD_UP))    if (cur->base_midi < 84) cur->base_midi++;
                if (JP(SDL_CONTROLLER_BUTTON_DPAD_DOWN))  if (cur->base_midi > 24) cur->base_midi--;
                if (JP(SDL_CONTROLLER_BUTTON_DPAD_RIGHT)) cur->ratio_idx = (cur->ratio_idx + 1) % 10;
                if (JP(SDL_CONTROLLER_BUTTON_DPAD_LEFT))  cur->ratio_idx = (cur->ratio_idx + 9) % 10;
            }

            memcpy(prev_btn, cur_btn, sizeof(prev_btn));
            #undef DOWN
            #undef JP
            #undef JR
        }

        // Advance all 4 layers locked to Master Clock
        for (int l = 0; l < NUM_LAYERS; l++) {
            Layer *s = &m.layers[l];
            bool isAct = (l == m.active);
            int step = (int)floor(m.beat_pos / (double)DIV_BEATS[s->div_idx]);
            bool stepped = (step != s->last_step);
            if (stepped) s->last_step = step;

            // Left Stick
            s->l_audition = isAct && hypotf(raw_lx, raw_ly) > 0.20f;
            if (s->l_audition) {
                s->lx = raw_lx; s->ly = raw_ly;
                s->lvx = 0.0f; s->lvy = 0.0f;
            } else if (s->l_count > 0) {
                if (stepped && s->l_count >= 2) s->l_idx = (s->l_idx + 1) % s->l_count;
                LWaypoint t = s->l_wps[s->l_idx];
                s->lvx += ((t.x - s->lx) * 180.0f - s->lvx * 10.5f) * dt;
                s->lvy += ((t.y - s->ly) * 180.0f - s->lvy * 10.5f) * dt;
                s->lx = clampf(s->lx + s->lvx * dt, -1.25f, 1.25f);
                s->ly = clampf(s->ly + s->lvy * dt, -1.25f, 1.25f);
            } else if (isAct) {
                s->lx = raw_lx; s->ly = raw_ly;
            }

            // Right Stick (non-blocking during R1/L1)
            s->r_audition = isAct && !m.rgate_hold && !m.comb_hold && hypotf(raw_rx, raw_ry) > 0.25f;
            if (s->r_count > 0 && !s->r_audition) {
                if (stepped && s->r_count >= 2) s->r_idx = (s->r_idx + 1) % s->r_count;
                RWaypoint wp = s->r_wps[s->r_idx];
                s->scale_idx = wp.note;
                if (isAct && m.rgate_hold) {
                    s->rgate_x = raw_rx; s->rgate_y = raw_ry;
                    s->rgate_active = true;
                } else {
                    s->rgate_active = wp.rgate_on;
                    if (wp.rgate_on) {
                        s->rgate_x = wp.rg_x;
                        s->rgate_y = wp.rg_y;
                    }
                }
                if (isAct && m.comb_hold) {
                    s->comb_x = raw_rx; s->comb_y = raw_ry;
                }
            } else if (isAct && m.rgate_hold) {
                s->rgate_x = raw_rx; s->rgate_y = raw_ry;
                s->rgate_active = true;
            } else if (isAct && m.comb_hold) {
                s->comb_x = raw_rx; s->comb_y = raw_ry;
                s->rgate_active = false;
            } else if (s->r_audition) {
                s->rgate_active = false;
                s->scale_idx = angle_to_slice8(raw_rx, raw_ry);
            } else {
                s->rgate_active = false;
            }

            if (s->type < 2) {
                float target_semi = (float)SCALE_SEMITONES[s->scale_idx];
                s->pitch_vel += ((target_semi - s->pitch_semi) * 260.0f - s->pitch_vel * 13.0f) * dt;
                s->pitch_semi += s->pitch_vel * dt;
            }
        }

        SDL_UnlockAudioDevice(dev);

        /* ---------------- RENDER (640x480) ---------------- */
        SDL_Color col = TAB_COLORS[m.active];
        SDL_SetRenderDrawColor(ren, 10, 10, 14, 255);
        SDL_RenderClear(ren);

        // Master Beat Pulse
        bool beatFlash = fmod(m.beat_pos, 1.0) < 0.15;
        if (beatFlash) {
            if (m.metro_clicks > 0) SDL_SetRenderDrawColor(ren, 255, 60, 110, 255);
            else SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
        } else {
            SDL_SetRenderDrawColor(ren, 42, 42, 56, 255);
        }
        SDL_Rect bp = { 16, 16, 10, 10 };
        SDL_RenderFillRect(ren, &bp);

        // 5 Tab Slots
        for (int i = 0; i < NUM_TABS; i++) {
            int x = 38 + i * 74;
            SDL_Rect box = { x, 12, 66, 18 };
            if (i < NUM_LAYERS) {
                Layer *lyr = &m.layers[i];
                bool hasLoop = (lyr->l_count > 0 || lyr->r_count > 0);
                if (lyr->muted) {
                    SDL_Rect mb = { x + 2, 14, 62, 14 };
                    SDL_SetRenderDrawColor(ren, 68, 34, 42, 255);
                    SDL_RenderFillRect(ren, &mb);
                } else if (hasLoop) {
                    SDL_Rect lb = { x + 2, 26, 62, 2 };
                    SDL_SetRenderDrawColor(ren, TAB_COLORS[i].r, TAB_COLORS[i].g, TAB_COLORS[i].b, 255);
                    SDL_RenderFillRect(ren, &lb);
                }
            }
            if (i == m.active) SDL_SetRenderDrawColor(ren, TAB_COLORS[i].r, TAB_COLORS[i].g, TAB_COLORS[i].b, 255);
            else SDL_SetRenderDrawColor(ren, 42, 42, 56, 255);
            SDL_RenderDrawRect(ren, &box);

            if (i == m.active) SDL_SetRenderDrawColor(ren, TAB_COLORS[i].r, TAB_COLORS[i].g, TAB_COLORS[i].b, 255);
            else SDL_SetRenderDrawColor(ren, 102, 102, 122, 255);
            draw_text(ren, x + 33, 21, TAB_NAMES[i], 1, true);
        }

        // Oscilloscope
        SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
        for (int x = 1; x < SCREEN_W; x++) {
            int y0 = (SCREEN_H / 2) + (int)(m.scope[x - 1] * 200.0f);
            int y1 = (SCREEN_H / 2) + (int)(m.scope[x] * 200.0f);
            SDL_RenderDrawLine(ren, x - 1, y0, x, y1);
        }

        char hud1[64], hud2[64];

        if (m.active == 4) {
            // MASTER PERFORM VIEW
            int masterBeat16 = ((int)floor(m.beat_pos)) % 16;
            draw_fill_drain_squares(ren, 576, 12, 16, masterBeat16, col, NULL, 0);
            if (masterBeat16 == 0 && beatFlash) {
                SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
                draw_text(ren, 564, 21, "1", 1, true);
            }

            SDL_SetRenderDrawColor(ren, 38, 38, 52, 255);
            SDL_Rect boxL = { 50, 130, 220, 220 };
            SDL_Rect boxR = { 370, 130, 220, 220 };
            SDL_RenderDrawRect(ren, &boxL);
            SDL_RenderDrawRect(ren, &boxR);

            SDL_SetRenderDrawColor(ren, 120, 120, 140, 255);
            draw_text(ren, 160, 118, "DJ FILTER + DRIVE", 1, true);
            draw_text(ren, 480, 118, "BEAT REPEAT / SPEED", 1, true);

            if (fabsf(m.dj_x) > 0.08f || m.dj_y < -0.08f) SDL_SetRenderDrawColor(ren, 200, 120, 255, 255);
            else SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
            SDL_Rect retL = { 160 + (int)(m.dj_x * 100.0f) - 6, 240 + (int)(m.dj_y * 100.0f) - 6, 12, 12 };
            SDL_RenderFillRect(ren, &retL);

            if (m.repeat_active) SDL_SetRenderDrawColor(ren, 255, 140, 50, 255);
            else SDL_SetRenderDrawColor(ren, 85, 85, 104, 255);
            SDL_Rect retR = { 480 + (int)(m.rep_x * 100.0f) - 6, 240 + (int)(m.rep_y * 100.0f) - 6, 12, 12 };
            SDL_RenderFillRect(ren, &retR);

            const char *padLbl[4] = { "A:SUB", "B:LEAD", "X:PERC", "Y:NOISE" };
            for (int i = 0; i < 4; i++) {
                int px = 95 + i * 118;
                bool muted = m.layers[i].muted;
                SDL_Rect pb = { px, 392, 96, 34 };
                SDL_SetRenderDrawColor(ren, muted ? 42 : 20, muted ? 20 : 20, muted ? 26 : 30, 255);
                SDL_RenderFillRect(ren, &pb);
                if (muted) SDL_SetRenderDrawColor(ren, 68, 34, 42, 255);
                else SDL_SetRenderDrawColor(ren, TAB_COLORS[i].r, TAB_COLORS[i].g, TAB_COLORS[i].b, 255);
                SDL_RenderDrawRect(ren, &pb);
                draw_text(ren, px + 48, 409, padLbl[i], 1, true);
            }

            snprintf(hud1, sizeof(hud1), "MASTER   %d BPM (B%d/16)   FX:%s", (int)m.bpm, masterBeat16 + 1, FX_NAMES[m.fx_mode]);
            snprintf(hud2, sizeof(hud2), "%s   %s", m.comb_hold ? "L1:SOLO MODE" : "A/B/X/Y:MUTE", m.repeat_active ? "STUTTER ON" : "READY");
        } else {
            // SYNTH LAYER VIEW
            Layer *cur = &m.layers[m.active];

            int maxLen = cur->l_count > cur->r_count ? cur->l_count : cur->r_count;
            int actStep = (cur->r_count >= cur->l_count) ? cur->r_idx : cur->l_idx;
            if (maxLen > 0) {
                draw_fill_drain_squares(ren, 576, 12, maxLen, actStep, col, cur->r_wps, cur->r_count);
            }

            // Left Stick Constellation
            if (cur->l_count > 0) {
                SDL_SetRenderDrawColor(ren, 58, 58, 82, 255);
                for (int i = 1; i < cur->l_count; i++) {
                    SDL_RenderDrawLine(ren,
                        160 + (int)(cur->l_wps[i - 1].x * 120.0f), 240 + (int)(cur->l_wps[i - 1].y * 120.0f),
                        160 + (int)(cur->l_wps[i].x * 120.0f),     240 + (int)(cur->l_wps[i].y * 120.0f));
                }
                if (cur->l_count > 2) {
                    SDL_RenderDrawLine(ren,
                        160 + (int)(cur->l_wps[cur->l_count - 1].x * 120.0f), 240 + (int)(cur->l_wps[cur->l_count - 1].y * 120.0f),
                        160 + (int)(cur->l_wps[0].x * 120.0f),                240 + (int)(cur->l_wps[0].y * 120.0f));
                }
                for (int i = 0; i < cur->l_count; i++) {
                    if (i == cur->l_idx && !cur->l_audition) SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
                    else SDL_SetRenderDrawColor(ren, 102, 102, 128, 255);
                    SDL_Rect nd = { 160 + (int)(cur->l_wps[i].x * 120.0f) - 3, 240 + (int)(cur->l_wps[i].y * 120.0f) - 3, 6, 6 };
                    SDL_RenderFillRect(ren, &nd);
                }
            }

            // Right Stick 8-Slice Wheel
            if (!m.rgate_hold && !m.comb_hold) {
                if (cur->rgate_active) SDL_SetRenderDrawColor(ren, 160, 255, 50, 255);
                else SDL_SetRenderDrawColor(ren, 34, 34, 48, 255);
                draw_circle(ren, 480, 240, 95);

                for (int i = 0; i < 8; i++) {
                    float a = (i * TWO_PI / 8.0f) - (float)(M_PI * 0.5);
                    int lx = 480 + (int)(cosf(a) * 118.0f);
                    int ly = 240 + (int)(sinf(a) * 118.0f);
                    char lbl[12];
                    if (cur->type < 2) {
                        snprintf(lbl, sizeof(lbl), "%s%s", NOTE_NAMES[(cur->base_midi + SCALE_SEMITONES[i]) % 12], (i == 7 ? "+" : ""));
                    } else if (cur->type == 2) {
                        snprintf(lbl, sizeof(lbl), "%s", PERC_NAMES[i]);
                    } else {
                        snprintf(lbl, sizeof(lbl), "%s", NOISE_NAMES[i]);
                    }
                    if (i == cur->scale_idx) {
                        if (cur->rgate_active) SDL_SetRenderDrawColor(ren, 160, 255, 50, 255);
                        else SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
                    } else {
                        SDL_SetRenderDrawColor(ren, 85, 85, 104, 255);
                    }
                    draw_text(ren, lx, ly, lbl, 1, true);
                }
                if (cur->rgate_active) {
                    SDL_SetRenderDrawColor(ren, 160, 255, 50, 255);
                    draw_text(ren, 480, 380, cur->type == 2 ? "RATCHET ACTIVE" : "GATE ACTIVE", 1, true);
                }
            }

            // Reticles
            if (cur->l_count > 0 && !cur->l_audition) SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
            else SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
            SDL_Rect retL = { 160 + (int)(cur->lx * 120.0f) - 6, 240 + (int)(cur->ly * 120.0f) - 6, 12, 12 };
            SDL_RenderFillRect(ren, &retL);

            if (m.rgate_hold || cur->rgate_active) SDL_SetRenderDrawColor(ren, 160, 255, 50, 255);
            else if (m.comb_hold) SDL_SetRenderDrawColor(ren, 255, 50, 200, 255);
            else SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
            SDL_Rect retR = { 480 + (int)(m.raw_rx * 120.0f) - 6, 240 + (int)(m.raw_ry * 120.0f) - 6, 12, 12 };
            SDL_RenderFillRect(ren, &retR);

            char tag[16];
            if (cur->muted) snprintf(tag, sizeof(tag), "MUTED");
            else if (cur->type < 2) midi_to_name(cur->base_midi, tag, sizeof(tag));
            else if (cur->type == 2) snprintf(tag, sizeof(tag), "%s", PERC_NAMES[cur->scale_idx]);
            else snprintf(tag, sizeof(tag), "%s", NOISE_NAMES[cur->scale_idx]);

            snprintf(hud1, sizeof(hud1), "%s (%s)   %d BPM %s   FX:%s",
                TAB_NAMES[m.active], tag, (int)m.bpm, DIV_NAMES[cur->div_idx], FX_NAMES[m.fx_mode]);
            snprintf(hud2, sizeof(hud2), "L:%d/%d   R:%d/%d   FM:%s   %s",
                cur->l_count ? cur->l_idx + 1 : 0, cur->l_count,
                cur->r_count ? cur->r_idx + 1 : 0, cur->r_count,
                FM_LABELS[cur->ratio_idx], cur->wavefold_on ? "FOLD" : "SOFT");
        }

        // Bottom HUD Bar
        SDL_SetRenderDrawColor(ren, 30, 30, 42, 255);
        SDL_RenderDrawLine(ren, 0, 444, SCREEN_W, 444);
        SDL_SetRenderDrawColor(ren, 210, 210, 224, 255);
        draw_text(ren, 16, 452, hud1, 1, false);
        SDL_SetRenderDrawColor(ren, 130, 130, 150, 255);
        draw_text(ren, 16, 466, hud2, 1, false);

        SDL_RenderPresent(ren);
    }

    SDL_CloseAudioDevice(dev);
    if (pad) SDL_GameControllerClose(pad);
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}
