// Compile on R36S / ARM64 Linux:
// gcc arca_box.c -o arca_box -O3 -lSDL2 -lm

#include <SDL2/SDL.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#define SAMPLE_RATE 48000
#define COMB_MAX    2400
#define STUTTER_LEN 48000
#define DELAY_MAX   96000
#define SCREEN_W    640
#define SCREEN_H    480
#define TWO_PI      6.28318530717958647692f
#define PI_F        3.14159265358979323846f
#define MAX_WPS     16
#define NUM_LAYERS  4
#define NUM_TABS    5
#define VOC_BANDS   8

static const char *NOTE_NAMES[12] = {"C","C#","D","D#","E","F","F#","G","G#","A","A#","B"};
static const int SCALE_SEMITONES[8] = {0, 2, 3, 5, 7, 8, 10, 12};

static const char *PERC_NAMES[8]  = {"KICK","RIM","SNARE","CLANG","HAT","ZAP","TOM","REST"};
static const char *NOISE_NAMES[8] = {"RUMBLE","STEAM","GRIT","METAL","AIR","SIZZLE","WHISTLE","REST"};

typedef struct { float hz, q; int crush; } NoisePreset;
static const NoisePreset NOISE_PRESETS[8] = {
  {120.f,  0.45f, 1},  {480.f,  0.75f, 1},  {950.f,  0.55f, 14}, {1900.f, 0.24f, 22},
  {3200.f, 0.80f, 1},  {7400.f, 0.40f, 3},  {1400.f, 0.14f, 1},  {440.f,  0.50f, 1}
};

static const float FM_RATIOS[10] = {1.5f, 1.25f, 1.2f, 0.5f, 2.0f, 1.414f, 2.73f, 3.1415f, 4.19f, 7.31f};
static const char *FM_LABELS[10] = {"1.5","1.25","1.2","0.5","2.0","1.414","2.73","3.14","4.19","7.31"};
static const float DIV_BEATS[4]  = {2.0f, 1.0f, 0.5f, 0.25f};
static const char *DIV_NAMES[4]  = {"1/2","1/4","1/8","1/16"};
static const char *FX_NAMES[4]   = {"OFF","PING-PONG","VOC SHIFT","VOC INV"};

static const char *TAB_NAMES[5]  = {"FM SUB","FM LEAD","PERC","NOISE","MASTER"};
static const SDL_Color TAB_COLS[5] = {
  {80, 255, 140, 255}, {60, 220, 255, 255}, {255, 220, 50, 255},
  {255, 60, 110, 255}, {200, 120, 255, 255}
};
static const int DEFAULT_MIDI[4] = {33, 45, 38, 69};
static const int DEFAULT_DIVS[4] = {0, 1, 2, 2};
static const float VOC_FREQS[VOC_BANDS] = {120.f, 220.f, 380.f, 650.f, 1100.f, 1900.f, 3300.f, 5800.f};

typedef struct { float x, y; } Vec2;
typedef struct { int note; bool rgate_on; float rg_x, rg_y; } RWp;
typedef struct { bool active; float x, y; } MasterRWp;

typedef struct {
  int type;
  float lx, ly, lvx, lvy, prev_lx, prev_ly;
  bool l_audition, r_audition;

  float pitch_semi, pitch_vel;
  int scale_idx;

  Vec2 l_wps[MAX_WPS]; int l_len, l_idx;
  RWp  r_wps[MAX_WPS]; int r_len, r_idx;
  int last_step;

  float comb_x, comb_y;
  float rgate_x, rgate_y;
  bool rgate_active;
  float rgate_phase;

  int base_midi, ratio_idx, div_idx;
  bool wavefold_on, muted;

  float car_phase, mod_phase, car_phase_r, mod_phase_r;
  float whip_env, gate_env;
  float comb_buf[COMB_MAX]; int comb_idx;

  float lead_env; int lead_last_step;
  float lead_lp_l, lead_lp_r;

  float perc_env, perc_p_env; int perc_last_step;
  float perc_hp_prev;

  float noise_env; int noise_last_step;
  float svf_low, svf_band, sh_val; int sh_cnt;

  // Per-block cached DSP params
  float _base_freq, _pitch_mult, _fm_index, _fm_ratio, _lead_lp_a;
  int _comb_delay; float _comb_fb, _rgate_hz, _rgate_duty;
  float _perc_pitch_scale, _perc_decay_scale;
  float _svf_f, _svf_q, _noise_decay; int _sh_period; bool _noise_wash;
  int _base_open;
} Layer;

typedef struct {
  Layer layers[NUM_LAYERS];
  int active;
  float bpm;
  double beat_pos;
  int last_beat_int;
  Uint32 last_tap;

  int metro_clicks;
  float metro_env, metro_phase, metro_freq;

  float raw_lx, raw_ly, raw_rx, raw_ry;
  bool comb_hold, rgate_hold, start_hold, select_hold;
  Uint32 clear_flash_until;
  bool l2_down, r2_down;

  Uint32 l3_down_at, r3_down_at;
  bool l3_cleared, r3_cleared;

  // Persistent Master Tab loops
  float dj_x, dj_y, dj_vx, dj_vy;
  Vec2 master_l_wps[MAX_WPS]; int master_l_len, master_l_idx; bool master_l_audition;
  MasterRWp master_r_wps[MAX_WPS]; int master_r_len, master_r_idx; bool master_r_audition;
  int master_last_step;

  float dj_low_l, dj_band_l, dj_low_r, dj_band_r, dj_low_sub, dj_band_sub;
  bool repeat_active;
  float rep_x, rep_y;
  float stutter_buf_l[STUTTER_LEN];
  float stutter_buf_r[STUTTER_LEN];
  float stutter_buf_sub[STUTTER_LEN];
  int stutter_write;
  double stutter_read;

  int fx_mode;
  float delay_buf_l[DELAY_MAX];
  float delay_buf_r[DELAY_MAX];
  int delay_idx;

  float voc_low[VOC_BANDS], voc_band[VOC_BANDS], voc_env[VOC_BANDS], voc_f[VOC_BANDS];
  float scope[SCREEN_W];
  int scope_idx;

  uint32_t rng_state;
} State;

static State m;

static inline float fast_rand(void) {
  m.rng_state = m.rng_state * 1664525u + 1013904223u;
  return ((float)(m.rng_state >> 8) / 8388608.0f) - 1.0f;
}

static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static inline float midi_to_freq(int midi) {
  return 440.0f * powf(2.0f, (midi - 69) / 12.0f);
}

static void midi_to_name(int midi, char *out) {
  int n = ((midi % 12) + 12) % 12;
  int oct = (midi / 12) - 1;
  snprintf(out, 8, "%s%d", NOTE_NAMES[n], oct);
}

static int angle_to_slice8(float rx, float ry) {
  float angle = atan2f(ry, rx) + PI_F * 0.5f;
  if (angle < 0.0f) angle += TWO_PI;
  return (int)(fmodf(angle + PI_F / 8.0f, TWO_PI) / (TWO_PI / 8.0f)) & 7;
}

static void init_layer(Layer *s, int i) {
  memset(s, 0, sizeof(*s));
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

static void clear_all_jam(Uint32 now) {
  for (int i = 0; i < NUM_LAYERS; i++) init_layer(&m.layers[i], i);
  m.master_l_len = 0; m.master_l_idx = 0;
  m.master_r_len = 0; m.master_r_idx = 0;
  m.dj_x = 0; m.dj_y = 0; m.dj_vx = 0; m.dj_vy = 0;
  m.repeat_active = false; m.rep_x = 0; m.rep_y = 0;
  m.fx_mode = 0;
  memset(m.delay_buf_l, 0, sizeof(m.delay_buf_l));
  memset(m.delay_buf_r, 0, sizeof(m.delay_buf_r));
  m.clear_flash_until = now + 1100;
}

static void toggle_solo(int target) {
  bool already_solo = true;
  for (int i = 0; i < NUM_LAYERS; i++) {
    if (i == target ? m.layers[i].muted : !m.layers[i].muted) {
      already_solo = false;
      break;
    }
  }
  for (int i = 0; i < NUM_LAYERS; i++) {
    m.layers[i].muted = already_solo ? false : (i != target);
  }
}

static void audio_callback(void *userdata, Uint8 *stream, int len) {
  (void)userdata;
  float *out = (float *)stream;
  int samples = len / (int)(sizeof(float) * 2);
  const float sr = (float)SAMPLE_RATE;
  const float voc_q = 0.25f;
  const double beat_inc = (m.bpm / 60.0) / (double)SAMPLE_RATE;
  int pp_delay = (int)((60.0f / m.bpm) * 0.75f * sr);
  if (pp_delay < 1000) pp_delay = 1000;
  if (pp_delay >= DELAY_MAX) pp_delay = DELAY_MAX - 1;

  for (int l = 0; l < NUM_LAYERS; l++) {
    Layer *s = &m.layers[l];
    float vel = hypotf(s->lx - s->prev_lx, s->ly - s->prev_ly);
    if (vel > 0.18f && s->type == 0) s->whip_env = 1.0f;
    s->prev_lx = s->lx; s->prev_ly = s->ly;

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
    s->_svf_f = fminf(0.90f, 2.0f * sinf(PI_F * cutoff_hz / (sr * 2.0f)));
    s->_svf_q = clampf(np.q, 0.14f, 0.92f);
    s->_sh_period = (int)(np.crush * (1.2f - norm_x * 0.7f));
    if (s->_sh_period < 1) s->_sh_period = 1;
    s->_noise_wash = (s->ly < -0.65f);
    s->_noise_decay = 0.9920f + norm_y_up * 0.0077f;

    bool has_loop = (s->l_len > 0 || s->r_len > 0);
    bool is_touched = (l == m.active) && (hypotf(s->lx, s->ly) > 0.15f || hypotf(m.raw_rx, m.raw_ry) > 0.15f);
    s->_base_open = (!s->muted && (has_loop || is_touched)) ? 1 : 0;
  }

  float dj_abs = fabsf(m.dj_x);
  float dj_f = 0.5f;
  if (m.dj_x < -0.08f) {
    float t = fminf(1.0f, (-m.dj_x - 0.08f) / 0.92f);
    float hz = 12000.0f * powf(140.0f / 12000.0f, t);
    dj_f = fminf(0.88f, 2.0f * sinf(PI_F * hz / (sr * 2.0f)));
  } else if (m.dj_x > 0.08f) {
    float t = fminf(1.0f, (m.dj_x - 0.08f) / 0.92f);
    float hz = 60.0f * powf(5500.0f / 60.0f, t);
    dj_f = fminf(0.88f, 2.0f * sinf(PI_F * hz / (sr * 2.0f)));
  }
  float dj_drive = 1.0f + fmaxf(0.0f, -m.dj_y - 0.08f) * 3.8f;
  int grain_size = (int)(384.0f + ((m.rep_x + 1.0f) * 0.5f) * 14000.0f);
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

    float subMono = 0.0f, mixL = 0.0f, mixR = 0.0f;

    for (int l = 0; l < NUM_LAYERS; l++) {
      Layer *s = &m.layers[l];
      int target_open = s->_base_open;

      // LAYER 3: PERCUSSIVE KIT (0.95 gain boost)
      if (s->type == 2) {
        bool is_rest = (s->scale_idx == 7);
        int p_step = (int)floor(m.beat_pos / DIV_BEATS[s->div_idx]);
        bool fire = false;
        if (p_step != s->perc_last_step) {
          s->perc_last_step = p_step;
          if (target_open && !is_rest) fire = true;
        }
        if (s->rgate_active && target_open && !is_rest) {
          s->rgate_phase += s->_rgate_hz / sr;
          if (s->rgate_phase >= 1.0f) { s->rgate_phase -= 1.0f; fire = true; }
        } else {
          s->rgate_phase = 0.0f;
        }
        if (fire) { s->perc_env = 1.0f; s->perc_p_env = 1.0f; s->car_phase = 0; s->mod_phase = 0; }
        if (s->perc_env < 0.0005f) continue;

        int kit = s->scale_idx;
        float ps = s->_perc_pitch_scale;
        float base_dec = 0.9980f, p_dec = 0.995f, sig = 0.0f;

        if (kit == 0) {
          base_dec = 0.9988f; p_dec = 0.994f;
          float freq = (48.0f + s->perc_p_env * 210.0f) * ps;
          sig = tanhf(sinf(s->car_phase) * 2.8f);
          s->car_phase += (TWO_PI * freq) / sr;
        } else if (kit == 1) {
          base_dec = 0.9935f; p_dec = 0.990f;
          float freq = (720.0f + s->perc_p_env * 400.0f) * ps;
          float mod = sinf(s->mod_phase) * 2.5f;
          sig = sinf(s->car_phase + mod);
          s->car_phase += (TWO_PI * freq) / sr;
          s->mod_phase += (TWO_PI * freq * 2.73f) / sr;
        } else if (kit == 2) {
          base_dec = 0.9980f; p_dec = 0.993f;
          float freq = (185.0f + s->perc_p_env * 120.0f) * ps;
          sig = tanhf((sinf(s->car_phase) * 0.65f + fast_rand() * 0.75f) * 1.8f);
          s->car_phase += (TWO_PI * freq) / sr;
        } else if (kit == 3) {
          base_dec = 0.9986f; p_dec = 0.996f;
          float freq = (240.0f + s->perc_p_env * 90.0f) * ps;
          float mod = sinf(s->mod_phase) * (s->perc_env * 7.0f);
          sig = sinf(sinf(s->car_phase + mod) * 2.4f);
          s->car_phase += (TWO_PI * freq) / sr;
          s->mod_phase += (TWO_PI * freq * s->_fm_ratio) / sr;
        } else if (kit == 4) {
          base_dec = 0.9945f; p_dec = 0.995f;
          float raw = fast_rand();
          float hp = raw - s->perc_hp_prev;
          s->perc_hp_prev = raw;
          sig = tanhf(hp * 1.5f);
        } else if (kit == 5) {
          base_dec = 0.9978f; p_dec = 0.9955f;
          float freq = (85.0f + s->perc_p_env * 1700.0f) * ps;
          sig = sinf(sinf(s->car_phase) * (1.4f + s->perc_p_env * 2.0f));
          s->car_phase += (TWO_PI * freq) / sr;
        } else {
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

        int r_idx = s->comb_idx - s->_comb_delay;
        if (r_idx < 0) r_idx += COMB_MAX;
        float out_p = tanhf(sig * s->perc_env + s->comb_buf[r_idx] * (s->_comb_fb * 0.45f));
        if (!isfinite(out_p)) out_p = 0.0f;
        s->comb_buf[s->comb_idx] = out_p;
        s->comb_idx = (s->comb_idx + 1) % COMB_MAX;

        float panL = (kit == 4 || kit == 1) ? 0.58f : (kit == 3 ? 0.42f : 0.5f);
        mixL += out_p * 0.95f * panL;
        mixR += out_p * 0.95f * (1.0f - panL);
        continue;
      }

      if (s->rgate_active) {
        s->rgate_phase += s->_rgate_hz / sr;
        if (s->rgate_phase >= 1.0f) s->rgate_phase -= 1.0f;
        if (s->rgate_phase > s->_rgate_duty) target_open = 0;
      }

      // LAYER 4: TEXTURE NOISE
      if (s->type == 3) {
        bool is_rest = (s->scale_idx == 7);
        int n_step = (int)floor(m.beat_pos / DIV_BEATS[s->div_idx]);
        if (n_step != s->noise_last_step) {
          s->noise_last_step = n_step;
          if (target_open && !is_rest) s->noise_env = 1.0f;
        }
        if (s->_noise_wash && target_open && !is_rest) s->noise_env += (1.0f - s->noise_env) * 0.008f;
        else s->noise_env *= s->_noise_decay;
        if (is_rest || !target_open) s->noise_env *= 0.992f;
        if (s->noise_env < 0.0005f) continue;

        float raw_n = fast_rand();
        if (s->wavefold_on || NOISE_PRESETS[s->scale_idx].crush > 1) {
          if (--s->sh_cnt <= 0) { s->sh_cnt = s->_sh_period; s->sh_val = raw_n; }
          raw_n = s->sh_val;
        }
        for (int os = 0; os < 2; os++) {
          s->svf_low += s->_svf_f * s->svf_band;
          float high = raw_n - s->svf_low - s->_svf_q * s->svf_band;
          s->svf_band += s->_svf_f * high;
        }
        if (!isfinite(s->svf_low) || !isfinite(s->svf_band)) { s->svf_low = 0; s->svf_band = 0; }
        float sig = tanhf(s->svf_band * 2.2f) * s->noise_env;
        mixL += sig * 0.28f;
        mixR += sig * 0.42f;
        continue;
      }

      // LAYER 2: STEREO LEAD
      if (s->type == 1) {
        int l_step = (int)floor(m.beat_pos / DIV_BEATS[s->div_idx]);
        if (l_step != s->lead_last_step) {
          s->lead_last_step = l_step;
          if (target_open) s->lead_env = 1.0f;
        }
        if (target_open) {
          float sus = s->r_audition ? 0.75f : 0.45f;
          s->lead_env += (sus - s->lead_env) * (s->lead_env > sus ? 0.00025f : 0.003f);
        } else {
          s->lead_env *= 0.9994f;
        }
        if (s->lead_env < 0.0005f) continue;

        float freq = s->_base_freq * s->_pitch_mult;
        const float detune = 1.006f;
        float sigL = sinf(s->car_phase   + sinf(s->mod_phase)   * s->_fm_index * s->lead_env);
        float sigR = sinf(s->car_phase_r + sinf(s->mod_phase_r) * s->_fm_index * s->lead_env);

        s->car_phase   += (TWO_PI * freq) / sr;
        s->mod_phase   += (TWO_PI * freq * s->_fm_ratio) / sr;
        s->car_phase_r += (TWO_PI * freq * detune) / sr;
        s->mod_phase_r += (TWO_PI * freq * detune * s->_fm_ratio) / sr;
        if (s->car_phase   >= TWO_PI) s->car_phase   -= TWO_PI;
        if (s->mod_phase   >= TWO_PI) s->mod_phase   -= TWO_PI;
        if (s->car_phase_r >= TWO_PI) s->car_phase_r -= TWO_PI;
        if (s->mod_phase_r >= TWO_PI) s->mod_phase_r -= TWO_PI;

        if (s->wavefold_on) {
          float g = 1.2f + s->_fm_index * 0.35f;
          sigL = sinf(sigL * g); sigR = sinf(sigR * g);
        } else {
          sigL = tanhf(sigL * 1.8f); sigR = tanhf(sigR * 1.8f);
        }
        s->lead_lp_l += s->_lead_lp_a * (sigL - s->lead_lp_l);
        s->lead_lp_r += s->_lead_lp_a * (sigR - s->lead_lp_r);
        mixL += s->lead_lp_l * s->lead_env * 0.36f;
        mixR += s->lead_lp_r * s->lead_env * 0.36f;
        continue;
      }

      // LAYER 1: FM SUB (Mono Bus)
      s->gate_env += ((target_open ? 1.0f : 0.0f) - s->gate_env) * 0.006f;
      if (s->gate_env < 0.0001f && !target_open) continue;

      s->whip_env *= 0.9992f;
      float freq = s->_base_freq * s->_pitch_mult * (1.0f + s->whip_env * 3.5f);
      float sig = sinf(s->car_phase + sinf(s->mod_phase) * s->_fm_index);
      s->car_phase += (TWO_PI * freq) / sr;
      s->mod_phase += (TWO_PI * freq * s->_fm_ratio) / sr;
      if (s->car_phase >= TWO_PI) s->car_phase -= TWO_PI;
      if (s->mod_phase >= TWO_PI) s->mod_phase -= TWO_PI;

      sig = s->wavefold_on ? sinf(sig * (1.5f + s->_fm_index * 0.6f)) : tanhf(sig * 2.5f);
      int r_idx = s->comb_idx - s->_comb_delay;
      if (r_idx < 0) r_idx += COMB_MAX;
      float c_out = tanhf(sig + s->comb_buf[r_idx] * s->_comb_fb);
      if (!isfinite(c_out)) c_out = 0.0f;
      s->comb_buf[s->comb_idx] = c_out;
      s->comb_idx = (s->comb_idx + 1) % COMB_MAX;
      subMono = c_out * s->gate_env * 0.38f;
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
      m.stutter_read = (double)m.stutter_write;
    } else {
      int start_pos = (m.stutter_write - grain_size + STUTTER_LEN) % STUTTER_LEN;
      int idx = ((int)m.stutter_read) % STUTTER_LEN;
      if (idx < 0) idx += STUTTER_LEN;
      sigL = m.stutter_buf_l[idx];
      sigR = m.stutter_buf_r[idx];
      sigSub = m.stutter_buf_sub[idx];
      m.stutter_read += rep_speed;
      if (m.stutter_read >= STUTTER_LEN) m.stutter_read -= STUTTER_LEN;
      int offset = ((int)m.stutter_read - start_pos + STUTTER_LEN) % STUTTER_LEN;
      if (offset >= grain_size) m.stutter_read = (double)start_pos;
    }

    // 2) MASTER DJ FILTER + DRIVE
    sigL = tanhf(sigL * dj_drive);
    sigR = tanhf(sigR * dj_drive);
    sigSub = tanhf(sigSub * dj_drive);

    if (dj_abs > 0.08f) {
      float highL = 0, highR = 0, highSub = 0;
      for (int os = 0; os < 2; os++) {
        m.dj_low_l   += dj_f * m.dj_band_l;   highL   = sigL   - m.dj_low_l   - 0.65f * m.dj_band_l;   m.dj_band_l   += dj_f * highL;
        m.dj_low_r   += dj_f * m.dj_band_r;   highR   = sigR   - m.dj_low_r   - 0.65f * m.dj_band_r;   m.dj_band_r   += dj_f * highR;
        m.dj_low_sub += dj_f * m.dj_band_sub; highSub = sigSub - m.dj_low_sub - 0.65f * m.dj_band_sub; m.dj_band_sub += dj_f * highSub;
      }
      if (!isfinite(m.dj_low_l)   || !isfinite(m.dj_band_l))   { m.dj_low_l = 0; m.dj_band_l = 0; }
      if (!isfinite(m.dj_low_r)   || !isfinite(m.dj_band_r))   { m.dj_low_r = 0; m.dj_band_r = 0; }
      if (!isfinite(m.dj_low_sub) || !isfinite(m.dj_band_sub)) { m.dj_low_sub = 0; m.dj_band_sub = 0; }

      float blend = fminf(1.0f, (dj_abs - 0.08f) * 6.0f);
      sigL   = sigL   * (1.0f - blend) + tanhf(m.dj_x < 0 ? m.dj_low_l   : highL)   * blend;
      sigR   = sigR   * (1.0f - blend) + tanhf(m.dj_x < 0 ? m.dj_low_r   : highR)   * blend;
      sigSub = sigSub * (1.0f - blend) + tanhf(m.dj_x < 0 ? m.dj_low_sub : highSub) * blend;
    }

    // 3) MASTER STEREO FX (Sub bypasses)
    if (m.fx_mode == 1) {
      int r_idx = m.delay_idx - pp_delay;
      if (r_idx < 0) r_idx += DELAY_MAX;
      float dL = m.delay_buf_l[r_idx], dR = m.delay_buf_r[r_idx];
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
        if (!isfinite(m.voc_low[b]) || !isfinite(m.voc_band[b])) { m.voc_low[b] = 0; m.voc_band[b] = 0; }
        float ab = fabsf(m.voc_band[b]);
        m.voc_env[b] += (ab - m.voc_env[b]) * (ab > m.voc_env[b] ? 0.015f : 0.0008f);
      }
      float vL = 0.0f, vR = 0.0f;
      for (int b = 0; b < VOC_BANDS; b++) {
        int src = (m.fx_mode == 2) ? ((b + 2) % VOC_BANDS) : (VOC_BANDS - 1 - b);
        float bs = m.voc_band[b] * m.voc_env[src];
        if ((b & 1) == 0) { vL += bs * 1.25f; vR += bs * 0.45f; }
        else              { vL += bs * 0.45f; vR += bs * 1.25f; }
      }
      sigL = tanhf(vL * 2.6f);
      sigR = tanhf(vR * 2.6f);
    }

    float finalL = tanhf(sigL + sigSub) * 0.65f;
    float finalR = tanhf(sigR + sigSub) * 0.65f;

    float click = 0.0f;
    if (m.metro_env > 0.001f) {
      click = sinf(m.metro_phase) * m.metro_env * 0.25f;
      m.metro_phase += (TWO_PI * m.metro_freq) / sr;
      m.metro_env *= 0.996f;
    }

    out[i * 2]     = finalL + click;
    out[i * 2 + 1] = finalR + click;

    if ((i & 1) == 0) {
      m.scope[m.scope_idx] = (finalL + finalR) * 0.5f;
      m.scope_idx = (m.scope_idx + 1) % SCREEN_W;
    }
  }
}

// --- Minimal 5x7 uppercase bitmap font (no external TTF needed) ---
static const uint8_t FONT5X7[][5] = {
  {0x00,0x00,0x00,0x00,0x00}, // ' ' 32
  {0x00,0x00,0x5F,0x00,0x00}, // '!' 33
  {0x00,0x07,0x00,0x07,0x00}, // '"' 34
  {0x14,0x7F,0x14,0x7F,0x14}, // '#' 35
  {0x24,0x2A,0x7F,0x2A,0x12}, // '$' 36
  {0x23,0x13,0x08,0x64,0x62}, // '%' 37
  {0x36,0x49,0x55,0x22,0x50}, // '&' 38
  {0x00,0x05,0x03,0x00,0x00}, // ''' 39
  {0x00,0x1C,0x22,0x41,0x00}, // '(' 40
  {0x00,0x41,0x22,0x1C,0x00}, // ')' 41
  {0x14,0x08,0x3E,0x08,0x14}, // '*' 42
  {0x08,0x08,0x3E,0x08,0x08}, // '+' 43
  {0x00,0x50,0x30,0x00,0x00}, // ',' 44
  {0x08,0x08,0x08,0x08,0x08}, // '-' 45
  {0x00,0x60,0x60,0x00,0x00}, // '.' 46
  {0x20,0x10,0x08,0x04,0x02}, // '/' 47
  {0x3E,0x51,0x49,0x45,0x3E}, // '0' 48
  {0x00,0x42,0x7F,0x40,0x00}, // '1' 49
  {0x42,0x61,0x51,0x49,0x46}, // '2' 50
  {0x21,0x41,0x45,0x4B,0x31}, // '3' 51
  {0x18,0x14,0x12,0x7F,0x10}, // '4' 52
  {0x27,0x45,0x45,0x45,0x39}, // '5' 53
  {0x3C,0x4A,0x49,0x49,0x30}, // '6' 54
  {0x01,0x71,0x09,0x05,0x03}, // '7' 55
  {0x36,0x49,0x49,0x49,0x36}, // '8' 56
  {0x06,0x49,0x49,0x29,0x1E}, // '9' 57
  {0x00,0x36,0x36,0x00,0x00}, // ':' 58
  {0x00,0x56,0x36,0x00,0x00}, // ';' 59
  {0x08,0x14,0x22,0x41,0x00}, // '<' 60
  {0x14,0x14,0x14,0x14,0x14}, // '=' 61
  {0x00,0x41,0x22,0x14,0x08}, // '>' 62
  {0x02,0x01,0x51,0x09,0x06}, // '?' 63
  {0x32,0x49,0x79,0x41,0x3E}, // '@' 64
  {0x7E,0x11,0x11,0x11,0x7E}, // 'A' 65
  {0x7F,0x49,0x49,0x49,0x36}, // 'B' 66
  {0x3E,0x41,0x41,0x41,0x22}, // 'C' 67
  {0x7F,0x41,0x41,0x22,0x1C}, // 'D' 68
  {0x7F,0x49,0x49,0x49,0x41}, // 'E' 69
  {0x7F,0x09,0x09,0x09,0x01}, // 'F' 70
  {0x3E,0x41,0x49,0x49,0x7A}, // 'G' 71
  {0x7F,0x08,0x08,0x08,0x7F}, // 'H' 72
  {0x00,0x41,0x7F,0x41,0x00}, // 'I' 73
  {0x20,0x40,0x41,0x3F,0x01}, // 'J' 74
  {0x7F,0x08,0x14,0x22,0x41}, // 'K' 75
  {0x7F,0x40,0x40,0x40,0x40}, // 'L' 76
  {0x7F,0x02,0x0C,0x02,0x7F}, // 'M' 77
  {0x7F,0x04,0x08,0x10,0x7F}, // 'N' 78
  {0x3E,0x41,0x41,0x41,0x3E}, // 'O' 79
  {0x7F,0x09,0x09,0x09,0x06}, // 'P' 80
  {0x3E,0x41,0x51,0x21,0x5E}, // 'Q' 81
  {0x7F,0x09,0x19,0x29,0x46}, // 'R' 82
  {0x46,0x49,0x49,0x49,0x31}, // 'S' 83
  {0x01,0x01,0x7F,0x01,0x01}, // 'T' 84
  {0x3F,0x40,0x40,0x40,0x3F}, // 'U' 85
  {0x1F,0x20,0x40,0x20,0x1F}, // 'V' 86
  {0x3F,0x40,0x38,0x40,0x3F}, // 'W' 87
  {0x63,0x14,0x08,0x14,0x63}, // 'X' 88
  {0x07,0x08,0x70,0x08,0x07}, // 'Y' 89
  {0x61,0x51,0x49,0x45,0x43}, // 'Z' 90
  {0x00,0x7F,0x41,0x41,0x00}, // '[' 91
  {0x02,0x04,0x08,0x10,0x20}, // '\' 92
  {0x00,0x41,0x41,0x7F,0x00}, // ']' 93
  {0x04,0x02,0x01,0x02,0x04}, // '^' 94
  {0x40,0x40,0x40,0x40,0x40}  // '_' 95
};

static void draw_text(SDL_Renderer *ren, int x, int y, const char *txt, SDL_Color c, int scale, bool center) {
  int len = (int)strlen(txt);
  if (center) x -= (len * 6 * scale) / 2;
  SDL_SetRenderDrawColor(ren, c.r, c.g, c.b, c.a);
  for (int i = 0; i < len; i++) {
    char ch = txt[i];
    if (ch >= 'a' && ch <= 'z') ch -= 32;
    if (ch < 32 || ch > 95) ch = ' ';
    const uint8_t *glyph = FONT5X7[ch - 32];
    for (int col = 0; col < 5; col++) {
      uint8_t bits = glyph[col];
      for (int row = 0; row < 7; row++) {
        if (bits & (1 << row)) {
          SDL_Rect r = { x + (i * 6 + col) * scale, y + row * scale, scale, scale };
          SDL_RenderFillRect(ren, &r);
        }
      }
    }
  }
}

static void draw_circle(SDL_Renderer *ren, int cx, int cy, int rad, SDL_Color c) {
  SDL_SetRenderDrawColor(ren, c.r, c.g, c.b, c.a);
  const int segs = 48;
  for (int i = 0; i < segs; i++) {
    float a0 = (i * TWO_PI) / segs;
    float a1 = ((i + 1) * TWO_PI) / segs;
    SDL_RenderDrawLine(ren,
      cx + (int)(cosf(a0) * rad), cy + (int)(sinf(a0) * rad),
      cx + (int)(cosf(a1) * rad), cy + (int)(sinf(a1) * rad));
  }
}

static void draw_fill_drain(SDL_Renderer *ren, int x, int y, int total, int active, SDL_Color col,
                            bool (*dot_fn)(int), SDL_Color dot_col) {
  const int qSize = 8, gap = 2, sqW = qSize * 2 + gap;
  bool drain = (active >= 8);
  int local = active % 8;
  for (int sq = 0; sq < 2; sq++) {
    int sx = x + sq * (sqW + 6);
    for (int q = 0; q < 4; q++) {
      int qNum = sq * 4 + q;
      int qx = sx + (q % 2) * (qSize + gap);
      int qy = y + (q / 2) * (qSize + gap);
      SDL_Rect r = {qx, qy, qSize, qSize};
      int step_for_dot = drain ? (qNum + 8) : qNum;
      bool exists = drain ? (qNum + 8 < total) : (qNum < total);

      if (!drain) {
        if (qNum < total) {
          if (qNum == local)      SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
          else if (qNum < local)  SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
          else                    SDL_SetRenderDrawColor(ren, 38, 38, 52, 255);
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
      if (dot_fn && dot_fn(step_for_dot)) {
        SDL_Rect d = {qx + 2, qy + 2, 4, 4};
        SDL_SetRenderDrawColor(ren, dot_col.r, dot_col.g, dot_col.b, 255);
        SDL_RenderFillRect(ren, &d);
      }
    }
  }
}

static bool master_stutter_dot(int st) { return st >= 0 && st < m.master_r_len && m.master_r_wps[st].active; }
static bool layer_rgate_dot(int st) {
  Layer *cur = &m.layers[m.active];
  return st >= 0 && st < cur->r_len && cur->r_wps[st].rgate_on;
}

static void draw_controls_overlay(SDL_Renderer *ren) {
  SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
  SDL_SetRenderDrawColor(ren, 10, 10, 14, 240);
  SDL_Rect bg = {28, 40, SCREEN_W - 56, SCREEN_H - 80};
  SDL_RenderFillRect(ren, &bg);
  SDL_SetRenderDrawColor(ren, 80, 255, 140, 255);
  SDL_RenderDrawRect(ren, &bg);

  SDL_Color grn = {80, 255, 140, 255}, wht = {255, 255, 255, 255};
  SDL_Color cyn = {60, 220, 255, 255}, prp = {200, 120, 255, 255};
  SDL_Color pnk = {255, 60, 110, 255}, lim = {160, 255, 50, 255};
  SDL_Color org = {255, 140, 50, 255}, txt = {184, 184, 200, 255};

  draw_text(ren, 46, 54, "ARCA_BOX V1.0 // CONTROLS", grn, 2, false);
  int y = 84;
  draw_text(ren, 46, y, "GLOBAL", wht, 1, false); y += 16;
  draw_text(ren, 46, y, "  L2 / R2         SWITCH TAB (SUB/LEAD/PERC/NOISE/MASTER)", txt, 1, false); y += 14;
  draw_text(ren, 46, y, "  SELECT          TAP TEMPO (8-BEAT CLICK)", txt, 1, false); y += 14;
  draw_text(ren, 46, y, "  START + X       CLEAR ALL LAYERS & MASTER LOOPS", pnk, 1, false); y += 14;
  draw_text(ren, 46, y, "  START + SELECT  QUIT TO ARKOS", pnk, 1, false); y += 22;

  draw_text(ren, 46, y, "TABS 1-4 (SYNTH / PERC / NOISE)", cyn, 1, false); y += 16;
  draw_text(ren, 46, y, "  L3 / R3 CLICK   SAVE WAYPOINT (16 MAX) | HOLD 0.5S CLEAR", txt, 1, false); y += 14;
  draw_text(ren, 46, y, "  HOLD R1 + R3    LIVE-STAMP GATE / RATCHET ON STEP", lim, 1, false); y += 14;
  draw_text(ren, 46, y, "  HOLD L1 + R-STK COMB RESONATOR (SUB / PERC)", txt, 1, false); y += 14;
  draw_text(ren, 46, y, "  A / B / X / Y   DIV / WAVEFOLD / MUTE / MASTER FX", txt, 1, false); y += 14;
  draw_text(ren, 46, y, "  DPAD UP/DOWN    TRANSPOSE (SUB LINKS LEAD INTERVAL)", txt, 1, false); y += 14;
  draw_text(ren, 46, y, "  DPAD LEFT/RIGHT FM RATIO", txt, 1, false); y += 22;

  draw_text(ren, 46, y, "TAB 5 (MASTER PERFORM)", prp, 1, false); y += 16;
  draw_text(ren, 46, y, "  L3 CLICK/HOLD   LOCK OR LOOP DJ FILTER + DRIVE (ALL TABS)", txt, 1, false); y += 14;
  draw_text(ren, 46, y, "  R3 CLICK/HOLD   STUTTER STEP (CENTER R3 = CLEAN STEP)", org, 1, false); y += 14;
  draw_text(ren, 46, y, "  A / B / X / Y   MUTE LAYER 1-4 | HOLD L1 + PAD: SOLO", txt, 1, false); y += 14;
  draw_text(ren, 46, y, "  DPAD            UP/DOWN: BPM +/- 1 | LEFT/RIGHT: FX", txt, 1, false);
}

int main(int argc, char **argv) {
  (void)argc; (void)argv;
  if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMECONTROLLER) < 0) return 1;

  memset(&m, 0, sizeof(m));
  m.bpm = 120.0f;
  m.last_beat_int = -1;
  m.master_last_step = -1;
  m.rng_state = 0x12345678u;
  for (int i = 0; i < NUM_LAYERS; i++) init_layer(&m.layers[i], i);
  for (int b = 0; b < VOC_BANDS; b++) m.voc_f[b] = 2.0f * sinf(PI_F * VOC_FREQS[b] / (float)SAMPLE_RATE);

  SDL_Window *win = SDL_CreateWindow("ARCA_BOX v1.0", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                     SCREEN_W, SCREEN_H, SDL_WINDOW_SHOWN);
  SDL_Renderer *ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);

  SDL_GameController *pad = NULL;
  for (int i = 0; i < SDL_NumJoysticks(); i++) {
    if (SDL_IsGameController(i)) { pad = SDL_GameControllerOpen(i); break; }
  }

  SDL_AudioSpec want = {0}, have = {0};
  want.freq = SAMPLE_RATE;
  want.format = AUDIO_F32SYS;
  want.channels = 2;
  want.samples = 512;
  want.callback = audio_callback;
  SDL_AudioDeviceID dev = SDL_OpenAudioDevice(NULL, 0, &want, &have, 0);
  if (dev) SDL_PauseAudioDevice(dev, 0);

  bool running = true;
  bool prev_btn[SDL_CONTROLLER_BUTTON_MAX] = {0};
  Uint32 last_ticks = SDL_GetTicks();

  while (running) {
    Uint32 now = SDL_GetTicks();
    float dt = fminf(0.05f, (now - last_ticks) / 1000.0f);
    last_ticks = now;

    SDL_Event ev;
    while (SDL_PollEvent(&ev)) {
      if (ev.type == SDL_QUIT) running = false;
      if (ev.type == SDL_KEYDOWN && ev.key.keysym.sym == SDLK_ESCAPE) running = false;
      if (ev.type == SDL_CONTROLLERDEVICEADDED && !pad) pad = SDL_GameControllerOpen(ev.cdevice.which);
    }

    float raw_lx = 0, raw_ly = 0, raw_rx = 0, raw_ry = 0;
    if (pad) {
      raw_lx = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_LEFTX)  / 32768.0f;
      raw_ly = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_LEFTY)  / 32768.0f;
      raw_rx = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_RIGHTX) / 32768.0f;
      raw_ry = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_RIGHTY) / 32768.0f;
      m.raw_lx = raw_lx; m.raw_ly = raw_ly; m.raw_rx = raw_rx; m.raw_ry = raw_ry;

      bool cur_btn[SDL_CONTROLLER_BUTTON_MAX];
      for (int b = 0; b < SDL_CONTROLLER_BUTTON_MAX; b++) {
        cur_btn[b] = SDL_GameControllerGetButton(pad, (SDL_GameControllerButton)b) != 0;
      }
      #define IS_DOWN(b)  (cur_btn[b])
      #define JUST_DN(b)  (cur_btn[b] && !prev_btn[b])
      #define JUST_UP(b)  (!cur_btn[b] && prev_btn[b])

      m.start_hold  = IS_DOWN(SDL_CONTROLLER_BUTTON_START);
      m.select_hold = IS_DOWN(SDL_CONTROLLER_BUTTON_BACK);
      m.comb_hold   = IS_DOWN(SDL_CONTROLLER_BUTTON_LEFTSHOULDER);
      m.rgate_hold  = IS_DOWN(SDL_CONTROLLER_BUTTON_RIGHTSHOULDER);

      if (m.start_hold && m.select_hold) { running = false; break; }

      if (m.start_hold) {
        if (JUST_DN(SDL_CONTROLLER_BUTTON_X)) clear_all_jam(now);
      } else {
        bool l2 = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_TRIGGERLEFT) > 12000;
        bool r2 = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_TRIGGERRIGHT) > 12000;
        if (l2 && !m.l2_down) m.active = (m.active - 1 + NUM_TABS) % NUM_TABS;
        if (r2 && !m.r2_down) m.active = (m.active + 1) % NUM_TABS;
        m.l2_down = l2; m.r2_down = r2;

        if (JUST_DN(SDL_CONTROLLER_BUTTON_BACK)) {
          Uint32 gap = now - m.last_tap;
          if (gap > 200 && gap < 2000) {
            m.bpm = clampf(roundf(60000.0f / (float)gap), 40.0f, 240.0f);
            m.metro_clicks = 8;
          }
          m.last_tap = now;
        }

        if (m.active == 4) {
          if (JUST_DN(SDL_CONTROLLER_BUTTON_LEFTSTICK)) { m.l3_down_at = now; m.l3_cleared = false; }
          if (IS_DOWN(SDL_CONTROLLER_BUTTON_LEFTSTICK) && !m.l3_cleared && (now - m.l3_down_at > 500)) {
            m.master_l_len = 0; m.master_l_idx = 0; m.l3_cleared = true;
          }
          if (JUST_UP(SDL_CONTROLLER_BUTTON_LEFTSTICK) && !m.l3_cleared && m.master_l_len < MAX_WPS) {
            if (m.master_l_len == 0) m.metro_clicks = 8;
            m.master_l_wps[m.master_l_len++] = (Vec2){raw_lx, raw_ly};
            m.master_l_idx = m.master_l_len - 1;
          }

          if (JUST_DN(SDL_CONTROLLER_BUTTON_RIGHTSTICK)) { m.r3_down_at = now; m.r3_cleared = false; }
          if (IS_DOWN(SDL_CONTROLLER_BUTTON_RIGHTSTICK) && !m.r3_cleared && (now - m.r3_down_at > 500)) {
            m.master_r_len = 0; m.master_r_idx = 0; m.r3_cleared = true;
          }
          if (JUST_UP(SDL_CONTROLLER_BUTTON_RIGHTSTICK) && !m.r3_cleared && m.master_r_len < MAX_WPS) {
            if (m.master_r_len == 0) m.metro_clicks = 8;
            bool is_stut = (hypotf(raw_rx, raw_ry) > 0.20f) || m.rgate_hold;
            m.master_r_wps[m.master_r_len++] = (MasterRWp){is_stut, is_stut ? raw_rx : 0.0f, is_stut ? raw_ry : 0.0f};
            m.master_r_idx = m.master_r_len - 1;
          }

          if (JUST_DN(SDL_CONTROLLER_BUTTON_A)) m.comb_hold ? toggle_solo(0) : (m.layers[0].muted = !m.layers[0].muted);
          if (JUST_DN(SDL_CONTROLLER_BUTTON_B)) m.comb_hold ? toggle_solo(1) : (m.layers[1].muted = !m.layers[1].muted);
          if (JUST_DN(SDL_CONTROLLER_BUTTON_X)) m.comb_hold ? toggle_solo(2) : (m.layers[2].muted = !m.layers[2].muted);
          if (JUST_DN(SDL_CONTROLLER_BUTTON_Y)) m.comb_hold ? toggle_solo(3) : (m.layers[3].muted = !m.layers[3].muted);
          if (JUST_DN(SDL_CONTROLLER_BUTTON_DPAD_UP))    m.bpm = fminf(240.0f, m.bpm + 1.0f);
          if (JUST_DN(SDL_CONTROLLER_BUTTON_DPAD_DOWN))  m.bpm = fmaxf(40.0f,  m.bpm - 1.0f);
          if (JUST_DN(SDL_CONTROLLER_BUTTON_DPAD_RIGHT)) m.fx_mode = (m.fx_mode + 1) % 4;
          if (JUST_DN(SDL_CONTROLLER_BUTTON_DPAD_LEFT))  m.fx_mode = (m.fx_mode + 3) % 4;
        } else {
          Layer *cur = &m.layers[m.active];

          if (JUST_DN(SDL_CONTROLLER_BUTTON_LEFTSTICK)) { m.l3_down_at = now; m.l3_cleared = false; }
          if (IS_DOWN(SDL_CONTROLLER_BUTTON_LEFTSTICK) && !m.l3_cleared && (now - m.l3_down_at > 500)) {
            cur->l_len = 0; cur->l_idx = 0; m.l3_cleared = true;
          }
          if (JUST_UP(SDL_CONTROLLER_BUTTON_LEFTSTICK) && !m.l3_cleared && cur->l_len < MAX_WPS) {
            if (cur->l_len == 0) m.metro_clicks = 8;
            cur->l_wps[cur->l_len++] = (Vec2){raw_lx, raw_ly};
            cur->l_idx = cur->l_len - 1;
          }

          if (JUST_DN(SDL_CONTROLLER_BUTTON_RIGHTSTICK)) { m.r3_down_at = now; m.r3_cleared = false; }
          if (IS_DOWN(SDL_CONTROLLER_BUTTON_RIGHTSTICK) && !m.r3_cleared && (now - m.r3_down_at > 500)) {
            cur->r_len = 0; cur->r_idx = 0; m.r3_cleared = true;
          }
          if (JUST_UP(SDL_CONTROLLER_BUTTON_RIGHTSTICK) && !m.r3_cleared) {
            if (m.rgate_hold) {
              if (cur->r_len > 0) {
                RWp *wp = &cur->r_wps[cur->r_idx];
                wp->rgate_on = true; wp->rg_x = raw_rx; wp->rg_y = raw_ry;
              } else {
                m.metro_clicks = 8;
                cur->r_wps[0] = (RWp){cur->scale_idx, true, raw_rx, raw_ry};
                cur->r_len = 1; cur->r_idx = 0;
              }
            } else if (cur->r_len < MAX_WPS) {
              if (cur->r_len == 0) m.metro_clicks = 8;
              int sl = hypotf(raw_rx, raw_ry) > 0.25f ? angle_to_slice8(raw_rx, raw_ry) : cur->scale_idx;
              cur->r_wps[cur->r_len++] = (RWp){sl, false, cur->rgate_x, cur->rgate_y};
              cur->r_idx = cur->r_len - 1;
            }
          }

          if (JUST_DN(SDL_CONTROLLER_BUTTON_A)) cur->div_idx = (cur->div_idx + 1) % 4;
          if (JUST_DN(SDL_CONTROLLER_BUTTON_B)) cur->wavefold_on = !cur->wavefold_on;
          if (JUST_DN(SDL_CONTROLLER_BUTTON_X)) cur->muted = !cur->muted;
          if (JUST_DN(SDL_CONTROLLER_BUTTON_Y)) m.fx_mode = (m.fx_mode + 1) % 4;

          if (JUST_DN(SDL_CONTROLLER_BUTTON_DPAD_UP)) {
            if (m.active == 0) {
              if (m.layers[0].base_midi < 84) {
                m.layers[0].base_midi++;
                if (m.layers[1].base_midi < 84) m.layers[1].base_midi++;
              }
            } else if (cur->base_midi < 84) {
              cur->base_midi++;
            }
          }
          if (JUST_DN(SDL_CONTROLLER_BUTTON_DPAD_DOWN)) {
            if (m.active == 0) {
              if (m.layers[0].base_midi > 24) {
                m.layers[0].base_midi--;
                if (m.layers[1].base_midi > 24) m.layers[1].base_midi--;
              }
            } else if (cur->base_midi > 24) {
              cur->base_midi--;
            }
          }
          if (JUST_DN(SDL_CONTROLLER_BUTTON_DPAD_RIGHT)) cur->ratio_idx = (cur->ratio_idx + 1) % 10;
          if (JUST_DN(SDL_CONTROLLER_BUTTON_DPAD_LEFT))  cur->ratio_idx = (cur->ratio_idx + 9) % 10;
        }
      }
      memcpy(prev_btn, cur_btn, sizeof(prev_btn));
    }

    // Advance persistent Master L3/R3 loops (1/4-note beats)
    int m_step = (int)floor(m.beat_pos);
    bool m_stepped = (m_step != m.master_last_step);
    if (m_stepped) m.master_last_step = m_step;

    m.master_l_audition = (m.active == 4) && hypotf(raw_lx, raw_ly) > 0.15f;
    if (m.master_l_audition) {
      m.dj_x = raw_lx; m.dj_y = raw_ly; m.dj_vx = 0; m.dj_vy = 0;
    } else if (m.master_l_len > 0) {
      if (m_stepped && m.master_l_len >= 2) m.master_l_idx = (m.master_l_idx + 1) % m.master_l_len;
      Vec2 t = m.master_l_wps[m.master_l_idx];
      m.dj_vx += ((t.x - m.dj_x) * 180.0f - m.dj_vx * 10.5f) * dt;
      m.dj_vy += ((t.y - m.dj_y) * 180.0f - m.dj_vy * 10.5f) * dt;
      m.dj_x = clampf(m.dj_x + m.dj_vx * dt, -1.0f, 1.0f);
      m.dj_y = clampf(m.dj_y + m.dj_vy * dt, -1.0f, 1.0f);
    } else if (m.active == 4) {
      m.dj_x = raw_lx; m.dj_y = raw_ly;
    } else {
      m.dj_x = 0; m.dj_y = 0;
    }

    m.master_r_audition = (m.active == 4) && (hypotf(raw_rx, raw_ry) > 0.20f || m.rgate_hold);
    if (m.master_r_audition) {
      m.repeat_active = true; m.rep_x = raw_rx; m.rep_y = raw_ry;
    } else if (m.master_r_len > 0) {
      if (m_stepped && m.master_r_len >= 2) m.master_r_idx = (m.master_r_idx + 1) % m.master_r_len;
      MasterRWp wp = m.master_r_wps[m.master_r_idx];
      m.repeat_active = wp.active; m.rep_x = wp.x; m.rep_y = wp.y;
    } else {
      m.repeat_active = false;
      m.rep_x = (m.active == 4) ? raw_rx : 0.0f;
      m.rep_y = (m.active == 4) ? raw_ry : 0.0f;
    }

    // Advance Synth Layers 0..3
    for (int l = 0; l < NUM_LAYERS; l++) {
      Layer *s = &m.layers[l];
      bool isAct = (l == m.active);
      int step = (int)floor(m.beat_pos / DIV_BEATS[s->div_idx]);
      bool stepped = (step != s->last_step);
      if (stepped) s->last_step = step;

      s->l_audition = isAct && hypotf(raw_lx, raw_ly) > 0.20f;
      if (s->l_audition) {
        s->lx = raw_lx; s->ly = raw_ly; s->lvx = 0; s->lvy = 0;
      } else if (s->l_len > 0) {
        if (stepped && s->l_len >= 2) s->l_idx = (s->l_idx + 1) % s->l_len;
        Vec2 t = s->l_wps[s->l_idx];
        s->lvx += ((t.x - s->lx) * 180.0f - s->lvx * 10.5f) * dt;
        s->lvy += ((t.y - s->ly) * 180.0f - s->lvy * 10.5f) * dt;
        s->lx = clampf(s->lx + s->lvx * dt, -1.25f, 1.25f);
        s->ly = clampf(s->ly + s->lvy * dt, -1.25f, 1.25f);
      } else if (isAct) {
        s->lx = raw_lx; s->ly = raw_ly;
      }

      s->r_audition = isAct && !m.rgate_hold && !m.comb_hold && hypotf(raw_rx, raw_ry) > 0.25f;
      if (s->r_len > 0 && !s->r_audition) {
        if (stepped && s->r_len >= 2) s->r_idx = (s->r_idx + 1) % s->r_len;
        RWp wp = s->r_wps[s->r_idx];
        s->scale_idx = wp.note;
        if (isAct && m.rgate_hold) {
          s->rgate_x = raw_rx; s->rgate_y = raw_ry; s->rgate_active = true;
        } else {
          s->rgate_active = wp.rgate_on;
          if (wp.rgate_on) { s->rgate_x = wp.rg_x; s->rgate_y = wp.rg_y; }
        }
        if (isAct && m.comb_hold) { s->comb_x = raw_rx; s->comb_y = raw_ry; }
      } else if (isAct && m.rgate_hold) {
        s->rgate_x = raw_rx; s->rgate_y = raw_ry; s->rgate_active = true;
      } else if (isAct && m.comb_hold) {
        s->comb_x = raw_rx; s->comb_y = raw_ry; s->rgate_active = false;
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

    // --- RENDER ---
    SDL_Color col = TAB_COLS[m.active];
    SDL_Color dim = {102, 102, 122, 255}, wht = {255, 255, 255, 255};
    SDL_Color org = {255, 140, 50, 255}, lim = {160, 255, 50, 255};

    SDL_SetRenderDrawColor(ren, 10, 10, 14, 255);
    SDL_RenderClear(ren);

    // Beat flash
    bool beat_flash = fmod(m.beat_pos, 1.0) < 0.15;
    if (beat_flash) {
      if (m.metro_clicks > 0) SDL_SetRenderDrawColor(ren, 255, 60, 110, 255);
      else SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
    } else {
      SDL_SetRenderDrawColor(ren, 42, 42, 56, 255);
    }
    SDL_Rect bf = {16, 16, 10, 10};
    SDL_RenderFillRect(ren, &bf);

    // Tab bar
    for (int i = 0; i < NUM_TABS; i++) {
      int tx = 38 + i * 74;
      SDL_Color bc = (i == m.active) ? TAB_COLS[i] : (SDL_Color){42, 42, 56, 255};
      if (i < NUM_LAYERS) {
        Layer *lyr = &m.layers[i];
        bool hasL = (lyr->l_len > 0 || lyr->r_len > 0);
        if (hasL && !lyr->muted) {
          SDL_SetRenderDrawColor(ren, TAB_COLS[i].r, TAB_COLS[i].g, TAB_COLS[i].b, 255);
          SDL_Rect ul = {tx + 2, 26, 62, 2}; SDL_RenderFillRect(ren, &ul);
        } else if (lyr->muted) {
          SDL_SetRenderDrawColor(ren, 68, 34, 42, 255);
          SDL_Rect mr = {tx + 2, 14, 62, 14}; SDL_RenderFillRect(ren, &mr);
        }
      } else {
        bool mHas = (m.master_l_len > 0 || m.master_r_len > 0);
        if (m.repeat_active && m.master_r_len > 0) {
          SDL_SetRenderDrawColor(ren, 255, 140, 50, 255);
          SDL_Rect ul = {tx + 2, 26, 62, 2}; SDL_RenderFillRect(ren, &ul);
          if (i != m.active) bc = org;
        } else if (mHas) {
          SDL_SetRenderDrawColor(ren, TAB_COLS[4].r, TAB_COLS[4].g, TAB_COLS[4].b, 255);
          SDL_Rect ul = {tx + 2, 26, 62, 2}; SDL_RenderFillRect(ren, &ul);
        }
      }
      SDL_SetRenderDrawColor(ren, bc.r, bc.g, bc.b, 255);
      SDL_Rect tr = {tx, 12, 66, 18};
      SDL_RenderDrawRect(ren, &tr);
      draw_text(ren, tx + 33, 18, TAB_NAMES[i], (i == m.active) ? TAB_COLS[i] : dim, 1, true);
    }

    // Mono Oscilloscope
    SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
    for (int x = 1; x < SCREEN_W; x++) {
      int y0 = (SCREEN_H / 2) + (int)(m.scope[x - 1] * 200.0f);
      int y1 = (SCREEN_H / 2) + (int)(m.scope[x] * 200.0f);
      SDL_RenderDrawLine(ren, x - 1, y0, x, y1);
    }

    char hud_buf[128];
    if (m.active == 4) {
      int mb16 = ((int)floor(m.beat_pos)) % 16;
      int mMax = m.master_l_len > m.master_r_len ? m.master_l_len : m.master_r_len;
      if (mMax > 0) {
        int act = (m.master_r_len >= m.master_l_len) ? m.master_r_idx : m.master_l_idx;
        draw_fill_drain(ren, 576, 12, mMax, act, TAB_COLS[4], master_stutter_dot, org);
      } else {
        draw_fill_drain(ren, 576, 12, 16, mb16, TAB_COLS[4], NULL, org);
      }

      SDL_SetRenderDrawColor(ren, 38, 38, 52, 255);
      SDL_Rect lb = {50, 130, 220, 220}, rb = {370, 130, 220, 220};
      SDL_RenderDrawRect(ren, &lb); SDL_RenderDrawRect(ren, &rb);

      if (m.master_l_len > 0) {
        SDL_SetRenderDrawColor(ren, 72, 54, 92, 255);
        for (int i = 0; i < m.master_l_len; i++) {
          int nx = (i + 1) % m.master_l_len;
          if (m.master_l_len > 1 && (i < m.master_l_len - 1 || m.master_l_len > 2)) {
            SDL_RenderDrawLine(ren,
              160 + (int)(m.master_l_wps[i].x * 100),  240 + (int)(m.master_l_wps[i].y * 100),
              160 + (int)(m.master_l_wps[nx].x * 100), 240 + (int)(m.master_l_wps[nx].y * 100));
          }
          SDL_Rect wp = {160 + (int)(m.master_l_wps[i].x * 100) - 3, 240 + (int)(m.master_l_wps[i].y * 100) - 3, 6, 6};
          if (i == m.master_l_idx && !m.master_l_audition) SDL_SetRenderDrawColor(ren, 200, 120, 255, 255);
          else SDL_SetRenderDrawColor(ren, 102, 102, 128, 255);
          SDL_RenderFillRect(ren, &wp);
        }
      }

      for (int i = 0; i < m.master_r_len; i++) {
        MasterRWp wp = m.master_r_wps[i];
        int px = 480 + (int)(wp.x * 100), py = 240 + (int)(wp.y * 100);
        bool isCur = (i == m.master_r_idx && !m.master_r_audition);
        if (wp.active) {
          SDL_SetRenderDrawColor(ren, isCur ? 255 : 122, isCur ? 140 : 74, isCur ? 50 : 42, 255);
          SDL_Rect r = {px - 3, py - 3, 6, 6}; SDL_RenderFillRect(ren, &r);
        } else {
          SDL_SetRenderDrawColor(ren, isCur ? 255 : 85, isCur ? 255 : 85, isCur ? 255 : 104, 255);
          SDL_Rect r = {px - 5, py - 5, 10, 10}; SDL_RenderDrawRect(ren, &r);
        }
      }

      draw_text(ren, 160, 114, "DJ FILTER (L3) + DRIVE", dim, 1, true);
      draw_text(ren, 480, 114, "BEAT REPEAT (R3 / CTR=CLN)", dim, 1, true);

      SDL_Rect lcur = {160 + (int)(m.dj_x * 100) - 6, 240 + (int)(m.dj_y * 100) - 6, 12, 12};
      SDL_SetRenderDrawColor(ren, 200, 120, 255, 255);
      SDL_RenderFillRect(ren, &lcur);

      SDL_Rect rcur = {480 + (int)(m.rep_x * 100) - 6, 240 + (int)(m.rep_y * 100) - 6, 12, 12};
      if (m.repeat_active) SDL_SetRenderDrawColor(ren, 255, 140, 50, 255);
      else SDL_SetRenderDrawColor(ren, 85, 85, 104, 255);
      SDL_RenderFillRect(ren, &rcur);

      const char *pads[4] = {"A: SUB", "B: LEAD", "X: PERC", "Y: NOISE"};
      for (int i = 0; i < 4; i++) {
        int px = 95 + i * 118;
        bool mut = m.layers[i].muted;
        SDL_Rect pr = {px, 395, 96, 36};
        SDL_SetRenderDrawColor(ren, mut ? 42 : 20, mut ? 20 : 20, mut ? 26 : 30, 255);
        SDL_RenderFillRect(ren, &pr);
        SDL_Color bc = mut ? (SDL_Color){68, 34, 42, 255} : TAB_COLS[i];
        SDL_SetRenderDrawColor(ren, bc.r, bc.g, bc.b, 255);
        SDL_RenderDrawRect(ren, &pr);
        draw_text(ren, px + 48, 410, pads[i], mut ? (SDL_Color){136, 68, 85, 255} : TAB_COLS[i], 1, true);
      }

      snprintf(hud_buf, sizeof(hud_buf), "BPM:%d  FX:%s  %s",
               (int)m.bpm, FX_NAMES[m.fx_mode], m.comb_hold ? "L1:SOLO" : "HOLD START:HELP");
      draw_text(ren, 16, 456, hud_buf, dim, 1, false);
    } else {
      Layer *cur = &m.layers[m.active];
      int maxLen = cur->l_len > cur->r_len ? cur->l_len : cur->r_len;
      int actStep = (cur->r_len >= cur->l_len) ? cur->r_idx : cur->l_idx;
      if (maxLen > 0) draw_fill_drain(ren, 576, 12, maxLen, actStep, col, layer_rgate_dot, lim);

      if (cur->l_len > 0) {
        SDL_SetRenderDrawColor(ren, 58, 58, 82, 255);
        for (int i = 0; i < cur->l_len; i++) {
          int nx = (i + 1) % cur->l_len;
          if (cur->l_len > 1 && (i < cur->l_len - 1 || cur->l_len > 2)) {
            SDL_RenderDrawLine(ren,
              160 + (int)(cur->l_wps[i].x * 120),  240 + (int)(cur->l_wps[i].y * 120),
              160 + (int)(cur->l_wps[nx].x * 120), 240 + (int)(cur->l_wps[nx].y * 120));
          }
          SDL_Rect wp = {160 + (int)(cur->l_wps[i].x * 120) - 3, 240 + (int)(cur->l_wps[i].y * 120) - 3, 6, 6};
          if (i == cur->l_idx && !cur->l_audition) SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
          else SDL_SetRenderDrawColor(ren, 102, 102, 128, 255);
          SDL_RenderFillRect(ren, &wp);
        }
      }

      if (!m.rgate_hold && !m.comb_hold) {
        draw_circle(ren, 480, 240, 95, cur->rgate_active ? lim : (SDL_Color){30, 30, 42, 255});
        for (int i = 0; i < 8; i++) {
          float a = (i * TWO_PI / 8.0f) - PI_F * 0.5f;
          int lx = 480 + (int)(cosf(a) * 117.0f);
          int ly = 240 + (int)(sinf(a) * 117.0f) - 3;
          char lbl[12];
          if (cur->type < 2) snprintf(lbl, sizeof(lbl), "%s%s", NOTE_NAMES[(cur->base_midi + SCALE_SEMITONES[i]) % 12], i == 7 ? "+" : "");
          else if (cur->type == 2) snprintf(lbl, sizeof(lbl), "%s", PERC_NAMES[i]);
          else snprintf(lbl, sizeof(lbl), "%s", NOISE_NAMES[i]);
          SDL_Color lc = (i == cur->scale_idx) ? (cur->rgate_active ? lim : col) : (SDL_Color){85, 85, 104, 255};
          draw_text(ren, lx, ly, lbl, lc, 1, true);
        }
      }

      SDL_Rect lcur = {160 + (int)(cur->lx * 120) - 6, 240 + (int)(cur->ly * 120) - 6, 12, 12};
      if (cur->l_len > 0 && !cur->l_audition) SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
      else SDL_SetRenderDrawColor(ren, 255, 255, 255, 255);
      SDL_RenderFillRect(ren, &lcur);

      SDL_Color rc = col;
      if (m.rgate_hold || cur->rgate_active) rc = lim;
      else if (m.comb_hold) rc = (SDL_Color){255, 50, 200, 255};
      SDL_SetRenderDrawColor(ren, rc.r, rc.g, rc.b, 255);
      SDL_Rect rcur = {480 + (int)(m.raw_rx * 120) - 6, 240 + (int)(m.raw_ry * 120) - 6, 12, 12};
      SDL_RenderFillRect(ren, &rcur);

      char root[8]; midi_to_name(cur->base_midi, root);
      snprintf(hud_buf, sizeof(hud_buf), "BPM:%d (%s)  ROOT:%s  RATIO:%s  FX:%s",
               (int)m.bpm, DIV_NAMES[cur->div_idx], root, FM_LABELS[cur->ratio_idx], FX_NAMES[m.fx_mode]);
      draw_text(ren, 16, 456, hud_buf, dim, 1, false);
    }

    if (m.start_hold) draw_controls_overlay(ren);

    if (now < m.clear_flash_until) {
      SDL_Rect cb = {SCREEN_W / 2 - 90, SCREEN_H / 2 - 18, 180, 36};
      SDL_SetRenderDrawColor(ren, 255, 60, 110, 255);
      SDL_RenderFillRect(ren, &cb);
      draw_text(ren, SCREEN_W / 2, SCREEN_H / 2 - 4, "JAM CLEARED", (SDL_Color){10, 10, 14, 255}, 1, true);
    }

    SDL_RenderPresent(ren);
  }

  if (dev) SDL_CloseAudioDevice(dev);
  if (pad) SDL_GameControllerClose(pad);
  SDL_DestroyRenderer(ren);
  SDL_DestroyWindow(win);
  SDL_Quit();
  return 0;
}
