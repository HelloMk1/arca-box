#include <SDL2/SDL.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#define SAMPLE_RATE 48000
#define BUFFER_SIZE 512
#define COMB_MAX    2400
#define STUTTER_LEN 48000
#define SCREEN_W    640
#define SCREEN_H    480
#define TWO_PI      6.28318530718f
#define PI_F        3.14159265359f
#define VOC_BANDS   8

static const float FM_RATIOS[]      = { 1.414f, 2.73f, 3.1415f, 0.53f, 4.19f, 7.31f };
static const int   NUM_RATIOS       = 6;
static const float PENT_SEMITONES[] = { 0.0f, 3.0f, 5.0f, 7.0f, 10.0f, 12.0f };
static const float VOC_FREQS[]      = { 120.0f, 220.0f, 380.0f, 650.0f, 1100.0f, 1900.0f, 3300.0f, 5800.0f };

typedef struct {
    float lx, ly, rx, ry;
    float prev_lx, prev_ly;
    int latch_l, latch_r;

    int comb_hold;   // L1
    int rgate_hold;  // R1
    int repeat_hold; // L2
    int gate_hold;   // R2

    int scale_idx;
    float comb_x, comb_y;
    float rep_x, rep_y;
    float rgate_x, rgate_y;

    int gate_mode;   // 0=Deadzone, 1=Chop(R2), 2=RandStutter
    int voc_mode;    // 0=Off, 1=Shifted, 2=Inverted
    int wavefold_on;
    int clicky_gate;
    int ratio_idx;
    float base_freq;

    float car_phase, mod_phase;
    float whip_env, gate_env;
    float comb_buf[COMB_MAX];
    int comb_idx;

    float stutter_buf[STUTTER_LEN];
    int stutter_write;
    float stutter_read;

    float voc_low[VOC_BANDS];
    float voc_band[VOC_BANDS];
    float voc_env[VOC_BANDS];
    float voc_f[VOC_BANDS];

    float rgate_phase;
    int rand_counter;
    int rand_gate_open;

    float scope[SCREEN_W];
    int scope_idx;
} Synth;

void audio_callback(void *userdata, Uint8 *stream, int len) {
    Synth *s = (Synth *)userdata;
    float *out = (float *)stream;
    int samples = len / (sizeof(float) * 2);

    float dx = s->lx - s->prev_lx;
    float dy = s->ly - s->prev_ly;
    float vel = hypotf(dx, dy);
    if (vel > 0.18f) s->whip_env = 1.0f;
    s->prev_lx = s->lx;
    s->prev_ly = s->ly;

    float note_semi  = PENT_SEMITONES[s->scale_idx];
    float bend_semi  = (fabsf(s->ly) > 0.12f) ? (-s->ly * 12.0f) : 0.0f;
    float pitch_mult = powf(2.0f, (note_semi + bend_semi) / 12.0f);

    float fm_index = (s->lx + 1.0f) * 4.5f;
    float fm_ratio = FM_RATIOS[s->ratio_idx];

    float comb_delay_f = 48.0f + ((s->comb_x + 1.0f) * 0.5f) * 1150.0f;
    float comb_fb      = ((1.0f - s->comb_y) * 0.5f) * 0.94f;

    int   grain_size = (int)(384.0f + ((s->rep_x + 1.0f) * 0.5f) * 12000.0f);
    float rep_speed  = powf(2.0f, -s->rep_y);

    float rgate_hz   = 2.0f + ((s->rgate_x + 1.0f) * 0.5f) * 43.0f;
    float rgate_duty = 0.05f + ((1.0f - s->rgate_y) * 0.5f) * 0.85f;

    float l_mag = hypotf(s->lx, s->ly);
    float r_mag = hypotf(s->rx, s->ry);

    int base_gate_open = 0;
    if (s->gate_mode == 0) {
        base_gate_open = (l_mag > 0.15f || r_mag > 0.15f || s->latch_l || s->latch_r) ? 1 : 0;
        if (s->gate_hold) base_gate_open = 0;
    } else if (s->gate_mode == 1) {
        base_gate_open = s->gate_hold ? 1 : 0;
    } else {
        base_gate_open = s->rand_gate_open;
    }

    float gate_slew = s->clicky_gate ? 1.0f : 0.005f;
    const float voc_q = 0.25f;

    for (int i = 0; i < samples; i++) {
        int target_open = base_gate_open;

        if (s->gate_mode == 2) {
            if (--s->rand_counter <= 0) {
                int rate = (int)(1200.0f + ((1.0f - s->ry) * 0.5f) * 12000.0f);
                s->rand_counter = (rand() % rate) + 400;
                s->rand_gate_open = ((rand() % 100) < 45) ? 1 : 0;
            }
            target_open = s->rand_gate_open;
        }

        if (s->rgate_hold) {
            s->rgate_phase += rgate_hz / (float)SAMPLE_RATE;
            if (s->rgate_phase >= 1.0f) s->rgate_phase -= 1.0f;
            if (s->rgate_phase > rgate_duty) target_open = 0;
        }

        s->whip_env *= 0.9992f;
        float freq = s->base_freq * pitch_mult * (1.0f + s->whip_env * 3.5f);

        float mod = sinf(s->mod_phase) * fm_index;
        float sig = sinf(s->car_phase + mod);

        s->car_phase += (TWO_PI * freq) / (float)SAMPLE_RATE;
        s->mod_phase += (TWO_PI * freq * fm_ratio) / (float)SAMPLE_RATE;
        if (s->car_phase >= TWO_PI) s->car_phase -= TWO_PI;
        if (s->mod_phase >= TWO_PI) s->mod_phase -= TWO_PI;

        if (s->wavefold_on) {
            sig = sinf(sig * (1.5f + fm_index * 0.6f));
        } else {
            sig = tanhf(sig * 2.5f);
        }

        int read_idx = s->comb_idx - (int)comb_delay_f;
        if (read_idx < 0) read_idx += COMB_MAX;
        float delayed = s->comb_buf[read_idx];
        float comb_out = tanhf(sig + delayed * comb_fb);
        s->comb_buf[s->comb_idx] = comb_out;
        s->comb_idx = (s->comb_idx + 1) % COMB_MAX;

        float final_sig = comb_out;
        if (!s->repeat_hold) {
            s->stutter_buf[s->stutter_write] = comb_out;
            s->stutter_write = (s->stutter_write + 1) % STUTTER_LEN;
            s->stutter_read = (float)s->stutter_write;
        } else {
            int start_pos = (s->stutter_write - grain_size + STUTTER_LEN) % STUTTER_LEN;
            int idx = ((int)s->stutter_read) % STUTTER_LEN;
            if (idx < 0) idx += STUTTER_LEN;
            final_sig = s->stutter_buf[idx];
            s->stutter_read += rep_speed;
            if (s->stutter_read >= (float)STUTTER_LEN) s->stutter_read -= (float)STUTTER_LEN;
            int offset = ((int)s->stutter_read - start_pos + STUTTER_LEN) % STUTTER_LEN;
            if (offset >= grain_size) s->stutter_read = (float)start_pos;
        }

        if (s->voc_mode > 0) {
            for (int b = 0; b < VOC_BANDS; b++) {
                float f = s->voc_f[b];
                s->voc_low[b] += f * s->voc_band[b];
                float high = final_sig - s->voc_low[b] - voc_q * s->voc_band[b];
                s->voc_band[b] += f * high;

                float abs_bp = fabsf(s->voc_band[b]);
                float coef = (abs_bp > s->voc_env[b]) ? 0.015f : 0.0008f;
                s->voc_env[b] += (abs_bp - s->voc_env[b]) * coef;
            }
            float voc_out = 0.0f;
            for (int b = 0; b < VOC_BANDS; b++) {
                int src = (s->voc_mode == 1) ? ((b + 2) % VOC_BANDS) : (VOC_BANDS - 1 - b);
                voc_out += s->voc_band[b] * s->voc_env[src];
            }
            final_sig = tanhf(voc_out * 3.0f);
        }

        float target = target_open ? 1.0f : 0.0f;
        s->gate_env += (target - s->gate_env) * gate_slew;
        final_sig *= s->gate_env * 0.55f;

        out[i * 2]     = final_sig;
        out[i * 2 + 1] = final_sig;

        if ((i & 1) == 0) {
            s->scope[s->scope_idx] = final_sig;
            s->scope_idx = (s->scope_idx + 1) % SCREEN_W;
        }
    }
}

int main(int argc, char *argv[]) {
    (void)argc; (void)argv;
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMECONTROLLER) < 0) {
        return 1;
    }

    SDL_Window *win = SDL_CreateWindow("ARCA_BOX", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                       SCREEN_W, SCREEN_H, SDL_WINDOW_FULLSCREEN);
    SDL_Renderer *ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    SDL_ShowCursor(SDL_DISABLE);

    SDL_GameController *pad = NULL;
    for (int i = 0; i < SDL_NumJoysticks(); i++) {
        if (SDL_IsGameController(i)) {
            pad = SDL_GameControllerOpen(i);
            break;
        }
    }

    Synth s = {0};
    s.base_freq   = 55.0f;
    s.wavefold_on = 1;
    s.comb_x      = -0.4f;
    s.comb_y      = 0.4f;
    for (int b = 0; b < VOC_BANDS; b++) {
        s.voc_f[b] = 2.0f * sinf(PI_F * VOC_FREQS[b] / (float)SAMPLE_RATE);
    }

    SDL_AudioSpec want = {0}, have;
    want.freq     = SAMPLE_RATE;
    want.format   = AUDIO_F32SYS;
    want.channels = 2;
    want.samples  = BUFFER_SIZE;
    want.callback = audio_callback;
    want.userdata = &s;

    SDL_AudioDeviceID dev = SDL_OpenAudioDevice(NULL, 0, &want, &have, 0);
    SDL_PauseAudioDevice(dev, 0);

    int running = 1;
    SDL_Event e;

    while (running) {
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) running = 0;
            if (e.type == SDL_CONTROLLERBUTTONDOWN) {
                switch (e.cbutton.button) {
                    case SDL_CONTROLLER_BUTTON_LEFTSTICK:  s.latch_l = !s.latch_l; break;
                    case SDL_CONTROLLER_BUTTON_RIGHTSTICK: s.latch_r = !s.latch_r; break;
                    case SDL_CONTROLLER_BUTTON_A: s.gate_mode = (s.gate_mode + 1) % 3; break;
                    case SDL_CONTROLLER_BUTTON_B: s.wavefold_on = !s.wavefold_on; break;
                    case SDL_CONTROLLER_BUTTON_X: s.clicky_gate = !s.clicky_gate; break;
                    case SDL_CONTROLLER_BUTTON_Y: s.voc_mode = (s.voc_mode + 1) % 3; break;
                    case SDL_CONTROLLER_BUTTON_DPAD_UP:    if (s.base_freq < 880.0f) s.base_freq *= 1.12246f; break;
                    case SDL_CONTROLLER_BUTTON_DPAD_DOWN:  if (s.base_freq > 20.0f)  s.base_freq /= 1.12246f; break;
                    case SDL_CONTROLLER_BUTTON_DPAD_RIGHT: s.ratio_idx = (s.ratio_idx + 1) % NUM_RATIOS; break;
                    case SDL_CONTROLLER_BUTTON_DPAD_LEFT:  s.ratio_idx = (s.ratio_idx - 1 + NUM_RATIOS) % NUM_RATIOS; break;
                }
            }
            if (e.type == SDL_KEYDOWN && e.key.keysym.sym == SDLK_ESCAPE) running = 0;
        }

        if (pad) {
            s.comb_hold   = SDL_GameControllerGetButton(pad, SDL_CONTROLLER_BUTTON_LEFTSHOULDER);
            s.rgate_hold  = SDL_GameControllerGetButton(pad, SDL_CONTROLLER_BUTTON_RIGHTSHOULDER);
            s.repeat_hold = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_TRIGGERLEFT) > 8000;
            s.gate_hold   = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_TRIGGERRIGHT) > 8000;

            if (!s.latch_l) {
                s.lx = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_LEFTX) / 32768.0f;
                s.ly = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_LEFTY) / 32768.0f;
            }
            if (!s.latch_r) {
                s.rx = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_RIGHTX) / 32768.0f;
                s.ry = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_RIGHTY) / 32768.0f;
            }

            if (s.repeat_hold) {
                s.rep_x = s.rx; s.rep_y = s.ry;
            } else if (s.rgate_hold) {
                s.rgate_x = s.rx; s.rgate_y = s.ry;
            } else if (s.comb_hold) {
                s.comb_x = s.rx; s.comb_y = s.ry;
            } else {
                float r_mag = hypotf(s.rx, s.ry);
                if (r_mag > 0.25f) {
                    float angle = atan2f(s.ry, s.rx) + (PI_F * 0.5f);
                    if (angle < 0.0f) angle += TWO_PI;
                    s.scale_idx = (int)(fmodf(angle + PI_F / 6.0f, TWO_PI) / (TWO_PI / 6.0f)) % 6;
                }
            }

            if (SDL_GameControllerGetButton(pad, SDL_CONTROLLER_BUTTON_BACK) &&
                SDL_GameControllerGetButton(pad, SDL_CONTROLLER_BUTTON_START)) {
                running = 0;
            }
        }

        // Background
        SDL_SetRenderDrawColor(ren, 10, 10, 14, 255);
        SDL_RenderClear(ren);

        // Oscilloscope (color = Gate Mode)
        if (s.gate_mode == 0)      SDL_SetRenderDrawColor(ren, 80, 255, 140, 255);
        else if (s.gate_mode == 1) SDL_SetRenderDrawColor(ren, 255, 60, 110, 255);
        else                       SDL_SetRenderDrawColor(ren, 60, 220, 255, 255);

        for (int x = 0; x < SCREEN_W - 1; x++) {
            int y1 = (SCREEN_H / 2) + (int)(s.scope[x] * 200.0f);
            int y2 = (SCREEN_H / 2) + (int)(s.scope[x + 1] * 200.0f);
            SDL_RenderDrawLine(ren, x, y1, x + 1, y2);
        }

        // Pentatonic Wheel Nodes (when in default Scale mode)
        if (!s.repeat_hold && !s.rgate_hold && !s.comb_hold) {
            for (int i = 0; i < 6; i++) {
                float a = (i * TWO_PI / 6.0f) - (PI_F * 0.5f);
                int nx = 480 + (int)(cosf(a) * 105.0f);
                int ny = 240 + (int)(sinf(a) * 105.0f);
                if (i == s.scale_idx) SDL_SetRenderDrawColor(ren, 80, 255, 140, 255);
                else                  SDL_SetRenderDrawColor(ren, 60, 60, 80, 255);
                SDL_Rect dot = { nx - 4, ny - 4, 8, 8 };
                SDL_RenderFillRect(ren, &dot);
            }
        }

        // Vocoder status indicator (top-right bar)
        if (s.voc_mode > 0) {
            if (s.voc_mode == 1) SDL_SetRenderDrawColor(ren, 180, 80, 255, 255);
            else                 SDL_SetRenderDrawColor(ren, 255, 200, 60, 255);
            SDL_Rect vbar = { SCREEN_W - 40, 16, 24, 8 };
            SDL_RenderFillRect(ren, &vbar);
        }

        // Left Stick Reticle
        SDL_SetRenderDrawColor(ren, 255, s.latch_l ? 220 : 255, s.latch_l ? 50 : 255, 255);
        SDL_Rect l_rect = { (int)(160 + s.lx * 120) - 6, (int)(240 + s.ly * 120) - 6, 12, 12 };
        SDL_RenderFillRect(ren, &l_rect);

        // Right Stick Reticle
        if (s.latch_r)          SDL_SetRenderDrawColor(ren, 255, 220, 50, 255);
        else if (s.repeat_hold) SDL_SetRenderDrawColor(ren, 255, 140, 50, 255);
        else if (s.rgate_hold)  SDL_SetRenderDrawColor(ren, 160, 255, 50, 255);
        else if (s.comb_hold)   SDL_SetRenderDrawColor(ren, 255, 50, 200, 255);
        else                    SDL_SetRenderDrawColor(ren, 80, 255, 140, 255);
        SDL_Rect r_rect = { (int)(480 + s.rx * 120) - 6, (int)(240 + s.ry * 120) - 6, 12, 12 };
        SDL_RenderFillRect(ren, &r_rect);

        SDL_RenderPresent(ren);
    }

    SDL_CloseAudioDevice(dev);
    if (pad) SDL_GameControllerClose(pad);
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}
