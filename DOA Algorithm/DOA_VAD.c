#include <math.h>
#include <stdbool.h>
#include <string.h>

// ==========================
// Initialization (keep your existing defines)
// ==========================
#ifndef PI
#define PI 3.14159265358979323846f
#endif

#define SAMPLE_RATE 16000        // Hz
#define FRAME_SIZE  512          // samples per frame
#define SPEED_OF_SOUND 343.0f    // m/s
#define MIC_SPACING 0.06f        // 6 cm
#define MAX_DELAY (MIC_SPACING / SPEED_OF_SOUND)
#define MAX_SAMPLES_DELAY ((int)(MAX_DELAY * SAMPLE_RATE))

float left_buffer[FRAME_SIZE];
float right_buffer[FRAME_SIZE];
float cross_corr[2*FRAME_SIZE];
float fft_left_real[FRAME_SIZE], fft_left_imag[FRAME_SIZE];
float fft_right_real[FRAME_SIZE], fft_right_imag[FRAME_SIZE];

// ==========================
// VAD configuration & state
// ==========================
typedef struct {
    // adaptive noise floor (in dB)
    float noise_floor_db;

    // EMA coefficients for noise floor (separate up/down smoothing)
    float alpha_up;     // when signal > noise floor (fast)
    float alpha_down;   // when signal < noise floor (slower descent)

    // thresholds (dB)
    float threshold_db; // above noise floor => speech

    // counters / hangover
    int voice_counter;      // for hysteresis (frames)
    int voice_on_count;     // voice_counter >= voice_on_count -> voice_on
    int voice_off_count;    // voice_counter <= -voice_off_count -> voice_off
    int hangover_frames;    // keep voice ON for this many frames after drop

    // runtime
    int hangover_left;
    bool is_voice;
} vad_state_t;

vad_state_t vad_state;

void vad_init()
{
    // initial noise floor guess (very quiet)
    vad_state.noise_floor_db = -80.0f;

    // smoothing: choose values to control how quickly the noise floor follows
    vad_state.alpha_up   = 0.95f;   // when energy > floor, update with alpha_up
    vad_state.alpha_down = 0.995f;  // when energy < floor, update with alpha_down (slower)

    // threshold: how many dB above noise floor counts as voice
    vad_state.threshold_db = 8.0f; // voice if ~8 dB above noise floor

    // hysteresis & hangover
    vad_state.voice_counter   = 0;
    vad_state.voice_on_count  = 2;   // need 2 consecutive frames above threshold to flip ON
    vad_state.voice_off_count = 2;   // need 2 consecutive frames below to flip OFF (negative counts)
    vad_state.hangover_frames = 5;   // keep voiced for 5 frames after drop
    vad_state.hangover_left   = 0;
    vad_state.is_voice = false;
}

// Compute time-domain frame energy in linear units (mean square)
static inline float frame_energy(const float *buf, int N)
{
    double sum = 0.0;
    for (int i = 0; i < N; ++i) {
        double v = buf[i];
        sum += v * v;
    }
    return (float)(sum / N);
}

// Compute band energy using FFT arrays (magnitude-squared sum)
// band_low, band_high in Hz
static float band_energy_from_fft(const float *real, const float *imag, int N, float band_low, float band_high)
{
    float bin_width = (float)SAMPLE_RATE / (float)N;
    int k0 = (int)floorf(band_low / bin_width);
    int k1 = (int)ceilf(band_high / bin_width);
    if (k0 < 0) k0 = 0;
    if (k1 > N/2) k1 = N/2; // only need positive bins
    double sum = 0.0;
    for (int k = k0; k <= k1; ++k) {
        double re = real[k];
        double im = imag[k];
        sum += (re*re + im*im);
    }
    // normalize by number of bins to keep same dynamic range
    int nbins = (k1 - k0 + 1);
    if (nbins <= 0) return 0.0f;
    return (float)(sum / nbins);
}

// VAD processing per frame. Returns true if voice present.
bool vad_process_frame(const float *frame_time, const float *fft_real, const float *fft_imag)
{
    const float EPS = 1e-12f;
    // time-domain energy (linear)
    float eng = frame_energy(frame_time, FRAME_SIZE);
    // convert to dBFS-like value
    float eng_db = 10.0f * log10f(eng + EPS);

    // optional spectral band energy (useful to ignore low-frequency handling noise)
    float band_low = 300.0f;
    float band_high = 3400.0f;
    float band_eng = band_energy_from_fft(fft_real, fft_imag, FRAME_SIZE, band_low, band_high);
    float band_eng_db = 10.0f * log10f(band_eng + EPS);

    // We combine time energy and band energy: give more weight to band energy for voice
    // Weighted sum in dB domain (simple)
    float combined_db = 0.6f * band_eng_db + 0.4f * eng_db;

    // Update adaptive noise floor: separate dynamics for increases vs decreases
    if (combined_db > vad_state.noise_floor_db) {
        // noise floor should slowly rise when the environment gets louder
        vad_state.noise_floor_db = vad_state.alpha_up * vad_state.noise_floor_db + (1.0f - vad_state.alpha_up) * combined_db;
    } else {
        // noise floor should slowly fall (capture quieter moments) but typically slower than rise
        vad_state.noise_floor_db = vad_state.alpha_down * vad_state.noise_floor_db + (1.0f - vad_state.alpha_down) * combined_db;
    }

    // Compare to threshold
    float threshold = vad_state.noise_floor_db + vad_state.threshold_db;

    // Voice decision with hysteresis counter
    if (combined_db > threshold) {
        // candidate voiced
        vad_state.voice_counter++;
        if (vad_state.voice_counter >= vad_state.voice_on_count) {
            vad_state.is_voice = true;
            vad_state.hangover_left = vad_state.hangover_frames; // reset hangover
            // cap voice_counter to avoid overflow
            if (vad_state.voice_counter > 1000) vad_state.voice_counter = vad_state.voice_on_count;
        }
    } else {
        vad_state.voice_counter--;
        if (vad_state.voice_counter <= -vad_state.voice_off_count) {
            // start hangover countdown instead of immediate off
            if (vad_state.hangover_left > 0) {
                vad_state.hangover_left--;
            } else {
                vad_state.is_voice = false;
                // cap negative
                if (vad_state.voice_counter < -1000) vad_state.voice_counter = -vad_state.voice_off_count;
            }
        }
    }

    return vad_state.is_voice;
}

// ==========================
// Main loop (integrated with VAD)
// ==========================
int main(void)
{
    // your hardware init calls...
    // I2S_Init(sample_rate=SAMPLE_RATE, mode=STEREO_RX);
    // DMA_Init(...);
    // Enable_DMA_Interrupt();

    vad_init();

    while (true) {
        wait_until(DMA_FrameReady);  // triggered every FRAME_SIZE samples

        // Deinterleave I2S data (assume I2S_RX_Buffer exists)
        for (int i = 0; i < FRAME_SIZE; i++) {
            left_buffer[i]  = (float)I2S_RX_Buffer[2*i];      // Left channel
            right_buffer[i] = (float)I2S_RX_Buffer[2*i + 1];  // Right channel
        }

        // Windowing
        apply_hann_window(left_buffer, FRAME_SIZE);
        apply_hann_window(right_buffer, FRAME_SIZE);

        // FFT (compute both - VAD uses left FFT)
        FFT(left_buffer, fft_left_real, fft_left_imag, FRAME_SIZE);
        FFT(right_buffer, fft_right_real, fft_right_imag, FRAME_SIZE);

        // Run VAD using left channel (or combine left+right if you prefer)
        bool is_voice = vad_process_frame(left_buffer, fft_left_real, fft_left_imag);

        if (!is_voice) {
            // Option A: skip heavy GCC-PHAT and continue (saves CPU)
            // Option B: still run periodically for calibration
            // Here we skip:
            // You might still want to output "no voice" or a last-known angle
            UART_Printf("VAD: silence\n");
            continue;
        }

        // ==========================
        // GCC-PHAT processing (only when voice detected)
        // ==========================
        for (int k = 0; k < FRAME_SIZE; k++) {
            // Compute cross-spectrum: L(f) * conj(R(f))
            float real = fft_left_real[k]*fft_right_real[k] + fft_left_imag[k]*fft_right_imag[k];
            float imag = fft_left_imag[k]*fft_right_real[k] - fft_left_real[k]*fft_right_imag[k];

            // Apply PHAT weighting: normalize by magnitude
            float mag = sqrtf(real*real + imag*imag) + 1e-12f;
            real /= mag;
            imag /= mag;

            fft_left_real[k] = real;
            fft_left_imag[k] = imag;
        }

        // Inverse FFT → cross-correlation
        IFFT(fft_left_real, fft_left_imag, cross_corr, FRAME_SIZE);

        // Search for peak in cross-correlation within valid delay range
        int max_index = 0;
        float max_val = -1e9f;
        for (int n = -MAX_SAMPLES_DELAY; n <= MAX_SAMPLES_DELAY; n++) {
            // wrap index into [0..FRAME_SIZE-1] (circular)
            int idx = (n + FRAME_SIZE) % FRAME_SIZE;
            float val = cross_corr[idx];
            if (val > max_val) {
                max_val = val;
                max_index = n;
            }
        }

        // Convert index of max to time delay
        float delta_t = (float)max_index / (float)SAMPLE_RATE;  // seconds

        // Compute DOA angle
        float ratio = (SPEED_OF_SOUND * delta_t) / MIC_SPACING;
        if (ratio > 1.0f)  ratio = 1.0f;
        if (ratio < -1.0f) ratio = -1.0f;
        float angle_rad = asinf(ratio);
        float angle_deg = angle_rad * 180.0f / PI;

        UART_Printf("DOA: %.2f deg\n", angle_deg);
    }

    return 0;
}
