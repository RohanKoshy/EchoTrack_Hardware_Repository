// ==========================
// Initialization
// ==========================
#define SAMPLE_RATE = 16000        // Hz
#define FRAME_SIZE  = 512          // samples per frame
#define SPEED_OF_SOUND = 343.0     // m/s
#define MIC_SPACING = 0.06         // 6 cm
#define MAX_DELAY = MIC_SPACING / SPEED_OF_SOUND
#define MAX_SAMPLES_DELAY = (int)(MAX_DELAY * SAMPLE_RATE)

float left_buffer[FRAME_SIZE];
float right_buffer[FRAME_SIZE];
float cross_corr[2*FRAME_SIZE];
float fft_left_real[FRAME_SIZE], fft_left_imag[FRAME_SIZE];
float fft_right_real[FRAME_SIZE], fft_right_imag[FRAME_SIZE];

// Setup I2S peripheral in stereo receive mode (Left/Right channels)
// TODO: Replace with actual hardware initialization code
I2S_Init(sample_rate=SAMPLE_RATE, mode=STEREO_RX);

// Configure DMA to fill buffer with interleaved samples
// TODO: Replace with actual DMA initialization code
DMA_Init(I2S_DMA_Channel, buffer_size=2*FRAME_SIZE);

// Enable interrupts when buffer full
// TODO: Replace with actual interrupt enabling code
Enable_DMA_Interrupt();

// ==========================
// Main loop
// ==========================
while (true) {
    wait_until(DMA_FrameReady);  // triggered every FRAME_SIZE samples

    //! Assume I2S_RX_Buffer is filled with interleaved samples: [L0, R0, L1, R1, ..., L(N-1), R(N-1)]
    // Deinterleave I2S data
    for (int i = 0; i < FRAME_SIZE; i++) {
        left_buffer[i]  = (float)I2S_RX_Buffer[2*i];      // Left channel
        right_buffer[i] = (float)I2S_RX_Buffer[2*i + 1];  // Right channel
    }

    // ==========================
    // Step 1: Windowing (optional)
    // ==========================
    //* Hann window reduces spectral leakage
    // TODO: Implement apply_hann_window function
    apply_hann_window(left_buffer, FRAME_SIZE);
    apply_hann_window(right_buffer, FRAME_SIZE);

    // ==========================
    // Step 2: FFT of both channels
    // ==========================
    // TODO: Implement FFT function
    FFT(left_buffer, fft_left_real, fft_left_imag, FRAME_SIZE);
    FFT(right_buffer, fft_right_real, fft_right_imag, FRAME_SIZE);

    // ==========================
    // Step 3: GCC-PHAT processing
    // ==========================
    //* Great for voice differentiation in noisy environments
    for (int k = 0; k < FRAME_SIZE; k++) {
        // Compute cross-spectrum: L(f) * conj(R(f))
        float real = fft_left_real[k]*fft_right_real[k] + fft_left_imag[k]*fft_right_imag[k];
        float imag = fft_left_imag[k]*fft_right_real[k] - fft_left_real[k]*fft_right_imag[k];

        // Apply PHAT weighting: normalize by magnitude
        float mag = sqrt(real*real + imag*imag) + 1e-12;
        real /= mag;
        imag /= mag;

        fft_left_real[k] = real;
        fft_left_imag[k] = imag;
    }

    // Inverse FFT → cross-correlation
    //* Generates time-domain cross-correlation array
    // TODO: Implement IFFT function
    IFFT(fft_left_real, fft_left_imag, cross_corr, FRAME_SIZE);

    // ==========================
    // Step 4: Find time delay
    // ==========================

    // Search for peak in cross-correlation within valid delay range
    int max_index = 0;
    float max_val = -1e9;
    for (int n = -MAX_SAMPLES_DELAY; n <= MAX_SAMPLES_DELAY; n++) {
        float val = cross_corr[(n + FRAME_SIZE) % FRAME_SIZE];
        if (val > max_val) {
            max_val = val;
            max_index = n;
        }
    }

    // Convert index of max to time delay
    float delta_t = (float)max_index / SAMPLE_RATE;  // seconds

    // ==========================
    // Step 5: Compute DOA angle
    // ==========================
    //* Using formula: angle = arcsin((c * delta_t) / d)
    float ratio = (SPEED_OF_SOUND * delta_t) / MIC_SPACING;
    if (ratio > 1.0)  ratio = 1.0; // Clamp to valid range so arcsin works
    if (ratio < -1.0) ratio = -1.0;

    float angle_rad = arcsin(ratio);
    // Convert to degrees
    float angle_deg = angle_rad * 180.0 / PI;

    // ==========================
    // Step 6: Output result
    // ==========================
    UART_Printf("DOA: %.2f deg\n", angle_deg);

    // or update display / send to host
}
