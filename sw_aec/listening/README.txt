8 kHz mono 16-bit WAV, 60 s. Outputs are from the C implementation (Q1.15, 64 taps, fixed mu = 0.05).
The far end talks alone for the first 20 s, then the near-end voice joins.

INPUTS
1_far_end_x.wav            far-end voice (what the loudspeaker plays)
2_near_end_s_ideal.wav     near-end voice alone: the perfect answer
3_echo_alone.wav           the echo as the microphone receives it
4_microphone_d.wav         microphone = echo, plus the near-end voice from 20 s

OUTPUTS, one file per method (same names as below)
5_A_baseline_old_detector.wav
      baseline, old detector (T 1.4, window 200)
5_B_retuned_detector.wav
      retuned detector (T 0.7, window 400)
5_C_retuned_plus_32bit_weights.wav
      B + 32-bit weights
5_D_retuned_32bit_plus_suppressor.wav
      C + residual echo suppressor (-4 dB)
5_E_two_filters.wav
      two filters (foreground / background)
5_F_two_filters_32bit.wav
      E + 32-bit weights
5_G_two_filters_32bit_suppressor.wav
      F + suppressor (all of it)

COMPARISON TRACKS (a beep separates the parts)
6_compare_both_talking.wav       30-38 s: microphone | A | B | E | G | ideal near-end voice
7_compare_start_far_end_only.wav first 8 s:  microphone | A | B | E | G

MEASUREMENTS (dBFS, lower leftover echo is better; roughness = std of the 10 ms output level)
method                                    leftover echo, dBFS   output  near-end  roughness
                                     5-20 s  20-60 snear talks   5-20 s    SDR dB       (dB)
A_baseline_old_detector               -50.2    -40.5    -38.0    -47.3      16.7       2.63
B_retuned_detector                    -48.6    -45.0    -43.3    -46.4      21.0       3.15
C_retuned_plus_32bit_weights          -48.8    -45.1    -43.3    -46.5      21.0       3.10
D_retuned_32bit_plus_suppressor       -48.8    -45.1    -43.3    -48.9      21.0       3.03
E_two_filters                         -47.4    -50.0    -50.2    -45.7      25.8       3.51   13 copies
F_two_filters_32bit                   -47.6    -50.4    -50.5    -45.8      25.9       3.45   11 copies
G_two_filters_32bit_suppressor        -47.6    -50.4    -50.5    -48.2      25.8       3.21   11 copies
