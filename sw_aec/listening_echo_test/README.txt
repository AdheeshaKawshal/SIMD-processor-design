8 kHz mono 16-bit, 60 s. Same far-end voice, same near-end voice (from 20 s) and same noise in all files;
only the level of the echo changes. The output is from the baseline C filter (old detector, fixed mu 0.05, 64 taps).

echo_full_*          echo as in the other tests
echo_minus12dB_*     echo 12 dB quieter (scale 0.25)
echo_none_*          no echo at all: the output should sound the same as the microphone

*_microphone.wav     what the microphone picks up
*_output_baseline.wav   the filter output

In the first 20 s only the far end talks, so the microphone holds only echo and hiss: this is where to hear whether the
echo is removed and whether it gets quieter with the echo level.
