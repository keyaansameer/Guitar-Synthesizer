#ifndef YIN_H
#define YIN_H

float YIN_DetectPitch(const float *samples,
                      int sample_count,
                      float sample_rate);

void YIN_SetServiceCallback(void (*callback)(void));

extern volatile int yin_detected_tau;
extern volatile int yin_low_candidate_rejected;

#endif