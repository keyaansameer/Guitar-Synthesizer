#include "note_detection.h"
#include <math.h>

#define A4_FREQUENCY 440.0f

NoteResult Note_Detect(float frequency)
{
    NoteResult result;

    /* Default values for no valid frequency */
    result.note_index = -1;
    result.octave = -1;
    result.note_frequency = 0.0f;
    result.cents = 0.0f;
    result.tuning_status = 0;

    if (frequency <= 0.0f)
    {
        return result;
    }

    /*
     * Find number of semitones away from A4.
     */
    float semitone_difference =
        12.0f * log2f(frequency / A4_FREQUENCY);

    int nearest_semitone =
        (int)roundf(semitone_difference);

    /*
     * MIDI note number:
     * A4 = MIDI note 69
     */
    int midi_note = 69 + nearest_semitone;

    /*
     * Convert MIDI number into note index.
     *
     * 0  = C
     * 1  = C#
     * 2  = D
     * 3  = D#
     * 4  = E
     * 5  = F
     * 6  = F#
     * 7  = G
     * 8  = G#
     * 9  = A
     * 10 = A#
     * 11 = B
     */
    result.note_index = midi_note % 12;

    result.octave =
        (midi_note / 12) - 1;

    /*
     * Calculate the exact ideal frequency
     * of the nearest musical note.
     */
    result.note_frequency =
        A4_FREQUENCY *
        powf(2.0f,
             (float)(midi_note - 69) / 12.0f);

    /*
     * Calculate tuning error in cents.
     */
    result.cents =
        1200.0f *
        log2f(frequency / result.note_frequency);

    /*
     * Tuning tolerance:
     * within +/- 5 cents = IN TUNE
     */
    if (result.cents < -5.0f)
    {
        result.tuning_status = -1;   // FLAT
    }
    else if (result.cents > 5.0f)
    {
        result.tuning_status = 1;    // SHARP
    }
    else
    {
        result.tuning_status = 0;    // IN TUNE
    }

    return result;
}