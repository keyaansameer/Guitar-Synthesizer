#ifndef NOTE_DETECTION_H
#define NOTE_DETECTION_H

typedef struct
{
    int note_index;
    int octave;
    float note_frequency;
    float cents;
    int tuning_status;
} NoteResult;

NoteResult Note_Detect(float frequency);

#endif