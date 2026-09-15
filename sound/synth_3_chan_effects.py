#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
  Play the sound files randomly from the directorties under the root specified as bass beats and synths combines all 3 channels then plays
  pip install pydub numpy scipy
"""
from pathlib import Path
from pydub import AudioSegment
from pydub.playback import play
from numpy.random import rand
import numpy as np
from scipy.signal import resample
from pydub.utils import get_array_type
from scipy.signal import stft, istft

# play these file types 
file_types = [ "*.mp3", "*.wav" ]
files_root_ba = "/mnt/c/linuxmirror/Bass"
files_root_bt = "/mnt/c/linuxmirror/Beats"
files_root_sy = "/mnt/c/linuxmirror/Synth"
INVERT_PHASE = False
# number of times to repeat play the sample
REPEATS = 3
# each effect option can be turned on/off or per channel disabled/enabled (if array [])
PITCH_SHIFTS = [1, 0, 0]
CHG_SPEED = 1
SPD_FACTOR = 0.9
FMT_SHIFT = [0, 1, 0]
F_FACTOR = 1.2
ADD_ECHO = [0, 1, 0]
delay=500 
decay=1000
DO_ALL = [0, 0, 0]

def pitch_shift(audio, semitones):
    # AudioSegment to NumPy
    samples = np.array(audio.get_array_of_samples())

    if audio.channels > 1:
        samples = samples.reshape((-1, audio.channels))

    factor = 2 ** (semitones / 12)
    new_length = int(len(samples) / factor)

    new_samples = resample(samples, new_length)

    new_audio = audio._spawn(new_samples.astype(get_array_type(audio.sample_width)))
    return new_audio.set_frame_rate(int(audio.frame_rate * factor))

def change_speed(audio, speed_factor):
    new_audio = audio._spawn(audio.raw_data, overrides={"frame_rate": int(audio.frame_rate * speed_factor)})
    return new_audio.set_frame_rate(audio.frame_rate)

def formant_shift(audio, shift_factor):
    samples = np.array(audio.get_array_of_samples()).astype(np.float32)

    f, t, Zxx = stft(samples, fs=audio.frame_rate, nperseg=1024)

    new_f = f * shift_factor
    new_Zxx = np.zeros_like(Zxx)
    for i in range(len(t)):
        new_Zxx[:, i] = np.interp(f, new_f, Zxx[:, i])

    _, new_samples = istft(new_Zxx, fs=audio.frame_rate, nperseg=1024)

    new_audio = audio._spawn(new_samples.astype(np.int16))
    return new_audio

def add_echo(audio, delay, decay):
    echo = audio.fade_out(duration=decay)
    silence = AudioSegment.silent(duration=delay)
    return audio.overlay(silence + echo)

def do_all_effect(audio, pitch_semitones, speed_factor, formant_shift_factor, echo_delay, echo_decay):
    audio = pitch_shift(audio, pitch_semitones)   
    audio = change_speed(audio, speed_factor)    
    audio = formant_shift(audio, formant_shift_factor)
    audio = add_echo(audio, echo_delay, echo_decay) 
    return audio

def play_music_files():    
    # look for all files specified in file_types list from the given files root
    for f in file_types:
        files_2_play_ba = [str(l) for l in (Path(files_root_ba)).rglob(f)]
        files_2_play_bt = [str(l) for l in (Path(files_root_bt)).rglob(f)]
        files_2_play_sy = [str(l) for l in (Path(files_root_sy)).rglob(f)]
    # select it randomly and play it (dont repeat it)
    cnt = 0
    while True:
        RUN_REP = REPEATS
        priut("==========================================================================")
        choice2play = round(rand()*len(files_2_play_ba))
        file_playing1 = files_2_play_ba[choice2play]
        print(file_playing1)
        if not file_playing1.find(".mp3") == -1:
            sound1 = AudioSegment.from_mp3(file_playing1)
        elif not file_playing1.find(".wav") == -1:
            sound1 = AudioSegment.from_wav(file_playing1)
        else:
            print("check support with AudioSegment and add here for file ", file_playing1)
        if rand() >= 0.5 and INVERT_PHASE == True:
            sound1 = sound1.invert_phase()
        if rand() > 0.5 and PITCH_SHIFTS[0] == 1:
            sound1 = pitch_shift(sound1, 4)                           # 4 semitones shift
        if CHG_SPEED == 1:
            sound1 = change_speed(sound1, SPD_FACTOR)    
        if FMT_SHIFT[0] == 1:
            sound1 = formant_shift(sound1, F_FACTOR)
        if ADD_ECHO[0] == 1:
            sound1 = add_echo(sound1, delay, decay)  
        if DO_ALL[0] == 1:
            sound1 = do_all_effect(sound1, pitch_semitones=2, speed_factor=1.1, formant_shift_factor=1.1, echo_delay=300, echo_decay=500)             
        choice2play = round(rand()*len(files_2_play_bt))
        file_playing1 = files_2_play_bt[choice2play]
        print(file_playing1)
        if not file_playing1.find(".mp3") == -1:
            sound2 = AudioSegment.from_mp3(file_playing1)
        elif not file_playing1.find(".wav") == -1:
            sound2 = AudioSegment.from_wav(file_playing1)
        else:
            print("check support with AudioSegment and add here for file ", file_playing1)
        if CHG_SPEED == 1:
            sound2 = change_speed(sound2, SPD_FACTOR) 
        if FMT_SHIFT[1] == 1:
            sound2 = formant_shift(sound2, F_FACTOR) 
        if ADD_ECHO[1] == 1:
            sound2 = add_echo(sound2, delay, decay)  
        if DO_ALL[1] == 1:
            sound2 = do_all_effect(sound2, pitch_semitones=2, speed_factor=1.1, formant_shift_factor=1.1, echo_delay=300, echo_decay=500)             
        choice2play = round(rand()*len(files_2_play_sy))
        file_playing1 = files_2_play_sy[choice2play]
        print(file_playing1)
        if not file_playing1.find(".mp3") == -1:
            sound3 = AudioSegment.from_mp3(file_playing1)
        elif not file_playing1.find(".wav") == -1:
            sound3 = AudioSegment.from_wav(file_playing1)
        else:
            print("check support with AudioSegment and add here for file ", file_playing1)
        priut("==========================================================================")
        if CHG_SPEED == 1:
            sound3 = change_speed(sound3, SPD_FACTOR)
        if FMT_SHIFT[2] == 1:
            sound3 = formant_shift(sound3, F_FACTOR)
        if ADD_ECHO[2] == 1:
            sound3 = add_echo(sound3, delay, decay)
        if DO_ALL[2] == 1:
            sound3 = do_all_effect(sound3, pitch_semitones=2, speed_factor=1.1, formant_shift_factor=1.1, echo_delay=300, echo_decay=500)
	    # Merge the audio files
        combined1 = sound1.overlay(sound2)
        combined2 = combined1.overlay(sound3)
        while RUN_REP >= 0:
            play(combined2)
            RUN_REP -= 1
        combined2.export(f"audio{cnt}.wav", format="wav")
        cnt += 1
if __name__ == "__main__":
    play_music_files()