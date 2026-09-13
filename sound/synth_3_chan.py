#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Play the sound files randomly from the directorties under the root specified as bass beats and synths combines all 3 channels then plays
"""
from pathlib import Path
from pydub import AudioSegment
from pydub.playback import play
from numpy.random import rand

# play these file types 
file_types = [ "*.mp3", "*.wav" ]
files_root_ba = "/mnt/c/linuxmirror/Bass"
files_root_bt = "/mnt/c/linuxmirror/Beats"
files_root_sy = "/mnt/c/linuxmirror/Synth"
INVERT_PHASE = False

def play_music_files():    
    # look for all files specified in file_types list from the given files root
    for f in file_types:
        files_2_play_ba = [str(l) for l in (Path(files_root_ba)).rglob(f)]
        files_2_play_bt = [str(l) for l in (Path(files_root_bt)).rglob(f)]
        files_2_play_sy = [str(l) for l in (Path(files_root_sy)).rglob(f)]
    # select it randomly and play it (dont repeat it)
    while True:
        choice2play = round(rand()*len(files_2_play_ba))
        file_playing1 = files_2_play_ba[choice2play]
        if not file_playing1.find(".mp3") == -1:
            sound1 = AudioSegment.from_mp3(file_playing1)
        elif not file_playing1.find(".wav") == -1:
            sound1 = AudioSegment.from_wav(file_playing1)
        else:
            print("check support with AudioSegment and add here for file ", file_playing1)
        if rand() >= 0.5 and INVERT_PHASE == True:
            sound1 = sound1.invert_phase()
        choice2play = round(rand()*len(files_2_play_bt))
        file_playing1 = files_2_play_bt[choice2play]
        if not file_playing1.find(".mp3") == -1:
            sound2 = AudioSegment.from_mp3(file_playing1)
        elif not file_playing1.find(".wav") == -1:
            sound2 = AudioSegment.from_wav(file_playing1)
        else:
            print("check support with AudioSegment and add here for file ", file_playing1)
        choice2play = round(rand()*len(files_2_play_sy))
        file_playing1 = files_2_play_sy[choice2play]
        if not file_playing1.find(".mp3") == -1:
            sound3 = AudioSegment.from_mp3(file_playing1)
        elif not file_playing1.find(".wav") == -1:
            sound3 = AudioSegment.from_wav(file_playing1)
        else:
            print("check support with AudioSegment and add here for file ", file_playing1)
	    # Merge the audio files
        combined1 = sound1.overlay(sound2)
        combined2 = combined1.overlay(sound3)
        play(combined2)

if __name__ == "__main__":
    play_music_files()