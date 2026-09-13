#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Play the sound files randomly from the directorties under the root specified as the first argument
"""
from pathlib import Path
from pydub import AudioSegment
from pydub.playback import play
from numpy.random import rand
import argparse

# play these file types 
file_types = [ "*.mp3", "*.wav" ]
files_root = "/mnt/c/linuxmirror"

def get_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=str, help="Path of the root to start search for files", default="/mnt/c/linuxmirror")
    return parser.parse_args()

def play_music(files_root):    
    # look for all files specified in file_types list from the given files root
    for f in file_types:
        files_2_play = [str(l) for l in (Path(files_root)).rglob(f)]
    prev_choice = -1
    # select it randomly and play it (dont repeat it)
    while True:
        choice2play = round(rand()*len(files_2_play))
        if prev_choice != choice2play:
            file_playing = files_2_play[choice2play]
            if not file_playing.find(".mp3") == -1:
                sound1 = AudioSegment.from_mp3(file_playing)
            elif not file_playing.find(".wav") == -1:
                sound1 = AudioSegment.from_wav(file_playing)
            else:
                print("check support with AudioSegment and add here for file ", file_playing)
            play(sound1)
            prev_choice = choice2play

if __name__ == "__main__":
    args = get_args()
    files_root = args.root
    play_music(files_root)