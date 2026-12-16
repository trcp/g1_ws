#!/usr/bin/env python3
"""G1 標準 TTS と VOICEVOX（話者 26）で短い発話を行う。"""

import rclpy
from rclpy.node import Node

from erasers_g1_api.tts import VuiTTS, VoicevoxTTS


def main():
    """再生完了を待ち、終了時に ROS ノードを片付ける。"""
    rclpy.init()
    node = Node("sample_tts")

    vui = VuiTTS(node)              # 英語用
    voicevox = VoicevoxTTS(node)    # 日本語用

    voicevox.say('これはテストです．生麦生米生卵生麦生米生卵生麦生米生卵生麦生米生卵生麦生米生卵生麦生米生卵生麦生米生卵')


if __name__ == "__main__":
    main()
