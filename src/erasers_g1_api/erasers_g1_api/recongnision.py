#!/usr/bin/env python3
# Copyright (c) 2026 Nakatogawa Laboratory. All rights reserved.

"""Unitree G1 の Whisper 音声認識 Action クライアントです．"""

from rclpy.node import Node
import smach

from nakalab_whisper_api.nakalab_whisper_api import VoiceRecognitionState

from typing import Optional
import math


class WhisperSpeechToText():
    """VoiceRecognitionState をラップして音声認識を実行する同期クライアントです．

    Parameters
    ----------
    node : Node
        Action 通信に使用する ROS 2 ノード．
    server_timeout_sec : float, optional
        Action サーバー接続待機のタイムアウト［s］．

    Methods
    -------
    recongnition
        VoiceRecognitionState を実行し，認識文を返します．
    cancel_recongnition_action
        互換性維持のためのキャンセルメソッドです．
    """

    __action_name = 'voice_recognition'
    __server_timeout_sec = 10.0

    def __init__(self, node: Node, server_timeout_sec: float = __server_timeout_sec):
        """音声認識クライアントを初期化します．

        Parameters
        ----------
        node : Node
            Action 通信に使用する ROS 2 ノード．
        server_timeout_sec : float, optional
            Action サーバー接続待機のタイムアウト［s］．

        Returns
        -------
        None

        Raises
        ------
        ValueError
            server_timeout_sec が正の有限値でない場合．
        TimeoutError
            Action サーバーへ接続できない場合．
        """
        if not math.isfinite(server_timeout_sec) or server_timeout_sec <= 0.0:
            raise ValueError('server_timeout_sec must be greater than zero.')
        self.__node = node
        self.__logger = node.get_logger()
        self.__server_timeout_sec = server_timeout_sec
        self.__state = VoiceRecognitionState(
            node=self.__node,
            language='en',
            server_timeout_sec=self.__server_timeout_sec,
            max_duration=30.0,
            action_name=self.__action_name,
        )

    @staticmethod
    def __validate_request(
        language: str,
        max_recongnition_time: float,
        minimum_scilent_time: float,
        success_keywards: Optional[list[str]],
    ) -> None:
        """音声認識要求の引数を検証します．

        Parameters
        ----------
        language : str
            認識言語コード．
        max_recongnition_time : float
            最大録音時間［s］．
        minimum_scilent_time : float
            発話後の無音判定時間［s］（互換性維持用引数）．
        success_keywards : Optional[list[str]]
            成功判定キーワードリスト．

        Returns
        -------
        None

        Raises
        ------
        ValueError
            引数が制約を満たさない場合．
        """
        if language not in ('', 'en', 'ja'):
            raise ValueError("language must be '', 'en', or 'ja'.")
        if not math.isfinite(max_recongnition_time) or max_recongnition_time <= 0.0:
            raise ValueError('max_recongnition_time must be greater than zero.')
        if not math.isfinite(minimum_scilent_time) or minimum_scilent_time <= 0.0:
            raise ValueError('minimum_scilent_time must be greater than zero.')
        if success_keywards is not None and not all(
            isinstance(kw, str) for kw in success_keywards
        ):
            raise ValueError('success_keywards must be a list of strings.')

    def recongnition(
        self,
        language: str = 'ja',
        max_recongnition_time: float = 30.0,
        minimum_scilent_time: float = 5.0,
        success_keywards: Optional[list[str]] = None,
    ) -> Optional[str]:
        """VoiceRecognitionState を用いて音声認識を実行します．

        Parameters
        ----------
        language : str, optional
            認識言語コード．空文字列は自動検出を指定します．
        max_recongnition_time : float, optional
            最大録音時間［s］．
        minimum_scilent_time : float, optional
            発話後の無音判定時間［s］（互換性維持用引数）．
        success_keywards : Optional[list[str]], optional
            成功判定として認識テキストに含まれるべきキーワード文字列のリスト．

        Returns
        -------
        Optional[str]
            成功時の認識文，タイムアウトまたは失敗時は None．

        Raises
        ------
        ValueError
            引数が不正な場合．
        """
        self.__validate_request(
            language,
            max_recongnition_time,
            minimum_scilent_time,
            success_keywards,
        )
        state = VoiceRecognitionState(
            node=self.__node,
            language=language,
            server_timeout_sec=self.__server_timeout_sec,
            max_duration=max_recongnition_time,
            action_name=self.__action_name,
        )
        userdata = smach.UserData()
        userdata.success_keywards = (
            list(success_keywards) if success_keywards is not None else []
        )
        outcome = state.execute(userdata)
        if outcome != 'success':
            self.__logger.warn(f'Voice recognition ended with outcome: {outcome}')
            return None
        return userdata.recong_text

    def cancel_recongnition_action(self) -> bool:
        """互換性維持のためのメソッドです．

        Returns
        -------
        bool
            常に False を返します．
        """
        return False
