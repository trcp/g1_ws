"""G1 標準 TTS と VOICEVOX を共通の say API で扱う．"""

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.action import ActionClient
from rclpy.node import Node

from voicevox_ros2_msgs.action import Speaking as SpeakingAction
from erasers_g1_interfaces.action import VuiTTS as VuiTTSAction
from action_msgs.msg import GoalStatus

from erasers_g1_api.vui_audio import (
    _ActionCalls,
    _StreamingAudioSender,
    PlayAudio,
    wait_future,
)

from typing import Callable, Optional
from threading import Lock
import math


class VuiTTS:
    """G1 標準 TTS を ROS 2 の /vui_tts Action 経由で使用するクラス．

    Parameters
    ----------
    node : Node
        Action 通信に使用する ROS 2 ノード．
    debug : bool, optional
        True の場合は再生完了を待たずに返却する．
    timeout_sec : float, optional
        再生完了待機のタイムアウト［s］．
    speaker_id : int, optional
        G1 標準話者 ID（英語: 1，中国語: 0）．

    Methods
    -------
    say
        テキストを発話し，指定時はロボットの再生完了まで待機する．
    audio
        WAV ファイルを /vui_audio Action 経由で再生する．
    cancel
        実行中の発話・音声再生 Action をキャンセルする．
    """

    def __init__(
        self,
        node: Node,
        debug: bool = False,
        timeout_sec: float = 120.0,
        speaker_id: int = VuiTTSAction.Goal.ENGLISH,
    ):
        """G1 標準 TTS クライアントを初期化する．

        Parameters
        ----------
        node : Node
            Action 通信に使用する ROS 2 ノード．
        debug : bool, optional
            True の場合は再生完了を待たずに返却する．
        timeout_sec : float, optional
            再生完了待機のタイムアウト［s］．
        speaker_id : int, optional
            G1 標準話者 ID（英語: 1，中国語: 0）．

        Returns
        -------
        None

        Raises
        ------
        ValueError
            speaker_id または timeout_sec が不正な場合．
        """
        if (
            isinstance(speaker_id, bool)
            or not isinstance(speaker_id, int)
            or speaker_id not in (VuiTTSAction.Goal.ENGLISH, VuiTTSAction.Goal.CHINESE)
        ):
            raise ValueError("speaker_id は英語の 1 または中国語の 0 を指定してください")
        self._node = node
        self._debug = debug
        self.speaker_id = speaker_id
        self._tts = _ActionCalls(node, VuiTTSAction, "/vui_tts", timeout_sec)
        self._audio = PlayAudio(node, timeout_sec)


    def say(self, text: str, logger: str = "info", wait: bool = True) -> bool:
        """テキストを発話し，指定時はロボットの再生完了まで待機する．

        Parameters
        ----------
        text : str
            発話するテキスト．
        logger : str or bool, optional
            ログレベル（互換性のため bool 渡し時は wait として解釈する）．
        wait : bool, optional
            True の場合は再生完了まで待機する．

        Returns
        -------
        bool
            発話要求または再生が成功した場合 True．
        """
        if isinstance(logger, bool):
            wait, logger = logger, "info"
        if not isinstance(text, str) or not text.strip():
            return False
        if logger in ("info", "warn", "error", "debug"):
            getattr(self._node.get_logger(), logger)(text)
        goal = VuiTTSAction.Goal()
        goal.text = text
        goal.speaker_id = self.speaker_id
        return self._tts.send(goal, wait=wait and not self._debug)


    def audio(self, audio_path: str, logger: str = "info", wait: bool = True) -> bool:
        """WAV ファイルを /vui_audio Action 経由で再生する．

        Parameters
        ----------
        audio_path : str
            再生する WAV ファイルパス．
        logger : str or bool, optional
            互換維持用引数（bool 渡し時は wait として解釈する）．
        wait : bool, optional
            True の場合は再生完了まで待機する．

        Returns
        -------
        bool
            音声再生が成功した場合 True．
        """
        if isinstance(logger, bool):
            wait = logger
        return self._audio.play_file(audio_path, wait=wait and not self._debug)


    def cancel(self) -> bool:
        """実行中の発話・音声再生 Action をキャンセルする．

        Returns
        -------
        bool
            いずれかのキャンセルが受理された場合 True．
        """
        tts_canceled = self._tts.cancel()
        audio_canceled = self._audio.cancel()
        return tts_canceled or audio_canceled


class VoicevoxTTS:
    """VOICEVOX Action のチャンク生成を用いて G1 で逐次再生するクラス．

    Parameters
    ----------
    node : Node
        Action および Unitree Voice API 通信に使用する ROS 2 ノード．
    debug : bool, optional
        True の場合は再生完了を待たずに返却する．
    timeout_sec : float, optional
        ロボット音声再生待機のタイムアウト［s］．
    speaker_id : int, optional
        VOICEVOX 話者 ID（0〜127，既定値 24）．
    synthesis_timeout_sec : float, optional
        VOICEVOX 音声合成 Action のタイムアウト［s］．
    enable_interrogative_upspeak : bool, optional
        疑問文の語尾上げを有効にするか．
    pitch_scale : float, optional
        音高オフセット（0.0 で話者既定値）．
    intonation_scale : float, optional
        抑揚オフセット（0.0 で話者既定値）．
    speed_scale : float, optional
        話速オフセット（0.0 で話者既定値）．
    volume_scale : float, optional
        音量オフセット（0.0 で話者既定値）．
    stream_playback : bool, optional
        True の場合は Feedback の wav_chunk をロボットへ逐次送信する．
    playback_completion_quiet_sec : float, optional
        再生終了判定に必要な無音安定時間［s］．
    action_name : str, optional
        voicevox_ros2 の Speaking Action 名．
    server_wait_timeout_sec : float, optional
        Action サーバー／ロボット音声エンドポイント接続待機時間［s］．

    Methods
    -------
    synthesize
        VOICEVOX Speaking Action を実行して WAV バイト列を取得する．
    say
        テキストをチャンク生成しつつロボットへ逐次送信・発話する．
    audio
        WAV ファイルを /vui_audio Action 経由で再生する．
    cancel
        進行中の音声合成 Action およびロボット音声再生をキャンセルする．
    """

    def __init__(
        self,
        node: Node,
        debug: bool = False,
        timeout_sec: float = 120.0,
        speaker_id: int = 24,
        synthesis_timeout_sec: float = 120.0,
        enable_interrogative_upspeak: bool = True,
        pitch_scale: float = 0.0,
        intonation_scale: float = 0.0,
        speed_scale: float = 0.0,
        volume_scale: float = 0.0,
        stream_playback: bool = True,
        playback_completion_quiet_sec: float = 0.15,
        action_name: str = "/speak",
        server_wait_timeout_sec: float = 2.0,
        prebuffer_sec: float = 0.8,
        min_chunk_sec: float = 0.6,
    ):
        """VOICEVOX Action TTS クライアントを初期化する．

        Parameters
        ----------
        node : Node
            Action および Unitree Voice API 通信に使用する ROS 2 ノード．
        debug : bool, optional
            True の場合は再生完了を待たずに返却する．
        timeout_sec : float, optional
            ロボット音声再生待機のタイムアウト［s］．
        speaker_id : int, optional
            VOICEVOX 話者 ID（0〜127，既定値 24）．
        synthesis_timeout_sec : float, optional
            VOICEVOX 音声合成 Action のタイムアウト［s］．
        enable_interrogative_upspeak : bool, optional
            疑問文の語尾上げを有効にするか．
        pitch_scale : float, optional
            音高オフセット．
        intonation_scale : float, optional
            抑揚オフセット．
        speed_scale : float, optional
            話速オフセット．
        volume_scale : float, optional
            音量オフセット．
        stream_playback : bool, optional
            Feedback チャンク逐次再生を有効にするか．
        playback_completion_quiet_sec : float, optional
            再生完了判定の無音安定時間［s］．
        action_name : str, optional
            Speaking Action 名．
        server_wait_timeout_sec : float, optional
            接続待機のタイムアウト［s］．
        prebuffer_sec : float, optional
            初回 START_PLAY 送信前に蓄積するプリバッファ秒数［s］（0 で無効）．
        min_chunk_sec : float, optional
            2 回目以降の START_PLAY 送信でまとめる最小チャンク秒数［s］（0 で無効）．

        Returns
        -------
        None

        Raises
        ------
        ValueError
            各種 ID・スケール・タイムアウト引数が不正な場合．
        """
        self._validate_speaker_id(speaker_id)
        self._validate_positive_finite(timeout_sec, "timeout_sec")
        self._validate_positive_finite(synthesis_timeout_sec, "synthesis_timeout_sec")
        self._validate_positive_finite(
            playback_completion_quiet_sec, "playback_completion_quiet_sec"
        )
        self._validate_positive_finite(server_wait_timeout_sec, "server_wait_timeout_sec")
        self._validate_non_negative_finite(prebuffer_sec, "prebuffer_sec")
        self._validate_non_negative_finite(min_chunk_sec, "min_chunk_sec")
        self._validate_scale(pitch_scale, "pitch_scale")
        self._validate_scale(intonation_scale, "intonation_scale")
        self._validate_scale(speed_scale, "speed_scale")
        self._validate_scale(volume_scale, "volume_scale")
        if not isinstance(enable_interrogative_upspeak, bool):
            raise ValueError("enable_interrogative_upspeak must be a bool")
        if not isinstance(action_name, str) or not action_name.strip():
            raise ValueError("action_name must be a non-empty string")

        self._node = node
        self._logger = node.get_logger()
        self._debug = debug
        self._timeout_sec = float(timeout_sec)
        self.speaker_id = speaker_id
        self._synthesis_timeout_sec = float(synthesis_timeout_sec)
        self._enable_interrogative_upspeak = enable_interrogative_upspeak
        self._pitch_scale = float(pitch_scale)
        self._intonation_scale = float(intonation_scale)
        self._speed_scale = float(speed_scale)
        self._volume_scale = float(volume_scale)
        self._stream_playback = bool(stream_playback)
        self._server_wait_timeout_sec = float(server_wait_timeout_sec)

        self._cb_group = ReentrantCallbackGroup()
        self._speak_client = ActionClient(
            node,
            SpeakingAction,
            action_name,
            callback_group=self._cb_group,
        )
        self._audio = PlayAudio(node, timeout_sec)
        self._stream_sender = _StreamingAudioSender(
            node,
            api_timeout_sec=min(10.0, self._timeout_sec),
            playback_completion_quiet_sec=float(playback_completion_quiet_sec),
            prebuffer_sec=float(prebuffer_sec),
            min_chunk_sec=float(min_chunk_sec),
        )

        self._state_lock = Lock()
        self._active_synth_goal = None
        self._active_stream_session = None
        self._last_feedback_status: Optional[int] = None
        self._last_feedback_message: str = ""


    @property
    def last_feedback_status(self) -> Optional[int]:
        """最後に受信した Speaking Feedback のステータス定数を返す．

        Returns
        -------
        Optional[int]
            Feedback の status 値（未受信時は None）．
        """
        with self._state_lock:
            return self._last_feedback_status


    @property
    def last_feedback_message(self) -> str:
        """最後に受信した Speaking Feedback のメッセージを返す．

        Returns
        -------
        str
            Feedback の message 文字列．
        """
        with self._state_lock:
            return self._last_feedback_message


    @staticmethod
    def _validate_speaker_id(speaker_id: int) -> None:
        """話者 ID が int8 非負範囲内か検証する．"""
        if isinstance(speaker_id, bool) or not isinstance(speaker_id, int):
            raise ValueError("speaker_id must be an integer")
        if not 0 <= speaker_id <= 127:
            raise ValueError("speaker_id must be between 0 and 127")


    @staticmethod
    def _validate_positive_finite(value: float, name: str) -> None:
        """正の有限数値であるか検証する．"""
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a number")
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} must be positive and finite")


    @staticmethod
    def _validate_non_negative_finite(value: float, name: str) -> None:
        """0 以上の有限数値であるか検証する．"""
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a number")
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"{name} must be non-negative and finite")


    @staticmethod
    def _validate_scale(value: float, name: str) -> None:
        """音声パラメータオフセット値が有限数値であるか検証する．"""
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{name} must be a number")
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite")


    def _build_goal(
        self,
        text: str,
        speaker_id: Optional[int] = None,
        enable_interrogative_upspeak: Optional[bool] = None,
        pitch_scale: Optional[float] = None,
        intonation_scale: Optional[float] = None,
        speed_scale: Optional[float] = None,
        volume_scale: Optional[float] = None,
    ) -> SpeakingAction.Goal:
        """発話設定を検証し Speaking Action Goal を構築する．"""
        eff_speaker = self.speaker_id if speaker_id is None else speaker_id
        self._validate_speaker_id(eff_speaker)

        eff_upspeak = (
            self._enable_interrogative_upspeak
            if enable_interrogative_upspeak is None
            else enable_interrogative_upspeak
        )
        if not isinstance(eff_upspeak, bool):
            raise ValueError("enable_interrogative_upspeak must be a bool")

        eff_pitch = self._pitch_scale if pitch_scale is None else pitch_scale
        eff_intonation = (
            self._intonation_scale if intonation_scale is None else intonation_scale
        )
        eff_speed = self._speed_scale if speed_scale is None else speed_scale
        eff_volume = self._volume_scale if volume_scale is None else volume_scale

        self._validate_scale(eff_pitch, "pitch_scale")
        self._validate_scale(eff_intonation, "intonation_scale")
        self._validate_scale(eff_speed, "speed_scale")
        self._validate_scale(eff_volume, "volume_scale")

        goal = SpeakingAction.Goal()
        goal.speaker_id = eff_speaker
        goal.text = text
        goal.enable_interrogative_upspeak = eff_upspeak
        goal.pitch_scale = float(eff_pitch)
        goal.intonation_scale = float(eff_intonation)
        goal.speed_scale = float(eff_speed)
        goal.volume_scale = float(eff_volume)
        return goal


    @staticmethod
    def _cancel_late_goal(future) -> None:
        """タイムアウト後に遅延受理された Goal をキャンセルする．"""
        try:
            handle = future.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
        except Exception:
            pass


    def _clear_synth_goal(self, handle) -> None:
        """完了した合成 Goal ハンドルの参照を解放する．"""
        with self._state_lock:
            if self._active_synth_goal is handle:
                self._active_synth_goal = None


    def _execute_speaking_goal(
        self,
        goal: SpeakingAction.Goal,
        feedback_callback: Optional[Callable[[SpeakingAction.Feedback], None]] = None,
        chunk_consumer: Optional[Callable[[bytes], None]] = None,
    ) -> Optional[bytes]:
        """Speaking Action サーバーへ Goal を送信し，Feedback 処理と結果待機を行う．"""
        if not self._speak_client.wait_for_server(
            timeout_sec=self._server_wait_timeout_sec
        ):
            self._logger.error("VOICEVOX Speaking action server (/speak) is unavailable.")
            return None

        collected_chunks = []

        def _on_feedback(feedback_msg) -> None:
            fb = feedback_msg.feedback
            with self._state_lock:
                self._last_feedback_status = int(fb.status)
                self._last_feedback_message = str(fb.message)

            if fb.wav_chunk:
                chunk_bytes = bytes(fb.wav_chunk)
                collected_chunks.append(chunk_bytes)
                if chunk_consumer is not None:
                    chunk_consumer(chunk_bytes)

            if feedback_callback is not None:
                try:
                    feedback_callback(fb)
                except Exception as error:
                    self._logger.warn(f"Feedback callback failed: {error}")

        send_future = self._speak_client.send_goal_async(
            goal, feedback_callback=_on_feedback
        )
        try:
            if not wait_future(self._node, send_future, 3.0):
                send_future.add_done_callback(self._cancel_late_goal)
                self._logger.error("Timed out waiting for Speaking goal acceptance.")
                return None

            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                self._logger.warn("Speaking goal was rejected by voicevox_ros2.")
                return None

            with self._state_lock:
                self._active_synth_goal = goal_handle

            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(lambda _: self._clear_synth_goal(goal_handle))

            if not wait_future(self._node, result_future, self._synthesis_timeout_sec):
                goal_handle.cancel_goal_async()
                self._logger.error("VOICEVOX Speaking action timed out.")
                return None

            result_response = result_future.result()
            if result_response is None:
                self._logger.error("VOICEVOX Speaking action returned no result.")
                return None
            if result_response.status == GoalStatus.STATUS_CANCELED:
                self._logger.warn("VOICEVOX Speaking action was canceled.")
                return None
            if (
                result_response.status != GoalStatus.STATUS_SUCCEEDED
                or not bool(result_response.result.success)
            ):
                self._logger.error("VOICEVOX speech synthesis failed.")
                return None

            wav_bytes = (
                bytes(result_response.result.wav_data)
                if result_response.result.wav_data
                else b"".join(collected_chunks)
            )
            if not wav_bytes or (len(wav_bytes) <= 44 and wav_bytes.startswith(b"RIFF")):
                self._logger.error("VOICEVOX produced empty audio data.")
                return None
            return wav_bytes
        except KeyboardInterrupt:
            self.cancel()
            raise
        except Exception as error:
            self._logger.error(f"VOICEVOX Speaking action error: {error}")
            return None


    def synthesize(
        self,
        text: str,
        speaker_id: Optional[int] = None,
        enable_interrogative_upspeak: Optional[bool] = None,
        pitch_scale: Optional[float] = None,
        intonation_scale: Optional[float] = None,
        speed_scale: Optional[float] = None,
        volume_scale: Optional[float] = None,
        feedback_callback: Optional[Callable[[SpeakingAction.Feedback], None]] = None,
    ) -> Optional[bytes]:
        """テキストを VOICEVOX Speaking Action で合成し WAV バイト列を返す．

        Parameters
        ----------
        text : str
            音声合成するテキスト．
        speaker_id : Optional[int], optional
            一時的に上書きする話者 ID（None 時はインスタンス設定を使用）．
        enable_interrogative_upspeak : Optional[bool], optional
            疑問文語尾上げの上書き設定．
        pitch_scale : Optional[float], optional
            音高オフセットの上書き設定．
        intonation_scale : Optional[float], optional
            抑揚オフセットの上書き設定．
        speed_scale : Optional[float], optional
            話速オフセットの上書き設定．
        volume_scale : Optional[float], optional
            音量オフセットの上書き設定．
        feedback_callback : Optional[Callable[[SpeakingAction.Feedback], None]], optional
            Action Feedback 受信時に呼び出すコールバック．

        Returns
        -------
        Optional[bytes]
            合成成功時は WAV バイト列，失敗・キャンセル時は None．

        Raises
        ------
        ValueError
            上書きパラメータの型・範囲が不正な場合．
        KeyboardInterrupt
            実行中に中断割り込みが発生した場合．
        """
        if not isinstance(text, str) or not text.strip():
            self._logger.warn("The text is empty.")
            return None
        goal = self._build_goal(
            text=text,
            speaker_id=speaker_id,
            enable_interrogative_upspeak=enable_interrogative_upspeak,
            pitch_scale=pitch_scale,
            intonation_scale=intonation_scale,
            speed_scale=speed_scale,
            volume_scale=volume_scale,
        )
        return self._execute_speaking_goal(goal, feedback_callback=feedback_callback)


    def say(
        self,
        text: str,
        logger: str = "info",
        wait: bool = True,
        *,
        speaker_id: Optional[int] = None,
        enable_interrogative_upspeak: Optional[bool] = None,
        pitch_scale: Optional[float] = None,
        intonation_scale: Optional[float] = None,
        speed_scale: Optional[float] = None,
        volume_scale: Optional[float] = None,
        feedback_callback: Optional[Callable[[SpeakingAction.Feedback], None]] = None,
    ) -> bool:
        """テキストをチャンク生成しつつ逐次ロボットへ送信し発話する．

        Parameters
        ----------
        text : str
            発話するテキスト．
        logger : str or bool, optional
            発話ログ出力レベル（互換性のため bool 渡し時は wait として解釈する）．
        wait : bool, optional
            True の場合は実機ロボットの再生完了まで待機する．
        speaker_id : Optional[int], optional
            発話単位で上書きする話者 ID．
        enable_interrogative_upspeak : Optional[bool], optional
            発話単位で上書きする疑問文語尾上げ設定．
        pitch_scale : Optional[float], optional
            発話単位で上書きする音高オフセット．
        intonation_scale : Optional[float], optional
            発話単位で上書きする抑揚オフセット．
        speed_scale : Optional[float], optional
            発話単位で上書きする話速オフセット．
        volume_scale : Optional[float], optional
            発話単位で上書きする音量オフセット．
        feedback_callback : Optional[Callable[[SpeakingAction.Feedback], None]], optional
            Action Feedback 受信時のユーザーコールバック．

        Returns
        -------
        bool
            合成およびロボット再生（または要求送信）が成功した場合 True．

        Raises
        ------
        ValueError
            発話パラメータが不正な場合．
        KeyboardInterrupt
            実行中に中断割り込みが発生した場合．
        """
        if isinstance(logger, bool):
            wait, logger = logger, "info"
        if not isinstance(text, str) or not text.strip():
            self._logger.warn("The text is empty.")
            return False
        if logger in ("info", "warn", "error", "debug"):
            getattr(self._logger, logger)(text)

        goal = self._build_goal(
            text=text,
            speaker_id=speaker_id,
            enable_interrogative_upspeak=enable_interrogative_upspeak,
            pitch_scale=pitch_scale,
            intonation_scale=intonation_scale,
            speed_scale=speed_scale,
            volume_scale=volume_scale,
        )

        effective_wait = bool(wait and not self._debug)
        stream_session = None
        if self._stream_playback and self._stream_sender.wait_ready(
            self._server_wait_timeout_sec
        ):
            stream_session = self._stream_sender.start_session()
            with self._state_lock:
                self._active_stream_session = stream_session

        try:
            wav_bytes = self._execute_speaking_goal(
                goal,
                feedback_callback=feedback_callback,
                chunk_consumer=(
                    stream_session.push_chunk if stream_session is not None else None
                ),
            )
            if wav_bytes is None:
                if stream_session is not None:
                    stream_session.cancel()
                return False

            if stream_session is not None:
                # 送信中または蓄積済みチャンクがあれば逐次ストリーミングで完了を待つ．
                if stream_session.wait_and_finalize(
                    wait=effective_wait,
                    playback_timeout_sec=self._timeout_sec,
                ):
                    return True
                # use_chunk=False 等でチャンクが 1 件も送られなかった場合のみ /vui_audio へフォールバックする．
                if stream_session.chunks_sent == 0 and not stream_session.error_message:
                    return self._audio.play_wav_bytes(wav_bytes, wait=effective_wait)
                return False

            return self._audio.play_wav_bytes(wav_bytes, wait=effective_wait)
        except KeyboardInterrupt:
            self.cancel()
            raise
        finally:
            if stream_session is not None:
                with self._state_lock:
                    if self._active_stream_session is stream_session:
                        self._active_stream_session = None


    def audio(self, audio_path: str, logger: str = "info", wait: bool = True) -> bool:
        """WAV ファイルを /vui_audio Action 経由で再生する．

        Parameters
        ----------
        audio_path : str
            再生する WAV ファイルパス．
        logger : str or bool, optional
            互換維持用引数（bool 渡し時は wait として解釈する）．
        wait : bool, optional
            True の場合は再生完了まで待機する．

        Returns
        -------
        bool
            音声再生が成功した場合 True．
        """
        if isinstance(logger, bool):
            wait = logger
        return self._audio.play_file(audio_path, wait=wait and not self._debug)


    def cancel(self) -> bool:
        """進行中の VOICEVOX 合成 Action およびロボット再生をキャンセルする．

        Returns
        -------
        bool
            合成または再生のいずれかでキャンセル要求が受理された場合 True．
        """
        canceled = False
        with self._state_lock:
            synth_goal = self._active_synth_goal
            stream_session = self._active_stream_session

        if synth_goal is not None:
            try:
                cancel_future = synth_goal.cancel_goal_async()
                if wait_future(self._node, cancel_future, 3.0):
                    resp = cancel_future.result()
                    if resp is not None and bool(resp.goals_canceling):
                        canceled = True
            except Exception as error:
                self._logger.warn(f"Failed to cancel Speaking goal: {error}")

        if stream_session is not None and stream_session.cancel():
            canceled = True

        if self._audio.cancel():
            canceled = True

        return canceled


# 既存の from erasers_g1_api.tts import TTS を維持する。
TTS = VuiTTS

__all__ = ["VuiTTS", "VoicevoxTTS", "TTS"]
