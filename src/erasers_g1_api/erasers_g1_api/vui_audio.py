"""G1 の VUI Action と音声ストリーミング再生を扱う API．"""

from array import array
import json
import math
from pathlib import Path
import queue
import struct
from threading import Condition, Event, Lock, Thread
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from erasers_g1_interfaces.action import VuiAudio
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile
from std_msgs.msg import String
from unitree_api.msg import Request as UnitreeRequest, Response as UnitreeResponse


def _is_node_in_running_executor(node):
    """ノードが稼働中の Executor に登録されているか判定する．"""
    executor = node.executor
    # Humble の remove_node は node.executor の弱参照を消さない．
    # 実際に Executor に登録されている場合だけ別スレッドの処理を待つ．
    return executor is not None and node in executor.get_nodes()


def wait_future(node, future, timeout_sec):
    """既存 Executor を外さず、期限付きで応答を待つ。"""
    if future.done():
        return True
    if _is_node_in_running_executor(node):
        completed = Event()
        future.add_done_callback(lambda _: completed.set())
        completed.wait(timeout_sec)
    else:
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
    return future.done()


def wait_event(node, event, timeout_sec):
    """既存 Executor を外さず、期限付きで Event の完了を待つ．"""
    if event.is_set():
        return True
    if _is_node_in_running_executor(node):
        return event.wait(timeout_sec)
    deadline = time.monotonic() + timeout_sec
    while not event.is_set():
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            return False
        rclpy.spin_once(node, timeout_sec=min(0.02, remaining))
    return event.is_set()


def wait_condition(node, predicate, timeout_sec, wake_condition=None):
    """既存 Executor を外さず、期限付きで条件成立を待つ．"""
    if predicate():
        return True
    deadline = time.monotonic() + timeout_sec
    if _is_node_in_running_executor(node):
        if wake_condition is not None:
            with wake_condition:
                while not predicate():
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        return False
                    wake_condition.wait(timeout=min(0.05, remaining))
            return True
        while not predicate():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return False
            time.sleep(min(0.02, remaining))
        return True

    while not predicate():
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            return False
        rclpy.spin_once(node, timeout_sec=min(0.02, remaining))
    return True


def parse_wav_header(header_bytes):
    """ストリーミング先頭の WAV ヘッダを解析し，音声形式と後続 PCM を返す．"""
    data = bytes(header_bytes)
    if len(data) < 12 or data[:4] != b"RIFF" or data[8:12] != b"WAVE":
        raise ValueError("Invalid RIFF/WAVE header")

    fmt_info = None
    offset = 12
    while offset + 8 <= len(data):
        chunk_id = data[offset:offset + 4]
        chunk_size = struct.unpack_from("<I", data, offset + 4)[0]
        payload_start = offset + 8
        if chunk_id == b"fmt ":
            if chunk_size < 16 or payload_start + 16 > len(data):
                raise ValueError("Truncated WAV fmt chunk")
            (
                format_tag,
                channels,
                sample_rate,
                _byte_rate,
                _block_align,
                bits_per_sample,
            ) = struct.unpack_from("<HHIIHH", data, payload_start)
            fmt_info = (format_tag, channels, sample_rate, bits_per_sample)
        elif chunk_id == b"data":
            if fmt_info is None:
                raise ValueError("Missing fmt chunk before data chunk")
            format_tag, channels, sample_rate, bits_per_sample = fmt_info
            if format_tag != 1:
                raise ValueError(f"Unsupported WAV format tag: {format_tag}")
            if channels not in (1, 2):
                raise ValueError(f"Unsupported channel count: {channels}")
            if sample_rate <= 0:
                raise ValueError(f"Invalid sample rate: {sample_rate}")
            if bits_per_sample not in (8, 16, 24, 32):
                raise ValueError(f"Unsupported bits per sample: {bits_per_sample}")
            return sample_rate, channels, bits_per_sample, data[payload_start:]

        # RIFF チャンクは 2 バイト境界へパディングされるため偶数長へ揃える．
        offset = payload_start + chunk_size + (chunk_size & 1)

    raise ValueError("Incomplete WAV header: data chunk not found")


class _PcmStreamConverter:
    """チャンク境界の位相連続性を保ちつつ PCM を 16kHz 1ch s16le へ逐次変換する．"""

    TARGET_RATE = 16000

    def __init__(self, sample_rate, channels, bits_per_sample):
        self._sample_rate = int(sample_rate)
        self._channels = int(channels)
        self._bits_per_sample = int(bits_per_sample)
        self._bytes_per_sample = self._bits_per_sample // 8
        self._block_align = self._channels * self._bytes_per_sample
        self._step = float(self._sample_rate) / float(self.TARGET_RATE)
        self._pending = bytearray()
        self._samples = np.empty(0, dtype=np.float64)
        self._next_pos = 0.0

    @property
    def is_passthrough(self):
        """入力形式が既に 16kHz 1ch s16le であるかを返す．"""
        return (
            self._sample_rate == self.TARGET_RATE
            and self._channels == 1
            and self._bits_per_sample == 16
        )

    def _decode_frames(self, frame_bytes):
        """PCM バイト列をモノラル正規化 float64 配列 [-1.0, 1.0) へ変換する．"""
        if self._bits_per_sample == 8:
            raw = np.frombuffer(frame_bytes, dtype=np.uint8).astype(np.float64)
            mono = (raw - 128.0) / 128.0
        elif self._bits_per_sample == 16:
            raw = np.frombuffer(frame_bytes, dtype="<i2").astype(np.float64)
            mono = raw / 32768.0
        elif self._bits_per_sample == 24:
            raw_u8 = np.frombuffer(frame_bytes, dtype=np.uint8).reshape(-1, 3)
            signed = (
                raw_u8[:, 0].astype(np.int32)
                | (raw_u8[:, 1].astype(np.int32) << 8)
                | (raw_u8[:, 2].astype(np.int32) << 16)
            )
            signed = np.where(signed & 0x800000, signed | ~0xFFFFFF, signed)
            mono = signed.astype(np.float64) / 8388608.0
        else:
            raw = np.frombuffer(frame_bytes, dtype="<i4").astype(np.float64)
            mono = raw / 2147483648.0

        if self._channels == 2:
            mono = mono.reshape(-1, 2).mean(axis=1)
        return mono

    @staticmethod
    def _encode_s16le(samples):
        """正規化 float64 配列を 16-bit signed little-endian バイト列へ変換する．"""
        if len(samples) == 0:
            return b""
        scaled = np.rint(samples * 32768.0)
        clipped = np.clip(scaled, -32768.0, 32767.0).astype("<i2")
        return clipped.tobytes()

    def convert(self, pcm_bytes):
        """入力 PCM チャンクを変換し，確定した 16kHz 1ch s16le バイト列を返す．"""
        if not pcm_bytes:
            return b""
        self._pending.extend(pcm_bytes)
        usable = len(self._pending) - (len(self._pending) % self._block_align)
        if usable <= 0:
            return b""
        frame_bytes = bytes(self._pending[:usable])
        del self._pending[:usable]

        if self.is_passthrough:
            return frame_bytes

        new_samples = self._decode_frames(frame_bytes)
        if len(new_samples) == 0:
            return b""

        if len(self._samples) > 0:
            self._samples = np.concatenate((self._samples, new_samples))
        else:
            self._samples = new_samples

        buf_len = len(self._samples)
        if buf_len < 2 or self._next_pos >= buf_len - 1:
            return b""

        count = int(math.floor((buf_len - 1 - self._next_pos) / self._step)) + 1
        positions = self._next_pos + np.arange(count, dtype=np.float64) * self._step
        positions = positions[positions < buf_len - 1]
        if len(positions) == 0:
            return b""

        left = np.floor(positions).astype(np.int64)
        frac = positions - left
        interpolated = self._samples[left] + (
            self._samples[left + 1] - self._samples[left]
        ) * frac

        self._next_pos = float(positions[-1]) + self._step
        drop = min(buf_len - 1, int(math.floor(self._next_pos)))
        if drop > 0:
            self._samples = self._samples[drop:]
            self._next_pos -= drop

        return self._encode_s16le(interpolated)

    def flush(self):
        """ストリーム終端に残ったサンプルを出力する．"""
        if self.is_passthrough:
            self._pending.clear()
            return b""
        if len(self._samples) == 0:
            return b""
        buf_len = len(self._samples)
        outputs = []
        while self._next_pos <= buf_len - 1 + 1e-9:
            left = min(buf_len - 1, int(math.floor(self._next_pos)))
            right = min(buf_len - 1, left + 1)
            frac = max(0.0, self._next_pos - left)
            outputs.append(
                self._samples[left] + (self._samples[right] - self._samples[left]) * frac
            )
            self._next_pos += self._step
        self._samples = np.empty(0, dtype=np.float64)
        self._next_pos = 0.0
        self._pending.clear()
        if not outputs:
            return b""
        return self._encode_s16le(np.asarray(outputs, dtype=np.float64))


class _ActionCalls:
    def __init__(self, node, action_type, topic, timeout_sec=120.0):
        if not math.isfinite(timeout_sec) or timeout_sec <= 0:
            raise ValueError("timeout_sec は正の有限値で指定してください")
        self.node = node
        self.timeout_sec = timeout_sec
        self.client = ActionClient(
            node, action_type, topic, callback_group=ReentrantCallbackGroup()
        )
        self._goal = None

    def send(self, goal, wait=True):
        if not self.client.wait_for_server(timeout_sec=2.0):
            return False
        future = self.client.send_goal_async(goal)
        if not wait_future(self.node, future, 3.0):
            # 遅れて受理された要求も放置しない。
            future.add_done_callback(self._cancel_late_goal)
            return False
        try:
            handle = future.result()
            if handle is None or not handle.accepted:
                return False
            self._goal = handle
            result_future = handle.get_result_async()
            result_future.add_done_callback(
                lambda _: self._clear_goal(handle)
            )
            if not wait:
                return True
            if not wait_future(self.node, result_future, self.timeout_sec):
                handle.cancel_goal_async()
                return False
            result = result_future.result()
            return (
                result.status == GoalStatus.STATUS_SUCCEEDED
                and bool(result.result.success)
            )
        except Exception as error:
            self.node.get_logger().error(f"音声 Action が失敗しました: {error}")
            return False

    def _clear_goal(self, handle):
        if self._goal is handle:
            self._goal = None

    @staticmethod
    def _cancel_late_goal(future):
        try:
            handle = future.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
        except Exception:
            pass

    def cancel(self):
        """実行中の音声要求をキャンセルする。"""
        handle = self._goal
        if handle is None:
            return False
        future = handle.cancel_goal_async()
        if not wait_future(self.node, future, 3.0):
            return False
        return bool(future.result().goals_canceling)


class _StreamingAudioSession:
    """単一発話分の逐次音声送信パイプラインと再生完了待機を管理する．"""

    def __init__(
        self,
        sender,
        app_name,
        stream_id,
        timeout_sec,
        prebuffer_sec=0.8,
        min_chunk_sec=0.6,
    ):
        self._sender = sender
        self._app_name = app_name
        self._stream_id = stream_id
        self._timeout_sec = timeout_sec
        self._prebuffer_bytes = int(round(max(0.0, float(prebuffer_sec)) * 32000.0))
        self._min_chunk_bytes = int(round(max(0.0, float(min_chunk_sec)) * 32000.0))
        self._queue = queue.Queue()
        self._cancel_event = Event()
        self._worker_done = Event()
        self._stop_lock = Lock()
        self._stop_sent = False
        self._converter = None
        self._baseline = None
        self._eof_queued = False
        self._last_send_started_at = 0.0
        self._last_chunk_bytes = 0
        self.chunks_sent = 0
        self.bytes_sent = 0
        self.error_message = ""
        self._worker = Thread(
            target=self._worker_loop,
            name=f"voicevox_stream_{stream_id}",
            daemon=True,
        )
        self._worker.start()

    def push_chunk(self, wav_chunk):
        """Feedback で受信した WAV ヘッダまたは PCM チャンクを投入する．"""
        if not wav_chunk or self._cancel_event.is_set() or self._eof_queued:
            return
        self._queue.put_nowait(bytes(wav_chunk))

    def finish_input(self):
        """入力ストリームの終端を通知する．"""
        if not self._eof_queued:
            self._eof_queued = True
            self._queue.put_nowait(None)

    def _send_stop_once(self):
        """このストリームに対する STOP_PLAY を高々 1 回だけ送信する．"""
        with self._stop_lock:
            if self._stop_sent or self.chunks_sent == 0:
                return False
            self._stop_sent = True
        return self._sender.send_stop_play(self._stream_id, timeout_sec=0.5)

    def cancel(self):
        """送信パイプラインを停止し，必要ならロボットへ STOP_PLAY を送る．"""
        self._cancel_event.set()
        self.finish_input()
        sent_before = self.chunks_sent > 0
        if sent_before:
            self._send_stop_once()
        return sent_before

    def wait_and_finalize(self, wait, playback_timeout_sec):
        """チャンク送信完了および必要時の再生完了まで待機する．"""
        self.finish_input()
        if not wait_event(self._sender.node, self._worker_done, playback_timeout_sec):
            self.cancel()
            return False

        if self._cancel_event.is_set() or self.error_message:
            return False
        if self.chunks_sent == 0:
            return False
        if not wait:
            return True

        completed = self._sender.wait_for_playback_completion(
            self._baseline,
            self.bytes_sent,
            playback_timeout_sec,
            self._cancel_event,
            last_send_started_at=self._last_send_started_at,
            last_chunk_bytes=self._last_chunk_bytes,
        )
        self._send_stop_once()
        return bool(completed)

    def _send_pcm(self, pcm_16k):
        """変換済み 16kHz PCM チャンクを START_PLAY (1003) で送信する．"""
        if not pcm_16k or self._cancel_event.is_set():
            return True
        if self._baseline is None:
            self._baseline = self._sender.audio_snapshot()
        send_started_at = time.monotonic()
        ok, err = self._sender.send_start_play(
            self._app_name,
            self._stream_id,
            pcm_16k,
            timeout_sec=self._timeout_sec,
            cancel_event=self._cancel_event,
        )
        if not ok:
            self.error_message = err or "START_PLAY failed"
            return False
        self._last_send_started_at = send_started_at
        self._last_chunk_bytes = len(pcm_16k)
        self.chunks_sent += 1
        self.bytes_sent += len(pcm_16k)
        return True

    def _process_raw_chunk(self, raw_chunk):
        """WAV ヘッダ解析および 16kHz 変換を行い，送信用バイト列を返す．"""
        if self._converter is None:
            if raw_chunk.startswith(b"RIFF"):
                sample_rate, channels, bits, trailing = parse_wav_header(raw_chunk)
                self._converter = _PcmStreamConverter(sample_rate, channels, bits)
                if trailing:
                    return self._converter.convert(trailing)
                return b""
            # ヘッダ未受信のまま生 PCM が来た場合は VOICEVOX 標準形式で扱う．
            self._converter = _PcmStreamConverter(24000, 1, 16)
        return self._converter.convert(raw_chunk)

    def _worker_loop(self):
        """プリバッファと最小バッチ単位でチャンクを結合しながら逐次送信する．"""
        try:
            pending_pcm = bytearray()
            eof_seen = False

            while not self._cancel_event.is_set() and not eof_seen:
                try:
                    item = self._queue.get(timeout=0.05)
                except queue.Empty:
                    continue

                if item is None:
                    eof_seen = True
                else:
                    converted = self._process_raw_chunk(item)
                    if converted:
                        pending_pcm.extend(converted)

                # 送信待ちやキュー内に滞留している後続チャンクをまとめて取り込む．
                while not self._cancel_event.is_set() and not eof_seen:
                    try:
                        extra = self._queue.get_nowait()
                    except queue.Empty:
                        break
                    if extra is None:
                        eof_seen = True
                        break
                    converted_extra = self._process_raw_chunk(extra)
                    if converted_extra:
                        pending_pcm.extend(converted_extra)

                target_bytes = (
                    self._prebuffer_bytes if self.chunks_sent == 0 else self._min_chunk_bytes
                )
                if pending_pcm and (eof_seen or len(pending_pcm) >= target_bytes):
                    payload = bytes(pending_pcm)
                    pending_pcm.clear()
                    if not self._send_pcm(payload):
                        break

            if not self._cancel_event.is_set() and not self.error_message:
                if self._converter is not None:
                    tail = self._converter.flush()
                    if tail:
                        self._send_pcm(tail)
        except Exception as error:
            self.error_message = str(error)
        finally:
            if self._cancel_event.is_set() and not self.error_message:
                self._send_stop_once()
            self._worker_done.set()


class _StreamingAudioSender:
    """Unitree Voice API (/api/voice/request) へ音声チャンクを逐次送信する．"""

    API_START_PLAY = 1003
    API_STOP_PLAY = 1004

    def __init__(
        self,
        node,
        request_topic="/api/voice/request",
        response_topic="/api/voice/response",
        audio_msg_topic="/audio_msg",
        app_name="erasers_g1_audio",
        api_timeout_sec=10.0,
        playback_completion_quiet_sec=0.15,
        playback_start_timeout_sec=5.0,
        playback_finish_grace_sec=10.0,
        prebuffer_sec=0.8,
        min_chunk_sec=0.6,
    ):
        self.node = node
        self._response_topic = response_topic
        self._app_name = app_name
        self._api_timeout_sec = api_timeout_sec
        self._quiet_sec = playback_completion_quiet_sec
        self._start_timeout_sec = playback_start_timeout_sec
        self._finish_grace_sec = playback_finish_grace_sec
        self._prebuffer_sec = max(0.0, float(prebuffer_sec))
        self._min_chunk_sec = max(0.0, float(min_chunk_sec))

        self._lock = Lock()
        self._next_id = max(1, time.monotonic_ns())
        self._stream_seq = 0
        self._pending = {}

        self._audio_condition = Condition()
        self._state_received = False
        self._last_state = None
        self._transition_seq = 0
        self._last_playing_seq = 0
        self._last_stopped_seq = 0
        self._last_playing_time = 0.0
        self._last_stopped_time = 0.0
        self._playing_events = []

        cb_group = ReentrantCallbackGroup()
        self._request_pub = node.create_publisher(
            UnitreeRequest, request_topic, QoSProfile(depth=10)
        )
        self._response_sub = node.create_subscription(
            UnitreeResponse,
            response_topic,
            self._response_callback,
            QoSProfile(depth=10),
            callback_group=cb_group,
        )
        self._audio_sub = node.create_subscription(
            String,
            audio_msg_topic,
            self._audio_msg_callback,
            QoSProfile(depth=10),
            callback_group=cb_group,
        )

    def is_ready(self):
        """Unitree 音声 API の送受信エンドポイントが揃っているか返す．"""
        return (
            self._request_pub.get_subscription_count() > 0
            and self.node.count_publishers(self._response_topic) > 0
        )

    def wait_ready(self, timeout_sec):
        """Unitree 音声 API エンドポイント接続を期限付きで待機する．"""
        return wait_condition(self.node, self.is_ready, timeout_sec)

    def start_session(self):
        """新しい逐次音声ストリーミングセッションを生成する．"""
        with self._lock:
            self._stream_seq += 1
            stream_id = f"erasers_g1_vv_{time.monotonic_ns()}_{self._stream_seq}"
        return _StreamingAudioSession(
            self,
            self._app_name,
            stream_id,
            self._api_timeout_sec,
            prebuffer_sec=self._prebuffer_sec,
            min_chunk_sec=self._min_chunk_sec,
        )

    def audio_snapshot(self):
        """現在の再生状態スナップショットを返す．"""
        with self._audio_condition:
            return {
                "transition_seq": self._transition_seq,
                "last_playing_seq": self._last_playing_seq,
                "last_stopped_seq": self._last_stopped_seq,
                "last_state": self._last_state,
                "state_received": self._state_received,
                "last_playing_time": self._last_playing_time,
                "last_stopped_time": self._last_stopped_time,
            }

    def _response_callback(self, msg):
        msg_id = int(msg.header.identity.id)
        with self._lock:
            entry = self._pending.get(msg_id)
            if entry is None:
                return
            entry["response"] = msg
            entry["event"].set()

    def _audio_msg_callback(self, msg):
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        if "play_state" not in payload:
            return
        state_val = payload["play_state"]
        if isinstance(state_val, bool) or not isinstance(state_val, int):
            return
        if state_val not in (0, 1):
            return
        with self._audio_condition:
            changed = (not self._state_received) or (self._last_state != state_val)
            self._state_received = True
            if changed:
                now = time.monotonic()
                self._last_state = state_val
                self._transition_seq += 1
                if state_val == 1:
                    self._last_playing_seq = self._transition_seq
                    self._last_playing_time = now
                    self._playing_events.append((self._transition_seq, now))
                    if len(self._playing_events) > 256:
                        del self._playing_events[:-256]
                else:
                    self._last_stopped_seq = self._transition_seq
                    self._last_stopped_time = now
                self._audio_condition.notify_all()

    def _first_playing_time_after(self, base_seq):
        """指定シーケンス以降で最初に観測された PLAYING 時刻を返す．"""
        for seq, played_at in self._playing_events:
            if seq > base_seq:
                return played_at
        return self._last_playing_time

    def _call_voice_api(
        self,
        api_id,
        param_dict,
        binary_bytes,
        timeout_sec,
        cancel_event=None,
        spin_if_standalone=False,
    ):
        """Unitree Voice API へ要求を送り，応答を待つ．"""
        done_event = Event()
        with self._lock:
            self._next_id += 1
            msg_id = self._next_id
            entry = {"event": done_event, "response": None}
            self._pending[msg_id] = entry

        req = UnitreeRequest()
        req.header.identity.id = msg_id
        req.header.identity.api_id = int(api_id)
        req.parameter = json.dumps(param_dict)
        req.binary = array("B", binary_bytes) if binary_bytes else array("B")

        try:
            self._request_pub.publish(req)
            if spin_if_standalone and not _is_node_in_running_executor(self.node):
                if not wait_event(self.node, done_event, timeout_sec):
                    return False, f"API {api_id} timed out"
            else:
                deadline = time.monotonic() + timeout_sec
                while not done_event.is_set():
                    if cancel_event is not None and cancel_event.is_set():
                        return False, "canceled"
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        return False, f"API {api_id} timed out"
                    done_event.wait(timeout=min(0.05, remaining))

            resp = entry["response"]
            if resp is None:
                return False, f"API {api_id} missing response"
            status_code = int(resp.header.status.code)
            if status_code != 0:
                return False, f"API {api_id} returned status_code={status_code}"
            return True, ""
        finally:
            with self._lock:
                self._pending.pop(msg_id, None)

    def send_start_play(self, app_name, stream_id, pcm_16k, timeout_sec, cancel_event):
        """START_PLAY (1003) で 16kHz PCM チャンクを送信する．"""
        return self._call_voice_api(
            self.API_START_PLAY,
            {"app_name": app_name, "stream_id": stream_id},
            pcm_16k,
            timeout_sec,
            cancel_event=cancel_event,
        )

    def send_stop_play(self, stream_id, timeout_sec=0.5):
        """STOP_PLAY (1004) で音声再生停止を送信する．"""
        ok, _ = self._call_voice_api(
            self.API_STOP_PLAY,
            {"app_name": stream_id},
            b"",
            timeout_sec,
            spin_if_standalone=True,
        )
        return ok

    def wait_for_playback_completion(
        self,
        baseline,
        bytes_sent,
        timeout_sec,
        cancel_event,
        last_send_started_at=0.0,
        last_chunk_bytes=0,
    ):
        """PLAYING 観測後，再生長と静穏時間を考慮して STOPPED 安定を待つ．"""
        base_seq = 0 if baseline is None else baseline["transition_seq"]
        start_timeout = min(self._start_timeout_sec, timeout_sec)

        def playing_observed():
            if cancel_event.is_set():
                return True
            with self._audio_condition:
                return self._state_received and self._last_playing_seq > base_seq

        if not wait_condition(
            self.node, playing_observed, start_timeout, wake_condition=self._audio_condition
        ):
            return False
        if cancel_event.is_set():
            return False

        with self._audio_condition:
            first_playing_time = self._first_playing_time_after(base_seq)

        expected_duration = float(bytes_sent) / 32000.0
        last_chunk_duration = float(last_chunk_bytes) / 32000.0
        finish_timeout = min(
            timeout_sec,
            max(self._start_timeout_sec, expected_duration + self._finish_grace_sec),
        )

        def stopped_stable():
            if cancel_event.is_set():
                return True
            with self._audio_condition:
                live_min_stop_seq = max(self._last_playing_seq, base_seq)
                if (
                    not self._state_received
                    or self._last_state != 0
                    or self._last_stopped_seq <= live_min_stop_seq
                ):
                    return False
                now = time.monotonic()
                quiet_ok = (now - self._last_stopped_time) >= self._quiet_sec
                duration_ok = (now - first_playing_time) >= max(
                    0.0, expected_duration - self._quiet_sec
                )
                tail_ok = (
                    last_send_started_at <= 0.0
                    or self._last_stopped_time >= last_send_started_at
                    or (now - last_send_started_at) >= last_chunk_duration
                )
                return quiet_ok and duration_ok and tail_ok

        if not wait_condition(
            self.node, stopped_stable, finish_timeout, wake_condition=self._audio_condition
        ):
            return False
        return not cancel_event.is_set()


class PlayAudio:
    """通知音をクライアント側で読み込み、WAV データとして送信する。"""

    def __init__(self, node, timeout_sec=120.0):
        self._calls = _ActionCalls(node, VuiAudio, "/vui_audio", timeout_sec)

    def play_wav_bytes(self, wav_bytes, wait=True, stop_after_play=True):
        """WAV を送信し、wait=True では再生完了を待つ。"""
        data = bytes(wav_bytes)
        if not data or len(data) > 10485760:
            raise ValueError("WAV のサイズは 1～10485760 byte にしてください")
        goal = VuiAudio.Goal()
        goal.source_type = VuiAudio.Goal.SOURCE_WAV_BYTES
        goal.audio_data = list(data)
        goal.stop_after_play = stop_after_play
        return self._calls.send(goal, wait)

    def play_file(self, file_path, wait=True, stop_after_play=True):
        """このクライアントから参照できるファイルを再生する。"""
        path = Path(file_path).expanduser()
        if path.stat().st_size > 10485760:
            raise ValueError("WAV が容量上限を超えています")
        return self.play_wav_bytes(path.read_bytes(), wait, stop_after_play)

    def _beep(self, filename, wait, stop_after_play):
        path = Path(get_package_share_directory("erasers_g1_common")) / "audio" / filename
        return self.play_file(path, wait, stop_after_play)

    def agree(self, wait=True, stop_after_play=True):
        """肯定の通知音を再生する。"""
        return self._beep("agree.wav", wait, stop_after_play)

    def disagree(self, wait=True, stop_after_play=True):
        """否定の通知音を再生する。"""
        return self._beep("disagree.wav", wait, stop_after_play)

    def voice_recong_pin(self, wait=True, stop_after_play=True):
        """音声認識の開始音を再生する。"""
        return self._beep("voice_recong_pin.wav", wait, stop_after_play)

    def cancel(self):
        """実行中の再生をキャンセルする。"""
        return self._calls.cancel()


class TTS:
    """旧インポート経路を保持する VuiTTS の互換ラッパー。"""

    def __init__(self, node, debug=False, timeout_sec=120.0):
        # 共通の音声転送処理を tts から使うため、循環インポートを避ける。
        from erasers_g1_api.tts import VuiTTS

        self._implementation = VuiTTS(node, debug, timeout_sec)

    def say(self, text, logger="info", wait=True):
        """VuiTTS の発話処理へ委譲する。"""
        return self._implementation.say(text, logger, wait)

    def audio(self, audio_path, logger="info", wait=True):
        """VuiTTS の WAV 再生処理へ委譲する。"""
        return self._implementation.audio(audio_path, logger, wait)

    def cancel(self):
        """VuiTTS のキャンセル処理へ委譲する。"""
        return self._implementation.cancel()
