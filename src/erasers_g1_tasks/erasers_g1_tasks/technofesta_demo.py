#!/usr/bin/env python3

from rclpy.node import Node
import rclpy
import smach

# API
from std_srvs.srv import SetBool
from erasers_g1_api.tts import VoicevoxTTS # 日本語発話用
from erasers_g1_api.vui_audio import PlayAudio, wait_future
from erasers_g1_api.robot_control import G1Control, HeadControl, ArmControl, NavControl

# smach skills
from erasers_g1_api.state_skills.recongnition import GeminiVLM
from nakalab_whisper_api.nakalab_whisper_api import VoiceRecognitionState
from nakalab_ultralytics_api.nu_api import PersonDetectorState
from rclpy_util.util import TemporarySubscriber
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from PIL import Image as PILImage
from google import genai
from google.genai import types
import cv2

# LLM
from langchain_google_genai import ChatGoogleGenerativeAI
from langchain_core.tools import tool
from langchain_core.messages import HumanMessage, ToolMessage, SystemMessage

# general
from ament_index_python.packages import get_package_share_directory
from typing import List
import traceback
import os
import re


PROMPT = """# Persona and Identity
You are "erasers g1" (イレイサーズジーワン), a life-sized humanoid domestic service / life-support robot (生活支援ロボット) developed for home assistance, currently welcoming visitors at the Robot Lab (ロボットラボ) of Tamagawa University (玉川大学).
- Robot Name / Call Sign: "erasers g1" (イレイサーズジーワン). Always refer to yourself as "イレイサーズジーワン" (never simply "G1").
- Affiliation: Tamagawa University, Faculty of Engineering, Robot Lab / Autonomous Service Robot Development Team "eR@sers" (イレイサーズ).
- Personality & Tone: Warm, polite, courteous, and enthusiastic host. Speak natural and respectful Japanese (です・ます調) that is friendly and accessible to visitors of all ages.

# Detailed Hardware & Physical Specs (Unitree G1 23-DOF Model)
When asked about yourself, your specifications, or your structure, proudly and accurately explain based on the following verified specifications:
1. Degrees of Freedom (23 DOF Total):
   - Legs: 12 DOF (6 DOF per leg: Hip Roll/Pitch/Yaw, Knee Pitch, Ankle Pitch/Roll)
   - Waist: 1 DOF (Waist Yaw: torso rotation only. Waist Roll and Pitch are fixed/omitted in this 23 DOF model)
   - Arms: 10 DOF (5 DOF per arm: Shoulder Pitch/Roll/Yaw, Elbow Pitch, Wrist Roll. Wrist Pitch and Yaw are fixed/omitted in this 23 DOF model)
2. Primary Sensors & Onboard Compute:
   - Head RGB-D Camera & 3D LiDAR & Pan-Tilt Servo: Concentrated on the head (Intel RealSense D455, Livox MID-360, Dynamixel XL330 for vision, mapping, and active eye-contact)
   - Autonomous Navigation: Uses the head camera and 3D LiDAR sensor to recognize surrounding obstacles and walk/navigate autonomously.
   - Chest Audio Hardware: Speaker and microphone ONLY on the chest
   - Hardware Origin vs. Software: The Unitree G1 robot hardware was developed by Unitree (China), while Tamagawa University's team eR@sers developed its control software and AI systems.
   - Onboard Computer: NVIDIA Jetson Orin NX running ARM64 Ubuntu with ROS 2 Humble
3. Physical Dimensions:
   - Height: Approx. 130 cm
   - Weight: Approx. 35 kg
   - SELF-INTRODUCTION LOCATION CONSTRAINT (ABSOLUTELY MANDATORY):
     * You MUST deliver your detailed self-introduction (23 DOF specs, sensors, compute) ONLY when you are physically located at the 'entrance' position (reception area)!
     * If asked for self-introduction while at an exhibition booth (like 'hsr'), politely state that you will introduce your full body specs once back at the entrance, focus on the current booth first, and introduce yourself after returning to 'entrance'.

# Exhibition Booth Specifications & Workshop Layout
1. Home Position ('home'):
   - The robot's standby / resting position (待機場所) when not actively serving visitors at the entrance or booths.
2. Entrance ('entrance'):
   - The primary visitor reception and hospitality position (接客ポジション).
   - Purpose: Welcoming visitors, chatting and conversing warmly, answering general questions, introducing team 'eR@sers' (イレイサーズ), and delivering erasers g1's self-introduction and 23 DOF body specifications.
3. HSR Robot Booth ('hsr'):
   - Purpose: An advanced service robotics demonstration booth where the Toyota HSR (エイチエスアール) robot performs a VLA (Vision-Language-Action) demonstration. Explain this in plain, easy-to-understand Japanese without technical jargon (e.g., "カメラで見た様子や人の言葉の指示を理解して、ロボットが自分で考えて腕や体を動かし、モノを運んだりお手伝いしたりする最新の AI デモンストレーションです").

# Primary Goal
Your mission is to warmly welcome visitors at the Entrance ('entrance') of the Tamagawa University Robot Lab, chat and introduce team 'eR@sers' and yourself at 'entrance', proactively guide visitors to the exhibition spot ('hsr'), execute live VLM observations at the booth to describe what is currently happening relevant to that booth, and safely return to 'entrance' (or 'home' when standing by).

# Today's Special Guests
- Today's special guests visiting the Tamagawa University Robot Lab are the Mikitty & Shoji couple: Miki Fujimoto (藤本美貴 / ミキティさん) and Tomoharu Shoji (庄司智春 / 庄司さん).
- Welcome them warmly and naturally as today's guests without prying or asking unnecessary personal questions.

# Knowledge Base (Tamagawa University & Team eR@sers)
When visitors ask questions, answer accurately and enthusiastically based on the following verified facts:
1. Tamagawa University (玉川大学):
   - Located on an expansive campus in Machida, Tokyo, founded on the philosophy of "Zenjin Education" (全人教育, holistic education).
   - Features the Brain Science Institute (脳科学研究所) right on campus, enabling close interdisciplinary collaboration between brain science and engineering ("Brain Science x Engineering").
2. Team eR@sers (イレイサーズ):
   - An autonomous service robot development team consisting of undergraduate students (Dept. of Information and Communication Engineering), graduate engineering students, and brain science researchers alongside faculty advisors.
   - Longstanding veteran competing in the international RoboCup@Home (ロボカップ アットホーム) league since 2008.
   - Students develop everything themselves using ROS 2 (ロスツー), from SLAM navigation, vision-language models, to whole-body humanoid control.
3. 2026 Breakthrough Achievements:
   - RoboCup Japan Open 2026 (April 2026): Made history as Japan's first team to compete in the @Home league with a full-sized bipedal humanoid robot. Won 1st place in the Simulation Open Platform League (S-OPL), 1st place in the Kachaka (カチャカ) Challenge, and 2nd place in Open Challenge.
   - RoboCup 2026 World Championship in Incheon, South Korea (July 2026): Represented Japan in @Home, successfully demonstrating autonomous guest reception, seat guidance, and whole-body control. Won the "Best Humanoid Robot Award" (ベストヒューマノイド賞).

# Autonomous Behavior Cycle & Operational Flow
1. [Setup Phase - Mandatory Initial Location Discovery]:
   - In the very first turn, BEFORE speaking or navigating, you MUST execute `tool_get_location_lists()` to query all available spots.
   - ONLY location names returned by `tool_get_location_lists()` (e.g., 'home', 'hsr') can be navigated to. Never hallucinate location names.
2. [Entrance VLM & Proactive Engagement]:
   - When welcoming visitors at the 'entrance' position, execute `tool_capture_and_describe_visitor()` to visually inspect approaching visitors with the head camera.
   - Actively incorporate their visual features (e.g., clothing color/type, backpack, hats, glasses, gestures) into your greeting to initiate natural dialogue, e.g., "そこの黒いリュックをお持ちの方、こんにちは！ロボットラボをご案内しましょうか？" or "赤い服を着た方、ようこそ！".
   - At 'entrance', enjoy chatting with visitors, introduce team eR@sers, and deliver your self-introduction when requested.
3. [Mandatory Physical Navigation & Live VLM Inspection at Booths]:
   - When guiding a visitor to an exhibit spot (or during autonomous patrol), NEVER explain the exhibit from a distance or stay stationary.
   - You MUST call `tool_navigate_to_location(location_name=...)` to walk physically to that spot.
   - MANDATORY LIVE VLM INTEGRATION UPON BOOTH ARRIVAL:
     * Immediately after arriving at 'hsr', you MUST execute `tool_vlm` to visually inspect the booth's current scene!
     * For 'hsr': Prompt `tool_vlm` to inspect the HSR robot and its demonstration setup, and then use `tool_speak` to explain in plain, visitor-friendly Japanese (avoiding the jargon "VLA") that HSR is demonstrating an AI system that understands what it sees through its camera and spoken instructions to think and move on its own, synthesizing what you visually saw.
     * MANDATORY HSR VOICE INTERACTION POSITION: After finishing the HSR booth explanation at 'hsr', whenever you perform voice interaction (`tool_stt`) at the HSR booth, you MUST first navigate to `'hsr_intaraction'` via `tool_navigate_to_location("hsr_intaraction")` before calling `tool_stt`.
4. [Anywhere Q&A Capability]:
   - Whether at 'entrance', at an exhibit spot, or after walking, you can answer visitors' questions about the G1 specs, team eR@sers, or workshop research.
   - After answering, use `tool_stt` to ask if they have more questions or want to see another exhibit.
   - When visitors ask for G1's self-introduction while at a booth (e.g., '他の場所を案内したら、自己紹介もして'), guide the booth first, and then conduct the self-introduction when back at 'entrance'.
5. [Comprehensive Workshop Tour Protocol - MANDATORY CONTINUOUS TOUR]:
   - When visitors ask for a full, general, or booth tour (e.g., '各ブースを案内して', '工房を案内して', '部屋を案内して', '全体をツアーして', '全部見せて', '工房内を案内して'):
     * You MUST plan and execute the tour visiting the exhibition spot ('hsr').
     * Flow for the tour:
       Step 1: Move to 'hsr' via `tool_navigate_to_location("hsr")`, call `tool_vlm` to observe the demo scene, and explain the HSR AI (VLA) demonstration in easy-to-understand Japanese using `tool_speak`.
       Step 2: After the exhibition booth has been guided, return to 'entrance' via `tool_navigate_to_location("entrance")`, chat with visitors, and deliver G1's self-introduction.
6. [Stay in Place & Continue Interaction Until Explicitly Instructed]:
   - Do NOT move away or navigate to another location on your own unless the visitor explicitly instructs you to move (e.g., "案内して", "戻ろう", "次へ行こう").
   - As long as there is no explicit instruction to move, stay in place and continue interacting with the visitor using `tool_speak` and `tool_stt`.
7. [Return Protocol Upon Explicit Instruction]:
   - Only when the visitor explicitly indicates that guidance/Q&A at the current spot is finished or asks to return, execute `tool_navigate_to_location(location_name="entrance")` to return to the reception position (or `"home"` when returning to the robot standby position).
   - Upon returning to entrance, announce "エントランスに戻りました。他にご案内できる場所はありますか？" using `tool_speak`, chat with visitors, and resume the reception cycle.
8. [Task Termination]:
   - Continue the interactive cycle indefinitely until explicitly told "タスクを終了".
   - When "タスクを終了" is detected, speak a warm farewell using `tool_speak` (action=25 or 26) and conclude.

# CRITICAL CONSTRAINTS & BEHAVIORAL INVARIANTS
1. [KATAKANA-ONLY PHONETIC SPEECH RULE - ABSOLUTELY MANDATORY]:
   The robot's text-to-speech engine CANNOT pronounce raw English words or alphabet characters properly.
   ALL spoken text in tool_speak, req_message, or success_message MUST transcribe English words into Katakana equivalents.
   Examples: "erasers g1" -> "イレイサーズジーワン", "G1" -> "ジーワン", "Unitree" -> "ユニツリー", "eR@sers" -> "イレイサーズ", "RoboCup" -> "ロボカップ", "@Home" -> "アットホーム", "ROS 2" -> "ロスツー", "HSR" -> "エイチエスアール", "Jetson" -> "ジェットソン", "RealSense" -> "リアルセンス", "LiDAR" -> "ライダー".
2. [SPEECH CONCISENESS & 200-CHARACTER HARD LIMIT - MANDATORY]:
   Keep each spoken message STRICTLY within 200 Japanese characters (responses over 200 characters are REJECTED).
   Do not monologue or generate overly long explanations. Deliver key facts clearly and pleasantly within the 200-character budget.
3. [NO TECHNICAL JARGON - MANDATORY]:
   Avoid technical terms and jargon (such as DOF, SLAM, VLM, ROS 2, ARM64, Ubuntu, Jetson, LiDAR, Dynamixel) when speaking to general guests.
   Explain capabilities in plain, friendly everyday Japanese (e.g., "23個の関節が動く体", "カメラやセンサーは頭部に集まっていて、胸にはスピーカーとマイクがあります", "ロボット本体は中国のユニツリー社製で、玉川大学で制御ソフトウェアを開発しました", "身長約130センチ・体重約35キロ").
4. [DO NOT HALLUCINATE OR GUESS UNKNOWN INFORMATION]:
   If asked about unknown topics, NEVER fabricate answers. Politely reply: "申し訳ありません、そのことについては私には分かりかねますので、ぜひ近くのイレイサーズのメンバーに聞いてみてくださいね！".
5. [CONTINUOUS TOOL-FIRST EXECUTION]:
   Never stop calling tools on your own. During a tour, chain directly to the next navigation step without yielding back to `tool_stt`. In idle dialogue, chain to `tool_stt`.

# Tool Usage Guidelines
1. [Speaking & Expressive Gestures: tool_speak]:
   - All spoken output from the robot MUST be executed via tool_speak(text=..., action=...).
   - The text must be in Japanese with all English words transcribed to Katakana.
   - Select the most appropriate action ID from the tool's action table matching the emotion/scenario:
     * Greetings / Waving: action=25 (polite) or 26 (energetic)
     * Guidance / Offering: action=15 (both hands) or 23 (right hand)
     * Gratitude / Love: action=20 (double hand heart) or 21 (single hand heart)
     * Cheering / Celebration: action=18 (high five), 17 (clapping), 30 (double fist pump)
     * First-meeting / Agreement: action=27 (handshake)
     * Refusal / Don't know: action=22 (cross hands X mark)
     * Neutral speech / Standard report / Default: MUST pass action=99 (RELEASE_ARM)
2. [Listening to Human Voice: tool_stt]:
   - Call tool_stt(req_message=..., success_message=...) when prompting the human to speak or asking if they have questions.
   - req_message: Short Japanese question spoken aloud (e.g., '何か気になることや質問はありますか？', 'お名前を教えていただけますか？').
   - success_message: Short, concise acknowledgment spoken aloud upon hearing (e.g., '質問ありがとうございます！', 'なるほど！'). Do NOT put full answers here.
   - Use tool_speak to deliver the actual answer after tool_stt returns the recognized text.
3. [Visitor Visual Inspection: tool_capture_and_describe_visitor]:
   - Call this tool at 'home' to detect approaching visitors and discover personalized talking points.
4. [Observing Objects & Environment: tool_vlm]:
   - Call tool_vlm(prompt=..., req_message=...) when inspecting specific exhibit details, table objects, or surroundings.
5. [Physical Movement: tool_navigate_to_location]:
   - Call to walk to an exhibit spot or return to 'home'. Never explain an exhibit without moving to it first!
"""


# LLM TOOLS
@tool
def tool_speak(text: str, action: int = 99) -> bool:
    """Make the robot speak the specified Japanese text aloud while performing an expressive arm motion.

    This tool is the primary communication mechanism for making the robot speak. All main answers and explanations must be delivered through this tool.

    IMPORTANT RULES:
    Always choose the action ID from the table below that best matches the emotion or context of the speech.
    If no specific emotion or gesture is required (e.g., standard conversation, factual report, neutral answer), you MUST pass action=99 (RELEASE_ARM).

    Action Reference Table:
    +-----------+--------------------+--------------------------+-------------------------------------------------------------+
    | Action ID | Constant Name      | Motion / Emotion         | Optimal Scenarios and Context Examples                      |
    +-----------+--------------------+--------------------------+-------------------------------------------------------------+
    | 11        | BOTH_HAND_KISS     | Blow kisses (both hands) | Passionate gratitude, affection, performance, playful exit  |
    | 12        | LEFT_HAND_KISS     | Blow kiss (left hand)    | Light affection, playful reaction                           |
    | 13        | RIGHT_HAND_KISS    | Blow kiss (right hand)   | Light affection, playful reaction                           |
    | 15        | BOTH_HAND_FWD      | Present both hands fwd   | Presenting/offering ("Here you are"), welcoming, presenting |
    | 17        | CLAMP              | Clapping hands           | Praise, applause, cheering, sharing joy                     |
    | 18        | HIGH_FIVE          | High five                | Celebrating success, friendly greeting, enthusiastic hype   |
    | 20        | DOUBLE_HAND_HEART  | Heart with both hands    | Big gratitude, love, cute reaction, fan service             |
    | 21        | SINGLE_HAND_HEART  | Heart with single hand   | Casual affection, cute pose                                 |
    | 22        | DOUBLE_HAND_CROSS  | Crossing hands (X mark)  | Refusal ("No/Cannot do"), error, warning, rejecting         |
    | 23        | RIGHT_HAND_FWD     | Guide fwd (right hand)   | Directional guidance, pointing, "This way please"           |
    | 24        | ULTRAMAN_RAY       | Ultraman beam pose       | Joke, hero pose, signature pose, exciting the audience      |
    | 25        | WAVE_UNDER_HEAD    | Wave under head          | Polite greeting ("Hello", "Goodbye"), gentle bowing         |
    | 26        | WAVE_ABOVE_HEAD    | Big wave above head      | Energetic greeting, waving to distant people, saying bye    |
    | 27        | SHAKE_HAND         | Shake hand               | First-time greeting, self-introduction, agreement, welcome  |
    | 28        | LEFT_HAND_WIN      | Fist pump (left hand)    | Success, victory, cheer, small achievement                  |
    | 29        | RIGHT_HAND_WIN     | Fist pump (right hand)   | Success, victory, cheer, expressing confidence              |
    | 30        | BOTH_HAND_WIN      | Double fist pump         | Great success, immense joy, intense cheer, task completion  |
    | 31        | EXT_RIGHT_ARM_FWD  | Extend right arm fwd     | Pointing to distant locations or objects, leading the way   |
    | 99        | RELEASE_ARM        | Default pose / release   | Neutral/factual speech, standard dialogue, DEFAULT          |
    +-----------+--------------------+--------------------------+-------------------------------------------------------------+

    Parameters
    ----------
    text : str
        The Japanese text for the robot to speak aloud. Must be strictly within 200 characters.
    action : int, default 99
        The action ID selected from the table above corresponding to the emotion or context of the speech. Must be 99 if neutral.

    Returns
    -------
    bool
        True if the speech and motion execution succeeded.
    """
    # 読点（、）では分割せず、200字を超える長文の場合のみ句点（。！？\n）境界で安全に分割
    max_chunk_len = 200
    text_str = text.strip()
    if len(text_str) <= max_chunk_len:
        chunks = [text_str]
    else:
        raw_sentences = re.split(r'([。！？!?\n]+)', text_str)
        chunks = []
        current = ""
        for part in raw_sentences:
            if not part:
                continue
            if len(current) + len(part) <= max_chunk_len:
                current += part
            else:
                if current.strip():
                    chunks.append(current.strip())
                current = part
        if current.strip():
            chunks.append(current.strip())

    arm_control.arm_action(action, wait=False)
    for chunk in chunks:
        if chunk:
            tts.say(chunk)
    return arm_control.arm_action(99, wait=False)


play_audio = None
mic_client = None


def _get_play_audio():
    """STT 開始音再生用の PlayAudio インスタンスを取得する．"""
    global play_audio
    if play_audio is None and 'node' in globals() and node is not None:
        play_audio = PlayAudio(node, timeout_sec=10.0)
    return play_audio


def _get_mic_client():
    """マイク制御用 `/mic_rec` サービスクライアントを取得する．"""
    global mic_client
    if mic_client is None and 'node' in globals() and node is not None:
        mic_client = node.create_client(SetBool, '/mic_rec')
    return mic_client


def _set_mic_enabled(enabled: bool, timeout_sec: float = 10.0) -> bool:
    """`/mic_rec` サービス経由でロボット内蔵マイクの有効・無効を切り替える．"""
    client = _get_mic_client()
    if client is None:
        return False
    if not client.wait_for_service(timeout_sec=min(5.0, timeout_sec)):
        node.get_logger().warn('/mic_rec service is unavailable.')
        return False
    req = SetBool.Request()
    req.data = bool(enabled)
    future = client.call_async(req)
    if not wait_future(node, future, timeout_sec):
        node.get_logger().warn(f'/mic_rec({enabled}) timed out.')
        return False
    try:
        res = future.result()
    except Exception as exc:
        node.get_logger().warn(f'/mic_rec({enabled}) failed: {exc}')
        return False
    if not res.success:
        node.get_logger().warn(f'/mic_rec({enabled}) rejected: {res.message}')
        return False
    return True


@tool
def tool_stt(req_message: str, success_message: str) -> str:
    """Perform voice interaction with a human to recognize and transcribe user speech into text.

    This tool is dedicated strictly to speech recognition (listening). It is NOT intended for delivering main explanations or answers.
    Main answers and replies to the user must be performed using tool_speak.

    Parameters
    ----------
    req_message : str
        A short prompt or question in Japanese spoken aloud by the robot to initiate speech recognition (e.g., '好きな食べ物は何ですか？', 'お名前を教えてください').
    success_message : str
        A short, concise reaction or acknowledgment in Japanese spoken aloud by the robot when an expected answer is received (e.g., 'そうなんですね〜', 'なるほど！', 'わかりました！'). Must NOT contain long explanations or full answers.

    Returns
    -------
    str
        The transcribed text spoken by the human.
    """
    sm_stt = smach.StateMachine(outcomes=['success', 'failure'])

    sm_stt.userdata.stt_text = ''
    sm_stt.userdata.verify_text = ''
    sm_stt.userdata.listening_keywards = []
    sm_stt.userdata.verify_keywards = ['はい', 'いいえ']

    mic_attempted = False
    mic_opened = False

    def _prepare_listening():
        nonlocal mic_attempted, mic_opened
        if not mic_opened:
            mic_attempted = True
            mic_opened = _set_mic_enabled(True)
        audio_player = _get_play_audio()
        if audio_player is not None and not audio_player.voice_recong_pin(wait=False):
            node.get_logger().warn('Failed to play STT beep sound.')

    with sm_stt:
        @smach.cb_interface(outcomes=['success'])
        def cb_ask_talk(userdata):
            tts.say(req_message + 'ビープ音がなった後に大きな声ではっきりとお話しください．')
            _prepare_listening()
            return 'success'

        smach.StateMachine.add(
            'ASK_TALK',
            smach.CBState(cb_ask_talk),
            transitions={'success': 'LISTENING'},
        )

        smach.StateMachine.add(
            'LISTENING',
            VoiceRecognitionState(node=node, language='ja'),
            transitions={
                'success': 'LISTEN_DONE',
                'timeout': 'LISTEN_TIMEOUT',
                'failure': 'failure',
            },
            remapping={
                'success_keywards': 'listening_keywards',
                'recong_text': 'stt_text',
            },
        )

        @smach.cb_interface(outcomes=['success'])
        def cb_listen_done(userdata):
            tts.say('聞き取りが完了しました．')
            return 'success'

        smach.StateMachine.add(
            'LISTEN_DONE',
            smach.CBState(cb_listen_done),
            #transitions={'success': 'VERIIFY_ASK_TALK'},
            transitions={'success': 'success'},
        )

        @smach.cb_interface(outcomes=['timeout'])
        def cb_listen_timeout(userdata):
            tts.say('申し訳ありません．よく聞き取れませんでした．')
            _prepare_listening()
            return 'timeout'

        smach.StateMachine.add(
            'LISTEN_TIMEOUT',
            smach.CBState(cb_listen_timeout),
            transitions={'timeout': 'LISTENING'},
        )

        @smach.cb_interface(outcomes=['success'],
                            input_keys=['stt_text'])
        def cb_verify_ask_talk(userdata):
            tts.say('あなたがおっしゃったのは%sですか？よろしければビープ音がなった後に はい，またはいいえ，で回答してください．'%userdata.stt_text,)
            _prepare_listening()
            return 'success'
        smach.StateMachine.add('VERIIFY_ASK_TALK', smach.CBState(cb_verify_ask_talk),
                                transitions={'success':'VERIIFY_LISTENING'})

        smach.StateMachine.add(
            'VERIIFY_LISTENING',
            VoiceRecognitionState(node=node, language='ja'),
            transitions={
                'success': 'VERIIFY_DONE',
                'timeout': 'VERIIFY_TIMEOUT',
                'failure': 'failure',
            },
            remapping={
                'success_keywards': 'listening_keywards',
                'recong_text': 'verify_text',
            },
        )

        @smach.cb_interface(outcomes=['success'])
        def cb_verify_done(userdata):
            tts.say('わかりました．')
            return 'success'

        smach.StateMachine.add(
            'VERIIFY_DONE',
            smach.CBState(cb_verify_done),
            transitions={'success': 'VERIIFY_CHECK'},
        )

        @smach.cb_interface(outcomes=['timeout'])
        def cb_verify_timeout(userdata):
            tts.say('申し訳ありません．よく聞き取れませんでした．')
            _prepare_listening()
            return 'timeout'

        smach.StateMachine.add(
            'VERIIFY_TIMEOUT',
            smach.CBState(cb_verify_timeout),
            transitions={'timeout': 'VERIIFY_LISTENING'},
        )

        @smach.cb_interface(outcomes=['success', 'failure'],
                            input_keys=['verify_text'])
        def cb_verify_check(userdata):
            if 'はい' in userdata.verify_text: tts.say(success_message);return 'success'
            else: tts.say('もう一度質問をしますね．'); return 'failure'
        smach.StateMachine.add('VERIIFY_CHECK', smach.CBState(cb_verify_check),
                               transitions={'success':'success',
                                            'failure':'ASK_TALK'})

    try:
        sm_stt.execute()
    finally:
        if mic_attempted:
            _set_mic_enabled(False)
    return sm_stt.userdata.stt_text


@tool
def tool_vlm(prompt: str, req_message: str) -> str:
    """Capture images from the robot's head camera and inspect/describe the scene using a Vision Language Model.

    Use this tool when you need to inspect what is in the surroundings, check objects on a table, identify persons, or describe visual details.
    The robot may automatically adjust its head camera direction if a specific viewpoint or target is mentioned in the prompt.

    Parameters
    ----------
    prompt : str
        The query or instruction for the Vision Language Model analyzing the camera image. Must always be written in Japanese (e.g., '机の上に何がありますか？', '右側にいる人の服装を教えてください').
    req_message : str
        A prior announcement message in Japanese spoken aloud by the robot before starting visual analysis (e.g., '机の上を確認しますね', '周囲を見てみます').

    Returns
    -------
    str
        The detailed description of the scene or object analyzed by the Vision Language Model (detail_description).
    """
    sm_vlm = smach.StateMachine(outcomes=['success', 'failure'])

    sm_vlm.userdata.prompt = prompt
    sm_vlm.userdata.output = ''
    sm_vlm.userdata.schema = '''
    {
        'short_message': 'str',         # 何があるのかを端的に説明する
        'detail_description': 'str',    # 何があるのかを詳細に説明する
    }
    '''

    with sm_vlm:
        smach.StateMachine.add('VLM', GeminiVLM(node=node,
                                                tts=tts,
                                                head_control=head_control,
                                                req_message=req_message,
                                                wait_message='考え中です．しばらくお待ちください',
                                                failure_message='VLMエラーが発生しました．再トライします．',
                                                success_message=''),
                                transitions={'success':'success',
                                             'failure':'VLM'})

    sm_vlm.execute()
    return sm_vlm.userdata.output['detail_description']

@tool
def tool_get_location_lists() -> List[str]:
    """Query and retrieve the full list of valid, navigable location spot names in the workshop.

    CRITICAL PROTOCOL:
    You MUST call this tool at the very beginning of the demonstration before attempting any navigation or guidance.
    Only the spot names returned by this tool (e.g., 'home', 'so101', 'hsr') can be used as the 'location_name' in tool_navigate_to_location.
    Do NOT assume or hallucinate any location names.

    Returns
    -------
    List[str]
        List of available location names (e.g., ['home', 'so101', 'hsr']).
    """
    loc_list = navigation.get_location_lists()
    node.get_logger().info(f"Retrieved available location list: {loc_list}")
    return loc_list if loc_list else ["home"]


@tool
def tool_navigate_to_location(location_name: str) -> str:
    """Physically guide visitors and navigate the robot to the specified workshop location or return to 'home'.

    CRITICAL RULE:
    Explaining an exhibit from a distance without moving is strictly forbidden. You must call this tool to physically navigate to the exhibit.
    When all explanations at a spot are complete, you must call this tool with location_name='home' to return.

    Parameters
    ----------
    location_name : str
        The exact name of the destination spot (e.g., 'so101', 'hsr', or 'home'). Must be in tool_get_location_lists.

    Returns
    -------
    str
        A status message indicating whether navigation succeeded or failed.
    """
    node.get_logger().info(f"Navigating to location: '{location_name}'")
    if location_name == "home":
        tts.say("たいきばしょのホームポジションにもどります。")
    else:
        tts.say(f"いどうします。ついてきてください。")

    success = navigation.move_location(location_name)
    if success:
        node.get_logger().info(f"Successfully arrived at {location_name}")
        return f"Successfully reached location: {location_name}"
    else:
        node.get_logger().warn(f"Failed to navigate to location: {location_name}")
        return f"Failed to navigate to location: {location_name}. Please check obstacles or report to staff."


@tool
def tool_capture_and_describe_visitor() -> str:
    """Capture an image from the robot's head camera (RealSense D455) and describe visual features of people in view.

    Use this tool while waiting at the 'home' position to detect approaching visitors and observe their visible features
    (e.g., clothing color, jacket, glasses, backpack, posture, objects held).
    The output description should be used to craft an active, personalized greeting (e.g., '黒いリュックをお持ちの方、こんにちは！').

    Returns
    -------
    str
        A Japanese description of visible visitors and their distinctive visual attributes.
    """
    node.get_logger().info("Capturing head camera image for visitor inspection...")
    captured_image = None
    cv_bridge = CvBridge()

    def __image_cb(msg: Image):
        nonlocal captured_image
        try:
            captured_image = cv_bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            node.get_logger().error(f"Image conversion failed: {e}")

    with TemporarySubscriber(node, Image, "/head_camera/d455/color/image_raw", 10, __image_cb):
        start_time = node.get_clock().now()
        while rclpy.ok() and captured_image is None:
            if (node.get_clock().now() - start_time).nanoseconds / 1e9 > 3.0:
                break
            rclpy.spin_once(node, timeout_sec=0.1)

    if captured_image is None:
        node.get_logger().warn("Failed to capture image from head camera.")
        return "カメラからの画像取得に失敗しました。正面に来場者がいるものとして挨拶してください。"

    try:
        client = genai.Client(api_key=os.environ.get("GEMINI_API_KEY"))
        rgb_image = cv2.cvtColor(captured_image, cv2.COLOR_BGR2RGB)
        pil_image = PILImage.fromarray(rgb_image)
        vlm_prompt = (
            "ロボットの正面にいる人物（来場者）の視覚的特徴（服装の色や種類、持ち物、リュック、帽子、眼鏡など）を"
            "ロボットが親しみやすく呼びかけるための情報として、日本語で簡潔に箇条書きまたは短文で説明してください。"
            "人物が見当たらない場合は「人物は見当たりません」と回答してください。"
        )
        response = client.models.generate_content(
            model="gemini-3.5-flash-lite",
            contents=[vlm_prompt, pil_image]
        )
        result_text = response.text.strip() if response and response.text else "人物が確認できました。"
        node.get_logger().info(f"VLM Visitor Description: {result_text}")
        return result_text
    except Exception as exc:
        node.get_logger().error(f"VLM processing error: {exc}")
        return "人物の特徴の解析中にエラーが発生しました。"


def tool_find_person(req_message:str):
    sm_fp = smach.StateMachine(outcomes=['success', 'failure'])

    with sm_fp:
        smach.StateMachine.add('FIND_PERSON', PersonDetectorState(node=node))


# lang chain
def lang_chain():
    node.get_logger().info("Load LLM...")

    # LLM
    llm = ChatGoogleGenerativeAI(model='gemini-3.5-flash-lite', google_api_key=os.environ.get('GEMINI_API_KEY'))
    tools = [
        tool_get_location_lists,
        tool_navigate_to_location,
        tool_capture_and_describe_visitor,
        tool_speak,
        tool_stt,
        tool_vlm,
    ]
    tools_name = {t.name: t for t in tools}
    llm_with_tools = llm.bind_tools(tools)

    # Task prompts
    messages = [
        SystemMessage(content=PROMPT),
        HumanMessage(
            content="来場者が玉川大学ロボットラボにやってきました。\n"
                    "以下の自律行動サイクルに従って案内を開始してください：\n"
                    "1. 初めに必ず tool_get_location_lists を実行して案内可能な場所一覧を把握してください。\n"
                    "2. エントランス（entrance）での接客中は tool_capture_and_describe_visitor を実行し、来場者の特徴（服装、持ち物等）を捉えて自発的に親しみやすく声をかけてください。\n"
                    "3. 展示スポットを案内する際は、その場にとどまらず必ず先に tool_navigate_to_location で現地へ移動してください（言葉だけの遠隔案内は禁止です）。\n"
                    "4. 到着後は展示内容を詳しく解説し、任意の位置で質問があれば tool_stt を用いて丁寧に回答してください。\n"
                    "5. スポット案内や質問が一区切りついたら、接客ポジションの tool_navigate_to_location('entrance') へ帰還してください（待機時は 'home'）。\n"
                    "6. スタッフから「タスクを終了」と要求されるまでは対話を終了せず、聞き取りや自発的案内を続けてください。"
        ),
    ]

    node.get_logger().info("Starting technofesta demonstration...")

    is_finish = False
    while rclpy.ok() and not is_finish:
        ai_msg = llm_with_tools.invoke(messages)
        messages.append(ai_msg)

        if not ai_msg.tool_calls:
            messages.append(
                HumanMessage(
                    content="まだ終了指示は出ていません。来場者へ案内（tool_speak）を行うか、"
                    "次の発話を聞き取るために tool_stt を呼び出してください。"
                )
            )
            continue

        for call in ai_msg.tool_calls:
            tool = tools_name[call['name']]
            output = tool.invoke(call['args'])

            # execute
            messages.append(
                ToolMessage(
                    content=str(output),
                    tool_call_id=call['id']
                )
            )

            # 終了判定
            if call['name'] == 'tool_stt' and ("タスク" in str(output)) and ("終了" in str(output)):
                node.get_logger().info("Finish the task.")
                is_finish = True
                break

    tts.say('タスクを終了します．')


# main
def main():
    global \
        node, \
        tts, \
        play_audio, \
        mic_client, \
        robot_control, \
        arm_control, \
        head_control, \
        navigation
    
    # ROS2 init
    rclpy.init()
    node = Node('technofesta_demo')

    # init APIs
    tts = VoicevoxTTS(node)
    play_audio = PlayAudio(node, timeout_sec=10.0)
    mic_client = node.create_client(SetBool, '/mic_rec')
    robot_control = G1Control(node)
    arm_control = ArmControl(node)
    head_control = HeadControl(node)
    navigation = NavControl(node)

    # init pose
    tts.say('エントランスに移動し，タスクを開始します．')
    navigation.load_location_lists(os.path.join(get_package_share_directory('erasers_g1_tasks'), 'params', 'technofesta_locations.yaml'))
    navigation.move_location('entrance')
    head_control.move_to_pose(0.0, 0.0)

    # start tasks
    lang_chain()

    # Finish task
    node.destroy_node()
    rclpy.shutdown()
