#!/usr/bin/env python3
"""
ab_voice/ab_cane_mvp_v8e_node.py
Smart Cane MVP — v8e

Changes v8d → v8e:
  1. Teleop uses Nav2 NavigateToPose goal instead of raw cmd_vel.
     Goal coordinates = current odom position + direction_vector * distance.
     Robot navigates accurately to the computed pose using its full nav stack.
     Subscribes to /odometry/filtered to track robot pose in real time.

Changes v8c → v8d (retained):
  1. Session memory FIXED: history now stores (user text, spoken response)
     instead of (LiDAR blob, routing JSON). LLM can now read prior turns as
     natural conversation and recall names, context across turns.

Changes v8b → v8c (retained):
  1. Joystick override: /cmd_vel_smoothed subscriber cancels active Nav2
     goal on any joystick deflection >0.05 — returns motor control instantly.
  2. Notification sequence corrected: say "Notification sent" immediately,
     search Tavily, generate SHORT 1-sentence notification summary, publish
     that short summary, then speak a fuller 2-sentence response to user.

Previous changes (v7→v8):
  1. ROUTER_SYSTEM_PROMPT: added instruction to use conversation history
     for speech_response (name, prior context). History was being sent but
     the routing-focused prompt was not telling the LLM to use it.
  2. ROUTER_SYSTEM_PROMPT: clarified notification rule — always set
     notification_message when user asks to send/notify, even if search
     is also needed.
  3. Teleop spoken confirmation added in code — LLM leaves speech_response
     empty for teleop actions; code now speaks "Moving {dir} {dist}m."
  4. _execute_teleop returns the move thread; _route_and_respond joins it
     so "Anything else?" only fires after movement completes.
  5. _execute_teleop cancels any active Nav2 goal before sending cmd_vel
     so joystick/Nav2 cmd_vel conflict is eliminated.

Flow:
  Button press
    → "Yes, tell me?"
    → Record 5s → Transcribe → Do Task
    → "Anything else?"
    → Record 3s  →  RMS > 1000 AND keyword in ['yes','yeah']?
          YES  →  "Tell me."  →  Record 5s  →  loop
          NO   →  "Good bye." →  done

TTS backend: selectable at runtime via ROS param  tts_backend:=groq|piper
  ros2 run ab_voice ab_cane_mvp_v6s_mt_node                          # Groq (default)
  ros2 run ab_voice ab_cane_mvp_v6s_mt_node --ros-args -p tts_backend:=piper

Required env vars:
  export OPENAI_API_KEY="sk-..."
  export GROQ_API_KEY="gsk_..."
  export TAVILY_API_KEY="tvly-..."   # optional
"""

import os
import json
import base64
import subprocess
import tempfile
import threading
import time
import wave
import re

import requests
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_msgs.msg import String
from sensor_msgs.msg import Image
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry     # [v8e] for odometry-based teleop goal
from std_msgs.msg import String, Int16MultiArray    # add Int16MultiArray

import RPi.GPIO as GPIO
import numpy as np
import sounddevice as sd

try:
    from openai import OpenAI
    OPENAI_OK = True
except ImportError:
    OPENAI_OK = False

try:
    from groq import Groq
    GROQ_OK = True
except ImportError:
    GROQ_OK = False

try:
    import cv2
    from cv_bridge import CvBridge
    CV_BRIDGE_OK = True
except ImportError:
    CV_BRIDGE_OK = False


# ── Constants ──────────────────────────────────────────────────────────────────
PIPER_SERVER_URL      = "http://127.0.0.1:8042/"
PIPER_PLAY_DEVICE     = "plughw:0,0"
SILENCE_RMS_THRESHOLD = 300     # below this on 5s recording = silent → "Good bye"
YES_RMS_THRESHOLD     = 600     # [v7] was 1000 — lowered so normal speech volume is detected
YES_KEYWORDS          = ['yes', 'yeah', 'yep', 'sure', 'go', 'yea']

ORPHEUS_MODEL = "canopylabs/orpheus-v1-english"
ORPHEUS_VOICE = "daniel"        # valid: autumn diana hannah austin daniel troy


ROUTER_SYSTEM_PROMPT = """You are the routing brain for a smart cane for the visually impaired.
You receive the user's spoken query and a list of nearby LiDAR objects.
Determine the intent and output STRICTLY valid JSON.

Rules for 'needs_camera':
- Set to true ONLY if the user asks about their surroundings, what is in the room, how many people, scene description, etc.

Rules for 'action':
- 'navigate': User wants to go to a specific object in the LiDAR list. Set 'target_key' to the exact key.
- 'teleop': User wants to move a specific distance/direction.
- 'stop': User wants to stop moving.
- 'none': Default conversational response.

Rules for 'search_query':
- Real-time info, weather, news → provide search query string. Otherwise null.

Rules for 'notification_message':
- User wants to send a message/notification → ALWAYS set this to a non-null string.
- If user also wants weather/news, set BOTH search_query AND notification_message.
- The notification content will be filled with search results automatically.

Rules for teleop:
- Extract 'teleop_dir' (forward, backward, left, right).
- Extract 'teleop_dist_m' as float in METERS. (1 foot = 0.3 meters).

Rules for 'speech_response':
- If 'needs_camera' or 'search_query' used, leave empty.
- For teleop or navigate actions, leave empty (the action speaks for itself).
- For 'none' action: provide 1-2 sentence spoken response.
- IMPORTANT: Use conversation history for context. Remember the user's name
  and prior requests when forming speech_response. If user told you their name
  earlier in this conversation, use it.

Output Format:
{
   "needs_camera": false,
   "action": "none",
   "target_key": null,
   "teleop_dir": null,
   "teleop_dist_m": null,
   "search_query": null,
   "notification_message": null,
   "speech_response": "Your 1-2 sentence response here."
}
"""

VISION_SYSTEM_PROMPT = """You are the vision module for a smart cane for the visually impaired.
Describe the image in 2-4 clear sentences.
Cover: room layout, notable objects, people (standing/sitting?), doors open/closed.
ALWAYS use exact LiDAR distances for spatial awareness. Be concise."""


class CaneMVPV6sMTNode(Node):
    def __init__(self):
        super().__init__('cane_mvp_node')

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter('record_seconds',    5.0)
        self.declare_parameter('audio_sample_rate', 48000)
        self.declare_parameter('mic_input_index',   1)
        self.declare_parameter('openai_model',      'gpt-4o-mini')
        self.declare_parameter('tts_backend',       'groq')   # 'groq' or 'piper'

        self.record_sec   = float(self.get_parameter('record_seconds').value)
        self.sample_rate  = int(self.get_parameter('audio_sample_rate').value)
        self.mic_index    = int(self.get_parameter('mic_input_index').value)
        self.openai_model = str(self.get_parameter('openai_model').value)
        self.tts_backend  = str(self.get_parameter('tts_backend').value).lower()

        # ── API clients ───────────────────────────────────────────────────────
        openai_key = os.environ.get('OPENAI_API_KEY', '')
        groq_key   = os.environ.get('GROQ_API_KEY', '')

        self.ai   = OpenAI(api_key=openai_key) if (OPENAI_OK and openai_key) else None
        self.groq = Groq(api_key=groq_key)     if (GROQ_OK  and groq_key)   else None

        self.get_logger().info(f'[v8e] TTS backend : {self.tts_backend}')
        if self.groq:
            self.get_logger().info('[v8e] ASR        : Groq whisper-large-v3')
        else:
            self.get_logger().error('[v8e] GROQ_API_KEY missing — ASR unavailable')

        self.tavily_key     = os.environ.get('TAVILY_API_KEY', '')
        self.image_save_dir = os.path.expanduser("~/abros_ws/saved_images")
        os.makedirs(self.image_save_dir, exist_ok=True)

        # ── State ─────────────────────────────────────────────────────────────
        self.registry:     dict  = {}
        self.latest_image: Image = None
        self._lock         = threading.Lock()
        self._sd_lock      = threading.Lock()   # prevents concurrent sd.rec() segfault
        self.is_processing = False
        self.session_history: list = []          # [v7] per-session conversation context

        # ── GPIO button (pin 26) ──────────────────────────────────────────────
        self.gpio_enabled = False
        try:
            GPIO.setmode(GPIO.BCM)
            GPIO.setup(26, GPIO.IN, pull_up_down=GPIO.PUD_UP)
            self.gpio_enabled = True
            self.get_logger().info('[GPIO] Button pin 26 ready.')
            threading.Thread(target=self._gpio_poll_loop, daemon=True).start()
        except Exception as e:
            self.get_logger().warn(f'[GPIO] Disabled: {e}')

        if CV_BRIDGE_OK:
            self.bridge = CvBridge()

        # ── ROS connections ───────────────────────────────────────────────────
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # [v8b] Teleop publishes to /cmd_vel_smoothed (collision_monitor INPUT)
        # not /cmd_vel (collision_monitor OUTPUT). Publishing to /cmd_vel directly
        # was overridden by collision_monitor's own continuous zero-velocity output,
        # causing the robot to move only ~2cm per teleop command.
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel_smoothed', 10)
        self.notify_pub  = self.create_publisher(String, '/cane/notify', 10)

        self.create_subscription(String, '/detected_objects',       self._cb_objects, 10)
        if CV_BRIDGE_OK:
            self.create_subscription(Image, '/camera/image_annotated', self._cb_image, 2)

        # [v8c] Track active nav goal so joystick override knows when to cancel
        self._nav_active  = False
        self._nav_handle  = None

        # [v8e] Robot pose from odometry — used to compute teleop goal position
        self._robot_x   = 0.0
        self._robot_y   = 0.0
        self._robot_yaw = 0.0

        # [v8c] Joystick override — any meaningful joystick deflection while
        # Nav2 is active immediately cancels the goal and returns motor control.
        
        self.create_subscription(Int16MultiArray, '/joystick_data', self._cb_joy_override, 10)

        # [v8e] Track robot pose for teleop goal computation
        self.create_subscription(Odometry, '/odometry/filtered', self._cb_odom, 10)

        self.get_logger().info('=== Smart Cane v8e Online — press button to speak ===')
        self._say('I am online and ready.')

    # ══════════════════════════════════════════════════════════════════════════
    # GPIO polling
    # ══════════════════════════════════════════════════════════════════════════
    def _gpio_poll_loop(self):
        prev = GPIO.HIGH
        while rclpy.ok():
            try:
                curr = GPIO.input(26)
                if prev == GPIO.HIGH and curr == GPIO.LOW:
                    if not self.is_processing:
                        self.get_logger().info('[Button] Press detected')
                        threading.Thread(target=self._conversation_loop, daemon=True).start()
                prev = curr
            except Exception as e:
                self.get_logger().warn(f'[GPIO] Poll error: {e}')
            time.sleep(0.05)

    # ══════════════════════════════════════════════════════════════════════════
    # ROS callbacks
    # ══════════════════════════════════════════════════════════════════════════
    def _cb_objects(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self.registry = {o['key']: o for o in data.get('objects', [])}
        except Exception:
            pass

    def _cb_image(self, msg: Image):
        self.latest_image = msg

    # ══════════════════════════════════════════════════════════════════════════
    # Joystick override — cancels active Nav2 goal on any joystick movement
    # ══════════════════════════════════════════════════════════════════════════
    def _cb_joy_override(self, msg: Int16MultiArray):
        """[v8f] Cancel active Nav2 goal if physical joystick is deflected.
        Subscribes to /joystick_data (raw Int16MultiArray from joystick_node_v2)
        NOT /cmd_vel_smoothed — Nav2 also writes to cmd_vel_smoothed during
        navigation which was causing immediate self-cancellation of nav goals.
        joystick_data values: [x, y] normalised ±32767. Deadzone ~4800 (15%).
        """
        if not self._nav_active:
            return
        if len(msg.data) < 2:
            return
        # deadzone: 15% of 32767 = ~4915 — matches joystick_node_v2 deadzone=0.15
        deadzone = 4915
        x_deflected = abs(msg.data[0]) > deadzone
        y_deflected = abs(msg.data[1]) > deadzone
        if x_deflected or y_deflected:
            self.get_logger().info('[Joystick] Physical joystick moved — cancelling navigation')
            self._cancel_nav()
            self._nav_active = False

    def _cb_odom(self, msg: Odometry):
        """[v8e] Track robot pose so teleop can compute accurate goal coordinates."""
        import math
        self._robot_x = msg.pose.pose.position.x
        self._robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._robot_yaw = math.atan2(siny, cosy)

    # ══════════════════════════════════════════════════════════════════════════
    # Multi-turn conversation loop
    # ══════════════════════════════════════════════════════════════════════════
    def _conversation_loop(self):
        self.is_processing = True
        self.session_history = []   # [v7] fresh context for each button press

        try:
            # ── First turn greeting ───────────────────────────────────────────
            self._say("Yes, tell me?")

            while rclpy.ok():

                # ── Record 5s ─────────────────────────────────────────────────
                self.get_logger().info(f'[Audio] Recording {self.record_sec}s...')
                with self._sd_lock:
                    audio_data = sd.rec(
                        int(self.record_sec * self.sample_rate),
                        samplerate=self.sample_rate,
                        channels=1, dtype='int16',
                        device=self.mic_index
                    )
                    sd.wait()

                rms = float(np.sqrt(np.mean(audio_data.astype(np.float32) ** 2)))
                self.get_logger().info(f'[Audio] RMS = {rms:.0f}')

                # ── Silent recording → end conversation ───────────────────────
                if rms < SILENCE_RMS_THRESHOLD:
                    self.get_logger().info('[Audio] Silent recording — ending')
                    self._say("Good bye.")
                    break

                # ── Transcribe + respond ──────────────────────────────────────
                self._say_quick("Thinking.")
                wav_path = self._save_wav(audio_data)
                text     = self._transcribe(wav_path).lower().strip()
                os.unlink(wav_path)

                if not text:
                    self.get_logger().info('[ASR] Empty — ending')
                    self._say("Good bye.")
                    break

                self.get_logger().info(f'\n{"="*60}\n[USER]: {text}\n{"="*60}')
                self._route_and_respond(text)

                # ── "Anything else?" — check for YES in 3s ────────────────────
                time.sleep(0.3)
                self._say("Anything else?")

                heard_yes = self._listen_for_yes(duration=5.0)   # [v7] was 3.0 — extra time for user to respond

                if heard_yes:
                    self.get_logger().info('[Flow] YES — continuing conversation')
                    self._say_quick("Tell me.")
                    time.sleep(0.5)   # small gap before next recording
                    # loop continues → record 5s again
                else:
                    self.get_logger().info('[Flow] No YES — ending conversation')
                    self._say("Good bye.")
                    break

        except Exception as e:
            self.get_logger().error(f'[v8e] Error: {e}')
            self._say("Something went wrong.")
        finally:
            self.is_processing = False
            self.get_logger().info('[v8e] Conversation ended. Ready for next press.')

    # ══════════════════════════════════════════════════════════════════════════
    # Listen for YES — 3s window, RMS > 1000 + keyword match
    # ══════════════════════════════════════════════════════════════════════════
    def _listen_for_yes(self, duration: float = 3.0) -> bool:
        """
        Records for `duration` seconds in 200ms chunks.
        Returns True if:
          - Any chunk has RMS > YES_RMS_THRESHOLD  (someone spoke)
          - AND the full audio transcribes to a YES keyword
        Returns False if silence throughout.
        """
        chunk_size  = int(self.sample_rate * 0.2)   # 200ms chunks
        deadline    = time.time() + duration
        all_chunks  = []
        spike_found = False

        # Collect audio chunks, flag if volume spike detected
        while time.time() < deadline:
            with self._sd_lock:
                chunk = sd.rec(chunk_size, samplerate=self.sample_rate,
                               channels=1, dtype='int16', device=self.mic_index)
                sd.wait()
            all_chunks.append(chunk)
            rms = float(np.sqrt(np.mean(chunk.astype(np.float32) ** 2)))
            if rms > YES_RMS_THRESHOLD:
                spike_found = True
                self.get_logger().info(f'[YES-check] Volume spike RMS={rms:.0f}')

        if not spike_found:
            self.get_logger().info('[YES-check] No volume spike — treating as NO')
            return False

        # Spike detected — transcribe full 3s to confirm keyword
        full_audio = np.concatenate(all_chunks)
        wav_path   = self._save_wav(full_audio)
        text       = self._transcribe(wav_path).lower().strip()
        os.unlink(wav_path)

        self.get_logger().info(f'[YES-check] Heard: "{text}"')

        matched = any(kw in text for kw in YES_KEYWORDS)
        if matched:
            self.get_logger().info('[YES-check] YES keyword matched')
        else:
            self.get_logger().info('[YES-check] No YES keyword — treating as NO')
        return matched

    # ══════════════════════════════════════════════════════════════════════════
    # Audio utilities
    # ══════════════════════════════════════════════════════════════════════════
    def _save_wav(self, audio_data: np.ndarray) -> str:
        tmp = tempfile.NamedTemporaryFile(suffix='.wav', delete=False)
        with wave.open(tmp.name, 'wb') as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(self.sample_rate)
            wf.writeframes(audio_data.tobytes())
        return tmp.name

    def _transcribe(self, wav_path: str) -> str:
        # Primary: Groq whisper-large-v3
        if self.groq is not None:
            try:
                with open(wav_path, 'rb') as f:
                    tx = self.groq.audio.transcriptions.create(
                        model='whisper-large-v3',
                        file=f,
                        language='en',
                        temperature=0.0,
                        response_format='text',
                    )
                result = (tx if isinstance(tx, str) else tx.text or '').strip()
                self.get_logger().info(f'[ASR] Groq: "{result}"')
                return result
            except Exception as e:
                self.get_logger().warn(f'[ASR] Groq failed ({e}) — trying OpenAI')

        # Fallback: OpenAI whisper-1
        if self.ai is not None:
            try:
                with open(wav_path, 'rb') as f:
                    tx = self.ai.audio.transcriptions.create(
                        model='whisper-1', file=f, language='en', temperature=0.0)
                return (tx.text or '').strip()
            except Exception as e:
                self.get_logger().error(f'[ASR] OpenAI fallback failed: {e}')

        return ''

    # ══════════════════════════════════════════════════════════════════════════
    # LLM routing + response
    # ══════════════════════════════════════════════════════════════════════════
    def _route_and_respond(self, text: str):
        if self.ai is None:
            self._say("OpenAI not available.")
            return

        with self._lock:
            objects = list(self.registry.values())
        obj_lines = '\n'.join(
            f"- key=\"{o['key']}\" label=\"{o['friendly_label']}\" {o['distance']:.1f} m"
            for o in objects
        ) if objects else 'No LiDAR objects detected.'

        content = f"LiDAR Data:\n{obj_lines}\n\nUser said: {text}"
        self.get_logger().info(f'\n--- [ROUTER INPUT] ---\n{content}\n----------------------')

        try:
            # [v7] Build messages with session history for multi-turn context
            messages = [{"role": "system", "content": ROUTER_SYSTEM_PROMPT}]
            messages.extend(self.session_history)
            messages.append({"role": "user", "content": content})

            resp = self.ai.chat.completions.create(
                model=self.openai_model,
                messages=messages,
                response_format={"type": "json_object"},
                temperature=0.1,
            )
            intent_str = resp.choices[0].message.content.strip()
            self.get_logger().info(f'\n--- [ROUTER OUTPUT] ---\n{intent_str}\n-----------------------')
            intent     = json.loads(intent_str)

            # [v8d] Store NATURAL conversation text in history — not the full
            # LiDAR context blob or routing JSON. This lets the LLM read history
            # as a normal conversation so it can recall names, prior questions, etc.
            # User turn: just what the user actually said (no LiDAR noise)
            # Assistant turn: just what the cane actually spoke (speech_response)
            spoken = intent.get("speech_response", "")
            self.session_history.append({"role": "user",      "content": text})
            self.session_history.append({"role": "assistant", "content": spoken if spoken else "[performed action]"})

        except Exception as e:
            self.get_logger().error(f'[Router] LLM error: {e}')
            self._say("I had trouble understanding that.")
            return

        # ── Execute action ────────────────────────────────────────────────────
        action = intent.get("action", "none")
        teleop_thread = None   # [v8e] Nav2-based teleop is async, no thread to join
        if action == "stop":
            self._cancel_nav()
        elif action == "navigate":
            target = self.registry.get(intent.get('target_key', ''))
            self._navigate_to(target) if target else self._say("I can't find that right now.")
        elif action == "teleop":
            d, dm = intent.get("teleop_dir"), intent.get("teleop_dist_m")
            if d and dm:
                # [v8] Speak confirmation before moving so user knows it's happening
                dist_str = f"{dm:.1f}" if dm != int(dm) else str(int(dm))
                self._say(f"Moving {d} {dist_str} meters.")
                self._execute_teleop(d, dm)   # [v8e] async Nav2 goal — no return value needed

        # [v8c] Notification sequence:
        #   1. Announce "Notification sent" IMMEDIATELY (user hears it right away)
        #   2. Search Tavily if needed
        #   3. Generate SHORT 1-sentence summary → publish as notification content
        #   4. Speak a fuller 2-sentence response to the user
        #
        # Notification content and spoken response are intentionally different:
        # notification is short enough to display on a phone; speech is richer.

        if intent.get("notification_message"):
            # Announce immediately — don't make user wait for search to finish
            self._say("Notification sent.")

        # Run search
        search_result = None
        if intent.get("search_query"):
            search_result = self._search(intent["search_query"])

        # If both notification and search: generate two different summaries
        if intent.get("notification_message") and search_result:
            # SHORT 1-sentence summary for notification
            short_resp = self.ai.chat.completions.create(
                model=self.openai_model,
                messages=[
                    {"role": "system",
                     "content": "Summarize in exactly ONE short sentence suitable for a phone notification."},
                    {"role": "user",
                     "content": f"User asked: {text}\nSearch result: {search_result}"},
                ],
                temperature=0.2,
            )
            short_summary = short_resp.choices[0].message.content.strip()
            msg      = String()
            msg.data = short_summary
            self.notify_pub.publish(msg)

            # FULLER 2-sentence spoken response
            full_resp = self.ai.chat.completions.create(
                model=self.openai_model,
                messages=[
                    {"role": "system",
                     "content": "You are SmartCane. Summarize in 2 clear spoken sentences."},
                    {"role": "user",
                     "content": f"User asked: {text}\nSearch result: {search_result}"},
                ],
                temperature=0.3,
            )
            self._say(full_resp.choices[0].message.content.strip())

        elif intent.get("notification_message") and not search_result:
            # No search — just publish the literal notification_message
            msg      = String()
            msg.data = intent["notification_message"]
            self.notify_pub.publish(msg)

        elif search_result:
            # Search only, no notification — speak a 2-sentence summary
            full_resp = self.ai.chat.completions.create(
                model=self.openai_model,
                messages=[
                    {"role": "system",
                     "content": "You are SmartCane. Summarize in 2 clear spoken sentences."},
                    {"role": "user",
                     "content": f"User asked: {text}\nSearch result: {search_result}"},
                ],
                temperature=0.3,
            )
            self._say(full_resp.choices[0].message.content.strip())

        elif intent.get("needs_camera", False):
            if self.latest_image and CV_BRIDGE_OK:
                self._vision(text, obj_lines)
            else:
                self._say("Camera is not available right now.")

        else:
            speech = intent.get("speech_response", "")
            if speech:
                self._say(speech)

        # [v8e] Nav2-based teleop is async (goal sent, result via callback)
        # No thread join needed — "Anything else?" fires immediately after speaking

    # ══════════════════════════════════════════════════════════════════════════
    # Web search
    # ══════════════════════════════════════════════════════════════════════════
    def _search(self, query: str) -> str:
        if not self.tavily_key:
            return "No search key."
        try:
            r = requests.post(
                "https://api.tavily.com/search",
                json={"api_key": self.tavily_key, "query": query,
                      "search_depth": "basic", "max_results": 2},
                timeout=10
            )
            if r.status_code == 200:
                return "\n".join(x.get('content', '') for x in r.json().get('results', []))
        except Exception as e:
            self.get_logger().error(f'[Search] {e}')
        return "Search failed."

    # ══════════════════════════════════════════════════════════════════════════
    # Vision
    # ══════════════════════════════════════════════════════════════════════════
    def _vision(self, user_text: str, obj_lines: str):
        try:
            cv_img   = self.bridge.imgmsg_to_cv2(self.latest_image, desired_encoding='bgr8')
            img_path = os.path.join(self.image_save_dir, f"scene_{int(time.time())}.jpg")
            cv2.imwrite(img_path, cv_img)

            _, buf  = cv2.imencode('.jpg', cv2.resize(cv_img, (640, 480)))
            img_b64 = base64.b64encode(buf).decode('utf-8')

            resp = self.ai.chat.completions.create(
                model=self.openai_model,
                messages=[
                    {"role": "system", "content": VISION_SYSTEM_PROMPT},
                    {"role": "user", "content": [
                        {"type": "text",
                         "text": f"LiDAR:\n{obj_lines}\n\nUser asked: {user_text}"},
                        {"type": "image_url",
                         "image_url": {"url": f"data:image/jpeg;base64,{img_b64}",
                                       "detail": "low"}},
                    ]},
                ],
                temperature=0.3,
            )
            self._say(resp.choices[0].message.content.strip())
        except Exception as e:
            self.get_logger().error(f'[Vision] {e}')
            self._say("I had trouble with the camera.")

    # ══════════════════════════════════════════════════════════════════════════
    # Navigation
    # ══════════════════════════════════════════════════════════════════════════
    def _navigate_to(self, obj: dict):
        if not self._nav_client.wait_for_server(timeout_sec=3.0):
            self._say("Navigation offline.")
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id    = 'map'
        try:
            goal.pose.pose.position.x    = float(obj['map_x'])
            goal.pose.pose.position.y    = float(obj['map_y'])
            goal.pose.pose.orientation.w = 1.0
        except KeyError:
            self._say("Object found but map position unknown.")
            return
        label = obj.get('friendly_label', 'target')
        self.get_logger().info(f'[Nav] → {label}')
        self._say(f"Navigating to the {label}.")
        self._nav_active = True   # [v8c] mark nav running for joystick override
        self._nav_client.send_goal_async(goal).add_done_callback(self._nav_response_cb)

    def _nav_response_cb(self, future):
        h = future.result()
        if not h.accepted:
            self._say("Path rejected.")
            return
        self._nav_handle = h
        h.get_result_async().add_done_callback(self._nav_result_cb)

    def _nav_result_cb(self, future):
        self._nav_active = False   # [v8c] nav finished — joystick override no longer needed
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._say("We have arrived.")
        else:
            self._say("Navigation failed.")

    def _cancel_nav(self):
        if hasattr(self, '_nav_handle') and self._nav_handle:
            self._nav_handle.cancel_goal_async()
            self._say("Stopping.")

    # ══════════════════════════════════════════════════════════════════════════
    # Teleop
    # ══════════════════════════════════════════════════════════════════════════
    def _execute_teleop(self, direction: str, distance_m: float):
        """[v8e] Teleop via Nav2 goal — computes target pose from current odom +
        direction/distance, then sends NavigateToPose. Accurate to odometry
        precision regardless of wheel slip or motor latency.

        Direction vectors are relative to the robot current heading (yaw):
          forward  → along +robot heading
          backward → opposite to robot heading
          left     → 90 deg left of heading (mecanum strafe)
          right    → 90 deg right of heading (mecanum strafe)
        """
        import math

        if not self._nav_client.wait_for_server(timeout_sec=3.0):
            self._say("Navigation offline.")
            return None

        yaw = self._robot_yaw

        # Direction unit vector in map frame based on current robot heading
        if   direction == "forward":  dx, dy =  math.cos(yaw),  math.sin(yaw)
        elif direction == "backward": dx, dy = -math.cos(yaw), -math.sin(yaw)
        elif direction == "left":     dx, dy = -math.sin(yaw),  math.cos(yaw)
        elif direction == "right":    dx, dy =  math.sin(yaw), -math.cos(yaw)
        else:
            self._say("Unknown direction.")
            return None

        goal_x = self._robot_x + dx * distance_m
        goal_y = self._robot_y + dy * distance_m

        self.get_logger().info(
            f"[Teleop] {direction} {distance_m}m "
            f"from ({self._robot_x:.2f},{self._robot_y:.2f}) yaw={math.degrees(yaw):.1f}deg "
            f"-> goal ({goal_x:.2f},{goal_y:.2f})"
        )

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id    = "map"
        goal_msg.pose.pose.position.x    = goal_x
        goal_msg.pose.pose.position.y    = goal_y
        goal_msg.pose.pose.orientation.w = 1.0   # maintain current heading

        self._nav_active = True
        self._nav_client.send_goal_async(goal_msg).add_done_callback(
            self._nav_response_cb
        )
        return None   # Nav2 is async — no thread to join

    # ══════════════════════════════════════════════════════════════════════════
    # TTS — blocking (waits until audio finishes playing)
    # ══════════════════════════════════════════════════════════════════════════
    def _say(self, text: str):
        self.get_logger().info(f'[TTS] {text}')
        if not text:
            return

        if self.tts_backend == 'groq' and self.groq is not None:
            try:
                response    = self.groq.audio.speech.create(
                    model=ORPHEUS_MODEL,
                    voice=ORPHEUS_VOICE,
                    input=text,
                    response_format="wav",
                )
                audio_bytes = response.read()
                if audio_bytes:
                    p = subprocess.Popen(
                        ["aplay", "-D", PIPER_PLAY_DEVICE, "-q", "-"],
                        stdin=subprocess.PIPE
                    )
                    p.communicate(input=audio_bytes)
                    return
            except Exception as e:
                self.get_logger().warn(f'[TTS] Orpheus failed ({e}) — falling back to Piper')

        # Piper (either selected or fallback)
        self._say_piper(text)

    # ══════════════════════════════════════════════════════════════════════════
    # TTS — quick / fire-and-forget (for "Thinking.", "Tell me.")
    # Pipeline continues immediately while audio plays in background
    # ══════════════════════════════════════════════════════════════════════════
    def _say_quick(self, text: str):
        self.get_logger().info(f'[TTS] {text}')
        if not text:
            return

        def _play():
            if self.tts_backend == 'groq' and self.groq is not None:
                try:
                    response    = self.groq.audio.speech.create(
                        model=ORPHEUS_MODEL,
                        voice=ORPHEUS_VOICE,
                        input=text,
                        response_format="wav",
                    )
                    audio_bytes = response.read()
                    if audio_bytes:
                        p = subprocess.Popen(
                            ["aplay", "-D", PIPER_PLAY_DEVICE, "-q", "-"],
                            stdin=subprocess.PIPE
                        )
                        p.communicate(input=audio_bytes)
                    return
                except Exception as e:
                    self.get_logger().warn(f'[TTS quick] Orpheus failed: {e}')
            # Piper fallback
            try:
                r = requests.post(PIPER_SERVER_URL, json={"text": text}, timeout=5)
                r.raise_for_status()
                if r.content.startswith(b"RIFF"):
                    p = subprocess.Popen(
                        ["aplay", "-D", PIPER_PLAY_DEVICE, "-q", "-"],
                        stdin=subprocess.PIPE)
                    p.communicate(input=r.content)
            except Exception as e:
                self.get_logger().warn(f'[TTS quick] Piper fallback failed: {e}')

        threading.Thread(target=_play, daemon=True).start()

    # ══════════════════════════════════════════════════════════════════════════
    # Piper HTTP TTS (sentence-by-sentence with prefetch)
    # ══════════════════════════════════════════════════════════════════════════
    def _say_piper(self, text: str):
        try:
            parts = [s.strip() for s in re.split(r'(?<=[.!?])\s+', text.strip()) if s.strip()]
            import concurrent.futures

            def fetch(s):
                r = requests.post(PIPER_SERVER_URL, json={"text": s}, timeout=10)
                r.raise_for_status()
                return r.content

            with concurrent.futures.ThreadPoolExecutor(max_workers=1) as ex:
                fut = ex.submit(fetch, parts[0])
                for i in range(len(parts)):
                    data = fut.result()
                    if i + 1 < len(parts):
                        fut = ex.submit(fetch, parts[i + 1])
                    if data and data.startswith(b"RIFF"):
                        p = subprocess.Popen(
                            ["aplay", "-D", PIPER_PLAY_DEVICE, "-q", "-"],
                            stdin=subprocess.PIPE)
                        p.communicate(input=data)
        except Exception as e:
            self.get_logger().warn(f'[TTS] Piper failed: {e}')

    # ══════════════════════════════════════════════════════════════════════════
    # Cleanup
    # ══════════════════════════════════════════════════════════════════════════
    def destroy_node(self):
        if self.gpio_enabled:
            GPIO.cleanup()
        super().destroy_node()


def main():
    rclpy.init()
    try:
        rclpy.spin(CaneMVPV6sMTNode())
    except Exception as e:
        print(f'Fatal: {e}')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()