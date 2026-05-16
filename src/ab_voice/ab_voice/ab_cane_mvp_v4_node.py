#!/usr/bin/env python3
"""
ab_voice/ab_cane_mvp_v4_node.py
Smart Cane MVP — v4

v4 changes vs v3:
  [GROQ]    Whisper transcription now uses Groq API (whisper-large-v3)
            - Latency: 0.3–0.8s  (was 7–13s with OpenAI)
            - Requires: GROQ_API_KEY env var
            - OpenAI key still used for GPT-4o routing + vision

  [FIX]     RMS silence guard before sending audio to Whisper
            - Prevents hallucinations on quiet/silent recordings

  [FIX]     Proportional TTS cooldown after _say()
            - 0.12s per word, min 1.0s, max 4.0s
            - _tts_end_time marks END of protection window

  [FIX]     Wake-word false-positive guard
            - _audio_loop suppresses spikes until time.time() > _tts_end_time + 2s

  [FIX]     _say_quick() for short feedback phrases — no cooldown sleep

  [FIX]     _sd_lock — single threading.Lock() guards ALL sd.rec() calls
            - Prevents segfault when _audio_loop and _process_command_cycle
              both try to record simultaneously on Pi4

Required env vars on Pi:
  export OPENAI_API_KEY="sk-..."    # GPT-4o routing + vision
  export GROQ_API_KEY="gsk_..."     # Whisper transcription
  export TAVILY_API_KEY="tvly-..."  # optional web search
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
from geometry_msgs.msg import PoseStamped, Twist
from action_msgs.msg import GoalStatus

import RPi.GPIO as GPIO

import numpy as np
import sounddevice as sd

# ── OpenAI (GPT-4o routing + vision only) ────────────────────────────────────
try:
    from openai import OpenAI
    OPENAI_OK = True
except ImportError:
    OPENAI_OK = False

# ── Groq (Whisper transcription only) ────────────────────────────────────────
try:
    from groq import Groq
    GROQ_OK = True
except ImportError:
    GROQ_OK = False

# ── CV bridge ─────────────────────────────────────────────────────────────────
try:
    import cv2
    from cv_bridge import CvBridge
    CV_BRIDGE_OK = True
except ImportError:
    CV_BRIDGE_OK = False


# ── Constants ──────────────────────────────────────────────────────────────────
PIPER_SERVER_URL      = "http://127.0.0.1:8042/"
PIPER_PLAY_DEVICE     = "plughw:0,0"
SILENCE_RMS_THRESHOLD = 300


ROUTER_SYSTEM_PROMPT = """You are the routing brain for a smart cane for the visually impaired.
You receive the user's spoken query and a list of nearby LiDAR objects.
Determine the intent and output STRICTLY valid JSON.

Rules for 'needs_camera':
- Set to true ONLY if the user asks about their surroundings, what is in the room, how many people, scene description, etc.

Rules for 'action':
- 'navigate': User wants to go to a specific object in the LiDAR list. (Set 'target_key' to the exact key).
- 'teleop': User wants to move a specific distance/direction (e.g., "move forward 3 feet", "go left 1 meter", "move ahead").
- 'stop': User wants to stop moving.
- 'none': Default conversational response.

Rules for 'search_query':
- If the user asks for real-time information, weather, news, or internet facts, provide the search query string here. Otherwise null.

Rules for 'notification_message':
- If the user wants to send a text message or push notification to their phone, provide the message string here. Otherwise null.

Rules for teleop:
- Extract 'teleop_dir' (forward, backward, left, right).
- Extract 'teleop_dist_m' as a float in METERS. (1 foot = 0.3 meters).

Rules for 'speech_response':
- If 'needs_camera' or 'search_query' is used, leave this empty.
- If 'needs_camera' and 'search_query' are false, provide a short 1-2 sentence spoken response. Incorporate LiDAR distances if asked.

Output Format Example:
{
   "needs_camera": false,
   "action": "teleop",
   "target_key": null,
   "teleop_dir": "forward",
   "teleop_dist_m": 0.9,
   "search_query": null,
   "notification_message": null,
   "speech_response": "Moving forward 3 feet."
}
"""

VISION_SYSTEM_PROMPT = """You are the vision module for a smart cane for the visually impaired.
Describe the provided image in 2 to 4 clear sentences.
Describe the room layout, mention notable objects, people (are they standing/sitting?), and environment state (doors open/closed).
ALWAYS incorporate the exact distances from the provided LiDAR text list to give spatial awareness.
If uncertain, say so briefly."""


class CaneMVPNode(Node):
    def __init__(self):
        super().__init__('cane_mvp_node')

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter('record_seconds',    5.0)
        self.declare_parameter('audio_sample_rate', 48000)
        self.declare_parameter('mic_input_index',   1)
        self.declare_parameter('openai_model',      'gpt-4o-mini')

        self.record_sec   = float(self.get_parameter('record_seconds').value)
        self.sample_rate  = int(self.get_parameter('audio_sample_rate').value)
        self.mic_index    = int(self.get_parameter('mic_input_index').value)
        self.openai_model = str(self.get_parameter('openai_model').value)

        # ── API clients ───────────────────────────────────────────────────────
        openai_key = os.environ.get('OPENAI_API_KEY', '')
        groq_key   = os.environ.get('GROQ_API_KEY', '')

        self.ai   = OpenAI(api_key=openai_key) if (OPENAI_OK and openai_key) else None
        self.groq = Groq(api_key=groq_key)     if (GROQ_OK  and groq_key)   else None

        if self.groq:
            self.get_logger().info('[ASR] Using Groq whisper-large-v3 for transcription')
        elif self.ai:
            self.get_logger().warn('[ASR] Groq unavailable — falling back to OpenAI Whisper (slow)')
        else:
            self.get_logger().error('[ASR] No transcription API available! Set GROQ_API_KEY.')

        self.tavily_key       = os.environ.get('TAVILY_API_KEY', '')
        self.piper_model_path = os.path.expanduser("~/piper_models/en_US-lessac-medium.onnx")
        self.image_save_dir   = os.path.expanduser("~/abros_ws/saved_images")
        os.makedirs(self.image_save_dir, exist_ok=True)

        # ── State ─────────────────────────────────────────────────────────────
        self.registry:     dict  = {}
        self.latest_image: Image = None
        self._lock         = threading.Lock()   # guards self.registry
        self._sd_lock      = threading.Lock()   # FIX: guards ALL sd.rec() calls — prevents segfault
        self.is_processing = False
        self._tts_end_time = 0.0               # wall time when TTS protection window ENDS

        # ── GPIO button (pin 26) ──────────────────────────────────────────────
        self.gpio_enabled = False
        try:
            GPIO.setmode(GPIO.BCM)
            GPIO.setup(26, GPIO.IN, pull_up_down=GPIO.PUD_UP)
            self.gpio_enabled = True
            self.get_logger().info('[GPIO] Button on pin 26 ready (polling mode).')
            threading.Thread(target=self._gpio_poll_loop, daemon=True).start()
        except Exception as e:
            self.get_logger().warn(f'[GPIO] Button disabled: {e}')

        if CV_BRIDGE_OK:
            self.bridge = CvBridge()

        # ── ROS connections ───────────────────────────────────────────────────
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.notify_pub  = self.create_publisher(String, '/cane/notify', 10)

        self.create_subscription(String, '/detected_objects',       self._cb_objects, 10)
        if CV_BRIDGE_OK:
            self.create_subscription(Image, '/camera/image_annotated', self._cb_image, 2)

        threading.Thread(target=self._audio_loop, daemon=True).start()

        self.get_logger().info('=== Smart Cane MVP v4 Online (Groq Whisper) ===')
        self._say('I am online and ready.')

    # ══════════════════════════════════════════════════════════════════════════
    # GPIO polling
    # ══════════════════════════════════════════════════════════════════════════
    def _gpio_poll_loop(self):
        prev_state = GPIO.HIGH
        while rclpy.ok():
            try:
                curr_state = GPIO.input(26)
                if prev_state == GPIO.HIGH and curr_state == GPIO.LOW:
                    if not self.is_processing:
                        self.get_logger().info('[Button] GPIO 26 press → activating voice')
                        threading.Thread(target=self._process_command_cycle, daemon=True).start()
                prev_state = curr_state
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
    # Wake word audio loop
    # ══════════════════════════════════════════════════════════════════════════
    def _audio_loop(self):
        self.get_logger().info('Say "Hello" to activate.')

        while rclpy.ok():
            if self.is_processing:
                time.sleep(0.5)
                continue

            try:
                # FIX: _sd_lock prevents concurrent sd.rec() with command cycle
                with self._sd_lock:
                    sniff = sd.rec(int(1.5 * self.sample_rate), samplerate=self.sample_rate,
                                   channels=1, dtype='int16', device=self.mic_index)
                    sd.wait()

                rms = np.sqrt(np.mean(sniff.astype(np.float32) ** 2))
                if rms < 1100:
                    continue

                # suppress spikes during/after TTS playback
                if time.time() < self._tts_end_time + 2.0:
                    self.get_logger().info(
                        f'[VAD] Spike suppressed — TTS cooldown (RMS {rms:.0f})')
                    continue

                self.get_logger().info(f"[VAD] Volume spike (RMS {rms:.0f}). Checking wake word...")

                with self._sd_lock:
                    followup = sd.rec(int(2.5 * self.sample_rate), samplerate=self.sample_rate,
                                      channels=1, dtype='int16', device=self.mic_index)
                    sd.wait()

                full_audio = np.concatenate((sniff, followup))
                wav_path   = self._save_wav(full_audio)
                text       = self._transcribe(wav_path).lower()
                os.unlink(wav_path)

                if not text:
                    continue

                self.get_logger().info(f"[Wake Word Check] Heard: '{text}'")

                wake_words = [r'\bhello\b', r'\bhey\b', r'\bhi\b', r'\bhay\b']
                if any(re.search(w, text) for w in wake_words):
                    self.get_logger().info("\n>>> WAKE WORD DETECTED! <<<\n")
                    self._process_command_cycle()

            except Exception as e:
                self.get_logger().error(f"Audio loop error: {e}")
                time.sleep(1)

    # ══════════════════════════════════════════════════════════════════════════
    # VAD helper
    # ══════════════════════════════════════════════════════════════════════════
    def _wait_for_speech_vad(self, timeout=7.0) -> bool:
        deadline = time.time() + timeout
        chunk    = int(self.sample_rate * 0.2)
        while time.time() < deadline:
            # FIX: _sd_lock prevents concurrent sd.rec()
            with self._sd_lock:
                audio = sd.rec(chunk, samplerate=self.sample_rate,
                               channels=1, dtype='int16', device=self.mic_index)
                sd.wait()
            if float(np.sqrt(np.mean(audio.astype(np.float32) ** 2))) >= 1100:
                return True
        return False

    # ══════════════════════════════════════════════════════════════════════════
    # Core command pipeline
    # ══════════════════════════════════════════════════════════════════════════
    def _process_command_cycle(self):
        self.is_processing = True
        time.sleep(1.0)
        self._say("Yes, tell me.")

        while rclpy.ok():
            self.get_logger().info(f"[Audio] Recording for {self.record_sec}s...")

            # FIX: _sd_lock prevents concurrent sd.rec() with audio loop
            with self._sd_lock:
                audio_data = sd.rec(
                    int(self.record_sec * self.sample_rate),
                    samplerate=self.sample_rate,
                    channels=1, dtype='int16',
                    device=self.mic_index
                )
                sd.wait()

            self._say_quick("Thinking.")

            try:
                wav_path = self._save_wav(audio_data)
                self.get_logger().info("[ASR] Transcribing...")
                text = self._transcribe(wav_path).lower()
                os.unlink(wav_path)

                if not text:
                    self._say("I didn't catch that.")
                    time.sleep(1.0)
                    if not self._wait_for_speech_vad(timeout=7.0):
                        break
                    continue

                self.get_logger().info(f"\n{'='*60}\n[USER QUERY]: {text}\n{'='*60}")
                self._route_intent_with_llm(text)

            except Exception as e:
                self.get_logger().error(f'Pipeline error: {e}')
                self._say('Something went wrong.')
                break

            time.sleep(1.0)

            if not self._wait_for_speech_vad(timeout=7.0):
                self.get_logger().info("[Audio] No follow-up. Going back to sleep.")
                break

        self.is_processing = False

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

    def _audio_rms(self, wav_path: str) -> float:
        with wave.open(wav_path, 'rb') as wf:
            frames = np.frombuffer(wf.readframes(wf.getnframes()), dtype=np.int16)
        if len(frames) == 0:
            return 0.0
        return float(np.sqrt(np.mean(frames.astype(np.float32) ** 2)))

    def _transcribe(self, wav_path: str) -> str:
        rms = self._audio_rms(wav_path)
        if rms < SILENCE_RMS_THRESHOLD:
            self.get_logger().info(f'[ASR] Silent audio (RMS {rms:.0f}) — skipping')
            return ''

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
                self.get_logger().warn(f'[ASR] Groq failed ({e}) — falling back to OpenAI')

        # Fallback: OpenAI whisper-1
        if self.ai is not None:
            try:
                with open(wav_path, 'rb') as f:
                    tx = self.ai.audio.transcriptions.create(
                        model='whisper-1',
                        file=f,
                        language='en',
                        temperature=0.0,
                    )
                return (tx.text or '').strip()
            except Exception as e:
                self.get_logger().error(f'[ASR] OpenAI fallback failed: {e}')

        return ''

    # ══════════════════════════════════════════════════════════════════════════
    # LLM routing
    # ══════════════════════════════════════════════════════════════════════════
    def tool_search_internet(self, query: str) -> str:
        self.get_logger().info(f"Tool: search_internet -> {query}")
        if not self.tavily_key:
            return "Error: TAVILY_API_KEY missing."
        try:
            resp = requests.post(
                "https://api.tavily.com/search",
                json={"api_key": self.tavily_key, "query": query,
                      "search_depth": "basic", "max_results": 2},
                timeout=10
            )
            if resp.status_code == 200:
                return "\n".join(r.get('content', '') for r in resp.json().get('results', []))
        except Exception as e:
            self.get_logger().error(f"Tavily failed: {e}")
        return "Search failed."

    def tool_send_notification(self, message: str):
        msg      = String()
        msg.data = message
        self.notify_pub.publish(msg)
        self._say("Notification sent.")

    def _route_intent_with_llm(self, text: str):
        if self.ai is None:
            self._say("OpenAI API not available.")
            return

        with self._lock:
            objects = list(self.registry.values())
        obj_lines = '\n'.join(
            f"- key=\"{o['key']}\" label=\"{o['friendly_label']}\" {o['distance']:.1f} m"
            for o in objects
        ) if objects else 'No LiDAR objects detected.'

        router_content = f"LiDAR Data:\n{obj_lines}\n\nUser said: {text}"
        self.get_logger().info(
            f"\n--- [LLM ROUTER INPUT] ---\n{router_content}\n--------------------------")

        try:
            resp = self.ai.chat.completions.create(
                model=self.openai_model,
                messages=[
                    {"role": "system", "content": ROUTER_SYSTEM_PROMPT},
                    {"role": "user",   "content": router_content},
                ],
                response_format={"type": "json_object"},
                temperature=0.1,
            )
            router_json_str = resp.choices[0].message.content.strip()
            self.get_logger().info(
                f"\n--- [LLM ROUTER OUTPUT] ---\n{router_json_str}\n---------------------------")
            intent_data = json.loads(router_json_str)
        except Exception as e:
            self.get_logger().error(f"Router LLM error: {e}")
            self._say("I had trouble understanding that.")
            return

        action = intent_data.get("action", "none")
        if action == "stop":
            self._cancel_nav()
        elif action == "navigate":
            target = self.registry.get(intent_data.get('target_key', ''))
            self._navigate_to(target) if target else self._say("I can't find that right now.")
        elif action == "teleop":
            direction  = intent_data.get("teleop_dir")
            distance_m = intent_data.get("teleop_dist_m")
            if direction and distance_m:
                self._execute_teleop(direction, distance_m)

        if intent_data.get("notification_message"):
            self.tool_send_notification(intent_data["notification_message"])

        if intent_data.get("search_query"):
            self.get_logger().info("\n>>> Internet Search <<<\n")
            search_result = self.tool_search_internet(intent_data["search_query"])
            summary = self.ai.chat.completions.create(
                model=self.openai_model,
                messages=[
                    {"role": "system",
                     "content": "You are SmartCane. Summarize in 1-2 short spoken sentences."},
                    {"role": "user",
                     "content": f"User asked: {text}\nSearch: {search_result}"},
                ],
                temperature=0.3,
            )
            self._say(summary.choices[0].message.content.strip())

        elif intent_data.get("needs_camera", False):
            if self.latest_image and CV_BRIDGE_OK:
                self._handle_vision_request(text, obj_lines)
            else:
                self._say("Camera is not available right now.")

        else:
            speech = intent_data.get("speech_response", "")
            if speech:
                self._say(speech)

    # ══════════════════════════════════════════════════════════════════════════
    # Vision
    # ══════════════════════════════════════════════════════════════════════════
    def _handle_vision_request(self, user_text: str, obj_lines: str):
        try:
            cv_img   = self.bridge.imgmsg_to_cv2(self.latest_image, desired_encoding='bgr8')
            img_path = os.path.join(self.image_save_dir, f"scene_{int(time.time())}.jpg")
            cv2.imwrite(img_path, cv_img)
            self.get_logger().info(f"[Camera] Saved -> {img_path}")

            _, buffer = cv2.imencode('.jpg', cv2.resize(cv_img, (640, 480)))
            img_b64   = base64.b64encode(buffer).decode('utf-8')

            resp = self.ai.chat.completions.create(
                model=self.openai_model,
                messages=[
                    {"role": "system", "content": VISION_SYSTEM_PROMPT},
                    {"role": "user", "content": [
                        {"type": "text",
                         "text": f"LiDAR Data:\n{obj_lines}\n\nUser asked: {user_text}"},
                        {"type": "image_url",
                         "image_url": {
                             "url": f"data:image/jpeg;base64,{img_b64}",
                             "detail": "low"
                         }},
                    ]},
                ],
                temperature=0.3,
            )
            reply = resp.choices[0].message.content.strip()
            self.get_logger().info(f"\n--- [VISION OUTPUT] ---\n{reply}\n-----------------------")
            self._say(reply)

        except Exception as e:
            self.get_logger().error(f"Vision error: {e}")
            self._say("I had trouble looking at the camera.")

    # ══════════════════════════════════════════════════════════════════════════
    # Navigation
    # ══════════════════════════════════════════════════════════════════════════
    def _navigate_to(self, obj: dict):
        if not self._nav_client.wait_for_server(timeout_sec=3.0):
            self._say('Navigation system offline.')
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id    = 'map'
        try:
            goal.pose.pose.position.x    = float(obj['map_x'])
            goal.pose.pose.position.y    = float(obj['map_y'])
            goal.pose.pose.orientation.w = 1.0
        except KeyError:
            self._say("I see the object but don't have its map coordinates yet.")
            return

        label = obj.get('friendly_label', 'target')
        self.get_logger().info(f"[Nav] Goal → {label}")
        self._say(f"Navigating to the {label}.")
        self._nav_client.send_goal_async(goal).add_done_callback(self._nav_goal_response_cb)

    def _nav_goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._say('The navigation path was rejected.')
            return
        self.get_logger().info("[Nav] Goal accepted! Driving...")
        self._nav_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self._nav_result_cb)

    def _nav_result_cb(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._say('We have arrived.')
        else:
            self.get_logger().warn(f"[Nav] Failed, status={status}")
            self._say('Navigation canceled or failed.')

    def _cancel_nav(self):
        if hasattr(self, '_nav_handle') and self._nav_handle:
            self._nav_handle.cancel_goal_async()
            self._say("Stopping navigation.")

    # ══════════════════════════════════════════════════════════════════════════
    # Teleop
    # ══════════════════════════════════════════════════════════════════════════
    def _execute_teleop(self, direction: str, distance_meters: float):
        speed = 0.2
        if not distance_meters or distance_meters <= 0:
            return
        duration = distance_meters / speed

        twist = Twist()
        if   direction == "forward":  twist.linear.x =  speed
        elif direction == "backward": twist.linear.x = -speed
        elif direction == "left":     twist.linear.y =  speed
        elif direction == "right":    twist.linear.y = -speed

        self.get_logger().info(f"[Teleop] {direction} {distance_meters}m ({duration:.1f}s)")

        def _drive():
            self.cmd_vel_pub.publish(twist)
            time.sleep(duration)
            self.cmd_vel_pub.publish(Twist())
            self.get_logger().info("[Teleop] Done.")

        threading.Thread(target=_drive, daemon=True).start()

    # ══════════════════════════════════════════════════════════════════════════
    # TTS shared playback helper
    # ══════════════════════════════════════════════════════════════════════════
    def _play_tts(self, text: str):
        import concurrent.futures

        parts = [s.strip() for s in re.split(r'(?<=[.!?])\s+', text.strip()) if s.strip()]
        if not parts:
            return

        def fetch(sent):
            r = requests.post(PIPER_SERVER_URL, json={"text": sent}, timeout=10)
            r.raise_for_status()
            return r.content

        try:
            with concurrent.futures.ThreadPoolExecutor(max_workers=1) as executor:
                future = executor.submit(fetch, parts[0])
                for i in range(len(parts)):
                    audio_data = future.result()
                    if i + 1 < len(parts):
                        future = executor.submit(fetch, parts[i + 1])
                    if audio_data and audio_data.startswith(b"RIFF"):
                        p = subprocess.Popen(
                            ["aplay", "-D", PIPER_PLAY_DEVICE, "-q", "-"],
                            stdin=subprocess.PIPE
                        )
                        p.communicate(input=audio_data)
        except Exception as e:
            self.get_logger().warn(f"Piper HTTP failed ({e}), falling back to CLI")
            try:
                clean = text.replace("'", "").replace('"', '')
                cmd   = (f"echo '{clean}' | ~/.local/bin/piper --model {self.piper_model_path} "
                         f"--output_file /tmp/tts.wav 2>/dev/null && "
                         f"aplay -D {PIPER_PLAY_DEVICE} -q /tmp/tts.wav")
                subprocess.run(cmd, shell=True, check=False)
            except Exception as e2:
                self.get_logger().warn(f'TTS CLI error: {e2}')

    # ══════════════════════════════════════════════════════════════════════════
    # TTS — full (proportional cooldown, used for all responses)
    # ══════════════════════════════════════════════════════════════════════════
    def _say(self, text: str):
        self.get_logger().info(f'[TTS] {text}')
        if not text:
            return

        self._play_tts(text)

        word_count         = len(text.split())
        cooldown           = max(1.0, min(4.0, word_count * 0.12))
        self._tts_end_time = time.time() + cooldown   # marks END of protection window
        time.sleep(cooldown)

    # ══════════════════════════════════════════════════════════════════════════
    # TTS — quick (no cooldown sleep, for "Thinking." etc.)
    # ══════════════════════════════════════════════════════════════════════════
    def _say_quick(self, text: str):
        self.get_logger().info(f'[TTS] {text}')
        if not text:
            return

        try:
            r = requests.post(PIPER_SERVER_URL, json={"text": text}, timeout=5)
            r.raise_for_status()
            if r.content.startswith(b"RIFF"):
                p = subprocess.Popen(
                    ["aplay", "-D", PIPER_PLAY_DEVICE, "-q", "-"],
                    stdin=subprocess.PIPE
                )
                p.communicate(input=r.content)
        except Exception as e:
            self.get_logger().warn(f'[TTS quick] failed: {e}')

        self._tts_end_time = time.time() + 1.5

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
        rclpy.spin(CaneMVPNode())
    except Exception as e:
        print(f'Fatal: {e}')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()