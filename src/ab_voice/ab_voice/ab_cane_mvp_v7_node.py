#!/usr/bin/env python3
"""
ab_voice/ab_cane_mvp_v7_node.py
Smart Cane MVP — v7  (simple + multi-turn)

Changes v6s_mt → v7:
  1. YES_RMS_THRESHOLD 1000 → 600  + listen window 3s → 5s
     User's "yes/yeah" was not crossing the old threshold at normal volume.
  2. Search runs BEFORE notification so notification contains actual result.
     Previously "send weather notification" published the literal string
     "plano weather" instead of the fetched weather content.
  3. session_history accumulates across turns within one button-press session.
     LLM now receives all prior exchanges as context for each new query.
  4. _execute_teleop publishes cmd_vel at 10Hz loop instead of once.
     motor_tel_node_v2 has timeout=0.3s — a single publish stopped the
     motors after 300ms regardless of requested distance.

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
ORPHEUS_VOICE = "troy"        # valid: autumn diana hannah austin daniel troy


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
- User wants to send a message/notification → provide string. Otherwise null.

Rules for teleop:
- Extract 'teleop_dir' (forward, backward, left, right).
- Extract 'teleop_dist_m' as float in METERS. (1 foot = 0.3 meters).

Rules for 'speech_response':
- If 'needs_camera' or 'search_query' used, leave empty.
- Otherwise provide 1-2 sentence spoken response. Incorporate LiDAR distances if relevant.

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

        self.get_logger().info(f'[v7] TTS backend : {self.tts_backend}')
        if self.groq:
            self.get_logger().info('[v7] ASR        : Groq whisper-large-v3')
        else:
            self.get_logger().error('[v7] GROQ_API_KEY missing — ASR unavailable')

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
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.notify_pub  = self.create_publisher(String, '/cane/notify', 10)

        self.create_subscription(String, '/detected_objects',       self._cb_objects, 10)
        if CV_BRIDGE_OK:
            self.create_subscription(Image, '/camera/image_annotated', self._cb_image, 2)

        self.get_logger().info('=== Smart Cane v7 Online — press button to speak ===')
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
            self.get_logger().error(f'[v7] Error: {e}')
            self._say("Something went wrong.")
        finally:
            self.is_processing = False
            self.get_logger().info('[v7] Conversation ended. Ready for next press.')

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

            # [v7] Accumulate history for next turn in this session
            self.session_history.append({"role": "user",      "content": content})
            self.session_history.append({"role": "assistant", "content": intent_str})

        except Exception as e:
            self.get_logger().error(f'[Router] LLM error: {e}')
            self._say("I had trouble understanding that.")
            return

        # ── Execute action ────────────────────────────────────────────────────
        action = intent.get("action", "none")
        if action == "stop":
            self._cancel_nav()
        elif action == "navigate":
            target = self.registry.get(intent.get('target_key', ''))
            self._navigate_to(target) if target else self._say("I can't find that right now.")
        elif action == "teleop":
            d, dm = intent.get("teleop_dir"), intent.get("teleop_dist_m")
            if d and dm:
                self._execute_teleop(d, dm)

        # [v7] Run search FIRST so the result can be included in the notification
        search_result = None
        if intent.get("search_query"):
            search_result = self._search(intent["search_query"])

        # [v7] Send notification AFTER search — use actual search result as content if available
        if intent.get("notification_message"):
            msg      = String()
            msg.data = search_result if search_result else intent["notification_message"]
            self.notify_pub.publish(msg)
            self._say("Notification sent.")

        # ── Speak response ────────────────────────────────────────────────────
        if search_result:
            summary = self.ai.chat.completions.create(
                model=self.openai_model,
                messages=[
                    {"role": "system",
                     "content": "You are SmartCane. Summarize in 1-2 short spoken sentences."},
                    {"role": "user",
                     "content": f"User asked: {text}\nSearch result: {search_result}"},
                ],
                temperature=0.3,
            )
            self._say(summary.choices[0].message.content.strip())

        elif intent.get("needs_camera", False):
            if self.latest_image and CV_BRIDGE_OK:
                self._vision(text, obj_lines)
            else:
                self._say("Camera is not available right now.")

        else:
            speech = intent.get("speech_response", "")
            if speech:
                self._say(speech)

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
        self._nav_client.send_goal_async(goal).add_done_callback(self._nav_response_cb)

    def _nav_response_cb(self, future):
        h = future.result()
        if not h.accepted:
            self._say("Path rejected.")
            return
        self._nav_handle = h
        h.get_result_async().add_done_callback(self._nav_result_cb)

    def _nav_result_cb(self, future):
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
        speed    = 0.2
        duration = distance_m / speed
        twist    = Twist()
        if   direction == "forward":  twist.linear.x =  speed
        elif direction == "backward": twist.linear.x = -speed
        elif direction == "left":     twist.linear.y =  speed
        elif direction == "right":    twist.linear.y = -speed

        def _drive():
            # [v7] Publish at 10Hz throughout duration so motor_tel_node_v2
            #      timeout (0.3s) is never triggered mid-move.
            end_time  = time.time() + duration
            rate_secs = 0.1    # 10 Hz
            while time.time() < end_time:
                self.cmd_vel_pub.publish(twist)
                time.sleep(rate_secs)
            self.cmd_vel_pub.publish(Twist())   # stop

        threading.Thread(target=_drive, daemon=True).start()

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