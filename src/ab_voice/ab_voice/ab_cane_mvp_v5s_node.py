#!/usr/bin/env python3
"""
ab_voice/ab_cane_mvp_v5s_node.py
Smart Cane MVP — v5s  (s = simple)

Flow:
  1. GPIO button press  →  "Yes, tell me?"
  2. Record 5 seconds
  3. Silent recording   →  "Goodbye."  →  done
  4. Audio captured     →  Groq Whisper → GPT-4o router → respond
  5. Done. No multi-turn. No wake word.

TTS: Groq Orpheus (canopylabs/orpheus-v1-english) — human-quality voice
ASR: Groq whisper-large-v3 — fast transcription
LLM: OpenAI GPT-4o-mini — routing + vision

Required env vars:
  export OPENAI_API_KEY="sk-..."
  export GROQ_API_KEY="gsk_..."
  export TAVILY_API_KEY="tvly-..."   # optional, for web search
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
PIPER_SERVER_URL      = "http://127.0.0.1:8042/"   # fallback only
PIPER_PLAY_DEVICE     = "plughw:0,0"
SILENCE_RMS_THRESHOLD = 300     # RMS below this = silent recording → "Goodbye"

ORPHEUS_MODEL = "canopylabs/orpheus-v1-english"
ORPHEUS_VOICE = "troy"           # warm natural male — good for assistant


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


class CaneMVPV5sNode(Node):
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
            self.get_logger().info('[v5s] Groq: Whisper + Orpheus TTS ready')
        else:
            self.get_logger().error('[v5s] GROQ_API_KEY missing!')

        self.tavily_key     = os.environ.get('TAVILY_API_KEY', '')
        self.image_save_dir = os.path.expanduser("~/abros_ws/saved_images")
        os.makedirs(self.image_save_dir, exist_ok=True)

        # ── State ─────────────────────────────────────────────────────────────
        self.registry:     dict  = {}
        self.latest_image: Image = None
        self._lock         = threading.Lock()
        self._sd_lock      = threading.Lock()   # prevents concurrent sd.rec() segfault
        self.is_processing = False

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

        self.get_logger().info('=== Smart Cane v5s Online — press button to speak ===')
        self._say('I am online and ready.')

    # ══════════════════════════════════════════════════════════════════════════
    # GPIO polling — only trigger
    # ══════════════════════════════════════════════════════════════════════════
    def _gpio_poll_loop(self):
        prev = GPIO.HIGH
        while rclpy.ok():
            try:
                curr = GPIO.input(26)
                if prev == GPIO.HIGH and curr == GPIO.LOW:
                    if not self.is_processing:
                        self.get_logger().info('[Button] Press detected')
                        threading.Thread(target=self._handle_press, daemon=True).start()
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
    # Main flow — single turn, no loop
    # ══════════════════════════════════════════════════════════════════════════
    def _handle_press(self):
        self.is_processing = True

        try:
            # Step 1: greet
            self._say("Yes, tell me?")

            # Step 2: record 5s
            self.get_logger().info(f'[Audio] Recording {self.record_sec}s...')
            with self._sd_lock:
                audio_data = sd.rec(
                    int(self.record_sec * self.sample_rate),
                    samplerate=self.sample_rate,
                    channels=1, dtype='int16',
                    device=self.mic_index
                )
                sd.wait()

            # Step 3: check silence
            rms = float(np.sqrt(np.mean(audio_data.astype(np.float32) ** 2)))
            self.get_logger().info(f'[Audio] RMS = {rms:.0f}')

            if rms < SILENCE_RMS_THRESHOLD:
                self.get_logger().info('[Audio] Silent — saying Goodbye')
                self._say("Good bye.")
                return

            # Step 4: transcribe
            self._say_quick("Thinking.")
            wav_path = self._save_wav(audio_data)
            text     = self._transcribe(wav_path).lower().strip()
            os.unlink(wav_path)

            if not text:
                self.get_logger().info('[ASR] Empty result — saying Goodbye')
                self._say("Good bye.")
                return

            self.get_logger().info(f'\n{"="*60}\n[USER]: {text}\n{"="*60}')

            # Step 5: route and respond
            self._route_and_respond(text)

        except Exception as e:
            self.get_logger().error(f'[v5s] Error: {e}')
            self._say("Something went wrong.")
        finally:
            self.is_processing = False
            self.get_logger().info('[v5s] Done. Ready for next button press.')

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
                self.get_logger().error(f'[ASR] OpenAI failed: {e}')

        return ''

    # ══════════════════════════════════════════════════════════════════════════
    # LLM routing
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
            resp = self.ai.chat.completions.create(
                model=self.openai_model,
                messages=[
                    {"role": "system", "content": ROUTER_SYSTEM_PROMPT},
                    {"role": "user",   "content": content},
                ],
                response_format={"type": "json_object"},
                temperature=0.1,
            )
            intent_str  = resp.choices[0].message.content.strip()
            self.get_logger().info(f'\n--- [ROUTER OUTPUT] ---\n{intent_str}\n-----------------------')
            intent      = json.loads(intent_str)
        except Exception as e:
            self.get_logger().error(f'[Router] LLM error: {e}')
            self._say("I had trouble understanding that.")
            return

        # ── Actions ───────────────────────────────────────────────────────────
        action = intent.get("action", "none")
        if action == "stop":
            self._cancel_nav()
        elif action == "navigate":
            target = self.registry.get(intent.get('target_key', ''))
            self._navigate_to(target) if target else self._say("I can't find that right now.")
        elif action == "teleop":
            d  = intent.get("teleop_dir")
            dm = intent.get("teleop_dist_m")
            if d and dm:
                self._execute_teleop(d, dm)

        if intent.get("notification_message"):
            msg      = String()
            msg.data = intent["notification_message"]
            self.notify_pub.publish(msg)
            self._say("Notification sent.")

        # ── Response ──────────────────────────────────────────────────────────
        if intent.get("search_query"):
            result  = self._search(intent["search_query"])
            summary = self.ai.chat.completions.create(
                model=self.openai_model,
                messages=[
                    {"role": "system",
                     "content": "You are SmartCane. Summarize in 1-2 short spoken sentences."},
                    {"role": "user",
                     "content": f"User asked: {text}\nSearch result: {result}"},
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
        self.get_logger().info(f"[Nav] → {label}")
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
            self.cmd_vel_pub.publish(twist)
            time.sleep(duration)
            self.cmd_vel_pub.publish(Twist())
        threading.Thread(target=_drive, daemon=True).start()

    # ══════════════════════════════════════════════════════════════════════════
    # TTS — Groq Orpheus (blocking, waits until audio finishes)
    # ══════════════════════════════════════════════════════════════════════════
    def _say(self, text: str):
        self.get_logger().info(f'[TTS] {text}')
        if not text:
            return

        if self.groq is not None:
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

        # Fallback: Piper HTTP server
        self._say_piper(text)

    # ── Piper fallback ────────────────────────────────────────────────────────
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
            self.get_logger().warn(f'[TTS] Piper fallback failed: {e}')

    # ── Quick TTS — fire and forget (for "Thinking.") ─────────────────────────
    def _say_quick(self, text: str):
        self.get_logger().info(f'[TTS] {text}')
        if not text:
            return

        def _play():
            if self.groq is not None:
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

        # Fire and forget — Groq Whisper starts immediately
        threading.Thread(target=_play, daemon=True).start()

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
        rclpy.spin(CaneMVPV5sNode())
    except Exception as e:
        print(f'Fatal: {e}')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()