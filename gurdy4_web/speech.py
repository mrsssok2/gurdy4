"""Voice for the Gurdy 4.0 web UI (flag web_voice, off; on top of web_ui). Hold-to-talk audio -> Gurdy 3.0's speech
service (Whisper STT, POST /stt) -> the SAME path as typed text; replies spoken with Piper (POST /tts).
Stop words ALWAYS win: if the service flags a stop OR our own deterministic check (Gurdy 3.0's is_estop_phrase, no LLM)
matches the transcript, the robot's e-stop runs FIRST (air: emergency landing), before any chat or agent step; a stop is
never discarded as noise. Without the service, voice is off and says exactly what is missing; text chat always works."""
from __future__ import annotations

from gurdy4_modes.brain.g3 import is_estop_phrase

MAX_TTS = 400


class Voice:
    def __init__(self, host, speech, flags, url):
        self.host, self.speech, self.flags, self.url = host, speech, flags, url

    def why_not(self) -> str:
        if not self.flags.get("web_voice"):
            return "voice is off (flag web_voice): scripts/start_web.sh voice"
        if self.speech is None or not self.speech.available():
            return f"no speech service at {self.url} (start it with: scripts/start_web.sh voice)"
        return ""

    def available(self) -> bool:
        return not self.why_not()

    def handle_audio(self, audio: bytes) -> dict:
        try:
            hint = self.host.answer_hint()
        except Exception:                                  # noqa: BLE001
            hint = None
        tr = self.speech.stt(audio, hint, list(self.host.places()))
        text = (tr.get("text") or "").strip()
        conf = tr.get("confidence")
        if tr.get("stop") or (text and is_estop_phrase(text)):
            out = self.host.estop()                        # first: never waits for the agent, never filtered as noise
            self.host._add("user", text or "(stop)", voice=True, confidence=conf)
            return {"heard": text, "stop": True, "reply": out["reply"], "confidence": conf}
        if not text:
            self.host._add("system", "(heard nothing)")
            return {"heard": "", "rejected": tr.get("rejected") or "nothing heard"}
        if tr.get("rejected"):
            self.host._add("system", f"(heard noise: {text!r}, {tr['rejected']}; ignored)")
            self.host._add("robot", "Sorry, I didn't catch that.")
            return {"heard": text, "rejected": tr["rejected"], "confidence": conf}
        r = self.host.say(text, conf, voice=True)
        return {"heard": text, "confidence": conf, "stop": False, "reply": r["reply"], "stt_s": tr.get("seconds")}

    def speak(self, text: str) -> bytes:
        return self.speech.tts(text[:MAX_TTS])
