# Web UI voice: end-to-end check (dev, 1 run, 2026-12-04, CPU only, no GPU lock)

`PORT=8098 scripts/start_web.sh voice` started Gurdy 3.0's speech service read-only (`gurdy2/voice:cpu`, Whisper turbo on the
CPU, Piper lessac) on 127.0.0.1:8770 and the web UI with flags web_ui + web_voice on the offline numpy robot. Clips were
recorded with the service's own Piper TTS and posted to `/api/voice` as the browser would (the browser mic itself was not used).

| clip | heard (Whisper) | confidence | STT time | result |
|---|---|---|---|---|
| "take off to zero point eight metres" | "Take off to 0.8 meters." | 0.81 | 7.6 s | first-takeoff question (rule confirm_first_flight) |
| "yes" | "Yes." | 0.91 | 9.9 s | takeoff; 8 s later flying at z 0.737 m |
| "stop" (in the air) | "Stop." | 0.85 | - | e-stop FIRST ("E-STOP pressed" logged before the user bubble), emergency landing, standing at z 0.0 |
| `/api/tts` "Stopping: emergency landing now." | - | - | - | 200 audio/wav, 102 444 bytes |

Limits: CPU Whisper is slow (8-10 s per utterance; `voice_gpu` = ~0.3 s by Gurdy 3.0's measurement, NOT RUN here); TTS
clips are clean speech, not a real microphone; the page's hold-to-talk and autoplay were not exercised in a browser.
