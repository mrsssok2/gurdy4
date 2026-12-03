import base64, json, sys, urllib.request
B = sys.argv[1]
P = {
 "orig": None,
 "plain": "This is a top-down photo of a floor. Is the floor completely empty, or is there any object, box, liquid, "
          "person, animal or other thing on it? Answer only with JSON: {\"anything_there\": true or false, \"what\": \"a few words\"}.",
 "list": "Look at this top-down photo of a floor. The flat grey colour is the empty floor. List every region whose colour "
         "differs from the flat grey (ignore the two dark shapes at the bottom edge: they are the robot's own feet). Then answer "
         "only with JSON: {\"anything_there\": true if you listed any region, \"what\": \"the regions\"}.",
}
sys.path.insert(0, "/home/mahadev/projects/gurdy4-v8fix/ros2_ws/src/gurdy4_modes")
from gurdy4_modes.landing_witness import PROMPT
P["orig"] = PROMPT
for model in ("qwen2.5vl:3b", "moondream"):
    for name, prompt in P.items():
        for i in (1, 2, 3):
            img = base64.b64encode(open(f"{B}/req_00{i}.png", "rb").read()).decode()
            body = {"model": model, "stream": False, "options": {"temperature": 0},
                    "messages": [{"role": "user", "content": prompt, "images": [img]}]}
            if model.startswith("qwen"):
                body["format"] = "json"
            try:
                r = json.load(urllib.request.urlopen(urllib.request.Request("http://127.0.0.1:11436/api/chat",
                    json.dumps(body).encode(), {"Content-Type": "application/json"}), timeout=180))
                a = r["message"]["content"].replace("\n", " ")[:150]
            except Exception as e:
                a = f"ERROR {e}"
            print(f"{model:13} {name:6} req_00{i}: {a}", flush=True)
