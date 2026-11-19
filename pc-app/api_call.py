"""Call the calibration app's local tool API from the command line (see api_server.py).

    python api_call.py                          list the tools
    python api_call.py status
    python api_call.py set_settings '{"values": {"stroke_mm": 210}}'
    python api_call.py --follow                 press Continue whenever asked and print the log until the
                                                calibration ends (for the simulator; on the rig a person must
                                                place the target before each Continue)
    python api_call.py --port 8771 runs         another app: step_app.py serves on 8771
"""
import json
import sys
import time
import urllib.request

BASE = "http://127.0.0.1:8770"


def call(name, args=None):
    req = urllib.request.Request(f"{BASE}/tools/{name}", data=json.dumps(args or {}).encode(), method="POST")
    with urllib.request.urlopen(req, timeout=120) as r:
        return json.loads(r.read())


def follow():
    since = 0
    while True:
        for e in call("log", {"since": since})["result"]:
            print(e["t"], e["kind"], ":", e["text"][:160], flush=True)
            since = e["i"] + 1
        c = call("status")["result"]["calibration"]
        if c is None:
            return
        if c["waiting_for_continue"]:
            call("continue")
        time.sleep(1.0)


if __name__ == "__main__":
    a = sys.argv[1:]
    if len(a) >= 2 and a[0] == "--port":
        BASE = f"http://127.0.0.1:{int(a[1])}"
        a = a[2:]
    if not a:
        with urllib.request.urlopen(f"{BASE}/tools", timeout=10) as r:
            for t in json.loads(r.read())["tools"]:
                print(f"{t['name']}: {t['description']}\n    params: {t['params'] or '-'}")
    elif a[0] == "--follow":
        follow()
    else:
        print(json.dumps(call(a[0], json.loads(a[1]) if len(a) > 1 else {}), indent=1))
