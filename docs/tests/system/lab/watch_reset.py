"""FT5 last case: log every change of link, state and active errors for 90 s while the control node's reset is held."""
import time
from api import api
t0, last = time.time(), None
while time.time() - t0 < 600:
    try:
        s = api("status", 8773)["result"]; l = s["live"] or {}
        e = [x["name"] for x in api("errors", 8773)["result"]["entries"] if x["active"]]
        k = (s.get("connected"), l.get("state_name"), tuple(e))
    except Exception as ex:  # noqa: BLE001
        k = ("ERR", str(ex)[:60])
    if k != last:
        print(time.strftime("%H:%M:%S"), k, flush=True); last = k
    time.sleep(0.2)
