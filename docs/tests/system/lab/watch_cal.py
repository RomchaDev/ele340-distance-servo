import time
from api import api
last = None; t0 = time.time()
while time.time() - t0 < 3600:
    try:
        c = api("cal_state", 8773)["result"]
    except Exception as e:
        print(time.strftime("%H:%M:%S"), "ERR", e, flush=True); time.sleep(5); continue
    k = (c["running"], c["waiting_for_continue"], c["instruction"][:60])
    if k != last:
        print(time.strftime("%H:%M:%S"), c["running"], c["waiting_for_continue"], c["points"], c["instruction"].replace("\n", " ")[:160], flush=True)
        last = k
    if not c["running"]:
        print("DONE", c.get("fit"), flush=True); break
    time.sleep(3)
