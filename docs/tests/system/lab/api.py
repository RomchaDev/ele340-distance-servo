import sys, json, urllib.request
def api(n, port=8773, **kw):
    req = urllib.request.Request(f"http://127.0.0.1:{port}/tools/{n}", data=json.dumps(kw).encode(), headers={"Content-Type": "application/json"})
    return json.load(urllib.request.urlopen(req, timeout=60))
if __name__ == "__main__":
    port = int(sys.argv[1]); name = sys.argv[2]
    kw = {k: json.loads(v) for k, v in (a.split("=", 1) for a in sys.argv[3:])}
    print(json.dumps(api(name, port, **kw), indent=1)[:3000])
