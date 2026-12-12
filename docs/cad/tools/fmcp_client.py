"""Minimal streamable-HTTP MCP client for Fusion's local MCP server (127.0.0.1:27182), for chats where the Fusion
connector is not attached. Set PYTHONIOENCODING=utf-8.
  python fmcp_client.py tools
  python fmcp_client.py exec <script.py> [ro]   script = fmcp_prelude.py + your code defining run(_context)
  python fmcp_client.py save | close | open <fileId (urn:adsk.wipprod:dm.lineage:...)>
  python fmcp_client.py call <tool> <json-args-file>
"""
import json, sys, os, tempfile, urllib.request

URL = "http://127.0.0.1:27182/mcp"
SESS_FILE = os.path.join(tempfile.gettempdir(), "fmcp_session.txt")


def post(body, sid=None, timeout=300):
    data = json.dumps(body).encode()
    req = urllib.request.Request(URL, data=data, method="POST")
    req.add_header("Content-Type", "application/json")
    req.add_header("Accept", "application/json, text/event-stream")
    if sid:
        req.add_header("Mcp-Session-Id", sid)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        new_sid = r.headers.get("Mcp-Session-Id") or sid
        ctype = r.headers.get("Content-Type", "")
        raw = r.read().decode("utf-8", "replace")
    if not raw.strip():
        return None, new_sid
    if "text/event-stream" in ctype:
        msgs = []
        for line in raw.splitlines():
            if line.startswith("data:"):
                try:
                    msgs.append(json.loads(line[5:].strip()))
                except Exception:
                    pass
        for m in msgs:
            if "id" in m and m.get("id") == body.get("id"):
                return m, new_sid
        return (msgs[-1] if msgs else None), new_sid
    return json.loads(raw), new_sid


def session():
    if os.path.exists(SESS_FILE):
        sid = open(SESS_FILE).read().strip()
        try:
            res, _ = post({"jsonrpc": "2.0", "id": 0, "method": "ping"}, sid, timeout=10)
            if res and "error" not in res:
                return sid
        except Exception:
            pass
    res, sid = post({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {
        "protocolVersion": "2025-03-26", "capabilities": {},
        "clientInfo": {"name": "cli-client", "version": "1.0"}}})
    post({"jsonrpc": "2.0", "method": "notifications/initialized"}, sid)
    if sid:
        open(SESS_FILE, "w").write(sid)
    return sid


def main():
    sid = session()
    cmd = sys.argv[1]
    if cmd == "tools":
        res, _ = post({"jsonrpc": "2.0", "id": 2, "method": "tools/list"}, sid)
        for t in res["result"]["tools"]:
            print("==", t["name"])
            print(t.get("description", "")[:600])
            print(json.dumps(t.get("inputSchema", {}))[:800])
        return
    if cmd == "call":
        args = json.load(open(sys.argv[3], encoding="utf-8"))
        name = sys.argv[2]
    elif cmd == "exec":
        name = "fusion_mcp_execute"
        args = {"featureType": "script", "object": {"script": open(sys.argv[2], encoding="utf-8").read()}}
        if len(sys.argv) > 3 and sys.argv[3] == "ro":
            args["object"]["readOnly"] = True
    elif cmd == "shot":
        import base64
        name = "fusion_mcp_read"
        args = {"queryType": "screenshot", "direction": sys.argv[3] if len(sys.argv) > 3 else "current",
                "width": 1400, "height": 1000, "transparentBackground": False}
        res, _ = post({"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": name, "arguments": args}}, sid, timeout=300)
        for c in res.get("result", {}).get("content", []):
            if c.get("type") == "image":
                open(sys.argv[2], "wb").write(base64.b64decode(c["data"])); print("saved", sys.argv[2])
            elif c.get("type") == "text":
                t = c["text"]
                try:
                    j = json.loads(t)
                    d = j.get("imageData") or j.get("data") or j.get("image")
                    if d:
                        open(sys.argv[2], "wb").write(base64.b64decode(d.split(",")[-1])); print("saved", sys.argv[2]); continue
                    print(list(j.keys()), str(j)[:300])
                except Exception:
                    print(t[:300])
        if "error" in res: print(res["error"])
        return
    elif cmd == "save":
        name = "fusion_mcp_execute"
        args = {"featureType": "document", "object": {"operation": "save"}}
    elif cmd == "open":
        name = "fusion_mcp_execute"
        args = {"featureType": "document", "object": {"operation": "open", "fileId": sys.argv[2]}}
    elif cmd == "close":
        name = "fusion_mcp_execute"
        args = {"featureType": "document", "object": {"operation": "close"}}
    else:
        raise SystemExit("unknown cmd")
    res, _ = post({"jsonrpc": "2.0", "id": 3, "method": "tools/call",
                   "params": {"name": name, "arguments": args}}, sid, timeout=600)
    if res is None:
        print("(no response)")
        return
    if "error" in res:
        print("ERROR", json.dumps(res["error"]))
        return
    for c in res["result"].get("content", []):
        if c.get("type") == "text":
            t = c["text"]
            try:
                j = json.loads(t)
                if isinstance(j, dict) and "message" in j and len(j) <= 3:
                    print(j["message"])
                    print("success:", j.get("success"), j.get("error", ""))
                    continue
            except Exception:
                pass
            print(t)
        else:
            print("[", c.get("type"), "]")
    if res["result"].get("isError"):
        print("(isError)")


if __name__ == "__main__":
    main()
