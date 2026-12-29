#!/usr/bin/env python3
"""Standalone SCROBOT Mission Lab web server and runtime owner."""
from __future__ import annotations
import argparse
from http.server import ThreadingHTTPServer
from pathlib import Path
import sys
import webbrowser
ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path: sys.path.insert(0, str(ROOT))
from tools.labs.mission_lab.backend.runtime import MissionRuntime
from tools.labs.mission_lab.http_api import Handler
from tools.labs.shared.processes import install_sigterm_handler

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8775)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    install_sigterm_handler()
    if not 1024 <= args.port <= 65535: parser.error("port must be between 1024 and 65535")
    runtime = MissionRuntime()
    Handler.runtime = runtime
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    url = f"http://127.0.0.1:{args.port}"
    print("SCROBOT Mission Lab:", url, flush=True)
    print("Simulation starts only when Start Simulation is pressed.", flush=True)
    if not args.no_browser: webbrowser.open_new_tab(url)
    try: server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt: pass
    finally:
        server.server_close()
        runtime.close()

if __name__ == "__main__": main()
