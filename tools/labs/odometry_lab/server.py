#!/usr/bin/env python3
"""Isolated SCROBOT Odometry Lab web control and CSV export."""
from __future__ import annotations

import argparse
import os
import sys
import webbrowser
from http.server import ThreadingHTTPServer

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from odometry_lab.backend.runtime import Lab, OUT
from odometry_lab.http_api import Handler


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port",type=int,default=8767)
    parser.add_argument("--ros-domain-id",type=int,default=78)
    parser.add_argument("--no-browser",action="store_true")
    parser.add_argument("--attach",action="store_true")
    args=parser.parse_args()
    if not 0<=args.ros_domain_id<=232:
        parser.error("--ros-domain-id outside 0..232")
    # Distinct from Mobility Lab domain 77 and physical robot domain.
    os.environ["ROS_DOMAIN_ID"]=str(args.ros_domain_id)
    os.environ.setdefault("GZ_PARTITION",f"scrobot_odom_{os.getuid()}_{args.ros_domain_id}")
    lab=Lab(attach=args.attach)
    httpd=None
    try:
        # If binding fails, the Lab still owns its GUI/ROS handles and must close.
        httpd=ThreadingHTTPServer(("127.0.0.1",args.port),Handler)
        httpd.lab=lab
        url=f"http://127.0.0.1:{args.port}"
        print("Odometry Lab:",url)
        print("ROS_DOMAIN_ID=",os.environ["ROS_DOMAIN_ID"])
        print("Recordings:",OUT)
        if not args.no_browser:
            try:
                webbrowser.open_new_tab(url)
            except Exception as exc:
                print("Browser auto-open failed:",exc,file=sys.stderr,flush=True)
        httpd.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        if httpd is not None:
            httpd.server_close()
        lab.close()


if __name__=="__main__":
    main()
