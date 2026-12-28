"""HTTP transport regressions for the active ODOMETRY backend."""
import io
import json
from pathlib import Path
import sys
import threading
from http.server import ThreadingHTTPServer
from types import SimpleNamespace
import unittest
from urllib.request import Request, urlopen

ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT/"tools/labs"))
sys.path.insert(0,str(ROOT/"tools/labs/odometry_lab"))

from backend.http_api import Handler, MAX_JSON_BODY_BYTES, RequestTooLargeError


class ActiveServerWiringTests(unittest.TestCase):
    def test_documented_server_uses_the_tested_backend_handler(self):
        source=(ROOT/"tools/labs/odometry_lab/server.py").read_text()
        self.assertIn("from odometry_lab.backend.http_api import Handler",source)
        self.assertNotIn("from odometry_lab.http_api import Handler",source)


class RequestBodyTests(unittest.TestCase):
    def test_json_body_larger_than_old_100kb_limit_is_accepted(self):
        payload=json.dumps({"value":"x"*120_000}).encode("utf-8")
        handler=object.__new__(Handler)
        handler.headers={"Content-Length":str(len(payload))}
        handler.rfile=io.BytesIO(payload)
        body=handler.body()
        self.assertEqual(len(body["value"]),120_000)

    def test_json_body_over_global_limit_is_rejected_without_reading_it(self):
        handler=object.__new__(Handler)
        handler.headers={"Content-Length":str(MAX_JSON_BODY_BYTES+1)}
        handler.close_connection=False
        with self.assertRaises(RequestTooLargeError):
            handler.body()
        self.assertTrue(handler.close_connection)

    def test_non_object_json_body_is_rejected(self):
        payload=b"[]"
        handler=object.__new__(Handler)
        handler.headers={"Content-Length":str(len(payload))}
        handler.rfile=io.BytesIO(payload)
        with self.assertRaisesRegex(ValueError,"JSON object"):
            handler.body()

    def test_nonlocal_host_header_is_rejected(self):
        lab=SimpleNamespace()
        server=ThreadingHTTPServer(("127.0.0.1",0),Handler)
        server.lab=lab
        thread=threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        try:
            request=Request(
                f"http://127.0.0.1:{server.server_port}/api/status",
                headers={"Host":"attacker.example"},
            )
            with self.assertRaises(Exception) as raised:
                urlopen(request,timeout=5)
            self.assertEqual(getattr(raised.exception,"code",None),403)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=5)

    def test_non_json_post_is_rejected_before_dispatch(self):
        lab=SimpleNamespace()
        server=ThreadingHTTPServer(("127.0.0.1",0),Handler)
        server.lab=lab
        thread=threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        try:
            request=Request(
                f"http://127.0.0.1:{server.server_port}/api/pipeline/batch/remove",
                data=b"config_id=one",
                headers={"Content-Type":"application/x-www-form-urlencoded"},
                method="POST",
            )
            with self.assertRaises(Exception) as raised:
                urlopen(request,timeout=5)
            self.assertEqual(getattr(raised.exception,"code",None),415)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=5)

    def test_control_endpoint_rejects_unexpected_json_fields(self):
        calls=[]
        lab=SimpleNamespace(run=lambda: calls.append("run"))
        server=ThreadingHTTPServer(("127.0.0.1",0),Handler)
        server.lab=lab
        thread=threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        try:
            payload=json.dumps({"unexpected":True}).encode("utf-8")
            request=Request(
                f"http://127.0.0.1:{server.server_port}/api/run",
                data=payload,
                headers={"Content-Type":"application/json"},
                method="POST",
            )
            with self.assertRaises(Exception) as raised:
                urlopen(request,timeout=5)
            self.assertEqual(getattr(raised.exception,"code",None),400)
            self.assertEqual(calls,[])
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=5)

    def test_targeted_remove_endpoint_accepts_only_configuration_id(self):
        calls=[]
        lab=SimpleNamespace(
            remove_pipeline_configuration=lambda config_id: (
                calls.append(config_id) or {"removed_id":config_id}
            )
        )
        server=ThreadingHTTPServer(("127.0.0.1",0),Handler)
        server.lab=lab
        thread=threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        try:
            payload=json.dumps({"config_id":"configuration-17"}).encode("utf-8")
            request=Request(
                f"http://127.0.0.1:{server.server_port}/api/pipeline/batch/remove",
                data=payload,
                headers={"Content-Type":"application/json"},
                method="POST",
            )
            with urlopen(request,timeout=5) as response:
                result=json.loads(response.read().decode("utf-8"))
                self.assertEqual(response.status,200)
            self.assertEqual(calls,["configuration-17"])
            self.assertEqual(result,{"removed_id":"configuration-17"})
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=5)


if __name__=="__main__":
    unittest.main()
