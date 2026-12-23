import json
import unittest

from tools.labs.shared.http_responses import send_body, send_json


class FakeHandler:
    def __init__(self, write_error=None):
        self.status = None
        self.headers = []
        self.ended = False
        self.close_connection = False
        self.write_error = write_error
        self.wfile = self

    def send_response(self, status):
        self.status = status

    def send_header(self, key, value):
        self.headers.append((key, value))

    def end_headers(self):
        self.ended = True

    def write(self, body):
        if self.write_error:
            raise self.write_error
        self.body = body


class HttpResponseTests(unittest.TestCase):
    def test_json_response_sets_common_headers_and_utf8_body(self):
        handler = FakeHandler()
        send_json(handler, {"status": "ready", "label": "Mission Lab"}, status=202)
        self.assertEqual(handler.status, 202)
        self.assertTrue(handler.ended)
        self.assertEqual(json.loads(handler.body), {
            "status": "ready", "label": "Mission Lab",
        })
        headers = dict(handler.headers)
        self.assertEqual(headers["Content-Type"], "application/json; charset=utf-8")
        self.assertEqual(headers["Content-Length"], str(len(handler.body)))
        self.assertEqual(headers["Cache-Control"], "no-store")
        self.assertEqual(headers["X-Content-Type-Options"], "nosniff")

    def test_json_response_supports_caller_selected_content_type(self):
        handler = FakeHandler()
        send_json(
            handler, {"ok": True}, content_type="application/json",
        )
        self.assertEqual(
            dict(handler.headers)["Content-Type"], "application/json",
        )
        self.assertEqual(json.loads(handler.body), {"ok": True})

    def test_extra_security_headers_and_strict_json_are_supported(self):
        handler = FakeHandler()
        send_json(
            handler, {"ok": True}, headers={
                "Referrer-Policy": "same-origin",
                "X-Frame-Options": "SAMEORIGIN",
            }, allow_nan=False,
        )
        headers = dict(handler.headers)
        self.assertEqual(headers["Referrer-Policy"], "same-origin")
        self.assertEqual(headers["X-Frame-Options"], "SAMEORIGIN")
        with self.assertRaises(ValueError):
            send_json(FakeHandler(), {"value": float("nan")}, allow_nan=False)

    def test_binary_and_html_responses_keep_their_content_type(self):
        handler = FakeHandler()
        send_body(
            handler, b"<html>ok</html>", content_type="text/html; charset=utf-8",
        )
        self.assertEqual(handler.body, b"<html>ok</html>")
        self.assertEqual(dict(handler.headers)["Content-Type"], "text/html; charset=utf-8")

    def test_client_disconnect_closes_only_the_http_connection(self):
        handler = FakeHandler(write_error=BrokenPipeError())
        send_json(handler, {"ok": True})
        self.assertTrue(handler.close_connection)

    def test_non_bytes_body_is_rejected(self):
        with self.assertRaises(TypeError):
            send_body(FakeHandler(), "not encoded")


if __name__ == "__main__":
    unittest.main()
