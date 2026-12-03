"""Serve a local, self-contained 3D player for the Python city simulation."""
import argparse
import functools
import gzip
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
import secrets
import threading
from urllib.parse import parse_qs, urlencode, urlsplit
import webbrowser

from city_recording import CLOSURES, PLAYER_SCENARIOS, WEATHER, check_closure, check_weather, record_trip

ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/city.css": ("city.css", "text/css; charset=utf-8"),
    "/player.js": ("player.js", "text/javascript; charset=utf-8"),
    "/engine.js": ("engine.js", "text/javascript; charset=utf-8"),
    "/atlas.js": ("atlas.js", "text/javascript; charset=utf-8"),
    "/scenery.js": ("scenery.js", "text/javascript; charset=utf-8"),
    "/motion.js": ("motion.js", "text/javascript; charset=utf-8"),
}


def parse_seed(text):
    seed = int(text)
    if abs(seed) > 2**53 - 1:
        raise ValueError("Seed must fit in a JavaScript safe integer.")
    return seed


@functools.lru_cache(maxsize=4)
def trip_payload(seed, scenario, weather="clear", closure="detour"):
    trip = record_trip(seed, scenario, weather, closure=closure)
    text = json.dumps(trip, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    return gzip.compress(text.encode("utf-8"), compresslevel=4, mtime=0)


class CityRequest(BaseHTTPRequestHandler):
    def reply(self, code, data, content_type, compressed=False):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-cache")
        self.send_header("X-Content-Type-Options", "nosniff")
        if self.path.startswith("/api/trip"):
            self.send_header("Vary", "Accept-Encoding")
        if compressed:
            self.send_header("Content-Encoding", "gzip")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            # A second map choice can cancel the first fetch.
            pass

    def do_GET(self):
        url = urlsplit(self.path)
        if url.path in ASSETS:
            name, mime = ASSETS[url.path]
            self.reply(200, files("city3d").joinpath(name).read_bytes(), mime)
            return
        if url.path != "/api/trip":
            self.reply(404, b"Not found", "text/plain")
            return
        try:
            query = parse_qs(url.query, max_num_fields=8, keep_blank_values=True)
            seed_text = query.get("seed", [""])[0]
            seed = parse_seed(seed_text) if seed_text else secrets.randbelow(1_000_000)
            scenario = query.get("scenario", ["real"])[0] or "real"
            weather = query.get("weather", ["clear"])[0]
            closure = query.get("closure", ["detour"])[0]
            check_weather(scenario, weather)
            check_closure(scenario, closure)
        except (ValueError, IndexError):
            self.reply(400, b'{"error":"Invalid seed, scenario or weather."}', "application/json")
            return
        payload = trip_payload(seed, scenario, weather, closure)
        encoded = any(part.strip().lower() == "gzip" for part in
                      self.headers.get("Accept-Encoding", "").split(","))
        self.reply(200, payload if encoded else gzip.decompress(payload),
                   "application/json; charset=utf-8", compressed=encoded)

    def log_message(self, fmt, *args):
        if args and isinstance(args[0], str) and args[0].startswith("GET "):
            return
        super().log_message(fmt, *args)


def serve(seed, scenario="real", *, port=0, open_browser=True, view=None, rate=1,
          weather="clear", closure="detour"):
    check_weather(scenario, weather)
    check_closure(scenario, closure)
    options = {"seed": seed, "scenario": scenario, "view": view or ("overview" if scenario == "real" else "chase"), "rate": rate}
    if scenario in ("visibility", "real"):
        options["weather"] = weather
    if scenario == "real":
        options["closure"] = closure
    query = urlencode(options)
    try:
        server = ThreadingHTTPServer(("127.0.0.1", port), CityRequest)
    except OSError as error:
        raise SystemExit(f"Could not start the local city player: {error}") from error
    with server:
        url = f"http://127.0.0.1:{server.server_port}/?{query}"
        print(f"Քաղաքի 3D տեսքը՝ {url}", flush=True)
        print("Տերմինալում Ctrl+C սեղմելով՝ կփակես տեղական սերվերը։", flush=True)
        if open_browser:
            threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description="View the simulated city in a local 3D browser window.")
    parser.add_argument("--seed", type=parse_seed, help="City number to replay")
    parser.add_argument("--scenario", choices=PLAYER_SCENARIOS, default="real")
    parser.add_argument("--weather", choices=WEATHER, default="clear",
                        help="Visibility for the real map or the paired crossing experiment")
    parser.add_argument("--closure", choices=CLOSURES, default="detour",
                        help="Real-map incident: detour, isolate the destination, or leave the roads open")
    parser.add_argument("--view", choices=("chase", "overview"))
    parser.add_argument("--verify", action="store_true", help="Run the bundled simulation tests and exit")
    parser.add_argument("--headless", action="store_true", help="Simulate one trip and print its measured result")
    parser.add_argument("--rate", choices=(1, 2, 4), type=int, default=1)
    parser.add_argument("--port", type=int, default=0, help="Local port; zero chooses a free port")
    parser.add_argument("--no-browser", action="store_true", help="Print the URL without opening it")
    args = parser.parse_args(argv)
    try:
        check_weather(args.scenario, args.weather)
        check_closure(args.scenario, args.closure)
    except ValueError as error:
        parser.error(str(error))
    if not 0 <= args.port <= 65535:
        parser.error("port must be between 0 and 65535")
    seed = args.seed if args.seed is not None else secrets.randbelow(1_000_000)
    if args.verify:
        from verify_city import run_tests
        return run_tests()
    if args.headless:
        from verify_city import print_trip
        return print_trip(seed, args.scenario, args.weather, args.closure)
    return serve(seed, args.scenario, port=args.port, open_browser=not args.no_browser,
                 view=args.view, rate=args.rate, weather=args.weather, closure=args.closure)


if __name__ == "__main__":
    raise SystemExit(main())
