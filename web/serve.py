"""Preview the web flasher locally: python web/serve.py, then open http://localhost:8000.

Builds the same site the GitHub Pages workflow publishes into a temporary folder and serves it.
localhost counts as a secure origin, so Web Serial and flashing work as they do on the live page.
"""
import functools
import http.server
import pathlib
import shutil
import subprocess
import sys
import tempfile

root = pathlib.Path(__file__).resolve().parent.parent
site = pathlib.Path(tempfile.mkdtemp(prefix="chiplesslrs-site-"))

for f in (root / "web").iterdir():
    if f.is_file() and f.name != "serve.py":
        shutil.copy(f, site)
for f in ("release/ChiplessLRS-full.bin", "release/ChiplessLRS-app.bin", "assets/logo.webp"):
    shutil.copy(root / f, site)

try:
    version = "local-" + subprocess.run(
        ["git", "-C", str(root), "log", "-1", "--format=%h", "--", "release"],
        capture_output=True, text=True, check=True).stdout.strip()
except (OSError, subprocess.CalledProcessError):
    version = "local"
for m in site.glob("manifest-*.json"):
    m.write_text(m.read_text().replace("__VERSION__", version))

port = int(sys.argv[1]) if len(sys.argv) > 1 else 8000
handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=str(site))
print(f"Serving {site} at http://localhost:{port}  (Ctrl+C to stop)")
http.server.ThreadingHTTPServer(("localhost", port), handler).serve_forever()
