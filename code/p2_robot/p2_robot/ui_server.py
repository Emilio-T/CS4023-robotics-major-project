# Serve the web UI and turn its button clicks into tour_manager runs.
import json
import os
import signal
import subprocess
import sys
import threading
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

from ament_index_python.packages import get_package_prefix

proc = None   # The tour_manager process that is running (or last ran)
log = []      # Its output lines
tour_manager = None  # The installed executable, the same one `ros2 run` would start
lock = threading.Lock()
 
def is_running():
    return proc is not None and proc.poll() is None
 
def read_output(p):
    for line in p.stdout:
        log.append(line.rstrip())
 
class Handler(SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, code, data=None):
        body = json.dumps(data or {}).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path != '/status':
            return super().do_GET()

        running = is_running()
        code = None if running or proc is None else proc.returncode
        self.reply(200, {
            'running': running,
            'code': code,
            'log': log[-25:]
        })

    def do_POST(self):
        global proc

        if self.headers.get('Content-Type') != 'application/json':
            return self.reply(415)

        body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))

        with lock:
            if self.path == '/cancel':
                if is_running():
                    proc.send_signal(signal.SIGINT)
                return self.reply(200)

            if self.path not in ('/start', '/summon'):
                return self.reply(404)

            if is_running():
                return self.reply(409, {'error': 'already running'})

            cmd = [tour_manager]

            if self.path == '/summon':
                try:
                    x = float(body['x'])
                    y = float(body['y'])
                except (KeyError, TypeError, ValueError):
                    return self.reply(400, {
                        'error': 'Valid X and Y coordinates required'
                    })

                cmd += ['--send', '--x', str(x), '--y', str(y)]

            else:
                if body.get('send'):
                    cmd.append('--send')

                if body.get('tour'):
                    cmd.append('--tour')
                else:
                    cmd += ['--', body.get('stop', '')]

            log.clear()
            proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                env=dict(os.environ, PYTHONUNBUFFERED='1')
            )
            threading.Thread(
                target=read_output,
                args=(proc,),
                daemon=True
            ).start()

        self.reply(200)


def main():
    global tour_manager
    # Fails right here, with a clear error, if the workspace was not sourced.
    tour_manager = os.path.join(get_package_prefix('p2_robot'), 'lib', 'p2_robot', 'tour_manager')
    print(f'ui_server will run: {tour_manager}')
    directory = sys.argv[1]
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 8000
    server = ThreadingHTTPServer(('127.0.0.1', port), partial(Handler, directory=directory))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if is_running():  # shutting down must never leave the robot driving
            proc.send_signal(signal.SIGINT)
            proc.wait()
 
if __name__ == '__main__':
    main()
