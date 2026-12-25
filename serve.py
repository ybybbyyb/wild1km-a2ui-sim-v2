from http.server import SimpleHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
import sys,os,webbrowser,urllib.request
os.chdir(Path(__file__).resolve().parent/'dist')
class Handler(SimpleHTTPRequestHandler):
 def end_headers(self):
  self.send_header('Cache-Control','no-store')
  self.send_header('X-Kosmo','A2UI-Solid-1124')
  super().end_headers()
 def list_directory(self,path):
  return self.send_error(404)
 def log_message(self,*args):pass
for port in range(5294,5304):
 url=f'http://127.0.0.1:{port}/?scene=indoor_kosmo1124&visual=solid&walk=1'
 try:
  server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
  break
 except OSError:
  try:
   with urllib.request.urlopen(url,timeout=.6)as response:
    if response.headers.get('X-Kosmo')=='A2UI-Solid-1124':
     if '--open' in sys.argv:webbrowser.open(url)
     sys.exit()
  except OSError:pass
else:raise RuntimeError('没有可用端口')
print(url,flush=True)
if '--open' in sys.argv:webbrowser.open(url)
try:server.serve_forever()
except KeyboardInterrupt:server.server_close()
