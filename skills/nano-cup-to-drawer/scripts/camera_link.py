"""Serve the existing TidySort frame API for one session, with no motor access."""
import contextlib
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
from inspect_scene import probe, read, ac

PAUSE = """set -eu
rm -f /tmp/nano_paused_onboard_tricam /tmp/nano_paused_dora_stream
if pgrep -f "[o]nboard_tricamera_server.py" >/dev/null 2>&1; then
  touch /tmp/nano_paused_onboard_tricam
  pkill -TERM -f "[o]nboard_tricamera_server.py" >/dev/null 2>&1 || true
fi
if [ -d "$HOME/dora-stream" ] && [ -f "$HOME/dora-stream/stream.pid" ]; then
  cd "$HOME/dora-stream"
  pid=$(cat stream.pid)
  case "$pid" in ''|*[!0-9]*) ;; *)
    if [ "$pid" -gt 1 ] && [ -d "/proc/$pid" ]; then
      touch /tmp/nano_paused_dora_stream
      kill -TERM "$pid" || true
    fi
  esac
fi
devs=""
for sn in 2609056 2609068 2609078 2609080; do
  p="/dev/v4l/by-id/usb-JoyandAI_JYU2C-2083_JYU2C-2083-${sn}-video-index0"
  if [ -e "$p" ]; then
    dev=$(readlink -f "$p")
    devs="$devs $dev"
    pkill -TERM -f "ffmpeg.*$dev" >/dev/null 2>&1 || true
  fi
done
for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15; do
  busy_any=0
  for d in $devs; do
    if fuser "$d" >/dev/null 2>&1; then busy_any=1; break; fi
  done
  if [ "$busy_any" -eq 0 ]; then break; fi
  sleep 0.1
done
"""
RESUME = """set -e
if [ -f /tmp/nano_paused_onboard_tricam ]; then
  rm -f /tmp/nano_paused_onboard_tricam
  if [ -f /home/HwHiAiUser/onboard_tricamera_server.py ]; then
    nohup /home/HwHiAiUser/.conda/envs/gosim/bin/python -u /home/HwHiAiUser/onboard_tricamera_server.py --port 8890 >/tmp/onboard_tricam.log 2>&1 </dev/null &
    echo "onboard_tricamera_server:8890"
    exit 0
  fi
fi
if [ -f /tmp/nano_paused_dora_stream ] && [ -d "$HOME/dora-stream" ] && [ -r "$HOME/dora-stream/start.sh" ]; then
  rm -f /tmp/nano_paused_dora_stream
  cd ~/dora-stream && bash start.sh && sleep 2
  echo "dora-stream:8890"
  exit 0
fi
echo "no-preview-daemon"
"""


@contextlib.contextmanager
def cameras(cl):
    info=json.loads(read(cl,probe.COMMAND))
    any_busy=False
    for sn in ('2609056','2609068','2609078','2609080'):
        k=probe.WRIST.replace('2609080',sn)
        vdev=info['video_links'].get(k)
        if vdev and info['cameras'].get(vdev,{}).get('busy'):
            any_busy=True
            break
    paused=False
    if any_busy:
        read(cl,PAUSE)
        paused=True
    try:
        if paused:
            time.sleep(0.25)
        yield
    finally:
        if paused:
            print('preview restored',read(cl,RESUME).decode().strip(),flush=True)


def capture(cl,slot,sn,cache,stop,channels,seconds):
    cmd=probe.CAMERA.replace('2609080',sn).split('exec timeout')[0]
    cmd+=f'exec timeout {seconds} ffmpeg -nostdin -loglevel error -f v4l2 -input_format mjpeg -video_size 640x480 -i "$dev" -c:v copy -f mjpeg pipe:1'
    _,out,err=cl.exec_command(cmd,timeout=6)
    channels.append(out.channel)
    buffer=bytearray()
    seq=0
    while not stop.is_set():
        data=out.channel.recv(65536)
        if not data:
            if not stop.is_set():
                print('stream ended',slot,err.read().decode(errors='replace')[-180:],flush=True)
            return
        buffer.extend(data)
        while True:
            end=buffer.find(b'\xff\xd9')
            if end<0: break
            start=buffer.find(b'\xff\xd8')
            if 0<=start<end:
                seq+=1
                cache[slot]=(time.monotonic(),seq,bytes(buffer[start:end+2]))
            del buffer[:end+2]
        if len(buffer)>2000000:
            raise ValueError('invalid MJPEG')


@contextlib.contextmanager
def preview(seconds=35):
    url=urlsplit(ac.mcl.cam_preview_base())
    if (url.hostname,url.port)!=('127.0.0.1',18765) or not url.path.strip('/'):
        raise RuntimeError('expected the local camera route')
    paths={url.path+'/frame/'+str(k):k for k in (6,14)}
    cache={}
    stop=threading.Event()
    channels=[]
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args): pass
        def do_GET(self):
            frame=cache.get(paths.get(self.path))
            if not frame or time.monotonic()-frame[0]>.45:
                self.send_error(503)
                return
            _,seq,jpeg=frame
            self.send_response(200)
            self.send_header('Content-Type','image/jpeg')
            self.send_header('Content-Length',str(len(jpeg)))
            self.send_header('X-Frame',str(seq))
            self.end_headers()
            self.wfile.write(jpeg)
    with ThreadingHTTPServer(('127.0.0.1',18765),Handler) as server, probe.pinned_connection() as cl, cameras(cl):
        workers=[threading.Thread(target=capture,args=(cl,k,s,cache,stop,channels,seconds),daemon=True)
                 for k,s in [(6,'2609078'),(14,'2609080')]]
        threading.Thread(target=server.serve_forever,daemon=True).start()
        try:
            for w in workers:w.start()
            deadline=time.monotonic()+7
            while time.monotonic()<deadline:
                if len(cache)==2 and all(f[1]>8 and time.monotonic()-f[0]<.45 for f in cache.values()):break
                time.sleep(.05)
            else:raise RuntimeError('missing stream, active slots '+str(list(cache)))
            yield
        finally:
            stop.set()
            server.shutdown()
            for ch in channels:ch.close()
            for w in workers:w.join(1)
            time.sleep(.5)
