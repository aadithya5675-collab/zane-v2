"""Live view of the STM32 controller for checking the transmitter and the gyro (2026-12-17). Read-only: sends nothing,
so it never moves the rover. Don't run it together with stm_bridge (both open the UART).

  python3 stm_monitor.py [/dev/ttyAMA0]   then open http://<pi>:8090/
Shows: mode (from CH6), receiver ok, CH1-CH6 in us, ESC and servo outputs, STM32 yaw in degrees, flags.
"""
import json
import os
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'packages', 'zane_drive'))
from zane_drive import stm_link  # noqa: E402

state = {'status': None, 'ch': None, 'lines': 0, 'bad': 0}


def reader(port):
    import serial
    s = serial.Serial(port, 115200, timeout=0.2)
    while True:
        line = s.readline()
        if not line:
            continue
        msg = stm_link.parse(line)
        if msg is None:
            state['bad'] += line.startswith(b'#')
            continue
        state['lines'] += 1
        kind, d = msg
        if kind == 'M':
            state['status'] = d
        elif kind == 'R':
            state['ch'] = d['ch']


PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>STM32 live</title><style>
body{font-family:sans-serif;background:#111;color:#eee;margin:16px}td{padding:4px 10px}
.bar{background:#333;width:300px;height:14px;position:relative}.fill{background:#3a8;height:14px;position:absolute}
.mid{position:absolute;left:150px;top:0;width:1px;height:14px;background:#888}
#mode{font-size:40px;font-weight:bold}</style></head><body>
<div id="mode">-</div><div id="info"></div><h3>Receiver</h3><table id="ch"></table><h3>Outputs</h3><table id="out"></table>
<script>
const names=['CH1 steer','CH2 throttle','CH3 lift','CH4 (unused)','CH5 tilt','CH6 mode'];
function bar(us){if(!us)return '<i>lost</i>';const x=Math.max(0,Math.min(300,(us-1000)*0.3));
 return '<div class="bar"><div class="mid"></div><div class="fill" style="left:0;width:'+x+'px"></div></div>';}
function tick(){fetch('/s').then(r=>r.json()).then(s=>{const st=s.status;
 const m=st?({O:'OFF',A:'AUTO',M:'MANUAL'})[st.mode]:'no data';
 document.getElementById('mode').textContent=m;document.getElementById('mode').style.color=
  ({OFF:'#e55',AUTO:'#5ae',MANUAL:'#ec4'})[m]||'#888';
 document.getElementById('info').textContent=st?('receiver '+(st.rx?'OK':'LOST')+' | pi failsafe '+st.failsafe+
  ' | yaw '+(st.yaw*57.2958).toFixed(1)+' deg | gyro calibrated '+st.calibrated+' | i2c error '+st.i2c_error+
  ' | lines '+s.lines+', bad '+s.bad):'';
 document.getElementById('ch').innerHTML=(s.ch||[0,0,0,0,0,0]).map((v,i)=>'<tr><td>'+names[i]+'</td><td>'+(v||'-')+
  '</td><td>'+bar(v)+'</td></tr>').join('');
 document.getElementById('out').innerHTML=st?['right ESC','left ESC','tilt','lift'].map((n,i)=>{const v=[st.right_us,
  st.left_us,st.tilt_us,st.lift_us][i];return '<tr><td>'+n+'</td><td>'+(v||'released')+'</td></tr>'}).join(''):'';
});}
setInterval(tick,200);tick();</script></body></html>"""


class H(BaseHTTPRequestHandler):
    def do_GET(self):
        body = json.dumps(state).encode() if self.path.startswith('/s') else PAGE.encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json' if self.path.startswith('/s') else 'text/html; charset=utf-8')
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):
        pass


if __name__ == '__main__':
    threading.Thread(target=reader, args=(sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyAMA0',), daemon=True).start()
    print('STM32 live view on http://0.0.0.0:8090/', flush=True)
    ThreadingHTTPServer(('0.0.0.0', 8090), H).serve_forever()
