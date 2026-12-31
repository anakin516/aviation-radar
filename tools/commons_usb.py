"""Optional Wikimedia Commons thumbnail helper, for an already running radar.
Run with PlatformIO Python, e.g. python tools/commons_usb.py COM5. Stop with Ctrl+C.
"""
import re, serial, struct, sys, time, zlib
from urllib import request, error
from urllib.parse import urlsplit

class NoRedirect(request.HTTPRedirectHandler):
    def redirect_request(self,*args):
        return None

opener=request.build_opener(NoRedirect())
allowed_at=0

def fetch(url):
    global allowed_at
    u=urlsplit(url)
    if u.scheme!='https' or len(url)>900 or time.monotonic()<allowed_at:
        return b''
    if u.netloc=='commons.wikimedia.org' and u.path=='/w/api.php' and u.query.startswith('action=query&format=json&formatversion=2&generator=categorymembers&gcmtitle=Category:'):
        expected='application/json'
    elif u.netloc in ('thumb.wikimedia.org','upload.wikimedia.org') and u.path.startswith('/wikipedia/commons/thumb/'):
        expected='image/jpeg'
    else:
        return b''
    allowed_at=time.monotonic()+6.5
    req=request.Request(url,headers={'User-Agent':'AviationRadar/0.5.1 USB'})
    try:
        with opener.open(req,timeout=8) as r:
            if r.status!=200 or r.headers.get_content_type()!=expected:
                return b''
            data=r.read(49153)
            if len(data)<=49152:
                return data
    except error.HTTPError as e:
        print('Commons HTTP',e.code,flush=True)
        if e.code in (429,503):
            retry=e.headers.get('Retry-After','')
            allowed_at=time.monotonic()+max(300,int(retry) if retry.isdecimal() else 300)
    except OSError as e:
        print('Commons error',e,flush=True)
    return b''

class Bridge:
    data=b''
    def handle(self,port,line):
        match=re.fullmatch(r'\[WM-USB\] ([0-9a-f]{8}) (https://[!-~]+)',line)
        if match:
            port.write(struct.pack('<I',int(match[1],16)))
            self.data=fetch(match[2])
            print('Commons USB bytes',len(self.data),flush=True)
            port.write(struct.pack('<II',len(self.data),zlib.crc32(self.data)))
            return True
        match=re.fullmatch(r'\[WM-READ\] (\d{1,5})',line)
        if match:
            pos=int(match[1]);port.write(self.data[pos:pos+128]);return True
        return False

if __name__=='__main__':
    bridge=Bridge()
    port=serial.Serial(None,115200,timeout=.25)
    port.dtr=False;port.rts=False;port.port=sys.argv[1] if len(sys.argv)>1 else 'COM5'
    port.open()
    print('Ready on',port.port,'- open a flight detail. Ctrl+C to quit.',flush=True)
    try:
        while True:
            line=port.readline().decode('utf8','replace').strip()
            if not bridge.handle(port,line) and line.startswith('[PHOTO]'):
                print(line,flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        port.close()
