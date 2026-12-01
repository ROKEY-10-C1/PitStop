import argparse
from contextlib import closing
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import sqlite3
import tempfile
from urllib.parse import urlparse, unquote, parse_qs
import uuid
import webbrowser
from .catalogue import catalogue
from .domain import experiment, export_config, launch_guide, validate_pose, same_conditions
from .importers import import_record, strict_json
from .mcap_import import import_mcap, MAX_MCAP_BYTES

STATIC=Path(__file__).resolve().parent/'static'
MAX_BODY=12*1024*1024

class Store:
    def __init__(self,path):
        self.path=Path(path);self.path.parent.mkdir(parents=True,exist_ok=True)
        with closing(sqlite3.connect(self.path, isolation_level=None)) as con:
            con.execute('CREATE TABLE IF NOT EXISTS items (id TEXT PRIMARY KEY, kind TEXT NOT NULL, created TEXT NOT NULL, body TEXT NOT NULL)')
    def put(self,kind,body):
        item=dict(body,id=uuid.uuid4().hex,created=datetime.now(timezone.utc).isoformat(),kind=kind)
        with closing(sqlite3.connect(self.path,timeout=15,isolation_level=None)) as con:
            con.execute('INSERT INTO items VALUES (?,?,?,?)',(item['id'],kind,item['created'],json.dumps(item,ensure_ascii=False,allow_nan=False)))
        return item
    def get(self,item_id):
        with closing(sqlite3.connect(self.path)) as con:row=con.execute('SELECT body FROM items WHERE id=?',(item_id,)).fetchone()
        if row is None:raise KeyError('기록을 찾을 수 없습니다.')
        return json.loads(row[0])
    def list(self):
        with closing(sqlite3.connect(self.path)) as con:rows=con.execute('SELECT body FROM items ORDER BY created DESC').fetchall()
        result=[]
        for row in rows:
            item=json.loads(row[0]);item.pop('telemetry',None);item.pop('raw_result',None)
            result.append(item)
        return result
    def delete(self,item_id):
        with closing(sqlite3.connect(self.path,isolation_level=None)) as con:con.execute('DELETE FROM items WHERE id=?',(item_id,))

def handler(store,live=None):
    class Handler(BaseHTTPRequestHandler):
        server_version='CN7ActuatorLab/0.1'
        def log_message(self,fmt,*args):pass
        def send(self,status,data,content_type='application/json; charset=utf-8'):
            body=json.dumps(data,ensure_ascii=False,allow_nan=False).encode() if content_type.startswith('application/json') else data
            self.send_response(status)
            self.send_header('Content-Type',content_type);self.send_header('Content-Length',str(len(body)))
            self.send_header('X-Content-Type-Options','nosniff');self.send_header('Cache-Control','no-store')
            self.send_header('Content-Security-Policy',"default-src 'self'; style-src 'self' 'unsafe-inline'; script-src 'self'; img-src 'self' data:; connect-src 'self'; frame-ancestors 'none'; object-src 'none'")
            self.end_headers();self.wfile.write(body)
        def local(self):
            host=urlparse('//'+self.headers.get('Host','')).hostname
            origin=self.headers.get('Origin')
            return host in ('localhost','127.0.0.1','::1') and (not origin or urlparse(origin).netloc==self.headers.get('Host'))
        def do_GET(self):
            if not self.local():return self.send(403,{'error':'로컬 동일 출처 요청만 허용합니다.'})
            path=unquote(urlparse(self.path).path)
            try:
                if path=='/api/catalogue':return self.send(200,catalogue())
                if path=='/api/live':
                    slot=parse_qs(urlparse(self.path).query).get('slot',[None])[0]
                    return self.send(200,live.snapshot(slot) if live else {'available':False,'detail':'중앙 시스템 모니터의 액추에이터 분석 탭에서 ROS2를 연결하세요.'})
                if path=='/api/items':return self.send(200,store.list())
                if path.startswith('/api/items/'):
                    item=store.get(path.rsplit('/',1)[-1]);return self.send(200,item)
                names={'/':'index.html','/index.html':'index.html','/app.js':'app.js','/style.css':'style.css','/live.js':'live.js'}
                name=names.get(path)
                if name is None:return self.send(404,{'error':'페이지를 찾을 수 없습니다.'})
                mime={'.html':'text/html; charset=utf-8','.js':'text/javascript; charset=utf-8','.css':'text/css; charset=utf-8'}
                return self.send(200,(STATIC/name).read_bytes(),mime[Path(name).suffix])
            except KeyError as e:self.send(404,{'error':str(e)})
        def do_POST(self):
            if not self.local():return self.send(403,{'error':'로컬 동일 출처 요청만 허용합니다.'})
            try:
                if urlparse(self.path).path=='/api/import-mcap':
                    if self.headers.get('Content-Type','').split(';')[0]!='application/octet-stream':
                        return self.send(415,{'error':'MCAP 바이너리 파일이 필요합니다.'})
                    length=int(self.headers.get('Content-Length','0'))
                    if not 0<length<=MAX_MCAP_BYTES:
                        return self.send(413,{'error':'MCAP 파일은 128 MB 이하여야 합니다.'})
                    payload={k:v[0] for k,v in parse_qs(urlparse(self.path).query).items()}
                    with tempfile.SpooledTemporaryFile(max_size=4*1024*1024,mode='w+b') as source:
                        remaining=length
                        while remaining:
                            block=self.rfile.read(min(1024*1024,remaining))
                            if not block:raise ValueError('파일 전송이 중단되었습니다.')
                            source.write(block);remaining-=len(block)
                        source.seek(0)
                        record=import_mcap(source,payload,live.config if live else None)
                    return self.send(201,store.put('imported',record))
                if self.headers.get('Content-Type','').split(';')[0]!='application/json':return self.send(415,{'error':'JSON 요청이 필요합니다.'})
                length=int(self.headers.get('Content-Length','0'))
                if not 0<length<=MAX_BODY:return self.send(413,{'error':'파일은 12 MB 이하여야 합니다.'})
                payload=strict_json(self.rfile.read(length).decode('utf-8-sig'))
                if not isinstance(payload,dict):raise ValueError('객체 형식의 요청이 필요합니다.')
                path=urlparse(self.path).path
                if path=='/api/experiments':return self.send(201,store.put('experiment',experiment(payload)))
                if path=='/api/import':return self.send(201,store.put('imported',import_record(payload)))
                if path=='/api/export':return self.send(200,export_config(payload))
                if path=='/api/launch-guide':return self.send(200,launch_guide(payload))
                if path=='/api/pose':return self.send(200,validate_pose(payload))
                if path=='/api/compare':
                    a,b=store.get(payload.get('before')),store.get(payload.get('after'))
                    if a['kind']!='imported' or b['kind']!='imported':raise ValueError('실측 기록 두 개를 선택하세요.')
                    return self.send(200,dict(before=a,after=b,conditions=same_conditions(a,b)))
                if path=='/api/delete':store.delete(str(payload.get('id','')));return self.send(200,{'ok':True})
                return self.send(404,{'error':'지원하지 않는 요청입니다.'})
            except (ValueError,TypeError,UnicodeError,KeyError) as error:
                return self.send(400,{'error':str(error)})
            except Exception:
                return self.send(500,{'error':'기록을 처리하지 못했습니다. 파일 형식과 저장 경로를 확인하세요.'})
    return Handler

def main():
    parser=argparse.ArgumentParser(description='CN7 액추에이터 개발 실험실 · Python 표준 라이브러리만 사용')
    parser.add_argument('--port',type=int,default=8766)
    parser.add_argument('--data-dir',type=Path,default=None)
    parser.add_argument('--no-browser',action='store_true')
    args=parser.parse_args()
    if not 1<=args.port<=65535:parser.error('port는 1~65535입니다.')
    base=args.data_dir or Path(os.environ.get('CN7_LAB_DATA_DIR') or Path.home()/'.cn7-actuator-lab')
    store=Store(base/'lab.sqlite3')
    try:server=ThreadingHTTPServer(('127.0.0.1',args.port),handler(store))
    except OSError as e:parser.exit(1,f'포트를 열 수 없습니다. 다른 --port를 지정하세요. ({e})\n')
    url=f'http://127.0.0.1:{args.port}'
    print(f'CN7 Actuator Lab: {url}\nData: {base.resolve()}\n종료: Ctrl+C',flush=True)
    if not args.no_browser:webbrowser.open(url)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:server.server_close()
