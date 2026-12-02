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
from .importers import import_record, strict_json
from .mcap_import import import_mcap, MAX_MCAP_BYTES
from .timing import local_choices,local_report,database_choices,database_report
from .joint_timing import choices as joint_time_choices, db_choices as joint_db_choices, JointComparisons
from .joint_sources import JointSources
from .joint_load import JointLoad,load_choices
from ..recorded import SavedRecords
from ..remote_isaac.client import RemoteExperiments,analysis as remote_analysis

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

def handler(store,live=None,db_context=None,experiments=None):
    experiments=experiments or RemoteExperiments(store,store.path.parent/'remote_isaac.json',live.config if live else None)
    joint_sources=JointSources(store,db_context,live.config if live else None)
    joint_comparisons=JointComparisons(store,live.config if live else None)
    joint_load=JointLoad(store,live)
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
                if path=='/api/archive/status':
                    runs=SavedRecords(store).runs()
                    return self.send(200,dict(runs=len(runs),mcap_files=sum(r['files'] for r in runs),joint_samples=sum(r['joint_samples'] for r in runs),
                                             captured_at=max((r['captured_at'] for r in runs if r['captured_at']),default=None),live=False))
                if path=='/api/remote/status':
                    full=parse_qs(urlparse(self.path).query).get('records',['1'])[0]!='0'
                    return self.send(200,experiments.snapshot(full))
                if path=='/api/joint-time/sources':return self.send(200,joint_sources.public())
                if path=='/api/joint-load/runs':
                    source=parse_qs(urlparse(self.path).query).get('source',['local'])[0]
                    if source not in ('local','database'):raise ValueError('지원하지 않는 원본입니다.')
                    return self.send(200,{'choices':load_choices(store,(db_context or {}).get('url','') if source=='database' else None,live.config if live else None)})
                if path=='/api/joint-time/runs':
                    source=parse_qs(urlparse(self.path).query).get('source',['local'])[0]
                    if source not in ('local','database'):raise ValueError('지원하지 않는 원본입니다.')
                    return self.send(200,{'choices':joint_db_choices(store,(db_context or {}).get('url','')) if source=='database' else joint_time_choices(store)})
                if path.startswith('/api/timing/'):
                    query=parse_qs(urlparse(self.path).query);source=query.get('source',['local'])[0]
                    if source not in ('local','database'):raise ValueError('지원하지 않는 기록 원본입니다.')
                    url=(db_context or {}).get('url','')
                    if path=='/api/timing/runs':
                        choices=database_choices(url) if source=='database' else local_choices(store)
                        return self.send(200,{'choices':choices})
                    if path=='/api/timing/report':
                        item_id=query.get('id',[''])[0]
                        return self.send(200,database_report(url,item_id) if source=='database' else local_report(store,item_id))
                    raise ValueError('시간 분석 경로가 없습니다.')
                if path=='/api/live':
                    slot=parse_qs(urlparse(self.path).query).get('slot',[None])[0]
                    return self.send(200,live.snapshot(slot) if live else {'available':False,'detail':'중앙 시스템 모니터의 액추에이터 분석 탭에서 ROS2를 연결하세요.'})
                if path=='/api/items':return self.send(200,store.list())
                if path.startswith('/api/items/'):
                    item=store.get(path.rsplit('/',1)[-1]);return self.send(200,item)
                names={'/':'index.html','/index.html':'index.html','/analysis.js':'analysis.js','/style.css':'style.css','/timing.js':'timing.js','/timing_graphs.js':'timing_graphs.js','/joint_timing.js':'joint_timing.js','/joint_load.js':'joint_load.js','/remote_experiments.js':'remote_experiments.js'}
                name=names.get(path)
                if name is None:return self.send(404,{'error':'페이지를 찾을 수 없습니다.'})
                mime={'.html':'text/html; charset=utf-8','.js':'text/javascript; charset=utf-8','.css':'text/css; charset=utf-8'}
                return self.send(200,(STATIC/name).read_bytes(),mime[Path(name).suffix])
            except KeyError as e:self.send(404,{'error':str(e)})
            except (ValueError,TypeError) as e:self.send(400,{'error':str(e)})
            except Exception:self.send(500,{'error':'기록을 읽지 못했습니다. DB 접속 또는 저장된 기록을 확인하세요.'})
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
                if path=='/api/remote/config':return self.send(200,experiments.configure(payload))
                if path=='/api/remote/start':return self.send(202,experiments.start(payload))
                if path=='/api/remote/cancel':return self.send(202,experiments.cancel())
                if path=='/api/remote/compare':return self.send(200,remote_analysis(store,payload))
                if path=='/api/joint-time/source-config':return self.send(200,joint_sources.configure(payload))
                if path=='/api/joint-time/load':
                    joint_sources.collection_config=live.config if live else joint_sources.collection_config
                    return self.send(202,joint_sources.start(payload.get('run_id','')))
                if path=='/api/joint-time/compare':
                    joint_comparisons.config=live.config if live else None
                    return self.send(200,joint_comparisons.compare(payload))
                if path=='/api/joint-time/trace':return self.send(200,joint_comparisons.trace(payload))
                if path=='/api/joint-load/analyze':return self.send(200,joint_load.analyze(payload))
                if path=='/api/joint-load/trace':return self.send(200,joint_load.trace(payload))
                if path=='/api/timing/compare':
                    ids=payload.get('ids');source=payload.get('source','local')
                    if source not in ('local','database') or not isinstance(ids,list) or not 1<=len(ids)<=5 or any(not isinstance(i,str) for i in ids):
                        raise ValueError('같은 원본에서 시뮬레이션을 1~5개 선택하세요.')
                    url=(db_context or {}).get('url','')
                    reports=[dict((database_report(url,i) if source=='database' else local_report(store,i)),selection_id=i) for i in dict.fromkeys(ids)]
                    return self.send(200,{'reports':reports})
                if path=='/api/import':return self.send(201,store.put('imported',import_record(payload)))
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
