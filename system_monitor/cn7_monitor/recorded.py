"""Inventory of local actuator-analysis records; no main-monitor replay."""
from collections import defaultdict
import re

class SavedRecords:
    def __init__(self,store):self.store=store
    def runs(self):
        items=self.store.list();summaries={};children=defaultdict(list)
        for item in items:
            if item.get('kind')!='imported':continue
            if item.get('central_run_id'):summaries.setdefault(item['central_run_id'],item)
            elif item.get('source_run_id'):children[item['source_run_id']].append(item)
        result=[]
        for run in set(summaries)|set(children):
            summary=summaries.get(run,{});raw=children.get(run,[]);report=summary.get('timing_report',{});source=next((x.get('source_run') for x in raw if x.get('source_run')), {})
            name=summary.get('name',raw[0].get('name','보관 실행') if raw else '보관 실행')
            no=report.get('run_no',source.get('run_no'));match=re.search(r'실행\s+(\d+)',name)
            no=no if no is not None else int(match[1]) if match else None
            started=re.search(r'\d{4}-\d\d-\d\dT[^ ·]+',name)
            status=source.get('result');found=re.search(r' · (ok|aborted|fault)(?: · |$)',name)
            status=status or (found[1] if found else None)
            result.append(dict(id=run,run_no=no,name=name,result=status,partial=report.get('partial',not source.get('complete',False)),
                started_at=started[0] if started else None,captured_at=summary.get('captured_at') or summary.get('recordings_checked_at') or summary.get('created'),
                files=len(raw),joint_samples=sum(x.get('joint_sample_count',0) for x in raw),summary=summary,records=raw,report=report))
        return sorted(result,key=lambda r:(r['run_no'] is not None,r['run_no'] or 0,r['captured_at'] or ''),reverse=True)
    def run(self,run_id):
        return next(r for r in self.runs() if r['id']==run_id)
