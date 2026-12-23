import csv, queue, threading, json, subprocess, datetime, hashlib
from pathlib import Path


def revision(d):
    def git(*args):
        return subprocess.check_output(['git','-C',str(d),*args],text=True,
                                       stderr=subprocess.DEVNULL).strip()
    try:
        return dict(branch=git('branch','--show-current'),commit=git('rev-parse','HEAD'),
                    changes=git('status','--short'))
    except (OSError,subprocess.CalledProcessError):
        return 'unknown'


class Log:
    def __init__(self,c,T,offline=False):
        stamp=datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
        self.dir=Path(c['root']).expanduser()/c['site']/c['shape']/c['condition']/(
            f"{c['mode']}_{c['trial']:03}_{stamp}")
        self.dir.mkdir(parents=True,exist_ok=False)
        files=Path(__file__).parent
        meta=dict(cfg=c,T=T,git={d:revision(Path(d).expanduser()) for d in c['repos']},
                  code={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in files.glob('*.py')})
        (self.dir/'meta.json').write_text(json.dumps(meta,indent=2))
        self.q=queue.Queue(0 if offline else 8192)
        self.err=None
        self.thread=threading.Thread(target=self.run)
        self.thread.start()

    def put(self,key,row):
        if self.err:
            raise self.err
        self.q.put_nowait((key,row))

    def run(self):
        files,writers={},{}
        try:
            while True:
                item=self.q.get()
                if item is None:
                    break
                key,row=item
                if key not in files:
                    files[key]=(self.dir/(key+'.csv')).open('x',newline='')
                    writers[key]=csv.DictWriter(files[key],fieldnames=list(row))
                    writers[key].writeheader()
                writers[key].writerow(row)
        except Exception as exc:
            self.err=exc
        finally:
            for f in files.values():
                try:
                    f.close()
                except Exception as exc:
                    self.err=exc

    def close(self,reason):
        while self.thread.is_alive():
            try:
                self.q.put(None,timeout=.2)
                break
            except queue.Full:
                continue
        self.thread.join()
        (self.dir/'status.json').write_text(json.dumps(dict(
            reason=reason,log_error=str(self.err or ''),complete=reason=='complete' and not self.err)))
        if self.err:
            raise self.err
