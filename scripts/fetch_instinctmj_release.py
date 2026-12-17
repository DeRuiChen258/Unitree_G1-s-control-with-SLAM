"""Fetch the matching public checkpoint/data linked by the official InstinctMJ README."""
import hashlib
from html.parser import HTMLParser
import json
from pathlib import Path
import re
import urllib.parse
import urllib.request

ROOT=Path(__file__).resolve().parents[1]
FOLDER='1B2AP5MEC5hDF7w5ws9oIiRKStL_gRxhE'


class DownloadForm(HTMLParser):
    def __init__(self):
        super().__init__();self.action=None;self.fields={}
    def handle_starttag(self,tag,attrs):
        a=dict(attrs)
        if tag=='form' and a.get('id')=='download-form':self.action=a.get('action')
        if tag=='input' and a.get('type')=='hidden' and a.get('name'):self.fields[a['name']]=a.get('value','')


def main():
    base=ROOT/'.deps/instinctmj_release';base.mkdir(exist_ok=True);rows=[]
    def visit(folder,target):
        target.mkdir(parents=True,exist_ok=True)
        text=urllib.request.urlopen('https://drive.google.com/drive/folders/'+folder,timeout=30).read().decode()
        match=re.search(r"window\['_DRIVE_ivd'\] = '([^']+)'",text)
        if not match:raise ValueError('Public folder listing unavailable: '+folder)
        text=re.sub(r'\\x([0-9a-fA-F]{2})',lambda m:chr(int(m[1],16)),match[1])
        items=json.loads(text.replace('\\/','/'))[0]
        for item in items:
            ident,name,mime=item[0],item[2],item[3]
            if '/' in name or name in ['.','..']:raise ValueError('Unsafe public filename')
            if mime=='application/vnd.google-apps.folder':visit(ident,target/name);continue
            path=target/name
            if not path.exists():
                url='https://drive.usercontent.google.com/download?'+urllib.parse.urlencode({'id':ident,'export':'download'})
                response=urllib.request.urlopen(url,timeout=45)
                if 'text/html' in response.headers.get('Content-Type',''):
                    form=DownloadForm();form.feed(response.read().decode());response.close()
                    if form.action!='https://drive.usercontent.google.com/download' or form.fields.get('id')!=ident:
                        raise ValueError('Unexpected public download confirmation')
                    response=urllib.request.urlopen(form.action+'?'+urllib.parse.urlencode(form.fields),timeout=45)
                if 'text/html' in response.headers.get('Content-Type',''):raise ValueError('Expected checkpoint bytes')
                partial=path.with_suffix(path.suffix+'.part')
                with response,partial.open('wb') as stream:
                    while data:=response.read(1048576):stream.write(data)
                partial.rename(path)
            if item[13] is not None and path.stat().st_size!=int(item[13]):raise ValueError('Public file size mismatch: '+name)
            rows.append({'path':str(path.relative_to(ROOT)),'google_drive_id':ident,'bytes':path.stat().st_size,
                'sha256':hashlib.sha256(path.read_bytes()).hexdigest()})
            print('VERIFIED',name,path.stat().st_size,flush=True)
    visit(FOLDER,base)
    (base/'download_manifest.json').write_text(json.dumps({'source':'https://github.com/project-instinct/InstinctMJ',
        'folder_id':FOLDER,'files':rows},indent=2)+'\n')


if __name__=='__main__':main()
