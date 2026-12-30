"""After completion: python3 docs/phase14/flight/archive.py cohort14. Local logs stay private."""
import csv,datetime,hashlib,json,sys,zipfile
from campaign import base,root,verify
def digest(b):return hashlib.sha256(b).hexdigest()
def main():
    plans=verify()
    rows=[]
    for rid in sys.argv[1:]:
        folder=root/'.run_logs'/rid
        for line in (folder/'attempts.jsonl').read_text().splitlines():
            item=json.loads(line)
            rows.append((folder,item))
    assert [r['name'] for f,r in rows if r['attempt']==1]==[c['name'] for c in plans]
    assert len({digest((f/'fixture/scripts/retrace/check.py').read_bytes()) for f,r in rows})==1
    with zipfile.ZipFile(base/'traces.zip','w',compression=zipfile.ZIP_DEFLATED) as archive:
        for folder,row in rows:
            key=row['name']
            d=(folder if row['attempt']==1 else folder/'retry')/key
            if row['passed'] is None:
                row['error_tail']=d.with_suffix('.log').read_text(errors='replace').replace(str(root),'PROJECT').replace(str(root.home()),'~')[-500:]
                continue
            row['hashes']={}
            for filename in ('driver.log','commands.csv','motion.csv','result.json'):
                b=(d/filename).read_bytes()
                if filename=='driver.log':
                    row['original_driver_sha256']=digest(b)
                    b=b.replace(str(root.home()).encode(),b'~')
                archive.writestr(key+'/'+filename,b)
                row['hashes'][filename]=digest(b)
    raw=[r for _,r in rows]
    checksum=digest((rows[0][0]/'fixture/scripts/retrace/check.py').read_bytes())
    (base/'results.json').write_text(json.dumps(dict(checker=checksum,attempts=raw),indent=2)+'\n')
    with (base/'results.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames='name kind attempt started finished speed offset walls delay start pause passed gap contacts exit_code detail'.split(),extrasaction='ignore',lineterminator='\n')
        w.writeheader()
        w.writerows(raw)
if __name__=='__main__':main()
