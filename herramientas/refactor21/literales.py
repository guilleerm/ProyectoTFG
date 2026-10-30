import re,sys
from collections import Counter
def lits(path):
    raw=open(path).read(); out=[]; i=0; n=len(raw)
    while i<n:
        if raw.startswith('//',i):
            j=raw.find('\n',i); i=n if j<0 else j; continue
        if raw.startswith('/*',i):
            j=raw.find('*/',i+2); i=n if j<0 else j+2; continue
        if raw[i]=='"' or (raw[i]=="'" ):
            q=raw[i]; j=i+1
            while j<n and raw[j]!=q: j+=2 if raw[j]=='\\' else 1
            if q=='"': out.append(raw[i:j+1])
            i=j+1; continue
        i+=1
    return out
a=Counter(); b=Counter()
for p in sys.argv[1].split(','): a.update(lits(p))
for p in sys.argv[2].split(','): b.update(lits(p))
print('literales antes',sum(a.values()),'despues',sum(b.values()))
print('solo antes:',[(k,v) for k,v in (a-b).items()][:20])
print('solo despues:',[(k,v) for k,v in (b-a).items()][:40])
