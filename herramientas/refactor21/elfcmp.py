import sys,collections
def load(p):
    d=collections.defaultdict(list)
    for l in open(p):
        n,s=l.rstrip('\n').rsplit('\t',1); d[n].append(int(s,16))
    return d
a,b=load(sys.argv[1]),load(sys.argv[2])
only_a=[k for k in a if k not in b]; only_b=[k for k in b if k not in a]
diff=[(k,a[k],b[k]) for k in a if k in b and sorted(a[k])!=sorted(b[k])]
print('simbolos',sum(len(v) for v in a.values()),sum(len(v) for v in b.values()),'| solo antes',len(only_a),'| solo despues',len(only_b),'| tamano distinto',len(diff))
for x in only_a[:15]: print('  -',x,a[x])
for x in only_b[:25]: print('  +',x,b[x])
for x in sorted(diff,key=lambda t:-abs(sum(t[2])-sum(t[1])))[:25]: print('  ~',x[0],x[1],'->',x[2])
