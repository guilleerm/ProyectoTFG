import re,sys,json
src=open(sys.argv[1],encoding='utf-8',errors='replace').read()
# strip comments/strings preserving newlines and length
out=[];i=0;n=len(src)
while i<n:
    c=src[i]
    if src.startswith('//',i):
        j=src.find('\n',i); j=n if j<0 else j; out.append(' '*(j-i)); i=j
    elif src.startswith('/*',i):
        j=src.find('*/',i+2); j=n if j<0 else j+2; out.append(re.sub(r'[^\n]',' ',src[i:j])); i=j
    elif c in '"\'':
        j=i+1
        while j<n and src[j]!=c:
            j+= 2 if src[j]=='\\' else 1
        out.append(c+' '*(j-i-1)+c); i=j+1
    else: out.append(c); i+=1
s=''.join(out)
lines=s.split('\n')
def lineno(pos): return s.count('\n',0,pos)+1
# top-level scan
depth=0;items=[];start=0;i=0
pre_lines=set(k for k,l in enumerate(lines,1) if l.lstrip().startswith('#'))
stmt_start=0
while i<n:
    c=s[i]
    if c=='{':
        if depth==0:
            head=s[stmt_start:i]
            # remove preprocessor lines from head
            hl=[l for l in head.split('\n') if not l.lstrip().startswith('#')]
            head=' '.join(hl).strip()
            # find matching brace
            d=0;j=i
            while j<n:
                if s[j]=='{': d+=1
                elif s[j]=='}':
                    d-=1
                    if d==0: break
                j+=1
            end=j
            kind='func' if re.search(r'\)\s*(const)?\s*$',head) and not re.match(r'(static\s+)?(const\s+)?(struct|enum|class|union)\b',head) and '=' not in head.split('(')[0] else 'block'
            if re.match(r'extern\s+"C"\s*$',head): kind='externC'
            items.append(dict(kind=kind,head=head[-200:],l0=lineno(stmt_start+len(s[stmt_start:i])-len(s[stmt_start:i].lstrip())),lb=lineno(i),l1=lineno(end)))
            if kind=='externC':
                i+=1; stmt_start=i; continue
            i=end+1
            # skip to ; if block initializer/struct def
            k=i
            while k<n and s[k] in ' \t\n': k+=1
            if kind!='func' and k<n and s[k]!=';' :
                # struct X {..} var;  -> include till ;
                m=s.find(';',k); items[-1]['tail']=s[k:m].strip()[:80]; i=m+1
            elif kind!='func': i=k+1
            stmt_start=i; continue
    elif c=='}' :
        i+=1; stmt_start=i; continue  # closing extern C
    elif c==';' and depth==0:
        st=s[stmt_start:i]
        hl=[l for l in st.split('\n') if not l.lstrip().startswith('#')]
        st=' '.join(hl).strip()
        if st: items.append(dict(kind='stmt',head=st[:300],l0=lineno(i),l1=lineno(i)))
        i+=1; stmt_start=i; continue
    elif c=='\n':
        pass
    i+=1
json.dump(dict(items=items),open(sys.argv[2],'w'),ensure_ascii=False,indent=0)
print(len(items),sum(1 for x in items if x['kind']=='func'))
