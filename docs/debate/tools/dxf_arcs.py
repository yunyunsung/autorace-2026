import sys
raw=open(sys.argv[1],'rb').read().decode('utf-8','replace').replace('\r','').split('\n')
pairs=[(raw[i].strip(),raw[i+1].strip()) for i in range(0,len(raw)-1,2)]
cur=None;ents=[]
for c,v in pairs:
    if c=='0':
        if cur: ents.append(cur)
        cur={'t':v,'d':{}}
    elif cur is not None: cur['d'].setdefault(c,[]).append(v)
S=10000/334.0
for e in ents:
    if e['t']=='ARC' and e['d'].get('8',[''])[0]!='FD_Dimensions':
        d=e['d']; x=float(d['10'][0]);y=float(d['20'][0]);r=float(d['40'][0])
        print('ARC layer=%s c=(%.0f,%.0f) r=%.0f a=%s..%s'%(d['8'][0],x*S,y*S,r*S,d['50'][0][:6],d['51'][0][:6]))
