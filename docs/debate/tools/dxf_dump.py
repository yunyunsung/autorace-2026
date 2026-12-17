import sys, collections
p=sys.argv[1]
raw=open(p,'rb').read().decode('utf-8','replace').replace('\r','').split('\n')
pairs=[(raw[i].strip(),raw[i+1]) for i in range(0,len(raw)-1,2)]
ents=[];cur=None;sec=None
for c,v in pairs:
    if c=='0':
        if cur: ents.append(cur)
        cur={'type':v.strip(),'d':collections.defaultdict(list)}
    elif cur is not None:
        cur['d'][c].append(v)
if cur: ents.append(cur)
# track sections/blocks
out=[]
inblk=None
for e in ents:
    t=e['type'];d=e['d']
    if t=='BLOCK': inblk=d.get('2',['?'])[0]
    if t=='ENDBLK': inblk=None
    if t=='INSERT': print('INSERT',d.get('2'),d.get('10'),d.get('20'),d.get('41'),d.get('42'),d.get('50'))
    if t in('TEXT','MTEXT'):
        print('TXT',inblk,d.get('8',[''])[0],round(float(d['10'][0])),round(float(d['20'][0])),d.get('1',[''])[0][:60])
