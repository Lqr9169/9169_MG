import json, struct, numpy as np
CT={5120:np.int8,5121:np.uint8,5122:np.int16,5123:np.uint16,5125:np.uint32,5126:np.float32}
NC={'SCALAR':1,'VEC2':2,'VEC3':3,'VEC4':4,'MAT4':16}
class Glb:
    def __init__(s,path):
        b=open(path,'rb').read()
        L=struct.unpack('<I',b[12:16])[0]; s.j=json.loads(b[20:20+L])
        o=20+L; BL=struct.unpack('<I',b[o:o+4])[0]; s.bin=b[o+8:o+8+BL]
        s.parent={}
        for i,n in enumerate(s.j['nodes']):
            for c in n.get('children',[]): s.parent[c]=i
    def local(s,i):
        n=s.j['nodes'][i]
        if 'matrix' in n: return np.array(n['matrix']).reshape(4,4).T
        M=np.eye(4)
        if 'scale' in n: M=np.diag(list(n['scale'])+[1])@M
        if 'rotation' in n:
            x,y,z,w=n['rotation']
            R=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
            T=np.eye(4);T[:3,:3]=R;M=T@M
        if 'translation' in n: T=np.eye(4);T[:3,3]=n['translation'];M=T@M
        return M
    def world(s,i):
        M=s.local(i)
        while i in s.parent: i=s.parent[i]; M=s.local(i)@M
        return M
    def acc(s,a):
        A=s.j['accessors'][a]; bv=s.j['bufferViews'][A['bufferView']]
        n=NC[A['type']]; dt=CT[A['componentType']]
        off=bv.get('byteOffset',0)+A.get('byteOffset',0)
        stride=bv.get('byteStride',0); isz=np.dtype(dt).itemsize*n
        if stride and stride!=isz:
            raw=np.frombuffer(s.bin,np.uint8,count=stride*A['count'],offset=off).reshape(-1,stride)[:,:isz].copy()
            return raw.view(dt).reshape(-1,n)
        return np.frombuffer(s.bin,dt,count=A['count']*n,offset=off).reshape(-1,n)
    def meshnodes(s,root):
        out=[];st=[root]
        while st:
            i=st.pop(); n=s.j['nodes'][i]
            if 'mesh' in n: out.append(i)
            st+=n.get('children',[])
        return out
    def points(s,root,step=1):
        P=[]
        for i in s.meshnodes(root):
            W=s.world(i)
            for p in s.j['meshes'][s.j['nodes'][i]['mesh']]['primitives']:
                v=s.acc(p['attributes']['POSITION'])[::step]
                P.append(v@W[:3,:3].T+W[:3,3])
        return np.vstack(P) if P else np.zeros((0,3))
    def bbox(s,root):
        P=s.points(root)
        return P.min(0),P.max(0)
    def find(s,name):
        return [i for i,n in enumerate(s.j['nodes']) if n.get('name','').startswith(name)]
    def write(s,path,groups,celula=0.0):
        """groups: list of (node_index, 4x4 matrix applied on top of node world transform). Writes flattened scene."""
        j=s.j; newj={'asset':{'version':'2.0','generator':'9169 glbtool'},'scene':0,'scenes':[{'nodes':[]}],
             'nodes':[],'meshes':[],'accessors':[],'bufferViews':[],'buffers':[],'materials':[]}
        binout=bytearray(); amap={}; mmap={}; matmap={}
        def addacc(a):
            if a in amap: return amap[a]
            A=dict(j['accessors'][a]); data=s.acc(a)
            raw=np.ascontiguousarray(data).tobytes()
            while len(binout)%4: binout.append(0)
            newj['bufferViews'].append({'buffer':0,'byteOffset':len(binout),'byteLength':len(raw)})
            binout.extend(raw)
            A['bufferView']=len(newj['bufferViews'])-1; A.pop('byteOffset',None); A.pop('sparse',None)
            newj['accessors'].append(A); amap[a]=len(newj['accessors'])-1; return amap[a]
        def addmat(m):
            if m not in matmap:
                newj['materials'].append(j['materials'][m]); matmap[m]=len(newj['materials'])-1
            return matmap[m]
        def addarr(data,tipo,target):
            data=np.ascontiguousarray(data); raw=data.tobytes()
            while len(binout)%4: binout.append(0)
            newj['bufferViews'].append({'buffer':0,'byteOffset':len(binout),'byteLength':len(raw),'target':target})
            binout.extend(raw)
            A={'bufferView':len(newj['bufferViews'])-1,'componentType':{np.dtype(np.float32):5126,np.dtype(np.uint16):5123,np.dtype(np.uint32):5125}[data.dtype],
               'count':int(data.shape[0]) if tipo!='SCALAR' else int(data.size),'type':tipo}
            if tipo=='VEC3': A['min']=data.min(0).tolist(); A['max']=data.max(0).tolist()
            newj['accessors'].append(A); return len(newj['accessors'])-1
        def simplificar(p):
            v=s.acc(p['attributes']['POSITION']).astype(np.float64)
            nrm=s.acc(p['attributes']['NORMAL']).astype(np.float64) if 'NORMAL' in p['attributes'] else np.zeros_like(v)
            idx=s.acc(p['indices']).reshape(-1,3).astype(np.int64) if 'indices' in p else np.arange(len(v)).reshape(-1,3)
            chave=np.hstack([np.floor(v/celula),np.round(nrm*3)]).astype(np.int64)
            _,novo,inv=np.unique(chave,axis=0,return_index=True,return_inverse=True); inv=inv.reshape(-1)
            k=inv.max()+1
            pos=np.zeros((k,3)); np.add.at(pos,inv,v); cnt=np.bincount(inv,minlength=k)[:,None]; pos/=cnt
            nn=np.zeros((k,3)); np.add.at(nn,inv,nrm); nn/=np.maximum(np.linalg.norm(nn,axis=1,keepdims=True),1e-9)
            t=inv[idx]; t=t[(t[:,0]!=t[:,1])&(t[:,1]!=t[:,2])&(t[:,0]!=t[:,2])]
            if len(t)==0: return None
            t=np.unique(t,axis=0)
            usados=np.unique(t); m2=-np.ones(k,np.int64); m2[usados]=np.arange(len(usados)); t=m2[t]
            pos=pos[usados].astype(np.float32); nn=nn[usados].astype(np.float32)
            it=np.uint16 if len(pos)<65535 else np.uint32
            return {'attributes':{'POSITION':addarr(pos,'VEC3',34962),'NORMAL':addarr(nn,'VEC3',34962)},'indices':addarr(t.astype(it).reshape(-1),'SCALAR',34963)}
        def addmesh(m):
            if m in mmap: return mmap[m]
            M=j['meshes'][m]; prims=[]
            for p in M['primitives']:
                if celula>0 and p.get('mode',4)==4:
                    q=simplificar(p)
                    if q is None: continue
                    if 'material' in p: q['material']=addmat(p['material'])
                    prims.append(q); continue
                q={'attributes':{k:addacc(v) for k,v in p['attributes'].items() if k in('POSITION','NORMAL')}}
                if 'indices' in p: q['indices']=addacc(p['indices'])
                if 'material' in p: q['material']=addmat(p['material'])
                if 'mode' in p: q['mode']=p['mode']
                prims.append(q)
            if not prims: mmap[m]=None; return None
            newj['meshes'].append({'name':M.get('name',''),'primitives':prims}); mmap[m]=len(newj['meshes'])-1; return mmap[m]
        for root,X in groups:
            for i in s.meshnodes(root):
                W=X@s.world(i); me=addmesh(j['nodes'][i]['mesh'])
                if me is None: continue
                newj['nodes'].append({'name':j['nodes'][i].get('name',''),'mesh':me,'matrix':list(W.T.flatten())})
                newj['scenes'][0]['nodes'].append(len(newj['nodes'])-1)
        if not newj['materials']: del newj['materials']
        while len(binout)%4: binout.append(0)
        newj['buffers']=[{'byteLength':len(binout)}]
        js=json.dumps(newj,separators=(',',':')).encode()
        while len(js)%4: js+=b' '
        tot=12+8+len(js)+8+len(binout)
        with open(path,'wb') as f:
            f.write(struct.pack('<4sII',b'glTF',2,tot)); f.write(struct.pack('<I4s',len(js),b'JSON')); f.write(js)
            f.write(struct.pack('<I4s',len(binout),b'BIN\x00')); f.write(binout)
