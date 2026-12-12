# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
""""""
import json,math,struct,itertools as it,numpy as np
_D,_as,_n=np.float64,np.asarray,np.linalg
def _e(m):raise ValueError(m)
_ok=lambda x,n:type(x) is int and 0<=x<n
_Q0=[(1,0,0,0,0,-1,0,1,0),(-1,0,0,0,0,1,0,1,0),(1,0,0,0,1,0,0,0,1)]
_QA={tuple(g[i]*(j==p[i]) for i in range(3) for j in range(3)) for p in it.permutations(range(3)) for g in it.product((1,-1),repeat=3)}
_QS=[_as(q,_D).reshape(3,3) for q in _Q0+sorted(q for q in _QA-set(_Q0) if _n.det(_as(q,_D).reshape(3,3))>0)]
def parse(raw):
 """GLB 2.0 -> (json, ver, 节点父表, 拓扑序)；ver 1 = VRM 1.0（优先），0 = VRM 0.x。"""
 if len(raw)<20:_e("VRM 文件过短")
 mg,v,tl=struct.unpack_from("<4sII",raw);cl,ck=struct.unpack_from("<II",raw,12)
 if mg!=b"glTF" or v!=2 or not 20<=tl<=len(raw):_e("不是 glTF 2.0 二进制（GLB）文件")
 if ck!=0x4E4F534A or 20+cl>tl:_e("GLB 首块不是 JSON")
 js=json.loads(raw[20:20+cl].decode("utf-8"),parse_constant=lambda s:_e(f"JSON 含非法数值 {s}"))
 nd=js.get("nodes") if isinstance(js,dict) else 0
 if not isinstance(nd,list) or not nd or not all(isinstance(x,dict) for x in nd):_e("VRM 文件没有合法的节点表")
 N=len(nd);pa=[-1]*N
 for i,x in enumerate(nd):
  for c in x.get("children",[]):
   if not _ok(c,N) or pa[c]>=0 or c==i:_e("节点树非法（多父或成环）")
   pa[c]=i
 od=[i for i in range(N) if pa[i]<0]
 for i in od:od+=[c for c in nd[i].get("children",[])]
 if len(od)!=N:_e("节点树成环")
 ex=js.get("extensions") or {}
 if "VRMC_springBone" in ex:return js,1,pa,od
 if isinstance((ex.get("VRM") or {}).get("secondaryAnimation"),dict):return js,0,pa,od
 _e("VRM 文件不含 VRMC_springBone 或 VRM.secondaryAnimation 扩展")
def _lm(x):
 if "matrix" in x:m=_as(x["matrix"],_D).reshape(4,4).T
 else:
  q=_as(x.get("rotation",(0,0,0,1)),_D);l=_n.norm(q)
  if not l>1e-12:_e("节点旋转四元数为零")
  a,b,c,w=q/l;m=np.eye(4)
  m[:3,:3]=_as([[1-2*(b*b+c*c),2*(a*b-c*w),2*(a*c+b*w)],[2*(a*b+c*w),1-2*(a*a+c*c),2*(b*c-a*w)],[2*(a*c-b*w),2*(b*c+a*w),1-2*(a*a+b*b)]])*_as(x.get("scale",(1,1,1)),_D)
  m[:3,3]=x.get("translation",(0,0,0))
 if not np.isfinite(m).all():_e("节点矩阵含非有限数")
 return m
def align(G,A):
 """glTF 世界 -> 骨架局部刚体对齐 (Q, s)：24 个有符号置换优先，残差都 >= 1e-3 才回退 Kabsch。"""
 if len(G)<2:return _QS[0],1.0
 g,a=G-G.mean(0),A-A.mean(0);Dg,Da=(g*g).sum(),max((a*a).sum(),1e-30)
 if Dg<=1e-12:return _QS[0],1.0
 bt=None
 for Q in _QS:
  h=g@Q.T;s=(a*h).sum()/Dg;e=math.sqrt(((a-s*h)**2).sum()/Da)
  if s>1e-6 and (bt is None or e<bt[0]-1e-5):bt=e,Q,s
 if bt and bt[0]<1e-3:return bt[1],1.0 if abs(bt[2]-1)<1e-4 else bt[2]
 U,_,Vt=_n.svd(g.T@a);Q=Vt.T@np.diag((1,1,1 if _n.det(Vt.T@U.T)>=0 else -1))@U.T
 return Q,(a*(g@Q.T)).sum()/Dg
def load(raw,nm,par,hd,rm):
 """raw = .vrm 字节；nm/par = 骨名与父骨下标；hd = 静止骨头 (n,3)；rm = matrix_local（foreach_get 列主序扁平）。
 返回 cand [(骨, 组, 掩码)]、end（置 IS_END 的骨）、prims（ColliderPrim 元组）、sname、H、head、raw、warn 等。"""
 js,v,pa,od=parse(raw);nd=js["nodes"];N=len(nd);ex=js["extensions"];ix={s:i for i,s in enumerate(nm)};W=[None]*N;wn=[];rw=[]
 for i in od:L=_lm(nd[i]);W[i]=L if pa[i]<0 else W[pa[i]]@L
 bo=[ix.get(x.get("name")) if type(x.get("name")) is str else None for x in nd];mt=[i for i in range(N) if bo[i] is not None]
 hd=_as(hd,_D).reshape(-1,3);G=_as([W[i][:3,3] for i in mt],_D).reshape(-1,3);Q,si=align(G,hd[[bo[i] for i in mt]]);M=_as(rm,_D).reshape(-1,4,4).transpose(0,2,1)
 def cv(i,t,P,r,k):
  b=bo[i] if _ok(i,N) else None
  if b is None:return wn.append(f"碰撞体 {k} 的节点未匹配到骨骼，已跳过")
  A=W[i][:3,:3];sn=_n.norm(A,axis=0).mean();P=_as(P,_D)
  if not(np.isfinite(P).all() and isinstance(r,(int,float)) and math.isfinite(r) and r>0 and sn>1e-12):return wn.append(f"碰撞体 {k} 半径非正或坐标非法，已跳过")
  if t==2 and _n.norm(P[1]-P[0])<1e-6:P,t=P[:1],1
  Mi=_n.inv(M[b]);return t,b,[tuple(float(y) for y in (Mi@(*x,1))[:3]) for x in hd[b]+si*(P@A.T)@Q.T],r*sn*si
 C,SP,E,used,last={},[],set(),set(),set()
 if v:
  sb=ex["VRMC_springBone"];GL=sb.get("colliderGroups",[]);gk=lambda g:GL[g].get("colliders",[]);sp=sb.get("springs",[]);nd_=len(sp)
  for k,c in enumerate(sb.get("colliders",[])):
   sh=c.get("shape") or {};q=sh.get("sphere") or sh.get("capsule")
   if not isinstance(q,dict):wn.append(f"碰撞体 {k} 形状不受支持（扩展碰撞体等），已跳过");continue
   (x:=cv(c.get("node"),1+("sphere" not in sh),[q.get("offset",(0,0,0))]+[q.get("tail",(0,0,0))]*("sphere" not in sh),q.get("radius",0),k)) and C.__setitem__(k,x)
  for s in sp:
   j=[x.get("node") for x in s.get("joints",[])];sn=s.get("name","");ok=len(j)>=2 and all(_ok(x,N) for x in j) and len(set(j))==len(j) and all(pa[j[k]]==j[k-1] for k in range(1,len(j)))
   bb=[bo[x] for x in j] if ok else [None];e=bb[-1] is not None;bb=bb if e else bb[:-1]
   if not ok or None in bb or any(par[bb[k]]!=bb[k-1] for k in range(1,len(bb))) or used&set(bb) or par[bb[0]] in last:wn.append(f"弹簧「{sn}」不是连续父子链、缺骨、与已有弹簧重叠或首尾相接，已跳过");continue
   used|=set(bb);last.add(bb[-1]);e and E.add(bb[-1]);SP.append((bb,s.get("colliderGroups",[]),sn));rw.append({"name":sn,"joints":[{a:y for a,y in x.items() if a!="node"} for x in s["joints"]]})
  h=((ex.get("VRMC_vrm") or {}).get("humanoid") or {}).get("humanBones",{}).get("head",{}).get("node")
 else:
  sa=ex["VRM"]["secondaryAnimation"];GL=sa.get("colliderGroups",[]);gk=lambda g:[(g,k) for k in range(len(GL[g].get("colliders",[])))];BG=sa.get("boneGroups",[])
  for g,cg in enumerate(GL):
   for k,c in enumerate(cg.get("colliders",[])):o=c.get("offset") or {};(x:=cv(cg.get("node"),1,[(o.get("x",0),o.get("y",0),-o.get("z",0))],c.get("radius",0),f"{g}/{k}")) and C.__setitem__((g,k),x)
  kd=[[] for _ in nm];nd_=0
  for i,q in enumerate(par):q>=0 and kd[q].append(i)
  for bg in BG:
   gd=bg.get("gravityDir") or {};r0={"name":bg.get("comment",""),"stiffness":bg.get("stiffiness",bg.get("stiffness")),**{a:bg.get(a) for a in ("dragForce","gravityPower","hitRadius")},"gravityDir":(gd.get("x",0),gd.get("y",0),-gd.get("z",0))}
   for r in bg.get("bones",[]):
    nd_+=1;b=bo[r] if _ok(r,N) else None
    if b is None or b in used:wn.append(f"骨组「{r0['name']}」根骨 {r} 未匹配或已被占用，已跳过");continue
    sub=[b];cut=0
    for x in sub:
     for y in kd[x]:
      if y in used:cut=1
      else:sub.append(y)
    cut and wn.append(f"骨组「{r0['name']}」与先前骨组重叠的分支已跳过")
    used|=set(sub);SP.append((sub,bg.get("colliderGroups",[]),r0["name"]));rw.append(r0)
  h=next((x.get("node") for x in (ex["VRM"].get("humanoid") or {}).get("humanBones",[]) if x.get("bone")=="head"),None)
 if nd_ and not SP:_e("VRM 弹簧骨与当前骨架无一匹配：请核对 VRM 文件路径，或关闭「使用 VRM 弹簧骨配置」")
 ref={}
 for s,(_,wl,_) in enumerate(SP):
  for g in wl:
   if not _ok(g,len(GL)):wn.append(f"碰撞组下标 {g} 越界，已忽略");continue
   for k in gk(g):
    if type(k) in (int,tuple) and k in C:ref.setdefault(k,set()).add(s)
 cls,pr={},[]
 for k,(t,b,P,r) in C.items():
  if sg:=tuple(sorted(ref.get(k,()))):pr.append([t,b,b,cls.setdefault(sg,len(cls)),0,2,r,P[0],P[-1]])
 K=len(cls);cg=15 if 0<K<16 else 0 if K==16 else -1;am=(1<<K)-1 if cg>=0 else 0
 if K>16:
  wn.append(f"VRM 碰撞白名单有 {K} 个等价类（超过 16），已降级为不按白名单过滤")
  for x in pr:x[3]=-1
 cd,snm=[],{}
 for s,(bb,_,sn) in enumerate(SP):
  m=am&~sum(1<<c for sg,c in cls.items() if s in sg)
  for b in bb:cd.append((b,cg,m if cg>=0 else 0));snm[b]=sn
 y=np.ptp(G[:,1]) if len(G) else 0.0
 return {"cand":cd,"end":E,"prims":[tuple(x) for x in pr],"sname":snm,"H":(y if y>=0.1 else 1.6)*si,"head":bo[h] if _ok(h,N) and bo[h] is not None else -1,"raw":rw,"warn":wn,"K":K,"Q":Q,"s":si,"ver":v,"springs":nd_}
