# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
import json,bpy,numpy as np
from . import bridge as b,vrm
_SM,_g,_F,_D,_U,_I,by,_u,ns,_T,_pd="SUBSURF ARMATURE MULTIRES SOLIDIFY SHRINKWRAP DISPLACE CLOTH SOFT_BODY".split(),getattr,np.float32,np.float64,np.uint32,np.int64,b.by,b.u32,b.ns,b._T,b.default_presets_dir
_tc,_tu,_tp,_tf=(_T[x] for x in "cupf")
_as,_ob,_em,_cc,_la,_SH=np.asarray,lambda:_g(bpy.data,"objects",()),lambda n,t=_F:np.empty(n,t),np.concatenate,np.linalg,{"SPHERE":1,"CAPSULE":2,"BOX":5}
_mw,_tpf,_u4,_ar=lambda o,t=_F:_as(o.matrix_world,t).reshape(4,4),lambda a:tuple(a.T.ravel()),lambda:_u(16,0,0,0),lambda t,x:by((t*len(x))(*x)) if x else None
_fl=lambda o,a:_g(o,"parent",0)==a and _g(o,"parent_type",0)=="BONE" or any(_g(cn,"target",0)==a for cn in _g(o,"constraints",0) or ())
OV={"add":set(),"rem":set(),"grp":{},"pre":{},"nocol":set()};EX={};DETECT=MF=0;VW=[];KA=[];_N=0xFFFFFFFF
pbytes=lambda p:p.presets_json.encode() or b.rd(f"{_pd()}/default_presets.json")
sample_pose_frame=lambda a,buf:a.pose.bones.foreach_get("matrix",buf)
read_arm_world=lambda a,out:out.__setitem__(slice(None),_mw(a).T.ravel())
class rest_pose:
 def __init__(s,a):s.a,s.p=a,_g(a.data,"pose_position","REST")
 def _s(s,v):s.p!="REST" and (setattr(s.a.data,"pose_position",v),bpy.context.view_layer.update())
 __enter__,__exit__=(lambda s:s._s("REST")),(lambda s,*e:s._s(s.p))
class disabled_mesh_modifiers:
 def __init__(s,sc):s.v=[m for o in sc.objects if o.type!="ARMATURE" for m in _g(o,"modifiers",()) if m.type in _SM and m.show_viewport]
 def _s(s,v):
  for m in s.v:m.show_viewport=v
 __enter__,__exit__=(lambda s:s._s(False)),(lambda s,*a:s._s(True))
def _pt(l,c,n=None):
 if n is None:n=_u4();l.query_counts(c,n)
 return {b.qbuf(l.get_preset_text,_tc,c,i,1):i for i in range(n[3])}
def _gd(l,s,p):
 if _g(p,"ground_plane",0):G=ns(b.Ground);G.f,G.pt,G.n,G.m=1,(0,0,p.ground_z),(0,0,1),_g(p,"ground_margin",.012);l.session_set_ground(s,by(G))
def _ex(p):
 g=lambda k,d=0:_g(p,k,d);E={};fs=lambda k:sum(map(int,g(k,()) or ()))
 if g("asset_on") and (a:=str(g("asset_path","")).strip()):E["asset"],E["arm"]=bpy.path.abspath(a),g("asset_rest")
 if g("up_on"):E["up"]=(*g("up_vec",(0,0,1)),)
 for k,n in (("wu","warmup"),("pv","prof"),("dr","diag_res"),("pz","pause")):(v:=g(n)) and E.__setitem__(k,int(v))
 for k,n in (("bf","bf_x"),("sf","sf_x"),("cf","cff_x")):(v:=fs(n)) and E.__setitem__(k,v)
 if (v:=g("mc_ov",-1.0))>=0:E["mco"]=v
 if any(v:=(*g("nforce",(0,0,0)),)):E["nf"]=v
 if (t:=_g(_g(bpy.data,"texts",{}),"get",lambda k:None)(g("adv_txt",""))) and (j:=t.as_string().strip()):E.update(json.loads(j))
 E.update(EX);return E
def _fin(l,c,p,bd,E=None):
 E=_ex(p) if E is None else E;sf=(1 if _g(p,"ignore_masks",0) else 0)|(8 if bd else 0)|E.get("sf",0);gp=_g(p,"ground_plane",0)
 l.group_chains(c);l.select_colliders(c,_u(8,sf));l.run_preflight(c,int(p.auto_exclude));f=int(p.arc_length)|8|32*(not _g(p,"force_skirt_x9",1))|1024*(p.hinge_yield or gp)|4096*bool(gp)|2048*p.seg_dimless|E.get("bf",0);l.build_model(c,_u(16,f,0,v) if (v:=E.get("pv")) else _u(8,f))
def _cols(a,ix,txt,dr,rm=None):
 ph,pr,bs,sn,wc,rbs=set(),[],a.data.bones,set(),[],[];awt=_mw(a,_D).T;sc=_la.norm(awt[0])
 for it in txt.split(","):
  if it:=it.strip():nm,_,rt=it.partition(":");sn.add(nm:=nm.strip());i=ix[nm];pr.append(b.ColliderPrim(2,i,i,-1,0,0,(float(rt) if rt.strip() else dr)/sc,(0,0,0),(0,bs[i].length,0)))
 for o in _ob():
  if (rb:=_g(o,"mmd_rigid",0)) and (nm:=_g(rb,"bone","")) in ix:
   tp=str(_g(rb,"type",""));ph.add(nm) if tp in ("1","2") else tp=="0" and rbs.append((o,rb,nm))
 if st:=[t for t in rbs if t[2] not in ph|sn]:
  xf=lambda m:(m.reshape(-1,4,4).astype(_D)@awt).reshape(-1,16);nb=len(bs)*16;fl=[_fl(o,a) for o,_,_ in st]
  if not (af:=all(fl)) and rm is None:rm=_em(nb);bs.foreach_get("matrix_local",rm)
  rmw,pmw=(None if af else xf(rm)),(sample_pose_frame(a,pm:=_em(nb)),xf(pm))[1] if any(fl) else None
  for (o,rb,nm),fw in zip(st,fl):
   i=ix[nm];dm=[*map(float,_g(o,"dimensions",0) or ())];ds=[v for v in dm if v>0]
   wc.append(b.WorldColliderPrim(i,-1,0,1,_SH.get(str(_g(rb,"shape","")).upper(),0),0,0.5*min(ds) if ds else dr,(*dm,0,0,0)[:3],_tpf(_mw(o,_D)),(*(pmw if fw else rmw)[i],)))
 return ph-sn,pr,wc
def _pmx(a,ix):
 bn=lambda o:_g(_g(o,"mmd_rigid",0),"bone","");obs=_ob()
 rb=[o for o in obs if _g(o,"mmd_type","")=="RIGID_BODY" and bn(o) in ix]
 if not any(o.mmd_rigid.type!="0" for o in rb):return
 pw=sample_pose_frame(a,pm:=_em(len(ix)*16)) or pm.reshape(-1,4,4).astype(_D)@_mw(a,_D).T;bd=[]
 for o in rb:
  r,m=o.mmd_rigid,_mw(o,_D);k=int(r.type);sh=str(r.shape);e=np.ptp(_as(o.bound_box,_D),0)*_la.norm(m[:3,:3],axis=0)
  if sh=="CAPSULE":q=(e[0]+e[1])/4;z=(q,max(e[2]-2*q,0),0);m=m@[[1,0,0,0],[0,0,-1,0],[0,1,0,0],[0,0,0,1]]
  else:z=(*(e/2),) if sh=="BOX" else (e.mean()/2,0,0)
  bi=ix[bn(o)];bd.append(b.PhysBody(bi,k,_SH.get(sh,5),r.collision_group_number,sum(1<<i for i,v in enumerate(r.collision_group_mask) if v),0,z,_tpf(m),(*pw[bi].ravel(),) if _fl(o,a) and k==0 else (0,)*16))
 ox={o.name:i for i,o in enumerate(rb)}
 jt=[(ox[u.name],ox[v.name]) for o in obs if _g(o,"mmd_type","")=="JOINT" and (c:=_g(o,"rigid_body_constraint",0)) and (u:=c.object1) and (v:=c.object2) and {u.name,v.name}<=ox.keys()]
 return (b.PhysBody*len(bd))(*bd),(b.PhysJoint*len(jt))(*jt)
def _skin(l,c,a,ix):
 iv,P,C,B,W,M,fi=_la.inv(_mw(a,_D)),[],[],[],[],[],np.fromiter
 for o in _ob():
  if o.type!="MESH":continue
  sk=any(m.type=="ARMATURE" and _g(m,"object",0)==a for m in o.modifiers)
  if not(sk or o.parent==a and o.parent_type=="BONE" and o.parent_bone in ix and not o.hide_viewport and o.display_type not in("WIRE","BOUNDS")):continue
  vs=o.data.vertices;n=len(vs);co=_em(n*3);vs.foreach_get("co",co);m=iv@_mw(o,_D);P.append(co.reshape(-1,3)@m[:3,:3].T+m[:3,3]);M.append(np.full(n,len(M),_U))
  if sk:
   gs=[v.groups for v in vs];C.append(fi(map(len,gs),_U,n))
   B.append(_as([ix.get(g.name,-1) for g in o.vertex_groups],_I)[fi((x.group for g in gs for x in g),_I)].astype(_U));W.append(fi((x.weight for g in gs for x in g),_F))
  else:C.append(np.ones(n,_U));B.append(np.full(n,ix[o.parent_bone],_U));W.append(np.ones(n,_F))
 if not P:return 0
 P,C,B,W,M=_cc(P).astype(_F),_cc(C),_cc(B),_cc(W),_cc(M);O=np.zeros(len(C)+1,_U);np.cumsum(C,dtype=_U,out=O[1:]);x=ns(b.MeshFitIn);x.n=len(C)
 x.pos,x.wo,x.wb,x.w,x.mi=(q.ctypes.data for q in (P,O,B,W,M));l.set_skin(c,by(x));return 1
def _chains(l,c):
 mc=ns(b.ModelCounts);l.query_model_counts(c,by(mc))
 return mc,[((f:=ns(b.ChainInfo)),l.get_chain_info(c,i,by(f)))[0] for i in range(mc.ch)]
def _vg(l,c,V,pa,hd,tl):
 n=_u4();l.query_counts(c,n);pn=_pt(l,c,n);rn=[b.qbuf(l.get_rule_text,_tc,c,i,1,0) for i in range(n[1])];hr=rn.index("hair") if "hair" in rn else -9;P,T=hd.reshape(-1,3),tl.reshape(-1,3);x=ns(b.ClassifyRes);ch=0
 def sl(k,f):q=b.qbuf(l.get_chain_bones,_tu,c,k);L=_la.norm(np.diff(P[q],axis=0),axis=1).sum()+(f.nodes>len(q))*_la.norm(T[q[-1]]-P[q[-1]]);return pn.get("short_hair" if L<0.1*V["H"] else "long_hair",-2)
 for k,f in enumerate(_chains(l,c)[1]):
  r,q=f.root,-1
  if s:=V["sname"].get(r,"").encode():l.classify_name(c,s,len(s),by(x));q=x.ri if x.m and not x.np else -1
  if f.src==1:
   if f.rule!=hr:continue
   if q not in (-1,hr):l.set_chain_group(c,k,q);ch=1
   elif f.preset in (pn.get("short_hair",-9),pn.get("long_hair",-9)) and (z:=sl(k,f))!=f.preset:l.set_chain_preset(c,k,z);ch=1
  elif q>=0:
   l.set_chain_group(c,k,q);ch=1
   if q==hr:l.set_chain_preset(c,k,sl(k,f))
  elif f.rule<0 and f.preset==pn.get("accessory",-9):
   while r>=0 and r!=V["head"]:r=pa[r]
   if r>=0:l.set_chain_preset(c,k,sl(k,f));ch=1
 ch and l.group_chains(c)
def _x4(a,ix):
 r=[]
 for o in sorted(_ob(),key=lambda o:o.name):
  if not 1<=(k:=int(_g(o,"get",lambda*_:0)("miyura_x4",0)))<=4 or o.parent!=a or o.parent_type!="BONE" or o.parent_bone not in ix:continue
  from mathutils import Matrix,Vector
  L=Matrix.Translation((0,a.data.bones[o.parent_bone].length,0))@o.matrix_parent_inverse@o.matrix_basis;d=float(_g(o,"empty_display_size",0.05));i=ix[o.parent_bone];t=k in(1,3)
  q=L@Vector((0,float(o.get("miyura_len",2*d)),0)) if t else L.to_3x3()@Vector((0,0,1)) if k==4 else L.translation
  r.append((k,i,i if t else _N,_N,0,int(o.get("miyura_x4_flags",0))&3,ra:=float(o.get("miyura_ra",d)),float(o.get("miyura_rb",ra)),tuple(L.translation),tuple(q)))
 return r
def build_pipeline(l,a,p,rb=None,pb=None):
 assert a and a.type=="ARMATURE"
 c=_tp();l.create(by(c));E=_ex(p)
 try:
  hc=(_tu*34)(136);l.get_host_preset(0,hc);l.set_host_convention(c,hc);read_arm_world(a,aw:=_em(16));l.set_armature_world(c,aw.ctypes.data,0)
  r=rb or b.rd(f"{_pd()}/naming_rules.json");l.load_rules(c,r,len(r));d=pb or pbytes(p);l.load_presets(c,d,len(d))
  for m,nm,*_ in b.get_param_meta(l):
   if m.f&16 and (v:=_g(p,b.pid(nm)))!=m.df:x,_,f=nm.partition(".");l.set_extension_param(c,int(x[1:]),f:=f.encode(),len(f),by(_tf(v)),1)
  for i,v in E.get("ext",{}).items():l.set_extension_enabled(c,int(str(i).lstrip("x")),int(v))
  bs,pbs=a.data.bones,a.pose.bones;n=len(bs);rm,hd,tl=(_em(n*k) for k in (16,3,3))
  for k,v in (("matrix",rm),("head",hd),("tail",tl)):bs.foreach_get(k+"_local",v)
  nms=[x.name for x in bs];ix={s:i for i,s in enumerate(nms)};ac=a.animation_data and a.animation_data.action;pa=[ix[x.parent.name] if x.parent else -1 for x in bs]
  an={f.data_path.split('"')[1] for f in _g(ac,"fcurves",0) or () if f.data_path.startswith('pose.bones["')}-set(ac.get("miyura",()) if ac else ())
  global DETECT,MF,VW;MF=0;pr=wc=();VW=[]
  with rest_pose(a):
   bd=_pmx(a,ix);V=None if bd or not _g(p,"use_vrm",1) or not (vp:=_g(p,"vrm_path","").strip()) else vrm.load(b.rd(bpy.path.abspath(vp)),nms,pa,hd,rm);VE=V["end"] if V else ()
   be=(b.BoneEntry*n)(*(((e:=s.encode()),len(e),pa[i],(s in an)|2*bool(q.constraints)|4*bool(_g(x,"use_deform",0))|8*bool(_g(_g(q,"mmd_bone",0),"is_tip",0) or i in VE)) for i,(s,x,q) in enumerate(zip(nms,bs,pbs))))
   l.load_skeleton(c,by(b.SkelDesc(40,n,b.ct.addressof(be),*(q.ctypes.data for q in (rm,hd,tl)))))
   if (u:=E.get("up")) is not None:l.set_world_up(c,(_tf*3)(*u))
   skp=bool(bd and _g(p,"pmx_skip_static",0));ph,pr,wc=((),(),()) if bd else _cols(a,ix,p.col_bones,p.col_radius,rm);DETECT=2 if V else int(bool(bd));sk=(not bd or skp) and not wc and _g(p,"mesh_fit",1) and _skin(l,c,a,ix)
  if bd:b0,b1=bd;l.set_physics_rig(c,by(b0),len(b0),by(b1) if b1 else None,len(b1),2 if skp else 0)
  else:
   if V:VW,cl=V["warn"],V["cand"]
   else:ci=[ix[s] for s in nms if s in ph] if ph else (l.suggest_candidates(c),sg:=_u4(),[i for i in range(n) if (l.get_suggestion(c,i,sg),sg[1])[1]])[2];cl=[(i,-1,0) for i in ci]
   l.set_candidates(c,_u(*[x for t in cl for x in (*t,0)]) if cl else None,len(cl))
   for k,fn in (("add",l.manual_add_chain_root),("rem",l.manual_remove_chain_root)):
    for s in OV[k]&ix.keys():fn(c,ix[s])
  l.discover_chains(c);l.group_chains(c);V and _vg(l,c,V,pa,hd,tl)
  if OV["grp"] or OV["pre"]:
   cnt=_u4();l.query_counts(c,cnt);pn=_pt(l,c,cnt)
   rn={b.qbuf(l.get_rule_text,_tc,c,i,1,0):i for i in range(cnt[1])}
   for k,inf in enumerate(_chains(l,c)[1]):
    nm=nms[inf.root]
    if (g:=OV["grp"].get(nm)) in rn:l.set_chain_group(c,k,rn[g])
    if (pt:=OV["pre"].get(nm)) in pn:l.set_chain_preset(c,k,pn[pt])
   l.group_chains(c)
  nc,fl=OV.get("nocol"),E.get("flt",{});ri={nms[f.root]:k for k,f in enumerate(_chains(l,c)[1])};RI=lambda r:ri[r] if isinstance(r,str) else int(r)
  for r,k in ri.items() if nc or fl else ():
   if r in nc:l.set_chain_collision_enabled(c,k,0)
   if (v:=fl.get(r)):l.set_chain_filter(c,k,*v)
  for r,t in E.get("target",{}).items():l.set_chain_target(c,RI(r),RI(t) if t not in ("",None,-1) else -1)
  if rf:=E.get("ref"):a=[-1]*len(ri);[a.__setitem__(RI(r),ix.get(v,-1) if isinstance(v,str) else int(v)) for r,v in rf.items()];l.set_chain_reference_bones(c,(_T["i"]*len(a))(*a),len(a))
  for r,d in E.get("comp",{}).items():
   for nd,q in d.items():q=[b.CompRef(RI(x),int(y)) for x,y in q];l.set_chain_companions(c,RI(r),int(nd),_ar(b.CompRef,q),len(q))
  for r,d in E.get("orient",{}).items():
   for nd,q in d.items():o=ns(b.OrientRef);o.t[:]=[v for x,y,z in q for v in (RI(x),int(y),int(z))];l.set_node_orient_ref(c,RI(r),int(nd),by(o))
  if _g(p,"skirt_x2",1):o=by(b.X2Opts(16,1,0.5,1.2));l.physics_rig_auto_x2(c,o,4) if bd else l.auto_x2_for_preset(c,b"skirt",5,o,4)
  if x2:=E.get("x2"):q=[b.X2Link(RI(a),RI(z),int(fd),int(pc),float(st),float(ms)) for a,z,fd,pc,st,ms in x2];l.set_x2_links(c,_ar(b.X2Link,q),len(q))
  if not bd:pr=[*pr,*(b.ColliderPrim(*t) for t in V["prims"] if not _g(p,"vrm_skip_colliders",0))] if V else pr;l.set_collider_prims(c,_ar(b.ColliderPrim,pr),len(pr))
  if wc:l.add_world_collider_prims(c,_ar(b.WorldColliderPrim,wc),len(wc))
  if sk:
   mo=None;mm=max(0.0,min(30.0,float(_g(p,"mesh_fit_margin_mm",0.0))));tf=bool(_g(p,"mesh_fit_tapered",0))
   if mm>0.0 or tf:mo=b.MeshFitOpts();l.mesh_fit_options_default(by(mo));mo.rm=mm*1e-3;mo.f|=4*tf
   l.fit_mesh_colliders(c,None,by(mo) if mo else None)
   l.get_mesh_fit_info(c,by(f:=ns(b.MeshFitInfo)));MF=f.fit
  if x4:=_x4(a,ix):l.set_x4_prims(c,_ar(b.X4Prim,x4),len(x4))
  for r,(f,m) in E.get("contain",{}).items():o=ns(b.X4Cont);o.f,o.m=int(f),float(m);l.auto_x4_containment(c,RI(r),by(o))
  if _g(p,"skirt_g10",0):l.auto_target_chains(c,b"skirt",5,by(_u(16,0,0,0)))
  for r,d in E.get("nmask",{}).items():
   for ci,m in d.items():l.set_collider_node_mask(c,RI(r),int(ci),int(m))
  _fin(l,c,p,bd,E);return c,nms,*(r:=_chains(l,c)),r[0].col
 except Exception:l.destroy(c);raise
def dyn(E):
 q=[]
 for nm,t,r,fr in E.get("dyn",()):
  if o:=bpy.data.objects.get(nm):m=_mw(o,_D);q.append(b.DynCol(int(t),float(r),float(fr),0,(*m[:3,3],),(*(m[:3,3]+m[:3,1]),) if int(t)==2 else (0,0,0)))
 return (b.DynCol*len(q))(*q),len(q)
def grab(E,a):
 ix={x.name:i for i,x in enumerate(a.data.bones)};q=[]
 for bn,nm,w,mp,f in E.get("grab",()):
  if (o:=bpy.data.objects.get(nm)) and bn in ix:q.append(b.Grab(ix[bn],int(f),(*_mw(o,_D)[:3,3],),float(w),float(mp)))
 return q
def open_session(sc,a,p,cache=False,*ex):
 l=b.load_lib(p.dll_path);E=_ex(p)
 if E.get("asset"):from . import assets;c,_,cnt,*_=assets.load(l,a,p)
 else:c,_,cnt,*_=build_pipeline(l,a,p,*ex)
 s=_tp()
 try:
  g=ns(b.SessionCfg);l.session_config_default(by(g));gr=_g(p,"bake_grid",0) and not cache;tp=g.tp=1 if gr else int(p.time_policy)-2*(p.time_policy=="4"and not cache);rn=sc.render
  sf=max(1.0,rn.fps/(_g(rn,"fps_base",1) or 1));g.insp,g.ts=1,p.time_scale
  if tp>1:g.sub,g.fs,g.vs=(max(1,min(64,p.substeps)),1,0) if tp!=3 else (1,0,p.max_var_step);g.td,g.ta=E.get("tp",(g.td,g.ta))
  g.fl|=E.get("dr",0)
  if cache and int(p.disc_policy)==1:g.disc,g.si,g.ms,g.hc=1,10,64,256
  l.session_create(c,by(g),by(s));_gd(l,s,p);(w:=E.get("wu")) and not g.disc and l.session_set_deferred_warmup(s,int(w));si=ns(b.SessionInfo);l.session_query_info(s,by(si))
  (v:=E.get("cf")) and l.session_set_chain_frame_flags(s,-1,v);(v:=E.get("mco")) is not None and l.session_set_chain_move_cancel_override(s,-1,float(v))
  if v:=E.get("nf"):KA[:]=[nf:=np.tile(_as(v,_F),si.tn)];l.session_set_node_forces(s,nf.ctypes.data,0)
  if E.get("dyn"):l.session_set_dynamic_colliders(s,*dyn(E),None,0)
  return l,c,s,si.nb,si.no,_as(b.qbuf(l.session_get_output_bones,_tu,s),_U),sf/g.fps if gr else 1.0/sf,cnt
 except Exception:l.session_destroy(s);l.destroy(c);raise
