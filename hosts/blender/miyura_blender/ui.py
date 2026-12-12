# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
import json,re,bpy
from . import assets,bake,bridge as b,diag,preview as pv,sampling as sp
_P,_bt,_bu,Z=bpy.props,bpy.types,bpy.utils,json.loads(b.rd(f"{b._K}/presets/ui_zh.json"))
_I,_F,_B,_S,_E=(getattr(_P,x+"Property") for x in "Int Float Bool String Enum".split())
_T={"b":_B,"i":_I,"f":_F,"s":_S,"v":lambda**k:_P.FloatVectorProperty(size=3,**k)}
_y,_gm,_pd,_ll,_t,_IT,_K,_SC,_PG=b.by,b.get_param_meta,b.pid,b.load_lib,b._T,[None,[]],lambda m:int if m.t in (1,2) else float,_bt.Scene,_bt.PropertyGroup
_cc,_cf,_U,_vp=(_t[x] for x in "cfup")
_qb=lambda l,c,i,f:b.qbuf(l.get_preset_text,_cc,c,i,f)
_VER=(m.group(1) if (m:=re.search(r'^version\s*=\s*"([^"]+)"',b.rd(f"{b._K}/blender_manifest.toml").decode(),re.M)) else "")
def _with(p,fn,w=None):
 l=_ll(p.dll_path);c,d=_vp(),sp.pbytes(p);l.create(_y(c))
 try:l.load_presets(c,d,len(d));n=b.u32(16,0,0,0);l.query_counts(c,n);ns=[_qb(l,c,i,1) for i in range(n[3])];return fn(l,c,ns.index(w) if w in ns else 0,ns)
 finally:l.destroy(c)
def _items(p,_=None):
 if p is None:return _IT[1]
 if _IT[0]!=(k:=(p.presets_json,p.dll_path)):_IT[:]=k,_with(p,lambda l,c,i,ns:[(n,_qb(l,c,j,3),_qb(l,c,j,2)) for j,n in enumerate(ns)])
 return _IT[1]
def _gp(l,c,i,nm):
 o,n,f,e=(_cf*4)(),_U(),_U(),nm.encode();l.get_preset_param(c,i,e,len(e),_y(o),4,_y(n),_y(f));return o[0],f.value
def _load(p):
 t=p.template
 def f(l,c,i,_):
  for m,nm,*_ in _gm(l):
   if not m.f&16 and not (g:=_gp(l,c,i,nm))[1]&4:setattr(p,_pd(nm),_K(m)(g[0]))
  p.synced=t
 _with(p,f,t)
def _apply(p):
 def f(l,c,i,_):
  for t in (0,1):
   for m,nm,_,_,lb in _gm(l):
    if not m.f&16 and not (v:=_gp(l,c,i,nm))[1]&4 and (cv:=_cf(getattr(p,_pd(nm)))).value!=v[0]:
     try:l.set_preset_param(c,i,e:=nm.encode(),len(e),_y(cv),1)
     except b.RigError as x:
      if t:raise ValueError(f"{lb}: {x}")
  p.presets_json=b.qbuf(l.export_presets,_cc,c)
 _with(p,f,p.template)
_bz=[0]
def _arm(cb):
 o=getattr(cb,"object",None)
 if not o:return None
 if o.type=="ARMATURE":return o
 for m in getattr(o,"modifiers",()) or ():
  if getattr(m,"type","")=="ARMATURE" and (t:=getattr(m,"object",None)) and getattr(t,"type","")=="ARMATURE":return t
 if (p:=getattr(o,"parent",None)) and getattr(p,"type","")=="ARMATURE":return p
 for c in getattr(o,"children",()) or ():
  if getattr(c,"type","")=="ARMATURE":return c
 return None
_acx=lambda ctx,arm:ctx if getattr(ctx,"object",None) is arm else type("_C",(),{"scene":ctx.scene,"object":arm,"selected_pose_bones":getattr(ctx,"selected_pose_bones",())})()
def _baked_ac(arm):
 ad=getattr(arm,"animation_data",None);ac=None if ad is None else ad.action
 return (ac,list(ac.get("miyura",()))) if ac is not None and ac.get("miyura") else (None,[])
def _clear_bake(arm):
 ac,bns=_baked_ac(arm)
 if not bns:return 0,0
 ks=("rotation_quaternion","location") if ac.get("miyura_loc") else ("rotation_quaternion",)
 wt={f'pose.bones["{nm}"].{k}' for nm in bns for k in ks};nf=0
 for fcs in pv.fc_bags(arm,ac):
  for fc in [x for x in list(fcs) if x.data_path in wt]:fcs.remove(fc);nf+=1
 pb=arm.pose.bones;ix={x.name:i for i,x in enumerate(pb)};ids=[ix[n] for n in bns if n in ix]
 if ids:
  pq=pv._z(len(pb)*4);pb.foreach_get("rotation_quaternion",pq);q=pq.reshape(-1,4);q[ids]=(1.0,0.0,0.0,0.0);pb.foreach_set("rotation_quaternion",pq)
 if ac.get("miyura_loc"):
  for i in ids:
   if hasattr(pb[i],"location"):pb[i].location=(0.0,0.0,0.0)
 for it in ac.get("miyura_mc",()):
  if "\t" in it:
   nm,js=it.rsplit("\t",1);j=int(js)
   if (bi:=ix.get(nm)) is not None and j<len(pb[bi].constraints):pb[bi].constraints[j].mute=False
 for k in ("miyura","miyura_loc","miyura_mc"):
  if k in ac:del ac[k]
 if f:=getattr(arm,"update_tag",None):f(refresh={"DATA","TIME"})
 return len(bns),nf
def _tog(g,_=None):
 if _bz[0]:return
 for r in filter(None,g.roots.split("\n")):
  if g.enabled:sp.OV["rem"].discard(r[1:]);r[0]=="+" and sp.OV["add"].add(r[1:])
  else:sp.OV["rem"].add(r[1:]);sp.OV["add"].discard(r[1:])
 if pv.is_active():pv._S["rebuild_needed"],pv._S["err"]=True,"Rebuild needed"
_HL={"h":None,"arm":"","rev":0,"gk":None,"gb":[],"g":0,"sh":None,"sp":None,"pl":0}
_PC={}
def _redraw():
 try:
  wm=getattr(getattr(bpy,"context",None),"window_manager",None)
  for w in getattr(wm,"windows",()) or ():
   for a in getattr(getattr(w,"screen",None),"areas",()) or ():
    if getattr(a,"type","")=="VIEW_3D":a.tag_redraw()
 except Exception:pass
def _grp_bones(p):
 bs=[]
 for ch in p.chains:
  if ch.grp==p.grp_idx:bs.append([x for x in ch.bones.split("\n") if x] or ([ch.root] if ch.root else []))
 return bs
def _draw_hl():
 try:
  ctx=bpy.context
  if getattr(getattr(ctx,"screen",None),"is_animation_playing",False):return
  sc=getattr(ctx,"scene",None);p=getattr(sc,"miyura",None)
  if not p or not getattr(p,"hl_grp",False) or not (0<=p.grp_idx<len(p.groups)):return
  arm=_arm(ctx) or (bpy.data.objects.get(_HL["arm"]) if _HL["arm"] else None)
  if not arm or getattr(arm,"type","")!="ARMATURE" or not getattr(arm,"pose",None):return
  import gpu;from gpu_extras.batch import batch_for_shader
  gk=(p.grp_idx,len(p.chains),_HL["rev"])
  if _HL["gk"]!=gk:_HL["gk"],_HL["gb"]=gk,_grp_bones(p)
  mw,pb=arm.matrix_world,arm.pose.bones;ln,pt=[],[]
  for bns in _HL["gb"]:
   for k,nm in enumerate(bns):
    if (o:=pb.get(nm)) is None:continue
    h,t=mw@o.head,mw@o.tail;ln.extend((tuple(h),tuple(t)))
    if k==0:pt.append(tuple(h))
  if not ln:return
  if _HL["g"]!=id(gpu):
   try:_HL["sh"],_HL["pl"]=gpu.shader.from_builtin("POLYLINE_UNIFORM_COLOR"),1
   except Exception:_HL["sh"],_HL["pl"]=gpu.shader.from_builtin("UNIFORM_COLOR"),0
   _HL["sp"],_HL["g"]=gpu.shader.from_builtin("UNIFORM_COLOR"),id(gpu)
  sh,sp2=_HL["sh"],_HL["sp"]
  gpu.state.blend_set("ALPHA");gpu.state.depth_test_set("NONE");sh.bind()
  if _HL["pl"]:vp=gpu.state.viewport_get();sh.uniform_float("viewportSize",(vp[2],vp[3]));sh.uniform_float("lineWidth",4.0)
  else:gpu.state.line_width_set(4.0)
  sh.uniform_float("color",(1.0,0.55,0.05,0.95));batch_for_shader(sh,"LINES",{"pos":ln}).draw(sh)
  if pt:
   sp2.bind();gpu.state.point_size_set(10.0)
   sp2.uniform_float("color",(1.0,0.92,0.18,1.0));batch_for_shader(sp2,"POINTS",{"pos":pt}).draw(sp2)
  gpu.state.line_width_set(1.0);gpu.state.point_size_set(1.0);gpu.state.depth_test_set("LESS_EQUAL");gpu.state.blend_set("NONE")
 except Exception:pass
def _hl_on():
 if _HL["h"] is None and (sv:=getattr(_bt,"SpaceView3D",None)) is not None:_HL["h"]=sv.draw_handler_add(_draw_hl,(),"WINDOW","POST_VIEW")
def _hl_off():
 if _HL["h"] is not None and (sv:=getattr(_bt,"SpaceView3D",None)) is not None:
  try:sv.draw_handler_remove(_HL["h"],"WINDOW")
  except Exception:pass
 _HL["h"]=None
def _sel_grp(ctx,arm,p):
 if not (0<=p.grp_idx<len(p.groups)):raise ValueError(Z["t"]["nogrp"])
 want=[nm for bns in _grp_bones(p) for nm in bns];ws=set(want)
 if not ws:raise ValueError(Z["t"]["nochain"])
 vl=getattr(ctx,"view_layer",None)
 if vl and getattr(vl,"objects",None) is not None and getattr(vl.objects,"active",None) is not arm:
  try:
   ops=getattr(getattr(bpy,"ops",None),"object",None)
   if ops and getattr(ctx,"mode","OBJECT")!="OBJECT":ops.mode_set(mode="OBJECT")
   for o in getattr(ctx.scene,"objects",()):
    if hasattr(o,"select_set"):o.select_set(o is arm)
   vl.objects.active=arm
  except Exception:pass
 try:
  ops=getattr(getattr(bpy,"ops",None),"object",None)
  if ops and getattr(arm,"mode","")!="POSE":ops.mode_set(mode="POSE")
 except Exception:pass
 cnt=0;first=None
 for bn in getattr(getattr(arm,"data",None),"bones",()):
  hit=bn.name in ws
  if hasattr(bn,"select"):bn.select=hit
  if hasattr(bn,"select_head"):bn.select_head=hit
  if hasattr(bn,"select_tail"):bn.select_tail=hit
  if hit:
   cnt+=1
   if first is None:first=bn
 if first is not None and hasattr(arm.data.bones,"active"):
  try:arm.data.bones.active=first
  except Exception:pass
 if (pb:=getattr(getattr(arm,"pose",None),"bones",None)) is not None:
  c2=0
  for po in pb:
   hit=po.name in ws
   if hasattr(po,"select"):po.select=hit
   c2+=hit
  cnt=cnt or c2
 _HL["arm"]=arm.name;_redraw()
 return p.groups[p.grp_idx].name,cnt
def _sel(p,_=None):
 if not _bz[0] and 0<=p.grp_idx<len(p.groups) and (k:=p.groups[p.grp_idx].pid) and k!=p.template and k in {i[0] for i in _items(p)}:p.template=k
 _redraw()
def _adv(p,k=None,v=None):
 tx=bpy.data.texts;t=tx.get(p.adv_txt) or tx.new("miyura_adv");p.adv_txt=t.name
 if k:d=json.loads(t.as_string().strip() or "{}");d[k]=v;t.clear();t.write(json.dumps(d,ensure_ascii=False,indent=1))
 return t
def _sug(arm,p,k):
 l=_ll(p.dll_path);c,nms,mc,cs,_=sp.build_pipeline(l,arm,p)
 try:
  rt=[nms[f.root] for f in cs]
  if k=="x2_sug":o=b.X2Opts(16,1,0.5,1.2);return "x2",[[rt[x.a],rt[x.b],x.fd,x.pc,round(x.st,4),round(x.ms,4)] for x in b.qbuf(l.suggest_x2_links,b.X2Link,c,_y(o))]
  return "ref",{rt[i]:nms[v] for i,v in enumerate(b.qbuf(l.suggest_chain_reference_bones,_t["i"],c)) if v>=0}
 finally:l.destroy(c)
def _ainfo(arm,p):
 l=_ll(p.dll_path);c,*_=assets.load(l,arm,p)
 try:i=assets.info(l,c);return i,_X["ainfo"].format(rd_mm=i["rd"]*1e3,nkeep=_X["nkeep"]*bool(i["f"]&8),**i)
 finally:l.destroy(c)
class MiyuraChainItem(_PG):
 root:_S();preset:_S();source:_S();skip:_S();nodes:_I();manual:_B();col_on:_B(default=True);grp:_I();bones:_S()
class MiyuraGroupItem(_PG):
 name:_S();preset:_S();pid:_S();rule:_S();key:_S();roots:_S();count:_I();bad:_I()
 enabled:_B(name=Z["gtog"],default=True,update=_tog)
def _mk(t,d,n,it=(),u=None,k=""):
 kw={"update":u} if u else {};kw["description"]=Z["tips"].get(k,"")
 if t not in "em" and isinstance(it,dict):kw.update(it)
 return _E(name=n,items=_items,update=lambda s,_:_load(s)) if t=="t" else _E(name=n,default=set(d) if t=="m" else d,items=[(a,b,"") for a,b in it],**({"options":{"ENUM_FLAG"}} if t=="m" else {}),**kw) if t in "em" else _T[t](name=n,default=d,**kw)
Z["props"]["dll_path"][1]=b.default_dll_path()
_D={k:_mk(*v,u=(lambda s,_:_redraw()) if k=="hl_grp" else None,k=k) for k,v in Z["props"].items()};_D["chains"]=_P.CollectionProperty(type=MiyuraChainItem);_D["groups"]=_P.CollectionProperty(type=MiyuraGroupItem)
_D["grp_idx"]=_I(name=Z["gidx"],update=lambda s,_:_sel(s))
for m,nm,u,_,lb in _gm():
 f,c=m.f,_K(m);T=_I if c is int else _F;kw={"min":-1.0 if f&8 and c is float else c(m.mn)} if f&9 else {}
 if f&2:kw["max"]=c(m.mx)
 if c is float:kw["precision"]=5
 if s:=Z["slider"].get(nm):kw.update(soft_min=s[0],soft_max=s[1],step=max(1,round(s[2]*100)))
 _D[_pd(nm)]=T(name=lb,description=Z["tip_p"].get(nm) or re.sub(r"（[SX]\d[^）]*）","",u),default=c(m.df),**kw)
class MiyuraProps(_PG):__annotations__=_D
def _refresh(ctx,arm=None):
 p=ctx.scene.miyura;ar=arm or _arm(ctx);c,nms,mc,cs,nc=sp.build_pipeline(l:=_ll(p.dll_path),ar,p)
 try:
  off={g.key:tuple(getattr(g,k) for k in "name preset pid rule roots count".split()) for g in p.groups if not g.enabled};_bz[0]=1
  p.chains.clear();p.groups.clear();ks={}
  emp_c=0
  for idx_c,ci in enumerate(cs):
   ri,pl=ci.rule,ci.preset;rl=b.qbuf(l.get_rule_text,_cc,c,ri,1,0) if ri>=0 else "";pid=_qb(l,c,pl,1) if pl>=0 else ""
   if (k:=(rl+":"+pid) if rl else "~"+pid) not in ks:
    g=p.groups.add();ks[k]=len(p.groups)-1;g.key,g.rule,g.pid,g.preset,g.name=k,rl,pid,_qb(l,c,pl,3) if pl>=0 else "-",Z["rules"].get(rl,rl) if rl else Z["t"]["norule_g"]
   g=p.groups[ks[k]];r=p.chains.add();r.root,r.nodes,r.manual,r.col_on,r.source,r.skip,r.preset,r.grp=nms[ci.root],ci.nodes,bool(ci.flags&1),not bool(ci.flags&8),Z["src"][ci.src],Z["skip"][ci.skip],g.preset,ks[k]
   if ci.skip==0:si=b.ns(b.SelInfo);l.get_selection_info(c,idx_c,_y(si));emp_c+=int(si.emp!=0)
   r.bones="\n".join(nms[i] for i in b.qbuf(l.get_chain_bones,_U,c,idx_c))
   g.count+=1;g.bad+=bool(ci.skip);g.roots+=("+" if r.manual else "-")+r.root+"\n"
  for k,(n,pr,pid,rl,rt,ct) in off.items():
   if k not in ks:g=p.groups.add();g.key,g.name,g.preset,g.pid,g.rule,g.roots,g.count,g.enabled=k,n,pr,pid,rl,rt,ct,False
  pi=b.ns(b.PhysRigInfo);l.get_physics_rig_info(c,_y(pi));rb=pi.nb
  (rb>0)!=(p.s_rb>0) and setattr(p,"show_col",rb==0)
  p.s_built,p.s_skip,p.s_ov,p.s_hv,p.s_col,p.s_rb,p.s_empty_col=mc.built,mc.skip,mc.ov,mc.hv,nc,rb,emp_c
  p.grp_idx=max(0,min(p.grp_idx,len(p.groups)-1));p.report=Z["report"].format(mc.built,mc.skip,nc,mc.ov,mc.hv)
  _HL["arm"],_HL["rev"]=ar.name if ar else "",_HL["rev"]+1
 finally:_bz[0]=0;l.destroy(c);_redraw()
class MIYURA_OT_act(_bt.Operator):
 bl_idname,bl_label="miyura.act","Miyura"
 act:_S();idx:_I(default=-1)
 @classmethod
 def description(cls,ctx,pr):return Z["tip"].get(pr.act,"")
 def execute(self,ctx):
  try:
   p,a,pa,ov,arm=ctx.scene.miyura,self.act,pv.is_active,sp.OV,_arm(ctx)
   acx=_acx(ctx,arm) if arm else ctx;rf=lambda:_refresh(acx,arm);cs,M,rp=p.chains,Z["msg"],lambda m,*a:self.report({"INFO"},M[m].format(*a))
   if a in ("analyze","preview","bake","clear_bake","add","rem_sel","regroup","set_preset","sel_grp","grp_col","tog_col","exp_asset","asset_on","x4_add","diag","x2_sug","ref_sug") and not arm and not (a=="preview" and pa()):raise ValueError(Z["t"]["noarm"])
   if a=="analyze":
    p.synced!=p.template and _load(p);rf();_sel(p);rp("analyze",len(cs),len(p.groups),p.s_col)
   elif a=="sel_grp":
    gn,cnt=_sel_grp(ctx,arm,p);rp("sel_grp",gn,cnt)
   elif a in ("apply","restore","load"):
    if r:=a=="restore":p.presets_json=""
    _load(p) if r or a=="load" or p.synced!=p.template else _apply(p)
    if pa() and not pv.update_params(p):self.report({"WARNING"},Z["rebuild"])
    p.report and arm and rf();rp(a,*(() if r else (next((i[1] for i in _items(p) if i[0]==p.template),p.template),)))
   elif a=="set_preset":
    if not (0<=p.grp_idx<len(p.groups)):raise ValueError(Z["t"]["nogrp"])
    g=p.groups[p.grp_idx];rs=[r[1:] for r in filter(None,g.roots.split("\n"))];tg=p.template
    for r in rs:ov.setdefault("pre",{})[r]=tg
    if pa() and not pv.apply_preset_switch(rs,tg,p):self.report({"WARNING"},Z["rebuild"])
    gn,gr=g.name,g.rule;rf()
    nk=(gr+":"+tg) if gr else "~"+tg
    for k in (nk,"~"+tg):
     if (fi:=next((i for i,x in enumerate(p.groups) if x.key==k),-1))>=0:p.grp_idx=fi;break
    rp(a,gn,len(rs),next((i[1] for i in _items(p) if i[0]==tg),tg))
   elif a in ("add","rem","rem_sel","regroup"):
    s=[x.name for x in getattr(ctx,"selected_pose_bones",()) or ()]
    if a!="rem" and not s:raise ValueError(Z["t"]["nosel"])
    if a=="regroup":
     if not (0<=p.grp_idx<len(p.groups) and (g:=p.groups[p.grp_idx]).rule):raise ValueError(Z["t"]["norule"])
     for nm in s:ov["add"].add(nm);ov["rem"].discard(nm);ov["grp"][nm]=g.rule;ov.get("pre",{}).pop(nm,None)
     if pa():pv._S["rebuild_needed"],pv._S["err"]=True,"Rebuild needed"
     rf();rp(a,len(s),g.name)
    else:
     (k,o),ts=(("add","rem"),s) if a=="add" else (("rem","add"),[cs[i].root] if 0<=(i:=self.idx if self.idx>=0 else p.chain_idx)<len(cs) and a=="rem" else s)
     for nm in ts:ov[k].add(nm);ov[o].discard(nm)
     if pa():pv._S["rebuild_needed"],pv._S["err"]=True,"Rebuild needed"
     rf();rp(a,len(ts))
   elif a=="rebind":
    rt,tr=cs[p.chain_idx].root,p.target_rule.strip();ov["grp"].pop(rt,None);ov.get("pre",{}).pop(rt,None)
    if tr:ov["grp"][rt]=tr
    if pa():pv._S["rebuild_needed"],pv._S["err"]=True,"Rebuild needed"
    rf();rp(a)
   elif a=="preview":
    if pa():pv.stop_preview();rp("preview_off")
    else:rp("preview_on",pv.start_preview(acx,p).built)
   elif a=="reset":
    pv.request_reset() if pa() else 0;rp("reset" if pa() else "reset_off")
   elif a=="fix_sync":
    ctx.scene.sync_mode="NONE";rp(a)
   elif a=="bake":
    pa() and pv.stop_preview()
    r=bake.run_bake(acx,p);self.report({"INFO"},M[a].format(r["n_bones"],r["n_frames"])+(M["bake_warn"].format(r["max_fk_pos_error"]) if r["max_fk_pos_error"]>0.02 and not p.bake_loc else ""))
   elif a=="clear_bake":
    pa() and pv.stop_preview()
    nb,nf=_clear_bake(arm);rp("clear_bake",nb,nf) if nb else rp("no_bake")
   elif a=="clear_col":
    p.mesh_fit=False;p.col_bones="";p.ground_plane=False
    if p.s_rb>0 or sp.DETECT==1:p.pmx_skip_static=True
    if sp.DETECT==2:p.vrm_skip_colliders=True
    if pa():pv._S["rebuild_needed"],pv._S["err"]=True,"Rebuild needed"
    arm and rf();rp("clear_col")
   elif a=="grp_col":
    if not (0<=p.grp_idx<len(p.groups)):raise ValueError(Z["t"]["nogrp"])
    g=p.groups[p.grp_idx];rs=[r[1:] for r in filter(None,g.roots.split("\n"))];nc=ov.setdefault("nocol",set())
    if not rs:raise ValueError(Z["t"]["nochain"])
    off=any(r not in nc for r in rs)
    for r in rs:(nc.add if off else nc.discard)(r)
    if pa():pv._S["rebuild_needed"],pv._S["err"]=True,"Rebuild needed"
    rf();rp("grp_col_off" if off else "grp_col_on",g.name,len(rs))
   elif a=="tog_col":
    i=self.idx if self.idx>=0 else p.chain_idx
    if not (0<=i<len(cs)):raise ValueError(Z["t"]["nochain"])
    rt=cs[i].root;nc=ov.setdefault("nocol",set());off=rt not in nc
    (nc.add if off else nc.discard)(rt)
    if pa():pv._S["rebuild_needed"],pv._S["err"]=True,"Rebuild needed"
    rf();rp("tog_col_off" if off else "tog_col_on",rt)
   elif a=="exp_asset":rp(a,assets.export(acx,p,p.exp_path,p.exp_hex,not p.exp_nosrc),p.exp_path)
   elif a=="asset_on":
    if not p.asset_path.strip():raise ValueError(_X["nopath"])
    pa() and pv.stop_preview();p.asset_on=True
    try:i,p.asset_info=_ainfo(arm,p)
    except Exception:p.asset_on=False;raise
    rp(a,i["ch"],i["cb"])
   elif a=="asset_off":pa() and pv.stop_preview();p.asset_on=False;p.asset_info="";rp(a)
   elif a=="x4_add":
    s=[x.name for x in getattr(ctx,"selected_pose_bones",()) or ()]
    if not s:raise ValueError(_X["nosel"])
    for nm in s:o=bpy.data.objects.new("SX4_"+nm,None);ctx.scene.collection.objects.link(o);o.parent,o.parent_type,o.parent_bone,o.empty_display_type,o.empty_display_size,o.location=arm,"BONE",nm,"SPHERE",0.05,(0,-arm.data.bones[nm].length/2,0);o["miyura_x4"],o["miyura_ra"]=2,0.05
    rp(a,len(s))
   elif a=="diag":L=diag.run_details(acx,p);p.diag_txt="\n".join(L);print("Miyura diag\n"+p.diag_txt,flush=True);rp(a,len(L))
   elif a=="warm":
    if not pv.warmup(n:=max(1,p.warmup)):raise ValueError(_X["nopv"])
    rp(a,n)
   elif a in ("x2_sug","ref_sug"):k,v=_sug(arm,p,a);_adv(p,k,v);rp(a,len(v))
   elif a=="adv_new":rp(a,_adv(p).name)
   return {"FINISHED"}
  except Exception as e:
   if isinstance(e,b.RigError) and (e.status==17 or e.code in (416,210)):self.report({"INFO"},Z["msg"]["nochain"]);return {"CANCELLED"}  # 0 条链（静态 / 道具模型）：状态栏友好提示，不弹错误
   self.report({"ERROR"},Z["err"].get(str(getattr(e,"code",0)),str(e) or e.__class__.__name__) if isinstance(e,b.RigError) else str(e) or e.__class__.__name__);return {"CANCELLED"}

# ---- 面板布局（只做排版，不含数学）----
_X=Z["t"]
def _o(l,a,t="",ic="NONE",i=-1,**kw):
 o=l.operator("miyura.act",text=t or Z["btn"][a],icon=ic,**kw);o.act,o.idx=a,i;return o
def _ln(l,t,ic="NONE"):
 for k,s in enumerate(t.split("\n")):l.label(text=s,icon=ic if not k else "BLANK1")
def _fold(l,p,k,t):
 o=getattr(p,k);r=l.row();r.alignment="LEFT";r.prop(p,k,text=t,icon="TRIA_DOWN" if o else "TRIA_RIGHT",emboss=False);return o
def _lk(l,p):
 if not p.asset_on:return l
 w=l.box();w.alert=True;_ln(w,_X["lock"],"LOCKED");c=l.column();c.enabled=False;return c
def _split(l):
 c=l.column();c.use_property_split,c.use_property_decorate=True,False;return c
def _meta(l,p):
 try:return _gm(p.dll_path)
 except Exception as e:_ln(l,_X["nodll"].format(e),"ERROR");return ()
def _prm(l,p,ws,k):
 ky=(id(ws),k)
 if (rows:=_PC.get(ky)) is None:
  gs={};fs=(w for w in ws if ((w[0].tier==0 and not w[0].f&16) if k==0 else (w[0].tier==1 and w[0].g!=7) if k==1 else w[0].g==7))
  for w in fs:gs.setdefault((w[0].g,w[0].o//100,w[3]),[]).append(w)
  rows=_PC[ky]=tuple((gk[2],tuple((_pd(nm),lb+"※"*bool(m.f&16)) for m,nm,*_,lb in sorted(it,key=lambda x:x[0].o))) for gk,it in sorted(gs.items()))
 c=_split(l)
 for idx,(gn,it) in enumerate(rows):
  if idx:c.separator(factor=0.5)
  c.label(text=gn);col=c.column(align=True)
  for pn,lb in it:
   if len(lb)>6:col.label(text=lb);col.prop(p,pn,text="")
   else:col.prop(p,pn,text=lb)
def _edit(bx,p,ws,g=None):
 _split(bx).prop(p,"template",text=_X["preset"])
 if g is not None and p.template!=g.pid:r=bx.row();r.scale_y=1.25;_o(r,"set_preset",ic="FILE_TICK")
 if p.synced!=p.template:
  _ln(bx,Z["unsync"],"ERROR");r=bx.row();r.scale_y=1.35;_o(r,"load",ic="IMPORT");return
 bx.label(text=_X["basic"],icon="OPTIONS");_prm(bx,p,ws,0)
 r=bx.row();r.scale_y=1.35;_o(r,"apply",ic="CHECKMARK");_ln(bx,_X["pa_hint" if pv.is_active() else "unsync_hint"],"INFO")
 if _fold(bx,p,"show_adv",Z["props"]["show_adv"][2]):_prm(bx,p,ws,1)
 if _fold(bx,p,"show_ext",Z["props"]["show_ext"][2]):_ln(bx,_X["glob"],"INFO");_prm(bx,p,ws,2)
class MIYURA_UL_groups(_bt.UIList):
 def draw_item(self,ctx,l,data,it,icon,act,prop,idx=0,flt=0):
  s=l.split(factor=0.52,align=True);r=s.row(align=True);r.prop(it,"enabled",text="");r.label(text=it.name)
  s.label(text=_X["gr"].format(it.preset,it.count),icon="ERROR" if it.bad else "NONE")
class _PT(_bt.Panel):
 bl_space_type,bl_region_type,bl_category="VIEW_3D","UI","Miyura"
class MIYURA_PT_main(_PT):
 bl_idname,bl_label="MIYURA_PT_main",Z["title"]
 def draw(self,cb):
  l,o,pa=self.layout,_arm(cb),pv.is_active()
  bx=l.box();c=bx.column(align=True)
  c.label(text=o.name if o else _X["noarm"],icon="ARMATURE_DATA" if o else "ERROR")
  if o and getattr(cb,"object",None) is not o:c.label(text=_X["auto_arm"],icon="LINKED")
  c.label(text=_X["flow"].format(_VER),icon="INFO");p=cb.scene.miyura;c.label(text=_X["mode_a"].format(re.split(r"[\\/]",p.asset_path)[-1]) if p.asset_on else _X["mode_p"],icon="PACKAGE" if p.asset_on else "VIEWZOOM")
  if pa:
   cnt=pv._S.get("counts");nb=cnt.built if cnt else 0
   r=l.box().row(align=True);r.label(text=_X["live_bar"].format(nb),icon="PLAY");_o(r,"preview",Z["btn"]["stop"],"PAUSE",depress=True)
  if o and (bn:=len(_baked_ac(o)[1])):
   r=l.box().row(align=True);r.label(text=_X["baked_bar"].format(bn),icon="REC");_o(r,"clear_bake",Z["btn"]["clear_bake"],"X")
class _SP(_PT):
 bl_parent_id="MIYURA_PT_main"
class MIYURA_PT_ana(_SP):
 bl_idname,bl_label="MIYURA_PT_ana",Z["sec"]["ana"]
 def draw(self,cb):
  p=cb.scene.miyura;l=_lk(self.layout,p);v=l.column(align=True);v.prop(p,"use_vrm");p.use_vrm and v.prop(p,"vrm_path")
  r=l.row();r.scale_y=1.5;r.enabled=bool(_arm(cb));_o(r,"analyze",ic="VIEWZOOM")
  if not p.report:l.label(text=_X["none_yet"],icon="INFO");return
  bx=l.box();c=bx.column(align=True);c.label(text=_X["sum"].format(len(p.chains),len(p.groups),p.s_col),icon="CHECKMARK")
  c.label(text=_X["how"].format(Z["how"][getattr(sp,"DETECT",0)]),icon="BLANK1");w=bx.column(align=True);w.alert=True
  for n,k in ((p.s_skip,"skipw"),(p.s_ov,"ovw"),(p.s_hv,"hvw"),(p.s_empty_col,"empty_colw")):n and _ln(w,_X[k].format(n),"ERROR")
  if sp.DETECT==2 and (vw:=sp.VW):
   w=bx.column(align=True);w.label(text=_X["vrmw"].format(len(vw)),icon="INFO")
   for s in vw[:5]:w.label(text=s,icon="BLANK1")
   len(vw)>5 and w.label(text=_X["more"].format(len(vw)-5),icon="BLANK1")
class MIYURA_PT_grp(_SP):
 bl_idname,bl_label="MIYURA_PT_grp",Z["sec"]["grp"]
 def draw(self,cb):
  p=cb.scene.miyura;l=_lk(self.layout,p);n=len(p.groups)
  if not n:
   _ln(l,_X["nogrp"],"INFO");bx=l.box();_ln(bx,_X["nogrp_edit"],"MODIFIER");_edit(bx,p,_meta(l,p));return
  l.template_list("MIYURA_UL_groups","",p,"groups",p,"grp_idx",rows=min(max(n,2),5))
  hr=l.row(align=True);hr.prop(p,"hl_grp",text=_X["hl_on" if p.hl_grp else "hl_off"],icon="HIDE_OFF" if p.hl_grp else "HIDE_ON",toggle=True);hr2=hr.row(align=True);hr2.enabled=bool(_arm(cb));_o(hr2,"sel_grp",ic="RESTRICT_SELECT_OFF")
  if not 0<=p.grp_idx<n:return
  g=p.groups[p.grp_idx];ws=_meta(l,p);bx=l.box();bx.label(text=_X["edit"].format(g.name,g.preset,g.count),icon="MODIFIER")
  if len(sh:=[x.name for x in p.groups if x.pid==g.pid])>1:_ln(bx,_X["shared"].format("、".join(sh)),"LINKED")
  g.enabled or _ln(bx,_X["off"],"PAUSE")
  gr_rs=[r[1:] for r in filter(None,g.roots.split("\n"))];gr_any=any(r not in sp.OV.get("nocol",()) for r in gr_rs)
  rc=bx.row();rc.enabled=bool(_arm(cb)) and bool(gr_rs);_o(rc,"grp_col",Z["btn"]["grp_col_off" if gr_any else "grp_col_on"],"MOD_PHYSICS" if gr_any else "CHECKMARK")
  _edit(bx,p,ws,g)
  if _fold(bx,p,"show_chains",_X["chains"].format(g.count)):
   ids=[i for i,x in enumerate(p.chains) if x.grp==p.grp_idx]
   ids or bx.label(text=_X["nochain"])
   for i in ids[:40]:
    x=p.chains[i];bad=x.skip!=Z["skip"][0];r=bx.split(factor=0.68,align=True);r.label(text=_X["chain_row"].format(x.root,x.nodes)+("" if x.col_on else _X["col_off_tag"]),icon="ERROR" if bad else "BONE_DATA");rb=r.row(align=True);_o(rb,"tog_col"," ","MOD_PHYSICS" if x.col_on else "CANCEL",i,depress=x.col_on);_o(rb,"rem"," ","X",i)
    if bad:a=bx.row();a.alert=True;a.label(text=x.skip,icon="BLANK1")
   len(ids)>40 and bx.label(text=_X["more"].format(len(ids)-40))
  if _fold(bx,p,"show_manual",Z["props"]["show_manual"][2]):
   bx.label(text=_X["manual"],icon="PIVOT_BOUNDBOX");c=bx.column(align=True)
   _o(c,"add",ic="ADD");_o(c,"rem_sel",ic="REMOVE");r=c.row(align=True);r.enabled=bool(g.rule);_o(r,"regroup",ic="DECORATE_OVERRIDE")
class MIYURA_PT_col(_SP):
 bl_idname,bl_label="MIYURA_PT_col",Z["sec"]["col"]
 def draw(self,cb):
  p,C=cb.scene.miyura,Z["colsrc"];l=_lk(self.layout,p)
  if p.report:
   bx=l.box();c=bx.column(align=True)
   src="、".join([C["rb"]]*(p.s_rb>0)+[C["vrm"]]*(sp.DETECT==2 and not p.vrm_skip_colliders)+[C["man"]]*bool(p.col_bones.strip())) or C["none"]
   c.label(text=_X["col_sum"].format(src,p.s_col),icon="MESH_UVSPHERE")
   p.s_rb and _ln(c,_X["col_hint"].format(p.s_rb),"INFO")
   (mf:=getattr(sp,"MF",0)) and _ln(c,f"网格拟合碰撞体 {mf} 个","MESH_CAPSULE")
   if p.s_empty_col>0:w=bx.column(align=True);w.alert=True;_ln(w,_X["empty_colw"].format(p.s_empty_col),"ERROR")
  else:l.label(text=_X["none_yet"],icon="INFO")
  c=l.column(align=True);c.prop(p,"auto_exclude");c.prop(p,"mesh_fit");p.mesh_fit and (c.prop(p,"mesh_fit_margin_mm"),c.prop(p,"mesh_fit_tapered"));(sp.DETECT==2 or p.vrm_skip_colliders) and c.prop(p,"vrm_skip_colliders");(p.s_rb>0 or sp.DETECT==1 or p.pmx_skip_static) and c.prop(p,"pmx_skip_static");c.prop(p,"ignore_masks");c.prop(p,"force_skirt_x9");c.prop(p,"ground_plane");p.ground_plane and (c.prop(p,"ground_z"),c.prop(p,"ground_margin"))
  _o(l,"clear_col",ic="TRASH")
  if _fold(l,p,"show_col",Z["props"]["show_col"][2]):c=_split(l);c.prop(p,"col_bones");c.prop(p,"col_radius")
  if _fold(l,p,"show_x4",Z["props"]["show_x4"][2]):
   _o(l,"x4_add",ic="MESH_UVSPHERE");o=getattr(cb,"object",None);ks=[k for k in Z["x4_keys"] if k[0] in (o.keys() if hasattr(o,"keys") else ())]
   _ln(l,_X["x4_act"].format(o.name) if ks else _X["x4_none"],"INFO");c=_split(l)
   for k,t in ks:c.prop(o,f'["{k}"]',text=t)
class MIYURA_PT_sim(_SP):
 bl_idname,bl_label="MIYURA_PT_sim",Z["sec"]["sim"]
 def draw(self,cb):
  l,p,pa=self.layout,cb.scene.miyura,pv.is_active();r=l.row(align=True);r.scale_y=1.65
  r1=r.row(align=True);r1.enabled=pa or bool(_arm(cb));_o(r1,"preview",Z["btn"]["stop" if pa else "preview"],"PAUSE" if pa else "PLAY",depress=pa)
  r2=r.row(align=True);r2.enabled=pa;_o(r2,"reset",ic="FILE_REFRESH")
  c=_split(l);c.prop(p,"time_policy",text=_X["tp"])
  p.time_policy in"24"and c.prop(p,"substeps");p.time_policy=="3" and c.prop(p,"max_var_step")
  l.prop(p,"fast_preview")
  if pa and (ls:=pv.last_stats()):l.label(text=_X["live_stat"].format(ls.sub,pv._S.get("ms",0.0),_X["live_rst"] if ls.rst else ""),icon="INFO")
  if pa and (nh:=pv._S.get("nh",0)):l.label(text=_X["live_hv"].format(nh),icon="CHECKMARK")
  if (o:=_arm(cb)) and (bn:=len(_baked_ac(o)[1])):
   bx=l.box();_ln(bx,_X["baked_sim_on" if pa else "baked_sim_off"].format(bn),"INFO");_o(bx,"clear_bake",ic="X")
  if pa and getattr(cb.scene,"sync_mode","NONE")!="NONE":
   w=l.box();w.alert=True;_ln(w,_X["syncw"],"ERROR");_o(w,"fix_sync",ic="CHECKMARK")
  if pa and (e:=(s:=pv._S).get("err")):w=l.box();w.alert=True;_ln(w,Z["rebuild"] if s.get("rebuild_needed") else Z["err"].get(str(s.get("ec")),e),"ERROR")
class MIYURA_PT_bake(_SP):
 bl_idname,bl_label="MIYURA_PT_bake",Z["sec"]["bake"]
 def draw(self,cb):
  l,p,sc=self.layout,cb.scene.miyura,cb.scene;f0,f1=sc.frame_start,sc.frame_end
  l.label(text=_X["range"].format(f0,f1,f1-f0+1),icon="TIME")
  if f1<f0:w=l.column();w.alert=True;w.label(text=_X["badrange"],icon="ERROR")
  r=l.row();r.scale_y=1.55;r.enabled=bool(_arm(cb)) and f1>=f0;_o(r,"bake",ic="REC")
  c=l.column(align=True);c.prop(p,"bake_loc");c.prop(p,"bake_grid");c.prop(p,"mute_cons")
  if (o:=_arm(cb)) and (bn:=len(_baked_ac(o)[1])):
   bx=l.box();_ln(bx,_X["baked_info"].format(bn),"REC");r2=bx.row();r2.scale_y=1.25;_o(r2,"clear_bake",ic="X")
class MIYURA_PT_adv(_SP):
 bl_idname,bl_label,bl_options="MIYURA_PT_adv",Z["sec"]["adv"],{"DEFAULT_CLOSED"}
 def draw(self,cb):
  l,p=self.layout,cb.scene.miyura;_ln(l,_X["adv_hint"],"INFO")
  b1=l.box();b1.label(text=_X["adv_s1"]);c1=_split(b1)
  for k in "time_scale blend_weight disc_policy".split():c1.prop(p,k)
  p.disc_policy=="1" and b1.prop(p,"auto_reanchor")
  b2=l.box();b2.label(text=_X["adv_s2"]);_split(b2).prop(p,"wind")
  c2=b2.column(align=True)
  for k in "wind_turb arc_length skirt_x2 skirt_g10 hinge_yield seg_dimless".split():c2.prop(p,k)
  if _fold(l,p,"show_dbg",Z["props"]["show_dbg"][2]):
   for t,ks in Z["adv_rows"]:
    bx=l.box();bx.label(text=t);c=_split(bx)
    for k in ks:c.prop(p,k)
   bx=l.box();_ln(bx,_X["dbg_txt"],"TEXT");_split(bx).prop(p,"adv_txt");c=bx.column(align=True)
   for k in ("adv_new","x2_sug","ref_sug","warm"):_o(c,k)
  b3=l.box();b3.label(text=_X["adv_s3"]);_split(b3).prop(p,"dll_path");_o(b3,"restore",ic="LOOP_BACK")
class MIYURA_PT_ast(_SP):
 bl_idname,bl_label="MIYURA_PT_ast",Z["sec"]["ast"]
 def draw(self,cb):
  l,p,o=self.layout,cb.scene.miyura,bool(_arm(cb));c=_split(l);c.prop(p,"asset_path");c.prop(p,"asset_rest")
  r=l.row(align=True);r.scale_y=1.3;r.enabled=o;_o(r,"asset_off" if p.asset_on else "asset_on",ic="X" if p.asset_on else "IMPORT")
  p.asset_on and p.asset_info and _ln(l.box(),p.asset_info,"PACKAGE")
  bx=l.box();bx.label(text=_X["exp"],icon="EXPORT");c=_split(bx);c.prop(p,"exp_path");c.prop(p,"exp_hex");c.prop(p,"exp_nosrc");r=bx.row();r.enabled=o and not p.asset_on;_o(r,"exp_asset",ic="EXPORT")
  if _fold(l,p,"show_diag",Z["props"]["show_diag"][2]):
   r=l.row();r.enabled=o or pv.is_active();_o(r,"diag",ic="VIEWZOOM");ls=p.diag_txt.split("\n") if p.diag_txt else []
   for t in ls[:40]:l.label(text=t)
   len(ls)>40 and l.label(text=_X["more"].format(len(ls)-40))
_CL=(MiyuraChainItem,MiyuraGroupItem,MiyuraProps,MIYURA_OT_act,MIYURA_UL_groups,MIYURA_PT_main,MIYURA_PT_ana,MIYURA_PT_grp,MIYURA_PT_col,MIYURA_PT_sim,MIYURA_PT_bake,MIYURA_PT_ast,MIYURA_PT_adv)
def _on_load(_=None):pv.stop_preview();_HL["arm"],_HL["rev"]="",_HL["rev"]+1
if _ps:=getattr(bpy.app.handlers,"persistent",None):_on_load=_ps(_on_load)
def register():
 for c in _CL:_bu.register_class(c)
 setattr(_SC,"miyura",_P.PointerProperty(type=MiyuraProps));_hl_on()
 if (lp:=getattr(bpy.app.handlers,"load_pre",None)) is not None and _on_load not in lp:lp.append(_on_load)
def unregister():
 if (lp:=getattr(bpy.app.handlers,"load_pre",None)) is not None and _on_load in lp:lp.remove(_on_load)
 _hl_off();pv.stop_preview();hasattr(_SC,"miyura") and delattr(_SC,"miyura")
 for c in reversed(_CL):_bu.unregister_class(c)
