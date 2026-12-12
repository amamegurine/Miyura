# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
import time,bpy,numpy as np
from . import bridge as b,sampling as sp
_S,_g,_z,_RQ,_hp,_og,_pc={},getattr,lambda k:np.empty(k,np.float32),"rotation_quaternion",lambda:bpy.app.handlers.frame_change_post,lambda n:bpy.data.objects.get(n),time.perf_counter
_MT="RIGID_BODY JOINT RIGID_GRP_EMPTY JOINT_GRP_EMPTY NON_COLLISION_CONSTRAINT SPRING_CONSTRAINT SPRING_GOAL".split()
_FM=set(sp._SM)-{"ARMATURE","SHRINKWRAP"}
_ut=lambda a,r:(f:=_g(a,"update_tag",0)) and f(refresh=r)
_pl=lambda:bool(_g(_g(_g(bpy,"context",0),"screen",0),"is_animation_playing",0))
is_active,last_stats=(lambda:bool(_S.get("on"))),(lambda:_S.get("ls"))
request_reset=lambda:_S.__setitem__("rst",True) if _S else None
def _set(rs,x,k,v):rs.append((x,k,_g(x,k,False)));setattr(x,k,v)
def _hd(o):
 try:return bool(o.hide_get())
 except Exception:return False
def _up(s):
 try:
  s["l"].session_update_params(s["c"][1],s["c"][0])
  if s.pop("rebuild_needed",0):s["err"]=""
  return True
 except b.RigError as e:
  if e.status==15 or e.code==504:s["rebuild_needed"],s["err"]=True,"Rebuild needed";return False
  raise
def update_params(p=None):
 if not (s:=_S).get("on"):return False
 if p is not None:pb=sp.pbytes(p);s["l"].load_presets(s["c"][0],pb,len(pb))
 return _up(s)
def apply_preset_switch(roots,pid,p):
 if not (s:=_S).get("on") or not (arm:=_og(s["a"])):return not s.get("on")
 l,c,bs,rs=s["l"],s["c"][0],arm.data.bones,set(roots)
 if (pi:=sp._pt(l,c).get(pid)) is None:return False
 for k,inf in enumerate(sp._chains(l,c)[1]):
  if bs[inf.root].name in rs:l.set_chain_preset(c,k,pi)
 sp._fin(l,c,p,sp.DETECT==1);return _up(s)
def fc_bags(a,ac=None):
 """F-curve collections of the armature's action: Blender 4.4+ layered channelbags of the bound slot, else the legacy list."""
 ad=_g(a,"animation_data",0);ac=ac or (ad and ad.action)
 if ac is None:return []
 sh=_g(_g(ad,"action_slot",0),"handle",None)
 return [c.fcurves for l in _g(ac,"layers",()) for t in _g(l,"strips",()) for c in _g(t,"channelbags",()) if sh is None or _g(c,"slot_handle",sh)==sh if _g(c,"fcurves",None) is not None] or ([ac.fcurves] if _g(ac,"fcurves",None) is not None else [])
_fcs=lambda a:[f for c in fc_bags(a) for f in c]
def _on_frame(sc,dg=None):
 if not (s:=_S).get("on") or s.get("in") or not (p:=_g(sc,"miyura",0)):return
 if not (arm:=_og(s["a"])):stop_preview();return
 s["in"]=1
 try:
  ea=arm.evaluated_get(dg) if dg and _g(arm,"evaluated_get",0) else arm
  fn,ss,m,w,mp,wp,fi,fip,oqp,st,stp,er,erp,pq,pq2,oq2,ob,dt=s["k"]
  sp.sample_pose_frame(ea,m);sp.read_arm_world(ea,w)
  fi.f,fi.cff,E,l=4|2*p.wind_turb|bool(s.pop("rst",0)),int(bool(_g(p,"pause",0))),s["E"],s["l"]
  E.get("dyn") and l.session_set_dynamic_colliders(ss,*sp.dyn(E),None,0)
  if E.get("grab"):q=sp.grab(E,ea);l.session_set_grab_targets(ss,(b.Grab*len(q))(*q) if q else None,len(q))
  fi.i,fi.dt,fi.ts,fi.bw,fi.w[:]=int(sc.frame_current),dt,p.time_scale,p.blend_weight,p.wind[:3]
  t0=_pc()
  for r in (0,1):
   if not (rc:=fn(ss,mp,wp,fip,oqp,None,stp,erp)):break
   if r or rc!=16 or not p.auto_reanchor:s["err"],s["ec"]=str(b.RigError(rc,er)),er.code;return
   fi.f|=1
  s["ms"]=(_pc()-t0)*1e3;s["err"],s["ls"],pb="",st,arm.pose.bones
  pb.foreach_get(_RQ,pq);pq2[ob]=oq2;pb.foreach_set(_RQ,pq);_ut(arm,{"DATA"})
  if not _pl() and (f:=_g(dg,"update",0)):f()
 finally:s["in"]=0
def start_preview(cb,p,*ex):
 stop_preview();arm=cb.object;l,c,ss,nb,no,ob,dt,cnt=sp.open_session(cb.scene,arm,p,True,*ex)
 pb,ol,rs,nh=arm.pose.bones,ob.tolist(),[],0;md=[(i,pb[i].rotation_mode) for i in ol];q0=_z(nb*4);pb.foreach_get(_RQ,q0)
 for i in ol:
  pb[i].rotation_mode="QUATERNION"
  if _g(p,"mute_cons",1):
   for cn in pb[i].constraints:_set(rs,cn,"mute",True)
 wt={f'pose.bones["{pb[i].name}"].rotation_{k}' for i in ol for k in ("quaternion","euler","axis_angle")}
 for fc in _fcs(arm):
  if fc.data_path in wt:_set(rs,fc,"mute",True)
 fp=_g(p,"fast_preview",0)
 for o in _g(cb.scene,"objects",()):
  if _g(o,"mmd_type","") in _MT and not _g(o,"hide_viewport",1) and _hd(o):_set(rs,o,"hide_viewport",True);nh+=1
  if fp and o.type!="ARMATURE":
   for m in _g(o,"modifiers",()):
    if m.type in _FM and m.show_viewport:_set(rs,m,"show_viewport",False)
 m,w,pq,oq=(_z(k) for k in (nb*16,16,nb*4,no*4));fi,st,er=(b.ns(x) for x in (b.FI2,b.FrameStats,b.RigErr));by,dtp=b.by,lambda a:a.ctypes.data
 _S.update(on=1,a=arm.name,l=l,c=(c,ss),md=md,rs=rs,nh=nh,q0=q0,k=(l.miyura_rig_session_step_online,ss,m,w,dtp(m),dtp(w),fi,by(fi),dtp(oq),st,by(st),er,by(er),pq,pq.reshape(-1,4),oq.reshape(-1,4),ob,dt),ms=0.0,ls=None,err="",counts=cnt,E=sp._ex(p))
 if _on_frame not in (hs:=_hp()):hs.append(_on_frame)
 return cnt
def warmup(n):
 if not (s:=_S).get("on") or not (a:=_og(s["a"])):return False
 k=s["k"];sp.sample_pose_frame(a,k[2]);sp.read_arm_world(a,k[3]);s["l"].session_warmup(k[1],k[4],k[5],None,int(n));return True
def stop_preview():
 if not (s:=_S):return
 if _on_frame in (hs:=_hp()):hs.remove(_on_frame)
 for x,k,v in reversed(s.get("rs",())):
  try:setattr(x,k,v)
  except Exception:pass
 if (arm:=_og(s.get("a",""))):
  pb=arm.pose.bones;pb.foreach_set(_RQ,s["q0"])
  for i,m in s["md"]:pb[i].rotation_mode=m
  _ut(arm,{"DATA","TIME"})
 if l:=s.get("l"):l.session_destroy(s["c"][1]);l.destroy(s["c"][0])
 s.clear()
