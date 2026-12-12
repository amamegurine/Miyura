# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
import time,bpy,numpy as np
from . import bridge as b,sampling as sp
def run_bake(cb,p,*ex):
 arm,sc,pc,_F,_d=cb.object,cb.scene,time.perf_counter,sp._F,lambda a:a.ctypes.data;z=lambda*s:np.empty(s,_F)
 assert (f1:=int(sc.frame_end))>=(f0:=int(sc.frame_start))
 o0,fs,G=int(sc.frame_current),sc.frame_set,p.bake_grid
 l,c,ss,nb,no,ob,dt,cnt=sp.open_session(sc,arm,p,False,*ex)
 K=np.arange(f0,f1+1) if not G else np.arange(int(np.floor(f0/dt+1e-6)),int(np.ceil(f1/dt-1e-6))+1);nf=len(K);Tt=K*dt if G else K
 try:
  t=pc();m,w,oq,op=z(nf,nb*16),z(nf,16),z(nf,no*4),(z(nf,no*3) if p.bake_loc else None)
  fi=np.zeros(nf,b.FRAME_INFO_DTYPE);fi["struct_size"],fi["f"]=40,4|2*p.wind_turb|24*G
  fi["i"],fi["dt"],fi["ts"],fi["bw"],fi["w"]=K,dt,p.time_scale,p.blend_weight,sp._as(p.wind,_F)
  ev,gl=0.0,pc()-t;E=sp._ex(p);gb,dy=E.get("grab"),E.get("dyn");GT,GC,DY=[],[],[]
  with sp.disabled_mesh_modifiers(sc):
   try:
    for i in range(nf):
     t0=pc();T=float(Tt[i]);fs(int(T//1),subframe=T%1);t1=pc();sp.sample_pose_frame(arm,m[i]);sp.read_arm_world(arm,w[i]);gl+=pc()-t1;ev+=t1-t0
     gb and (GC.append(len(q:=sp.grab(E,arm))),GT.extend(q));dy and DY.append(sp.dyn(E))
   finally:fs(o0)
  st,t2,P=b.ns(b.FrameStats),pc(),None if op is None else _d(op);gt=lambda q:(b.Grab*len(q))(*q) if q else None
  if dy:
   for i,o in enumerate(np.cumsum([0,*GC]) if gb else range(nf)):
    l.session_set_dynamic_colliders(ss,*DY[i],None,0);gb and l.session_set_grab_targets(ss,gt(GT[o:o+GC[i]]),GC[i])
    l.session_step_online(ss,_d(m[i]),_d(w[i]),_d(fi)+i*fi.itemsize,_d(oq[i]),P and _d(op[i]),b.by(st))
    if i==nf-1:break
  elif gb:C=np.array(GC,np.uint32);O=np.cumsum([0,*GC[:-1]]).astype(np.uint32);l.session_bake_offline_grab(ss,_d(m),_d(w),_d(fi),nf,gt(GT),len(GT),_d(O),_d(C),_d(oq),P,b.by(st))
  else:l.session_bake_offline(ss,_d(m),_d(w),_d(fi),nf,_d(oq),P,b.by(st))
  rg,tw,ad=pc()-t2,pc(),arm.animation_data_create()
  act,pbs,fl,ol=ad.action if ad.action is not None else bpy.data.actions.new(arm.name+"_miyura"),arm.pose.bones,z(2*nf),ob.tolist();fl[0::2]=Tt;fcs=act.fcurves;mc=set(act.get("miyura_mc",()))
  ch=[("rotation_quaternion",oq.T,4)]
  if p.bake_loc:ch+=[("location",op.T,3)]
  for si,bi in enumerate(ol):
   pb=pbs[bi];pb.rotation_mode,nm="QUATERNION",pb.name
   if p.mute_cons:
    for j,cn in enumerate(pb.constraints):
     if not cn.mute:cn.mute=True;mc.add(f"{nm}\t{j}")
   for a,cl,nx in ch:
    pth=f'pose.bones["{nm}"].{a}'
    for ax in range(nx):
     fc=fcs.find(pth,index=ax) or fcs.new(pth,index=ax,action_group=nm);pt=fc.keyframe_points
     pt.clear();fl[1::2]=cl[si*nx+ax];pt.add(nf);pt.foreach_set("co",fl);G and pt.foreach_set("interpolation",[1]*nf);fc.update()
  ad.action=act;act["miyura"],act["miyura_loc"],act["miyura_mc"]=[pbs[i].name for i in ol],int(p.bake_loc or act.get("miyura_loc",0)),sorted(mc)
  em,gm,rm=ev*1e3,(gl+pc()-tw)*1e3,rg*1e3
  print(f"Miyura [{cnt.built}ch,{no}bx{nf}f] eval={em:.2f}ms glue={gm:.2f}ms rig={rm:.2f}ms max_fk_pos_error={st.err:.6f} substeps={st.sub} resets={st.rst}",flush=True)
  return {"n_chains":cnt.built,"n_bones":no,"n_frames":nf,"t_blender_ms":em,"t_glue_ms":gm,"t_rig_ms":rm,"max_fk_pos_error":st.err,"stats":st,"counts":cnt}
 finally:l.session_destroy(ss);l.destroy(c)
