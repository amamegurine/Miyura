# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
from . import bridge as b,sampling as sp
by,ns,_g,_q,_T=b.by,b.ns,getattr,b.qbuf,b._T
def _n(f,*a):n=b._T["z"](0);f(*a,None,0,by(n));return n.value
def extensions(l):
 x=ns(b.ExtInfo);return [(l.get_extension_info(i,by(x)),x.key.decode(),x.id,x.v,x.impl,x.nf)[1:] for i in range(l.extension_count())]
def report(l,c):
 r={k:_n(f,c) for k,f in (("hinge_violations",l.get_hinge_violations),("preflight_entries",l.get_preflight_entries),("c3_screen",l.get_c3_screen),("mesh_fit_entries",l.get_mesh_fit_entries))}
 mc=ns(b.ModelCounts);l.query_model_counts(c,by(mc));r["selection_entries"]=sum(_n(l.get_selection_entries,c,i) for i in range(mc.ch))
 pi=ns(b.PhysRigInfo);l.get_physics_rig_info(c,by(pi));r["pmx"]={k:_g(pi,k) for k in ("act","nb","nj","nd","ns","ni","nm")}
 r.update(chains=mc.ch,built=mc.built,colliders=mc.col,ext=extensions(l));return r
def run(cb,p):
 l=b.load_lib(p.dll_path);c,*_=sp.build_pipeline(l,cb.object,p)
 try:return report(l,c)
 finally:l.destroy(c)
def details(l,c,p,nms,s=None,k=20):
 """Read-only diagnostic lines (counts, the first k entries of each list, per-chain read-backs, session read-backs)."""
 r,E,mc,U=report(l,c),sp._ex(p),ns(b.ModelCounts),_T["u"];l.query_model_counts(c,by(mc));L=[" ".join(f"{x}={r[x]}" for x in ("chains","built","colliders","hinge_violations","preflight_entries","c3_screen","mesh_fit_entries","selection_entries")),f"x9_skipped={mc.x9} c3_clamped={mc.c3c} c3_near={mc.c3n} pmx={r['pmx']}"]
 for nm,f,t,fm in (("hinge",l.get_hinge_violations,b.HingeV,lambda e:f"ch{e.ch} n{e.nd} ax{e.ax} rest={e.ra:.3f} [{e.mn:.3f},{e.mx:.3f}]"),("preflight",l.get_preflight_entries,b.Prefl,lambda e:f"ch{e.ch} n{e.nd} col{e.col} {e.dp*1e3:.1f}mm"),("c3",l.get_c3_screen,b.C3E,lambda e:f"ch{e.ch} n{e.nd} flags={e.fl:#x}"),("meshfit",l.get_mesh_fit_entries,b.MFE,lambda e:f"{nms[e.bone]} st{e.st} v{e.vc} r={e.r*1e3:.1f}mm")):
  q=_q(f,t,c);L+=[f"[{nm}] "+fm(e) for e in q[:k]]+[f"[{nm}] +{len(q)-k}"]*(len(q)>k)
 ch=sp._chains(l,c)[1];ri={nms[f.root]:i for i,f in enumerate(ch)};sg,rb=_q(l.suggest_chain_reference_bones,_T["i"],c),_q(l.get_chain_reference_bones,_T["i"],c);nb=lambda v:nms[v] if 0<=v<len(nms) else "-"
 for i,f in enumerate(ch[:k*2]):
  t=ns(b.ChTgt);l.get_chain_target(c,i,by(t));L.append(f"[chain{i}] {nms[f.root]} nodes={f.nodes} target={t.tc}->{t.bt}{' gated'*t.gated} x4={len(_q(l.get_x4_selection,U,c,i))} sel={len(_q(l.get_selection_entries,b.SelE,c,i))} ref={nb(rb[i] if i<len(rb) else -1)}/{nb(sg[i] if i<len(sg) else -1)}")
 for r0,d in E.get("nmask",{}).items():
  for ci in d:m=_T["q"]();l.get_collider_node_mask(c,ri[r0],int(ci),by(m));L.append(f"[nmask] {r0} col{ci}={m.value:#x}")
 for r0,d in E.get("comp",{}).items():L+=[f"[comp] {r0}:{nd} {[(x.ch,x.nd) for x in _q(l.get_chain_companions,b.CompRef,c,ri[r0],int(nd))]}" for nd in d]
 for r0,d in E.get("orient",{}).items():
  for nd in d:o,z=ns(b.OrientRef),U();l.get_node_orient_ref(c,ri[r0],int(nd),by(o),by(z));L.append(f"[orient] {r0}:{nd} set={z.value} {list(o.t)}")
 L.append(f"[x2] {[(x.a,x.b,x.fd,x.pc,round(x.st,3),round(x.ms,3)) for x in _q(l.get_x2_links,b.X2Link,c)]} rest={len(_q(l.get_x2_rest_distances,_T['f'],c))}")
 sc={};u=U()
 for i in range(mc.col):l.get_collider_source(c,i,by(u));sc[u.value]=sc.get(u.value,0)+1
 v=(_T["f"]*16)();L+=[f"[ext] model={_q(l.get_model_extensions,U,c)} sources={sc}"]+[f"[ext] {nm}={list(v[:u.value])}" for m,nm,*_ in b.get_param_meta(l) if m.f&16 and not l.get_extension_param(c,int(nm[1:nm.index('.')]),e:=nm.split('.',1)[1].encode(),len(e),v,16,by(u))]
 if s:
  try:
   g=ns(b.Ground);l.session_get_ground(s,by(g));l.session_get_deferred_warmup(s,by(u));L.append(f"[session] ground={g.f} z={g.pt[2]:.4f} m={g.m:.4f} deferred_warmup={u.value} ext={_q(l.session_get_extensions,U,s)}")
   mc.ch and (l.session_get_chain_frame_flags(s,0,by(u)),L.append(f"[session] chain0_frame_flags={u.value}"))
   cs=(U*52)();l.session_read_core_frame_stats(s,-1,cs,208);L.append(f"[core] steps={cs[3]} hits={list(cs[8:17])} residual_mask={cs[18]:#x} conflicts={cs[19]}")
  except b.RigError as e:L.append(f"[session] {e}")
 return L
def run_details(cb,p):
 from . import preview as pv
 if pv.is_active():S=pv._S;return details(S["l"],S["c"][0],p,[x.name for x in cb.object.data.bones],S["c"][1])
 l=b.load_lib(p.dll_path);c,nms,*_=sp.build_pipeline(l,cb.object,p)
 try:return details(l,c,p,nms)
 finally:l.destroy(c)
