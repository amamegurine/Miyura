# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
import bpy
from . import bridge as b,sampling as sp
by,ns,_g,_ab=b.by,b.ns,getattr,lambda p:bpy.path.abspath(p)
def export(cb,p,path,hexf=0,src=1):
 l=b.load_lib(p.dll_path);c,*_=sp.build_pipeline(l,cb.object,p)
 try:
  o,n,e=b.AssetExp(8,int(bool(hexf))|2*(not src)),b._T["z"](0),ns(b.RigErr);l.export_asset(c,by(o),None,0,by(n),None)
  t=b.ct.create_string_buffer(k:=n.value+1);b.ck(l.export_asset(c,by(o),t,k,by(n),by(e)),e)
  with open(_ab(path),"wb") as f:f.write(t.raw[:n.value])
  return n.value
 finally:l.destroy(c)
def load(l,a,p,*_):
 c=sp._tp();l.create(by(c))
 try:
  hc=(sp._tu*34)(136);l.get_host_preset(0,hc);l.set_host_convention(c,hc);sp.read_arm_world(a,aw:=sp._em(16));l.set_armature_world(c,aw.ctypes.data,0)
  bs=a.data.bones;n=len(bs);rm,hd,tl=(sp._em(n*k) for k in (16,3,3))
  for k,v in (("matrix",rm),("head",hd),("tail",tl)):bs.foreach_get(k+"_local",v)
  nms=[x.name for x in bs];ix={s:i for i,s in enumerate(nms)}
  be=(b.BoneEntry*n)(*(((e:=s.encode()),len(e),ix[x.parent.name] if x.parent else -1,0) for s,x in zip(nms,bs)))
  l.load_skeleton(c,by(b.SkelDesc(40,n,b.ct.addressof(be),*(q.ctypes.data for q in (rm,hd,tl)))))
  E=sp._ex(p);d=b.rd(_ab(E["asset"]));o=ns(b.AssetImp);l.asset_import_options_default(by(o));o.f|=int(bool(E.get("arm",0)))
  l.load_asset(c,d,len(d),by(o));mc=ns(b.ModelCounts);l.query_model_counts(c,by(mc))
  return c,nms,mc,[],mc.col
 except Exception:l.destroy(c);raise
def info(l,c):
 i=ns(b.AssetInfo);l.get_asset_info(c,by(i));return {k:_g(i,k) for k in ("mode","pv","am","an","ch","cb","ob","ext","rw","rd","f")}
