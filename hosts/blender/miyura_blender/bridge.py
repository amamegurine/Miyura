# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
import ctypes as ct,os,shutil,time,numpy as np
OK,FFLAG_TURB,FFLAG_TS,by=0,2,4,ct.byref
_T={k:getattr(ct,"c_"+v) for k,v in zip("uiqfdzspc","uint32 int32 int64 float double size_t char_p void_p char".split())}
ns=lambda c:(o:=c(),setattr(o,"struct_size",ct.sizeof(c)))[0]
u32=lambda*a:(_T["u"]*len(a))(*a)
for _i in "RigErr|+code,_:c*32,msg:s,_:c*344;BoneEntry|n:s,l:z,p:i,f;SkelDesc|+n,b:p,rm:p,hd:p,tl:p;ChainInfo|+_,root:i,_:i*4,skip,src,rule:i,_:i*2,preset:i,_:u*2,nodes,_:i,flags;SelInfo|+ec,kept,dm,do,da,dt,dp,emp,_;ColliderPrim|sh,a,b,g,im,s,r:d,pa:d*3,pb:d*3;WorldColliderPrim|a,g,im,s,sh,f,fr:d,dm:d*3,wm:d*16,rb:d*16;PhysBody|bone,kind,shape,group,im,f,sz:d*3,wm:d*16,rb:d*16;PhysJoint|a,b;X2Opts|+f,st:f,ms:f;MeshFitIn|+n,pos:p,pb:p,wo:p,wb:p,w:p,mi:p;MeshFitOpts|+f,mv,g,im,_,rq:f,eq:f,mw:f,mbl:f,mr:f,rm:f;X4Prim|k,a,b,g,im,f,ra:d,rb:d,pa:d*3,pb:d*3;Ground|+f,pt:d*3,n:d*3,m:d;MeshFitInfo|+ok,vc,us,_:u*3,fit,_:u*2,se,ss,sf,_;ModelCounts|+bc,cc,col,ch,built,skip,tn,tt,ep,cb,ob,ov,hv,stg,x9,c3c,c3n,c3s,c3k;ParamInfo|+s,t,tier,g,o,_,f,mn:f,mx:f,df:f,_;SessionCfg|+rm,tp,sub,fps:f,fs:f,vs:f,td:f,ta:f,disc,si,ms,hc,ts:f,insp,fl;SessionInfo|+sch,tn,_,nb,no,_:c*104;FrameInfo|+f,i:q,dt:f,ts:f,w:f*3,bw:f;FI2|+f,i:q,dt:f,ts:f,w:f*3,bw:f,mco:f,cff;ClassifyRes|+m,ri:i,_:i,_,_,_,_:i,np,_:i,_,_;FrameStats|+err:f,ch:i,sub,rst,_:u*3;AssetExp|+f;AssetImp|+f,rw:f,rf:f;AssetInfo|+mode,pv,am,an,ch,cb,ob,ext,rw,rd:f,f,_:u*4;PhysRigInfo|+act,nb,nj,nd,ns,ni,nm,f,_;ExtInfo|+id,v,impl,nf,_,key:c*8;DynCol|t,r:f,fr:f,_,pa:d*3,pb:d*3;Grab|bone,f,pos:d*3,w:f,mp:f;X2Link|a,b,fd,pc,st:f,ms:f;CompRef|ch,nd;OrientRef|+f,t:u*15;X4Cont|+f,m:f,_;ChTgt|+tc:i,gate,bt:i,gated,_;HingeV|ch,nd,ax,_,ra:f,mn:f,mx:f,wd;Prefl|ch,nd,col,dp:f;C3E|ch,nd,fl,f2,_:f*15;MFE|bone,st,vc,sh,r:f,_:f*6,_;SelE|col,st,dist:f,_".split(";"):
 _n,_,_s=_i.partition("|");_d=("struct_size,"+_s[1:]) if _s[0]=="+" else _s
 globals()[_n]=type(_n,(ct.Structure,),{"_fields_":[(k,_T[a[0]]*int(a[1]) if len(a:=(v or "u").split("*"))>1 else _T[a[0]]) for t in _d.split(",") for k,_,v in (t.partition(":"),)]})
FRAME_INFO_DTYPE=np.dtype(FrameInfo)
_APIS="create:p|destroy:p|load_rules:psz*|load_^s:psz*|query_counts:pp|@rule_+:puuupzp!|@host_^:up|#host_convention:pp*|load_skeleton:pp*|suggest_candidates:p|@suggestion:pup|#candidates:ppu*|discover_~s:p*|group_~s:p|@~_?:pup|@~_bones:pupzp!|classify_name:pszp|#~_group:pui|#~_^:pui|#~_collision_enabled:puu|manual_add_~_root:pu|manual_remove_~_root:pu|#%_prims:ppu*|#x4_prims:ppu*|add_world_%_prims:ppu*|#skin:pp*|#armature_world:ppu*|mesh_fit_options_default:p|fit_mesh_%s:ppp*|@mesh_fit_?:pp|@%_source:pup|set_physics_rig:ppupuu*|physics_rig_auto_x2:ppu*|select_%s:pp*|@selection_?:pup|run_preflight:pu*|build_model:pp*|query_model_counts:pp|auto_x2_for_^:pszpu*|auto_target_~s:pszp*|&_count:!|@&_?:up|@&_+:uupzp!|@^_+:puupzp!|#^_&:puszpu*|@^_&:puszpupp|export_^s:ppzp!|#extension_&:puszpu*|$_config_default:p|$_create:ppp*|$_destroy:p|$_query_?:pp|$_@output_bones:ppzp!|$_step_online:ppppppp*|$_bake_offline:ppppuppp*|$_update_&s:pp*|$_#ground:pp*|$_@ground:pp*|export_asset:pppzpp!|asset_import_options_default:p|load_asset:pszp*|@asset_?:pp!|#world_up:pp*|@physics_rig_?:pp!|#~_filter:puuu|$_#deferred_warmup:pu*|extension_count:!|@extension_?:up|@hinge_violations:ppzp!|@preflight_entries:ppzp!|@c3_screen:ppzp!|@mesh_fit_entries:ppzp!|@selection_entries:pupzp!|#extension_enabled:puu*|#~_target:pui*|@~_target:pup*|#%_node_mask:puuq*|@%_node_mask:puup!|#~_companions:puupu*|@~_companions:puupzp!|auto_x4_containment:pup*|#x2_links:ppu*|@x2_links:ppzp!|suggest_x2_links:pppzp!|@x2_rest_distances:ppzp!|#~_reference_bones:ppu*|@~_reference_bones:ppzp!|suggest_~_reference_bones:ppzp!|#node_orient_ref:puup*|@node_orient_ref:puupp!|$_#grab_targets:ppu*|$_bake_offline_grab:ppppupuppppp*|$_#dynamic_%s:ppupu*|$_#node_forces:ppu*|$_#~_frame_flags:piu*|$_@~_frame_flags:pup*|$_#~_move_cancel_override:pif*|$_warmup:ppppu*|$_@deferred_warmup:pp*|$_read_core_frame_stats:pipu*|@x4_selection:pupzp!|@model_extensions:ppzp!|$_@extensions:ppzp!|@extension_&:puszpup!"
_LIBS,_META,_op={},{},os.path
_K=_op.dirname(_op.abspath(__file__))
_pkg=lambda p,q:f"{_K}/{p}" if _op.exists(f"{_K}/{p}") else _op.abspath(f"{_K}/../../../{q}")
default_presets_dir=lambda:_op.dirname(_pkg("presets/naming_rules.json","rig/presets/naming_rules.json"))
pid=lambda s:s.translate({46:95,91:95,93:None})
default_dll_path=lambda:os.getenv("MIYURA_DLL") or os.getenv("MIYURA_RIG_DLL") or _pkg("lib/miyura.dll","build/msvc/Release/miyura.dll")
def rd(p):
 with open(p,"rb") as f:return f.read()
class RigError(RuntimeError):
 def __init__(s,st,e=None):s.status,s.code=st,(e.code if e else 0);super().__init__(e.msg.decode() if e and e.msg else st)
def ck(st,e=None):
 if st:raise RigError(st,e)
def qbuf(fn,tp,*a):
 n=_T["z"](0)
 if (st:=fn(*a,None,0,by(n))) not in (OK,8):ck(st)
 if tp is _T["c"]:v=n.value+1;b=ct.create_string_buffer(v);ck(fn(*a,b,v,by(n)));return b.value.decode()
 return list(arr) if n.value and (arr:=(tp*n.value)(),ck(fn(*a,by(arr),n.value,by(n)))) else []
def _cache(s):
 for d in [os.getenv(k) for k in ("TEMP","TMP","LOCALAPPDATA")]+[_op.dirname(s)]:
  if d and _op.isdir(d):
   try:c=f"{d}/miyura_rig_cache";os.makedirs(c,511,1);open(f"{c}/.w","w").close();return c
   except OSError:pass
def load_lib(dll=""):
 if (s:=_op.abspath(dll or default_dll_path())) in _LIBS:return _LIBS[s]
 st=os.stat(s);c=_cache(s);t=f"{c}/miyura_{st.st_mtime_ns}_{st.st_size}.dll"
 if not _op.exists(t):
  for f in os.listdir(c):
   if f.startswith("miyura_") and f!=_op.basename(t):
    try:time.time()-os.stat(g:=f"{c}/{f}").st_mtime>3600 and os.remove(g)
    except OSError:pass
  shutil.copyfile(s,w:=f"{t}.{os.getpid()}");os.replace(w,t)
 lib=_LIBS[s]=ct.CDLL(t)
 def _s(a):
  for k,v in zip("$@#~^&%?+","session get_ set_ chain preset param collider info text".split()):a=a.replace(k,v)
  return a.split("|")
 for it in _s(_APIS):
  nm,sg=it.split(":");m=sg[-1] if sg[-1] in "!*" else "";fn=getattr(lib,f"miyura_rig_{nm}")
  fn.restype,fn.argtypes=_T["u" if nm.endswith("_count") else "i"],[_T[c] for c in (sg[:-1] if m else sg)]+([_T["p"]] if m=="*" else [])
  setattr(lib,nm,fn if m=="!" else (lambda*a,f=fn:ck(f(*a,by(e:=ns(RigErr))),e)) if m=="*" else (lambda*a,f=fn:ck(f(*a))))
 return lib
get_param_meta=lambda l="":_META.setdefault(id(l:=load_lib(l) if isinstance(l,str) else l),tuple(((p:=ns(ParamInfo)),l.get_param_info(i,by(p))) and (p,*(qbuf(l.get_param_text,_T["c"],i,k) for k in (1,2,5,4))) for i in range(l.param_count())))
