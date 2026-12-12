# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""Miyura C ABI 的 ctypes 绑定（宿主薄层，不含任何求解逻辑）。

【已冻结】本脚本只作历史对照，不再维护、不接新功能；正式宿主是 hosts/blender/miyura_blender 插件。

结构体布局逐字段对应 include/miyura/miyura.h；模块加载时核对大小与偏移。
不依赖 Blender，可以单独运行自测：

    python hosts/blender/miyura_ctypes.py [path/to/miyura_kernel.dll]
"""
import ctypes as C
import math
import os
import shutil
import sys
import tempfile

# ---------------------------------------------------------------- 常量
OK = 0
STATUS_NAMES = {
    0: 'OK', 1: 'NULL_POINTER', 2: 'INVALID_STRUCT_SIZE', 3: 'UNSUPPORTED_VERSION',
    4: 'UNKNOWN_FLAG_OR_ENUM', 5: 'INVALID_ARGUMENT', 6: 'INVALID_DOMAIN', 7: 'DEGENERATE_TOPOLOGY',
    8: 'INVALID_TOPOLOGY_REF', 9: 'LIMIT_EXCEEDED', 10: 'BUFFER_TOO_SMALL', 11: 'INVALID_STATE_BLOB',
    12: 'INSTANCE_IN_USE', 13: 'DUPLICATE_HANDLE', 14: 'INCOMPATIBLE_FP_ENV', 15: 'NON_FINITE_COMPUTATION',
    16: 'INTERNAL',
}
COMPUTE_MODE_SINGLE_CHAIN_ONLY = 1
RESET_NONE, RESET_SAVED_POSE, RESET_POSE_LIST = 0, 1, 2
TIME_POLICY_MANUAL_ONLY = 1
TIME_POLICY_FIXED_SUBSTEP_INTERP = 2
BONE_ID_NONE = 0xFFFFFFFF


class MiyuraError(RuntimeError):
    def __init__(self, where, code):
        super().__init__('%s failed: %s (%d)' % (where, STATUS_NAMES.get(code, '?'), code))
        self.code = code


# ----------------------------------------------------------------
class Vec3(C.Structure):
    _fields_ = [('x', C.c_float), ('y', C.c_float), ('z', C.c_float)]


class Mat4x4(C.Structure):
    _fields_ = [('m', C.c_float * 16)]


class BoneTransform(C.Structure):
    _fields_ = [('bone_id', C.c_uint32), ('transform', Mat4x4)]


class GroundRect(C.Structure):
    _fields_ = [('x_min', C.c_float), ('z_min', C.c_float), ('dx', C.c_float), ('dz', C.c_float),
                ('y_in', C.c_float), ('y_out', C.c_float)]


class CompanionRef(C.Structure):
    _fields_ = [('chain_index', C.c_uint32), ('node_index', C.c_uint32)]


class NodeRef(C.Structure):
    _fields_ = [('chain_index', C.c_uint32), ('node_index', C.c_uint32), ('is_terminal', C.c_uint8),
                ('reserved', C.c_uint8 * 3)]


class OrientRefDesc(C.Structure):
    _fields_ = [('enabled', C.c_uint8), ('reserved', C.c_uint8 * 3), ('target_n', NodeRef), ('target_u', NodeRef),
                ('target_d', NodeRef), ('target_l', NodeRef), ('target_r', NodeRef), ('local_correction', Mat4x4)]


class ResetPose(C.Structure):
    _fields_ = [('local_position', Vec3), ('local_velocity', Vec3)]


class ExtensionVersion(C.Structure):
    _fields_ = [('extension_id', C.c_uint32), ('version', C.c_uint32)]


class StaticCollider(C.Structure):
    _fields_ = [('type', C.c_uint32), ('bone_id_a', C.c_uint32), ('bone_id_b', C.c_uint32), ('radius', C.c_float),
                ('point_a', Vec3), ('point_b', Vec3)]


class DynamicCollider(C.Structure):
    _fields_ = [('type', C.c_uint32), ('radius', C.c_float), ('friction', C.c_float), ('point_a', Vec3),
                ('point_b', Vec3)]


# ----------------------------------------------------------------
class VersionInfo(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('abi_major', C.c_uint16), ('abi_minor', C.c_uint16),
                ('supported_profile_count', C.c_uint32), ('supported_extension_count', C.c_uint32),
                ('supported_profiles', C.POINTER(C.c_uint32)), ('supported_extensions', C.POINTER(ExtensionVersion)),
                ('build_id', C.c_char_p)]


class InstanceLayout(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('chain_count', C.c_uint32), ('external_parent_count', C.c_uint32),
                ('collision_bone_count', C.c_uint32), ('total_node_count', C.c_uint32),
                ('total_terminal_count', C.c_uint32), ('state_bytes', C.c_uint32), ('reserved', C.c_uint32)]


class TimeAdapterConfig(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('policy', C.c_uint32), ('ref_frame_rate_hz', C.c_float),
                ('fixed_step_ref_frames', C.c_float), ('max_substeps', C.c_uint32),
                ('max_variable_step_ref_frames', C.c_float), ('teleport_distance_threshold', C.c_float),
                ('teleport_angle_threshold_rad', C.c_float)]


class ExtensionSelection(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('extension_id', C.c_uint32), ('version', C.c_uint32),
                ('params_bytes', C.c_uint32), ('params', C.c_void_p)]


class NodeDesc(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('rest_length', C.c_float), ('collision_radius', C.c_float),
                ('weight', C.c_float), ('inertia_cancel', C.c_float), ('rest_local_target', Vec3),
                ('directional_force_mag', C.c_float), ('directional_force_scale', C.c_float),
                ('hinge_min', C.c_float * 2), ('hinge_max', C.c_float * 2), ('rotation_axis_order', C.c_uint8),
                ('reserved', C.c_uint8 * 3), ('companion_count', C.c_uint32),
                ('companions', C.POINTER(CompanionRef)), ('orient_ref', OrientRefDesc)]


class ChainDesc(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('has_external_parent', C.c_uint8), ('collision_mode', C.c_uint8),
                ('compute_mode', C.c_uint8), ('first_pass_priority', C.c_uint8),
                ('stage_a_refresh_matrices', C.c_uint8), ('has_terminal_bone', C.c_uint8),
                ('reserved0', C.c_uint8 * 2), ('parent_ref', NodeRef), ('node_count', C.c_uint32),
                ('target_chain_index', C.c_int32), ('root_radius', C.c_float), ('terminal_length', C.c_float),
                ('local_root_offset', Vec3), ('base_root_rotation', Vec3), ('init_root_rotation', Vec3),
                ('directional_force_dir_local', Vec3), ('gravity', C.c_float), ('stiffness', C.c_float),
                ('wind_coeff', C.c_float), ('chain_friction', C.c_float), ('air_resistance', C.c_float),
                ('wetness', C.c_float), ('move_cancel', C.c_float), ('primary_collider_count', C.c_uint32),
                ('secondary_env_collider_count', C.c_uint32), ('reserved1', C.c_uint32),
                ('nodes', C.POINTER(NodeDesc)), ('primary_colliders', C.POINTER(StaticCollider)),
                ('secondary_env_colliders', C.POINTER(StaticCollider))]


class ModelDesc(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('chain_count', C.c_uint32), ('chains', C.POINTER(ChainDesc))]


class InstanceConfig(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('profile_version', C.c_uint32), ('run_mode', C.c_uint32),
                ('extension_count', C.c_uint32), ('model', C.POINTER(ModelDesc)),
                ('extensions', C.POINTER(ExtensionSelection)), ('time_adapter', TimeAdapterConfig)]


class ChainFrameControl(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('scale', Vec3), ('wind_override', Vec3),
                ('has_wind_override', C.c_uint8), ('reset_mode', C.c_uint8), ('enable_secondary_env', C.c_uint8),
                ('skip_static_collision', C.c_uint8), ('move_cancel_override', C.c_float),
                ('ground_rect', GroundRect), ('dynamic_collider_offset', C.c_uint32),
                ('dynamic_collider_count', C.c_uint32), ('reset_pose_count', C.c_uint32),
                ('reset_poses', C.POINTER(ResetPose)), ('node_external_forces', C.POINTER(Vec3))]


class FrameInput(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('pause', C.c_uint8), ('skip', C.c_uint8), ('reserved', C.c_uint8 * 2),
                ('frame_index', C.c_uint64), ('dt', C.c_float), ('role_wind', Vec3),
                ('external_parent_count', C.c_uint32), ('chain_count', C.c_uint32),
                ('collision_bone_count', C.c_uint32), ('dynamic_collider_count', C.c_uint32),
                ('external_parent_transforms', C.POINTER(Mat4x4)), ('chains', C.POINTER(ChainFrameControl)),
                ('collision_bones', C.POINTER(BoneTransform)), ('dynamic_colliders', C.POINTER(DynamicCollider))]


class WarmupInput(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('role_wind', Vec3), ('external_parent_count', C.c_uint32),
                ('chain_count', C.c_uint32), ('collision_bone_count', C.c_uint32),
                ('dynamic_collider_count', C.c_uint32), ('external_parent_transforms', C.POINTER(Mat4x4)),
                ('chains', C.POINTER(ChainFrameControl)), ('collision_bones', C.POINTER(BoneTransform)),
                ('dynamic_colliders', C.POINTER(DynamicCollider))]


class TimeAdvanceInput(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('pause', C.c_uint8), ('skip', C.c_uint8),
                ('force_teleport_reset', C.c_uint8), ('reserved0', C.c_uint8), ('role_wind', Vec3),
                ('external_parent_count', C.c_uint32), ('chain_count', C.c_uint32),
                ('collision_bone_count', C.c_uint32), ('dynamic_collider_count', C.c_uint32),
                ('reserved1', C.c_uint32), ('external_parent_transforms', C.POINTER(Mat4x4)),
                ('chains', C.POINTER(ChainFrameControl)), ('collision_bones', C.POINTER(BoneTransform)),
                ('dynamic_colliders', C.POINTER(DynamicCollider))]


class FrameOutput(C.Structure):
    _fields_ = [('struct_size', C.c_uint32), ('node_capacity', C.c_uint32), ('terminal_capacity', C.c_uint32),
                ('reserved', C.c_uint32), ('node_positions', C.POINTER(Vec3)),
                ('node_matrices_unscaled', C.POINTER(Mat4x4)), ('node_matrices_scaled', C.POINTER(Mat4x4)),
                ('terminal_matrices_unscaled', C.POINTER(Mat4x4)), ('terminal_matrices_scaled', C.POINTER(Mat4x4))]


# 的大小与关键偏移（与头文件静态断言一致）
_LAYOUT = {
    Vec3: 12, Mat4x4: 64, BoneTransform: 68, GroundRect: 24, CompanionRef: 8, NodeRef: 12, OrientRefDesc: 128,
    ResetPose: 24, ExtensionVersion: 8, StaticCollider: 40, DynamicCollider: 36, VersionInfo: 40,
    InstanceLayout: 32, TimeAdapterConfig: 32, ExtensionSelection: 24, NodeDesc: 200, ChainDesc: 152,
    ModelDesc: 16, InstanceConfig: 64, ChainFrameControl: 88, FrameInput: 80, WarmupInput: 64, TimeAdvanceInput: 72, FrameOutput: 56,
}
_OFFSETS = [
    (NodeDesc, 'orient_ref', 72), (NodeDesc, 'companions', 64), (ChainDesc, 'parent_ref', 12),
    (ChainDesc, 'node_count', 24), (ChainDesc, 'gravity', 88), (ChainDesc, 'move_cancel', 112),
    (ChainDesc, 'nodes', 128), (ChainDesc, 'secondary_env_colliders', 144), (InstanceConfig, 'time_adapter', 32),
    (ChainFrameControl, 'move_cancel_override', 32), (ChainFrameControl, 'ground_rect', 36),
    (ChainFrameControl, 'reset_poses', 72), (ChainFrameControl, 'node_external_forces', 80),
    (FrameInput, 'frame_index', 8), (FrameInput, 'dt', 16), (FrameInput, 'external_parent_transforms', 48),
    (FrameInput, 'dynamic_colliders', 72), (FrameOutput, 'node_positions', 16),
    (FrameOutput, 'terminal_matrices_scaled', 48), (VersionInfo, 'build_id', 32),
]


def check_layout():
    for t, size in _LAYOUT.items():
        if C.sizeof(t) != size:
            raise AssertionError('%s size %d != %d' % (t.__name__, C.sizeof(t), size))
    for t, field, off in _OFFSETS:
        if getattr(t, field).offset != off:
            raise AssertionError('%s.%s offset %d != %d' % (t.__name__, field, getattr(t, field).offset, off))


check_layout()


# ---------------------------------------------------------------- 加载
def load(dll_path):
    """加载核心库。先复制到临时目录再加载，避免宿主进程锁住构建目录里的 DLL。"""
    tmpdir = tempfile.mkdtemp(prefix='miyura_')
    local = os.path.join(tmpdir, os.path.basename(dll_path))
    shutil.copyfile(dll_path, local)
    lib = C.CDLL(local)
    S = C.c_int32
    sig = {
        'miyura_query_version': (S, [C.POINTER(VersionInfo)]),
        'miyura_create': (S, [C.POINTER(InstanceConfig), C.POINTER(C.c_void_p)]),
        'miyura_destroy': (S, [C.c_void_p]),
        'miyura_step': (S, [C.c_void_p, C.POINTER(FrameInput), C.POINTER(FrameOutput)]),
        'miyura_read_output': (S, [C.c_void_p, C.POINTER(FrameOutput)]),
        'miyura_query_instance_layout': (S, [C.c_void_p, C.POINTER(InstanceLayout)]),
        'miyura_warmup': (S, [C.c_void_p, C.POINTER(WarmupInput), C.c_uint32, C.POINTER(FrameOutput)]),
        'miyura_advance_time': (S, [C.c_void_p, C.c_float, C.POINTER(TimeAdvanceInput), C.POINTER(FrameOutput),
                                    C.POINTER(C.c_uint32)]),
        'miyura_query_state_size': (S, [C.c_void_p, C.POINTER(C.c_uint32)]),
        'miyura_save_state': (S, [C.c_void_p, C.c_void_p, C.c_uint32]),
        'miyura_load_state': (S, [C.c_void_p, C.c_void_p, C.c_uint32]),
        'miyura_compare_state': (S, [C.c_void_p, C.c_void_p, C.POINTER(C.c_uint8)]),
    }
    for name, (res, args) in sig.items():
        f = getattr(lib, name)
        f.restype = res
        f.argtypes = args
    return lib


def version_string(lib):
    info = VersionInfo()
    info.struct_size = C.sizeof(VersionInfo)
    st = lib.miyura_query_version(C.byref(info))
    if st != OK:
        raise MiyuraError('miyura_query_version', st)
    return 'ABI %d.%d, %s' % (info.abi_major, info.abi_minor, info.build_id.decode('utf-8'))


def mat_from_rows(rows):
    """4x4 行主序（平移在 [3, 7, 11]）的嵌套序列 → Mat4x4"""
    m = Mat4x4()
    for r in range(4):
        for c in range(4):
            m.m[4 * r + c] = rows[r][c]
    return m


def identity():
    return mat_from_rows([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])


class SingleChain:
    """一条外部父链的实例（M0：单链顺序管线、无碰撞、MANUAL_ONLY）。

    nodes: [(rest_length, radius, weight, rest_local_target(x, y, z)), ...]，共 N-1 项
    chain: dict，键为 ChainDesc 的浮点字段名（gravity、stiffness 等）与 local_root_offset、base_root_rotation
    """

    def __init__(self, lib, nodes, chain, colliders=(), time_policy=None):
        """colliders: 静态主碰撞体，每项 dict(type, bone_a, bone_b, radius, a, b)（a、b 为骨骼局部坐标）
        time_policy: None 表示 MANUAL_ONLY；或 dict(ref_frame_rate_hz, fixed_step_ref_frames, max_substeps)
        表示 FIXED_SUBSTEP_INTERP，配合 advance 使用"""
        self.lib = lib
        self.N = len(nodes) + 1
        self._nodes = (NodeDesc * len(nodes))()
        for i, (L, r, w, tgt) in enumerate(nodes):
            n = self._nodes[i]
            n.struct_size = C.sizeof(NodeDesc)
            n.rest_length = L
            n.collision_radius = r
            n.weight = w
            n.inertia_cancel = chain.get('inertia_cancel', 0.0)
            n.rest_local_target = Vec3(*tgt)
            n.hinge_min[0] = n.hinge_min[1] = -math.pi
            n.hinge_max[0] = n.hinge_max[1] = math.pi
        self._chain = (ChainDesc * 1)()
        c = self._chain[0]
        c.struct_size = C.sizeof(ChainDesc)
        c.has_external_parent = 1
        c.compute_mode = chain.get('compute_mode', COMPUTE_MODE_SINGLE_CHAIN_ONLY)
        c.collision_mode = chain.get('collision_mode', 0)  # 非 0 时须 compute_mode != 1，链走分阶段群组管线
        c.first_pass_priority = 1
        c.node_count = self.N
        c.target_chain_index = -1
        c.root_radius = chain.get('root_radius', 0.0)
        c.local_root_offset = Vec3(*chain.get('local_root_offset', (0.0, 0.0, 0.0)))
        c.base_root_rotation = Vec3(*chain.get('base_root_rotation', (0.0, 0.0, 0.0)))
        for k in ('gravity', 'stiffness', 'wind_coeff', 'chain_friction', 'air_resistance', 'wetness', 'move_cancel'):
            setattr(c, k, chain.get(k, 0.0))
        c.nodes = self._nodes
        self._colliders = (StaticCollider * max(1, len(colliders)))()
        for i, col in enumerate(colliders):
            sc = self._colliders[i]
            sc.type = col['type']
            sc.bone_id_a = col['bone_a']
            sc.bone_id_b = col.get('bone_b', BONE_ID_NONE)
            sc.radius = col['radius']
            sc.point_a = Vec3(*col.get('a', (0.0, 0.0, 0.0)))
            sc.point_b = Vec3(*col.get('b', (0.0, 0.0, 0.0)))
        c.primary_collider_count = len(colliders)
        if colliders:
            c.primary_colliders = self._colliders
        self.bone_ids = sorted({col['bone_a'] for col in colliders} |
                               {col['bone_b'] for col in colliders if col['type'] in (2, 4)})
        self._bones = (BoneTransform * max(1, len(self.bone_ids)))()
        self._model = ModelDesc(C.sizeof(ModelDesc), 1, self._chain)
        self._cfg = InstanceConfig()
        self._cfg.struct_size = C.sizeof(InstanceConfig)
        self._cfg.profile_version = 1
        self._cfg.model = C.pointer(self._model)
        self._cfg.time_adapter.struct_size = C.sizeof(TimeAdapterConfig)
        ta = self._cfg.time_adapter
        if time_policy is None:
            ta.policy = TIME_POLICY_MANUAL_ONLY
        else:
            ta.policy = TIME_POLICY_FIXED_SUBSTEP_INTERP
            ta.ref_frame_rate_hz = time_policy['ref_frame_rate_hz']
            ta.fixed_step_ref_frames = time_policy.get('fixed_step_ref_frames', 1.0)
            ta.max_substeps = time_policy.get('max_substeps', 8)
        h = C.c_void_p()
        st = lib.miyura_create(C.byref(self._cfg), C.byref(h))
        if st != OK:
            raise MiyuraError('miyura_create', st)
        self.handle = h
        self.frame = 0
        self.pos = (Vec3 * self.N)()
        self.mu = (Mat4x4 * self.N)()
        self.ms = (Mat4x4 * self.N)()
        self.out = FrameOutput(C.sizeof(FrameOutput), self.N, 0, 0, self.pos, self.mu, self.ms, None, None)
        self._parent = (Mat4x4 * 1)()
        self._ctl = (ChainFrameControl * 1)()
        self._poses = (ResetPose * (self.N - 1))()

    def step(self, parent, dt=1.0, reset_local_positions=None, ground_y=-1000.0, bones=None, wind=(0.0, 0.0, 0.0)):
        """推进一帧。reset_local_positions 给出时以带列表重置把节点 1..N-1 安放到父空间局部位置。
        bones: {bone_id: Mat4x4}，必须恰好覆盖碰撞体引用的全部骨骼。"""
        self.frame += 1
        self._parent[0] = parent
        ctl = self._ctl[0]
        C.memset(C.byref(ctl), 0, C.sizeof(ctl))
        ctl.struct_size = C.sizeof(ChainFrameControl)
        ctl.scale = Vec3(1.0, 1.0, 1.0)
        ctl.ground_rect = GroundRect(-1e4, -1e4, 2e4, 2e4, ground_y, ground_y)
        if reset_local_positions is not None:
            for i, p in enumerate(reset_local_positions):
                self._poses[i] = ResetPose(Vec3(*p), Vec3(0.0, 0.0, 0.0))
            ctl.reset_mode = RESET_POSE_LIST
            ctl.reset_pose_count = self.N - 1
            ctl.reset_poses = self._poses
        fin = FrameInput()
        fin.struct_size = C.sizeof(FrameInput)
        fin.frame_index = self.frame
        fin.dt = dt
        fin.role_wind = Vec3(*wind)  # 世界空间风向量，乘链的 wind_coeff 后计入加速度
        fin.external_parent_count = 1
        fin.chain_count = 1
        fin.external_parent_transforms = self._parent
        fin.chains = self._ctl
        if self.bone_ids:
            for i, bid in enumerate(self.bone_ids):
                self._bones[i] = BoneTransform(bid, bones[bid])
            fin.collision_bone_count = len(self.bone_ids)
            fin.collision_bones = self._bones
        st = self.lib.miyura_step(self.handle, C.byref(fin), C.byref(self.out))
        if st != OK:
            self.frame -= 1
            raise MiyuraError('miyura_step', st)
        return self.pos, self.mu

    def warmup(self, parent, rounds, ground_y=-1000.0, bones=None):
        """立即预热：从初始姿态收敛 rounds 轮（屏蔽风），不递增帧号。"""
        self._parent[0] = parent
        ctl = self._ctl[0]
        C.memset(C.byref(ctl), 0, C.sizeof(ctl))
        ctl.struct_size = C.sizeof(ChainFrameControl)
        ctl.scale = Vec3(1.0, 1.0, 1.0)
        ctl.ground_rect = GroundRect(-1e4, -1e4, 2e4, 2e4, ground_y, ground_y)
        w = WarmupInput()
        w.struct_size = C.sizeof(WarmupInput)
        w.external_parent_count = 1
        w.chain_count = 1
        w.external_parent_transforms = self._parent
        w.chains = self._ctl
        if self.bone_ids:
            for i, bid in enumerate(self.bone_ids):
                self._bones[i] = BoneTransform(bid, bones[bid])
            w.collision_bone_count = len(self.bone_ids)
            w.collision_bones = self._bones
        st = self.lib.miyura_warmup(self.handle, C.byref(w), rounds, C.byref(self.out))
        if st != OK:
            raise MiyuraError('miyura_warmup', st)
        return self.pos, self.mu

    def _fill_ctl(self, ground_y, reset_local_positions=None):
        ctl = self._ctl[0]
        C.memset(C.byref(ctl), 0, C.sizeof(ctl))
        ctl.struct_size = C.sizeof(ChainFrameControl)
        ctl.scale = Vec3(1.0, 1.0, 1.0)
        ctl.ground_rect = GroundRect(-1e4, -1e4, 2e4, 2e4, ground_y, ground_y)
        if reset_local_positions is not None:
            for i, p in enumerate(reset_local_positions):
                self._poses[i] = ResetPose(Vec3(*p), Vec3(0.0, 0.0, 0.0))
            ctl.reset_mode = RESET_POSE_LIST
            ctl.reset_pose_count = self.N - 1
            ctl.reset_poses = self._poses

    def advance(self, parent, delta_seconds, reset_local_positions=None, ground_y=-1000.0, bones=None,
                wind=(0.0, 0.0, 0.0)):
        """时间适配层推进（FIXED_SUBSTEP_INTERP）：按真实秒数执行若干固定子步，输出插值结果。
        返回 (positions, matrices, substeps)。"""
        self._parent[0] = parent
        self._fill_ctl(ground_y, reset_local_positions)
        ti = TimeAdvanceInput()
        ti.struct_size = C.sizeof(TimeAdvanceInput)
        ti.role_wind = Vec3(*wind)
        ti.external_parent_count = 1
        ti.chain_count = 1
        ti.external_parent_transforms = self._parent
        ti.chains = self._ctl
        if self.bone_ids:
            for i, bid in enumerate(self.bone_ids):
                self._bones[i] = BoneTransform(bid, bones[bid])
            ti.collision_bone_count = len(self.bone_ids)
            ti.collision_bones = self._bones
        n = C.c_uint32(0)
        st = self.lib.miyura_advance_time(self.handle, delta_seconds, C.byref(ti), C.byref(self.out), C.byref(n))
        if st != OK:
            raise MiyuraError('miyura_advance_time', st)
        return self.pos, self.mu, n.value

    def save(self):
        """存档：返回 bytes"""
        size = C.c_uint32(0)
        st = self.lib.miyura_query_state_size(self.handle, C.byref(size))
        if st != OK:
            raise MiyuraError('miyura_query_state_size', st)
        buf = (C.c_uint8 * size.value)()
        st = self.lib.miyura_save_state(self.handle, buf, size.value)
        if st != OK:
            raise MiyuraError('miyura_save_state', st)
        return bytes(buf)

    def load(self, blob):
        buf = (C.c_uint8 * len(blob)).from_buffer_copy(blob)
        st = self.lib.miyura_load_state(self.handle, buf, len(blob))
        if st != OK:
            raise MiyuraError('miyura_load_state', st)

    def close(self):
        if self.handle:
            self.lib.miyura_destroy(self.handle)
            self.handle = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass


class MultiChain:
    """多链实例：全部链同一帧一起求解（需要群组特性时核心自动走分阶段群组管线）。

    chains: 链描述列表，链号即列表下标，每项 dict：
      nodes       [(rest_length, radius, weight, rest_local_target(x, y, z)), ...]，共 N−1 项
      parent      None 表示外部父链；(chain_index, node_index) 表示依附上游链的节点（须 chain_index < 本链号）
      target      目标链号（跨链目标球推斥，须小于本链号），默认 −1
      其余键      ChainDesc 的浮点字段（gravity、stiffness、air_resistance、wind_coeff、chain_friction、wetness、
                  move_cancel、root_radius）及 local_root_offset、base_root_rotation、collision_mode
    colliders: 静态主碰撞体，挂到每一条链上（每链至多 63 个）
    外部父变换按“外部父链的链号升序”紧凑排列。
    """

    def __init__(self, lib, chains, colliders=(), time_policy=None):
        self.lib = lib
        self.M = len(chains)
        if self.M == 0:
            raise ValueError('no chains')
        if len(colliders) > 63:
            raise ValueError('at most 63 colliders per chain')
        self.N = [len(ch['nodes']) + 1 for ch in chains]
        self.flat = []
        off = 0
        for n in self.N:
            self.flat.append(off)
            off += n
        self.total = off
        self.external = [c for c, ch in enumerate(chains) if ch.get('parent') is None]
        self._node_arrays = []
        self._chain = (ChainDesc * self.M)()
        self._colliders = (StaticCollider * max(1, len(colliders)))()
        for i, col in enumerate(colliders):
            sc = self._colliders[i]
            sc.type = col['type']
            sc.bone_id_a = col['bone_a']
            sc.bone_id_b = col.get('bone_b', BONE_ID_NONE)
            sc.radius = col['radius']
            sc.point_a = Vec3(*col.get('a', (0.0, 0.0, 0.0)))
            sc.point_b = Vec3(*col.get('b', (0.0, 0.0, 0.0)))
        for ci, ch in enumerate(chains):
            nodes = ch['nodes']
            arr = (NodeDesc * len(nodes))()
            for i, (L, r, w, tgt) in enumerate(nodes):
                n = arr[i]
                n.struct_size = C.sizeof(NodeDesc)
                n.rest_length = L
                n.collision_radius = r
                n.weight = w
                n.inertia_cancel = ch.get('inertia_cancel', 0.0)
                n.rest_local_target = Vec3(*tgt)
                n.hinge_min[0] = n.hinge_min[1] = -math.pi
                n.hinge_max[0] = n.hinge_max[1] = math.pi
            self._node_arrays.append(arr)
            c = self._chain[ci]
            c.struct_size = C.sizeof(ChainDesc)
            parent = ch.get('parent')
            if parent is None:
                c.has_external_parent = 1
            else:
                c.has_external_parent = 0
                c.parent_ref = NodeRef(parent[0], parent[1], 0)
            c.compute_mode = 0  # AUTO：有群组特性时进分阶段群组管线，否则单链顺序管线
            c.collision_mode = ch.get('collision_mode', 0)
            c.first_pass_priority = 1
            c.node_count = self.N[ci]
            c.target_chain_index = ch.get('target', -1)
            c.root_radius = ch.get('root_radius', 0.0)
            c.local_root_offset = Vec3(*ch.get('local_root_offset', (0.0, 0.0, 0.0)))
            c.base_root_rotation = Vec3(*ch.get('base_root_rotation', (0.0, 0.0, 0.0)))
            for k in ('gravity', 'stiffness', 'wind_coeff', 'chain_friction', 'air_resistance', 'wetness',
                      'move_cancel'):
                setattr(c, k, ch.get(k, 0.0))
            c.nodes = arr
            c.primary_collider_count = len(colliders)
            if colliders:
                c.primary_colliders = self._colliders
        self.bone_ids = sorted({col['bone_a'] for col in colliders} |
                               {col['bone_b'] for col in colliders if col['type'] in (2, 4)})
        self._bones = (BoneTransform * max(1, len(self.bone_ids)))()
        self._model = ModelDesc(C.sizeof(ModelDesc), self.M, self._chain)
        self._cfg = InstanceConfig()
        self._cfg.struct_size = C.sizeof(InstanceConfig)
        self._cfg.profile_version = 1
        self._cfg.model = C.pointer(self._model)
        ta = self._cfg.time_adapter
        ta.struct_size = C.sizeof(TimeAdapterConfig)
        if time_policy is None:
            ta.policy = TIME_POLICY_MANUAL_ONLY
        else:
            ta.policy = TIME_POLICY_FIXED_SUBSTEP_INTERP
            ta.ref_frame_rate_hz = time_policy['ref_frame_rate_hz']
            ta.fixed_step_ref_frames = time_policy.get('fixed_step_ref_frames', 1.0)
            ta.max_substeps = time_policy.get('max_substeps', 8)
        h = C.c_void_p()
        st = lib.miyura_create(C.byref(self._cfg), C.byref(h))
        if st != OK:
            raise MiyuraError('miyura_create', st)
        self.handle = h
        self.frame = 0
        self.pos = (Vec3 * self.total)()
        self.mu = (Mat4x4 * self.total)()
        self.ms = (Mat4x4 * self.total)()
        self.out = FrameOutput(C.sizeof(FrameOutput), self.total, 0, 0, self.pos, self.mu, self.ms, None, None)
        self._parents = (Mat4x4 * max(1, len(self.external)))()
        self._ctl = (ChainFrameControl * self.M)()
        self._poses = [(ResetPose * (n - 1))() for n in self.N]

    def _fill(self, parents, ground_y, resets, bones):
        """parents: 外部父链的父变换（按外部父链链号升序）；resets: None 或每链一项（None 或 N−1 个局部位置）"""
        if len(parents) != len(self.external):
            raise ValueError('expected %d external parent transforms' % len(self.external))
        for k, m in enumerate(parents):
            self._parents[k] = m
        for c in range(self.M):
            ctl = self._ctl[c]
            C.memset(C.byref(ctl), 0, C.sizeof(ctl))
            ctl.struct_size = C.sizeof(ChainFrameControl)
            ctl.scale = Vec3(1.0, 1.0, 1.0)
            ctl.ground_rect = GroundRect(-1e4, -1e4, 2e4, 2e4, ground_y, ground_y)
            if resets is not None and resets[c] is not None:
                for i, p in enumerate(resets[c]):
                    self._poses[c][i] = ResetPose(Vec3(*p), Vec3(0.0, 0.0, 0.0))
                ctl.reset_mode = RESET_POSE_LIST
                ctl.reset_pose_count = self.N[c] - 1
                ctl.reset_poses = self._poses[c]
        if self.bone_ids:
            for i, bid in enumerate(self.bone_ids):
                self._bones[i] = BoneTransform(bid, bones[bid])

    def _common(self, obj):
        obj.external_parent_count = len(self.external)
        obj.chain_count = self.M
        obj.external_parent_transforms = self._parents
        obj.chains = self._ctl
        if self.bone_ids:
            obj.collision_bone_count = len(self.bone_ids)
            obj.collision_bones = self._bones

    def step(self, parents, dt=1.0, resets=None, ground_y=-1000.0, bones=None, wind=(0.0, 0.0, 0.0)):
        self._fill(parents, ground_y, resets, bones)
        fin = FrameInput()
        fin.struct_size = C.sizeof(FrameInput)
        fin.frame_index = self.frame + 1
        fin.dt = dt
        fin.role_wind = Vec3(*wind)
        self._common(fin)
        st = self.lib.miyura_step(self.handle, C.byref(fin), C.byref(self.out))
        if st != OK:
            raise MiyuraError('miyura_step', st)
        self.frame += 1
        return self.pos, self.mu

    def warmup(self, parents, rounds, ground_y=-1000.0, bones=None):
        self._fill(parents, ground_y, None, bones)
        w = WarmupInput()
        w.struct_size = C.sizeof(WarmupInput)
        self._common(w)
        st = self.lib.miyura_warmup(self.handle, C.byref(w), rounds, C.byref(self.out))
        if st != OK:
            raise MiyuraError('miyura_warmup', st)
        return self.pos, self.mu

    def advance(self, parents, delta_seconds, resets=None, ground_y=-1000.0, bones=None, wind=(0.0, 0.0, 0.0)):
        self._fill(parents, ground_y, resets, bones)
        ti = TimeAdvanceInput()
        ti.struct_size = C.sizeof(TimeAdvanceInput)
        ti.role_wind = Vec3(*wind)
        self._common(ti)
        n = C.c_uint32(0)
        st = self.lib.miyura_advance_time(self.handle, delta_seconds, C.byref(ti), C.byref(self.out), C.byref(n))
        if st != OK:
            raise MiyuraError('miyura_advance_time', st)
        return self.pos, self.mu, n.value

    def close(self):
        if self.handle:
            self.lib.miyura_destroy(self.handle)
            self.handle = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass


# ---------------------------------------------------------------- 自测
def _selftest(dll):
    lib = load(dll)
    print(version_string(lib))
    N, L = 5, 0.1
    nodes = [(L, 0.02, 1.0, (L, 0.0, 0.0))] * (N - 1)
    chain = dict(gravity=0.004, stiffness=0.02, air_resistance=0.9, chain_friction=0.5, root_radius=0.02,
                 base_root_rotation=(0.0, 0.0, -1.5707964))

    def run():
        sc = SingleChain(lib, nodes, chain)
        tips = []
        for f in range(1, 301):
            a = 0.6 * math.sin(2 * math.pi * f / 60.0)
            tx = 0.15 * math.sin(2 * math.pi * f / 90.0)
            ca, sa = math.cos(a), math.sin(a)
            parent = mat_from_rows([[ca, -sa, 0, tx], [sa, ca, 0, 1.0], [0, 0, 1, 0], [0, 0, 0, 1]])
            rest = [(0.0, -L * k, 0.0) for k in range(1, N)] if f == 1 else None
            pos, _ = sc.step(parent, 1.0, rest)
            tips.append((pos[N - 1].x, pos[N - 1].y, pos[N - 1].z))
        sc.close()
        return tips

    a, b = run(), run()
    assert a == b, 'two runs differ'
    xs = [t[0] for t in a]
    print('300 frames x2 identical; tip x range [%+.4f, %+.4f]' % (min(xs), max(xs)))
    for f in (1, 30, 60, 90, 300):
        print('  frame %3d tip (%+.4f %+.4f %+.4f)' % ((f,) + a[f - 1]))

    # M4：60 轮预热后链从初始姿态收敛到父空间 -Y 方向悬垂
    sc = SingleChain(lib, nodes, chain)
    pos, _ = sc.warmup(mat_from_rows([[1, 0, 0, 0], [0, 1, 0, 1.0], [0, 0, 1, 0], [0, 0, 0, 1]]), 60)
    sc.close()
    print('warmup 60 rounds: tip (%+.4f %+.4f %+.4f)' % (pos[N - 1].x, pos[N - 1].y, pos[N - 1].z))
    assert abs(pos[N - 1].x) < 0.05 and pos[N - 1].y < 0.65

    # M5：固定子步 + 插值。场景 30 fps、参考帧率 60 Hz：每个场景帧 2 个子步
    up = mat_from_rows([[1, 0, 0, 0], [0, 1, 0, 1.0], [0, 0, 1, 0], [0, 0, 0, 1]])
    sc = SingleChain(lib, nodes, chain, time_policy=dict(ref_frame_rate_hz=60.0, max_substeps=8))
    counts = []
    for f in range(1, 31):
        rest = [(0.0, -L * k, 0.0) for k in range(1, N)] if f == 1 else None
        a = 0.6 * math.sin(2 * math.pi * f / 20.0)
        par = mat_from_rows([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 1.0], [0, 0, 1, 0],
                             [0, 0, 0, 1]])
        _, _, n = sc.advance(par, 1.0 / 30.0, rest)
        counts.append(n)
        if f == 15:
            blob = sc.save()  # M6：存档
    print('advance_time substeps per frame:', sorted(set(counts)))
    # M6：从第 15 帧的存档恢复到新实例，续跑后与原实例逐位相同
    sc2 = SingleChain(lib, nodes, chain, time_policy=dict(ref_frame_rate_hz=60.0, max_substeps=8))
    sc2.load(blob)
    sc.load(blob)
    for f in range(16, 31):
        a = 0.6 * math.sin(2 * math.pi * f / 20.0)
        par = mat_from_rows([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 1.0], [0, 0, 1, 0],
                             [0, 0, 0, 1]])
        p1, _, _ = sc.advance(par, 1.0 / 30.0)
        r1 = [(p1[k].x, p1[k].y, p1[k].z) for k in range(N)]
        p2, _, _ = sc2.advance(par, 1.0 / 30.0)
        r2 = [(p2[k].x, p2[k].y, p2[k].z) for k in range(N)]
        assert r1 == r2, 'restore mismatch at frame %d' % f
    assert sc.save() == sc2.save()
    sc.close()
    sc2.close()
    print('save/load: resumed run bitwise identical over 15 frames')

    # M1：在链中段旁放一个绑定在骨骼 7 上的静态球，节点应被推出球外
    col = [dict(type=1, bone_a=7, radius=0.08, a=(0.06, 0.8, 0.0))]
    sc = SingleChain(lib, nodes, chain, col)
    for f in range(1, 121):
        rest = [(0.0, -L * k, 0.0) for k in range(1, N)] if f == 1 else None
        pos, _ = sc.step(mat_from_rows([[1, 0, 0, 0], [0, 1, 0, 1.0], [0, 0, 1, 0], [0, 0, 0, 1]]),
                         1.0, rest, bones={7: identity()})
    dmin = min(math.dist((pos[k].x, pos[k].y, pos[k].z), (0.06, 0.8, 0.0)) for k in range(1, N))
    sc.close()
    print('static sphere: closest node distance %.4f (>= sphere + node radius 0.10 expected)' % dmin)
    assert dmin >= 0.0999, 'node inside collider'

    # M3：线段碰撞（collision_mode = 2，分阶段群组管线）——骨段穿过球、两端节点在球外
    seg_chain = dict(chain, collision_mode=2, compute_mode=2, gravity=0.0, stiffness=0.0)
    col = [dict(type=1, bone_a=7, radius=0.03, a=(0.02, 0.95, 0.0))]
    sc = SingleChain(lib, nodes, seg_chain, col)
    up = mat_from_rows([[1, 0, 0, 0], [0, 1, 0, 1.0], [0, 0, 1, 0], [0, 0, 0, 1]])
    for f in range(1, 21):
        rest = [(0.0, -L * k, 0.0) for k in range(1, N)] if f == 1 else None
        pos, _ = sc.step(up, 1.0, rest, bones={7: identity()})
    sc.close()
    print('segment collision: node 1 pushed to x = %+.4f (expected < 0)' % pos[1].x)
    assert pos[1].x < -1e-3

    # 多链：两条外部父链（左右）+ 依附链 0 节点 2 的子链；链 1 以链 0 为目标链互斥；线段碰撞
    def chain_desc(parent=None, target=-1, x=0.0):
        d = dict(chain, nodes=nodes, parent=parent, target=target, collision_mode=2,
                 local_root_offset=(x, 0.0, 0.0))
        return d

    def run_multi():
        mc = MultiChain(lib, [chain_desc(x=-0.03), chain_desc(target=0, x=0.03), chain_desc(parent=(0, 2))])
        rows = []
        for f in range(1, 121):
            a = 0.6 * math.sin(2 * math.pi * f / 40.0)
            par = mat_from_rows([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 1.0],
                                 [0, 0, 1, 0], [0, 0, 0, 1]])
            resets = None
            if f == 1:
                resets = [[(0.0, -L * k, 0.0) for k in range(1, N)]] * 3
            pos, mu = mc.step([par, par], 1.0, resets)
            child_root = (pos[mc.flat[2]].x, pos[mc.flat[2]].y, pos[mc.flat[2]].z)
            anchor = mu[mc.flat[0] + 2]
            assert child_root == (anchor.m[3], anchor.m[7], anchor.m[11]), 'child root not glued to node 2'
            rows.append(tuple((pos[i].x, pos[i].y, pos[i].z) for i in range(mc.total)))
        mc.close()
        return rows

    r1, r2 = run_multi(), run_multi()
    assert r1 == r2
    print('multi-chain: 3 chains (child + target + segment) x 120 frames twice identical, child root glued')



if __name__ == '__main__':
    here = os.path.dirname(os.path.abspath(__file__))
    default = os.path.join(here, '..', '..', 'build', 'msvc', 'Release', 'miyura_kernel.dll')
    _selftest(os.path.normpath(sys.argv[1] if len(sys.argv) > 1 else default))
