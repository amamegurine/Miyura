// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参数中文显示名与分组名。纯数据，由 params.cpp 在匿名命名空间内包含。
// 键 = 参数元数据名（MIYURA_RIG_PARAM_TEXT_NAME，扩展参数带 "xN." 前缀）。译名按*.md 的术语，
// 用通俗中文；全部参数两两不重名（tests/test_rig_preset_edit.cpp 检查）。新增参数必须同时在这里加一行。

struct LabelZh {
    const char* name;
    const char* zh;
};

const LabelZh kLabelsZh[] = {
    // ---- 原生：链级
    {"stiffness", "刚度"},
    {"gravity", "重力"},
    {"air_resistance", "空气阻力"},
    {"wetness", "湿度"},
    {"move_cancel", "移动抵消"},
    {"chain_friction", "链碰撞摩擦"},
    {"collision_mode", "碰撞模式"},
    {"wind_coeff", "受风系数"},
    // ---- 原生：逐节点曲线
    {"collision_radius", "碰撞半径"},
    {"weight", "质量权重"},
    {"inertia_cancel", "惯性抵消"},
    {"hinge_min[0]", "铰链下限（绕 Y）"},
    {"hinge_max[0]", "铰链上限（绕 Y）"},
    {"hinge_min[1]", "铰链下限（绕 Z）"},
    {"hinge_max[1]", "铰链上限（绕 Z）"},
    {"directional_force_mag", "方向力幅值"},
    {"directional_force_scale", "方向力倍乘"},
    // ---- 原生：湍流
    {"wind.seed", "湍流种子"},
    {"wind.frequency", "湍流频率"},
    {"wind.amplitude", "湍流幅度"},
    {"wind.sync", "湍流同相程度"},
    // ---- X1 逐节点刚度 / 阻尼 / 重力倍乘
    {"x1.stiffness_scale", "刚度倍率"},
    {"x1.damping_scale", "阻尼倍率"},
    {"x1.gravity_scale", "重力倍率"},
    // ---- X2 相邻链横向连携
    {"x2.iteration_count", "横向连携迭代次数"},
    // ---- X3 位移包络与单侧背挡
    {"x3.envelope_radius", "位移包络半径"},
    {"x3.envelope_center_offset", "位移包络中心偏移"},
    {"x3.plane_normal", "背挡平面法向"},
    {"x3.plane_offset", "背挡平面偏移"},
    {"x3.plane_first_depth", "背挡起始节点"},
    {"x3.plane_depth_count", "背挡作用节点数"},
    {"x3.plane_use_node_radius", "背挡计入节点半径"},
    {"x3.auto_envelope_ratio", "自动包络弧长系数"},
    {"x3.auto_radial_backstop", "自动径向背挡"},
    {"x3.backstop_slack", "自动背挡松弛"},
    // ---- X4 扩展碰撞体与表面摩擦
    {"x4.friction", "扩展碰撞体摩擦"},
    {"x4.tangential_friction", "表面切向摩擦衰减"},
    {"x4.geom_keep", "平面几何保持"},
    {"x4.vel_history", "平面法向速度清除"},
    {"x4.post_hinge_geom", "铰链后平面几何保持"},
    {"x4.body_guard", "平面保持避开身体"},
    {"x4.final_vel_clamp", "平面保持后法向速度清除"},
    {"x4.section_ax", "节点椭圆截面半轴 X"},
    {"x4.section_az", "节点椭圆截面半轴 Z"},
    // ---- X5 参考系解算、惯性分离与瞬移保护
    {"x5.translation_ratio", "平移跟随比例"},
    {"x5.rotation_ratio", "旋转跟随比例"},
    {"x5.inertia_cap", "惯性速度上限"},
    {"x5.blend_weight", "参考骨混合权重"},
    {"x5.jump_translation_threshold", "瞬移平移阈值"},
    {"x5.jump_rotation_threshold_rad", "瞬移旋转阈值"},
    {"x5.jump_policy", "瞬移保护策略"},
    {"x5.fade_frames", "瞬移衰减帧数"},
    // ---- X6 广义重力与静止保型
    {"x6.direction", "重力方向"},
    {"x6.magnitude_scale", "重力幅值倍数"},
    {"x6.rest_center_x", "保型参考点 X"},
    {"x6.rest_center_y", "保型参考点 Y"},
    {"x6.rest_center_z", "保型参考点 Z"},
    {"x6.radius", "保型衰减半径"},
    {"x6.min_factor", "保型最小重力比例"},
    // ---- X7 平滑椭圆锥角度约束
    {"x7.center_0", "椭圆锥中心角（绕 Y）"},
    {"x7.center_1", "椭圆锥中心角（绕 Z）"},
    {"x7.semi_axis_0", "椭圆锥半轴角（绕 Y）"},
    {"x7.semi_axis_1", "椭圆锥半轴角（绕 Z）"},
    {"x7.soft_margin", "椭圆锥软缓冲比例"},
    {"x7.semi_axis_0_neg", "椭圆锥负侧半轴角（绕 Y）"},
    {"x7.semi_axis_1_neg", "椭圆锥负侧半轴角（绕 Z）"},
    // ---- X8 轴向弹性伸缩
    {"x8.max_stretch_ratio", "最大伸长比例"},
    {"x8.min_compress_ratio", "最小压缩比例"},
    {"x8.rebound_stiffness", "轴向回弹刚度"},
    // ---- X9 链间轻量互撞
    {"x9.iteration_count", "互撞迭代次数"},
    {"x9.repulsion_stiffness", "互撞推开刚度"},
    {"x9.group_mask", "互撞所属分组"},
    {"x9.collide_mask", "互撞目标分组"},
    {"x9.first_depth", "互撞起始节点"},
    {"x9.segment_collision", "骨段互撞开关"},
    {"x9.radius_scale", "互撞半径倍率"},
    // ---- X10 外部节点抓取与目标牵引
    {"x10.max_targets_per_frame", "单帧最大抓取数"},
    {"x10.global_weight_scale", "全局牵引权重倍率"},
    {"x10.max_pull_distance", "最大牵引位移"},
    // ---- X11 关节投影联合求解
    {"x11.enabled", "关节联合投影开关"},
    {"x11.skip_c4_segments", "跳过 C4 骨段投影"},
    // ---- X12 下摆延伸碰撞代理点
    {"x12.mode", "下摆代理模式"},
    {"x12.static", "代理点测碰撞体"},
    {"x12.ground", "代理点测地面"},
    {"x12.ext_length", "下摆延伸长度"},
    {"x12.proxy_radius", "代理点半径"},
    {"x12.max_push_ratio", "代理推出上限比例"},
    {"x12.axial_feedback", "代理轴向回传系数"},
    {"x12.auto_ext_length", "延伸长度取蒙皮推导"},
};

// 原生分组（与 kGroups 同序）
const char* const kGroupsZh[] = {"运动", "风", "碰撞", "形状与质量", "铰链限位", "方向力", "湍流", "扩展"};

// 扩展分组（下标 = 扩展编号 - 1）：扩展参数按扩展各自成组
const char* const kExtGroupsZh[12] = {
    "扩展 X1：逐节点刚度 / 阻尼 / 重力倍率", "扩展 X2：相邻链横向连携", "扩展 X3：位移包络与背挡",
    "扩展 X4：扩展碰撞体与摩擦", "扩展 X5：参考系、惯性分离与瞬移保护", "扩展 X6：广义重力与保型",
    "扩展 X7：椭圆锥角度约束", "扩展 X8：轴向弹性伸缩", "扩展 X9：链间互撞", "扩展 X10：外部抓取牵引",
    "扩展 X11：关节投影联合求解", "扩展 X12：下摆延伸碰撞代理点",
};
