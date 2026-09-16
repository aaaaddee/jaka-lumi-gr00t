#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
JAKA Lumi VLA 训练场景脚本
在 Isaac Sim 中加载 Lumi 6DOF 机械臂 + 桌面方块环境 + RGB-D 相机
用于 GR00T N1.7 VLA 模型训练的数据采集场景

使用方式:
  通过 run_vla_scene.launch.py 启动，自动设置 LUMI_USD_PATH 环境变量
  或手动: LUMI_USD_PATH=/path/to/jaka_lumi_moveit.usd python pick_place_scene.py
"""

import os
from pathlib import Path

# ============================================================
# Isaac Sim SimulationApp 初始化 (必须在最前面)
# ============================================================
from omni.isaac.kit import SimulationApp


CONFIG = {
    "renderer": "RayTracedLighting",
    "headless": False,
    "width": 1280,
    "height": 720,
}
simulation_app = SimulationApp(CONFIG)

# ============================================================
# 后续 import 必须在 SimulationApp 初始化之后
# ============================================================
from isaacsim.core.api import SimulationContext
from isaacsim.core.utils import extensions
from omni.usd import get_context
import omni.usd
import omni.physx
import math
from pxr import Usd, UsdGeom, UsdPhysics, Gf, Sdf, UsdShade
import numpy as np
import time

# ============================================================
# 启用 ROS2 桥接扩展
# ============================================================
extensions.enable_extension("isaacsim.ros2.bridge")
extensions.enable_extension("isaacsim.ros2.tf_viewer")

# ============================================================
# 常量定义
# ============================================================
LUMI_STAGE_PATH = "/World/jaka_lumi"
TABLE_STAGE_PATH = "/World/table"
BLOCKS_STAGE_PATH = "/World/blocks"
CAMERA_PRIM_PATH = "/World/camera_high"

# 方块颜色 (RGB normalized)
BLOCK_COLORS = [
    (0.8, 0.2, 0.2),   # 红
    (0.2, 0.6, 0.2),   # 绿
    (0.2, 0.2, 0.8),   # 蓝
    (0.9, 0.7, 0.1),   # 黄
    (0.6, 0.2, 0.6),   # 紫
]

BLOCK_NAMES = ["red_block", "green_block", "blue_block", "yellow_block", "purple_block"]


def _resolve_usd():
    """解析 Lumi USD 模型路径"""
    p = os.environ.get("LUMI_USD_PATH", "")
    if p:
        return p
    try:
        from ament_index_python.packages import get_package_share_directory
        pkg_share = get_package_share_directory("jaka_lumi_description")
        return str(Path(pkg_share) / "urdf/jaka_lumi/jaka_lumi_moveit.usd")
    except Exception:
        return str(Path(__file__).resolve().parents[2] /
                   "jaka_lumi_description/urdf/jaka_lumi/jaka_lumi_moveit.usd")


def _create_box_mesh(stage, path, position, size, color, name="box"):
    """通用: 创建带物理属性的盒状 Mesh"""
    prim = stage.DefinePrim(path, "Mesh")
    mesh = UsdGeom.Mesh(prim)

    hw, hd, hh = size[0] / 2, size[1] / 2, size[2] / 2
    x, y, z = position

    verts = [
        (x - hw, y - hd, z - hh), (x + hw, y - hd, z - hh),
        (x + hw, y + hd, z - hh), (x - hw, y + hd, z - hh),
        (x - hw, y - hd, z + hh), (x + hw, y - hd, z + hh),
        (x + hw, y + hd, z + hh), (x - hw, y + hd, z + hh),
    ]
    mesh.CreatePointsAttr(verts)
    mesh.CreateFaceVertexIndicesAttr([
        0, 1, 5, 4,  1, 2, 6, 5,  2, 3, 7, 6,
        3, 0, 4, 7,  4, 5, 6, 7,  0, 3, 2, 1
    ])
    mesh.CreateFaceVertexCountsAttr([4] * 6)

    # 物理
    UsdPhysics.CollisionAPI.Apply(prim)
    rigid_api = UsdPhysics.RigidBodyAPI.Apply(prim)

    # 材质
    mat_path = Sdf.Path(f"/World/materials/{name}_material")
    mat = UsdShade.Shader.Define(stage, mat_path)
    mat.CreateIdAttr("UsdPreviewSurface")
    mat.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
    mat.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.5)

    return prim, rigid_api


def create_ground_plane(stage):
    """创建地面平面"""
    ground_path = Sdf.Path("/World/ground")
    ground_prim = stage.DefinePrim(ground_path, "Mesh")
    ground_geom = UsdGeom.Mesh(ground_prim)

    ground_geom.CreatePointsAttr([(-5, -5, 0), (5, -5, 0), (5, 5, 0), (-5, 5, 0)])
    ground_geom.CreateFaceVertexIndicesAttr([0, 1, 2, 0, 2, 3])
    ground_geom.CreateFaceVertexCountsAttr([4, 4])

    UsdPhysics.CollisionAPI.Apply(ground_prim)

    # 材质
    mat_path = Sdf.Path("/World/materials/ground_material")
    mat = UsdShade.Shader.Define(stage, mat_path)
    mat.CreateIdAttr("UsdPreviewSurface")
    mat.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set((0.5, 0.5, 0.5))
    mat.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.8)

    print(f"✅ 创建地面: {ground_path}")
    return ground_prim


def create_table(stage, position=(0.0, 0.6, 0.75), size=(1.0, 0.8, 0.05)):
    """创建桌面 (运动学刚体)"""
    prim, rigid_api = _create_box_mesh(
        stage, TABLE_STAGE_PATH, position, size,
        color=(0.6, 0.4, 0.2), name="table"
    )
    rigid_api.CreateKinematicEnabledAttr(True)

    print(f"✅ 创建桌面: {TABLE_STAGE_PATH} at {position}")
    return prim


def create_blocks_environment(stage):
    """在桌面上创建方块环境"""
    stage.DefinePrim(BLOCKS_STAGE_PATH, "Xform")

    table_y = 0.6
    table_z = 0.75

    block_positions = [
        (0.1,  table_y - 0.15, table_z + 0.045),  # 红
        (-0.1, table_y - 0.1,  table_z + 0.045),  # 绿
        (0.0,  table_y - 0.2,  table_z + 0.045),  # 蓝
        (0.15, table_y + 0.0,  table_z + 0.045),  # 黄
        (-0.15,table_y + 0.05, table_z + 0.045),  # 紫
    ]

    block_size = (0.04, 0.04, 0.04)
    blocks = []
    for color, name, pos in zip(BLOCK_COLORS, BLOCK_NAMES, block_positions):
        path = Sdf.Path(f"{BLOCKS_STAGE_PATH}/{name}")
        prim, rigid_api = _create_box_mesh(stage, path, pos, block_size, color, name)
        mass_api = UsdPhysics.MassAPI.Apply(prim)
        mass_api.CreateMassAttr(0.1)
        blocks.append(prim)
        print(f"  ✅ 方块: {name} at ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})")

    print(f"✅ 创建了 {len(blocks)} 个方块")
    return blocks


def create_camera(stage, position=(0.0, 0.6, 1.5), target=(0.0, 0.6, 0.75)):
    """创建俯视 RGB-D 相机"""
    # 确保父路径存在
    stage.DefinePrim("/World/camera_high_xform", "Xform")

    cam_path = Sdf.Path(CAMERA_PRIM_PATH)
    cam_prim = stage.DefinePrim(cam_path, "Camera")
    cam = UsdGeom.Camera(cam_prim)

    # 设置位姿
    xformable = UsdGeom.Xformable(cam_prim)
    xformable.AddTranslateOp().Set(position)

    dx = target[0] - position[0]
    dy = target[1] - position[1]
    dz = target[2] - position[2]
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(dz, math.sqrt(dx*dx + dy*dy))
    xformable.AddRotateXYZOp().Set((-math.degrees(pitch), 0, -math.degrees(yaw) + 90))

    # 相机参数
    cam.CreateHorizontalApertureAttr(24.0)
    cam.CreateVerticalApertureAttr(13.5)
    cam.CreateFocalLengthAttr(50.0)
    #cam.CreateNearAttr(0.01)
    #cam.CreateFarAttr(10.0)
    cam.CreateClippingRangeAttr().Set(Gf.Vec2f(0.01, 10.0))

    print(f"✅ 创建相机: {cam_path} at {position}")
    return cam_prim


def setup_ros2_bridge_action_graph(stage):
    '''
    """设置 ROS2 Bridge Action Graph"""
    # RGB 相机发布器
    rgb_path = Sdf.Path("/World/ROS_Camera_High_RGB")
    rgb_prim = stage.DefinePrim(rgb_path, "Ros1CameraPublish")
    if rgb_prim.IsValid():
        rgb_prim.CreateAttribute("cameraPrim").Set(CAMERA_PRIM_PATH)
        rgb_prim.CreateAttribute("topicName").Set("/camera/high/color/image_raw")
        rgb_prim.CreateAttribute("frameId").Set("camera_high_optical_frame")

    # Depth 相机发布器
    depth_path = Sdf.Path("/World/ROS_Camera_High_Depth")
    depth_prim = stage.DefinePrim(depth_path, "Ros1DepthCameraPublish")
    if depth_prim.IsValid():
        depth_prim.CreateAttribute("cameraPrim").Set(CAMERA_PRIM_PATH)
        depth_prim.CreateAttribute("topicName").Set("/camera/high/depth/image_raw")
        depth_prim.CreateAttribute("frameId").Set("camera_high_optical_frame")

    print("✅ ROS2 Bridge Action Graph 已配置")
    '''

    
    """设置 ROS2 Bridge 图像发布 (终极防崩溃分离架构)"""
    import omni.graph.core as og
    
    # 兼容多版本 Isaac Sim 的核心 API 导入
    try:
        from isaacsim.core.utils.render_product import create_render_product
    except ImportError:
        from omni.isaac.core.utils.render_product import create_render_product
        
    print("⏳ [1/2] 正在通过 Python API 安全创建渲染画布 (Render Product)...", flush=True)
    
    # 🚨 关键修复：提前显式创建画布，获取绝对路径。坚决不让 C++ 节点去碰空指针！
    rp_path = create_render_product(CAMERA_PRIM_PATH, [1280, 720])
    print(f"  ✅ 画布创建成功，分配路径为: {rp_path}", flush=True)
    
    print("⏳ [2/2] 正在构建 ROS2 计算图...", flush=True)
    keys = og.Controller.Keys
    
    try:
        og.Controller.edit(
            {"graph_path": "/ROS_Camera_Graph", "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("ROS2CameraRGB", "omni.isaac.ros2_bridge.ROS2CameraHelper"),
                    ("ROS2CameraDepth", "omni.isaac.ros2_bridge.ROS2CameraHelper"),
                ],
                keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "ROS2CameraRGB.inputs:execIn"),
                    ("OnPlaybackTick.outputs:tick", "ROS2CameraDepth.inputs:execIn"),
                ],
                keys.SET_VALUES: [
                    # ====== RGB 节点配置 ======
                    # 直接把上面生成的合法画布路径喂给底层节点，断绝一切段错误的可能！
                    ("ROS2CameraRGB.inputs:renderProductPath", rp_path), 
                    ("ROS2CameraRGB.inputs:topicName", "/camera/high/color/image_raw"),
                    ("ROS2CameraRGB.inputs:type", "rgb"),
                    ("ROS2CameraRGB.inputs:frameId", "camera_high_optical_frame"),
                    ("ROS2CameraRGB.inputs:nodeNamespace", ""),
                    
                    # ====== Depth 节点配置 ======
                    ("ROS2CameraDepth.inputs:renderProductPath", rp_path),
                    ("ROS2CameraDepth.inputs:topicName", "/camera/high/depth/image_raw"),
                    ("ROS2CameraDepth.inputs:type", "depth"),
                    ("ROS2CameraDepth.inputs:frameId", "camera_high_optical_frame"),
                    ("ROS2CameraDepth.inputs:nodeNamespace", ""),
                ]
            }
        )
        print("✅ ROS2 Camera 全链路防弹构建成功！彻底通关！", flush=True)
    except Exception as e:
        print(f"❌ 计算图构建失败: {e}", flush=True)

def main():
    """主函数"""
    print("=" * 60)
    print("  JAKA Lumi VLA 训练场景 - Isaac Sim")
    print("  GR00T N1.7 数据采集环境")
    print("=" * 60)

    lumi_usd_path = _resolve_usd()
    print(f"📦 USD 路径: {lumi_usd_path}")

    if not os.path.exists(lumi_usd_path):
        print(f"❌ USD 文件不存在: {lumi_usd_path}")
        print("   请设置 LUMI_USD_PATH 环境变量")
        simulation_app.close()
        return

    # 打开 USD 舞台 (Lumi 已包含在 USD 中)
    '''
    stage = get_context().open_stage(f"file://{lumi_usd_path}")
    if stage is None:
        print("❌ 无法打开 USD 舞台")
        simulation_app.close()
        return

    print("✅ USD 舞台已打开")
    '''
    # 1. 打开 USD 舞台并检查是否成功
    success = get_context().open_stage(f"file://{lumi_usd_path}")
    if not success:
        print("❌ 无法打开 USD 舞台")
        simulation_app.close()
        return

    # 2. 获取真正的 Stage 对象！
    stage = get_context().get_stage()
    
    print("✅ USD 舞台已打开")

    # 验证 Lumi prim
    lumi_prim = stage.GetPrimAtPath(LUMI_STAGE_PATH)
    if not lumi_prim.IsValid():
        print(f"❌ Lumi prim 未找到: {LUMI_STAGE_PATH}")
    else:
        print(f"✅ Lumi 已加载: {LUMI_STAGE_PATH}")

    # 创建场景元素
    print("\n🏗️  创建场景环境...")
    create_ground_plane(stage)
    create_table(stage)
    create_blocks_environment(stage)
    create_camera(stage)
    setup_ros2_bridge_action_graph(stage)

    print("\n" + "=" * 60)
    print("  场景创建完成！")
    print("  ROS2 Topics:")
    print("    /camera/high/color/image_raw   (RGB)")
    print("    /camera/high/depth/image_raw   (Depth)")
    print("    /joint_states                  (6DOF 关节状态)")
    print("    /tf                            (末端位姿)")
    print("=" * 60)

    # 初始化仿真
    simulation_context = SimulationContext(stage_units_in_meters=1.0)
    for _ in range(5):
        simulation_app.update()

    simulation_context.play()
    simulation_app.update()

    print("\n🎬 仿真运行中... (Ctrl+C 退出)")

    frame_count = 0
    while simulation_app.is_running():
        simulation_context.step(render=True)
        frame_count += 1
        if frame_count % 1000 == 0:
            print(f"   Frame: {frame_count}")

    simulation_context.stop()
    simulation_app.close()
    print("✅ 仿真已停止")


if __name__ == "__main__":
    main()
