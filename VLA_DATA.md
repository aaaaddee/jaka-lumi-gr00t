source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch jaka_lumi_minicobo_arm_server   jaka_lumi_arm_joint_move_server.launch.py   ip:=192.168.10.90   eef_enable_motion:=false   gripper_enable_motion:=true   gripper_use_dual_do:=true   trajectory_joint_move_speed:=0.4   trajectory_joint_move_acc:=0.5



source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch orbbec_camera gemini2L.launch.py \
  camera_name:=camera_eraser \
  serial_number:=CPA9B52000X \
  depth_registration:=true \
  enable_frame_sync:=true \
  enable_point_cloud:=false \
  enable_colored_point_cloud:=false \
  enable_ir:=false

ros2 run rqt_image_view rqt_image_view




source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch jaka_lumi_isaacsim run_real_vla_collection.launch.py   dataset_name:=eraser_into_container_001   output_dir:=$HOME/data/work/jaka_lumi_ros/jaka_data   fps:=10   task_desc:="put the eraser into the metal container"   action_source:=tcp_delta   rgb_topic:=/camera_eraser/color/image_raw   depth_topic:=/camera_eraser/depth/image_raw   storage_format:=jsonl



source /opt/ros/humble/setup.bash
source install/setup.bash
 ros2 run jaka_lumi_isaacsim capture_and_record_trajectory.py   --output $HOME/data/work/jaka_lumi_ros/jaka_data/trajectory_configs/eraser_container_003.yaml



重复采集
位置不变时，直接重复执行保存的轨迹：
ros2 run jaka_lumi_isaacsim auto_record_trajectory.py \
  --config $HOME/data/work/jaka_lumi_ros/jaka_data/trajectory_configs/eraser_container_001.yaml \
  --execute

每次运行前：
把纸盒恢复到固定位置。
把橡皮恢复到对应抓取位置。
更换橡皮颜色时，尺寸和摆放方向尽量相近。
确认上一条实际成功后再执行下一条。
位置变化较大时，重新运行 capture_and_record_trajectory.py，生成新的轨迹配置，例如：eraser_container_002.yaml


检查数据
录完 5 条后执行：
ros2 run jaka_lumi_isaacsim check_gr00t_dataset.py \
  $HOME/data/work/jaka_lumi_ros/jaka_data/eraser_into_container_001



建议每次新增数据后生成新版本，避免覆盖当前可复现结果：
source install/setup.bash
ros2 run jaka_lumi_isaacsim convert_gr00t_dataset.py \
  ~/work/GR00T_Workspace/Isaac-GR00T/demo_data/eraser_into_container_001 \
  ~/work/GR00T_Workspace/Isaac-GR00T/demo_data/eraser_into_container_001_train_v2 \
  --output-format parquet \
  --success-only \
  --exclude-episodes 28
然后把训练脚本中的：

DATASET="demo_data/eraser_into_container_001_train"
改为：
DATASET="demo_data/eraser_into_container_001_train_v2"
新增数据后建议开启新的训练输出目录，不要直接续训旧任务。因为数据统计量、episode 数量和动作分布都变了。

开环评估脚本
CUDA_VISIBLE_DEVICES=0 uv run python gr00t/eval/open_loop_eval.py \
  --dataset-path demo_data/eraser_into_container_001_train \
  --embodiment-tag NEW_EMBODIMENT \
  --model-path outputs/jaka_lumi_eraser_n1d7/checkpoint-10000 \
  --traj-ids 0 5 10 15 20 25 29 \
  --action-horizon 16 \
  --steps 320 \
  --modality-keys eef_delta gripper


第一选择：batch=1, accum=1, max_steps=10000
第二选择：batch=1, accum=2, max_steps=5000
第三选择：batch=1, accum=4, max_steps=2500~3000


真机运行
source install/setup.bash
ros2 launch orbbec_camera gemini2L.launch.py \
  camera_name:=camera \
  serial_number:=CPA9B52000X \
  color_width:=1280 \
  color_height:=800 \
  color_fps:=30 \
  enable_color:=true \
  enable_depth:=false \
  enable_ir:=false \
  enable_point_cloud:=false \
  enable_colored_point_cloud:=false


ros2 launch jaka_lumi_minicobo_arm_server   jaka_lumi_arm_joint_move_server.launch.py   eef_enable_motion:=false   gripper_enable_motion:=false


ros2 launch jaka_lumi_isaacsim   run_gr00t_zmq_policy_adapter.launch.py   server_host:=10.29.0.20   server_port:=5555   inference_hz:=1.0   action_scale:=0.25   rgb_topic:=/camera/color/image_raw

ros2 launch jaka_lumi_isaacsim   run_gr00t_policy_client.launch.py   dry_run:=true



5090：
 CUDA_VISIBLE_DEVICES=0 uv run python gr00t/eval/run_gr00t_server.py   --embodiment-tag NEW_EMBODIMENT   --model-path outputs/jaka_lumi_eraser_n1d7/checkpoint-10000   --device cuda:0   --host 0.0.0.0   --port 5555