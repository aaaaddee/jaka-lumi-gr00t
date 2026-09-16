# 中文注释说明：
# 1. 表示一次检测请求中，单个目标的检测结果。
# 2. 供 Detect.srv 的 response 使用。

string label                 # 目标标签
float32 confidence           # 置信度
float32 bbox_x1              # 2D 框左上角 x (像素)
float32 bbox_y1              # 2D 框左上角 y (像素)
float32 bbox_x2              # 2D 框右下角 x (像素)
float32 bbox_y2              # 2D 框右下角 y (像素)
float32 world_x              # 3D 世界坐标 x (mm, 机械臂坐标系)
float32 world_y              # 3D 世界坐标 y (mm)
float32 world_z              # 3D 世界坐标 z (mm)
