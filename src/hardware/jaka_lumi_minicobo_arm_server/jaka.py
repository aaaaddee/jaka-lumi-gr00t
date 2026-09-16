# coding:UTF-8
'''
JAKA SDK Python API custom-made software development (CSD)
Discription:
    JAKA robot movement control library.
'''
import os
import time
import sys

# 这个文件是对 JAKA 官方 Python SDK 的一层轻量封装。
# 主要职责：
# 1. 根据当前运行环境把 SDK 模块加入 sys.path
# 2. 对官方 jkrc.RC 提供更适合业务脚本调用的二次包装
# 3. 统一机械臂的登录、上电、使能、关节运动、TCP 位姿查询等常用动作

# 获取当前脚本所在目录。
current_dir = os.path.dirname(os.path.abspath(__file__))
# 获取 compose 目录路径（当前目录的父目录）。
compose_dir = os.path.dirname(current_dir)
# 将 compose 目录加入 sys.path，方便后续导入 SDK 子目录。
sys.path.append(compose_dir)
#try:
#    # 方法1：直接把 Windows SDK 目录加入搜索路径后导入 jkrc。
#    # 这里当前仓库已经偏向 Windows 环境使用 JAKA_SDK_WINDOWS。
#    import sys
#   import os

#    # 将 SDK 目录加入系统路径。
#    sdk_path = os.path.join(compose_dir, 'JAKA_SDK_WINDOWS')
#    sys.path.append(sdk_path)
#
#    # 尝试直接导入 jkrc 模块。
#    # 在 Windows 下通常会加载 jkrc.pyd；示例日志里仍沿用了 .so 的说法。
#    import jkrc
#    print("[INFO] 成功导入jkrc.so")
#except Exception as e1:
#    try:
#        # 方法2：从 SDK 包目录中按模块方式导入。
#        from JAKA_SDK_WINDOWS import jkrc
#        print("[INFO] 成功从JAKA_SDK_WINDOWS模块导入jkrc")
#    except Exception as e2:
#        raise NameError(f"JAKA SDK path error! 无法导入jkrc模块: {str(e1)} / {str(e2)}")

try:
    import platform

    system_name = platform.system().lower()
    if system_name == "windows":
        sdk_dir_name = "JAKA_SDK_WINDOWS"
    elif system_name == "linux":
        sdk_dir_name = "JAKA_SDK_LINUX_X86"
    else:
        raise RuntimeError(f"Unsupported OS: {system_name}")

    sdk_path = os.path.join(compose_dir, sdk_dir_name)
    sys.path.append(sdk_path)

    import jkrc
    print(f"[INFO] 成功导入 {sdk_dir_name}/jkrc")
except Exception as e1:
    try:
        if system_name == "windows":
            from JAKA_SDK_WINDOWS import jkrc
        elif system_name == "linux":
            from JAKA_SDK_LINUX_X86 import jkrc
        else:
            raise RuntimeError(f"Unsupported OS: {system_name}")

        print(f"[INFO] 成功从 {sdk_dir_name} 模块导入 jkrc")
    except Exception as e2:
        raise NameError(f"JAKA SDK path error! 无法导入jkrc模块: {str(e1)} / {str(e2)}")

class JAKA():
    # SDK 中常用的运动模式常量。
    # _ABS: 绝对运动；_INRC: 增量运动。
    _ABS = 0
    _INRC = 1
    _homePose = None

    def __init__(self, address, connect=True):
        # address 是机械臂控制器 IP。
        self.address = address
        self.robot = None
        if (connect):
            self.jaka_connect()

    def _login(self):  # 3,5
        self.jaka_connect()

    def _logout(self):  # 4,6
        self.robot_disconnect()

    def _get_sdk_version(self):  # 9
        ret = self.robot.get_sdk_version()
        # print("SDK version	is:", ret[1])
        return ret

    def _get_controller_ip(self):  # 10
        ret = self.robot.get_controller_ip()
        print("controller ip is:", ret[1])
        return ret[1]

    def _drag_mode_enable(self):  # 11
        self.robot.drag_mode_enable(True)
        ret = self.robot.is_in_drag_mode()
        return ret[0]

    def _drag_mode_unable(self):  # 12
        self.robot.drag_mode_enable(False)
        ret = self.robot.is_in_drag_mode()
        return ret[0]

    def _is_in_drag_mode(self):
        ret = self.robot.is_in_drag_mode()
        return ret[0]

    def _set_debug_mode(self):  # 14
        ret = self.robot.set_debug_mode(True)
        return ret[0]

    def _unset_debug_mode(self):  # 15
        ret = self.robot.set_debug_mode(False)
        return ret[0]

    def send_tio(self,channel,cmd):
        # 向工具端串口发送命令。
        # 常用于夹爪、末端执行器等工具 IO/串口设备。
        return self.robot.send_tio_rs_command(channel, cmd)


    def set_user_frame_origin(self,id,user_frame, name):
        # 设置用户坐标系。
        # user_frame 形式为 [x, y, z, rx, ry, rz]。
        ret=self.robot.set_user_frame_data(id, user_frame, name)
        if ret[0]==0:
            return 0
        else:
            return -1

    def get_user_frame_origin(self):
        # 获取当前用户坐标系参数。
        ret=self.robot.get_user_frame_data()
        return ret

    def set_user_frame_id_origin(self,id):
        # 切换当前激活的用户坐标系。
        ret = self.robot.set_user_frame_id(id)
        if ret[0]==0:
            return 0
        else:
            return -1

    def get_user_frame_id_origin(self):
        # 获取当前激活的用户坐标系 ID。
        ret = self.robot.get_user_frame_id()
        if ret[0] == 0:
            return ret[1]
        else:
            return -1
    

    def grab_action(self,send_tio):
        # 通过工具端数字输出控制末端夹爪开合。
        # send_tio == 0: 张开
        # send_tio == 1: 闭合
        if send_tio == 0:
            self.robot.set_digital_output(1, -1, 0) # IO_TOOL =1,设置 DO1 的引脚输出值为 0
            time.sleep(0.1)
            self.robot.set_digital_output(1, 1, 0)  # 设置 DO2 的引脚输出值为 0
            time.sleep(0.5)
            
        if send_tio == 1:
            self.robot.set_digital_output(1, -1, 1) # IO_TOOL =1,设置 DO1 的引脚输出值为 1
            time.sleep(0.1)
            self.robot.set_digital_output(1, 1, 1)  # 设置 DO2 的引脚输出值为 1
            time.sleep(0.5)
        return 

    def joint_move_origin(self, joints, sp,move_mode):
        # 机械臂关节运动基础封装。
        # joints 必须是弧度制；sp 是速度；move_mode=0 表示绝对运动。
        move_mode=move_mode if move_mode else 0
        sp=sp if sp else 30
        ret=self.robot.joint_move(joint_pos=joints, move_mode=move_mode, is_block=True, speed=sp)
        if ret[0] == 0:
            return 0
        else:
            return -1

    def get_joints(self):
        # 读当前关节角
        ret = self.robot.get_joint_position()
        if ret[0] == 0:
            return ret[1]
        else:
            return None

    def tcp_pos(self, homepos):
        # 正解
        ret = self.robot.kine_forward(homepos)
        if ret[0] == 0:
            return ret[1]
        
    def set_analogoutput(self,iotype,index,value):
        ret = self.robot.set_analog_output(iotype,index,value)
        return ret


    def kine_inverse_origin(self,ref_pos, cartesian_pose):
        # 根据笛卡尔位姿计算逆解。
        # ref_pos 建议使用当前关节位置作为参考，便于获得更合理的一组关节解。
        ret=self.robot.kine_inverse(ref_pos, cartesian_pose)
        return ret
    
    
    def liner_move(self, pos, sp):
        # 笛卡尔直线运动封装。
        # 这里额外处理了第 6 轴（腕部）跨 180 度时的姿态跳变问题，
        # 避免 inverse solution 得到的解导致末端大角度绕转。
        pos_now = self.robot.get_joint_position()
        if pos_now[0] == 0:
            print('now pos', pos_now)
            target_joint = self.robot.kine_inverse(pos_now[1], pos)
            if target_joint[0] == 0:
                de = target_joint[1][5] - pos_now[1][5]
                print("1::::", de / 3.1415926 * 180)
                if (abs(de) > (3.1415 / 2)):
                    joint_pos = []
                    for i in target_joint[1]:
                        joint_pos.append(i)
                    if de > 0:
                        joint_pos[5] -= 3.1415
                    else:
                        joint_pos[5] += 3.1415

                    print("2::: ", (joint_pos[5] - pos_now[1][5]) / 3.1415926 * 180)
                    ret, tcp_pos = self.robot.kine_forward(joint_pos)
                else:
                    tcp_pos = pos

                print("move before: ", pos_now)
                ret = self.robot.linear_move(end_pos=tcp_pos, move_mode=self._ABS, is_block=True, speed=120)
                pos_now = self.robot.get_joint_position()
                print("move after:", pos_now)
                if (ret[0] == 0):
                    pass
                else:
                    print(ret[0])
            else:
                print(target_joint[0])
            # time.sleep(0.08)
        else:
            print('[JAKA] error!!!!!', pos_now)

    def moveInWorldCoordinate(self, INCRPose, speedInput=20):
        # 基于当前 TCP 位姿做增量直线运动。
        # INCRPose 格式: [X, Y, Z, Roll, Pitch, Yaw]
        curPose = self.getpos6DoF()
        tarPose = [0, 0, 0, 0, 0, 0]
        for i in range(3):
            INCRPose[i] = curPose[i] + INCRPose[i]
        ret = self.robot.linear_move(end_pos=INCRPose, move_mode=self._ABS, is_block=True, speed=speedInput)
        if (ret[0] == -4):
            print("[JAKA] Inverse solution failed")
        return ret

    def get_posXYZ(self):
        # 获取 TCP 的 XYZ 平移坐标。
        ret = self.robot.get_tcp_position()
        if ret[0] == 0:
            return ret[1][0:3]

    def get_tcp_pos(self):
        # 获取完整 TCP 位姿 [x, y, z, rx, ry, rz]。
        ret = self.robot.get_tcp_position()
        if ret[0] == 0:
            return ret[1]

    def get_posRPY(self):
        # 这里保留的是调试用接口，用来打印当前机器人状态中的姿态信息。
        ret = self.robot.get_tcp_position()
        ret = self.robot.get_robot_status()
        if ret[0] == 0:
            print("positon get:", ret)

    def get_pos6DoF(self):
        # 从 robot_status 中取完整 6DoF TCP 位姿。
        ret = self.robot.get_robot_status()
        return ret[1][18]

    def download_file(self, local, remote, opt=2):
        # 使用控制器 FTP 通道下载文件。
        self.robot.init_ftp_client()
        result = self.robot.download_file(local, remote, opt)
        print('download file  from APP state is : ' + str(result))
        self.robot.close_ftp_client()

    def upload_file(self, local, remote, opt=2):
        # 使用控制器 FTP 通道上传文件。
        self.robot.init_ftp_client()
        result = self.robot.upload_file(local, remote, opt)
        print('upload file to APP, the state is : ' + str(result))
        self.robot.close_ftp_client()

    def run_program(self, program):
        # 在控制器上加载并执行机器人程序。
        ret = self.robot.program_load(program)
        if ret[0] == 0:
            print('load program success! start running......')
        self.robot.get_loaded_program()
        ret = self.robot.program_run()
        if ret[0] == 0:
            print('running program over !!! ')

    def robot_disconnect(self):
        # 机械臂安全断开顺序：
        # 先 disable，再 power_off，最后 logout。
        self.robot.disable_robot()
        print("[JAKA] disable successfully")
        self.robot.power_off()
        print("[JAKA] power_off successfully")
        self.robot.logout()
        print("[JAKA] logout successfully")
    
        
    
    def jaka_connect(self, preferred_login_mode=0, fallback_login_mode=True,
                     auto_power_on=True, auto_enable=True):
        # 建立到 JAKA 控制器的连接，并执行登录、上电、使能。
        # 成功时返回 True，失败返回 False。
        print(self.address)
        self.robot = jkrc.RC(self.address)
        if not self.robot:
            return False
        
        print("[JAKA] logining...")
        # 这里做一个更稳妥的兼容处理：
        # 先尝试 preferred_login_mode，如果失败再按配置决定是否回退到另一种模式。
        ret = self.robot.login(preferred_login_mode)[0]
        print(f"login({preferred_login_mode}) status:", ret)
        if ret != 0 and fallback_login_mode:
            fallback_mode = 1 if preferred_login_mode == 0 else 0
            print(f"[JAKA] login({preferred_login_mode}) failed, retrying with login({fallback_mode})...")
            ret = self.robot.login(fallback_mode)[0]
            print(f"login({fallback_mode}) status:", ret)
        if ret != 0:
            return False

        power_result = 0
        enable_result = 0

        if auto_power_on:
            power_result = self.robot.power_on()[0]
            print(f"[JAKA] power_on result: {power_result}")
        
        if auto_enable:
            enable_result = self.robot.enable_robot()[0]
            print(f"[JAKA] enable_robot result: {enable_result}")

        # 按实际配置判定是否成功。
        power_ok = (not auto_power_on) or (power_result == 0)
        enable_ok = (not auto_enable) or (enable_result == 0)
        if power_ok and enable_ok:
            print("[JAKA] 连接初始化流程执行成功")
            return True
        else:
            print("[JAKA] power_on或enable_robot执行失败")
            return False
    
