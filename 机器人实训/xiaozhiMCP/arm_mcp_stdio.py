from mcp.server.fastmcp import FastMCP
import serial
import time

mcp = FastMCP("arm")

ser = serial.Serial("COM19",115200,timeout=0.8)
time.sleep(2)

def send_cmd(cmd:str)->str:
    ser.write((cmd.strip()+"\n").encode())
    time.sleep(0.3)
    out=""
    while ser.in_waiting>0:
        out += ser.readline().decode("utf-8","ignore")
    return out.strip() or "指令下发完成"

@mcp.tool()
def arm_home()->str:
    """4自由度机械臂回到原点，全部关节复位到90度"""
    return send_cmd("HOME")

@mcp.tool()
def arm_open_gripper()->str:
    """打开机械臂夹爪"""
    return send_cmd("OPEN")

@mcp.tool()
def arm_close_gripper()->str:
    """闭合机械臂夹爪"""
    return send_cmd("CLOSE")

@mcp.tool()
def arm_grab()->str:
    """闭合夹爪+开启真空吸盘抓取物体"""
    return send_cmd("GRAB")

@mcp.tool()
def arm_release()->str:
    """关闭真空吸盘，打开夹爪释放物体"""
    return send_cmd("RELEASE")

@mcp.tool()
def arm_vacuum(enable:bool)->str:
    """单独控制真空吸盘开关，true开真空，false关真空"""
    return send_cmd(f"VAC {'ON' if enable else 'OFF'}")

@mcp.tool()
def arm_set_single_joint(joint:int,angle:int)->str:
    """单独设置某一个关节角度，关节1~4，角度0~180"""
    return send_cmd(f"A{joint} {angle}")

@mcp.tool()
def arm_set_all_joints(a1:int,a2:int,a3:int,a4:int)->str:
    """一次性设置全部4个关节角度"""
    return send_cmd(f"ALL {a1} {a2} {a3} {a4}")

@mcp.tool()
def arm_save_target(x:float,y:float)->str:
    """保存拾取坐标点（最多5个，单位mm）"""
    return send_cmd(f"TARGET {x} {y}")

@mcp.tool()
def arm_clear_targets()->str:
    """清空所有已经保存的拾取点位"""
    return send_cmd("CLEAR")

@mcp.tool()
def arm_run_b_task()->str:
    """执行B字形搬运任务，把保存的TARGET点位物体搬到预设B坐标"""
    return send_cmd("RUNB")

@mcp.tool()
def arm_move_to_xy(x:float,y:float)->str:
    """笛卡尔坐标移动，移动到指定XY，自动在安全高度Z_SAFE，单位mm"""
    return send_cmd(f"LIMIT {x} {y}")

@mcp.tool()
def arm_set_speed(speed:int)->str:
    """设置关节平滑移动延时，范围2~30，数值越小越快"""
    return send_cmd(f"SPEED {speed}")

@mcp.tool()
def arm_get_status()->str:
    """查询机械臂当前状态：各关节角度、已保存目标数量"""
    return send_cmd("STATUS")

if __name__ == "__main__":
    mcp.run(transport="stdio")
