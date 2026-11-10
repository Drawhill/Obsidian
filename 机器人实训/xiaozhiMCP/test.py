#机械工程实验教学中心 赵辉
#成栋楼610

import asyncio
import websockets
import json
import serial
import time

# ============【你的配置】============
WSS_URL = "wss://api.xiaozhi.me/mcp/?token=eyJhbGciOiJFUzI1NiIsInR5cCI6IkpXVCJ9.eyJ1c2VySWQiOjc3NjM1MCwiYWdlbnRJZCI6MjUwOTg2NSwiZW5kcG9pbnRJZCI6ImFnZW50XzI1MDk4NjUiLCJwdXJwb3NlIjoibWNwLWVuZHBvaW50IiwiaWF0IjoxNzkzMTQ4NTU1LCJleHAiOjE4MjQ3MDYxNTV9.x8KN4cenZ18qi3IfYEbhavdw5lS7tK_31Ex9KRfz0W--1PUp-AwkCko-E0g-IgDDeywhoFv503F1MkP4BQrXXQ"
SERIAL_PORT = "COM19"
BAUD = 115200
# ====================================

ser = None
session_id = ""

def open_serial():
    global ser
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0.8)
        time.sleep(2)
        print("✅ 串口打开成功")
        return True
    except Exception as e:
        print("❌ 串口失败：", e)
        return False

def send_arduino_cmd(cmd: str) -> str:
    if ser is None or not ser.is_open:
        return "串口未打开"
    try:
        ser.write((cmd.strip() + "\n").encode("utf-8"))
        time.sleep(0.3)
        lines = []
        while ser.in_waiting > 0:
            l = ser.readline().decode("utf-8", errors="ignore").strip()
            lines.append(l)
        return "\n".join(lines) if lines else "指令已下发，无返回"
    except Exception as e:
        return f"串口执行异常: {str(e)}"

TOOLS_DEF = [
    {
        "name": "arm_home",
        "description": "4自由度机械臂回到原点，全部关节复位到90度",
        "inputSchema": {"type": "object", "properties": {}, "required": []}
    },
    {
        "name": "arm_open_gripper",
        "description": "打开机械臂夹爪",
        "inputSchema": {"type": "object", "properties": {}, "required": []}
    },
    {
        "name": "arm_close_gripper",
        "description": "闭合机械臂夹爪",
        "inputSchema": {"type": "object", "properties": {}, "required": []}
    },
    {
        "name": "arm_grab",
        "description": "闭合夹爪+开启真空吸盘抓取物体",
        "inputSchema": {"type": "object", "properties": {}, "required": []}
    },
    {
        "name": "arm_release",
        "description": "关闭真空吸盘，打开夹爪释放物体",
        "inputSchema": {"type": "object", "properties": {}, "required": []}
    },
    {
        "name": "arm_vacuum",
        "description": "单独控制真空吸盘开关",
        "inputSchema": {
            "type": "object",
            "properties": {
                "enable": {"type": "boolean", "description": "true打开真空，false关闭真空"}
            },
            "required": ["enable"]
        }
    },
    {
        "name": "arm_set_single_joint",
        "description": "单独设置某一个关节角度，关节1~4，角度0~180",
        "inputSchema": {
            "type": "object",
            "properties": {
                "joint": {"type": "integer", "description": "关节编号 1/2/3/4"},
                "angle": {"type": "integer", "description": "目标角度"}
            },
            "required": ["joint", "angle"]
        }
    },
    {
        "name": "arm_set_all_joints",
        "description": "一次性设置全部4个关节角度",
        "inputSchema": {
            "type": "object",
            "properties": {
                "a1": {"type": "integer"},
                "a2": {"type": "integer"},
                "a3": {"type": "integer"},
                "a4": {"type": "integer"}
            },
            "required": ["a1","a2","a3","a4"]
        }
    },
    {
        "name": "arm_save_target",
        "description": "保存拾取坐标点（最多5个，单位mm）",
        "inputSchema": {
            "type": "object",
            "properties": {
                "x": {"type": "number"},
                "y": {"type": "number"}
            },
            "required": ["x","y"]
        }
    },
    {
        "name": "arm_clear_targets",
        "description": "清空所有已经保存的拾取点位",
        "inputSchema": {"type": "object", "properties": {}, "required": []}
    },
    {
        "name": "arm_run_b_task",
        "description": "执行B字形搬运任务，把保存的TARGET点位物体搬到预设B坐标",
        "inputSchema": {"type": "object", "properties": {}, "required": []}
    },
    {
        "name": "arm_move_to_xy",
        "description": "笛卡尔坐标移动，移动到指定XY，自动在安全高度Z_SAFE，单位mm",
        "inputSchema": {
            "type": "object",
            "properties": {
                "x": {"type": "number"},
                "y": {"type": "number"}
            },
            "required": ["x","y"]
        }
    },
    {
        "name": "arm_set_speed",
        "description": "设置关节平滑移动延时，范围2~30，数值越小越快",
        "inputSchema": {
            "type": "object",
            "properties": {
                "speed": {"type": "integer"},
            },
            "required": ["speed"]
        }
    },
    {
        "name": "arm_get_status",
        "description": "查询机械臂当前状态：各关节角度、已保存目标数量",
        "inputSchema": {"type": "object", "properties": {}, "required": []}
    }
]

async def send_ws_msg(ws, payload):
    global session_id
    wrap = {
        "type": "mcp",
        "session_id": session_id,
        "payload": payload
    }
    await ws.send(json.dumps(wrap, ensure_ascii=False))

async def mcp_server_loop():
    global session_id
    while True:
        try:
            print("🔌 正在连接小智MCP wss...")
            async with websockets.connect(WSS_URL) as ws:
                print("✅ WSS连接成功，等待云端消息")
                async for raw_text in ws:
                    raw = json.loads(raw_text)
                    if raw.get("type") != "mcp":
                        continue
                    session_id = raw["session_id"]
                    rpc = raw["payload"]
                    method = rpc.get("method")
                    msg_id = rpc.get("id")
                    print("📥 收到MCP rpc：", rpc)

                    if method == "initialize":
                        # 只回复initialize，【不再主动发tools/list！】
                        init_resp = {
                            "jsonrpc":"2.0",
                            "id": msg_id,
                            "result":{
                                "protocolVersion":"2024-11-05",
                                "capabilities":{"tools":{}},
                                "serverInfo":{"name":"arm-mcp-server","version":"1.0.0"}
                            }
                        }
                        await send_ws_msg(ws, init_resp)

                    elif method == "tools/list":
                        list_resp = {
                            "jsonrpc":"2.0",
                            "id": msg_id,
                            "result": {"tools": TOOLS_DEF}
                        }
                        await send_ws_msg(ws, list_resp)

                    elif method == "tools/call":
                        tool_name = rpc["params"]["name"]
                        args = rpc["params"]["arguments"]
                        ret_text = ""
                        try:
                            if tool_name == "arm_home":
                                ret_text = send_arduino_cmd("HOME")
                            elif tool_name == "arm_open_gripper":
                                ret_text = send_arduino_cmd("OPEN")
                            elif tool_name == "arm_close_gripper":
                                ret_text = send_arduino_cmd("CLOSE")
                            elif tool_name == "arm_grab":
                                ret_text = send_arduino_cmd("GRAB")
                            elif tool_name == "arm_release":
                                ret_text = send_arduino_cmd("RELEASE")
                            elif tool_name == "arm_vacuum":
                                en = args["enable"]
                                ret_text = send_arduino_cmd(f"VAC {'ON' if en else 'OFF'}")
                            elif tool_name == "arm_set_single_joint":
                                j = args["joint"]
                                ang = args["angle"]
                                ret_text = send_arduino_cmd(f"A{j} {ang}")
                            elif tool_name == "arm_set_all_joints":
                                ret_text = send_arduino_cmd(f"ALL {args['a1']} {args['a2']} {args['a3']} {args['a4']}")
                            elif tool_name == "arm_save_target":
                                ret_text = send_arduino_cmd(f"TARGET {args['x']} {args['y']}")
                            elif tool_name == "arm_clear_targets":
                                ret_text = send_arduino_cmd("CLEAR")
                            elif tool_name == "arm_run_b_task":
                                ret_text = send_arduino_cmd("RUNB")
                            elif tool_name == "arm_move_to_xy":
                                ret_text = send_arduino_cmd(f"LIMIT {args['x']} {args['y']}")
                            elif tool_name == "arm_set_speed":
                                ret_text = send_arduino_cmd(f"SPEED {args['speed']}")
                            elif tool_name == "arm_get_status":
                                ret_text = send_arduino_cmd("STATUS")
                            else:
                                ret_text = f"未知工具：{tool_name}"
                        except Exception as e:
                            ret_text = f"调用异常：{str(e)}"

                        call_resp = {
                            "jsonrpc":"2.0",
                            "id": msg_id,
                            "result": {
                                "content": [{"type":"text","text": ret_text}],
                                "isError": False
                            }
                        }
                        await send_ws_msg(ws, call_resp)
        except Exception as e:
            print(f"❌ 连接断开，5s重连：{e}")
            await asyncio.sleep(5)

if __name__ == "__main__":
    if open_serial():
        asyncio.run(mcp_server_loop())
    else:
        print("串口打开失败，退出")
