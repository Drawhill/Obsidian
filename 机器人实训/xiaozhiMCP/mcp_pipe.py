import asyncio
import websockets
import json
import subprocess
import sys

WSS_URL = "wss://api.xiaozhi.me/mcp/?token=eyJhbGciOiJFUzI1NiIsInR5cCI6IkpXVCJ9.eyJ1c2VySWQiOjc3NjM1MCwiYWdlbnRJZCI6MjUwOTg2NSwiZW5kcG9pbnRJZCI6ImFnZW50XzI1MDk4NjUiLCJwdXJwb3NlIjoibWNwLWVuZHBvaW50IiwiaWF0IjoxNzkzMTQ5NjcxLCJleHAiOjE4MjQ3MDcyNzF9.b09jaHw6ji3j6MZzbSd9Nofvf_vBrQ6D0cwBcK-esRK3W85rTXPB98DxXjBLqfSX3F3_F2DcfN-XuhGNM0h1gg"
CMD = [sys.executable, r"e:\xiaozhimcp\arm_mcp_stdio.py"]

async def pipe(ws, proc):
    async def ws_to_stdin():
        async for msg in ws:
            data = (msg + "\n").encode("utf-8")
            proc.stdin.write(data)
            await proc.stdin.drain()  # ✅ 改用drain()，替代flush()

    async def stdout_to_ws():
        while True:
            line = await proc.stdout.readline()
            if not line:
                break
            await ws.send(line.decode("utf-8"))

    await asyncio.gather(ws_to_stdin(), stdout_to_ws())

async def main():
    while True:
        try:
            print("🔌 启动子进程MCP stdio server")
            proc = await asyncio.create_subprocess_exec(
                *CMD,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=sys.stderr
            )
            print("🌐 连接小智WSS")
            async with websockets.connect(WSS_URL) as ws:
                print("✅ WSS连接成功！")
                await pipe(ws, proc)
            proc.terminate()
            await proc.wait()
        except Exception as e:
            print(f"❌ 断开，5s重连：{e}")
            await asyncio.sleep(5)

if __name__ == "__main__":
    asyncio.run(main())
