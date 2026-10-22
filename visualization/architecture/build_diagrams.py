from pathlib import Path
from html import escape

ROOT = Path(__file__).resolve().parent


def diagram(agent):
    extra = 230 if agent else 0
    h = 1320 + extra
    parts = [f'''<svg xmlns="http://www.w3.org/2000/svg" width="1600" height="{h}" viewBox="0 0 1600 {h}" role="img" aria-labelledby="title desc">
<title id="title">游龙 AUV 系统架构{' · 含在研 Agent' if agent else ' · 传统任务控制'}</title>
<desc id="desc">上方为共用 ROS 2 上位机，下方左侧为实机传感器、STM32 主控和执行器，右侧为软件在环仿真。蓝色实线为控制，绿色虚线为观测反馈，橙色点线为保护。</desc>
<defs>
  <marker id="cmd" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0 0 L8 4 L0 8Z" fill="#2563a6"/></marker>
  <marker id="obs" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0 0 L8 4 L0 8Z" fill="#16806a"/></marker>
  <marker id="safe" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0 0 L8 4 L0 8Z" fill="#b66a16"/></marker>
</defs>
<style>
text {{ font-family:'Noto Sans CJK SC','Microsoft YaHei',sans-serif; fill:#20334a; }}
.title {{font-size:30px;font-weight:600}} .section {{font-size:20px;font-weight:600}}
.name {{font-size:18px;font-weight:600}} .detail {{font-size:15px;fill:#526479}}
.small {{font-size:14px;fill:#526479}} .edge-label {{font-size:14px;paint-order:stroke;stroke:#fff;stroke-width:6px;stroke-linejoin:round}}
.frame {{fill:#f8fafc;stroke:#d8e0e8;stroke-width:1.5}}
.box {{fill:#fff;stroke:#afbdcc;stroke-width:1.4}}
.cmd {{fill:none;stroke:#2563a6;stroke-width:2;marker-end:url(#cmd)}}
.obs {{fill:none;stroke:#16806a;stroke-width:2;stroke-dasharray:7 5;marker-end:url(#obs)}}
.safe {{fill:none;stroke:#b66a16;stroke-width:2;stroke-dasharray:3 5;marker-end:url(#safe)}}
</style>
<rect width="1600" height="{h}" fill="#fff"/>
<text x="48" y="49" class="title">游龙 AUV · {'含 Agent 的系统架构' if agent else '传统任务控制架构'}</text>
<text x="48" y="79" class="detail">{'Agent 标注在研；运动执行仍统一经过 basic_motion。' if agent else '感知辅助任务执行；运动控制对实机与软件仿真复用同一接口。'}</text>
''']

    def text(x, y, value, cls='detail', anchor=None):
        a = f' text-anchor="{anchor}"' if anchor else ''
        parts.append(f'<text x="{x}" y="{y}" class="{cls}"{a}>{escape(value)}</text>')

    def frame(x, y, w, height, title, fill=None, dashed=False):
        style = (f'fill="{fill}" ' if fill else '') + ('stroke-dasharray="7 5"' if dashed else '')
        parts.append(f'<rect class="frame" x="{x}" y="{y}" width="{w}" height="{height}" rx="8" {style}/>')
        text(x+20, y+31, title, 'section')

    def box(x, y, w, height, title, lines=(), fill=None):
        s = f' style="fill:{fill}"' if fill else ''
        parts.append(f'<rect class="box" x="{x}" y="{y}" width="{w}" height="{height}" rx="5"{s}/>')
        text(x+16, y+29, title, 'name')
        for i, line in enumerate(lines):
            text(x+16, y+55+i*23, line)

    def edge(points, kind='cmd', label=None, lx=0, ly=0):
        d = 'M'+' L'.join(f'{x},{y}' for x,y in points)
        parts.append(f'<path d="{d}" class="{kind}"/>')
        if label:
            text(lx, ly, label, 'edge-label')

    if agent:
        frame(40, 105, 1520, 200, '在研 · 游龙 Agent 系统', dashed=True)
        box(65, 160, 320, 110, '观测汇总 observation', ['图像、位姿、目标、任务状态', '新鲜度过滤与结构化输入'])
        box(435, 160, 320, 110, 'agent / policy / backend', ['多模态模型 → 技能与参数', '云端 / 本地 / Mock 后端'])
        box(805, 160, 320, 110, 'skill_server', ['使能、原点、围栏、位姿校验', '执行 / 取消 / 超时与结果'])
        box(1175, 160, 360, 110, 'agent_supervisor', ['独立心跳、阶段与期限监控', '异常 → hold / estop / task stop'])
        edge([(385,215),(435,215)], 'obs')
        edge([(755,215),(805,215)], label='/skill/execute', lx=757, ly=145)
        edge([(595,270),(595,291),(1355,291),(1355,270)], 'safe', 'heartbeat / status', 850, 289)

    y = 110+extra
    frame(40,y,1520,330,'共用上位机 · workspace_auv / ROS 2')
    box(65,y+60,310,160,'uv_perception', ['vision：相机采集与 YOLO', 'position：多帧三维定位', '实机：前视 / 下视相机', '仿真：camera_relay 图像'])
    box(465,y+60,320,160,'uv_task · task_runner', ['JSON 任务 / 巡线等任务技能', '顺序执行、取消与超时', '任务与动作结果反馈', '设备动作：舵机 / 灯光'])
    box(875,y+60,340,160,'uv_control · basic_motion', ['START / SET / MOVE / TRAVEL', '坐标转换、到位与超时判断', 'hold / estop、控制心跳', '发布 PoseInfo 位姿'])
    box(1305,y+60,230,160,'操作与观测', ['用户 / 调试面板', '任务状态与视频', '决策记录 / 复盘' if agent else '任务配置与运行日志', 'ROS 状态 / 运行日志'])
    edge([(375,y+120),(465,y+120)], 'obs','目标 / 检测',382,y+106)
    edge([(785,y+120),(875,y+120)],'cmd','Action',801, y+106)
    edge([(1420,y+60),(1420,y+47),(625,y+47),(625,y+60)],'cmd','用户任务 / 启停',1000,y+39)
    # PoseInfo uses a dedicated bottom lane, never crosses the command row.
    edge([(1045,y+220),(1045,y+260),(220,y+260),(220,y+220)], 'obs','PoseInfo → 感知 / 任务（同一反馈通道）',420,y+252)
    edge([(625,y+260),(625,y+220)],'obs')
    if agent:
        edge([(965,270),(965,y+60)],'cmd','运动技能',978,y+14)
        edge([(805,245),(795,245),(795,y+21),(695,y+21),(695,y+60)],'cmd','任务技能',697,y+16)
        edge([(160,y+60),(160,305),(160,270)],'obs')
        # Supervisor protection routed around the outermost right edge.
        edge([(1535,215),(1578,215),(1578,y+292),(1185,y+292),(1185,y+220)],'safe','保护：hold / estop / 停止任务',1215,y+285)
    else:
        text(65,y+307,'图像入口：相机直接接上位机；仿真图像经 camera_relay。', 'small')

    bus_y=y+380
    box(465,bus_y,750,85,'统一运动接口 · /zit6/*', ['下行：setpoint、解锁心跳、设备命令     上行：位姿、速度、MCU 状态'])
    edge([(1105,y+220),(1105,bus_y)],'cmd','运动命令',1118,bus_y-15)
    # Separate equipment command lane avoids suggesting basic_motion sends device commands.
    edge([(745,y+220),(745,bus_y)],'cmd','舵机 / 灯光',753,bus_y-15)

    by=bus_y+135
    frame(40,by,990,570,'实机后端 · 真实传感器 → STM32 主控 → 动力与执行器')
    frame(1060,by,500,570,'软件在环后端 · workspace_sim')
    # Main ingress links are vertical and stay inside their respective lanes.
    edge([(660,bus_y+85),(660,by+60)])
    edge([(1160,bus_y+85),(1160,by+60)])
    box(385,by+60,315,85,'uv_hm + micro-ROS Agent', ['状态监控、解锁心跳、串口桥接'])
    text(65,by+182,'传感器与采集板', 'name')
    box(65,by+200,255,95,'NAV-300 集成惯导', ['姿态 / 位置 / 速度', 'DVL 相关数据与状态'])
    box(65,by+325,255,95,'MS5837 → 深度解算板', ['采集 / 解算深度', '仅保留深度功能'])
    box(65,by+450,255,85,'USBL 水声定位', ['有效帧接收与独立上报'])
    frame(385,by+200,315,335,'STM32H743 / FreeRTOS')
    text(405,by+256,'MicroRosTask', 'name')
    text(405,by+280,'命令订阅 / 状态发布 / 参数服务')
    text(405,by+321,'ControlTask · 100 Hz', 'name')
    text(405,by+345,'导航状态组装 → 串级 PID')
    text(405,by+368,'INS 数据 + 深度 Z → 力 / 力矩')
    text(405,by+410,'MonitorTask · 10 Hz', 'name')
    text(405,by+434,'解锁条件 / 心跳超时保护')
    text(405,by+457,'软件看门狗 + IWDG')
    text(405,by+499,'MotionController_Driver', 'name')
    text(405,by+521,'封装推力 / 舵机 / 灯光协议')
    edge([(540,by+145),(540,by+200)],'cmd','UART2 · micro-ROS',550,by+176)
    edge([(320,by+247),(385,by+247)],'obs','UART1',326,by+236)
    edge([(320,by+372),(385,by+372)],'obs','UART4',326,by+361)
    edge([(320,by+490),(355,by+490),(355,by+470),(385,by+470)],'obs','UART3',326,by+457)
    box(765,by+260,240,100,'VIT6 动力控制板', ['接收力 / 力矩与设备命令', '动力与设备输出'])
    edge([(700,by+310),(765,by+310)],'cmd','UART6',708,by+299)
    box(765,by+405,240,130,'执行器', ['六推进器', '舵机', '灯光 / 指示灯'])
    edge([(885,by+360),(885,by+405)])

    box(1085,by+60,450,85,'uv_sim · mcu_sim', ['目标解析、串级 PID、六推进器混控'])
    box(1085,by+220,450,100,'Stonefish', ['推进器与水下动力学', '虚拟里程计 / IMU / DVL / 压力 / 相机'])
    box(1085,by+395,450,100,'传感器转发 + nav_sim', ['统一传感器话题、组装位姿 / 速度', '状态反馈；camera_relay 提供拼接图像'])
    edge([(1265,by+145),(1265,by+220)],'cmd','/auv/thrusters_cmd',1280,by+188)
    edge([(1265,by+320),(1265,by+395)],'obs','传感器数据',1280,by+365)
    edge([(1085,by+440),(1073,by+440),(1073,by+180),(1115,by+180),(1115,by+145)],'obs')

    # Explicit off-page-style ports keep feedback out of hardware internals.
    text(65,by+558,'状态回传：MCU → micro-ROS → /zit6/state/*', 'small')
    text(1085,by+545,'状态回传：nav_sim / mcu_sim → /zit6/state/*', 'small')
    ly=by+610
    edge([(55,ly),(105,ly)],label='控制 / 命令',lx=118,ly=ly+5)
    edge([(330,ly),(380,ly)],'obs','观测 / 状态',393,ly+5)
    edge([(620,ly),(670,ly)],'safe','安全保护',683,ly+5)
    text(55,ly+39,'阅读顺序：上位机任务链 → 统一接口 → 选择实机或仿真后端。', 'small')
    text(55,ly+65,'位姿、任务状态与图像通过标注的反馈通道汇集；不把每个订阅者展开成跨区域连线。USBL 当前不参与导航融合。', 'small')
    parts.append('</svg>')
    result = '\n'.join(parts)
    prefix = 'a-' if agent else 'b-'
    for identifier in ['title', 'desc', 'cmd', 'obs', 'safe']:
        result = result.replace(f'id="{identifier}"', f'id="{prefix}{identifier}"').replace(f'url(#{identifier})', f'url(#{prefix}{identifier})')
    result = result.replace('aria-labelledby="title desc"', f'aria-labelledby="{prefix}title {prefix}desc"')
    return result


for agent, filename in [(True, 'with-agent.svg'), (False, 'without-agent.svg')]:
    (ROOT / filename).write_text(diagram(agent), encoding='utf-8')

html = '''<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>游龙 AUV 系统架构</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#edf1f5;color:#20334a;font-family:'Noto Sans CJK SC','Microsoft YaHei',sans-serif}
header{padding:22px 30px;background:white;border-bottom:1px solid #d8e0e8}h1{font-size:23px;margin:0 0 10px}p{margin:8px 0;color:#526479;font-size:14px}
nav{display:flex;flex-wrap:wrap;gap:10px;align-items:center;margin-top:16px}button,a{font:inherit;font-size:14px;border:1px solid #bcc8d5;border-radius:5px;background:#fff;color:#20334a;padding:9px 15px;cursor:pointer;text-decoration:none}button[aria-pressed=true]{background:#203b58;color:white;border-color:#203b58}a{margin-left:auto}
main{padding:20px}section{max-width:1600px;margin:auto;background:white}section[hidden]{display:none}svg{display:block;width:100%;height:auto}body.detail section{width:1600px;max-width:none}body.detail main{overflow:auto}button:focus-visible,a:focus-visible{outline:3px solid #5799d0;outline-offset:3px}
@media print{header,nav{display:none}main{padding:0}body{background:white}section{width:100%!important;max-width:100%!important}@page{size:A3 landscape;margin:8mm}}
</style></head><body><header><h1>游龙 AUV · 架构排布</h1>
<p>共用上层横向排列；实机与仿真各走独立通道。实机内部固定为「传感器 → STM32 → 动力板与执行器」。</p>
<nav aria-label="架构版本"><button id="with" aria-pressed="true">含 Agent · 在研</button><button id="without" aria-pressed="false">不含 Agent</button><button id="zoom" aria-pressed="false">原尺寸查看</button><a id="download" href="with-agent.svg" download>下载 SVG</a></nav></header><main>
<section id="panel-with" aria-label="含 Agent 版本">__WITH__</section>
<section id="panel-without" aria-label="不含 Agent 版本" hidden>__WITHOUT__</section>
</main><script>
for(const name of ['with','without'])document.getElementById(name).addEventListener('click',()=>{for(const other of ['with','without']){document.getElementById(other).setAttribute('aria-pressed',String(name===other));document.getElementById('panel-'+other).hidden=name!==other;}document.getElementById('download').href=name==='with'?'with-agent.svg':'without-agent.svg';});
document.getElementById('zoom').addEventListener('click',e=>{document.body.classList.toggle('detail');e.currentTarget.setAttribute('aria-pressed',String(document.body.classList.contains('detail')));e.currentTarget.textContent=document.body.classList.contains('detail')?'适应窗口':'原尺寸查看';});
</script></body></html>'''
html = html.replace('__WITH__', diagram(True)).replace('__WITHOUT__', diagram(False))
(ROOT / 'index.html').write_text(html, encoding='utf-8')
print(ROOT / 'index.html')
