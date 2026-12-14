'use strict';
const el = id => document.getElementById(id);
const lab = 'https://github.com/Agn4869/MarineRoboLab';
const fmu = 'https://github.com/Agn4869/MarineRoboSim';
const assets = 'https://github.com/Agn4869/MarineRoboAssets';
const lessons = {
  model: `<div><small>MarineRoboLab × MarineRoboSim</small>
    <h3>谁来计算下一刻的船位？</h3>
    <p>本页用 S175 内置三自由度模型，制导和 PID 给出控制量，由数值积分器更新船位。切换上方 LOS 和 ALOS，对比相同水流中的航迹。</p>
    <a href="${lab}/blob/main/viewer/compare.py">查看仿真代码 ↗</a>
    <a href="${fmu}">MarineRoboSim 源码 ↗</a></div>
    <div><b>先复现 S175，再检查自己的 FMU</b>
    <p>在 MarineRoboLab 根目录安装 NumPy 后运行 <code>python viewer/compare.py --no-browser</code>。如果已有授权的 FMU，可在模型仓库根目录检查 FMI 2.0 联合仿真接口与 18 个变量。仓库提供 PVS 和 Simulink 教学模型，不附带 FMU，检查通过后仍需适配控制量和单位。</p>
    <pre>python -m pip install -r python/requirements.txt
python python/check_model.py path/to/ship.fmu</pre></div>`,
  mqtt: `<div><small>MarineRoboSim / Python</small>
    <h3>从模型到外部接收端</h3>
    <p>Python 运行器读取 FMU 状态，通信桥将局部北、东坐标换算为经纬度，再向 MQTT 服务器发布 JSON。外部程序订阅状态主题 <code>4321</code>，控制命令走反方向的 <code>1234</code>。两个主题都可配置。C++ 版本还支持 UDP。</p>
    <a href="${fmu}/blob/main/python/README.md">启动说明 ↗</a>
    <a href="${fmu}/blob/main/python/usv_simulator/mqtt_bridge.py">报文编码器 ↗</a></div>
    <div><b>如何在本地看一帧？</b>
    <p>在回放中选择「MQTT 报文」可直接复制样例。要接收自己的数据，先配置模型路径和本地 MQTT 服务器，在模型仓库启动运行器。另开终端用 Mosquitto 客户端订阅本机默认主题。</p>
    <pre>cd python
python main.py --config config/usv.yaml</pre>
    <pre>mosquitto_sub -h 127.0.0.1 -t 4321 -v -C 1</pre>
    <p>Sim 回放把 S175 状态送入同一编码器，发布调用在本地截获。原点取北纬 30°、东经 120°，消息时间为教学模拟值；实际桥使用系统时间。</p></div>`,
  display: `<div><small>MarineRoboLab × MarineRoboStudio</small>
    <h3>同一艘船，两种显示方式</h3>
    <p><a href="https://fmu.agncode.top/">打开 AgnSim 近海试验区 ↗</a>网页端可切换机型和视角。二维上位机订阅 ROS 2 的 Odometry，显示位置、航向和历史航迹，用 Path 下发航线。三维站 MarineRoboStudio 用于观察船体姿态与场景，源码访问受限。</p>
    <p>Sim 页的斜视图是浏览器绘制的示意图。MQTT 到 ROS 2 的字段转换、三维站实时同步仍需联调，不能直接把 4321 当作 Odometry。</p>
    <a href="${lab}/tree/main/src/operator_ui">二维上位机 ↗</a>
    <a href="${lab}/blob/main/docs/integration.md#signals">坐标约定 ↗</a></div>
    <div><b>在本地查看三船演示</b>
    <p>准备 ROS 2 Jazzy 和包依赖后，在工作区根目录构建。两个终端都要加载 ROS 和工作区环境。启动后打开 <code>http://127.0.0.1:8765</code>。</p>
    <pre>source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select marine_operator_ui
source install/setup.bash
ros2 run marine_operator_ui operator_ui</pre>
    <pre>source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run marine_operator_ui operator_ui_demo</pre></div>`,
  assets: `<div><small>MarineRoboAssets</small>
    <h3>船体外形与运动方程分开管理</h3>
    <p>从 UVDMS 双臂水下机器人入手，查看 CAD、URDF、网格和 MuJoCo 示例。它是独立的机械资产案例，和Sim 回放的 S175 船型不同。使用前请核对来源和许可。</p>
    <a href="${assets}/blob/main/README.zh-CN.md">资产与示例 ↗</a>
    <a href="${assets}/blob/main/NOTICE.md">许可和署名 ↗</a></div>
    <div><b>接入新船型前，先检查三件事</b>
    <p>① 用米、千克统一单位，核对原点、质量与惯量。<br>② 检查显示网格与碰撞体。仅有几何资产无法推算浮力、阻尼或推力。<br>③ 选定一个仿真时钟。由外部模型提供位姿时，三维端只回放同一时刻的数据，避免重复积分。</p>
    <a href="${lab}/blob/main/docs/integration.md">四个项目的分工 ↗</a></div>`
};
const params = new URLSearchParams(location.search);
const law = el('law'), slider = el('position'), canvas = el('water');
law.value = params.get('law')==='los'?'los':'alos';
let tilted = params.get('view')!=='flat';
let packet = params.get('tab')==='packet';
let running=false, speed=8, last, animation;
const frames = () => replay[law.value].frames;
const current = () => frames()[Number(slider.value)];
const press = (id,on) => el(id).setAttribute('aria-pressed',on);
const deg = Math.PI/180;

function draw(){
  const w=canvas.clientWidth, h=canvas.clientHeight, dpr=window.devicePixelRatio||1;
  if(!w||!h)return;
  canvas.width=w*dpr;canvas.height=h*dpr;
  const ctx=canvas.getContext('2d');
  ctx.scale(dpr,dpr);
  const angle=tilted?-.45:0, foreshorten=tilted ? 0.62 : 1;
  const scale=Math.min(w,h/foreshorten)/(tilted?100:78);
  const c=Math.cos(angle), s=Math.sin(angle);
  function xy(e,n){
    return [w/2+scale*(e*c-n*s),h/2-foreshorten*scale*(e*s+n*c)];
  }
  function stroke(points,color,width,dash=[]){
    ctx.beginPath();ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);
    for(const p of points)ctx.lineTo(...p);
    ctx.stroke();ctx.setLineDash([]);
  }
  function dot(p,r,color){
    ctx.fillStyle=color;ctx.beginPath();ctx.arc(...p,r,0,Math.PI*2);ctx.fill();
  }
  for(let a=-150;a<=150;a+=5){
    const grid=a===0?'#e0fcff42':a%10?'#cefaff0b':'#cefaff19';
    stroke([xy(a,-150),xy(a,150)],grid,1);
    stroke([xy(-150,a),xy(150,a)],grid,1);
  }
  ctx.font='12px sans-serif';ctx.fillStyle='#c2ebff';
  ctx.fillText('5 m / 格',5,h-6);
  ctx.save();ctx.translate(w-25,36);ctx.rotate(Math.atan2(s,c*foreshorten));
  ctx.textAlign='center';ctx.fillText('N',0,-15);
  stroke([[-5,6],[0,-9],[5,6],[0,3],[-5,6]],'#cff6ff',1.5);ctx.restore();
  const pts=replay.path.map(p=>xy(...p));
  stroke(pts,'#c5e2f3',1.7,[6,5]);
  for(const p of pts){dot(p,5,'#ffce6a44');dot(p,3,'#ffce6a')}
  const track=frames().slice(0,Number(slider.value)+1).map(r=>xy(r.east,r.north));
  stroke(track,'#48fce52b',8);stroke(track,'#59ffe2',2.7);
  const [x,y]=track.at(-1), yaw=current().packet.content.heading*deg+angle;
  ctx.translate(x,y);ctx.rotate(Math.atan2(Math.sin(yaw),Math.cos(yaw)*foreshorten));
  if(w<430)ctx.scale(.75,.75);
  function polygon(points,color){
    ctx.fillStyle=color;ctx.beginPath();
    for(const p of points)ctx.lineTo(...p);
    ctx.closePath();ctx.fill();
  }
  polygon([[-7,12],[-16,42],[0,29],[16,42],[7,12]],'#acfaff36');
  dot([0,0],22,'#5cdffe30');
  polygon([[-9,16],[-9,-6],[0,-24],[9,-6],[9,16]],'#06335a');
  polygon([[-7,14],[-7,-6],[0,-21],[7,-6],[7,14]],'#f1fbff');
  ctx.fillStyle='#f9ab39';ctx.fillRect(-6,-3,12,9);
  ctx.fillStyle='#10527a';ctx.fillRect(-4,-7,8,5);ctx.fillRect(-4,8,8,4);
}
function update(){
  const row=current(), data=row.packet.content;
  el('clock').textContent=row.t.toFixed(1)+' / '+frames().at(-1).t.toFixed(1)+' s';
  el('seq').textContent='帧 #'+row.packet.head.packageSeq;
  const fields=[['北向 (m)',row.north],['东向 (m)',row.east],['航向 (°)',data.heading],
    ['航迹向 (°)',data.course],['对地速度 (m/s)',data.speed],['艏摇角速度 (rad/s)',data.angularZ]];
  el('values').innerHTML=fields.map(([label,value])=>
    '<div><span>'+label+'</span><strong>'+value.toFixed(3)+'</strong></div>').join('');
  el('json').textContent=JSON.stringify(row.packet,null,2);
  el('copy').textContent='复制 JSON';
  el('share').textContent='复制当前视图链接 ↗';
  draw();
}
function setView(tilt,showPacket){
  tilted=tilt;packet=showPacket;
  press('flat',!tilted);press('tilt',tilted);press('packet',packet);press('state',!packet);
  el('message').hidden=!packet;el('readings').hidden=packet;
  update();
}
function load(frame){
  slider.max=frames().length-1;
  slider.value=frame;
  el('score').textContent='全程横向误差 RMS　'+replay[law.value].rms.toFixed(3)+' m　·　流速 0.2 m/s';
  setView(tilted,packet);
}
function stop(){
  running=false;cancelAnimationFrame(animation);el('play').textContent='▶';el('play').ariaLabel='播放';
}
function tick(now){
  if(now-last>=500/speed){
    const count=Math.floor((now-last)*speed/500);
    last+=count*500/speed;slider.value=Number(slider.value)+count;update();
  }
  if(slider.value===slider.max)stop();
  else animation=requestAnimationFrame(tick);
}
el('play').onclick=()=>{
  if(running)return stop();
  if(slider.value===slider.max)slider.value=0;
  running=true;last=performance.now();el('play').textContent='Ⅱ';el('play').ariaLabel='暂停';
  update();animation=requestAnimationFrame(tick);
};
slider.oninput=()=>{stop();update()};
law.onchange=()=>{stop();load(slider.value)};
el('speed').onclick=()=>{speed=speed===16?1:speed*2;el('speed').textContent=speed+'×'};
el('flat').onclick=()=>setView(false,packet);
el('tilt').onclick=()=>setView(true,packet);
el('state').onclick=()=>setView(tilted,false);
el('packet').onclick=()=>setView(tilted,true);
async function copy(id,text){
  stop();
  try{await navigator.clipboard.writeText(text);el(id).textContent='已复制 ✓'}
  catch{window.prompt('请选择并复制',text)}
}
el('copy').onclick=()=>copy('copy',el('json').textContent);
el('share').onclick=()=>{
  const link=new URL(location.href);
  link.search=new URLSearchParams({law:law.value,frame:slider.value,view:tilted?'tilt':'flat',tab:packet?'packet':'state'});
  copy('share',link.href);
};
function lesson(){
  const key=location.hash.slice(1);
  const active=Object.hasOwn(lessons,key)?key:'model';
  el('lesson').innerHTML=lessons[active];
  for(const a of document.querySelectorAll('.routes a'))a.setAttribute('aria-current',a.hash==='#'+active);
  const gallery = active==='display' || active==='assets';
  el('demo').hidden=gallery;
  if(gallery) stop();
  if(key===active && !gallery) el('projects').scrollIntoView();
  if(gallery) window.scrollTo(0,0);
}
load(/^\d+$/.test(params.get('frame'))?params.get('frame'):188);
new ResizeObserver(draw).observe(canvas);
window.addEventListener('hashchange',lesson);
lesson();
