'use strict';
const $ = id => document.getElementById(id);
const groups = {
  '运动控制':['Backstepping','Sliding','Adaptive'],
  '扰动抑制':['ESO','DOB','NADRC'],
  '数据驱动':['DeePC','Koopman','LSTM-MPC'],
  '强化学习':['DDPG','TD3','SAC','PPO'],
  '混合控制':['RL-PID','RL-ADRC','Residual'],
  '路径规划':['MPPI','LearnedPath']
};
const names = Object.values(groups).flat();
const category = n => Object.keys(groups).find(k => groups[k].includes(n));
const path = n => category(n)==='路径规划';
const repo = 'https://github.com/Agn4869/MarineRoboLab';
const blue='#0066ec', orange='#e37827', grey='#7992a8';
let name, seed, mode=0, compare=true, speed=1, playing=false, frame, last;
const methods=$('method'), seeds=$('seed'), slider=$('scrub'), canvas=$('chart');
for (const [group, list] of Object.entries(groups)) {
  const opt=document.createElement('optgroup');
  opt.label=group;
  list.forEach(n=>opt.append(new Option(atlas[n].title+' · '+n,n)));
  methods.append(opt);
}
function choose(n) {
  const changed=path(n)!==path(name);
  name=n;
  methods.value=n;
  if(changed) mode=0;
  const data=atlas[n];
  seeds.replaceChildren(...Object.keys(data.series).map(k=>new Option((path(n)?'场景 ':'种子 ')+k,k)));
  if (seed in data.series) seeds.value=seed;
  $('category').textContent=category(n)+'  /  '+n;
  $('title').textContent=data.title;
  $('intro').textContent=data.intro;
  $('report').href=repo+'/blob/main/docs/atlas/'+n+'.md';
  $('modes').hidden=$('compare').hidden=path(n);
  document.querySelectorAll('#cards button').forEach(b=>b.classList.toggle('active',b.dataset.id===n));
  selectSeed();
}
function selectSeed(){
  pause();
  seed=seeds.value;
  const m=atlas[name].metrics[seed], plan=path(name);
  const stat=(label,v)=>'<div>'+label+'<strong>'+v.toFixed(3)+'</strong></div>';
  $('metrics').innerHTML=plan ? stat('路径长度 (m)',m.length)+stat('最小净距 (m)',m.clearance)
    : stat('跟踪 RMSE (m)',m.rmse)+stat('舵角总变差 (rad)',m.command_variation);
  const delta=(m.rmse/atlas.PID.metrics[seed]?.rmse-1)*100;
  $('explain').textContent=plan ? (m.success?'成功到达。':'未成功到达。')+'虚线为直线路径，橙色圆为障碍物。仅验证二维质点路径。'
    : '本次 90 秒的东向误差比 PID '+(delta>0?'高':'低')+Math.abs(delta).toFixed(1)+'%。RMSE 越小，说明航线跟踪越准。';
  slider.max=atlas[name].series[seed].length-1;
  slider.value=slider.max;
  refresh();
}
function refresh(){
  $('compare').setAttribute('aria-pressed',compare);
  [...$('modes').children].forEach((b,i)=>b.classList.toggle('active',i===mode));
  const key=(color,label)=>'<span><b style="border-color:'+color+'"></b>'+label+'</span>';
  $('legend').innerHTML=key(blue,name)+(compare&&!path(name)?key(orange,'PID'):'')+
    (mode===0?key(grey,path(name)?'直线':'参考航线'):'');
  draw();
}
function draw(){
  const ctx=canvas.getContext('2d'), w=canvas.clientWidth,h=canvas.clientHeight;
  if(!w||!h)return;
  const dpr=window.devicePixelRatio||1;
  canvas.width=w*dpr; canvas.height=h*dpr; ctx.scale(dpr,dpr);
  const plan=path(name), i=Number(slider.value);
  $('time').textContent=plan?i+' / 40 步':(i/2).toFixed(1)+' / 90 s';
  const series=n=>atlas[n].series[seed].map((r,j)=>mode?[j/2,r[mode+1]]:r.slice(0,2));
  const data=series(name), base=compare&&!plan?series('PID'):[];
  const xmax=plan?40:mode?90:Math.max(1,...data.concat(base).map(p=>p[0]));
  const ref=plan?[[0,0],[40,0]]:mode?[]:Array.from({length:251},(_,k)=>{
    const x=k*xmax/250; return [x,5*(1-Math.cos(x/35))];
  });
  const ys=data.concat(base,ref).map(p=>p[1]);
  let lo=Math.min(...ys),hi=Math.max(...ys);
  const pad=Math.max(.001,(hi-lo)*.11);
  lo-=pad; hi+=pad;
  let width=w-66,height=h-60,left=48,top=26;
  if(plan){
    const scale=Math.min(width/40,height/18);
    left+=(width-scale*40)/2;top+=(height-scale*18)/2;
    width=scale*40;height=scale*18;lo=-9;hi=9;
  }
  const X=x=>left+width*x/xmax,Y=y=>top+height*(hi-y)/(hi-lo);
  function line(points,color,size,dash=[]){
    ctx.beginPath();ctx.setLineDash(dash);ctx.strokeStyle=color;ctx.lineWidth=size;
    points.forEach(([x,y])=>ctx.lineTo(X(x),Y(y)));ctx.stroke();ctx.setLineDash([]);
  }
  ctx.font='11px sans-serif';ctx.fillStyle='#526d87';
  ctx.fillText(['东向 (m)','东向误差 (m)','舵角 (rad)'][mode],4,14);
  const ticks=w<450?4:6;
  for(let j=0;j<=ticks;j++){
    const x=xmax*j/ticks;
    line([[x,lo],[x,hi]],'#e5edf6',1);
    ctx.textAlign='center';ctx.fillText(x.toFixed(0),X(x),Y(lo)+16);
  }
  ctx.fillText(mode?'时间 (s)':'北向 (m)',w/2,h-2);
  for(let j=0;j<=4;j++){
    const y=lo+(hi-lo)*j/4;
    line([[0,y],[xmax,y]],'#dce7f2',1);
    ctx.textAlign='right';ctx.fillText(y.toFixed(hi-lo<2?2:1),left-6,Y(y)+4);
  }
  function circle(x,y,r,c){ctx.beginPath();ctx.arc(X(x),Y(y),r,0,Math.PI*2);ctx.fillStyle=c;ctx.fill();}
  if(plan){
    const [x,y,r]=atlas[name].metrics[seed].circle;
    circle(x,y,r*width/40,'#ffb067');
  }
  line(ref,grey,2,[4,4]);
  if(base.length)line(base,orange,2,[7,4]);
  line(data,'#0066ec30',3);
  line(data.slice(0,i+1),blue,2.8);
  const [x,y]=data[i];
  circle(x,y,9,'#0066ec33');circle(x,y,6,'white');circle(x,y,4,blue);
}
function pause(){
  playing=false;cancelAnimationFrame(frame);
  $('play').textContent='▶';$('play').ariaLabel='播放';
}
function tick(t){
  const step=1000/(path(name)?4:12)/speed;
  if(t-last>=step){
    const n=Math.floor((t-last)/step);
    slider.value=Number(slider.value)+n;last+=n*step;draw();
  }
  if(slider.value===slider.max)pause();
  else frame=requestAnimationFrame(tick);
}
$('play').onclick=()=>{
  if(playing)return pause();
  if(slider.value===slider.max)slider.value=0;
  playing=true;$('play').textContent='Ⅱ';$('play').ariaLabel='暂停';
  last=performance.now();draw();frame=requestAnimationFrame(tick);
};
$('speed').onclick=()=>{speed=speed===4?1:speed*2;$('speed').textContent=speed+'×'};
slider.oninput=()=>{pause();draw()};
methods.onchange=()=>choose(methods.value);
seeds.onchange=selectSeed;
$('compare').onclick=()=>{compare=!compare;refresh()};
[...$('modes').children].forEach((b,i)=>b.onclick=()=>{mode=i;refresh()});
function filter(group){
  [...$('filters').children].forEach(b=>b.classList.toggle('active',b.textContent===group));
  $('cards').replaceChildren();
  for(const n of groups[group]||names){
    const b=document.createElement('button'), data=atlas[n];
    b.dataset.id=n;b.classList.toggle('active',n===name);
    b.innerHTML='<small>'+n+' ↗</small>'+data.title+'<span>'+category(n)+' · '+
      (path(n)?'20 场成功率 '+(data.avg[1]*100)+'%':'平均 RMSE '+data.avg[0].toFixed(3)+' m')+'</span>';
    b.onclick=()=>{choose(n);$('lab').scrollIntoView()};$('cards').append(b);
  }
}
for(const group of ['全部',...Object.keys(groups)]){
  const b=document.createElement('button');b.textContent=group;b.onclick=()=>filter(group);$('filters').append(b);
}
const modal=$('modal');
function popup(html){
  pause();$('content').innerHTML=html;
  if(!modal.open)modal.showModal();
}
const guide=[
  ['选择一个算法','从左上角的算法菜单开始，或在下方图鉴里选择卡片。先试试反步控制，蓝线是算法轨迹，橙线是 PID。'],
  ['看懂曲线','点击播放或拖动进度条，再切换到「跟踪误差」放大航线之间的差异。切换种子可以查看另一组扰动。回放已加速，指标始终按整次实验计算。'],
  ['复现一次实验','这里展示已记录的 Python 仿真，控制曲线每 0.5 秒取样。点击「本地复现实验」复制命令，就能在自己的电脑上改参数、重新运行。']
];
function tour(i){
  popup('<small>操作指南　0'+(i+1)+' / 03</small><h3>'+guide[i][0]+'</h3><p>'+guide[i][1]+'</p><button class="primary" id="next">'+(i<2?'下一步 →':'体验反步控制')+'</button>');
  $('next').onclick=()=>{if(i<2)return tour(i+1);modal.close();choose('Backstepping');mode=1;compare=true;refresh();$('lab').scrollIntoView();$('play').click()};
}
document.querySelectorAll('.guide').forEach(b=>b.onclick=()=>tour(0));
$('run').onclick=()=>{
  const deps=name==='LSTM-MPC'?' torch':['强化学习','混合控制'].includes(category(name))?' stable-baselines3==2.7.1':'';
  const cmd='git clone '+repo+'.git\ncd MarineRoboLab\npython -m pip install numpy matplotlib'+deps+'\npython examples/atlas.py '+name;
  popup('<small>PYTHON 3.12</small><h3>复现 '+name+'</h3><p>准备好 Git 和独立的 Python 环境。首次使用时，在终端依次执行以下命令。已有仓库时跳过克隆步骤。</p><pre id="commands"></pre><p>运行完成后，打开 runs/atlas/'+name+'.png 查看结果。'+(deps?'本实验涉及本地训练，请预留时间。':'')+'</p><button class="primary" id="copy">复制命令</button>');
  $('commands').textContent=cmd;
  $('copy').onclick=async()=>{try{await navigator.clipboard.writeText(cmd);$('copy').textContent='已复制 ✓'}catch{window.getSelection().selectAllChildren($('commands'));$('copy').textContent='已选中，请手动复制'}};
};
filter('全部');choose('Backstepping');
new ResizeObserver(draw).observe(canvas);
