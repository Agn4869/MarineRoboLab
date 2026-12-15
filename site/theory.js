'use strict';
// Slider rows: label, unit, minimum, maximum, increment, initial value.
const readings={
 frames:{
 q:'船头朝北，为什么会向东走？',
 lead:'把地图固定在岸上。蓝箭头表示船相对水的速度，橙箭头表示水相对岸的速度。把它们首尾相接，绿色箭头就是岸上看到的运动方向。',
 knobs:[['艏向 ψ','°',-180,180,1,0],['对水前进速度 u','m/s',0,3,.1,2],['东向海流','m/s',-1.5,1.5,.1,1]],
 prompt:'如果要沿正北航行，应该把船头朝向哪边？',
 preset:['抵消东向海流',-30,2,1],hint:'船头向西偏 30° 时，2 m/s 的前进速度恰好提供 1 m/s 的西向分量。',
 eq:'Ṅ = u cos ψ<br>Ė = u sin ψ + V<sub>E</sub>',
 why:'先旋转，再相加。船体坐标的三个正方向是前、右、下（FRD），地图坐标是北、东、下（NED）。艏向从北顺时针量起。把前进速度投影到北、东两轴，再加海流。航迹角 χ = atan2(Ė, Ṅ)，这里用带正负号的角度，负值表示向西偏。',
 limit:'假设没有对水横移，也没有北向海流。如果输入已经是对地速度，就不能再加一次海流。对地静止时航迹角无定义。',
 code:'函数把船体速度旋转到地图坐标，还能处理横移速度 v。图中取 v = 0，再单独叠加海流。',
 quiz:['关掉推进器，船还会移动吗？','把 u 调到零。只要有海流，船仍会随水漂移，方向由海流决定。']
 },
 inertia:{
 q:'推力没变，为什么加速变慢了？',
 lead:'从静止开始推一条质量为 100 kg 的船。船加速时，周围的水也要跟着加速。把这部分惯性折算成质量，就得到附加质量。',
 knobs:[['恒定推力 X','N',10,100,5,60],['纵向附加质量','kg',0,150,5,50]],
 prompt:'同样的推力下，有效质量加倍，速度曲线的斜率会怎么变？',
 preset:['把有效质量加倍',60,100],hint:'比较两条直线的斜率。推力相同，绿色线的斜率只有蓝色线的一半。',
 eq:'Mν̇ + C(ν)ν + D(ν)ν + g(η) = τ<br>u̇ = X / (m + m<sub>A</sub>)',
 why:'六自由度包含纵荡、横荡、升沉、横摇、纵摇和艏摇。η 记录位置与姿态，ν 记录船体速度与角速度。M 表示惯性，C 表示科氏与向心项，D 表示阻尼，g 表示恢复项，τ 是右侧施加的力与力矩。只保留沿船头方向的惯性和推力，就得到第二行。',
 limit:'图中忽略阻尼、耦合和环境力，只适合解释起步阶段。附加质量描述流体惯性，不改变船体重力。',
 code:'ArmsAUV 的纵向模型联立求解纵荡、升沉和纵摇三个加速度。看 np.linalg.solve 如何用质量矩阵求解。它是六自由度模型的一种降维形式。',
 quiz:['两条线为什么能重合？','把附加质量调到零，两次计算使用同一质量，速度在每个时刻都相等。']
 },
 trim:{
 q:'重力和浮力相等，为什么还会转？',
 lead:'看一艘完全浸没、头朝右的水下机器人。浮力向上、重力向下。两者大小相等，但作用线错开时仍能产生力矩。',
 knobs:[['俯仰角 θ','°',-35,35,1,22],['重心相对浮心向下距离 h','m',-.16,.16,.01,.1]],
 prompt:'重心从浮心下方移到上方，艇还会自动回正吗？',
 preset:['把重心移到浮心上方',22,-.1],hint:'保持抬头角不变，只改变重心位置。观察力矩如何从压低船头变成继续抬高船头。',
 eq:'M<sub>y</sub> = −W h sin θ',
 why:'以浮心为参考点。机器人抬头时，重力作用线到浮心的水平距离为 h sin θ。重力乘这个力臂就是力矩大小。定义抬头为正，重心在下时力矩与倾角反向。',
 limit:'本图用 500 N 的等大重力和浮力，重心距离放大显示。水面船倾斜时浮心会移动，需要进一步考虑稳心和水线面。',
 code:'在纵摇方程中找到 −zg × WEIGHT_N × sin(pitch)。图中单独画出这项，程序还计算阻尼与艉舵效应。',
 quiz:['重心与浮心重合意味着一定稳定吗？','此模型的静水恢复力矩为零。受到微小倾斜后，没有这一项把艇拉回水平。']
 },
 drag:{
 q:'航速翻倍，为什么推力要增加更多？',
 lead:'让船沿直线匀速航行。水阻力朝后，推进器必须给出等大的向前推力。橙点标出当前速度下的阻力。',
 knobs:[['对水前进速度 u','m/s',0,4,.1,1],['二次阻尼系数 d','kg/m',1,10,.5,6]],
 prompt:'先猜一猜，航速翻倍后需要几倍功率？',
 preset:['对照 2 m/s',2,6],hint:'在 d = 6 时，阻力大小从 6 N 增至 24 N，克服阻力的功率从 6 W 增至 48 W。',
 eq:'X<sub>D</sub> = −d |u| u<br>P = −X<sub>D</sub> u',
 why:'绝对值决定阻力随速度增长的幅度，带符号的 u 决定方向。把力乘以速度得到功率。因此在纯二次阻尼下，速度翻倍，阻力变为四倍，功率变为八倍。',
 limit:'只画纵向二次阻尼。实际船舶还会有线性阻尼、兴波阻力和推进损失。这里的机械功率不能直接当作电池功率。',
 code:'源码写成 X_UU × u × abs(u)，负号已包含在系数里。对照图中的 d 时要取相反数。',
 quiz:['顺流时，该把 GPS 航速代入阻力公式吗？','应先扣除海流，得到相对水的速度。随水漂流的物体即使对地很快，对水速度也可能很小。']
 },
 turn:{
 q:'舵已经打过去了，船为什么还在慢慢转？',
 lead:'把舵角突然固定，观察每秒转过多少度。绿色曲线是艏摇角速度 r，曲线的高度并不表示船头已经转过的角度。',
 knobs:[['时间常数 T','s',1,15,1,6],['舵角 δ','°',0,20,1,12]],
 prompt:'把时间常数调大，最后的转速也会改变吗？',
 preset:['换成响应较慢的船',14,12],hint:'稳态值不变。橙点向右移动，表示达到同一响应比例需要更久。',
 eq:'T ṙ + r = Kδ<br>r(t) = Kδ (1 − e<sup>−t/T</sup>)',
 why:'一阶 Nomoto 模型把转向响应简化为一个时间常数 T 和一个增益 K。稳态时 ṙ = 0，所以 r 趋近 Kδ。从静止转向开始，经过 T 秒达到稳态值的约 63.2%。把 r 随时间积分才得到艏向变化。',
 limit:'取 K = 0.4 s⁻¹、无偏置、初始角速度为零。该近似适合固定航速附近的小扰动，不能据此预测大舵角极限回转。',
 code:'check_step 用数值积分与解析解交叉检查，还包含偏置项。源码以弧度计算，图中角度统一换算为度。',
 quiz:['达到稳态后，船会停止转动吗？','只要稳态 r 不为零，艏向就仍在变化。稳定下来的是转速。']
 },
 thrust:{
 q:'两侧推进器怎样让船原地转向？',
 lead:'俯视双推进器船，船头朝上。左右推力相加决定前进的合力，推力之差通过力臂产生转向力矩。',
 knobs:[['期望纵向力 X','N',0,40,1,20],['艏摇力矩 N','N·m',-18,18,.5,5]],
 prompt:'保持转向力矩，能让左右推进器的合力为零吗？',
 preset:['只转向，不前进',0,10],hint:'两侧推力大小相同、方向相反。纵向力抵消，转向力矩相加。',
 eq:'X = F<sub>L</sub> + F<sub>R</sub>　 N = b (F<sub>L</sub> − F<sub>R</sub>)<br>F<sub>L,R</sub> = (X ± N/b) / 2',
 why:'每个推进器离中心线 b = 0.395 m。把力矩除以 b 得到推力差，再与合力联立，左侧取加号，右侧取减号。正力矩对应船头向右转。',
 limit:'这里给出理想推力需求。实际转速上限、反推能力和水动力耦合会限制运动，零纵向合力也不保证船在有流时原地不动。',
 code:'allocate_forces 求左右推力。下一步 command_from_force 按正反推系数换算轴速并处理执行器限制。',
 quiz:['把力矩设成零，左右推力有什么关系？','两侧推力相等，各承担一半纵向力。']
 },
 wave:{
 q:'同一列波，顺浪和迎浪有什么不同？',
 lead:'绿色波形向右传播。船速为正表示顺浪，为负表示迎浪。拖动时间，观察船经过波峰的快慢。',
 knobs:[['波周期 T','s',3,8,.5,5],['沿波向船速 U','m/s',-3,6,.1,2],['时间 t','s',0,6,.05,2]],
 prompt:'先看当前的遭遇频率，再把船速方向反过来。',
 preset:['改为迎浪',5,-2,2],hint:'固定周期 5 秒，比较 +2 和 −2 m/s。迎浪时，船和波峰相向运动，遭遇周期更短。',
 eq:'ω = 2π/T　 k = ω²/g<br>ζ = a cos(kx − ωt)　 ωₑ = ω − kU',
 why:'深水中取重力加速度 g = 9.81 m/s²。把船的位置 x = Ut 代入波面方程，相位就变成 (kU − ω)t。船上看到的波峰频率是 |ωₑ| / (2π)。若船速等于相速 ω/k，理想波峰会相对船静止。',
 limit:'只画一个无流深水波分量，船图标标记采样位置。波面起伏不等于船的升沉响应，后者还要考虑船型和响应算子。',
 code:'WaveTrain.sample 对多组频率使用相同的空间与时间相位关系。各分量幅值来自 JONSWAP 谱，坡度到加速度的映射仅作示意。',
 quiz:['提高船速总能降低遭遇频率吗？','沿波向追上波峰前会降低。超过波的相速后，船开始超越波峰，频率的绝对值又会上升。']
 },
 los:{
 q:'偏离航线以后，船头该往哪边转？',
 lead:'参考航线指向正北。先把船的位置投影到航线上，再从投影点向前走一段距离 Δ。船指向这个前视点的方向，就是 LOS 给出的期望航迹方向。',
 knobs:[['东向偏差 e','m',-20,20,.5,8],['前视距离 Δ','m',4,24,1,12]],
 prompt:'船的位置不动，把前视点移远，需要的修正角会增大吗？',
 preset:['拉长前视距离',8,24],hint:'偏差保持 8 米。把前视距离从 12 米加到 24 米，所需的向西修正从约 34° 减到 18°。',
 eq:'χ<sub>d</sub> = γ − atan2(e, Δ)',
 why:'从船到前视点画一条线。直角三角形的两条直角边分别是横向偏差和前视距离，所以修正角的正切是 e/Δ。航段方位 γ 在图中为 0°。船偏东时 e 为正，要向西修正，因此减去这个角。',
 limit:'LOS 输出期望航迹角。无侧滑、无流时可直接作为艏向参考。有横流时要区分艏向与航迹角，可继续看 ILOS 和 ALOS。',
 code:'calculate 先用航段起终点计算 γ，再用位置投影求有符号横向误差，最后把期望角折回 ±π 范围。',
 quiz:['前视距离越短越好吗？','短前视会放大相同偏差引起的转向要求。若船响应慢或舵角有限，就可能来不及修正，甚至反复越线。']
 },
 estimate:{
 q:'预测深度 4 米，传感器读到 6 米，该信哪一个？',
 lead:'蓝线表示预测的不确定性，橙线表示不同深度与测量结果的吻合程度。曲线越窄，信息越集中。绿色曲线显示两者结合后的估计。',
 knobs:[['测得深度 z','m',2,8,.1,6],['预测方差 P','m²',.25,4,.25,1],['测量噪声方差 R','m²',.25,4,.25,1]],
 prompt:'量测变得更不可靠时，绿色曲线会移向哪一侧？',
 preset:['降低测量可信度',6,1,4],hint:'量测不变，把 R 从 1 调到 4。增益从 0.5 降到 0.2，更新结果从 5 米移到 4.4 米。',
 eq:'K = P / (P + R)<br>ẑ = 4 + K(z − 4)　 P⁺ = (1 − K)P',
 why:'先求量测与预测的差，这个差叫新息。卡尔曼增益 K 决定吸收多少新信息。预测越不确定，P 越大，量测权重越高。图中橙线是把量测固定后，沿候选深度画出的似然。',
 limit:'假设深度被直接测量，预测误差与量测噪声独立、零均值且服从高斯分布。固定偏差和离群点会破坏这个假设。',
 code:'ArmsAUV 的扩展卡尔曼滤波器同时估计多个状态。correct 使用观测矩阵和协方差矩阵。取单个深度状态且观测系数为 1，就得到上面的标量公式。',
 quiz:['更新值正好在中间，需要什么条件？','当 P = R 时 K = 0.5，等权平均成立。仅凭两个数值本身无法判断是否应该等权。']
 },
 feedback:{
 q:'误差越大，舵角就能一直增加吗？',
 lead:'目标艏向减当前艏向得到误差 e。比例项响应眼前的偏差，积分项记住持续的偏差。比较两项之和与舵机真正能执行的指令。',
 knobs:[['艏向误差 e','°',-15,15,1,8],['比例增益 Kp','',0,3,.1,2],['积分贡献','°',-15,15,1,4]],
 prompt:'把比例增益调大，观察指令和实际输出从何时开始分离。',
 preset:['触发舵角上限',12,3,8],hint:'36° 的比例项加 8° 的积分项，合计要求 44°。示意舵机最多执行 25°，多出的 19° 无法立即实现。',
 eq:'δ* = K<sub>p</sub>e + K<sub>i</sub>∫e dt + K<sub>d</sub>ė<br>δ = clip(δ*, −25°, 25°)',
 why:'微分项根据误差变化率提供修正。为了看清限幅，图中取微分项为零，直接调整积分项对舵角的贡献。角度误差应先取最短转角，例如从 359° 到 1° 只需右转 2°。',
 limit:'图中是单个时刻的 PI 指令，未模拟船的闭环运动。若舵角已经饱和，积分仍持续增长，误差反向后可能需要很久才能恢复。',
 code:'PIDController.update 计算积分候选值、误差差分和输出限幅。继续向下读可以看到积分抗饱和逻辑。图中的 ±25° 仅为教学设置。',
 quiz:['误差回到零，输出也一定是零吗？','把误差调到零，保留积分贡献。积分记住了先前的偏差，仍可提供抵消恒定扰动所需的舵角。']
 },
 station:{
 q:'已经回到目标位置，为什么还要向后推？',
 lead:'目标是让船停在一个点。只看东西方向，向东为正。即使位置误差已经归零，船也可能带着速度冲过目标。',
 knobs:[['相对目标的东向位置 e','m',-5,5,.1,2],['东向速度 v','m/s',-2,2,.1,-.4]],
 prompt:'如果到达目标时速度还不为零，该向哪边施力？',
 preset:['带着速度经过目标',0,1],hint:'位置反馈为零，速度反馈仍给出 20 N 的向西指令，相当于提前刹车。',
 eq:'F<sub>E</sub> = −K<sub>p</sub>e − K<sub>d</sub>v',
 why:'这里 e 定义为实际位置减目标位置。位置增益 8 N/m 像弹簧，把船拉向目标。速度增益 20 N·s/m 像阻尼器，抑制快速移动。船正在返回时，这两项可能方向相反。',
 limit:'这里把动力定位简化为单轴 PD，假设可直接施加横向力。普通双桨船不一定能产生这种力。恒定环境力还会让纯 PD 留下稳态偏差。',
 code:'完整控制器同时处理北、东和艏向，先按姿态旋转反馈，再加入积分项并更新参考滤波器。要实际执行，还需分配到各推进器。',
 quiz:['有 16 N 持续向东的外力，船静止时会停在哪里？','忽略其他作用，平衡条件是 −8e + 16 = 0，因此会停在目标以东 2 米。积分反馈可用于补偿这种持续偏差。']
 }
};
const el=id=>document.getElementById(id);
const number=i=>String(i+1).padStart(2,'0');
const mapLinks=new Map(notes.map(([id,g,name])=>[id,`<a href="research.html#map/${id}"><i style="background:${groups[g][1]}"></i>${name} ↗</a>`]));
const parts=['船舶水动力学','运动控制系统'];
lessons.forEach((l,i)=>{
  if(i===0||i===7)el('toc').insertAdjacentHTML('beforeend','<strong>'+parts[+(i===7)]+'</strong>');
  el('toc').insertAdjacentHTML('beforeend',`<a href="#${l.id}"><b>${number(i)}</b>${l.name}</a>`);
  el('pick').add(new Option(number(i)+'　'+l.name,l.id));
});
el('pick').onchange=()=>location.hash=el('pick').value;
function render(){
  const i=Math.max(0,lessons.findIndex(l=>l.id===location.hash.slice(1)));
  const l=lessons[i],lesson=readings[l.id];
  const back=new URLSearchParams(location.search).get('chapter');
  const chapter=/^(?:[1-9]|1[0-6]|[ABCDX])-[1-8]$/.test(back||'') ? back : l.chapter.split(' ')[0]+'-1';
  el('back').href='handbook.html#'+chapter;
  el('back').textContent='返回章节';
  document.title=l.name+' · 理论学习 · MarineRoboLab';
  el('pick').value=l.id;
  document.querySelectorAll('#toc a').forEach((a,j)=>j===i?a.setAttribute('aria-current','page'):a.removeAttribute('aria-current'));
  el('part').textContent=number(i)+' / '+lessons.length+'　'+parts[+(i>=7)]+'　·　参考章节 '+l.chapter;
  el('question').textContent=lesson.q;
  for(const k of ['lead','why'])el(k).textContent=lesson[k];
  el('equation').innerHTML=lesson.eq;
  el('limit').textContent='适用条件　'+lesson.limit;
  el('detail').textContent=lesson.code;
  el('src').textContent=l.file.split('/').pop()+' · '+l.symbol+' ↗';
  // Pin the teaching excerpts so line numbers survive subsequent refactors.
  el('src').href='https://github.com/Agn4869/MarineRoboLab/blob/17881bb45e8a4088e2e1c254cec3fa92a41565ec/'+(l.file.startsWith('examples/')?'':'src/simulation/simulation/')+l.file+'#L'+l.line;
  el('nodes').innerHTML=l.ids.map(id=>mapLinks.get(id)).join('');
  el('quiz').open=false;
  el('quiz').querySelector('summary').textContent='想一想　'+lesson.quiz[0];
  el('quiz').querySelector('p').textContent=lesson.quiz[1];
  el('step').innerHTML=(i?`<a href="#${lessons[i-1].id}">← ${lessons[i-1].name}</a>`:'<a href="research.html#map">知识图谱</a>')+(i+1<lessons.length?`<a class="primary" href="#${lessons[i+1].id}">下一讲　${lessons[i+1].name} →</a>`:'<a class="primary" href="research.html#sea">对比海况 →</a>');
  el('knobs').innerHTML=lesson.knobs.map(([name,unit,min,max,step,val],j)=>`<label for="k${j}">${name}<output for="k${j}"></output></label><input id="k${j}" type="range" min="${min}" max="${max}" step="${step}" value="${val}">`).join('');
  const inputs=[...el('knobs').querySelectorAll('input')];
  function update(){
    const values=inputs.map((input,j)=>{
      const text=input.value+' '+lesson.knobs[j][1];
      input.previousElementSibling.querySelector('output').value=text;
      input.setAttribute('aria-valuetext',text);
      return +input.value;
    });
    const [drawing,legend,main,detail]=drawings[l.id](...values);
    el('diagram').innerHTML=grid+drawing;
    el('diagram').setAttribute('aria-label',l.name+'。'+main+'。'+detail);
    el('legend').innerHTML=legend.map((name,j)=>name?`<span><i style="background:${[blue,gold,mint][j]}"></i>${name}</span>`:'').join('');
    const example=values.every((v,j)=>v===lesson.preset[j+1]);
    el('preset').setAttribute('aria-pressed',example);
    el('hint').textContent=example?lesson.hint:lesson.prompt;
    el('result').innerHTML=`<b>${main}</b>${detail}`;
  }
  el('knobs').oninput=update;
  el('reset').onclick=()=>{inputs.forEach(input=>input.value=input.defaultValue);update();};
  el('preset').textContent=lesson.preset[0]+' →';
  el('preset').onclick=()=>{inputs.forEach((input,j)=>input.value=lesson.preset[j+1]);update();};
  update();
  window.scrollTo(0,0);
}
window.addEventListener('hashchange',render);
render();
