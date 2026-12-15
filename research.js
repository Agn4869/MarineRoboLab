'use strict';
const $=id=>document.getElementById(id);
const nodes=notes.map(([id,g,label,year,ref,q,body,caution,links])=>
  ({id,g,label,year,ref,q,body,caution,links:links.split(' '),color:groups[g][1]}));
const lookup=new Map(nodes.map(n=>[n.id,n]));
const years=[...new Set(nodes.map(n=>n.year))].sort((a,b)=>a-b);
const paths=[
  ['船为什么会偏航？','海流、侧滑和制导的关系','planar current los ilos alos vector'],
  ['保留 PID，让策略帮忙','从传统反馈到残差强化学习','nomoto pid adrc ddpg td3 ppo residual'],
  ['从方程到世界模型','哪些变化值得让网络学习？','mmg drag koopman lstm mpc world dreamer'],
  ['读懂一片海','从风浪谱到船体响应','pm jonswap rao six kalman observer']
].map(([title,desc,ids])=>({title,desc,ids:ids.split(' ')}));
let timeline=false, selected=null, path=null, timer=null, zoom=1;
const view=$('viewport'), graph=$('network');
const svg=(tag,attrs,body='')=>'<'+tag+' '+Object.entries(attrs).map(([key,v])=>key+'="'+v+'"').join(' ')+'>'+body+'</'+tag+'>';
const text=(x,y,content,attrs={})=>svg('text',{x,y,'text-anchor':'middle',...attrs},content);
const circle=(cx,cy,r,fill,attrs)=>svg('circle',{cx,cy,r,fill,...attrs});
const line=(x1,y1,x2,y2,stroke,extra={})=>svg('line',{x1,y1,x2,y2,stroke,...extra});
function positions(){
  // Piecewise time scale preserves room for the densely sampled recent years.
  const stops=[[1920,75],[1960,197],[1990,376],[2000,500],[2010,656],[2015,790],[2020,980],[2024,1080]];
  function timeX(year){
    const i=stops.findIndex(([y])=>year<=y);
    const [y,x]=stops[i-1], [end,to]=stops[i];
    return x+(to-x)*(year-y)/(end-y);
  }
  let background='';
  if(timeline) for(const [y,x] of stops){
    background+=text(x,27,y,{fill:'#747781','font-size':14})+line(x,39,x,607,'#e4e8ee',{'stroke-dasharray':'3 5'});
  }
  groups.forEach(([label,color],g)=>{
    const items=nodes.filter(n=>n.g===g);
    if(timeline)items.sort((a,b)=>a.year-b.year);
    const cx=202+(g%3)*365,cy=158+Math.floor(g/3)*313;
    const row=45+g*94;
    if(timeline){
      background+=svg('rect',{x:8,y:row,width:1124,height:92,rx:10,fill:color,opacity:.039});
      background+=text(24,row+20,label,{fill:color,'text-anchor':'start','font-weight':640,'font-size':15});
    }else{
      background+=text(cx,cy-122,label,{fill:color,'font-weight':650,'font-size':17});
      background+=svg('ellipse',{cx,cy,rx:151,ry:104,fill:color,opacity:.035});
    }
    const slots=[-200,-200,-200];
    items.forEach((n,i)=>{
      if(timeline){
        const x=timeX(n.year);
        let j=[0,1,2].find(v=>Math.abs(x-slots[v])>112);
        if(j===undefined) j=slots.indexOf(Math.min(...slots));
        slots[j]=x;
        n.x=x;n.y=row+[46,73,20][j];
      }else{
        const a=(i-1)*Math.PI*2/(items.length-1)-Math.PI/2+.24*(g%2);
        n.x=cx+(i?125*Math.cos(a):0);
        n.y=cy+(i?85*Math.sin(a):0);
      }
      n.major=i===0;
    });
  });
  return background;
}
function draw(){
  const limit=years[+$('year').value];
  let content=positions();
  const available=nodes.filter(n=>n.year<=limit);
  const related=new Set(selected?[selected.id,...selected.links,...nodes.filter(n=>n.links.includes(selected.id)).map(n=>n.id)]:[]);
  const active=path?path.ids.slice(0,path.ids.indexOf(selected.id)+1):null;
  const pairs=new Set();
  function connect(a,b,step=false){
    if(!a||!b||a.year>limit||b.year>limit)return;
    const pair=[a.id,b.id].sort().join(':');
    if(!step&&pairs.has(pair))return;
    pairs.add(pair);
    const focused=step||(!path&&selected&&(a===selected||b===selected));
    if(timeline && !focused && a.g!==b.g)return;
    const mid=(a.x+b.x)/2;
    content+=svg('path',{d:'M'+a.x+','+a.y+' C'+mid+','+a.y+' '+mid+','+b.y+' '+b.x+','+b.y,
      fill:'none',stroke:focused?'#0879e0':a.g===b.g?a.color:'#779cce',
      'stroke-width':focused?2.5:1.2,opacity:focused?.85:selected?.09:.35,
      'stroke-dasharray':a.g!==b.g&&!focused?'4 5':'none'});
  }
  for(const n of available)for(const id of n.links)connect(n,lookup.get(id));
  if(active)active.slice(1).forEach((id,i)=>connect(lookup.get(active[i]),lookup.get(id),true));
  for(const n of available){
    const focused=active?active.includes(n.id):!selected||related.has(n.id);
    const r=timeline?8:n.major?21:13;
    const offset=n.x>986?-1:1;
    const label=timeline?text(n.x+offset*14,n.y+5,n.label,{'text-anchor':offset===1?'start':'end'}):text(n.x,n.y+r+18,n.label);
    const halo=circle(n.x,n.y,r+7,n.color,{opacity:selected===n?.26:.11,stroke:n.color,'stroke-width':selected===n?4:0});
    content+=svg('g',{'data-id':n.id,class:'node',role:'button',tabindex:0,'aria-label':n.label+' '+n.year,opacity:focused?1:.32},
      '<title>'+n.year+' · '+n.q+'</title>'+halo+circle(n.x,n.y,r,n.color,{stroke:'white','stroke-width':2})+label);
  }
  graph.innerHTML=content;
  $('date').textContent=limit;
  $('visible').textContent=available.length+' / '+nodes.length+' 节点';
}
function resize(){
  const width=Math.min(view.clientWidth,view.clientHeight*1140/640);
  const w=Math.max(width,innerWidth<=800?830:0)*zoom;
  graph.style.width=w+'px';
  graph.style.minWidth='0';
  graph.style.margin='auto';
  graph.style.height=Math.max(view.clientHeight,w*640/1140)+'px';
}
function center(){
  if(!selected)return;
  const el=graph.querySelector('[data-id="'+selected.id+'"]');
  if(!el)return;
  const a=el.getBoundingClientRect(),b=view.getBoundingClientRect();
  if(a.left<b.left||a.right>b.right||a.top<b.top||a.bottom>b.bottom){
    view.scrollLeft+=a.left-b.left+(a.width-b.width)/2;
    view.scrollTop+=a.top-b.top+(a.height-b.height)/2;
  }
}
function scale(z,x=view.clientWidth/2,y=view.clientHeight/2){
  const fraction=(x+view.scrollLeft)/view.scrollWidth, vertical=(y+view.scrollTop)/view.scrollHeight;
  zoom=Math.min(4,Math.max(.4,z));resize();
  view.scrollLeft=fraction*view.scrollWidth-x;view.scrollTop=vertical*view.scrollHeight-y;
}
$('minus').onclick=()=>scale(zoom/1.25);
$('plus').onclick=()=>scale(zoom*1.25);
$('fit').onclick=()=>{zoom=Math.min(1,view.clientWidth/830,view.clientHeight/466);resize();};
view.onwheel=e=>{
  if(!e.deltaY)return;
  e.preventDefault();
  const b=view.getBoundingClientRect();
  scale(zoom*(e.deltaY>0?.9:1.11),e.clientX-b.left,e.clientY-b.top);
};
let drag;
view.onpointerdown=e=>{
  if(e.pointerType!=='mouse'||e.target.closest('.node'))return;
  view.setPointerCapture(e.pointerId);
  drag=[e.clientX,e.clientY,view.scrollLeft,view.scrollTop];
};
view.onpointermove=e=>{if(drag){view.scrollLeft=drag[2]+drag[0]-e.clientX;view.scrollTop=drag[3]+drag[1]-e.clientY;}};
view.onlostpointercapture=()=>{drag=null;};
new ResizeObserver(resize).observe(view);
function stop(){
  clearInterval(timer);timer=null;$('play').textContent='▶';$('play').ariaLabel='按年代播放';
}
function read(id,story=null){
  stop();
  selected=lookup.get(id);
  if(!timeline && location.hash.startsWith('#map/') && location.hash!=='#map/'+id){
    history.replaceState(null,'',selected?'#map/'+id:'#map');
  }
  path=story;
  if(selected && (path || selected.year>years[+$('year').value]))$('year').value=years.length-1;
  $('reader').hidden=!selected;
  $('intro').hidden=!!selected;
  if(selected){
    const n=selected, i=path?path.ids.indexOf(id):0;
    const url=n.ref.startsWith('https:')?n.ref:'https://doi.org/'+n.ref;
    $('reader').innerHTML='<div class="row"><b style="color:'+n.color+'">'+n.label+' · '+n.year+'</b><button id="close">收起 ×</button></div>'+
      '<h3>'+n.q+'</h3><p>'+n.body+'</p><span>注意　'+n.caution+'</span><div class="row"><a target="_blank" rel="noopener" href="'+url+'">阅读原文 ↗</a><a href="#sea">看案例 →</a></div>'+
      (path?'<div class="row"><button id="prev">上一步</button><span>'+(i+1)+' / '+path.ids.length+'</span><button id="next">'+(i===path.ids.length-1?'完成':'下一步')+'</button></div>':'');
    const chaptersForNode=chapters.filter(c=>c.nodes.includes(id));
    if(chaptersForNode.length){
      const block=document.createElement('details');
      block.innerHTML='<summary>理论章节 · '+chaptersForNode.length+'</summary>'+
        chaptersForNode.map(c=>'<a class="lesson" href="handbook.html#'+c.id+'-1">'+c.id+'　'+c.title+' →</a>').join('');
      $('reader').append(block);
    }
    const relatedLessons=lessons.filter(l=>l.ids.includes(id));
    for(const l of relatedLessons){
      const a=document.createElement('a');
      a.className='lesson';a.href='theory.html#'+l.id;a.textContent='交互讲解 · '+l.name+' →';
      $('reader').append(a);
    }
    $('close').onclick=()=>read(null);
    if(path){
      $('prev').disabled=i===0;
      $('prev').onclick=()=>read(path.ids[i-1],path);
      $('next').onclick=()=>i===path.ids.length-1?read(null):read(path.ids[i+1],path);
    }
    $('reader').parentElement.scrollTop=0;
  }
  [...$('paths').children].forEach((el,i)=>el.setAttribute('aria-pressed',paths[i]===path));
  draw();center();
}
paths.forEach(p=>{
  const btn=document.createElement('button');
  btn.innerHTML=p.title+'<span>'+p.ids.length+' 步 · '+p.desc+'</span>';
  btn.onclick=()=>read(p.ids[0],p);$('paths').append(btn);
});
function clickable(svg,attr,callback){
  function choose(e){
    const t=e.target.closest('['+attr+']');
    if(!t)return;
    e.preventDefault();callback(t.getAttribute(attr));
  }
  svg.onclick=choose;
  svg.onkeydown=e=>{if(e.key==='Enter'||e.key===' ')choose(e);};
}
clickable(graph,'data-id',id=>read(id));
$('year').max=years.length-1;
$('year').value=years.length-1;
$('year').oninput=()=>read(null);
$('all').onclick=()=>{$('year').value=years.length-1;read(null);};
$('play').onclick=()=>{
  if(timer)return stop();
  read(null);
  if(+$('year').value===years.length-1)$('year').value=0;
  draw();
  timer=setInterval(()=>{
    $('year').stepUp();draw();
    if(+$('year').value===years.length-1)stop();
  },1150);
  $('play').textContent='Ⅱ';$('play').ariaLabel='暂停';
};
function page(){
  const [mode,id]=(location.hash.slice(1)||'map').split('/');
  timeline=mode==='timeline';
  $('atlas').hidden=mode==='sea';$('sea').hidden=mode!=='sea';
  document.querySelectorAll('nav a').forEach(a=>a.hash==='#'+mode?a.setAttribute('aria-current','page'):a.removeAttribute('aria-current'));
  $('edition').textContent=timeline?'02　/　MILESTONES':'01　/　KNOWLEDGE';
  $('title').textContent=timeline?'运控演进':'知识图谱';
  document.title=(mode==='sea'?'海况与扰动':$('title').textContent)+' · MarineRoboLab';
  $('intro').textContent=timeline?'按文献年份看六条技术线。早期年份压缩显示。点一个圆，看看它解决了什么问题。':'从一次偏航出发，探索 32 个知识点。点圆看解释，滚轮缩放，拖动画布。也可以沿专题逐步点亮。';
  $('key').textContent='颜色表示技术方向，连线表示学习关联。年份来自所引论文、预印本或教材，圆大小不代表引用量。';
  stop();resize();
  if(mode==='map' && lookup.has(id))read(id);
  else{draw();center();}
  window.scrollTo(0,0);
}
window.addEventListener('hashchange',page);
$('query').oninput=()=>{
  const term=$('query').value.trim().toLowerCase();
  $('found').hidden=!term;
  const matches=nodes.filter(n=>[n.label,n.body,n.q,n.year,groups[n.g][0]].join(' ').toLowerCase().includes(term));
  $('found').innerHTML=matches.length?'':'未找到相关条目';
  for(const n of matches){
    const btn=document.createElement('button');
    btn.textContent=n.label+' · '+n.year;
    btn.onclick=()=>{
      if($('atlas').hidden){location.hash='map';page();}
      read(n.id);$('found').hidden=true;$('query').value='';
    };
    $('found').append(btn);
  }
};
$('query').onkeydown=e=>{
  if(e.key==='Enter')$('found').querySelector('button')?.click();
  if(e.key==='Escape')$('found').hidden=true;
};
document.addEventListener('click',e=>{if(!e.target.closest('.search'))$('found').hidden=true;});
page();

// All charts use the published snapshot, never an in-browser training run.
const colors=['#006ddd','#008875','#9044bc'];
const mean=a=>a.reduce((v,w)=>v+w,0)/a.length;
const filters=['east','height','drag'];
const card=([tag,title,body])=>'<article><small>'+tag+'</small><h3>'+title+'</h3><p>'+body+'</p></article>';
$('concepts').innerHTML=[
  ['01　/　CURRENT','船头朝北，为什么往东走？','船相对水的速度还要加上海流，才是对地速度。向东 0.18 m/s 的水流，若不修正，十秒就把船带向东侧 1.8 米。'],
  ['02　/　WAVES','同一波高，每次都一样吗？','有效波高描述一段海面的统计尺度。这里把不同频率的波叠加，改变种子就改变相位。遇到波峰的时刻会变，舵的动作也会变。'],
  ['03　/　MISMATCH','同样的舵角，为何转得不同？','艏摇阻尼会抑制转动。调高这里的非线性阻尼，转弯越快，额外阻力矩越明显。控制器仍用原来的设置。']
].map(card).join('');
$('clusters').innerHTML=colors.map((c,i)=>'<span><i style="background:'+c+'"></i>组 '+(i+1)+'</span>').join('');
$('method').textContent='每种控制器取东向均方根误差与累计舵角变化的均值，共六个数。按列标准化，在全部 27 组上做 K-means 聚类（预设三组），再用主成分分析投影。横、纵轴分别解释 '+studies.variance.map(v=>(100*v).toFixed(1)+'%').join(' 和 ')+' 的方差。距离近意味着控制表现相似，颜色没有优劣顺序。';
function chooseCase(i){
  const c=studies.cases[i];
  for(const key of filters)$(key).value=c[key];
  let cloud='';
  for(const x of [0,1,2,3,4])cloud+=line(36+102*x,16,36+102*x,238,'#edf0f5');
  for(const y of [0,1,2,3,4])cloud+=line(36,16+55*y,444,16+55*y,'#edf0f5');
  cloud+=text(235,264,'第一主成分 →')+text(16,126,'第二主成分 →',{transform:'rotate(-90 16 126)'});
  studies.cases.forEach((d,j)=>{
    if(c.drag!==d.drag)return;
    const x=36+(d.xy[0]+3.6)*65,y=16+(2.9-d.xy[1])*35,col=colors[d.group];
    const label='东向流速 '+d.east+' m/s · 有效波高 '+d.height+' m';
    cloud+=svg('g',{'data-i':j,role:'button',tabindex:0,'aria-label':label,'aria-pressed':j===i},
      '<title>'+label+'</title>'+circle(x,y,11,col,{opacity:.12})+
      circle(x,y,7,col,{stroke:j===i?'#142739':'white','stroke-width':2}));
  });
  $('cloud').innerHTML=cloud;
  $('case').textContent='工况 '+(i+1)+' / 27　·　组 '+(c.group+1);
  $('condition').textContent=filters.map(key=>$(key).selectedOptions[0].text).join(' · ');
  $('results').innerHTML=c.results.map((m,k)=>'<tr><td><i style="background:'+colors[k]+'"></i>'+m.method+'</td><td>'+mean(m.rmse).toFixed(4)+'</td><td>'+mean(m.tv).toFixed(3)+'</td></tr>').join('');
  const peak=Math.ceil(10*Math.max(...c.results.flatMap(m=>m.error.map(Math.abs))))/10;
  let trace='';
  for(let j=-2;j<=2;j++){
    const y=80-33*j;
    trace+=line(47,y,476,y,j?'#e6ebf1':'#a2b2c7')+text(21,y+4,(j*peak/2).toFixed(2));
  }
  for(const s of [1,30,60,90])trace+=text(47+(s-1)*429/89,173,s+' s');
  c.results.forEach((m,k)=>{
    trace+=svg('polyline',{points:m.error.map((v,t)=>(47+t*429/89)+','+(80-66*v/peak)).join(' '),
      fill:'none',stroke:colors[k],'stroke-width':2,'stroke-dasharray':['','7 3','2 3'][k]});
  });
  $('trace').innerHTML=trace;
  const rows=['east_m_s,hs_m,drag_factor,controller,seed,rmse_m,tv_rad'];
  for(const m of c.results)studies.seeds.forEach((s,k)=>rows.push([c.east,c.height,c.drag,m.method,s,m.rmse[k],m.tv[k]].join(',')));
  $('csv').href='data:text/csv;charset=utf-8,'+encodeURIComponent(rows.join('\r\n'));
  $('csv').download='marine-case-'+(i+1)+'.csv';
}
clickable($('cloud'),'data-i',id=>chooseCase(+id));
for(const key of filters)$(key).onchange=()=>chooseCase(studies.cases.findIndex(c=>filters.every(f=>c[f]===+$(f).value)));
$('height').value='0.7';$('height').onchange();
$('findings').innerHTML=[
 ['01　/　制导','直线更准，转弯也更准吗？','在 S175 的 0.2 m/s 斜流例子里，LOS 换成 ALOS，直线横向均方根误差从 0.274 降至 0.055 米。换成等长折线，两者都约 1.83 米。切段后十秒内集中了约四分之三的误差平方和。'],
 ['02　/　控制','航迹接近，舵也一样忙吗？','选无流、标称阻尼，比较无浪和 0.70 米波高。PID 东向误差都约 0.23 米，累计舵角变化却从 0.77 增至 10.51 弧度。对比残差策略时也要看这一列。它衡量动作量，无法直接换算成耗电。'],
 ['03　/　预测','学到的修正可以换船用吗？','用一项随转速变化的修正预测一秒后的艏摇角速度。阻尼偏大 25% 时，平均预测误差下降约 4%。换成偏小 25%，误差反升约 8%。这是简单残差拟合，离能推演多步的世界模型还有距离。']
].map(card).join('');
