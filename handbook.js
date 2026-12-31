'use strict';
const by=id=>document.getElementById(id);
const code=n=>String(n).padStart(2,'0');
const url=(c,j=0)=>'#'+c.id+'-'+(j+1);
const part=c=>c.id==='X'?'研究选读':Number(c.id)?'第 '+c.id+' 章':'附录 '+c.id;
const nameOf=c=>c.id==='X'?c.title:part(c)+'　'+c.title;
const entries=chapters.flatMap(c=>c.units.map((unit,j)=>({c,j,unit,link:url(c,j)})));
const graph=new Map(notes.map(([id,,title])=>[id,title]));
const sourceBase='https://github.com/Agn4869/MarineRoboLab/blob/bce9206e8b021d8b96aa0c248da10c9e7b1b8c7e/';
const headings={1:'Ⅰ　船舶水动力学',11:'Ⅱ　运动控制系统',A:'Ⅲ　数学与尺度',X:'Ⅳ　MarineRoboLab 扩展'};
for(const c of chapters){
  if(headings[c.id])by('contents').insertAdjacentHTML('beforeend','<h3>'+headings[c.id]+'</h3>');
  by('contents').insertAdjacentHTML('beforeend',`<a href="${url(c)}" id="c${c.id}"><b>${code(c.id).replace(/^0([A-Z])/,'$1')}</b>${c.title}</a>`);
  by('select').add(new Option(nameOf(c),url(c)));
}
by('select').onchange=e=>location.hash=e.target.value;
function search(){
  const term=by('find').value.trim().toLowerCase();
  by('matches').hidden=!term;
  by('contents').hidden=!!term;
  if(!term)return;
  const results=entries.filter(({unit:u,c})=>[c.title,u.title,u.why,u.formula,u.input,u.output,...c.nodes].join(' ').toLowerCase().includes(term));
  by('matches').innerHTML=results.map(({unit,c,link})=>`<a href="${link}"><small>${nameOf(c)}</small>${unit.title}</a>`).join('')||'<p>没有匹配项，试试“浮力”或“LOS”。</p>';
}
function clearSearch(){by('find').value='';search();}
by('find').oninput=search;
by('find').onkeydown=e=>{
  if(e.key==='Escape')clearSearch();
  if(e.key==='Enter'&&!by('matches').hidden)by('matches').querySelector('a')?.click();
};
by('matches').onclick=()=>setTimeout(clearSearch,0);
by('copy').onclick=async()=>{
  try{await navigator.clipboard.writeText(location.href);by('copy').textContent='已复制';}
  catch{window.prompt('复制本节地址',location.href);}
};
const format=x=>x===0?'0':Number(x.toPrecision(5)).toString();
const parameter=by('parameter'),svg=by('plot');
let current,prevChapter,graphView;
const label=(x,y,t,anchor='middle',fill='#bfd6e8')=>`<text x="${x}" y="${y}" fill="${fill}" text-anchor="${anchor}">${t}</text>`;
function chart(u){
  const sample=Array.from({length:401},(_,k)=>u.calc(u.min+(u.max-u.min)*k/400));
  let lo=Math.min(...sample),hi=Math.max(...sample);
  if(hi-lo<1e-9){lo-=1;hi+=1;}
  const X=x=>83+382*(x-u.min)/(u.max-u.min);
  const Y=y=>207-151*(y-lo)/(hi-lo);
  let background=label(16,29,u.output,'start','#fff')+label(478,259,u.input,'end');
  for(let i=0;i<=4;i++){
    const y=207-151*i/4,v=lo+(hi-lo)*i/4;
    background+=`<path d="M83 ${y}H465" stroke="#9ecaf0" opacity=".25"/>`+label(75,y+5,Number(v.toPrecision(3)),'end');
    background+=`<path d="M${83+382*i/4} 56V207" stroke="#97cff3" opacity=".16" stroke-dasharray="3 5"/>`;
    background+=label(83+382*i/4,231,format(u.min+(u.max-u.min)*i/4));
  }
  // Break the polyline at the ±180° branch cut of the signed angle.
  const d=sample.map((y,i)=>(i===0||abs(y-sample[i-1])>270&&u.title.includes('折返')?'M':'L')+(83+382*i/400)+' '+Y(y)).join('');
  // Leave discontinuous functions unfilled across the jump.
  const area=d.includes('M',1)?'':`<defs><linearGradient id="wash" x2="0" y2="1">
    <stop stop-color="#51e8da" stop-opacity=".32"/><stop offset="1" stop-color="#51e8da" stop-opacity=".025"/>
  </linearGradient></defs><path fill="url(#wash)" d="${d}L465 207H83Z"/>`;
  svg.innerHTML=background+area+`<path d="${d}" fill="none" stroke="#56e7d1" stroke-linejoin="round" stroke-width="3"/><g id="cross"></g>`;
  graphView={X,Y};
}
function update(){
  const u=current.unit,x=+parameter.value,y=u.calc(x);
  const {X,Y}=graphView,px=X(x),py=Y(y);
  by('cross').innerHTML=`<path d="M83 ${py}H${px}V207" fill="none" stroke="#ffc579" stroke-dasharray="4 4"/><circle cx="${px}" cy="${py}" r="11" fill="#ffc579" opacity=".18"/><circle cx="${px}" cy="${py}" r="5" fill="#ffc579" stroke="#fff"/>`;
  by('inputValue').value=format(x);
  by('value').textContent=format(y);
  parameter.setAttribute('aria-valuetext',u.input+' '+format(x));
  svg.setAttribute('aria-label',u.input+' '+format(x)+'，'+u.output+' '+format(y));
  by('compare').hidden=x===u.start;
  by('compare').textContent=
    `与初始值对照　${u.input}　${format(u.start)} → ${format(x)}　·　${u.output}　${format(u.calc(u.start))} → ${format(y)}`;
}
parameter.oninput=update;
by('reset').onclick=()=>{parameter.value=current.unit.start;update();};
function point(e){
  const x=new DOMPoint(e.clientX,e.clientY).matrixTransform(svg.getScreenCTM().inverse()).x;
  const u=current.unit;
  parameter.value=u.min+(x-83)*(u.max-u.min)/382;update();
}
svg.onpointerdown=e=>{svg.setPointerCapture(e.pointerId);point(e);};
svg.onpointermove=e=>{if(svg.hasPointerCapture(e.pointerId))point(e);};
function render(){
  const n=Math.max(0,entries.findIndex(item=>item.link===location.hash));
  current=entries[n];
  const {c,j,unit:u}=current;
  clearSearch();
  document.title=u.title+' · '+c.title+' · MarineRoboLab';
  by('select').value=url(c);
  by('contents').querySelector('[aria-current]')?.removeAttribute('aria-current');
  const target=by('c'+c.id);
  target.setAttribute('aria-current','page');
  if(prevChapter!==c){
    const rail=target.closest('aside');
    rail.scrollTop=target.offsetTop-rail.clientHeight/2;
    window.scrollTo(0,0);
  }else if(by('example').getBoundingClientRect().top<0)window.scrollTo(0,0);
  prevChapter=c;
  by('chapter').textContent=nameOf(c);
  const question=by('question');
  question.textContent=c.question;
  // Keep the second clause together on narrow screens when it fits.
  const comma=c.question.indexOf('，');
  if(comma>=0){
    const clause=document.createElement('span');
    clause.textContent=c.question.slice(comma+1);
    question.replaceChildren(c.question.slice(0,comma+1),clause);
  }
  by('brief').textContent=u.why;
  by('intro').textContent=c.overview;
  by('explain').open=false;
  by('related').open=false;
  by('reading').open=false;
  by('topicPick').replaceChildren(...c.units.map((t,k)=>new Option(code(k+1)+'　'+t.title,url(c,k))));
  by('topicPick').value=current.link;
  by('topicPick').onchange=e=>location.hash=e.target.value;
  by('topics').innerHTML=c.units.map((t,k)=>`<a href="${url(c,k)}" ${j===k?'aria-current="step"':''}><b>${code(k+1)}</b>${t.title}</a>`).join('');
  by('index').textContent='算例 '+code(j+1)+' / '+code(c.units.length);
  for(const [key,v] of Object.entries({title:u.title,formula:u.formula,xlabel:u.input,ylabel:u.output,min:u.min,max:u.max}))by(key).textContent=v;
  const count=u.input.includes('步数')||u.input.includes('次数');
  const decimals=abs(u.max-u.min)>10?2:4;
  parameter.min=u.min;parameter.max=u.max;parameter.step=count?1:10**(-decimals);
  parameter.value=u.start;
  chart(u);update();
  by('copy').textContent='复制本节链接';
  for(const [id,offset] of [['prev',-1],['next',1]]){
    const item=entries[n+offset],a=by(id);
    a.href=item?.link||(n===0?'theory.html':'research.html#map');
    a.textContent=offset<0?'← '+(item?.unit.title||'交互图解'):(item?.unit.title||'知识图谱')+' →';
  }
  by('quiz').open=false;
  by('quiz').querySelector('summary').textContent='章末自测　'+c.check;
  by('quiz').querySelector('p').textContent=c.answer;
  const ids=c.nodes;
  by('mapLinks').innerHTML=ids.map(id=>`<a href="research.html#map/${id}">${graph.get(id)} ↗</a>`).join('');
  const diagram=c.id==='6' && j>=1 && j<=4?'inertia':c.id==='15' && j>=6?'station':c.lab;
  by('lab').href='theory.html?chapter='+current.link.slice(1)+'#'+diagram;
  by('lab').textContent='图解 · '+lessons.find(l=>l.id===diagram).name+' →';
  const file=c.source.startsWith('mini:')?c.source.replace('mini:','src/marinerobolab/tasks/asv/path_following/'):'src/simulation/simulation/'+c.source;
  by('source').href=sourceBase+file;
  by('source').textContent=c.source.split(/[:/]/).pop()+' ↗';
  by('scope').textContent='这里链接本章相关的 Python 实现。上图用独立的简化公式计算，未调用船模。';
  by('more').innerHTML=['A','B','C','D'].filter(id=>id!==c.id).map(id=>`<a href="#${id}-1">${id} · ${chapters.find(t=>t.id===id).title}</a>`).join('');
}
window.addEventListener('hashchange',render);
render();
