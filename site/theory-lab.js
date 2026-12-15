'use strict';
// SI units throughout. Angles at the UI boundary use degrees.
const rad=Math.PI/180, blue='#6ebaff', mint='#55ebce', gold='#ffbe69', white='#f6fbff', muted='#a8c6de';
const fmt=(n,d=2)=>Number(n.toFixed(d)).toFixed(d);
const label=(x,y,s,c=muted,anchor='middle')=>`<text x="${x}" y="${y}" text-anchor="${anchor}" fill="${c}">${s}</text>`;
const line=(x,y,X,Y,c=muted,w=1,dash='')=>`<path d="M${x} ${y}L${X} ${Y}" stroke="${c}" stroke-width="${w}" stroke-dasharray="${dash}"/>`;
const dot=(x,y,c,r=5)=>`<circle cx="${x}" cy="${y}" r="${r}" fill="${c}"/>`;
function arrow(x,y,dx,dy,c){
  const len=Math.hypot(dx,dy);
  if(len<1)return dot(x,y,c,3);
  const h=Math.min(len*.5,11);
  return `<g transform="translate(${x} ${y}) rotate(${Math.atan2(dy,dx)/rad})">${line(0,0,len-h/2,0,c,3)}<path fill="${c}" d="M${len} 0 l${-h} ${h*.48}v${-h*.96}Z"/></g>`;
}
function boat(x,y,deg=0,scale=1){
  return `<g transform="translate(${x} ${y}) rotate(${deg}) scale(${scale})">
    <path fill="#061829" stroke="#477e99" stroke-width="2" d="M0 -42Q25 -26 18 34H-18Q-25 -26 0 -42Z"/>
    <path fill="#ecf7ff" d="M0 -39Q21 -25 15 31H-15Q-21 -25 0 -39"/>
    <rect x="-11" y="-13" width="22" height="29" rx="6" fill="#4996cd"/>
    <path d="M-10 -5Q0 -12 10 -5V2H-10Z" fill="#133854"/><path d="M-10 23H10" stroke="#86b1d2" stroke-width="6"/></g>`;
}
const grid=`<defs><pattern id="mesh" width="26" height="26" patternUnits="userSpaceOnUse"><path d="M26 0H0V26" stroke="#a4d3ff" stroke-opacity=".105" fill="none"/></pattern></defs><rect width="520" height="324" fill="url(#mesh)"/>`;
function axes(x,y){
  return line(36,y,478,y,'#688ca9',1,'5 5')+line(x,42,x,303,'#688ca9',1,'5 5')+label(x,25,'N 北')+label(483,y+5,'E 东');
}
function curve(f,x0,x1,c,width=3){
  let d='';
  for(let i=0;i<=240;i++){
    const x=x0+(x1-x0)*i/240;
    d+=(i?'L':'M')+x+' '+f(x);
  }
  return `<path d="${d}" stroke="${c}" stroke-width="${width}" fill="none"/>`;
}
function plot(max,lo,hi,xname,yname,lines){
  const X=x=>62+424*x/max,Y=y=>268-207*(y-lo)/(hi-lo);
  let s=label(62,35,yname,white,'start')+label(485,311,xname,muted,'end');
  for(let i=0;i<=4;i++){
    const y=lo+i*(hi-lo)/4,x=i*max/4;
    s+=line(62,Y(y),486,Y(y),y===0?'#a6bdd4':'#31526d')+label(50,Y(y)+5,+fmt(y),muted,'end')+label(X(x),290,+fmt(x));
  }
  for(const [f,c] of lines)s+=curve(x=>Y(f((x-62)*max/424)),62,486,c);
  return {s,X,Y};
}
function bars(rows,max){
  return rows.map(([key,val,c],i)=>{
    const y=75+i*84;
    return label(36,y-22,key,white,'start')+label(483,y-22,fmt(val),c,'end')+
      line(36,y,484,y,'#284965',14)+line(260,y,260+215*val/max,y,c,14)+line(260,y-15,260,y+15,white);
  }).join('')+label(260,300,'0');
}
// Each drawing returns SVG, legend labels, the primary readout and supporting values.
const drawings={
  frames(psi,u,current){
    const x=250,y=168, E=u*Math.sin(psi*rad),N=u*Math.cos(psi*rad),v=E+current;
    const bearing=Math.atan2(v,N)/rad,speed=Math.hypot(v,N);
    let s=axes(x,y)+boat(x,y,psi)+arrow(x,y,40*E,-40*N,blue)+arrow(x+40*E,y-40*N,40*current,0,gold);
    s+=arrow(x,y,40*v,-40*N,mint);
    return [s,['对水速度','海流','对地速度'],speed<1e-8?'对地静止':'航迹角 '+fmt(bearing,1)+'°',`北向 ${fmt(N)} · 东向 ${fmt(v)} m/s`];
  },
  inertia(force,added){
    const a=force/(100+added);
    const p=plot(8,0,8,'时间 / s','前进速度 / m·s⁻¹',[[t=>force*t/100,blue],[t=>a*t,mint]]);
    return [p.s,['仅船体质量',null,'计入附加质量'],fmt(a)+' m/s²','8 秒后速度 '+fmt(8*a)+' m/s'];
  },
  trim(theta,h){
    const m=-500*h*Math.sin(theta*rad), x=260+230*h*Math.sin(theta*rad),y=150+230*h*Math.cos(theta*rad);
    let s=`<g transform="rotate(${-theta} 260 150)"><rect x="96" y="101" width="328" height="99" rx="50" fill="#5086a8" fill-opacity=".38" stroke="#8edfff" stroke-width="2"/><path d="M112 150H405L385 136M405 150L385 164" stroke="#c8e4ff" fill="none" stroke-width="2"/></g>`;
    s+=line(260,150,x,y,white,2,'4 4')+arrow(260,150,0,-101,blue)+arrow(x,y,0,98,gold)+dot(260,150,blue)+dot(x,y,gold)+label(260,36,'浮力 500 N',blue)+label(x,y+119,'重力 500 N',gold);
    return [s,['浮心 B','重心 G'],fmt(m)+' N·m',Math.abs(m)<1e-9?'恢复力矩为零':m<0?'低头力矩':'抬头力矩'];
  },
  drag(u,d){
    const f=-d*u*Math.abs(u);
    const p=plot(4,-160,0,'前进速度 / m·s⁻¹','纵向阻力 / N',[[v=>-d*v*v,mint]]);
    return [p.s+dot(p.X(u),p.Y(f),gold,7),[null,'当前速度','阻力曲线'],fmt(f,1)+' N','克服阻力的功率 '+fmt(-f*u,1)+' W'];
  },
  turn(T,delta){
    const r=t=>.4*delta*(1-Math.exp(-t/T));
    const p=plot(40,0,8,'时间 / s','艏摇角速度 / °·s⁻¹',[[r,mint]]);
    return [p.s+line(62,p.Y(.4*delta),486,p.Y(.4*delta),blue,2,'6 6')+dot(p.X(T),p.Y(r(T)),gold,7),['稳态值','一个时间常数','转向响应'],fmt(r(T))+' °/s',`第 ${T} 秒 · 稳态 ${fmt(.4*delta)} °/s`];
  },
  thrust(X,N){
    const l=(X+N/.395)/2,r=X-l;
    let s=boat(260,164,0,2.18);
    for(const [x,v,c] of [[176,l,blue],[344,r,gold]]){
      s+=arrow(x,213,0,-v*2.9,c)+dot(x,213,c)+label(x,307,fmt(v,1)+' N',c);
    }
    return [s,['左推力','右推力'],fmt(l,1)+' / '+fmt(r,1)+' N',Math.min(l,r)<0?'一侧需要反推':'两侧均无需反推'];
  },
  wave(T,u,t){
    const w=2*Math.PI/T,k=w*w/9.81,omega=w-k*u;
    const y=x=>187-34*Math.cos(k*(x-160)/5-w*t),x=160+u*t*5;
    let s=line(26,187,494,187,muted,1,'5 4')+curve(y,26,494,mint)+arrow(50,58,97,0,mint)+label(160,64,'波传播方向',mint,'start');
    s+=`<path d="M${x-33} ${y(x)-17}h68l-15 17h-44Z" fill="#f0f8ff"/>`+dot(x,y(x),gold)+label(260,288,'波长 '+fmt(2*Math.PI/k,1)+' m · 纵向放大');
    return [s,[null,'船所在处','单一波分量'],fmt(Math.abs(omega)/(2*Math.PI),3)+' Hz',Math.abs(omega)<1e-6?'相对波峰静止':'遭遇周期 '+fmt(2*Math.PI/Math.abs(omega),1)+' s'];
  },
  los(e,L){
    const a=-Math.atan2(e,L)/rad,x=260+e*9,y=258-9*L;
    const s=line(260,25,260,302,blue,3,'7 5')+line(x,258,260,258,gold,3)+boat(x,258,a,.85)+arrow(x,258,260-x,y-258,mint)+dot(260,y,mint,6)+label(274,y-9,'前视点',mint,'start')+label(260,21,'北 ↑');
    return [s,['参考线','横向偏差','期望航迹'],fmt(a,1)+'°',a===0?'沿正北航行':a<0?'从正北向西修正':'从正北向东修正'];
  },
  estimate(z,P,R){
    const K=P/(P+R),m=4+K*(z-4),v=P*(1-K);
    const gaussian=(mu,s)=>x=>Math.exp(-((x-mu)**2)/(2*s))/Math.sqrt(2*Math.PI*s);
    const p=plot(10,0,1.2,'深度 / m','概率密度 / m⁻¹',[[gaussian(4,P),blue],[gaussian(z,R),gold],[gaussian(m,v),mint]]);
    return [p.s,['预测','量测似然','更新后'],fmt(m)+' m','增益 '+fmt(K)+' · 标准差 '+fmt(Math.sqrt(v))+' m'];
  },
  feedback(e,k,i){
    const u=k*e+i,actual=Math.max(-25,Math.min(25,u));
    return [bars([['比例项 / °',k*e,blue],['积分贡献 / °',i,gold],['限幅后舵角 / °',actual,mint]],60),['比例','积分','输出'],fmt(actual,1)+'°','原始指令 '+fmt(u,1)+'°'+(actual!==u?' · 已饱和':'')];
  },
  station(e,v){
    const f=-8*e-20*v;
    return [bars([['位置反馈 / N',-8*e,blue],['速度反馈 / N',-20*v,gold],['合力指令 / N',f,mint]],80),['拉回目标','抑制速度','合力'],fmt(f,1)+' N',f===0?'两项抵消':f>0?'向东施力':'向西施力'];
  }
};
