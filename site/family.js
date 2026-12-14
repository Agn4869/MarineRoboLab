// Each project keeps a stable URL, including legacy links to the two guides.
(() => {
  const byId = id => document.getElementById(id);
  const repo = 'https://github.com/Agn4869/MarineRobo';
  const catalog = repo + 'Assets/tree/main/assets/';
  const live = 'https://fmu.agncode.top/';
  const scenes = [
    ['usv','无人艇','跟随视角','studio/fleet','观察艇艏朝向，再切换全景查看相对位置。'],
    ['uvdms','UVDMS','水下双臂','uvdms','打开双臂面板，对照机械臂关节与末端位置。'],
    ['survey','ARMs AUV','水下巡检','studio/survey','调整目标深度，观察艇体与水面的距离。'],
    ['newton','Newton','水下夹爪','studio/newton','拖动夹爪开度，观察前端两片爪指。资产库仅收录夹爪。'],
    ['x500','X500','空中视角','studio/x500','调整目标高度，从空中观察岸线和港区。'],
    ['harbor','近海试验区','港口与航标','studio/objects','选择无人艇并切换全景，找到港口、岛屿与航标。']
  ];
  const pages = [
    ['Lab','算法实验室','index.html','ALGORITHM LAB','海洋机器人算法实验室',
      '回放 18 种算法的仿真结果，比较同一工况下的航迹、跟踪误差和舵角。',0,
      [['开始实验 ↓','#lab'],['算法图鉴','#library']]],
    ['Sim','动力学与通信','simulation.html','SIMULATION','从船舶运动到一帧消息',
      '拖动时间轴，对照 S175 的航迹与 MQTT 报文。或下载独立的教学船模，对照 PVS 和 Simulink。',5,
      [['查看回放 ↓','#demo'],['PVS 与 Simulink ↗',repo+'Sim/tree/main/docs/model']]],
    ['Studio','仿真与显示','simulation.html#display','WEB STUDIO','近海试验区',
      '从水面到海底，在 AgnSim 网页端切换航行器、调整视角，试试双臂操作和航线规划。',1,
      [['进入在线平台 ↗',live],['查看模型资产','#assets']]],
    ['Assets','机器人资产','simulation.html#assets','MODEL LIBRARY','机器人与海洋场景',
      '浏览船体、夹爪和近海环境。新收录 17 个 OBJ 网格，并保留配套材质、贴图与授权说明。',2,
      [['打开资产库 ↗',catalog+'studio/'],['来源与许可 ↗',repo+'Assets/blob/main/NOTICE.md']]]
  ];
  const home = byId('product').textContent === 'Lab';
  const nav = byId('family');
  const collection = byId('collection');
  let current;
  function show(index) {
    current = (index+scenes.length)%scenes.length;
    const [file,name,view] = scenes[current];
    byId('scene').src = 'scenes/'+file+'.webp';
    byId('scene').alt = 'AgnSim 运行截图 · '+name+' · '+view;
    byId('caption').textContent = '0'+(current+1)+' / 0'+scenes.length+'　'+name+' · '+view;
  }
  byId('prevScene').onclick = () => show(current-1);
  byId('nextScene').onclick = () => show(current+1);
  nav.innerHTML = pages.map(([suffix,label,href]) =>
    `<a href="${href}" title="${label}"><b>${suffix}</b><span>${label}</span></a>`).join('');
  function render(){
    const index = home ? 0 : location.hash==='#display' ? 2 : location.hash==='#assets' ? 3 : 1;
    const [suffix,label,,tag,title,summary,first,actions] = pages[index];
    if(document.body.dataset.page===suffix) return;
    byId('preview')?.close();
    document.body.dataset.page=suffix;
    byId('product').textContent=suffix;
    document.title='MarineRobo'+suffix+' · '+label;
    document.querySelector('.github').href=repo+(index===2?'Lab':suffix);
    [...nav.children].forEach((a,i)=>i===index?a.setAttribute('aria-current','page'):a.removeAttribute('aria-current'));
    byId('kicker').textContent='MARINEROBO  /  '+tag;
    byId('headline').textContent=title;
    byId('summary').textContent=summary;
    document.querySelector('.actions').innerHTML=actions.map(([name,url])=>`<a href="${url}">${name}</a>`).join('');
    show(first);
    collection.hidden=index<2;
    if(index<2) return;
    const studio=index===2;
    collection.innerHTML=`<div class="heading"><h2>${studio?'在线平台实景':'按模型浏览'}</h2><span>${studio?'选择画面放大':'点击进入对应目录 ↗'}</span></div>
      <div class="photos">${scenes.map(([file,name,view,path,tip],i)=>{
        const element=studio?'button':'a';
        return `<${element} ${studio?'data-index="'+i+'"':'href="'+catalog+path+'"'}><img src="scenes/${file}.webp" alt="${view}"><strong>${name} · ${view}</strong><span>${studio?tip:path+' ↗'}</span></${element}>`;
      }).join('')}</div>
      <p class="credit">画面取自 <a href="${live}">AgnSim 网页端 ↗</a>　·　<a href="${catalog}studio/scans/">海岸扫描与贴图 ↗</a></p>`;
    collection.querySelectorAll('button').forEach(button=>button.onclick=()=>{
      show(Number(button.dataset.index));
      const preview=byId('preview');
      byId('previewTitle').textContent=scenes[current][1]+' · '+scenes[current][2];
      preview.querySelector('img').src=byId('scene').src;
      preview.querySelector('img').alt=byId('scene').alt;
      preview.querySelector('p').textContent=scenes[current][4];
      preview.showModal();
    });
  }
  window.addEventListener('hashchange',render);
  render();
})();
