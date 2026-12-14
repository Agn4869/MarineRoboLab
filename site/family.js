// The Studio and Assets entries open public guides, never private services.
(() => {
  const projects = [
    ['Lab', '算法实验室', 'index.html'],
    ['Sim', '动力学与通信', 'simulation.html'],
    ['Studio', '仿真与显示', 'simulation.html#display'],
    ['Assets', '机器人资产', 'simulation.html#assets']
  ];
  const family = document.getElementById('family');
  const product = document.getElementById('product');
  const home = product.textContent === 'Lab';
  for (const [suffix, label, href] of projects) {
    const link = document.createElement('a');
    link.href = href;
    link.innerHTML = '<span>MarineRobo<b>' + suffix + '</b></span><span>' + label + '</span>';
    family.append(link);
  }
  function selectProject() {
    const index = home ? 0 : location.hash === '#display' ? 2 : location.hash === '#assets' ? 3 : 1;
    const [suffix, label] = projects[index];
    product.textContent = suffix;
    document.title = 'MarineRobo' + suffix + ' · ' + label;
    [...family.children].forEach((link, i) => {
      if (i === index) link.setAttribute('aria-current', 'page');
      else link.removeAttribute('aria-current');
    });
  }
  window.addEventListener('hashchange', selectProject);
  selectProject();
})();
