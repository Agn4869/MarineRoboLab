// Chapter references follow the Handbook, 2nd edition. Each node's first match
// is its suggested starting point. IDs are shared with knowledge.js.
const lessons = [
  ['frames','坐标与速度','2 · 10','planar current','core/simulator_3dof.py',59,'pose_derivative_ned'],
  ['inertia','质量与加速度','3 · 8','six planar','dynamics/armsauv_longitudinal.py',106,'acceleration'],
  ['trim','浮力与恢复力矩','4 · 8','six','dynamics/armsauv_longitudinal.py',130,'acceleration'],
  ['drag','水动力阻尼','6 · 8','drag mmg','dynamics/armsauv_longitudinal.py',123,'acceleration'],
  ['turn','打舵与转向','7','nomoto pid','examples/paper_nomoto.py',14,'check_step'],
  ['thrust','双推进器分配','9','planar pid','control/otter_allocation.py',34,'allocate_forces'],
  ['wave','波浪与遭遇频率','5 · 10','jonswap pm rao','environment/sea_state.py',57,'WaveTrain.sample'],
  ['los','视线制导','12','los ilos alos vector','guidance/los.py',36,'LineOfSightGuidance.calculate'],
  ['estimate','导航与状态估计','13','kalman observer','estimation/ekf_armsauv.py',220,'correct'],
  ['feedback','航向反馈','15','pid smc adrc','control/pid.py',62,'PIDController.update'],
  ['station','动力定位','15','observer planar','control/dynamic_positioning.py',67,'DynamicPositioningController.update']
].map(([id,name,chapter,ids,file,line,symbol])=>({id,name,chapter,ids:ids.split(' '),file,line,symbol}));
