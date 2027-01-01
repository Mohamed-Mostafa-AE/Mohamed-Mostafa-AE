"""Reduce full quaternion trajectories to auditable per-case metrics."""
from common import OUT
import json,csv
d=json.load(open(OUT/'control.json'))
keys=['policy','tail_deg','integrated_residual_Nms','peak_torque_Nm','peak_momentum_Nms']
with open(OUT/'allocation_summary.csv','w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=['case']+keys);w.writeheader()
 for i,x in enumerate(d['cases']):w.writerow(dict(case=i//2,**{k:x[k] for k in keys}))
(OUT/'allocation_checks.json').write_text(json.dumps(d['checks'],indent=2))
