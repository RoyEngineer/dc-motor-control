"""Check stored results without MATLAB or external Python packages."""
import csv
from statistics import median
from math import isclose

def rows(path):
    with open(path+'.csv') as stream:
        return list(csv.DictReader(stream))

metrics=rows('metrics')
assert len(metrics)==327
for s in range(1,11):
    trace=rows(f'S{s:02d}')
    assert len(trace)==600
    for c,key in enumerate(['PID','PSO','MPC'],1):
        row,=[x for x in metrics if (int(x['scenario']),int(x['method']),int(x['trial']))==(s,c,1)]
        iae=.01*sum(abs(float(x['ref'])-float(x[key])) for x in trace)
        u=[0.0]+[float(x['u'+key]) for x in trace]
        assert max(map(abs,u)) <= (12 if s==7 else 24)
        tv=sum(abs(a-b) for a,b in zip(u,u[1:]))
        assert isclose(iae,float(row['IAE']),abs_tol=1e-9)
        assert isclose(tv,float(row['TV']),abs_tol=1e-8)
noise=rows('noise')
assert len(noise)==100
assert all(float(x['PID'])>float(x['PSO']) for x in noise)
for key,target in zip(['PID','tvPID','PSO','tvPSO','MPC','tvMPC'],[.23703,724.74,.22648,1407.21,.28984,59.09]):
    assert isclose(median(float(x[key]) for x in noise),target,abs_tol=.005 if key.startswith('tv') else .000005)
pairs=[x for x in metrics if x['scenario']=='9']
assert len(pairs)==300
for a,b,c in zip(pairs[:100],pairs[100:200],pairs[200:]):
    assert all(a[k]==b[k]==c[k] for k in ['trial','R','Jfactor'])
    assert float(b['IAE'])<float(a['IAE'])
print('Verified 30 traces, 100 parameter pairs and 100 noise comparisons.')
