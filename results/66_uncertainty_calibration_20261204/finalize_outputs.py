#!/usr/bin/env python3
"""Rebuild report and plots from audited numerical CSVs, without replay."""
import sys
sys.dont_write_bytecode=True
from analyze import *
def typed(name):
 rows=[]
 for row in csv.DictReader((D/name).open()):
  out={}
  for k,v in row.items():
   if v=='':out[k]=None
   elif v in ('True','False'):out[k]=v=='True'
   else:
    try:out[k]=float(v)
    except ValueError:out[k]=v
  rows.append(out)
 return rows
if __name__=='__main__':
 best=json.loads((D/'candidate_parameters.json').read_text());rows=typed('current_diagnostics_by_tau.csv');sens=typed('localization_sensitivity.csv')
 plot(rows,sens,best['measurement_std_m'],best['acceleration_std_mps2'])
 report(best,typed('grid_search_calibration.csv'),rows,typed('raw_observation_diagnostics.csv'),typed('matching_and_tracking_audit.csv'),sens)
 dump('delivery_sha256.json',{str(p.relative_to(D)):sha(p) for p in sorted(D.iterdir()) if p.is_file() and p.name not in ['delivery_sha256.json','execution.log']})
 print('Final report and four figures rebuilt from numeric audit outputs.')
