import importlib.util
from pathlib import Path
from types import SimpleNamespace as N
import math

spec=importlib.util.spec_from_file_location('impairment',Path(__file__).parent/'experiment_src/sa_srm_mpc_ros/sa_srm_mpc_ros/scan_impairment.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
def scan(t,hits=3):
 sec=int(t); ranges=[9.]*13
 for i in range(hits): ranges[5+i]=2.
 return N(header=N(stamp=N(sec=sec,nanosec=round((t-sec)*1e9))),range_min=.1,range_max=10.,angle_min=-math.pi/2,angle_increment=math.pi/12,ranges=ranges)
def test_trigger_once_and_restore(monkeypatch,capsys):
 monkeypatch.setenv('SA_EXP77_TRIGGER','1');ch=m.ScanImpairment()
 for t,h in [(10,3),(13.9,3),(14,2),(14.1,3),(14.4,3),(14.46,3),(15,3)]:ch.receive(scan(t,h),t)
 a=list(ch.ready(20));assert all(math.isfinite(r) for r in a[0].ranges+a[1].ranges+a[2].ranges)
 assert all(math.isinf(a[3].ranges[i]) for i in range(3,10));assert all(math.isfinite(r) for r in a[-2].ranges+a[-1].ranges)
 assert ch.masked_scans==2 and capsys.readouterr().out.count('EXP77_TRIGGER')==1

def test_disabled_and_outside_cone(monkeypatch):
 monkeypatch.setenv('SA_EXP77_TRIGGER','1');ch=m.ScanImpairment();s=scan(10,0);s.ranges[:3]=[2,2,2];ch.receive(s,10);s.header.stamp.sec=15;ch.receive(s,15);assert ch.trigger_stamp is None
 monkeypatch.delenv('SA_EXP77_TRIGGER');ch=m.ScanImpairment();ch.receive(scan(10),10);ch.receive(scan(15),15);assert ch.trigger_stamp is None
