"""Run isolated V229 replay on two ordered classic CAN streams. No device interfaces."""
from collections import Counter, defaultdict
from pathlib import Path
import struct
import subprocess
import sys

from ownership_pairs import reconcile_requests

RECORD=struct.Struct('<IHBB8s')
MASK=(1<<32)-1

def trace(exe, side, stream):
  # Timestamp is the common log time, not the individual MCU clock.
  sends={}
  for time, addr, bus, size, body in RECORD.iter_unpack(stream):
    if addr==(0x2b9,0x2bf)[side] and bus==128 and size==8:
      if time in sends:
        raise ValueError('Ambiguous host request timestamp')
      sends[time]=body
  lines=subprocess.check_output([exe,str(side)],input=stream).decode().splitlines()
  rows=defaultdict(list)
  prior=Counter()
  revoked={}
  for line in lines:
    if line.startswith('V '):
      _,sent,delay=line.split()
      revoked[int(sent)]=int(delay)
      continue
    *numbers, data=line.split()
    event, t, dt, age, old_age, old, selected, ready, gas, aeb, dest=map(int,numbers)
    if old:
      prior[(t-old_age)&MASK]+=1
    if aeb:
      assert not old and not selected
    if event:
      rows[(t-age)&MASK].append((age,dt,selected,ready,gas,bytes.fromhex(data)))
  return sends,rows,prior,revoked

def analyse(exe, streams):
  traces=[trace(exe,i,s) for i,s in enumerate(streams)]
  (main,ma,old_main,main_veto),(pt,pa,old_pt,pt_veto)=traces
  counts=Counter(host_events=len(main.keys()|pt.keys()), legacy_main=sum(old_main.values()),
                 legacy_pt=sum(old_pt.values()),legacy_both=len(old_main.keys()&old_pt.keys()),
                 legacy_main_only=len(old_main.keys()-old_pt.keys()), legacy_pt_only=len(old_pt.keys()-old_main.keys()))
  eligible=[[],[]]
  for side,(_,rows,_,_) in enumerate(traces):
    for sent, entries in rows.items():
      for age,dt,selected,ready,gas,body in entries:
        if selected:
          assert ready and 20000<=dt<=60000 and age<=40000
          eligible[side].append((sent,sent+age,body))
  decisions=reconcile_requests(*eligible)
  for sent in main.keys()|pt.keys():
    if main.get(sent)!=pt.get(sent):
      counts['bad_host_pair']+=1
      continue
    result=decisions.get(sent,'neither')
    if result=='both_op':
      # No earlier eligibility may survive an intervening loss of authority.
      # This is an offline join at the later carrier time, never a wire delay.
      candidates=[next(row for row in side[sent] if row[2]) for side in (ma,pa)]
      latest=max(row[0] for row in candidates)
      if any(v.get(sent,40001)<=latest for v in (main_veto,pt_veto)):
        result='revoked'
      elif any(body[:6]!=main[sent][:6] or (body[6]^main[sent][6])&31 for *_,body in candidates):
        result='host_mismatch'
    counts[result]+=1
    if result in ('main_only','pt_only'):
      peer=(pa if result=='main_only' else ma).get(sent,[])
      if not peer:
        counts['no_carrier_before_next_send']+=1
      elif not any(row[3] for row in peer):
        counts["gas_veto" if all(row[4] for row in peer) else "not_ready"]+=1
      elif all(not 20000<=row[1]<=60000 for row in peer):
        counts['cadence']+=1
      else:
        counts['other_rejection']+=1
  return counts

def fixture(side, interval=40000, native=False, emergency=False, revoked=False):
  das=(0x2b9,0x2bf)[side]
  def pack(time, addr, bus, data):
    return RECORD.pack((MASK-50000+time)&MASK,addr,bus,len(data),data)
  def body(counter, aeb=0):
    d=bytes([0,64,aeb,0,184,123,23+(counter<<5)])
    return d+bytes([(sum(d)+187)&255])
  data=pack(1,(0x368,0x256)[side],0,bytes([0,32])+bytes(6))
  data+=pack(10,0x659,128,bytes([0,0,0,0,0,72,0,0]))
  data+=pack(1000,das,2,body(7))
  data+=pack(5000,das,128,body(1))
  if native:
    data+=pack(6000,0x488,2,bytes([64,0,64,12]))
    data+=pack(7000,0x488,2,bytes([64,0,1,205]))
  if revoked:
    data+=pack(6500,0x659,128,bytes(8))
  data+=pack(1000+interval,das,2,body(0,int(emergency)))
  data+=pack(41000+interval,das,2,body(1))
  data+=pack(81000+interval,das,2,body(2))
  return data

def check(exe):
  # Prior owner reuses the template at 36 and 76 ms but not 116 ms.
  good=analyse(exe,[fixture(0),fixture(1)])
  assert good['both_op']==good['legacy_both']==1 and good['legacy_main']==good['legacy_pt']==2,good
  for side in (0,1):
    for dt in (19999,20000,40000,44000,44001,60001):
      _,rows,_,_=trace(exe,side,fixture(side,dt))
      assert sum(r[2] for event in rows.values() for r in event)==int(20000<=dt<=44000)
    for veto in ('emergency','revoked'):
      result=trace(exe,side,fixture(side,**{veto:True}))[1]
      assert not any(r[2] for event in result.values() for r in event)
  assert analyse(exe,[fixture(0,native=True),fixture(1)])['pt_only']==1
  assert analyse(exe,[fixture(0,10000),fixture(1)])['pt_only']==1
  assert analyse(exe,[fixture(0),fixture(1,20000)])['skew']==1
  interrupt=RECORD.pack((MASK-50000+37000)&MASK,0x659,128,8,bytes(8))
  first=fixture(0,32000)
  first=first[:-32]+interrupt+first[-32:]
  assert analyse(exe,[first,fixture(1)])['revoked']==1
  for early in (0,1):
    for offset,expected in [(37000,'main_only' if early==0 else 'pt_only'),(41000,'revoked'),(41001,'both_op')]:
      streams=[fixture(j,32000 if j==early else 40000) for j in (0,1)]
      for j,stream in enumerate(streams):
        req=bytearray(stream[48:64])
        struct.pack_into('<I',req,0,(MASK-50000+offset)&MASK)
        pos=80 if j==early or offset>=41000 else 64
        streams[j]=stream[:pos]+req+stream[pos:]
      result=analyse(exe,streams)
      # The earlier host request must not count after replacement.
      assert result[expected]>=1 and result['both_op']==int(offset>=41000)+int(offset>41000),result
  print('Pinned V229 hold, both buses, cadence, stale requests, native takeover, AEB, cancellation and skew passed')

if __name__=='__main__':
  check(sys.argv[1])
  if len(sys.argv)>2:
    if len(sys.argv)!=4:
      raise SystemExit('Expected replay executable and optionally two local record files')
    print(dict(analyse(sys.argv[1],[Path(f).read_bytes() for f in sys.argv[2:]])))
