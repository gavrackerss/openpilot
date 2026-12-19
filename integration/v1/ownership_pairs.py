"""Compare sorted shadow outputs offline. Independent counters cannot identify pairs."""
from collections import Counter
from bisect import bisect_left, bisect_right

def compare(main, pt, tolerance_us=12000):
  # Each input is (unwrapped timestamp in us, OP selected, payload bytes).
  counts = Counter()
  used = set()
  times = [r[0] for r in pt]
  for ts, selected, body in main:
    indices = range(bisect_left(times,ts-tolerance_us),bisect_right(times,ts+tolerance_us))
    candidates = [(abs(times[i]-ts),i) for i in indices if i not in used]
    if not candidates:
      counts['unpaired_main'] += 1
      continue
    delta, i = min(candidates)
    if sum(d == delta for d,_ in candidates)>1:
      counts['ambiguous'] += 1
      continue
    used.add(i)
    _, other, payload = pt[i]
    if selected != other:
      counts['main_only' if selected else 'pt_only'] += 1
    elif not selected:
      counts['both_native'] += 1
    elif len(body)!=8 or len(payload)!=8 or body[:6]!=payload[:6] or (body[6]^payload[6]) & 31:
      counts['different_request'] += 1
    else:
      counts['both_op'] += 1
  counts['unpaired_pt'] = len(pt)-len(used)
  return counts

if __name__ == '__main__':
  a = bytes(8)
  b = bytes(6)+bytes([224,255])
  c = bytes(6)+bytes([225,255])
  for eligible, other, data, outcome in [(True,True,b,'both_op'),(True,True,c,'different_request'),
                                          (True,False,b,'main_only'),(False,True,b,'pt_only'),(False,False,b,'both_native')]:
    assert compare([(0,eligible,a)],[(12000,other,data)])[outcome]==1
  assert compare([(0,True,a)],[(12001,True,a)])['unpaired_main']==1
  assert compare([(1,True,a)],[(0,True,b),(2,True,b)])['ambiguous']==1
  assert compare([(0,True,a),(2,True,a)],[(0,True,b)])['unpaired_main']==1
  print('Independent counters, data disagreement, skew, ambiguous and missing partners passed')
