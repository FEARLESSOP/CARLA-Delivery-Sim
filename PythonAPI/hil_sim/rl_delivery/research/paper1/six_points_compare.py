import csv, glob, math, sys, collections
suffix = sys.argv[1] if len(sys.argv) > 1 else "_v2"
M = ["B0","B1","B2","B3","B5","B4","B4F","B4S","B4FS"]
KEYS = [("ontime30_per_h","on-time/h",2),("ontime30_share","on-time %",1),("delivered_per_h","delivered/h",2),
        ("ready_time_mean_s","ready s",0),("ready_time_p95_s","ready p95",0),("recovery_failure_rate","fail %",2),
        ("unresolved_share","unres %",2),("fleet_wh_per_delivery","fleet Wh/del",0),("wh_per_parcel","drone Wh/parcel",0),
        ("latency_p95_ms","lat p95 ms",0),("deadline_miss_share","over 2s %",2),("pod_wait_min","pod wait min",1),("lead_mean_s","lead s",0)]
PCT = {"ontime30_share","recovery_failure_rate","unresolved_share","deadline_miss_share"}
def load(m):
    fs = glob.glob("results_episodes_%s%s.csv" % (m, suffix)) + glob.glob("results_episodes_%s_s[0-9]%s.csv" % (m, suffix))
    if m in ("B4S","B4FS"): fs = glob.glob("results_episodes_%s_s[0-9]_v2.csv" % m)
    acc = collections.defaultdict(lambda: collections.defaultdict(list))
    for f in fs:
        for r in csv.DictReader(open(f)):
            for k,_l,_d in KEYS:
                v = r.get(k)
                if v not in (None,""): acc[(r["scenario"],r["seed"])][k].append(float(v))
    return {d:{k:sum(v)/len(v) for k,v in kv.items()} for d,kv in acc.items()}, len(fs)
def ci(x):
    n=len(x); mu=sum(x)/n; sd=(sum((y-mu)**2 for y in x)/(n-1))**.5; return mu,1.96*sd/math.sqrt(n)
D = {}
for m in M:
    d,n = load(m)
    if d: D[m]=d
print("files suffix", suffix, {m:len(D[m]) for m in D})
ref = sys.argv[2] if len(sys.argv)>2 else "B3"
for k,l,dg in KEYS:
    row=[]
    for m in D:
        days=[x for x in D[m] if k in D[m][x]]
        if not days: row.append("%s —"%m); continue
        s=100 if k in PCT else 1
        mu,_=ci([D[m][x][k] for x in days])
        cell="%s %.*f"%(m,dg,mu*s)
        if m!=ref and ref in D:
            pd=[D[m][x][k]-D[ref][x][k] for x in days if x in D[ref] and k in D[ref][x]]
            if len(pd)>2:
                dd,h=ci(pd); cell+=" (%+.*f±%.*f%s)"%(dg,dd*s,dg,h*s,"*" if abs(dd)>h else "")
        row.append(cell)
    print("%-14s"%l, " | ".join(row))
