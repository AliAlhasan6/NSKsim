"""Rejections must survive a clean leader and plausible file lengths."""
import json
from pathlib import Path
import shutil
import sys
import tempfile

from check import check, read_records, read_writer

root = Path(sys.argv[1])
if not __debug__ or shutil.disk_usage(root).free <= 10500000000:
    raise RuntimeError("need assertions and 500 MB above SSD floor")


def reject(mode, reason, edit):
    with tempfile.TemporaryDirectory(dir=root.parent) as tmp:
        case = Path(tmp)/mode
        shutil.copytree(root/mode, case)
        edit(case)
        try:
            result = check(case, root)
            assert not result["complete"]
            problem = result["error"]
        except ValueError as exc:
            problem = str(exc)
        assert reason in problem, (reason,problem)
        print("REJECT", reason)


def replace(path, before, after):
    raw = path.read_text()
    assert before in raw
    path.write_text(raw.replace(before,after,1))


def lose_completion(case):
    path = case/"journal"
    lines = path.read_text().splitlines(True)
    path.write_text("".join(line for line in lines if " - C 8888888888" not in line))


def change_boundary(case, field, value):
    path = case/"service/boundary"
    lines = path.read_text().splitlines()
    old, = [line for line in lines if line.startswith(field+" ")]
    replace(path,old,field+" "+value(case))


def change_pose(case):
    replace(next(case.glob("export_*/pose-P-*.csv")),",50000000,",",50000001,")


def interrupted():
    case = root/"interrupt"
    result = check(case, root)
    pid = result["pid"]
    assert not result["complete"] and (result["leader"],result["bridge"],result["publisher"])==(0,-9,0)
    assert result["frozen"]["state"]=="T" and result["elapsed_ms"]>=10000
    assert result["missing"]==["footer",f"receiver-{pid}.csv","samples.bin"]
    assert result["extra"]==[f"receiver-{pid}.csv.partial"]
    log = (case/"launch.log").read_text()
    assert "failed to terminate '5' seconds" in log
    assert all(f"sending signal '{sig}'" in log for sig in ("SIGINT","SIGTERM","SIGKILL"))
    rows = list(read_records(case/"service/callbacks.bin"))
    assert rows and all(row[2]>=row[1]>0 for row in rows)
    for k in "BP":
        path, = case.glob(f"export_*/pose-{k}-{pid}.csv")
        w = read_writer(path,path.parent.name)
        assert not w.dropped and [s for _,s,_ in w.events]==[r[0] for r in rows]
    print("REJECT interrupted export even with",len(rows),"surviving callback and pose records")


interrupted()
reject("flight","incomplete admission",lose_completion)
reject("flight","unfinished admission",lambda c: change_boundary(c,"C",lambda _: "65 64"))
reject("flight","barrier sequence",lambda c: change_boundary(c,"pending",lambda _: "0"))
reject("during","export before join",lambda c: change_boundary(c,"joined",
       lambda p: str(json.loads((p/"snapshot.json").read_text())["at"])))
reject("active","pose footer or keys P",change_pose)
reject("active","receiver prefix R",lambda c:
       replace(next(c.glob("export_*/receiver-*.csv")),"R,50000000,","R,50000001,"))
reject("active","missing attempt or late challenge C",lambda c:
       replace(c/"journal"," x C 9999999999"," x C 50000000"))
reject("during","closed trace changed",lambda c:
       replace(c/"snapshot.json",'"callbacks.bin": "', '"callbacks.bin": "x'))
reject("passive","service footer",lambda c:
       replace(c/"service/footer","samples ","samples 0 "))
reject("passive","incomplete export",lambda c: (c/"service/boundary").unlink())
