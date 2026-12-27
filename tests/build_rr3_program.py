# 核对 src3 的原始文件，在临时目录生成适配 OpenCL 1.2 的 RR 对照程序和修改记录。
"""Prepare a separate build copy. Never write in the upstream tree."""
from pathlib import Path
from hashlib import sha256
from difflib import unified_diff
import sys

root=Path(__file__).resolve().parents[1]
src=root
build=Path(sys.argv[1]).resolve()
if build==src or src in build.parents:
    raise SystemExit("Use a separate build directory")
build.mkdir(parents=True,exist_ok=True)
checks={
    "rr.cl":"9c3415297040b79ba22f3bde860fdbcb325cdd1078672fe07fce44a5a8c7a03d",
    "event.h":"19db6570f4a4a34dc10443de4965defc8ce9301f96d1da262979bded3543f239",
    "request.h":"b1accbd3a51634e1d27923de2b17df883a3b6ad2127b3a0f86a0aaf5e6c68710",
}
files={}
for name,digest in checks.items():
    data=(src/name).read_bytes()
    if sha256(data).hexdigest()!=digest:
        raise SystemExit("Unrecognized src3 input: "+name)
    files[name]=data.decode()
    print("PASS src3",name,"SHA256",digest)
print("INPUT source: project root")
orig=files['rr.cl']
code=orig
# Only local types and the colliding pointer name change. The device uses
# the project's OpenCL scalar typedefs, not host stdint.h / optional fp64.
for old,new,count in [
    ('typeof(reqs[0]) a','struct Request const a',1),
    ('typeof(reqs) b =','global struct Request const *target =',1),
    ('typeof(*bitmap) j','u8 j',1),
    ('b->','target->',orig.count('b->')),
]:
    if code.count(old)!=count or not count:
        raise SystemExit("Unexpected revision of src3")
    code=code.replace(old,new)
diff=''.join(unified_diff(orig.splitlines(True),code.splitlines(True),
                         'rr.cl','temporary/rr.cl',n=1))
(build/'rr3_compat.diff').write_text(diff)
# Inline headers from the checked src3 source, not the old project root.
# Scope tag aliases to avoid collision with the existing GPU-side Request.
def body(s):
    return ''.join(line for line in s.splitlines(True) if not line.startswith('#include "'))
prefix='''#include "gpu/types.h"
#define Request RR3Request
#define Event RR3Event
'''
post='''
#undef Event
#undef Request
typedef char event_size_3[sizeof(struct RR3Event)==34 ? 1 : -1];
typedef char request_size_3[sizeof(struct RR3Request)==72 ? 1 : -1];
#include "tests/reference/rr3_parallel.cl"
#include "rrv.cl"
#include "search.cl"
'''
program=prefix+body(files['event.h'])+body(files['request.h'])+body(code)+post
(build/'program3.cl').write_text(program)
