"""Offline sidecar experiment. No source capture is modified."""
import hashlib, struct, sys, json
from pathlib import Path
from io import BytesIO
LAYOUT = {(0,0,1941441):1941504,(0,16,1941440):1941505,(7,0,1):3456065}

def header(h):
    if len(h)!=64 or h[:2]!=b'=@' or h[56:]!=bytes([254,1])*4:
        raise ValueError("invalid header")
    kind,sensor,frame,declared,tick=struct.unpack_from(">BBIII",h,2)
    size=LAYOUT.get((kind,sensor,declared))
    if not size:
        raise ValueError("unsupported layout")
    return size,kind,sensor,frame,tick

def index(f):
    offset=0
    while True:
        f.seek(offset)
        h=f.read(64)
        if len(h)<64:
            return
        size,*fields=header(h)
        payload=f.read(size-64)
        proof=f.read(64)
        if len(proof)<64:
            return
        header(proof)
        checksum=hashlib.sha256(h)
        checksum.update(payload)
        yield [offset,size,*fields,checksum.hexdigest()]
        offset+=size

def check(f,row):
    offset,size,*fields,digest=row
    f.seek(offset)
    data=f.read(size)
    return len(data)==size and hashlib.sha256(data).hexdigest()==digest and list(header(data[:64]))==[size,*fields]

def test():
    b=bytearray(1941504)
    struct.pack_into(">BBBBIII",b,0,61,64,0,0,1,1941441,500)
    b[56:64]=bytes([254,1])*4
    data=b*3
    rows=list(index(BytesIO(data)))
    assert len(rows)==2 and check(BytesIO(data),rows[1])
    assert len(list(index(BytesIO(data[:len(b)*2+63]))))==1
    data[75]^=1
    assert not check(BytesIO(data),rows[0]) and check(BytesIO(data),rows[1])
    data[len(b)]=0
    try:
        list(index(BytesIO(data)))
    except ValueError:
        return
    raise AssertionError("accepted damaged boundary")

if __name__=="__main__":
    test()
    root=Path(sys.argv[1])
    root.mkdir()
    count=total=0
    for p in sorted(Path("local").glob("chart-*/ep83.bin")):
        with p.open("rb") as f:
            rows=list(index(f))
            assert rows
            side=root/(p.parent.name+".json")
            side.write_text(json.dumps(dict(version=1,rows=rows)))
            saved=json.loads(side.read_text())
            assert saved["version"]==1
            expected=[(int(x[1]),x[2],int(x[3]),int(x[4])) for line in p.parent.with_suffix(".txt").read_text(encoding="utf-8-sig").splitlines() if line.startswith("frame,") and (x:=line.split(","))]
            assert expected==[(o,"luma" if k==7 else "mono"+str(s),i,t) for o,n,k,s,i,t,d in saved["rows"]]
            assert all(check(f,row) for row in reversed(saved["rows"]))
            count+=len(rows)
            total+=sum(r[1] for r in rows)
    print("matched",count,"frames",total,"bytes")
