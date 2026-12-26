"""仅对本批次的短帧做补字节敏感性复核，源文件不变。"""
import csv, itertools, zlib, struct
from pathlib import Path
from collections import Counter

here=Path(__file__).resolve().parent
src=here.parent/'capture.bin'
data=src.read_bytes()
offs=[]
i=data.find(b'GS01')
while i!=-1:
    offs.append(i)
    i=data.find(b'GS01',i+4)
assert len(data)-offs[-1]<132  # 结束帧之后读取到的下一帧片段
one=[bytes([i]) for i in range(256)]
def valid(b):
    return len(b)==132 and zlib.crc32(b[:128])==struct.unpack_from('<I',b,128)[0]
def restore(b):
    # 单缺字节遍历所有可能位置。双缺字节检验两处常见边界及相邻位置组合。
    candidates={}
    if len(b)==131:
        for i in range(4,132):
            pre,post=b[:i],b[i:]
            for x in one:
                c=pre+x+post
                if valid(c): candidates.setdefault(c,(i,))
    elif len(b)==130:
        for i,j in itertools.combinations([63,64,65,66,127,128,129,130],2):
            pre,mid,post=b[:i],b[i:j-1],b[j-1:]
            for x in one:
                left=pre+x+mid
                for y in one:
                    c=left+y+post
                    if valid(c): candidates.setdefault(c,(i,j))
    if len(candidates)!=1:
        raise ValueError((len(candidates),struct.unpack_from('<I',b,4)))
    return next(iter(candidates.items()))
stats=[]
frames=[]
for n,(i,j) in enumerate(zip(offs,offs[1:])):
    b=data[i:j]
    if not valid(b):
        c,idx=restore(b)
        vals=struct.unpack_from('<4s11I',c)
        stats.append([n,i,len(b),vals[2],vals[7],vals[8],vals[9],'+'.join(map(str,idx))])
        b=c
    assert struct.unpack_from('<I',b,4)[0]==n and valid(b)
    frames.append(b)
assert struct.unpack_from('<I',frames[-1],32)[0]==11
with (here/'短帧复核.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f)
    w.writerow(['seq','source_offset','bytes_received','ms','group','stage','cycle','possible_offset_zero_based'])
    w.writerows(stats)
print(len(frames),len(stats),Counter(t[7] for t in stats),Counter((t[4],t[5]) for t in stats))
(here/'sensitivity_only.bin').write_bytes(b''.join(frames))
