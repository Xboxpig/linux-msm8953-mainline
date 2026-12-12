#!/usr/bin/env python3
from pathlib import Path
import argparse
import hashlib,struct,gzip
def load_image(b):
    assert b[:8]==b'ANDROID!'
    ks,ka,rs,ra,ss,sa,tags,pg,ver,os=struct.unpack_from('<10I',b,8)
    assert (pg,ss,ver)==(2048,0,0)
    off=pg+((ks+pg-1)//pg)*pg
    assert len(b)==off+((rs+pg-1)//pg)*pg
    kernel=b[pg:pg+ks]
    rd=b[off:off+rs]
    assert b[576:596]==hashlib.sha1(kernel+struct.pack('<I',ks)+rd+struct.pack('<II',rs,0)).digest()
    return b[:off],kernel,gzip.decompress(rd)
def members(cpio):
    p=0
    entries={}
    while True:
        h=cpio[p:p+110]
        assert h[:6]==b'070701'
        n=int(h[94:102],16);l=int(h[54:62],16)
        name=cpio[p+110:p+110+n-1].decode()
        if name=='TRAILER!!!':break
        start=(p+110+n+3)&~3
        end=(start+l+3)&~3
        assert name not in entries
        entries[name]=(p,start,end,cpio[start:start+l])
        p=end
    return entries

parser=argparse.ArgumentParser(description="Build TB8703N M248 from the M246 ramdisk and M248 artifacts")
parser.add_argument('m246',type=Path)
parser.add_argument('artifacts',type=Path)
parser.add_argument('output',type=Path)
args=parser.parse_args()
src=args.m246
assert not args.output.exists()
head,kernel,cpio=load_image(src.read_bytes())
original=head[64:576].rstrip(b'\0')
old=b'lk2nd.m28=finite-wdt-shell lk2nd.wdt_seconds=1800'
assert original.count(old)==1 and len(original)<512
cmd=original.replace(old,b'lk2nd.m28=continuous-wdt-shell')
assert b'lk2nd.wdt_seconds' not in cmd and len(cmd)<512
head=head[:64]+cmd.ljust(512,b'\0')+head[576:]
items=members(cpio)

def replace(name,blob):
    p,a,b,_=items[name]
    return cpio[p:p+54]+b'%08X'%len(blob)+cpio[p+62:a]+blob+bytes(-len(blob)%4)
def makefile(name,blob,ino):
    name=name.encode()+b'\x00'
    h=b'070701'+b''.join(b'%08X'%x for x in (ino,0o100644,0,0,1,0,len(blob),0,0,0,0,len(name),0))
    return h+name+bytes(-(110+len(name))%4)+blob+bytes(-len(blob)%4)
root=args.artifacts
assert len(items)==167
assert hashlib.sha256(items['m246-camera-libs/hw/camera.qcom.so'][3]).hexdigest()=='dc0f04688a93fc2f4590b98293477042835bf0712a6c2d417de7885a8ff5ef2f'
rc=items['m246-camera.rc'][3]
assert rc.count(b'    start vendor-camera64')==1
changes={'m246-camera.rc':rc.replace(b'on property:sys.boot_completed=1',b'on early-init\n    insmod /vendor/lib64/tb8703n_vcm.ko\n\non property:sys.boot_completed=1')}
for path in ['hw/camera.qcom.so','libcamera.so','libcamera/ipa/ipa_soft_simple.so']:
    changes['m246-camera-libs/'+path]=(root/Path(path).name).read_bytes()
extras={'m246-camera-libs/tb8703n_vcm.ko':(root/'tb8703n_vcm.ko').read_bytes()}
rd=bytearray()
for name,(p,a,b,blob) in items.items():
    rd+=replace(name,changes[name]) if name in changes else cpio[p:b]
trailer=b
for i,(name,blob) in enumerate(extras.items()):
    rd+=makefile(name,blob,0x5A000+i)
rd+=cpio[trailer:]
rd+=bytes(-len(rd)%512)
compressed=gzip.compress(rd,compresslevel=6,mtime=0)
image=(root/'Image.gz').read_bytes()
dtb=(root/'msm8953-lenovo-tb8703n.dtb').read_bytes()
assert b'ARM\x64' == gzip.decompress(image)[56:60]
assert dtb[:4]==bytes.fromhex('d00dfeed') and int.from_bytes(dtb[4:8],'big')==len(dtb)
kernel=image+dtb
header=bytearray(head[:2048]+kernel+bytes(-len(kernel)%2048))
struct.pack_into('<I',header,8,len(kernel))
struct.pack_into('<I',header,16,len(compressed))
header[576:596]=hashlib.sha1(kernel+struct.pack('<I',len(kernel))+compressed+struct.pack('<II',len(compressed),0)).digest()
result=bytes(header)+compressed+bytes(-len(compressed)%2048)
newhead,newkernel,newrd=load_image(result)
newitems=members(newrd)
assert newkernel==kernel and head[64:576]==newhead[64:576] and head[596:2048]==newhead[596:2048]
assert set(newitems)==set(items)|set(extras)
for name,e in items.items():assert newitems[name][3]==changes.get(name,e[3])
for name,blob in extras.items():assert newitems[name][3]==blob
out=args.output
out.write_bytes(result)
print(out,len(result),hashlib.sha256(result).hexdigest())
