"""Rebuild the four historical game bridges in isolated staging directories."""
import argparse
from pathlib import Path
import os
import shutil
import subprocess
import hashlib
import struct
import tempfile

ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / 'descent/dll-sources'
PROFILES = ('descent','willow','terrain','granite')

# Original linker timestamps and CodeView PDB IDs, little endian.
# These are the only fields that differ on a second MSVC link.
LINK = {
    'descent': ('b5e6206b', 'f91b5b30c618504bac2977223a7f796a'),
    'willow': ('38fb216b', '4c53609bc9f67646a065c2074c6f7c95'),
    'terrain': ('840b226b', 'a469762b96d2a948b5b68d76f7a677c8'),
    'granite': ('8812236b', '6008a29518b81a49b9737c5239613f2b'),
}
EXPECTED = {
    "edge_descent.dll": "1db3ecd33b4bc800038f772b79becb2e6ff0e2b897301811b897675c5f72f552",
    "edge_willow.dll": "b44a926a1bebbb5104848a45663e412298d6fe7f32ab31ee8c7cf6fe34c0e86d",
    "edge_terrain.dll": "7475cab075eaf0d9b28d950323555d95ec4d1863500abec47c470c2750b2f8d1",
    "edge_granite.dll": "c3735e180d090407d3ad08c01945230dab168d388a5a794dfd560a1dc7740fd0"
}

def reproduce(profile, binary):
    # Recreate the original DLL, not a new debugger pair. Reject a different
    # build, including any change in .text or in the debug directory layout.
    data = bytearray(binary)
    stamp, guid = map(bytes.fromhex, LINK[profile])
    pe = struct.unpack_from('<I', data, 60)[0]
    if data[pe:pe+4] != b'PE\0\0' or struct.unpack_from('<H',data,pe+24)[0] != 0x20b:
        raise ValueError('Expected a PE32+ DLL')
    count = struct.unpack_from('<H',data,pe+6)[0]
    sections = pe+24+struct.unpack_from('<H',data,pe+20)[0]
    table,size = struct.unpack_from('<II',data,pe+24+112+6*8)
    if size!=3*28:
        raise ValueError('Unexpected MSVC debug directory')
    codeview = None
    for idx in range(count):
        pos=sections+idx*40
        va,raw,offset=struct.unpack_from('<III',data,pos+12)
        if not (va <= table and table+size <= va+raw):
            continue
        if data[pos:pos+6]!=b'.rdata':
            raise ValueError('Unexpected directory section')
        start=offset+table-va
        for entry in range(start,start+size,28):
            if data[entry+4:entry+8]!=data[pe+8:pe+12]:
                raise ValueError('Inconsistent linker time')
            data[entry+4:entry+8]=stamp
            if struct.unpack_from('<I',data,entry+12)[0]==2:
                codeview=struct.unpack_from('<I',data,entry+24)[0]
        break
    if not codeview or data[codeview:codeview+4]!=b'RSDS':
        raise ValueError('Missing CodeView signature')
    data[pe+8:pe+12]=stamp
    data[codeview+4:codeview+20]=guid
    if hashlib.sha256(data).hexdigest()!=EXPECTED['edge_'+profile+'.dll']:
        raise ValueError('Source or toolchain differs from the historical build')
    return data

def build(folder, profile):
    # Keep source paths relative to the same crate. Never modify the checkout.
    for file in ['Cargo.toml','Cargo.lock']:
        shutil.copyfile(ROOT/file,folder/file)
    for crate in ('descent','bench','core','wasm'):
        (folder/crate).mkdir()
        shutil.copyfile(ROOT/crate/'Cargo.toml',folder/crate/'Cargo.toml')
        shutil.copytree(ROOT/crate/'src',folder/crate/'src')
    src=folder/'descent/src'
    if profile in ('descent','willow'):
        for name in ('bridge.rs','lib.rs'):
            shutil.copyfile(ARCHIVE/profile/name,src/name)
        shutil.copyfile(ARCHIVE/'single.rs',src/'single.rs')
        (src/'course.rs').unlink()
    if profile=='granite':
        bridge=src/'bridge.rs'
        old=bridge.read_text(encoding='utf-8')
        marker='let prev=map.pos(&run.frame);'
        if old.count(marker)!=1:
            raise RuntimeError('The historical insertion point changed')
        bridge.write_text(old.replace(marker,marker+'\n        conditions(&mut run,prev);')+'\n'+
                          (ARCHIVE/'conditions.rs').read_text(encoding='utf-8'),encoding='utf-8')
    env=os.environ.copy()
    for key in ('CARGO_TARGET_DIR','RUSTFLAGS','CARGO_ENCODED_RUSTFLAGS','RUSTC_WRAPPER'):
        env.pop(key,None)
    subprocess.run(['cargo','build','--locked','--offline','--release','-p','edge-descent','--lib'],cwd=folder,env=env,check=True)
    return folder/'target/release/edge_descent.dll'

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile',choices=(*PROFILES,'all'),default='all',nargs='?')
    parser.add_argument('--out',type=Path,default=ROOT/'target/bridge-review')
    args=parser.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    for profile in PROFILES if args.profile=='all' else [args.profile]:
        with tempfile.TemporaryDirectory(dir=args.out) as stage:
            dll=build(Path(stage),profile)
            output=reproduce(profile,dll.read_bytes())
            sha=hashlib.sha256(output).hexdigest()
            dest=args.out/('edge_'+profile+'.dll')
            print(dest.name,sha,flush=True)
            dest.write_bytes(output)
if __name__=='__main__':
    main()
