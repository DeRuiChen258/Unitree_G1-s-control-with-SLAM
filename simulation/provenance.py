"""Launch-side source/dependency evidence. Never imported by online actors."""
import hashlib
import json
from pathlib import Path
import platform
import sys
import zipfile
import os


def capture(root,output,*,inspire=False):
    root=Path(root);files={};contents={}
    for directory in ["src","bindings","include","runtime","cuda","python","simulation","evaluation","scripts","configs","tests","benchmarks","cmake"]:
        for p in sorted((root/directory).rglob("*")):
            if p.is_file() and p.suffix in [".py",".cpp",".hpp",".h",".c",".cu",".json",".yaml",".yml",".sh",".cmake",".toml",".in",".npz"]:
                data=p.read_bytes();name=str(p.relative_to(root));contents[name]=data;files[name]=hashlib.sha256(data).hexdigest()
    hand_assets=[root/"assets/generated/g1_ftp_frames.xml",root/"assets/generated/inspire/g1_ftp.usdc"] if inspire else []
    for p in [*hand_assets,*sorted((root/"build").glob("*.so")),*sorted((root/"build/orb_compat").glob("*")),root/"assets/generated/g1_cad_dynamics.xml",root/"CMakeLists.txt",
              root/"build/CMakeCache.txt",root/"pyproject.toml",root/"requirements.txt",root/"environment.yml"]:
        if p.is_file():
            data=p.read_bytes();name=str(p.relative_to(root));contents[name]=data;files[name]=hashlib.sha256(data).hexdigest()
    report={"source_and_binary_sha256":files,"python":sys.version,"executable":sys.executable,"platform":platform.platform(),
            "scope":"Launch snapshot; final acceptance must keep these sources/binaries frozen until the run exits"}
    tree_hash=hashlib.sha256(json.dumps(files,sort_keys=True).encode()).hexdigest()
    archive=root/"results/repro/snapshots"/(tree_hash+".zip");archive.parent.mkdir(parents=True,exist_ok=True)
    if not archive.exists():
        temporary=archive.with_suffix(".zip.tmp")
        with zipfile.ZipFile(temporary,"x",compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
            for name,data in contents.items():z.writestr(name,data)
            z.writestr("snapshot_manifest.json",json.dumps(report,indent=2))
        os.replace(temporary,archive)
    report["source_tree_sha256"]=tree_hash
    report["source_and_binary_archive"]=str(archive.relative_to(root))
    report["archive_sha256"]=hashlib.sha256(archive.read_bytes()).hexdigest()
    Path(output).write_text(json.dumps(report,indent=2));return hashlib.sha256(json.dumps(report,sort_keys=True).encode()).hexdigest()
