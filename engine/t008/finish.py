"""Fuse a Colab return archive, verify inputs and score all four scenes on Mac."""
import argparse
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path
from package import sha,read

SCENES=("41069042","41069043","41142278","42445173")


def finish(archive,output,bundles):
    output.mkdir(parents=True,exist_ok=False)
    with zipfile.ZipFile(archive) as z:
        if any(Path(n).is_absolute() or ".." in Path(n).parts for n in z.namelist()):
            raise ValueError("Invalid archive path")
        z.extractall(output)
    for scene in SCENES:
        run=output/scene
        if read(run/"prediction.json")["scene_id"]!=scene:
            raise ValueError("Scene mismatch")
        with tempfile.TemporaryDirectory() as d:
            with zipfile.ZipFile(bundles/(scene+".zip")) as z:
                z.extractall(d)
            subprocess.run([sys.executable,str(Path(__file__).with_name("reconstruct.py")),d,str(run/"mesh"),"--mode","rgb_pose","--predictions",str(run)],check=True)
    subprocess.run([sys.executable,str(Path(__file__).with_name("evaluate.py")),str(output)],check=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("returned_zip",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--bundles",type=Path,default=Path("outputs/T008"))
    a=parser.parse_args()
    finish(a.returned_zip,a.output,a.bundles)
