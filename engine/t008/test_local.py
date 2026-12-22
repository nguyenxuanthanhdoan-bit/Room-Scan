import subprocess
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

import numpy as np
import cv2
import open3d as o3d
from package import COORD, read, sha, validate, video, write
from reconstruct import fuse
from evaluate import depth_scores, geometry, scores


class Local(unittest.TestCase):
    def test_video_to_fusion(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            k=dict(width=64,height=48,fx=52,fy=52,cx=32,cy=24)
            frames=[]
            clip=root/"sample.mp4"
            writer=cv2.VideoWriter(str(clip),cv2.VideoWriter_fourcc(*"mp4v"),10,(64,48))
            self.assertTrue(writer.isOpened())
            for i in range(3):
                pose=np.eye(4)
                pose[0,3]=.03*i
                frames.append(dict(frame_id=str(i),timestamp=i/10,intrinsics=k,pose_c2w=pose.tolist()))
                writer.write(np.full((48,64,3),100,np.uint8))
            writer.release()
            m=dict(scene_id="fixture",frames=frames,coordinate_system=COORD,units=dict(spatial_coordinates="meters",timestamps="seconds"))
            write(root/"camera.json",m)
            video(clip,root/"camera.json",root/"bundle.zip",.005)
            with zipfile.ZipFile(root/"bundle.zip") as z:
                z.extractall(root/"pkg")
            m2=read(root/"pkg/manifest.json")
            validate(root/"pkg",m2)
            job=subprocess.run([sys.executable,str(Path(__file__).with_name("reconstruct.py")),str(root/"pkg"),str(root/"bad"),"--mode","lidar"],capture_output=True,text=True)
            self.assertNotEqual(job.returncode,0)
            self.assertIn("CAPABILITY_UNSUPPORTED",job.stderr)
            m["frames"][1]["timestamp"]+=.02
            write(root/"camera.json",m)
            with self.assertRaisesRegex(ValueError,"PTS"):
                video(clip,root/"camera.json",root/"bad.zip",.005)
            results=[]
            for f in frames:
                name=f["frame_id"]+".npz"
                np.savez(root/name,z_m=np.ones((48,64)),mask=np.ones((48,64),bool))
                results.append(dict(frame_id=f["frame_id"],sha256=sha(root/name)))
            write(root/"prediction.json",dict(input_sha256=sha(root/"pkg/manifest.json"),source="predicted_rgb_pose",frames=results))
            fuse(root/"pkg",m2,root,root/"mesh")
            self.assertTrue((root/"mesh/surface_mesh.ply").is_file())

    def test_metrics(self):
        g=np.ones(4)
        self.assertEqual(scores(depth_scores(g,g,g>0))["delta1"],1)
        self.assertAlmostEqual(scores(depth_scores(g+.1,g,g>0))["RMSE_m"],.1)
        self.assertIsNone(scores(depth_scores(g,g,g<0))["AbsRel"])
        def point(z):
            cloud=o3d.geometry.PointCloud()
            cloud.points=o3d.utility.Vector3dVector([[0,0,z]])
            return cloud
        self.assertAlmostEqual(geometry(point(0),point(.08))[0]["chamfer_cm"],8)
        self.assertEqual(geometry(point(0),point(.08))[0]["fscore_5cm"],0)
        self.assertEqual(geometry(point(0),point(0))[0]["fscore_5cm"],1)


if __name__=="__main__":
    unittest.main()
