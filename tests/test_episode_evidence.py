import tempfile
import struct
from pathlib import Path
import unittest
import json
import subprocess
import numpy as np
from visual_runtime.evidence import ArrayStream
from scripts.verify_episode_evidence import verify_sensors,verify_video


class EpisodeEvidenceTests(unittest.TestCase):
    def test_video_end_quantization_is_one_frame_and_sensor_count_must_match(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            subprocess.run(['ffmpeg','-v','error','-f','lavfi','-i','color=c=blue:s=32x32:r=25/2',
                '-frames:v','2','-c:v','libx264','-pix_fmt','yuv420p',str(root/'ego.mp4')],check=True)
            schema=root/'head_rgb.schema.json';schema.write_text(json.dumps({'frames':2}))
            report=verify_video(root,.085)
            self.assertTrue(report['pass_integrity'])
            self.assertAlmostEqual(report['frame_period_s'],.08)
            with self.assertRaises(ValueError):verify_video(root,.07)
            schema.write_text(json.dumps({'frames':3}))
            with self.assertRaises(ValueError):verify_video(root,.085)

    def test_held_rgb_requires_exact_content_and_cadence(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            raw = root/'head_rgb.bin'
            stream = ArrayStream(raw, (32,32,3), dtype=np.uint8, units='RGB8')
            frames = [np.full((32,32,3), i, np.uint8) for i in (10, 200)]
            for i, frame in enumerate(frames):
                stream.append(frame, i*.08, i+1)
            stream.close()
            subprocess.run(['ffmpeg','-v','error','-f','rawvideo','-pix_fmt','rgb24',
                            '-s','32x32','-r','25','-i','pipe:0','-an','-c:v','libx264',
                            '-pix_fmt','yuv420p',str(root/'ego.mp4')],
                           input=frames[0].tobytes()*2+frames[1].tobytes(), check=True)
            report = verify_video(root, .11)
            self.assertEqual(report['raw_camera_alignment']['held_frames'], 1)
            with raw.open('r+b') as f:
                f.seek(16)
                f.write(frames[1].tobytes())
            with self.assertRaisesRegex(ValueError, 'replay differs'):
                verify_video(root, .11)
            with raw.open('r+b') as f:
                f.write(struct.pack('<d', .01))
            with self.assertRaisesRegex(ValueError, 'timestamp'):
                verify_video(root, .11)

    def test_only_an_unencoded_terminal_sensor_sample_is_allowed(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            subprocess.run(['ffmpeg','-v','error','-f','lavfi','-i','color=c=blue:s=32x32:r=25/2',
                '-frames:v','2','-c:v','libx264','-pix_fmt','yuv420p',str(root/'ego.mp4')],check=True)
            schema=root/'head_rgb.schema.json'
            schema.write_text(json.dumps({'frames':3,'header_bytes':16,'frame_bytes':19}))
            with (root/'head_rgb.bin').open('wb') as f:
                for i,timestamp in enumerate((0.,.08,.16),1):
                    f.write(struct.pack('<dQ',timestamp,i));f.write(b'\0\0\0')
            report=verify_video(root,.16)
            self.assertTrue(report['pass_integrity'])
            self.assertEqual(report['raw_camera_alignment']['status'],'ONE_UNENCODED_TERMINAL_CAMERA_SAMPLE')
            # The same count difference is not accepted when the extra packet
            # is missing or does not match the simulation stop timestamp.
            schema.write_text(json.dumps({'frames':3,'header_bytes':16,'frame_bytes':19}))
            with (root/'head_rgb.bin').open('r+b') as f:
                f.seek(2*19);f.write(struct.pack('<dQ',.12,3))
            with self.assertRaises(ValueError):verify_video(root,.16)

    def test_fast_mode_can_omit_only_the_unused_policy_camera(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            for name in ['head_rgb','head_depth','terrain_depth']:
                stream=ArrayStream(root/(name+'.bin'),(2,2));stream.append(np.ones((2,2),np.float32),0.,1);stream.close()
            self.assertTrue(verify_sensors(root,require_policy_depth=False)['pass_integrity'])
            with self.assertRaises(FileNotFoundError):verify_sensors(root)
            (root/'terrain_depth.schema.json').unlink()
            with self.assertRaises(FileNotFoundError):verify_sensors(root,require_policy_depth=False)

    def test_pairing_and_truncated_raw_camera_are_detected(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            for name in ['head_rgb','head_depth','terrain_depth','policy_depth']:
                stream=ArrayStream(root/(name+'.bin'),(2,2))
                for i in range(2):stream.append(np.ones((2,2),np.float32),i*.08,i+1)
                stream.close()
            self.assertTrue(verify_sensors(root)['pass_integrity'])
            path=root/'terrain_depth.bin'
            with path.open('r+b') as f:f.truncate(path.stat().st_size-1)
            with self.assertRaises(ValueError):verify_sensors(root)
