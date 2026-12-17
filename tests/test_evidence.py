import json
from pathlib import Path
import tempfile
import unittest
from visual_runtime.evidence import RecordStream,ArrayStream
import numpy as np
import struct


class EvidenceTests(unittest.TestCase):
    def test_streaming_export_preserves_order_and_finite_rows(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"control";s=RecordStream(p)
            rows=[{"timestamp":i*.005,"gait_completed_steps":i//100} for i in range(500)]
            for row in rows:s.append(row)
            s.close();self.assertEqual(len(s),500);self.assertEqual(s.maximum_completed_steps,4)
            self.assertEqual(json.loads(p.with_suffix(".json").read_text()),rows)
            self.assertEqual([json.loads(x) for x in p.with_suffix(".jsonl").read_text().splitlines()],rows)
            with self.assertRaises(RuntimeError):s.append({})

    def test_raw_sensor_stream_is_byte_exact_and_owns_its_samples(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/"depth.bin";stream=ArrayStream(path,(2,3))
            frame=np.array([[.2,np.nan,np.inf],[-np.inf,0.,1.25]],np.float32)
            expected=frame.astype("<f4").tobytes();stream.append(frame,1.25,7);frame[:]=42.
            stream.close();raw=path.read_bytes()
            self.assertEqual(struct.unpack("<dQ",raw[:16]),(1.25,7))
            self.assertEqual(raw[16:],expected)
            schema=json.loads(path.with_suffix(".schema.json").read_text())
            self.assertEqual(schema["frames"],1);self.assertEqual(schema["frame_bytes"],len(raw))
            with self.assertRaises(RuntimeError):stream.append(frame,1.5,8)

    def test_rgb_bytes_and_monotonic_pairing_are_preserved(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"rgb.bin";s=ArrayStream(p,(2,2,3),dtype=np.uint8,units="RGB8")
            a=np.arange(12,dtype=np.uint8).reshape(2,2,3);s.append(a,0.,1)
            with self.assertRaises(ValueError):s.append(a,0.,2)
            with self.assertRaises(ValueError):s.append(a,.02,1)
            s.close();self.assertEqual(p.read_bytes()[16:],a.tobytes())
            schema=json.loads(p.with_suffix(".schema.json").read_text());self.assertEqual(schema["frame_bytes"],28)
            self.assertEqual(schema["dtype"],"|u1");self.assertEqual(schema["units"],"RGB8")

    def test_bad_serialization_cannot_silently_produce_successful_evidence(self):
        with tempfile.TemporaryDirectory() as d:
            s=RecordStream(Path(d)/"control");s.append({"timestamp":float("nan")})
            with self.assertRaises(RuntimeError):s.close()
            self.assertFalse((Path(d)/"control.json").exists())


if __name__=="__main__":unittest.main()
