"""Bounded asynchronous evidence storage; failures abort rather than drop rows."""
import json
import os
from pathlib import Path
import queue
import threading
import struct
import numpy as np


class RecordStream:
    def __init__(self,path,capacity=1024,mirror_json=True):
        self.path=Path(path);self.path.parent.mkdir(parents=True,exist_ok=True)
        self.queue=queue.Queue(maxsize=capacity);self.error=None;self.closed=False
        self.mirror_json=bool(mirror_json)
        self.count=0;self.maximum_completed_steps=0
        self.thread=threading.Thread(target=self._write,name="evidence_"+self.path.name,daemon=True);self.thread.start()

    def _write(self):
        try:
            with self.path.with_suffix(".jsonl").open("x",buffering=65536) as stream:
                while True:
                    row=self.queue.get()
                    if row is None:break
                    stream.write(json.dumps(row,allow_nan=False,separators=(",",":"))+"\n")
                    if self.queue.empty():stream.flush()
                stream.flush();os.fsync(stream.fileno())
        except BaseException as error:self.error=error

    def append(self,row):
        if self.closed:raise RuntimeError("Evidence stream already closed")
        if self.error:raise RuntimeError("Evidence writer failed") from self.error
        try:self.queue.put_nowait(row)
        except queue.Full:raise RuntimeError("Bounded evidence queue exhausted; no rows may be dropped") from None
        self.count+=1;self.maximum_completed_steps=max(self.maximum_completed_steps,row.get("gait_completed_steps",0))

    def __len__(self):return self.count

    def close(self):
        if self.closed:return
        self.closed=True
        if not self.error:
            try:self.queue.put(None,timeout=5.)
            except queue.Full:raise TimeoutError("Evidence queue could not drain") from None
            self.thread.join(timeout=10.)
            if self.thread.is_alive():raise TimeoutError("Evidence writer did not finish")
        if self.error:raise RuntimeError("Evidence writer failed") from self.error
        if not self.mirror_json:return
        # Streaming compatibility export for existing offline tools. No whole
        # episode is materialized in RAM, even during finalization.
        destination=self.path.with_suffix(".json");temporary=destination.with_suffix(".json.tmp")
        with self.path.with_suffix(".jsonl").open() as source,temporary.open("x") as target:
            target.write("[\n");first=True
            for line in source:
                if not first:target.write(",\n")
                target.write(line.rstrip("\n"));first=False
            target.write("\n]\n");target.flush();os.fsync(target.fileno())
        temporary.replace(destination)


class ArrayStream:
    """Byte-exact bounded sensor recording: <float64 time,uint64 seq,array>."""
    def __init__(self,path,shape,capacity=128,dtype=np.float32,units="optical_depth_m"):
        self.path=Path(path);self.shape=tuple(shape);self.dtype=np.dtype(dtype);self.units=units
        if not self.shape or any(n<=0 for n in self.shape) or self.dtype not in [np.dtype(np.float32),np.dtype(np.uint8)]:raise ValueError("Sensor recording schema")
        self.disk_dtype=self.dtype.newbyteorder("<");self.last_timestamp=-float("inf");self.last_sequence=-1
        self.queue=queue.Queue(maxsize=capacity)
        self.count=0;self.error=None;self.closed=False
        self.thread=threading.Thread(target=self._write,name="sensor_"+self.path.name,daemon=True);self.thread.start()

    def _write(self):
        try:
            with self.path.open("xb",buffering=1024*1024) as stream:
                while True:
                    item=self.queue.get()
                    if item is None:break
                    ts,seq,array=item;stream.write(struct.pack("<dQ",ts,seq));stream.write(array.astype(self.disk_dtype,copy=False).tobytes())
                stream.flush();os.fsync(stream.fileno())
        except BaseException as error:self.error=error

    def append(self,array,timestamp,sequence):
        if self.closed or self.error:raise RuntimeError("Sensor recorder unavailable") from self.error
        array=np.asarray(array)
        if array.dtype!=self.dtype or array.shape!=self.shape:raise ValueError("Sensor recorder shape/dtype")
        if not np.isfinite(timestamp) or timestamp<=self.last_timestamp or sequence<=self.last_sequence or sequence<0 or sequence>=2**64:raise ValueError("Sensor recording timestamp/sequence")
        try:self.queue.put_nowait((float(timestamp),int(sequence),array.copy()))
        except queue.Full:raise RuntimeError("Sensor evidence queue exhausted") from None
        self.count+=1;self.last_timestamp=float(timestamp);self.last_sequence=int(sequence)

    def close(self):
        if self.closed:return
        self.closed=True
        if not self.error:
            self.queue.put(None,timeout=5.);self.thread.join(timeout=10.)
            if self.thread.is_alive():raise TimeoutError("Sensor recorder did not stop")
        if self.error:raise RuntimeError("Sensor evidence writer failed") from self.error
        self.path.with_suffix(".schema.json").write_text(json.dumps({"shape":self.shape,"dtype":self.disk_dtype.str,"units":self.units,
            "frames":self.count,"header":"<dQ: float64 canonical physics timestamp, uint64 sensor sequence",
            "header_bytes":16,"frame_bytes":16+self.dtype.itemsize*int(np.prod(self.shape)),"data":"Raw real camera samples, including invalid values"},indent=2))
