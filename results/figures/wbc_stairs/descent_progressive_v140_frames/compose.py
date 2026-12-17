"""Diagnostic composite of the two recorded streams, with post-step floor forces."""
import cv2, json, subprocess, pathlib, numpy as np
out=pathlib.Path(__file__).resolve().parent
src=out.parents[2]/'runs/descent_progressive_v140'
body,ego=[cv2.VideoCapture(str(src/f)) for f in ('body.mp4','ego.mp4')]
cmd='ffmpeg -loglevel error -n -f rawvideo -pix_fmt bgr24 -s 1280x540 -r 25 -i - -c:v libx264 -threads 3 -preset veryfast -crf 17 -pix_fmt yuv420p -movflags +faststart'.split()
encoder=subprocess.Popen(cmd+[str(out/'ground.mp4')],stdin=subprocess.PIPE)
frames=[]
bad=0
for step,line in enumerate(open(src/'physics.jsonl')):
    r=json.loads(line)
    bad+=int(r['forbidden_contact'])
    if step%8:continue
    i=step//8
    ok,b=body.read()
    if not i%2:valid,e=ego.read()
    assert valid and ok and abs(r['timestamp']-(i*.04+.005))<1e-6
    frame=np.full((540,1280,3),(33,25,17),np.uint8)
    frame[:,:960]=b
    frame[:240,960:]=e
    loads=[sum(c['force_world_N'][2] for c in r['contacts'] if c['allowed_sole_support'] and 0 in c['geoms'] and min_id<=max(c['geoms'])<min_id+4) for min_id in (66,81)]
    rows=['G1  /  V90 fixed course',f"Body    {r['timestamp']:7.3f} s",f"Head    {i//2*.08:7.3f} s",f"Tilt    {r['tilt_rad']:.3f} rad",f"Floor L  {loads[0]:6.1f} N",f"Floor R  {loads[1]:6.1f} N",f"Forbidden samples  {bad}",'Strict physics: FAIL']
    for j,t in enumerate(rows):
        cv2.putText(frame,t,(975,270+35*j),0,.62,(90,160,255) if j>=6 else (225,240,242),1,cv2.LINE_AA)
    encoder.stdin.write(frame.tobytes())
    if i in (725,800,850,900,925,980):frames.append(cv2.resize(frame,(640,270),interpolation=cv2.INTER_AREA))
encoder.stdin.close()
assert encoder.wait()==0 and i==980 and not body.read()[0] and not ego.read()[0]
assert cv2.imwrite(str(out/'ground.jpg'),np.vstack([np.hstack(frames[k:k+2]) for k in (0,2,4)]))
print(bad,loads)
