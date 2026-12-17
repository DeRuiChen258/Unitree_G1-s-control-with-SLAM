"""Hold out the near half of recorded depth for 3.2 s, with unmodified pose estimates."""
import argparse
import json
from pathlib import Path
import numpy as np
from visual_runtime.keyframe_memory import TerrainMemory


def evaluate(run,output):
    trace=json.loads((run/'vision/trace.json').read_text())
    schema=json.loads((run/'head_depth.schema.json').read_text())
    h,w=schema['shape']
    buf=np.memmap(run/'head_depth.bin',mode='r',dtype=[('t','<f8'),('seq','<u8'),('z','<f4',(h,w))])
    rgb=np.memmap(run/'head_rgb.bin',mode='r',dtype=[('t','<f8'),('seq','<u8'),('rgb','u1',(h,w,3))])
    yy,xx=np.indices((h,w))
    # Remove depth only at the input to memory. No hidden data for selection.
    samples=[]
    for end in [7.,12.,17.,22.,27.,32.,37.]:
        mem=TerrainMemory(stride=5)
        for r in trace:
            t=r['timestamp']
            if t<end-5.5 or t>end+1e-6:continue
            i=r['sequence']-1
            assert buf[i]['seq']==i+1 and abs(buf[i]['t']-t)<1e-6
            view=r['depth_free_space_views'][0]
            K=np.array(view['intrinsics'])
            T=np.array(view['T_odom_optical'])
            assert rgb[i]['seq']==i+1 and abs(rgb[i]['t']-t)<1e-6
            depth=buf[i]['z'].copy()
            if t>end-3.2:depth[h//2:]=0
            optical=np.stack([(xx-K[0,2])/K[0,0]*depth,(yy-K[1,2])/K[1,1]*depth,depth],axis=2)
            points=optical@T[:3,:3].T+T[:3,3]
            M=r.get('memory_map_from_odom')
            valid=M is not None if 'memory_map_from_odom' in r else r['valid']
            fused,meta=mem.update(t,i+1,r['map_id'],valid,r['map_changed'],T,K,depth,points,r['tracked_map_points'],M,rgb[i]['rgb'])
        camera=(fused[meta['current']:,:3]-T[:3,3])@T[:3,:3]
        uv=np.rint(camera[:,:2]/camera[:,2,None]*K.diagonal()[:2]+K[:2,2]).astype(int)
        x,y=uv.T
        ok=(x>=0)&(x<w)&(y>=h//2)&(y<h)
        x,y=x[ok],y[ok]
        expected=buf[i]['z'][y,x]
        good=(expected>.08)&(expected<4.)
        error=abs(camera[ok,2][good]-expected[good])
        if end in [12.,27.,32.]:
            import cv2
            def color(z):
                raw=cv2.applyColorMap(np.uint8(np.clip(z*75,0,255)),cv2.COLORMAP_TURBO)
                raw[~np.isfinite(z)|(z<=0)]=0
                return raw
            before=color(depth)
            after=before.copy()
            history=np.zeros_like(depth)
            history[y,x]=camera[ok,2]
            overlay=color(history)
            after[history>0]=overlay[history>0]
            prev=color(buf[meta['selected']-1]['z']) if meta['selected'] else np.zeros_like(after)
            panels=[]
            for title,panel in [('History  -%.2fs'%(meta['age_s'] or 0),prev),('Current  %.2fs'%float(buf[i]['t']),before),
                                ('Two-frame replay',after),('Held-out depth',color(buf[i]['z']))]:
                a=cv2.copyMakeBorder(panel,32,0,0,0,cv2.BORDER_CONSTANT,value=(33,25,16))
                cv2.putText(a,title,(9,22),0,.56,(240,240,240),1,cv2.LINE_AA)
                panels.append(a)
            cv2.imwrite(str(output.with_name(output.stem+'_'+str(int(end))+'.png')),np.hstack(panels))
        samples.append(dict(time_s=float(buf[i]['t']),selected=meta['selected'],age_s=meta['age_s'],
                            pixels_withheld=int(np.sum((buf[i]['z'][h//2:]>.08)&(buf[i]['z'][h//2:]<4.))),points=len(error),median_mm=float(np.median(error)*1000) if len(error) else None,
                            p90_mm=float(np.percentile(error,90)*1000) if len(error) else None,
                            within_30mm=int(np.sum(error<=.03))))
    output.write_text(json.dumps(samples,indent=2))
    for row in samples:print(row)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    parser.add_argument('output',type=Path)
    a=parser.parse_args()
    evaluate(a.run,a.output)
