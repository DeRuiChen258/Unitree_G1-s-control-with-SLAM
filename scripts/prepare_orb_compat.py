"""Derive audited ORB compatibility units; never modify the original tree."""
import argparse
import difflib
import hashlib
import json
from pathlib import Path


def prepare_serialization(source,output):
    changes={}
    original=(source/'src/MapPoint.cc').read_text()
    begin=original.index('void MapPoint::PreSave(');end=original.index('void MapPoint::PostLoad(',begin)
    region=original[begin:end]
    old='for(std::map<KeyFrame*,std::tuple<int,int> >::const_iterator it = mObservations.begin(), end = mObservations.end(); it != end; ++it)'
    if region.count(old)!=1 or 'EraseObservation(pKFi);' not in region:
        raise ValueError('Unreviewed MapPoint::PreSave source')
    replacement='const auto observations = GetObservations();\n    for(auto it = observations.cbegin(), end = observations.cend(); it != end; ++it)'
    derived=original[:begin]+region.replace(old,replacement)+original[end:]
    old='mpRefKF=mObservations.begin()->first;'
    if derived.count(old)!=1:raise ValueError('Unreviewed empty-observation reference assignment')
    derived=derived.replace(old,'mpRefKF=mObservations.empty() ? nullptr : mObservations.begin()->first;')
    changes['MapPoint.cc']=(original,derived,'Snapshot observations before erase during serialization; guard empty reference observations')
    original=(source/'src/Map.cc').read_text()
    begin=original.index('void Map::PreSave(');end=original.index('void Map::PostLoad(',begin)
    region=original[begin:end];old='for(MapPoint* pMPi : mspMapPoints)'
    if region.count(old)!=2:raise ValueError('Unreviewed Map::PreSave point iteration')
    region=region.replace(old,'const auto points_before_pruning = mspMapPoints;\n    for(MapPoint* pMPi : points_before_pruning)',1)
    region=region.replace(old,'const auto points_before_backup = mspMapPoints;\n    for(MapPoint* pMPi : points_before_backup)',1)
    changes['Map.cc']=(original,original[:begin]+region+original[end:],'Snapshot map point sets before callbacks may erase points')
    records={}
    for name,(original,derived,reason) in changes.items():
        (output/name).write_text(derived)
        (output/(name+'.patch')).write_text(''.join(difflib.unified_diff(original.splitlines(True),derived.splitlines(True),
            fromfile=str(source/'src'/name),tofile='project-local generated '+name)))
        records[name]={'source':str(source/'src'/name),'original_sha256':hashlib.sha256(original.encode()).hexdigest(),
            'derived_sha256':hashlib.sha256(derived.encode()).hexdigest(),'reason':reason}
    (output/'serialization_provenance.json').write_text(json.dumps({'original_tree_modified':False,
        'scope':'Serialization iterator lifetime only; tracking/optimization equations unchanged','files':records},indent=2)+'\n')


def prepare(source, output):
    original=(source/"src/Frame.cc").read_text()
    begin=original.index("void Frame::ComputeBoW()")
    end=original.index("void Frame::UndistortKeyPoints()",begin)
    replacement="""void Frame::ComputeBoW()
{
    if(mBowVec.empty())
    {
        vector<cv::Mat> vCurrentDesc = Converter::toDescriptorVector(mDescriptors);
        mpORBvocabulary->transform(vCurrentDesc,mBowVec,mFeatVec,4);
    }
}

"""
    # Require the exact algorithm plus the known side-effect block being removed.
    region=original[begin:end]
    for required in ['mpORBvocabulary->transform(vCurrentDesc,mBowVec,mFeatVec,4);',
                     'myfile.open("/home/aazam/abc.txt")','cv::Mat::zeros(480, 640, CV_8UC3)']:
        if required not in region:raise ValueError("Unreviewed ORB ComputeBoW source; compatibility patch refused")
    derived=original[:begin]+replacement+original[end:]
    output.mkdir(parents=True,exist_ok=True)
    (output/"Frame.cc").write_text(derived)
    (output/"Frame.patch").write_text("".join(difflib.unified_diff(original.splitlines(True),derived.splitlines(True),
        fromfile=str(source/"src/Frame.cc"),tofile="project-local generated Frame.cc")))
    (output/"provenance.json").write_text(json.dumps({
        "source":str(source/"src/Frame.cc"),"original_sha256":hashlib.sha256(original.encode()).hexdigest(),
        "derived_sha256":hashlib.sha256(derived.encode()).hexdigest(),
        "reason":"Remove fabricated blank debug images, misleading track-loss print and hard-coded external file write from normal BoW computation",
        "algorithm":"Unchanged descriptor-to-BoW transform; other CPU ORB sources compiled read-only in place",
        "original_tree_modified":False},indent=2))
    prepare_serialization(source,output)


if __name__=="__main__":
    parser=argparse.ArgumentParser();parser.add_argument("--source",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True);args=parser.parse_args()
    prepare(args.source,args.output)
