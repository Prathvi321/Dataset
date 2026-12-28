from config import *
from PIL import Image
mm={'parts':items}
cat=[dict(id=a['part_number'],name=a['part_ref'],supercategory='external_geneva_drive') for a in map(json.loads,(D/'parts.jsonl').read_text().splitlines())]
images=[];annotation=[];vis=[]
for j,view in enumerate(read(M/'cameras.json')['views'],1):
    width,height=view['width_px'],view['height_px']
    mask=np.array(Image.open(M/view['instance_mask']))
    z=np.array(Image.open(M/view['depth']))
    rgb=np.array(Image.open(M/view['image']))
    assert mask.shape==z.shape==rgb.shape[:2]==(height,width)
    assert np.array_equal(mask>0,z>0) and set(np.unique(mask))<=set(range(22))
    images.append(dict(id=j,file_name=(M/view['image']).relative_to(D).as_posix(),width=width,height=height,source_scene=view['source']))
    for a in mm['parts']:
        iid=a['instance_id']
        box=None;key=a['mask_id']
        m=mask==key
        area=int(m.sum())
        assert area==view['visible_pixels'][iid]
        present=True
        if area:
            assert present
            y,x=np.nonzero(m)
            box=[int(x.min()),int(y.min()),int(x.max()+1-x.min()),int(y.max()+1-y.min())]
            # COCO uncompressed RLE is column-major and starts with a background run.
            vec=m.T.ravel()
            runs=np.diff(np.r_[0,np.flatnonzero(vec[1:]!=vec[:-1])+1,len(vec)])
            if vec[0]:runs=np.r_[0,runs]
            assert np.array_equal(np.repeat(np.arange(len(runs))%2,runs),vec)
            annotation.append(dict(id=len(annotation)+1,image_id=j,category_id=a['part_number'],instance_id=iid,mask_id=key,area=area,iscrowd=0,bbox=box,segmentation=dict(size=[height,width],counts=runs.tolist())))
        vis.append(dict(image_id=j,instance_id=iid,mask_id=key,part_number=a['part_number'],state='visible' if area else ('occluded' if present else 'removed'),visible_pixels=area,bbox_xywh=box))
(D/'training'/'coco_instances.json').write_text(json.dumps(dict(info=dict(description='GD04-R2 synthetic CAD visible instances',version='2.0'),images=images,categories=cat,annotations=annotation),separators=(',',':')))
(D/'training'/'visibility.jsonl').write_text(''.join(json.dumps(a)+'\n' for a in vis))
print(len(annotation),'positive boxes',len(vis),'visibility rows')
