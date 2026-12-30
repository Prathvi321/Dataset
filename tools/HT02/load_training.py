"""HT02 offline training stream. Output is UTF-8 JSON Lines on stdout."""
from pathlib import Path
import json,sys
R=Path(__file__).resolve().parents[1]
def read(name):
 with open(R/'training'/(name+'.jsonl'),encoding='utf8') as f:
  for s in f:yield json.loads(s)
def pairs(mode):
 if mode=='vision':
  yield from read('vision')
  return
 if mode=='text':
  for t in read('tools'):
   yield {'id':'pick_'+t['id'],'tools':[t['id']],'task':'tool_selection','prompt':'Which manual tool or component fits the following task? '+t['task'],'response':t['name']+'. '+t['working']+' '+t['selection']}
  for q in read('failure_hypotheses'):
   yield {'id':q['case_id'],'tools':q['tools'],'task':'diagnosis','prompt':q['symptom'],'response':q['hypothesis_and_check']}
 for q in read('questions'):
  if ('image' in q)!=(mode=='vqa'):continue
  if q['task']=='dimension_from_cad':continue
  f={'id':q['qa_id'],'tools':q['tools'],'task':q['task'],'prompt':q['question'],'response':q['answer']}
  if 'image' in q:
   f['image']=q['image']
   if 'mask' in q:f['mask']=q['mask']
  yield f
if __name__=='__main__':
 if len(sys.argv)!=2 or sys.argv[1] not in ('vision','text','vqa'):
  raise SystemExit('Choose text, vqa or vision')
 mode=sys.argv[1];count=0
 for f in pairs(mode):
  if mode in ('text','vqa'):
   f['messages']=[{'role':'user','content':f.pop('prompt')},{'role':'assistant','content':f.pop('response')}]
  for key in ['image','mask','rgb','depth','camera','step','glb','instances']:
   if key in f and not (R/f[key]).is_file():raise FileNotFoundError(f[key])
  sys.stdout.buffer.write((json.dumps(f,ensure_ascii=False)+'\n').encode('utf-8'));count+=1
 print(count,mode,'records',file=sys.stderr)
