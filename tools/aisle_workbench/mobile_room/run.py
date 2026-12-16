"""Drive the measured Nano through a saved Studio room, then simulate a right-arm pick."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(1, str(Path(__file__).resolve().parents[1]))
from nexus_grasp import run_one, ENGINE

def save(path, data):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
    temp.replace(path)

def run(args):
    out = args.out
    doc = json.loads(args.scene.read_bytes())
    if args.dual or (doc.get('parameters') or {}).get('task_mode') == 'dual_transfer':
        if not args.dual or args.pair or args.stationary or doc['parameters']['task_mode'] != 'dual_transfer':
            raise ValueError('双臂任务须选用双臂仿真')
        from dual_transfer import run_dual
        return run_dual(args,doc,save)
    if args.pair:
        from room_transfer import run_pair
        return run_pair(args,doc,save)
    if doc.get("schema") == "aisle-studio-task-v2" and len(doc.get("target_objects") or []) != 1:
        raise ValueError("请在任务页只勾选一个要抓的物块，清空放置面后点击「使用此任务」。")
    return run_one(args,doc,save)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    for flag in ('scene','out','model-dir'):
        parser.add_argument('--'+flag, type=Path, required=True)
    parser.add_argument('--stationary', action='store_true')
    parser.add_argument('--no-video', action='store_true')
    parser.add_argument('--dual', action='store_true')
    parser.add_argument('--pair', action='store_true')
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    if (args.out/'result.json').exists():
        parser.error('请选择新的运行目录')
    try:
        ok=run(args)
    except Exception as exc:
        save(args.out/'result.json',dict(engine=ENGINE,kind='nano-room-stationary-pick' if args.stationary else 'nano-room-mobile-pick',robot='Nano',arm='dual' if args.dual else 'right',
             task_mode='dual_transfer' if args.dual else None,task_success=False,video_trace=False,error=str(exc)))
        raise
    raise SystemExit(0 if ok else 1)
