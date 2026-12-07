"""Upload a diffusion-policy training run (logs.json.txt + hydra config) to wandb; re-runnable, appends new steps."""
# Runs ON lamb (python3 -m venv ~/.venvs/wandb && pip install wandb pyyaml): ~/.venvs/wandb/bin/python wandb_upload.py <run name> ...
import json, os, sys, glob, yaml, wandb

PROJECT = os.environ.get('WANDB_PROJECT', 'hsa-umi')
ENTITY = os.environ.get('WANDB_ENTITY') or wandb.Api().default_entity
root = "/data/users/yui0833/dp_outputs"
for name in sys.argv[1:]:
    d = sorted(glob.glob(f'{root}/{name}/*/*'))[0]
    cfg = yaml.safe_load(open(f'{d}/.hydra/config.yaml'))
    task = cfg.get('task_name') or cfg.get('task', {}).get('name', '?')
    dataset = os.path.basename(str(cfg.get('task', {}).get('dataset_path', '')))
    run_id = 'fr3-' + name.replace('_', '-')
    last = -1
    try:
        r = wandb.Api().run(f'{ENTITY}/{PROJECT}/{run_id}')
        last = int(r.lastHistoryStep or -1)
        print(f'{name}: resuming after step {last}', flush=True)
    except Exception as e:
        print(f'{name}: new run ({type(e).__name__})', flush=True)
    run = wandb.init(entity=ENTITY, project=PROJECT, name=name,
                     tags=[str(task), 'fr3', 'hardware'])
    run.notes = f'{os.path.basename(os.path.dirname(d))}/{os.path.basename(d)}  dataset {dataset}  (uploaded from logs.json.txt)'
    try:
        run.config.update(json.loads(json.dumps(cfg, default=str)), allow_val_change=True)
    except Exception as e:
        print('config skipped:', e, flush=True)
    n = 0
    for line in open(f'{d}/logs.json.txt'):
        line = line.strip()
        if not line:
            continue
        row = json.loads(line)
        step = int(row.get('global_step', -1))
        if step <= last:
            continue
        run.log({k: v for k, v in row.items() if k != 'global_step'}, step=step)
        n += 1
    run.summary['checkpoints'] = sorted(os.listdir(f'{d}/checkpoints'))
    run.finish()
    print(f'{name}: logged {n} rows', flush=True)
