# Training and serving the HSA policies

Same shape as `WORKSPACE_SETUP.md`: every command first, the explanations under Details, failures under
Troubleshooting. **laptop** = the operator PC, **gpu** = the GPU server (`ssh gpu`; lamb and sheep so far),
**quest** = the Northwestern cluster (H100s, Slurm, `notes/QUEST_TRAINING.md`).

## Quick reference

### GPU server, once

```bash
# laptop: key login (WORKSPACE_SETUP.md "ssh keys and config"); VPN first if the server needs it
ssh gpu hostname                                                               # must answer without a password
# laptop: put this working copy on the server (rsync + the three build steps there); rerun after any fork change
./deploy_lamb.sh gpu ~/repos/HSA-UMI                                           # first arg = any ssh alias, second = the repo path there
# gpu
cd ~/repos/HSA-UMI && git submodule update --init external/polyumi_diffusion_policy   # the policy fork (github.com/amberhandal/hsa_diffusion_policy)
docker images | grep polyumi-dp || ./build_policy_image.sh                     # the training + serving image (py3.9 / torch 2.1, micromamba)
mkdir -p /data/users/<you>/dp_outputs /data/users/<you>/hsa_data               # checkpoints and raw stores live on /data, not /home (quota)
```

### Export a demo set (laptop)

```bash
cd ~/hsa-ws/HSA-UMI && export HSA_ROBOT=fr3 && source setup_franka_env.sh && source ros2_ws/install/setup.bash
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/<set> --episodes                                   # per-demo table: check outcomes and counts first
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/<set> --zip -o data/key_in_hole/fr3_wrist_ee_cam/<set>/fr3_wrist_<set>.zarr.zip                      # successes only
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/<set> --zip --skip-episodes 12,13 -o .../fr3_wrist_<set>.zarr.zip   # leave bad demos out
ros2 run hsa_ros2 export_dataset data/key_in_hole/fr3_wrist_ee_cam/<set> --zip --check -o .../fr3_wrist_<set>.zarr.zip                 # validate the zip after writing it
ssh gpu 'mkdir -p ~/repos/HSA-UMI/data/key_in_hole/fr3_wrist_ee_cam/<set>'
rsync -av --progress data/key_in_hole/fr3_wrist_ee_cam/<set>/fr3_wrist_<set>.zarr.zip gpu:~/repos/HSA-UMI/data/key_in_hole/fr3_wrist_ee_cam/<set>/   # 5-15 GB; rerun to resume
```

### Train (gpu, in tmux)

```bash
ssh gpu
tmux new -s train_<run>                                                        # one tmux per run; detach C-b d, back with tmux a -t train_<run>
cd ~/repos/HSA-UMI
nvidia-smi                                                                     # pick a GPU with >= 22 GB free
POLICY=hsa_umi \
DATASET=$HOME/repos/HSA-UMI/data/key_in_hole/fr3_wrist_ee_cam/<set>/fr3_wrist_<set>.zarr.zip \
OUTPUT_DIR=/data/users/<you>/dp_outputs/fr3_wrist_<set>_<variant> \
GPU_FLAG="--gpus device=0" WANDB_API_KEY=<key> WANDB_PROJECT=hsa-umi \
./train_policy.sh task=hsa_umi_force training.checkpoint_every=5 checkpoint.topk.k=1000   # the run used for v2f / stiff_f / extf
#   task=hsa_umi_force_scene      + the scene RealSense (a set recorded with SCENE=1)
#   task=hsa_umi_wrist_plate      wrist state + plate pose instead of force (wplate)
#   task=hsa_umi                  image + pose only
#   training.num_epochs=60        shorter run (default 120); dataloader.batch_size=32 on an OOM
#   logging.mode=offline          no wandb key; upload later with tools/wandb_upload.py
POLICY=hsa_umi DATASET=... OUTPUT_DIR=... ./train_policy.sh task=hsa_umi_force training.num_epochs=3 task.dataset.val_ratio=0 logging.mode=offline   # 10-minute smoke test first on a new server
```

### Watch a run (gpu)

```bash
tail -f ~/repos/HSA-UMI/data/dp_outputs/<run>/train_*.log 2>/dev/null || tail -c 300 $(ls -t /data/users/<you>/dp_outputs/<run>/train_*.log | head -1)
ls -lt /data/users/<you>/dp_outputs/<run>/*/*/checkpoints/ | head                # epoch=NNNN-train_loss=X.ckpt every 5 epochs + latest.ckpt
python3 - <<'EOF'                                                                # val_loss per epoch -> which checkpoint to serve
import json,glob; f=sorted(glob.glob('/data/users/<you>/dp_outputs/<run>/*/*/logs.json.txt'))[-1]
r=[json.loads(l) for l in open(f) if '"val_loss"' in l]; [print(x['epoch'], round(x['val_loss'],4)) for x in r]
EOF
~/.venvs/wandb/bin/python ~/repos/HSA-UMI/tools/wandb_upload.py <run>            # offline run -> wandb (python3 -m venv ~/.venvs/wandb && pip install wandb pyyaml once)
```

### Serve a checkpoint (gpu, in tmux) and reach it (laptop)

```bash
# gpu: one tmux shell per served checkpoint, each on its own port; ~30 s to load
tmux new -s serve_<label>
cd ~/repos/HSA-UMI && GPU_FLAG='--gpus device=0' PORT=8002 POLICY=hsa_umi CKPT=/data/users/<you>/dp_outputs/<run>/<date>/<time>_train_diffusion_unet_timm_hsa_umi_<task>/checkpoints/epoch=0025-train_loss=0.014.ckpt ./serve_policy.sh
curl -s localhost:8002/health                                                    # 200 when ready
# laptop
~/hsa-ws/HSA-UMI/tools/gpu_tunnel.sh                                             # localhost:8002-8004 -> gpu; PORTS="8002 8005" for others
cd ~/hsa-ws/HSA-UMI && HSA_ROBOT=fr3 ARDUCAM=none INFERENCE_PORT=8002 ./rollout_session.sh <label> data/key_in_hole/fr3_wrist_ee_cam/<set>   # WORKSPACE_SETUP.md "Roll out a policy"
```

### Quest instead of the GPU server (H100, Slurm)

```bash
# gpu: export the image once; copy it, the zips and the HF cache to Quest (notes/QUEST_TRAINING.md has every step)
docker save polyumi-dp:latest | gzip > ~/polyumi-dp.tar.gz
scp ~/polyumi-dp.tar.gz <netid>@quest.northwestern.edu:~/hsa/            # password + Duo
# quest: build the .sif (CPU job), then one sbatch per run with RUN / TASK / ZIP; resume from latest.ckpt at the 48 h limit
sbatch --export=RUN=fr3_wrist_v2_sched_wrist_plate,TASK=hsa_umi_wrist_plate,ZIP=fr3_wrist_v2_sched.zarr.zip ~/hsa/train.sbatch
```

## Details

### What a run is

`train_policy.sh` runs the `polyumi-dp` Docker image with the dataset zip mounted at `/data/dataset.zarr.zip`, the
output directory bind-mounted, and the HuggingFace cache at `~/.cache/huggingface` (the CLIP encoder weights, 600 MB,
download once). Inside, `docker/train.sh` calls UMI's `train.py` with the Hydra workspace config named in
`config/policy.hsa_umi.env` (`train_diffusion_unet_timm_hsa_umi_workspace`), so run folders and wandb names read
`..._train_diffusion_unet_timm_hsa_umi_<task>`. Everything after the script name is a Hydra override.

Output: `OUTPUT_DIR/<date>/<time>_train_diffusion_unet_timm_hsa_umi_<task>/` with `checkpoints/epoch=NNNN-train_loss=X.ckpt`
(every `checkpoint_every` epochs, all kept with `checkpoint.topk.k=1000`), `latest.ckpt`, `logs.json.txt` (train and
val loss per epoch), `.hydra/config.yaml` (the exact config), and the wandb folder. Checkpoints are dill-pickled
against the image's library versions: serve them with the same image.

### Hyperparameters (the hsa_umi workspace; override any with `key=value`)

| parameter | value | Hydra key |
|---|---|---|
| model | diffusion policy: conditional 1-D UNet over the action chunk, DDPM, 16 inference steps | `policy.num_inference_steps` |
| image encoder | CLIP ViT-B/16 (`vit_base_patch16_clip_224.openai`, timm, pretrained, fine-tuned), one per camera key | `policy.obs_encoder.model_name` |
| image input | 224×224, 2 frames | `task.shape_meta.obs.camera0_rgb.shape`, `task.img_obs_horizon` |
| low-dim input | TCP position + 6-D rotation relative to the episode start, gripper slot (= wrist level), external wrench (force tasks), wrist state + plate pose (wrist tasks); 2 steps | `task.low_dim_obs_horizon` |
| observation rate | 10 Hz (every 3rd stored frame of the 29.97 Hz camera stream; hardware demos are already 10 Hz) | `task.obs_down_sample_steps` |
| action | 16-step chunk of TCP pose targets (relative) + wrist level; 8 executed before re-planning | `task.action_horizon`, `n_action_steps` |
| latency model | camera 125 ms, robot 0.1 ms, gripper 20 ms | `task.camera_obs_latency` … |
| epochs | 120 (v2 force and stiff force overfit after 25 / 15; see "picking the epoch") | `training.num_epochs` |
| batch | 64 (32 on a 10 GB GPU) | `dataloader.batch_size`, `val_dataloader.batch_size` |
| optimiser | AdamW, lr 3e-4, weight decay 1e-6, 2000 warm-up steps, cosine | `optimizer.lr`, `training.lr_warmup_steps` |
| EMA | on | `training.use_ema` |
| validation | every epoch; val split from `task.dataset.val_ratio` | `training.val_every` |
| early stopping | off by default; `training.early_stop_patience=10 training.early_stop_min_epochs=10` writes `best_val.ckpt` | |
| checkpoints | every 10 epochs by default; we pass 5 | `training.checkpoint_every`, `checkpoint.topk.k` |
| seed | 42 | `training.seed` |
| wandb | project `hsa-umi`, online when `WANDB_API_KEY` is set | `logging.project`, `logging.mode` |

### Tasks (`external/polyumi_diffusion_policy/diffusion_policy/config/task/`)

| task | inputs beyond camera0 + pose + level | rollout flag | used for |
|---|---|---|---|
| `hsa_umi` | none | `ARDUCAM=none` | baseline |
| `hsa_umi_force` | external wrench | `ARDUCAM=none` | `v2f_ep025`, `stiff_f_ep015`, `extf_ep020` |
| `hsa_umi_force_scene` | wrench + scene RealSense `camera2_rgb` (own encoder) | `ARDUCAM=none SCENE=1` | v2 scene run (epoch 40 served once) |
| `hsa_umi_wrist_plate` | wrist state (ext_deg, iq, torque) + plate pose + visibility | `ARDUCAM=plate` | `wplate_ep020` |
| `hsa_umi_wrist` | wrist state + plate + baseplate image `camera1_rgb` (second encoder, ~2× epoch time) | `ARDUCAM=1` | FER wrist v1 |
| `hsa_umi_wrist_no_arducam` | wrist state only | `ARDUCAM=0` | FER noarducam_ep030 |
| `hsa_umi_sim_door*` | the robosuite KeyDoor exports | sim client | sim studies |

The recorder stores every stream whenever its source is on, so one zip trains any of these: a task simply ignores
keys it does not list (A/B on one dataset). A set recorded with `SCENE=1` is needed for `_scene`.

### Naming

- **Run** (`OUTPUT_DIR` leaf and wandb name): `fr3_wrist_<set>_<variant>`: `fr3_wrist_v2_sched_force`,
  `fr3_wrist_stiff_force`, `fr3_wrist_extended_force`, `fr3_wrist_extended_wrist_plate`, `fr3_wrist_v2_sched_wrist_plate`.
  The set is the demo folder, the variant is the task without the `hsa_umi_` prefix.
- **Zip:** `fr3_wrist_<set>.zarr.zip` inside the demo folder, exports listed in the set's `NOTES.txt` with what was skipped.
- **Checkpoint label at rollout:** `<set abbreviation><variant letter>_ep<NNN>`: `v2f_ep025`, `stiff_f_ep015`,
  `extf_ep020`, `wplate_ep020`; a suffix for a repeat (`v2f_ep025_b`).
- **tmux on the server:** `train_<run>`, `serve_<label>`; **ports:** one per served checkpoint, 8002 upward, written
  in the eval's `session_settings.txt` by `rollout_session.sh`.

### Runs behind the December evals

| run | demos | task | GPU | time | val min | served |
|---|---|---|---|---|---|---|
| `fr3_wrist_v2_sched_force` | v2, 115 eps (ep 0 skipped, old brightness) | hsa_umi_force | sheep GPU 1, batch 64→32 on OOM | 120 ep | 0.0172 @22 | ep 25 (:8002) |
| `fr3_wrist_v2_sched_force_scene` | same + RealSense | hsa_umi_force_scene | sheep, Quest copy | 120 ep | 0.019 @40, still falling | ep 40 |
| `fr3_wrist_stiff_force` | stiff, 80 eps | hsa_umi_force | sheep | 120 ep | 0.0221 @15 | ep 15 (:8003) |
| `fr3_wrist_v2_sched_wrist_plate` | v2 | hsa_umi_wrist_plate | Quest | | | ep 20 (:8004) |
| `fr3_wrist_extended_force` | extended, 78 eps (12, 13 skipped: level 0 with the wrist at 270) | hsa_umi_force | lamb GPU 0 | 3.6 min/epoch | 0.0176 @12 | ep 20 (:8005) |
| `fr3_wrist_extended_wrist_plate` | same | hsa_umi_wrist_plate | lamb GPU 1 | | 0.0170 @17 | ep 20 (:8006) |

Checkpoints: `/data/users/yui0833/dp_outputs/<run>/` on lamb (extended runs) and sheep (v2, stiff). Copy a
`checkpoints/epoch=NNNN-*.ckpt` plus the run's `.hydra/config.yaml` to a new server; the server needs nothing else.

### Picking the epoch

Read `logs.json.txt` (the snippet above) and serve the 5-multiple nearest the val minimum; compare one earlier and
one later checkpoint on 5 trials each if the curve is flat. Every hardware run so far bottomed between epoch 12 and
25 and rose steadily after (0.018 → 0.036 by epoch 119 for v2 force): late checkpoints are overfit. Train loss keeps
falling and says nothing.

### Checking the pipeline on a new server

1. `nvidia-smi` inside the container: `docker run --rm --gpus all polyumi-dp nvidia-smi` (rootless Docker may need
   `GPU_FLAG="--device nvidia.com/gpu=all"`, see `docs/training-instructions.md`).
2. The smoke run from the quick reference (3 epochs, no validation): the loss must drop; it also fills the HF cache.
3. Serve its `latest.ckpt` on a spare port and `curl /health`; a laptop `rollout_session.sh` with `EXECUTE_MOTION=false`
   against it prints `inference≈110ms` with no dropped ticks.

## Troubleshooting

| symptom | cause | fix |
|---|---|---|
| `CUDA out of memory` at the first epoch | another user's job on the GPU, or a 10 GB card | `nvidia-smi`; another GPU, or `dataloader.batch_size=32 val_dataloader.batch_size=32` |
| export or training dies with `Disk quota exceeded` | the server's `/home` quota (sheep: 150 GB) with raw stores on it | raw stores and `OUTPUT_DIR` under `/data/users/<you>/`, symlink from the repo |
| training restarts by itself after you stop the container | `~/train_when_gpu_free.sh` wrapper treats the exit as a failure | kill the wrapper's PID first, then the container |
| the first epoch takes an hour, GPU idle | DataLoader workers starved: Docker's 64 MB `/dev/shm` | `SHM_SIZE=8g` (the script's default) |
| checkpoints owned by root / not writable | rootful Docker host | `USER_FLAG="--user $(id -u):$(id -g)"` |
| `KeyError: robot0_ext_wrench` (or a wrist key) at startup | the zip lacks a stream the task lists | re-export from a set that recorded it, or a task without it |
| the server refuses the checkpoint / wrong obs shape | serving with a different image than the one that trained | same `polyumi-dp` image; rebuild only between runs |
| `POST … timed out` on the laptop, server `inference 2-6 s` | the GPU shared with another user's rendering job | wait, move the server to the other GPU, or raise `post_timeout_s` in inference.yaml |
| two policy clients on one port | observations corrupted for both | one client per served port |
| offline wandb run vanished | the offline log lived inside the container | `tools/wandb_upload.py <run>` from `logs.json.txt`, or pass `WANDB_API_KEY` at launch |
| Quest job killed at 48 h | partition limit | resubmit; `train.py` resumes from `latest.ckpt` in the same output dir |
