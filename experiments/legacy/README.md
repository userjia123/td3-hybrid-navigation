# Historical TD3 runs

These files preserve earlier experiments from the workspace. Their run settings and links between logs and checkpoints are incomplete. Keep them separate from current `TD3_lidar` training outputs.

| Files | Contents |
| --- | --- |
| [runs](runs) | 27 original TensorBoard event files, ordered by timestamp and renamed to omit the host name. 20 contain scalar records and 7 contain headers only. |
| [scalars.csv](scalars.csv) | 1,315 scalar records with run, step, original metric name and value. Steps restart within each run. |
| [TD3_velodyne.npy](TD3_velodyne.npy) | One float64 value, approximately −101.4108. A single observation cannot establish a trend. |
| [checkpoints](checkpoints) | The legacy Velodyne Actor and Critic plus `test.pth` and `test1.pth`. The latter two lack reliable run labels. |
| [SHA256SUMS](SHA256SUMS) | Checksums of the event files, CSV, NumPy array and four checkpoints. |

The first group of logs uses `loss`, `Av. Q` and `Max. Q`. Later logs also report episode reward and length. There are 42 reward observations across eight runs. Keep the runs separate when plotting curves. These values do not measure the success rate of the current hybrid controller.

From the repository root, inspect the logs and verify the files with

```bash
tensorboard --logdir experiments/legacy/runs
(cd experiments/legacy && sha256sum -c SHA256SUMS)
python3 -c "import numpy as np; print(np.load('experiments/legacy/TD3_velodyne.npy', allow_pickle=False))"
```

The previous runtime copies of `actor.pth` and `critic.pth` had the same file hashes as the named Velodyne pair. Only one copy of each is stored. The old observation convention differs from the current encoder. Do not rename these checkpoints for deployment. Use [the training entry point](../../scripts/train_td3.sh) to generate a matching Actor.
