"""Train the velocity policy that `splat_pipeline` runs as its learned
proposer, by imitating `SpaceTimeAstar` on the Mill 19 Rubble site.

Input: rows of 12 features (`learned_velocity_features`: goal, nearest
forecast agent and its velocity, own velocity) and the 3D velocity the
search commanded next, from

    SPLAT_DEMOS=demos.csv cargo run --release --example splat_pipeline -- \
        data/rubble.ply data/rubble_transform.json data/example-robot-data x

Output: a robot_foresight MlpModel JSON (12 -> 64 -> 64 -> 3, ReLU), with
the input standardisation folded into the first layer.

    python3 train_velocity_policy.py demos.csv models/rubble_velocity_bc_v1.json
"""

import json
import sys

import numpy as np
import torch


def main():
    data = np.loadtxt(sys.argv[1], delimiter=",", dtype=np.float32)
    out = sys.argv[2]
    rng = np.random.default_rng(0)
    rng.shuffle(data)
    x, y = data[:, :12], data[:, 12:]
    # The "no agent" sentinel (100 m away) would dominate the scale.
    mean, std = x.mean(0), x.std(0) + 1e-3
    n_val = len(x) // 10
    xt, yt = torch.tensor((x - mean) / std), torch.tensor(y)
    torch.manual_seed(0)
    net = torch.nn.Sequential(
        torch.nn.Linear(12, 64), torch.nn.ReLU(),
        torch.nn.Linear(64, 64), torch.nn.ReLU(),
        torch.nn.Linear(64, 3),
    )
    opt = torch.optim.Adam(net.parameters(), lr=2e-3)
    for epoch in range(60):
        perm = torch.randperm(len(xt) - n_val) + n_val
        for i in range(0, len(perm), 256):
            b = perm[i:i + 256]
            loss = torch.nn.functional.mse_loss(net(xt[b]), yt[b])
            opt.zero_grad()
            loss.backward()
            opt.step()
    with torch.no_grad():
        val = torch.nn.functional.mse_loss(net(xt[:n_val]), yt[:n_val]).item()
        base = torch.nn.functional.mse_loss(torch.zeros_like(yt[:n_val]), yt[:n_val]).item()
    # Fold (x - mean) / std into the first layer.
    first = net[0]
    w = first.weight.detach().numpy() / std[None, :]
    b = first.bias.detach().numpy() - (w * mean[None, :]).sum(1)
    layers = []
    for i, (wi, bi) in enumerate([(w, b), (net[2].weight.detach().numpy(), net[2].bias.detach().numpy()),
                                  (net[4].weight.detach().numpy(), net[4].bias.detach().numpy())]):
        layers.append({
            "inputs": int(wi.shape[1]), "outputs": int(wi.shape[0]),
            "weights": [float(f"{v:.7g}") for v in wi.reshape(-1)],
            "bias": [float(f"{v:.7g}") for v in bi],
            "activation": "identity" if i == 2 else "relu",
        })
    model = {"spec": {"model_id": "rubble_velocity_bc_v1", "input_dim": 12, "output_dim": 3}, "layers": layers}
    with open(out, "w") as f:
        json.dump(model, f)
    print(json.dumps({"rows": len(x), "val_mse": round(val, 4), "zero_mse": round(base, 4)}))


if __name__ == "__main__":
    main()
