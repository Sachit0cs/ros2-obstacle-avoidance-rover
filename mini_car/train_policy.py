#!/usr/bin/env python3
"""Behaviour cloning: train the network to imitate the scripted expert.

Plain PyTorch on CPU - no GPU anywhere in this file. 6000 samples trains in
well under a minute on 12 cores.

  python3 -m mini_car.train_policy --epochs 120
"""
import argparse
import os

import numpy as np
import torch

from mini_car.lidar_utils import BINS, RANGE_MAX
from mini_car.model import DrivePolicy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default=os.path.expanduser('~/ros2_ws/data/latest.npz'))
    ap.add_argument('--out', default=os.path.expanduser('~/ros2_ws/data/policy.pt'))
    ap.add_argument('--epochs', type=int, default=120)
    ap.add_argument('--batch', type=int, default=128)
    ap.add_argument('--lr', type=float, default=1e-3)
    ap.add_argument('--turn-weight', type=float, default=2.0,
                    help='steering errors hurt more than speed errors')
    ap.add_argument('--threads', type=int, default=0, help='0 = let torch decide')
    args = ap.parse_args()

    if args.threads:
        torch.set_num_threads(args.threads)

    if not os.path.exists(args.data):
        raise SystemExit('no dataset at ' + args.data +
                         '\nRun the sim + expert + collector first (README step 2).')

    d = np.load(args.data)
    X, Y = d['X'].astype(np.float32), d['Y'].astype(np.float32)
    if X.shape[1] != BINS:
        raise SystemExit('dataset has %d bins, code expects %d' % (X.shape[1], BINS))
    print('dataset: %d samples, %d bins, range_max=%.1f m' % (X.shape[0], X.shape[1], RANGE_MAX))

    # deterministic split so re-runs are comparable
    rng = np.random.default_rng(0)
    idx = rng.permutation(len(X))
    n_val = max(1, int(0.15 * len(X)))
    val_i, train_i = idx[:n_val], idx[n_val:]

    Xtr = torch.from_numpy(X[train_i])
    Ytr = torch.from_numpy(Y[train_i])
    Xva = torch.from_numpy(X[val_i])
    Yva = torch.from_numpy(Y[val_i])
    print('train %d / val %d' % (len(Xtr), len(Xva)))

    v_scale = max(0.05, float(np.abs(Y[:, 0]).max()))
    w_scale = max(0.05, float(np.abs(Y[:, 1]).max()))
    model = DrivePolicy(bins=BINS, v_scale=v_scale, w_scale=w_scale)

    opt = torch.optim.Adam(model.parameters(), lr=args.lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=args.epochs)
    w = torch.tensor([1.0, args.turn_weight])

    def weighted_mse(pred, target):
        return (((pred - target) ** 2) * w).mean()

    best = float('inf')
    for ep in range(1, args.epochs + 1):
        model.train()
        perm = torch.randperm(len(Xtr))
        total = 0.0
        for i in range(0, len(Xtr), args.batch):
            b = perm[i:i + args.batch]
            opt.zero_grad()
            loss = weighted_mse(model(Xtr[b]), Ytr[b])
            loss.backward()
            opt.step()
            total += loss.item() * len(b)
        sched.step()

        model.eval()
        with torch.no_grad():
            val = weighted_mse(model(Xva), Yva).item()
            mae = (model(Xva) - Yva).abs().mean(0)

        if val < best:
            best = val
            torch.save({
                'state_dict': model.state_dict(),
                'bins': BINS,
                'range_max': RANGE_MAX,
                'v_scale': v_scale,
                'w_scale': w_scale,
                'val_loss': val,
            }, args.out)

        if ep % 10 == 0 or ep == 1:
            print('epoch %4d  train %.5f  val %.5f  MAE v=%.3f m/s  w=%.3f rad/s'
                  % (ep, total / len(Xtr), val, mae[0], mae[1]))

    print('\nbest val loss %.5f' % best)
    print('saved -> ' + args.out)


if __name__ == '__main__':
    main()
