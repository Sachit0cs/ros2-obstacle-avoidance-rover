"""The collision-avoidance policy network.

Small on purpose: 32 lidar bins -> 2 numbers. Trains in seconds on CPU and runs
fine on a Raspberry Pi or ESP32-class board. Shared by train_policy.py and
drive_policy.py so the architecture can never drift between train and inference.
"""
import torch
import torch.nn as nn

from mini_car.lidar_utils import BINS


class DrivePolicy(nn.Module):
    def __init__(self, bins=BINS, hidden=128, v_scale=0.45, w_scale=1.4):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(bins, hidden), nn.ReLU(),
            nn.Linear(hidden, hidden), nn.ReLU(),
            nn.Linear(hidden, 2),
        )
        # tanh keeps commands inside the physical envelope no matter what the
        # network learns - a bounded output layer is free safety
        self.register_buffer('scale', torch.tensor([v_scale, w_scale]))

    def forward(self, x):
        return torch.tanh(self.net(x)) * self.scale
