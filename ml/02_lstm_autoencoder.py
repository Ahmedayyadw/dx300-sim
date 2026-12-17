"""Synthetic cycle reconstruction tutorial. Run explicitly for the full training loop."""

import time

import torch
import torch.nn as nn

if __package__:
    from . import synthetic as s
else:
    import synthetic as s


class LSTMAE(nn.Module):
    def __init__(self, h=32, z=8):
        super().__init__()
        self.enc = nn.LSTM(1, h, batch_first=True)
        self.to_z = nn.Linear(h, z)  # bottleneck: whole cycle -> 8 numbers
        self.from_z = nn.Linear(z, h)
        self.dec = nn.LSTM(h, h, batch_first=True)
        self.out = nn.Linear(h, 1)

    def forward(self, x):
        _, (hn, _) = self.enc(x)
        z = self.to_z(hn[-1])
        rep = self.from_z(z).unsqueeze(1).repeat(1, x.size(1), 1)
        y, _ = self.dec(rep)
        return self.out(y)


def evaluate(epochs=400):
    torch.manual_seed(0)
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    print("device", dev)
    train, calibration, test, labels = s.splits()
    train = s.downsample(train)
    mu, sd = train.mean(), train.std()

    def to_t(a):
        return torch.tensor((a - mu) / sd).unsqueeze(-1).to(dev)

    model = LSTMAE().to(dev)
    opt = torch.optim.Adam(model.parameters(), lr=1e-3)
    Xtr = to_t(train)

    t0 = time.time()
    for epoch in range(1, epochs + 1):
        model.train()
        perm = torch.randperm(len(Xtr), device=dev)
        for i in range(0, len(Xtr), 32):
            b = Xtr[perm[i : i + 32]]
            loss = ((model(b) - b) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
        if epoch % 25 == 0:
            print(f"epoch {epoch:3d}  loss {loss.item():.4f}")
    print(f"training time: {time.time() - t0:.1f} s")

    @torch.no_grad()
    def score(a):
        model.eval()
        x = to_t(s.downsample(a))
        return ((model(x) - x) ** 2).mean(dim=(1, 2)).cpu().numpy()

    return s.report(score, calibration, test, labels)


if __name__ == "__main__":
    evaluate()
