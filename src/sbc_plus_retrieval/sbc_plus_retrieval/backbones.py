import torch, torch.nn as nn
import torchvision as tv

class GeM(nn.Module):
    def __init__(self, p=3.0, eps=1e-6):
        super().__init__(); self.p = nn.Parameter(torch.ones(1)*p); self.eps = eps
    def forward(self, x):
        x = x.clamp(min=self.eps)
        x = x**self.p
        x = torch.mean(x, dim=(-1,-2))
        return x**(1.0/self.p)
    
class ResNetGeM(nn.Module):
    def __init__(self, name='resnet50', out_dim=2048, pretrained=True):
        super().__init__()
        backbone = getattr(tv.models, name)(pretrained=pretrained)
        self.features = nn.Sequential(*list(backbone.children())[:-2])
        self.pool = GeM()
        self.fc = nn.Linear(out_dim, 1024)
        self.bn = nn.BatchNorm1d(1024)
    def forward(self, x):
        f = self.features(x)
        g = self.pool(f)
        z = self.bn(self.fc(g))
        return nn.functional.normalize(z, dim=1)