"""Synthetic photoeye and RGB sensor. No camera or physical optical model."""
from conveyor import COLORS
class PackageSensors:
    def __init__(self,belt): self.belt=belt
    def present(self):return self.belt.sensor()
    def rgb(self):
        if not self.present():raise ValueError('Package sensor unavailable')
        return COLORS[self.belt.queue[0].route]
    def classify(self):
        rgb=self.rgb()
        return min(COLORS,key=lambda r:sum((a-b)**2 for a,b in zip(COLORS[r],rgb)))
