import matplotlib.pyplot as plt

# Custom legend handler to add "Methods" above the first method in the legend
from matplotlib.legend_handler import HandlerBase

# Class to define custom legend handler to add "Methods" above the first method
class HandlerTitle(HandlerBase):
    def create_artists(self, legend, orig_handle, x0, y0, width, height, fontsize, trans):
        # Center the text by adjusting the x position
        x_centered = x0 + width / 2.0
        return [plt.Text(x=x_centered, y=y0, text=orig_handle, fontsize=fontsize, fontweight='bold', transform=trans)]
