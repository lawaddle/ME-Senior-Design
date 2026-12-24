from build123d import *
import numpy as np
import pandas as pd


test = import_step("./DummyAssemblyHalf.step")
print("file imported")


data = np.genfromtxt("height_comparison.csv", delimiter=",", skip_header=1, usecols=(2, 3, 5, 6), dtype=float, filling_values=0,)

data = data[data[:, 3] != 0]

x_loc = data[:, 0]
y_loc = data[:, 1]
z_loc = data[:, 2]

print("csv imported")
named_parts = []


def collect_named_parts(shape, inherited_label=""):
    current_label = shape.label if shape.label else inherited_label
    children = getattr(shape, "children", [])

    if not children:
        # We reached a leaf Solid; pair it with the nearest ancestor label
        named_parts.append((current_label, shape))
    else:
        for child in children:
            collect_named_parts(child, current_label)


collect_named_parts(test)

# Match points against the collected (label, solid) pairs
matched_labels = set()

# Filter solids that contain the exact point
for x, y, z in zip(x_loc, y_loc, z_loc):
    target = (x, y, z)
    for label, solid in named_parts:
        if solid.is_inside(target, tolerance=1e-4):
            matched_labels.add(label)
            break


for label in matched_labels:
    print(label)