import matplotlib.pyplot as plt
import numpy as np



# Load specific columns (e.g., columns 0 and 2) as integers
data = np.genfromtxt(
    "height_comparison.csv",
    delimiter=",",
    skip_header=1,
    usecols=(0, 1, 6),
    dtype=float,
    filling_values=0,
)

data = data[data[:, 2] != 0]

x = data[:,0]
y = data[:,1]
z = data[:,2]

fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

scatter = ax.scatter(x, y, z, c=z, cmap="viridis", marker="o")

ax.set_xlabel("x")
ax.set_ylabel("y")
ax.set_zlabel("z")
fig.colorbar(scatter,  ax=ax, label="Height")

plt.show()
plt.savefig("height_comparison.png")


