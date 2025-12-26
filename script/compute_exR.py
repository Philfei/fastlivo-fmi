import numpy as np
import matplotlib.pyplot as plt

deg = np.pi / 180.0

# --------- a, b axis definitions ---------
# Frame a: x forward, y right, z down
# Frame b: x backward, y right, z up
x_b_in_a = np.array([-1.0, 0.0,  0.0])
y_b_in_a = np.array([ 0.0, 1.0,  0.0])
z_b_in_a = np.array([ 0.0, 0.0, -1.0])
R_a_b = np.column_stack([x_b_in_a, y_b_in_a, z_b_in_a])  # b -> a

# --------- c is b rotated about its own +y by 20° clockwise (view from +y toward origin) ---------
# View from +y toward origin means viewing direction is -y.
# Clockwise under that view corresponds to +20° about +y with right-hand rule.
theta = -20.0 * deg

def Ry(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[ c, 0.0,  s],
                     [0.0, 1.0, 0.0],
                     [-s, 0.0,  c]], dtype=float)

R_b_c = Ry(theta)          # c -> b
R_a_c = R_a_b @ R_b_c      # c -> a

print("R_a_c (从c系到a系, v_a = R_a_c @ v_c):\n", R_a_c)
print("\nCheck orthonormal (R^T R):\n", R_a_c.T @ R_a_c)
print("det(R):", np.linalg.det(R_a_c))

# --------- Plot: place a above c to avoid overlap ---------
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

# c frame at origin (in a coordinates)
origin_c = np.zeros(3)

# a frame shifted "above" c:
# since a-z points down, moving "up" means negative z in a
height = 1.0
origin_a = np.array([0.0, 0.0, -height])

axes_a = np.eye(3)   # a axes in a
# axes_a[2, 2] = -1.0
axes_c = R_a_c       # c axes expressed in a (columns)
# axes_c = axes_a @ R_a_c

def draw_frame(ax, origin, axes, label, length=1.0):
    for i, axis_name in enumerate(['x', 'y', 'z']):
        v = axes[:, i] * length
        ax.quiver(origin[0], origin[1], origin[2],
                  v[0], v[1], v[2],
                  arrow_length_ratio=0.12, linewidth=2)
        ax.text(origin[0] + v[0], origin[1] + v[1], origin[2] + v[2],
                f"{label}_{axis_name}", fontsize=10)

draw_frame(ax, origin_c, axes_c, "c", length=0.7)
draw_frame(ax, origin_a, axes_a, "a", length=0.5)

# Nice view / equal-ish bounds
lims = 1.8
ax.set_xlim([-lims, lims]); ax.set_ylim([-lims, lims]); ax.set_zlim([-lims, lims])
ax.set_xlabel("a-x"); ax.set_ylabel("a-y"); ax.set_zlabel("a-z")
ax.set_title("Frame c at origin; Frame a shifted upward (in a)")

plt.show()
