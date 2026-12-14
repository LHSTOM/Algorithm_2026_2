import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


def _sphere_mesh(radius):
    """구 표면을 사각형 면으로 근사한다."""
    latitude = np.linspace(0, np.pi, 11)
    longitude = np.linspace(0, 2*np.pi, 17)
    polar, azimuth = np.meshgrid(latitude, longitude, indexing="ij")
    vertices = radius * np.stack((np.sin(polar)*np.cos(azimuth),
                                  np.sin(polar)*np.sin(azimuth), np.cos(polar)), axis=-1)
    return np.stack((vertices[:-1, :-1], vertices[1:, :-1],
                     vertices[1:, 1:], vertices[:-1, 1:]), axis=2).reshape(-1, 4, 3)


def _scene(result, radius, goals, title):
    """3D 그래프와 에이전트 표시 요소를 초기화한다."""
    if not np.isfinite(radius) or radius <= 0:
        raise ValueError("radius must be finite and positive.")
    fig = plt.figure(figsize=(8.4, 7.4), facecolor="#f6f8fb")
    ax = fig.add_subplot(111, projection="3d")
    fig.subplots_adjust(left=.04, right=.93, bottom=.12, top=.86)
    ax.set_facecolor("#f6f8fb")
    points = result.positions.reshape(-1, 3)
    if goals is not None:
        points = np.vstack((points, goals))
    low, high = points.min(axis=0), points.max(axis=0)
    center = (low + high) / 2
    span = max(float(np.max(high - low))/2 + radius + .7, 1.5)
    ax.set(xlim=(center[0]-span, center[0]+span),
           ylim=(center[1]-span, center[1]+span),
           zlim=(center[2]-span, center[2]+span),
           xlabel="x [m]", ylabel="y [m]", zlabel="z [m]")
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=24, azim=-55)
    ax.tick_params(labelsize=9)
    colors = plt.get_cmap("tab10")
    mesh = _sphere_mesh(radius)
    spheres, trails, labels = [], [], []
    for i, initial in enumerate(result.positions[0]):
        color = colors(i % 10)
        ax.scatter(*initial, marker="x", s=26, color=color, alpha=.6, depthshade=False)
        if goals is not None:
            ax.scatter(*goals[i], marker="*", s=130, color=color, alpha=.55, depthshade=False)
        sphere = Poly3DCollection(mesh + initial, facecolors=color, alpha=.85,
                                  edgecolors="none")
        ax.add_collection3d(sphere)
        trail, = ax.plot([], [], [], color=color, lw=1.6, alpha=.8)
        label = ax.text(*initial, str(i), color=color, fontsize=9, weight="bold")
        spheres.append(sphere)
        trails.append(trail)
        labels.append(label)
    fig.suptitle(title, x=.5, y=.96, fontsize=17, weight="bold", color="#192c43")
    fig.text(.5, .90, "Spherical agents  /  3D velocity selection  /  synchronous motion",
             ha="center", fontsize=10, color="#526174")
    fig.text(.5, .07, "x = start   |   star = goal   |   sphere = agent   |   line = trajectory",
             ha="center", fontsize=9, color="#526174")
    fig.text(.5, .035, "Agent radius and all three axis scales use metres.",
             ha="center", fontsize=9, color="#526174")
    return fig, ax, mesh, spheres, trails, labels


def _draw_frame(frame, result, radius, ax, mesh, spheres, trails, labels):
    """지정한 프레임의 3D 위치와 누적 이동 궤적을 표시한다."""
    for i, (sphere, trail, label) in enumerate(zip(spheres, trails, labels)):
        position = result.positions[frame, i]
        sphere.set_verts(mesh + position)
        trail.set_data_3d(*result.positions[:frame+1, i].T)
        label.set_position_3d(position + radius*1.4)
    ax.set_title(f"t = {result.times[frame]:.2f} s   |   agents = {len(spheres)}",
                 fontsize=11, color="#526174", pad=8)


def plot_snapshot_3d(result, radius=.3, goals=None, title="3D Motion Sandbox"):
    """최종 3D 위치와 전체 이동 궤적을 그립니다."""
    fig, ax, mesh, spheres, trails, labels = _scene(result, radius, goals, title)
    _draw_frame(len(result.times)-1, result, radius, ax, mesh, spheres, trails, labels)
    return fig


def animate_3d(result, radius=.3, playback_speed=1., goals=None, title="3D Motion Sandbox"):
    """기록된 3D 이동을 재생하는 애니메이션을 만듭니다."""
    if not np.isfinite(playback_speed) or playback_speed <= 0:
        raise ValueError("playback_speed must be finite and positive.")
    fig, ax, mesh, spheres, trails, labels = _scene(result, radius, goals, title)
    dt = result.times[1] - result.times[0] if len(result.times) > 1 else .1

    def update(frame):
        """재생 중인 3D 프레임을 그립니다."""
        _draw_frame(frame, result, radius, ax, mesh, spheres, trails, labels)

    update(0)
    animation = FuncAnimation(fig, update, frames=len(result.times),
                               interval=1000*dt/playback_speed, repeat=False,
                               blit=False, cache_frame_data=False)
    return fig, animation
