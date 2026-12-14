import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Circle


def _scene(result, radius, goals=None, title="2D Motion Sandbox"):
    """2D 그래프와 에이전트 표시 요소를 초기화한다."""
    if not np.isfinite(radius) or radius <= 0:
        raise ValueError("radius must be finite and positive.")
    fig, ax = plt.subplots(figsize=(7.6, 6.4), layout="constrained")
    fig.patch.set_facecolor("#f6f8fb")
    ax.set_facecolor("#ffffff")
    points = result.positions.reshape(-1, 2)
    if goals is not None:
        points = np.vstack((points, goals))
    low, high = points.min(axis=0), points.max(axis=0)
    center = (low + high) / 2
    half_span = max(float(np.max(high - low)) / 2 + radius + 0.7, 1.5)
    ax.set(xlim=(center[0] - half_span, center[0] + half_span),
           ylim=(center[1] - half_span, center[1] + half_span),
           xlabel="x [m]", ylabel="y [m]", aspect="equal")
    ax.grid(alpha=0.22)
    colors = plt.get_cmap("tab10")
    circles, trails, labels = [], [], []
    for i, initial in enumerate(result.positions[0]):
        color = colors(i % 10)
        ax.scatter(*initial, marker="x", s=45, color=color, zorder=3)
        if goals is not None:
            ax.scatter(*goals[i], marker="*", s=140, color=color, alpha=0.5, zorder=2)
        circle = Circle(initial, radius, color=color, alpha=0.85, zorder=4)
        ax.add_patch(circle)
        trail, = ax.plot([], [], color=color, lw=1.8, alpha=0.65)
        label = ax.text(0, 0, str(i), color=color, fontsize=10, weight="bold")
        circles.append(circle)
        trails.append(trail)
        labels.append(label)
    fig.suptitle(title, fontsize=16, weight="bold")
    ax.text(0.5, -0.12, "x = start   |   * = goal   |   circles = agents   |   lines = trails",
            transform=ax.transAxes, ha="center", fontsize=9, color="#526174")
    ax.text(0.5, -0.17, "Velocities are computed in main; positions are updated by step().",
            transform=ax.transAxes, ha="center", fontsize=9, color="#526174")
    return fig, ax, circles, trails, labels


def _draw_frame(frame, result, ax, circles, trails, labels):
    """지정한 프레임의 위치와 누적 이동 궤적을 표시한다."""
    positions = result.positions[frame]
    for i, (circle, trail, label) in enumerate(zip(circles, trails, labels)):
        circle.center = positions[i]
        trail.set_data(result.positions[:frame + 1, i, 0],
                       result.positions[:frame + 1, i, 1])
        label.set_position(positions[i] + circle.radius * 1.4)
    ax.set_title(f"t = {result.times[frame]:.2f} s   |   agents = {len(positions)}",
                 fontsize=11, color="#526174", pad=12)


def plot_snapshot(result, radius=0.25, goals=None, title="Motion Sandbox"):
    """최종 위치와 전체 이동 궤적을 그립니다."""
    if result.positions.shape[-1] == 3:
        from visualization_3d import plot_snapshot_3d
        return plot_snapshot_3d(result, radius=radius, goals=goals, title=title)
    fig, ax, circles, trails, labels = _scene(result, radius, goals, title)
    _draw_frame(len(result.times) - 1, result, ax, circles, trails, labels)
    return fig


def animate(result, radius=0.25, playback_speed=1.0, goals=None, title="Motion Sandbox"):
    """기록된 이동을 재생하는 애니메이션을 만듭니다."""
    if not np.isfinite(playback_speed) or playback_speed <= 0:
        raise ValueError("playback_speed must be finite and positive.")
    if result.positions.shape[-1] == 3:
        from visualization_3d import animate_3d
        return animate_3d(result, radius=radius, playback_speed=playback_speed, goals=goals, title=title)
    fig, ax, circles, trails, labels = _scene(result, radius, goals, title)
    dt = result.times[1] - result.times[0] if len(result.times) > 1 else 0.1

    def update(frame):
        """재생 중인 프레임을 그립니다."""
        _draw_frame(frame, result, ax, circles, trails, labels)

    _draw_frame(0, result, ax, circles, trails, labels)
    animation = FuncAnimation(
        fig, update, frames=len(result.times),
        interval=1000 * dt / playback_speed, repeat=False,
        blit=False, cache_frame_data=False,
    )
    return fig, animation


def save_gif(animation, path, dt, playback_speed=1.0):
    """애니메이션을 GIF로 저장한다."""
    animation.save(path, writer=PillowWriter(fps=playback_speed / dt), dpi=90)
