import numpy as np

from avoidance_common import agent_values


def minimum_clearance(result, radii):
    """프레임 사이 이동을 포함해 에이전트 표면 간 최소 거리를 계산한다."""
    history = result.positions
    radii = agent_values(radii, history.shape[1], "radii", positive=True)
    minimum = np.inf
    for i in range(history.shape[1]):
        for j in range(i + 1, history.shape[1]):
            relative = history[:, i] - history[:, j]
            closest = float(np.linalg.norm(relative, axis=1).min())
            if len(history) > 1:
                start = relative[:-1]
                change = relative[1:] - start
                denominator = np.einsum("ij,ij->i", change, change)
                fraction = np.zeros_like(denominator)
                np.divide(-np.einsum("ij,ij->i", start, change), denominator,
                          out=fraction, where=denominator > 0)
                fraction = np.clip(fraction, 0.0, 1.0)
                distance = np.linalg.norm(start + fraction[:, None] * change, axis=1)
                closest = min(closest, float(distance.min()))
            minimum = min(minimum, closest - radii[i] - radii[j])
    return float(minimum)
