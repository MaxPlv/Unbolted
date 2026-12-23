"""A number over time, for the stage (why.py) and its scenes."""


class Track:
    """A number over time from keys [(t, v), ...], smooth between them and without overshoot."""

    def __init__(self, keys):
        self.t = [k[0] for k in keys]
        self.v = [float(k[1]) for k in keys]
        n = len(keys)
        h = [self.t[i + 1] - self.t[i] for i in range(n - 1)]
        s = [(self.v[i + 1] - self.v[i]) / h[i] if h[i] > 1e-9 else 0.0 for i in range(n - 1)]
        self.m = [0.0] * n
        for i in range(1, n - 1):
            if s[i - 1] * s[i] > 0 and h[i - 1] > 1e-9 and h[i] > 1e-9:
                a, b = 2 * h[i] + h[i - 1], h[i] + 2 * h[i - 1]
                self.m[i] = (a + b) / (a / s[i - 1] + b / s[i])

    def __call__(self, t):
        T, v, m = self.t, self.v, self.m
        if t <= T[0]:
            return v[0]
        if t >= T[-1]:
            return v[-1]
        i = max(k for k in range(len(T) - 1) if T[k] <= t)
        h = T[i + 1] - T[i]
        if h < 1e-9:
            return v[i + 1]
        u = (t - T[i]) / h
        return ((2 * u ** 3 - 3 * u * u + 1) * v[i] + (u ** 3 - 2 * u * u + u) * h * m[i]
                + (-2 * u ** 3 + 3 * u * u) * v[i + 1] + (u ** 3 - u * u) * h * m[i + 1])
